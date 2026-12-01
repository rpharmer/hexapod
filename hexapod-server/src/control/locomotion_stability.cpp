#include "locomotion_stability.hpp"

#include "config/geometry_config.hpp"
#include "gait_params.hpp"
#include "locomotion_feasibility.hpp"
#include "motion_intent_utils.hpp"
#include "support_assessment.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace {

double planarBodyRateRadps(const RobotState& est) {
    if (!est.has_imu || !est.imu.valid) {
        return 0.0;
    }
    return std::hypot(est.imu.gyro_radps.x, est.imu.gyro_radps.y);
}

bool disableStabilityHolds() {
    const char* value = std::getenv("HEXAPOD_DISABLE_STABILITY_HOLDS");
    return value != nullptr && value[0] != '\0' && value[0] != '0';
}

} // namespace

LocomotionStability::LocomotionStability(LocomotionStabilityConfig config)
    : config_(config) {}

void LocomotionStability::reset() {
    pending_pair_hold_ticks_.fill(0);
    pending_receiver_budget_freeze_ = false;
    pending_group_release_.fill(false);
    approved_group_release_.fill(false);
}

void LocomotionStability::apply(const RobotState& est,
                                const MotionIntent& intent,
                                GaitState& gait,
                                const LocomotionFeasibility* feasibility,
                                const SafetyState& safety) {
    // Preserve prior-tick holds for layered membership (hold-protected / pending) before
    // clearing this tick's output flags.
    const std::array<bool, kNumLegs> previous_holds = gait.stability_hold_stance;
    gait.stability_hold_stance.fill(false);
    gait.support_liftoff_clearance_m.fill(0.0);
    gait.support_liftoff_safe_to_lift.fill(false);
    gait.static_stability_margin_m = 0.0;

    const bool walking = (intent.requested_mode == RobotMode::WALK);
    if (!walking) {
        reset();
        return;
    }

    const HexapodGeometry geo = geometry_config::activeHexapodGeometry();
    SupportAssessment support;
    if (waveSupportMembershipScreenEnabled()) {
        GaitState membership_gait = gait;
        membership_gait.stability_hold_stance = previous_holds;
        support = assessSupportState(est, intent, membership_gait, geo, safety);
    } else {
        support = feasibility != nullptr ? feasibility->support
                                         : assessSupportState(est, intent, gait, geo, safety);
    }
    SupportAssessment liftoff_support = support;
    if (feasibility == nullptr) {
        // The default controller is explicitly configured around the nominal support
        // margin. Keep the exclusion test in that same frame; feeding measured FK
        // points into only this half of the decision silently enables the untuned
        // actual-margin controller and can deadlock a compliant gait.
        liftoff_support.foot_xy_body_m = support.nominal_foot_xy_body_m;
    }
    gait.static_stability_margin_m =
        feasibility != nullptr ? feasibility->control_margin_m : support.static_margin_m;

    double margin_need = config_.min_margin_required_m;
    bool emergency_tilt_hold = false;
    double tilt_scale = 1.0;
    if (est.has_body_twist_state) {
        const double roll = est.body_twist_state.twist_pos_rad.x;
        const double pitch = est.body_twist_state.twist_pos_rad.y;
        if (std::isfinite(roll) && std::isfinite(pitch)) {
            const double tilt_mag = std::hypot(roll, pitch);
            // When the chassis is already leaning, require extra support margin before allowing
            // another leg to leave the ground. This keeps the gait from chasing a growing tilt
            // with the same lift pattern that caused it.
            margin_need += std::clamp(0.04 * tilt_mag, 0.0, 0.05);
            const double tilt_over = std::max(0.0, tilt_mag - 0.10);
            tilt_scale = std::clamp(1.0 - 1.6 * tilt_over, 0.35, 1.0);
            emergency_tilt_hold = tilt_mag > 0.20;
        }
    }
    if (gait.stride_phase_rate_hz.value < config_.slow_stride_hz_threshold) {
        margin_need *= config_.slow_gait_margin_multiplier;
    }

    const PlanarMotionCommand cmd = planarMotionCommand(intent);
    const double commanded_planar_speed_mps = std::hypot(cmd.vx_mps, cmd.vy_mps);
    const double commanded_yaw_rate_radps = std::abs(cmd.yaw_rate_radps);
    const bool high_activity_command = commanded_planar_speed_mps >= 0.18 || commanded_yaw_rate_radps >= 0.35;

    double body_rate_scale = 1.0;
    if (high_activity_command && est.has_imu && est.imu.valid) {
        const double body_rate = planarBodyRateRadps(est);
        if (std::isfinite(body_rate)) {
            constexpr double kBodyRateSoftStartRadps = 0.60;
            constexpr double kBodyRateScaleSlope = 0.45;
            const double body_rate_over = std::max(0.0, body_rate - kBodyRateSoftStartRadps);
            body_rate_scale = std::clamp(1.0 - kBodyRateScaleSlope * body_rate_over, 0.45, 1.0);
        }
    }

    const double gait_activity_scale = std::min(tilt_scale, body_rate_scale);
    gait.step_length_m *= gait_activity_scale;
    gait.stride_phase_rate_hz.value *= std::clamp(0.75 + 0.25 * gait_activity_scale, 0.55, 1.0);

    const double commanded_body_height_m = intent.twist.body_trans_m.z;
    const double measured_body_height_m =
        (est.has_body_twist_state && std::isfinite(est.body_twist_state.body_trans_m.z))
            ? est.body_twist_state.body_trans_m.z
            : commanded_body_height_m;
    const double body_height_deficit_m = std::max(0.0, commanded_body_height_m - measured_body_height_m);
    const double support_deficit_m = std::max(0.0, config_.min_margin_required_m - gait.static_stability_margin_m);
    const double swing_height_boost_m = std::clamp(body_height_deficit_m + 0.5 * support_deficit_m, 0.0, 0.06);
    const double swing_height_floor_m = gaitPresetSwingHeightFloor(intent.gait);
    gait.swing_height_m =
        std::clamp(gait.swing_height_m + swing_height_boost_m, swing_height_floor_m, 0.06);

    const double duty = std::clamp(gait.duty_factor, 0.06, 0.94);
    const double gate_span = std::clamp(config_.liftoff_gate_phase_span, 0.0, 0.5);
    const bool membership_screen = support.layered_membership_active;
    const int max_pair_hold_ticks = std::max(1, config_.pending_receiver_max_hold_ticks);
    bool any_pending_receiver = false;
    bool any_pair_budget_expired = false;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const std::size_t leg_index = static_cast<std::size_t>(leg);
        const double lift_clearance_m =
            feasibility != nullptr
                ? feasibility->lift_clearance_m[leg_index]
                : supportPolygonClearanceExcludingLeg(
                    liftoff_support, leg, margin_need, config_.support_inset_m);
        bool can_lift =
            feasibility != nullptr
                ? feasibility->safe_to_lift[leg_index]
                : (lift_clearance_m >= 0.0 && !emergency_tilt_hold);

        bool pair_gate_active = false;
        if (membership_screen) {
            const int partner = contralateralSameRowPartner(leg);
            const bool partner_pending =
                partner >= 0 && support.pending_receiver[static_cast<std::size_t>(partner)];
            any_pending_receiver = any_pending_receiver || support.pending_receiver[leg_index];
            if (partner_pending) {
                pair_gate_active = true;
                if (pending_pair_hold_ticks_[leg_index] < max_pair_hold_ticks) {
                    ++pending_pair_hold_ticks_[leg_index];
                    can_lift = false;
                } else {
                    // Bound expired: do not silently clear the hold. Keep the lift blocked and
                    // request an explicit cadence freeze below.
                    can_lift = false;
                    any_pair_budget_expired = true;
                }
            } else {
                pending_pair_hold_ticks_[leg_index] = 0;
            }
        } else {
            pending_pair_hold_ticks_[leg_index] = 0;
        }

        can_lift = can_lift && safety.leg_enabled[leg_index];
        gait.support_liftoff_clearance_m[leg_index] = lift_clearance_m;
        gait.support_liftoff_safe_to_lift[leg_index] = can_lift;
        // A raw contact at the start of a planned swing is normal: the leg must first receive
        // swing kinematics before that contact can disappear. Holding every contact-backed swing
        // leg here creates a liftoff deadlock and lets only incidental contact flicker start a step.
        // The clearance test already accounts for removing this leg from the support polygon, so
        // allow the normal BodyController contact-grace path whenever that removal is safe.
        // The support gate is intentionally local to the stance-to-swing boundary. Applying it
        // throughout the cycle makes one transient blocked decision overwrite the remainder of
        // swing and prevents the contact-grace path from ever commanding liftoff.
        const double phase = clamp01(gait.phase[leg_index]);
        const bool in_liftoff_window =
            phase >= std::max(0.0, duty - gate_span) &&
            phase <= std::min(1.0, duty + gate_span);
        // Batch F: while a contralateral pending receiver is designated, extend the hold past
        // the default ±gate window up to one swing-slot tick budget (not uncapped).
        const bool in_extended_pair_window =
            membership_screen && pair_gate_active &&
            phase >= std::max(0.0, duty - gate_span) &&
            phase <= std::min(1.0, duty + std::max(gate_span, 1.0 - duty));
        gait.stability_hold_stance[leg_index] =
            !disableStabilityHolds() &&
            (emergency_tilt_hold ||
             ((in_liftoff_window || in_extended_pair_window) && !can_lift));
    }

    // The release check stays at the stance-to-swing boundary. Once a foot
    // leaves the ground it keeps its flight, even if it touches during descent.
    std::array<bool, kNumLegs> departing{};
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (!support.observations_available || !liftoff_support.effective_support[leg] ||
            gait.phase[leg] < duty) {
            pending_group_release_[leg] = false;
            approved_group_release_[leg] = false;
            continue;
        }
        const bool individually_approved = gait.phase[leg] <= duty + gate_span &&
            gait.support_liftoff_safe_to_lift[leg];
        departing[leg] = individually_approved || pending_group_release_[leg];
        if (!departing[leg] && approved_group_release_[leg]) {
            // This release has been issued but still carries contact. Other
            // departures cannot count on the foot remaining under load.
            liftoff_support.effective_support[leg] = false;
        }
    }
    const double required = feasibility != nullptr
        ? feasibility->liftoff_required_margin_m
        : std::max(0.0, margin_need + config_.support_inset_m);
    auto remaining_supports = std::count(liftoff_support.effective_support.begin(),
                                         liftoff_support.effective_support.end(), true);
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (!departing[leg]) continue;
        if (gait.support_liftoff_safe_to_lift[leg]) {
            const double clearance = supportPolygonClearanceExcludingLeg(liftoff_support, leg, required, 0.0);
            gait.support_liftoff_clearance_m[leg] = clearance;
            gait.support_liftoff_safe_to_lift[leg] = remaining_supports > 3 && clearance >= 0.0;
        }
        if (gait.support_liftoff_safe_to_lift[leg]) {
            liftoff_support.effective_support[leg] = false;
            --remaining_supports;
            approved_group_release_[leg] = true;
            pending_group_release_[leg] = false;
        } else {
            approved_group_release_[leg] = false;
            pending_group_release_[leg] = true;
            if (!disableStabilityHolds()) gait.stability_hold_stance[leg] = true;
        }
    }

    if (!membership_screen || !any_pending_receiver) {
        pending_receiver_budget_freeze_ = false;
    } else if (any_pair_budget_expired) {
        pending_receiver_budget_freeze_ = true;
    }
    if (membership_screen && pending_receiver_budget_freeze_) {
        // Explicit recovery on hold-budget expiry: stand-in-place cadence freeze, not a silent
        // window release while the designated receiver is still pending.
        gait.step_length_m = 0.0;
        gait.stride_phase_rate_hz.value = 0.0;
        gait.in_stance.fill(true);
        if (!disableStabilityHolds()) {
            gait.stability_hold_stance.fill(true);
        }
    }

    const bool no_leg_safe_to_lift = std::none_of(
        gait.support_liftoff_safe_to_lift.begin(),
        gait.support_liftoff_safe_to_lift.end(),
        [](const bool safe) { return safe; });
    const bool sparse_support = support.support_count <= 2;
    const bool severe_margin_loss = gait.static_stability_margin_m <= -0.50;
    if (!disableStabilityHolds() &&
        high_activity_command &&
        gait.static_stability_margin_m <= 0.0 &&
        no_leg_safe_to_lift &&
        (sparse_support || severe_margin_loss || emergency_tilt_hold)) {
        // Once the current support polygon is already invalid, continuing to alternate tripod
        // memberships can kick the body into a tip before the outer safety loop reacts. Treat the
        // gait as a pure recovery stance until the support margin recovers instead of preserving
        // the nominal walk phase split.
        gait.in_stance.fill(true);
        gait.stability_hold_stance.fill(true);
        gait.step_length_m = 0.0;
        gait.stride_phase_rate_hz.value = 0.0;
    }
}
