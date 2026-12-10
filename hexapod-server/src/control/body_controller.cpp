#include "body_controller.hpp"

#include "body_pose_controller.hpp"
#include "locomotion_stability.hpp"
#include "support_assessment.hpp"
#include "wave_swing_execution.hpp"
#include "support_exchange_preview.hpp"
#include "ground_recovery_descent.hpp"
#include "foot_terrain.hpp"
#include "contact_foot_response.hpp"
#include "foot_planners.hpp"
#include "foot_reachability.hpp"
#include "gait_scheduler.hpp"
#include "leg_fk.hpp"
#include "leg_ik.hpp"
#include "motion_intent_utils.hpp"
#include "native_foot_tracking_screen.hpp"
#include "measured_handoff_path.hpp"
#include "body_foothold_planner.hpp"
#include "requested_motion_change.hpp"
#include "servo_dynamics_clamp.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

BodyController::BodyController(control_config::GaitConfig gait_cfg,
                               control_config::FootTerrainConfig foot_terrain_cfg,
                               control_config::LocomotionCommandConfig loco_cfg)
    : foot_estimator_blend_(std::clamp(gait_cfg.foot_estimator_blend, 0.0, 1.0)),
      native_motion_tracking_(loco_cfg),
      native_height_response_(loco_cfg.filter_time_constant_s),
      foot_terrain_cfg_(foot_terrain_cfg) {}

std::array<WaveSwingSlotClaim, kNumLegs> BodyController::waveSwingSlotClaims() const {
    std::array<WaveSwingSlotClaim, kNumLegs> claims{};
    for (std::size_t leg = 0; leg < claims.size(); ++leg) {
        const auto& execution = swing_execution_[leg];
        if (execution.plan) claims[leg] = {execution.start_us, execution.plan->duration_s};
    }
    return claims;
}

void BodyController::reset() {
    native_motion_tracking_.reset();
    native_height_response_.reset();
    native_height_reference_.reset();
    height_hold_integral_m_ = 0.0;
    last_intent_timestamp_us_ = TimePointUs{};
    last_traced_swing_phase_.fill(std::nullopt);
    landing_handoffs_.fill(LandingHandoff{});
    tripod_touchdown_anchors_.fill({});
    tripod_support_anchor_ = {};
    tripod_return_heights_ = {};
    tripod_travel_previews_ = {};
    tripod_handoff_started_us_ = 0;
    inherited_wave_swing_leg_ = -1;
    inherited_wave_descent_us_ = 0;
    swing_execution_.fill(SwingExecution{});
    stance_exit_previews_.fill(std::nullopt);
    exchange_contact_history_.fill({});
    last_exchange_preview_us_ = 0;
    support_retention_ = {};
    paired_handoff_ = {};
    support_ascent_ = {};
    recovering_late_receiver_ = false;
    stance_unload_started_us_.fill(0);
    wave_load_transfers_.fill({});
    wave_transfer_receivers_.fill(false);
    wave_exchange_donor_ = -1;
    wave_support_shift_world_ = {};
    wave_support_shift_goal_world_ = {};
    previous_wave_duty_.reset();
    wave_receiving_group_.reset();
    wave_exchange_window_.reset();
    measured_handoff_ = {};
    wave_standby_feet_.fill({});
    wave_alternate_evidence_ = {};
    wave_stance_handbacks_.fill({});
    wave_support_load_sample_ = 0;
    wave_load_feedback_ = {};
    wave_load_handback_receivers_ = 0;
    wave_following_booking_.reset();
    wave_following_preload_sample_ = 0;
    have_stance_pos_.fill(false);
    latched_stance_pos_.fill(Vec3{});
    latched_plant_pos_.fill(Vec3{});
    latched_stroke_l_m_.fill(0.0);
    last_planned_stance_.fill(false);
    last_stroke_clamp_hit_.fill(false);
    last_workspace_xy_hit_.fill(false);
    have_last_clamped_stance_.fill(false);
    last_clamped_stance_body_.fill(Vec3{});
    committed_swing_plan_.fill(SwingPlanCommit{});
    delayed_swing_start_tau_.fill(0.0);
    issued_swing_entries_.fill(std::nullopt);
    tripod_swing_start_.fill(std::nullopt);
    had_wave_support_reservation_ = false;
    flight_touchdowns_.fill(std::nullopt);
    wave_held_swing_ = {};
    previous_walking_gait_.reset();
    wave_entered_from_walk_ = false;
    last_emitted_target_.fill(Vec3{});
    have_last_emitted_target_.fill(false);
    have_support_foot_world_z_.fill(false);
    have_support_contact_world_xy_.fill(false);
    last_r2_swing_decomp_ = {};
    stand_untilt_ticks_ = 0;
    stand_untilt_stop_owned_ = false;
    wave_receiver_squat_m_ = 0.0;
    wave_body_overshoot_bleed_m_ = 0.0;
}

namespace {

/**
 * Opt-in screen, **default off and rejected** (leftover §3.15). Commits one swing
 * plan per swing instead of re-resolving it every control sample, and bounds the
 * emitted Cartesian step to the leg's actuator envelope.
 *
 * It does what it claims: swing commanded foot speed p99 falls 8.70 -> 0.735 m/s
 * and no sample steps more than 3.7 mm. It still regressed every screen (isolated
 * reverse 4/5 -> 1/5, sequential 3/5 -> 0/5), and drag stayed at 76-82%. Making
 * the commanded path feasible therefore did not free the dragging legs in that
 * screen. A later accepted-step motor trace found no torque-envelope clipping
 * in ordinary forward travel; that earlier peak alone does not establish a
 * general servo-torque bottleneck.
 */
bool swingPlanCommitEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_SWING_PLAN_COMMIT");
        return value != nullptr && value[0] != '\0' && std::string{value} != "0";
    }();
    return enabled;
}

} // namespace

const SwingPlanCommit& BodyController::commitSwingPlan(const std::size_t leg_index,
                                                      const RobotState& est,
                                                      const BodyTwist& nominal_body,
                                                      const SwingFootInputs& in) {
    SwingPlanCommit& plan = committed_swing_plan_[leg_index];
    if (!plan.valid || !swingPlanCommitEnabled()) {
        plan = resolveSwingPlan(est, nominal_body, in);
    }
    return plan;
}

namespace {

/**
 * Cartesian output rate bound. A joint driven at `fraction · no-load speed` still
 * has torque left to accelerate the link, unlike the existing per-joint clamp at
 * 100% of no-load; `fraction · ω_noload · r` is the foot speed that buys. The
 * planner's own commanded speed wins when it is larger, so a legitimately fast
 * swing is never throttled — only steps that the trajectory itself did not ask
 * for are.
 */
constexpr double kFootEnvelopeNoLoadFraction = 0.5;
constexpr double kPlannerSpeedMargin = 1.5;
constexpr double kMinFootLeverArmM = 0.05;

constexpr double kNominalReachFraction = 0.55;
constexpr double kReachMarginM = 0.005;
constexpr double kFootReachInsetM = foot_reachability::kPlanningInsetM;
constexpr double kBodyHeightHoldGain = 1.0;
constexpr double kBodyHeightHoldMaxAdjustM = 0.120;
constexpr double kStaticBodyHeightPullDownMaxM = 0.020;
constexpr double kBodyHeightHoldIntegralGain = 0.02;  // leaky extra-support term for persistent compliance sag
constexpr double kBodyHeightHoldIntegralCapM = 0.020; // cap extra support so the chassis does not chase large transients
constexpr double kBodyHeightHoldIntegralDecay = 0.99;     // per-step decay when body is near commanded
constexpr double kBodyHeightHoldIntegralDecayFast = 0.93; // fast decay when body is above commanded (~250 ms to clear)
constexpr double kBodyHeightHoldIntegralFastUnwindGapM = 0.002;
// Walk cyclic sag at production 0.14 m requests more than 12 mm of hold
// (slow-fwd min ~20 mm, WAVE min ~35 mm) while the governor stays at command.
constexpr double kBodyHeightHoldMaxEffectiveMarginM = 0.040;
constexpr double kTerrainBlendMinScale = 0.35;
constexpr double kTerrainBlendSagScale = 0.65;
constexpr int kR2SwingDumpLeg = 2;
constexpr std::size_t kSwingPlannerDumpMaxSamples = 256;

void writeJsonVec3(std::ostream& out, const Vec3& v) {
    out << '[' << v.x << ',' << v.y << ',' << v.z << ']';
}

struct SwingPlannerDumpSample {
    double phase{0.0};
    double duty_factor{0.0};
    bool in_stance{false};
    SwingFootInputs sw{};
    Vec3 twist_linear_mps{};
    Vec3 twist_angular_radps{};
    bool est_valid{false};
    bool est_has_body_twist{false};
    Vec3 est_linear_mps{};
    Vec3 est_angular_radps{};
    Vec3 planned_pre_rot{};
    Vec3 target_clamped{};
};

struct SwingPlannerDumpState {
    bool decided{false};
    bool active{false};
    bool written{false};
    std::string path{};
    std::vector<SwingPlannerDumpSample> samples{};
};

SwingPlannerDumpState& swingPlannerDumpState() {
    static SwingPlannerDumpState state;
    return state;
}

void writeSwingPlannerDumpFile(SwingPlannerDumpState& state) {
    if (!state.active || state.path.empty() || state.samples.empty()) {
        return;
    }
    std::ofstream out(state.path, std::ios::out | std::ios::trunc);
    if (!out) {
        std::cerr << "[swing-planner-dump] failed path=" << state.path << '\n';
        state.written = true;
        state.active = false;
        return;
    }
    out << std::setprecision(17);
    out << "{\"schema_version\":1,\"kind\":\"swing_planner_dump\",\"leg\":" << kR2SwingDumpLeg
        << ",\"samples\":[";
    for (std::size_t i = 0; i < state.samples.size(); ++i) {
        const SwingPlannerDumpSample& s = state.samples[i];
        if (i != 0) {
            out << ',';
        }
        out << "{\"phase\":" << s.phase
            << ",\"duty_factor\":" << s.duty_factor
            << ",\"in_stance\":" << (s.in_stance ? "true" : "false")
            << ",\"tau01\":" << s.sw.tau01
            << ",\"swing_span\":" << s.sw.swing_span
            << ",\"f_hz\":" << s.sw.f_hz
            << ",\"step_length_m\":" << s.sw.step_length_m
            << ",\"swing_height_m\":" << s.sw.swing_height_m
            << ",\"stance_lookahead_s\":" << s.sw.stance_lookahead_s
            << ",\"static_stability_margin_m\":" << s.sw.static_stability_margin_m
            << ",\"swing_time_ease_01\":" << s.sw.swing_time_ease_01
            << ",\"cmd_accel_body_x_mps2\":" << s.sw.cmd_accel_body_x_mps2
            << ",\"cmd_accel_body_y_mps2\":" << s.sw.cmd_accel_body_y_mps2
            << ",\"anchor\":";
        writeJsonVec3(out, s.sw.anchor);
        out << ",\"stance_end\":";
        writeJsonVec3(out, s.sw.stance_end);
        out << ",\"v_liftoff_body\":";
        writeJsonVec3(out, s.sw.v_liftoff_body);
        out << ",\"twist_linear_mps\":";
        writeJsonVec3(out, s.twist_linear_mps);
        out << ",\"twist_angular_radps\":";
        writeJsonVec3(out, s.twist_angular_radps);
        out << ",\"est_valid\":" << (s.est_valid ? "true" : "false")
            << ",\"est_has_body_twist\":" << (s.est_has_body_twist ? "true" : "false")
            << ",\"est_linear_mps\":";
        writeJsonVec3(out, s.est_linear_mps);
        out << ",\"est_angular_radps\":";
        writeJsonVec3(out, s.est_angular_radps);
        out << ",\"planned_pre_rot\":";
        writeJsonVec3(out, s.planned_pre_rot);
        out << ",\"target_clamped\":";
        writeJsonVec3(out, s.target_clamped);
        out << '}';
    }
    out << "]}\n";
    if (state.samples.size() == 1) {
        std::cerr << "[swing-planner-dump] path=" << state.path << '\n';
    }
}

void maybeRecordR2SwingPlannerDump(
    int leg,
    bool swinging,
    const GaitState& gait,
    const SwingFootInputs& sw,
    const BodyTwist& kinematic_twist,
    const RobotState& kinematic_est,
    const Vec3& planned_pre_rot,
    const Vec3& target_clamped) {
    if (leg != kR2SwingDumpLeg || !swinging) {
        return;
    }
    SwingPlannerDumpState& state = swingPlannerDumpState();
    if (state.written) {
        return;
    }
    if (!state.decided) {
        state.decided = true;
        const char* path = std::getenv("HEXAPOD_SWING_PLANNER_DUMP_PATH");
        if (path == nullptr || path[0] == '\0') {
            return;
        }
        std::ifstream exists(path);
        if (exists.good()) {
            state.written = true;
            std::cerr << "[swing-planner-dump] skip existing path=" << path << '\n';
            return;
        }
        state.active = true;
        state.path = path;
        state.samples.reserve(kSwingPlannerDumpMaxSamples);
    }
    if (!state.active) {
        return;
    }
    SwingPlannerDumpSample sample;
    sample.phase = gait.phase[static_cast<std::size_t>(kR2SwingDumpLeg)];
    sample.duty_factor = gait.duty_factor;
    sample.in_stance = gait.in_stance[static_cast<std::size_t>(kR2SwingDumpLeg)];
    sample.sw = sw;
    sample.twist_linear_mps = kinematic_twist.linear_mps;
    sample.twist_angular_radps = kinematic_twist.angular_radps;
    sample.est_valid = kinematic_est.valid;
    sample.est_has_body_twist = kinematic_est.has_body_twist_state;
    if (kinematic_est.has_body_twist_state) {
        sample.est_linear_mps = kinematic_est.body_twist_state.body_trans_mps.raw();
        sample.est_angular_radps = kinematic_est.body_twist_state.twist_vel_radps.raw();
    }
    sample.planned_pre_rot = planned_pre_rot;
    sample.target_clamped = target_clamped;
    state.samples.push_back(sample);
    writeSwingPlannerDumpFile(state);
    if (state.samples.size() >= kSwingPlannerDumpMaxSamples) {
        state.written = true;
        state.active = false;
    }
}

double fusionTrustScale(const RobotState& est) {
    if (!est.has_fusion_diagnostics) {
        return 1.0;
    }
    return std::clamp(est.fusion.model_trust, 0.20, 1.0);
}

bool clampPlanarStrokeFromPlant(const Vec3& plant, const double stroke_l_m, Vec3& p) {
    if (!(stroke_l_m > 0.0)) {
        return false;
    }
    const double dx = p.x - plant.x;
    const double dy = p.y - plant.y;
    const double r = std::hypot(dx, dy);
    if (r <= stroke_l_m || r < 1e-12) {
        return false;
    }
    const double scale = stroke_l_m / r;
    p.x = plant.x + dx * scale;
    p.y = plant.y + dy * scale;
    return true;
}

/// Screen scale on the body-height hold; unset or invalid keeps production 1.0.
double heightHoldScale() {
    static const double scale = [] {
        const char* value = std::getenv("HEXAPOD_HEIGHT_HOLD_SCALE");
        if (value == nullptr || value[0] == '\0') {
            return 1.0;
        }
        char* end = nullptr;
        const double parsed = std::strtod(value, &end);
        if (end == value || *end != '\0' || !std::isfinite(parsed) || parsed < 0.0
            || parsed > 1.0) {
            return 1.0;
        }
        return parsed;
    }();
    return scale;
}

double terrainBlendScaleForHeightHold(const double height_hold_m) {
    const double hold_ratio = std::clamp(height_hold_m / std::max(kBodyHeightHoldMaxAdjustM, 1e-6), 0.0, 1.0);
    return std::clamp(1.0 - kTerrainBlendSagScale * hold_ratio, kTerrainBlendMinScale, 1.0);
}

bool delayedSwingRateTraceEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_WAVE_DELAYED_SWING_RATE_TRACE");
        return value != nullptr && value[0] != '\0' && std::string{value} != "0";
    }();
    return enabled;
}

BodyTwist legacyKinematicTwistFromServerBody(const BodyTwist& server_body_twist) {
    // Geometry, commands and estimator state now share the canonical server
    // body frame.  Retain this boundary function so older call sites stay
    // explicit and future hardware-frame adapters have one insertion point.
    return server_body_twist;
}

} // namespace

namespace body_controller_detail {

double updateBodyHeightHoldIntegralM(const double current_integral_m,
                                     const double commanded_body_height_m,
                                     const bool has_measured_body_height,
                                     const double measured_body_height_m) {
    double integral_m = std::clamp(current_integral_m, 0.0, kBodyHeightHoldIntegralCapM);
    if (!has_measured_body_height || !std::isfinite(measured_body_height_m)) {
        return integral_m * kBodyHeightHoldIntegralDecay;
    }

    const double height_error_m = commanded_body_height_m - measured_body_height_m; // positive = sagging
    if (height_error_m > 1e-4) {
        // Stale-integral fast-unwind: fires only when the body is already very close to the
        // commanded height (error < 2 mm) but the integral has accumulated far
        // more than the current error requires.  This drains leftover correction that built
        // up during a previous gait phase without fighting the integrator when the body is
        // still actively sagging.
        const bool stale_transition_hold =
            (integral_m - height_error_m) > kBodyHeightHoldIntegralFastUnwindGapM &&
            height_error_m < kBodyHeightHoldIntegralFastUnwindGapM;
        if (stale_transition_hold) {
            return integral_m * kBodyHeightHoldIntegralDecayFast;
        }
        return std::clamp(
            integral_m * kBodyHeightHoldIntegralDecay +
                kBodyHeightHoldIntegralGain * height_error_m,
            0.0,
            kBodyHeightHoldIntegralCapM);
    }
    if (height_error_m < -1e-4) {
        return integral_m * kBodyHeightHoldIntegralDecayFast;
    }
    return integral_m * kBodyHeightHoldIntegralDecay;
}

double bodyHeightHoldOffsetM(const RobotState& est,
                             const double commanded_body_height_m,
                             const bool correct_static_overshoot) {
    if (!est.has_body_twist_state) {
        return 0.0;
    }
    const double measured_body_height_m = est.body_twist_state.body_trans_m.z;
    if (!std::isfinite(measured_body_height_m)) {
        return 0.0;
    }

    const double height_error_m = commanded_body_height_m - measured_body_height_m;
    if (height_error_m < 0.0) {
        // A stationary stance can settle above its requested height because the
        // compliant joint equilibrium and spherical feet do not reproduce the
        // unloaded IK pose exactly. Close that steady-state error in STAND only;
        // applying downward feedback during a moving gait would deepen its
        // cyclic support dips.
        return correct_static_overshoot
            ? std::clamp(
                  kBodyHeightHoldGain * height_error_m,
                  -kStaticBodyHeightPullDownMaxM,
                  0.0)
            : 0.0;
    }

    // Height hold should follow the measured body height directly. Fusion trust is useful for
    // resync decisions, but it should not dilute the stance correction that keeps the chassis up.
    return std::clamp(
        kBodyHeightHoldGain * height_error_m, 0.0, kBodyHeightHoldMaxAdjustM);
}

double walkTiltCorrectionRad(const double measured_rad, const double pose_rad, const double trust_scale) {
    constexpr double kTiltFeedbackGain = 0.24;
    constexpr double kTiltFeedbackMaxRad = 0.24;
    if (!std::isfinite(measured_rad) || !std::isfinite(pose_rad) || !std::isfinite(trust_scale)) {
        return 0.0;
    }
    const double error = measured_rad - pose_rad;
    return std::clamp(-kTiltFeedbackGain * trust_scale * error, -kTiltFeedbackMaxRad, kTiltFeedbackMaxRad);
}

double updateWaveReceiverSquatM(const double previous_m,
                                const bool window_open,
                                const double body_overshoot_m,
                                const double saturated_gap_m,
                                const double dt_s) {
    if (!window_open) {
        return 0.0;
    }
    constexpr double kOvershootFloorM = 0.002;
    constexpr double kMaxSquatM = 0.020;
    constexpr double kMaxRateMps = 0.40;
    double desired = 0.0;
    if (body_overshoot_m > kOvershootFloorM && saturated_gap_m > 0.0) {
        desired = std::min(body_overshoot_m, saturated_gap_m);
    }
    desired = std::clamp(desired, 0.0, kMaxSquatM);
    const double previous = std::clamp(previous_m, 0.0, kMaxSquatM);
    const double max_step = dt_s > 0.0 ? kMaxRateMps * dt_s : 0.002;
    const double delta = std::clamp(desired - previous, -max_step, max_step);
    return std::clamp(previous + delta, 0.0, kMaxSquatM);
}

int soleSaturatedReceiver(const std::array<bool, kNumLegs>& saturated) {
    int found = -1;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (!saturated[static_cast<std::size_t>(leg)]) {
            continue;
        }
        if (found >= 0) {
            return -1;
        }
        found = leg;
    }
    return found;
}

double updateBodyOvershootBleedM(const double previous_m,
                                  const bool screen_active,
                                  const bool wave_gait,
                                  const double body_overshoot_m,
                                  const double dt_s) {
    if (!screen_active) {
        return 0.0;
    }
    constexpr double kOvershootGateM = 0.010;
    constexpr double kMaxBleedM = 0.020;
    constexpr double kBleedRateMps = 0.005;
    double desired = 0.0;
    if (wave_gait && body_overshoot_m > kOvershootGateM) {
        desired = -std::min(body_overshoot_m, kMaxBleedM);
    }
    const double previous = std::clamp(previous_m, -kMaxBleedM, 0.0);
    const double max_step = (dt_s > 0.0 ? dt_s : 0.005) * kBleedRateMps;
    const double delta = std::clamp(desired - previous, -max_step, max_step);
    return std::clamp(previous + delta, -kMaxBleedM, 0.0);
}

bool waveReceiverSquatAppliesToFoot(const int leg,
                                   const int saturated_receiver,
                                   const bool foot_in_contact,
                                   const bool commanded_below_last_contact) {
    if (!foot_in_contact || !commanded_below_last_contact) {
        return false;
    }
    const int partner = contralateralSameRowPartner(saturated_receiver);
    return partner >= 0 && leg == partner;
}

DelayedSwingRateEstimate delayedSwingRateEstimate(
    const swing_trajectory::SwingPlanCommit& plan,
    const HexapodGeometry& geometry,
    const int leg,
    const Mat3& body_rotation,
    const double landing_delta_z,
    const bool ease_liftoff,
    const std::array<double, kJointsPerLeg>& joint_bias_rad) {
    DelayedSwingRateEstimate estimate{};
    if (leg < 0 || leg >= kNumLegs || !(plan.f_hz > 0.0) || !(plan.swing_span > 0.0) || !plan.valid) {
        return estimate;
    }
    estimate.available_s = plan.swing_span / plan.f_hz;

    constexpr int kSamples = 21;
    estimate.samples = kSamples;
    LegIK ik(geometry);
    RobotState est{};
    SafetyState safety{};
    double previous[kJointsPerLeg]{};
    bool have_previous = false;
    double required_s = 0.0;
    for (int sample = 0; sample < kSamples; ++sample) {
        const double tau = static_cast<double>(sample) / static_cast<double>(kSamples - 1);
        Vec3 foot{};
        Vec3 velocity{};
        evalSwingPlan(plan, tau, foot, velocity, ease_liftoff);
        const double blend = tau * tau * (3.0 - 2.0 * tau);
        foot.z += blend * landing_delta_z;
        foot = body_rotation * foot;
        foot = foot_reachability::clampFootPositionBody(geometry.legGeometry[leg], foot);

        LegTargets targets{};
        targets.feet[static_cast<std::size_t>(leg)].pos_body_m = foot;
        const JointTargets joints = ik.solve(est, targets, safety);
        double q[kJointsPerLeg]{};
        for (int joint = 0; joint < kJointsPerLeg; ++joint) {
            q[joint] = joints.leg_states[leg].joint_state[joint].pos_rad.value + joint_bias_rad[static_cast<std::size_t>(joint)];
            if (!std::isfinite(q[joint])) {
                return estimate;
            }
        }
        if (have_previous) {
            double segment_s = 0.0;
            int segment_joint = -1;
            for (int joint = 0; joint < kJointsPerLeg; ++joint) {
                const double delta = q[joint] - previous[joint];
                estimate.joint_travel_rad[joint] += std::abs(delta);
                const ServoJointDynamics& dynamics = geometry.legGeometry[leg].servoDynamics[joint];
                const double vmax = delta >= 0.0
                    ? dynamics.positive_direction.vmax_radps
                    : dynamics.negative_direction.vmax_radps;
                if (vmax > 0.0) {
                    const double joint_s = std::abs(delta) / vmax;
                    if (joint_s >= segment_s) {
                        segment_s = joint_s;
                        segment_joint = joint;
                    }
                }
            }
            required_s += segment_s;
            if (segment_s >= estimate.max_segment_s) {
                estimate.max_segment_s = segment_s;
                estimate.max_segment_joint = segment_joint;
            }
        }
        for (int joint = 0; joint < kJointsPerLeg; ++joint) {
            previous[joint] = q[joint];
        }
        have_previous = true;
    }
    if (!std::isfinite(required_s)) {
        return estimate;
    }
    estimate.required_s = required_s;
    estimate.ratio = required_s / estimate.available_s;
    estimate.finite = std::isfinite(estimate.ratio);
    return estimate;
}

} // namespace body_controller_detail

bool waveSwingSupportCoversSlotNow(const RobotState& est,
                                   const MotionIntent& intent,
                                   const GaitState& gait,
                                   const SafetyState& safety,
                                   int leg) {
    if (leg < 0 || leg >= kNumLegs || !safety.leg_enabled[leg] ||
        gait.stability_hold_stance[leg] || !est.has_body_twist_state) {
        return false;
    }
    const double tilt = std::hypot(est.body_twist_state.twist_pos_rad.x,
                                   est.body_twist_state.twist_pos_rad.y);
    auto support = assessSupportState(est, intent, gait, geometry_config::activeHexapodGeometry(), safety);
    if (!support.observations_available) {
        return false;
    }
    int others = 0;
    for (int index = 0; index < kNumLegs; ++index) {
        if (index == leg || !safety.leg_enabled[index] || !est.foot_contacts[index]) {
            continue;
        }
        if (gait.in_stance[index] || gait.stability_hold_stance[index]) {
            ++others;
        }
    }
    const LocomotionStabilityConfig policy{};
    const double margin = policy.min_margin_required_m + std::clamp(0.04 * tilt, 0.0, 0.05);
    const double clearance = supportPolygonClearanceExcludingLeg(
        support, leg, margin, policy.support_inset_m);
    return waveSwingSupportCoversSlot(others, clearance, tilt, true, false);
}

std::array<Vec3, kNumLegs> computeNominalStance(const HexapodGeometry& geometry, double body_height_m) {
    std::array<Vec3, kNumLegs> nominal{};
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const LegGeometry& leg_geo = geometry.legGeometry[leg];
        const double femur_tibia_reach =
            std::max(0.0, leg_geo.femurLength.value + leg_geo.tibiaLength.value - kReachMarginM);
        const double desired_rho = kNominalReachFraction * (leg_geo.femurLength.value + leg_geo.tibiaLength.value);

        const double desired_foot_z_body = -body_height_m;
        double foot_z_in_leg_frame = desired_foot_z_body - leg_geo.bodyCoxaOffset.z;
        if (std::abs(foot_z_in_leg_frame) > femur_tibia_reach) {
            foot_z_in_leg_frame = std::copysign(femur_tibia_reach, foot_z_in_leg_frame);
        }

        const double max_rho =
            std::sqrt(std::max(0.0, femur_tibia_reach * femur_tibia_reach - foot_z_in_leg_frame * foot_z_in_leg_frame));
        const double rho = std::min(desired_rho, max_rho);
        const Vec3 neutral_leg_frame{leg_geo.coxaLength.value + rho, 0.0, foot_z_in_leg_frame};
        const Mat3 body_from_leg = bodyFromLegFrame(leg_geo);
        nominal[leg] = leg_geo.bodyCoxaOffset + (body_from_leg * neutral_leg_frame);
    }
    // Batch B2: default-off tiny middle/front shift from the 0.14 m reach map.
    // Front nominal has only ~2 mm travel in -X (forward stance stroke); nudge
    // front +X (aft) and middle/front medially. Rear unchanged.
    static const bool nominal_stance_shift = [] {
        const char* value = std::getenv("HEXAPOD_NOMINAL_STANCE_SHIFT_SCREEN");
        return value && std::string{value} == "1";
    }();
    if (nominal_stance_shift) {
        constexpr double kMiddleMedialM = 0.008;
        constexpr double kFrontMedialM = 0.005;
        constexpr double kFrontAftM = 0.005; // +X in body frame (rearward)
        for (int leg : {2, 3}) {
            const double sign_y = (nominal[static_cast<std::size_t>(leg)].y >= 0.0) ? 1.0 : -1.0;
            nominal[static_cast<std::size_t>(leg)].y -= sign_y * kMiddleMedialM;
        }
        for (int leg : {4, 5}) {
            const double sign_y = (nominal[static_cast<std::size_t>(leg)].y >= 0.0) ? 1.0 : -1.0;
            nominal[static_cast<std::size_t>(leg)].y -= sign_y * kFrontMedialM;
            nominal[static_cast<std::size_t>(leg)].x += kFrontAftM;
        }
        for (int leg : {2, 3, 4, 5}) {
            nominal[static_cast<std::size_t>(leg)] = foot_reachability::clampFootPositionBody(
                geometry.legGeometry[leg], nominal[static_cast<std::size_t>(leg)], kFootReachInsetM);
        }
    }
    return nominal;
}

std::array<Vec3, kNumLegs> BodyController::nominalStance(double body_height_m) const {
    return computeNominalStance(geometry_, body_height_m);
}

LegTargets BodyController::update(const RobotState& est,
                                  const MotionIntent& intent,
                                  const GaitState& gait,
                                  const SafetyState& safety,
                                  const BodyTwist& cmd_twist,
                                  const LocalMapSnapshot* terrain_snapshot,
                                  const std::array<LegContactDecision, kNumLegs>* contact_modes,
                                  const JointTargets* issued_targets,
                                  double command_dt_s,
                                  const TripodExchangeTargets* tripod_exchange,
                                  WaveStepExecutor* wave_step,
                                  const std::array<bool, kNumLegs>* deferred_exchange,
                                  bool allow_independent_wave_fit,
                                  TripodReturnPolicy return_policy,
                                  const RobotState* raw_sim_sample,
                                  bool search_wave_pair_order,
                                  bool hold_planar_body,
                                  const std::array<std::optional<FootTarget>, kNumLegs>* wave_capture_stance,
                                  const WaveEntryBooking* wave_entry_booking) {
    LegTargets out{};
    released_held_feet_ = {};
    tripod_travel_previews_ = {};
    if (!tripod_exchange) {
        tripod_support_anchor_ = {};
        tripod_return_heights_ = {};
    }
    out.timestamp_us = now_us();
    last_stroke_clamp_hit_.fill(false);
    last_workspace_xy_hit_.fill(false);
    last_r2_swing_decomp_ = {};

    // Keep differential motion conversion explicit at the kinematic boundary.
    const BodyTwist kinematic_twist = legacyKinematicTwistFromServerBody(cmd_twist);
    RobotState kinematic_est = est;
    if (kinematic_est.has_body_twist_state) {
        BodyTwist measured_server{};
        measured_server.linear_mps = kinematic_est.body_twist_state.body_trans_mps.raw();
        measured_server.angular_radps = kinematic_est.body_twist_state.twist_vel_radps.raw();
        const BodyTwist measured_kinematic = legacyKinematicTwistFromServerBody(measured_server);
        kinematic_est.body_twist_state.body_trans_mps = measured_kinematic.linear_mps;
        kinematic_est.body_twist_state.twist_vel_radps = measured_kinematic.angular_radps;
    }

    // Pose shaping and differential foot motion share the canonical server frame.
    // Keep the adapter call so a future hardware-frame map has one insertion point.
    const PlanarMotionCommand cmd = planarMotionFromCommandTwist(cmd_twist);
    const bool walking =
        (intent.requested_mode == RobotMode::WALK) &&
        !safety.inhibit_motion &&
        !safety.torque_cut;
    static const bool traceFootholdReach = [] {
        const char* value = std::getenv("HEXAPOD_FOOTHOLD_REACH_TRACE");
        return value != nullptr && value[0] != '\0' && value[0] != '0';
    }();
    static const bool traceTripodTravel = [] {
        const char* value = std::getenv("HEXAPOD_TRIPOD_TRAVEL_AUDIT");
        return value && std::string_view(value) == "1";
    }();
    static const std::uint64_t issuedTripodStartAtUs = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_TRIPOD_ISSUED_START");
        std::uint64_t parsed = 0;
        if (value) {
            const char* end = value + std::strlen(value);
            const auto result = std::from_chars(value, end, parsed);
            if (result.ec == std::errc{} && result.ptr == end) return parsed;
        }
        return std::uint64_t{0};
    }();
    static const bool issuedTripodLiftFirst = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_TRIPOD_ISSUED_LIFT_FIRST");
        return value && std::string_view(value) == "1";
    }();
    static const bool issuedTripodEntryPhaseHold = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_TRIPOD_ENTRY_PHASE_HOLD");
        return value && std::string_view(value) == "1";
    }();
    static const bool issuedTripodFlightTouchdown = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_TRIPOD_FLIGHT_TOUCHDOWN");
        return value && std::string_view(value) == "1";
    }();
    static const bool contactClearanceEnabled = [] {
        const char* value = std::getenv("HEXAPOD_SWING_CONTACT_CLEARANCE_SCREEN");
        // The screened path is the default. Keep an exact "0" opt-out for
        // before/after comparisons without changing the installed gait.
        return value == nullptr || value[0] != '0' || value[1] != '\0';
    }();
    static const bool exactStanceEndScreen=[] {
        const char* value=std::getenv("HEXAPOD_EXACT_STANCE_END_SCREEN");
        return value&&std::string{value}=="1";
    }();
    const bool native_bundle=est.probabilistic_control.native_simulation_bundle;
    static const bool delayed_swing_screen = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_DELAYED_SWING_SCREEN");
        return value && std::strcmp(value, "1") == 0;
    }();
    // Batch C opt-in: hold stance kinematics on a scheduled swing until raw
    // contact clears or swing tau reaches 0.15. Does not retune contact-debounce
    // grace constants or stability holds.
    static const bool swing_unload_hold_screen = [] {
        const char* value = std::getenv("HEXAPOD_SWING_UNLOAD_HOLD_SCREEN");
        return value && std::strcmp(value, "1") == 0;
    }();
    // Spend the existing slew on toe rise and keep an early contact flicker
    // from jumping swing phase. Native WAVE only.
    static const bool wave_ascent_rate_screen = [] {
        const char* value = std::getenv("HEXAPOD_WAVE_ASCENT_RATE_SCREEN");
        return value && std::strcmp(value, "1") == 0;
    }();
    const bool hold_wave_ascent_phase =
        wave_ascent_rate_screen && native_bundle && intent.gait == GaitType::WAVE;
    // Before τ 0.86, do not let ExpectedTouchdown or an unconfirmed contact
    // end the swing. Late touchdown behavior is unchanged. Native WAVE only.
    static const bool wave_early_contact_phase_screen = [] {
        const char* value = std::getenv("HEXAPOD_WAVE_EARLY_CONTACT_PHASE_SCREEN");
        return value && std::strcmp(value, "1") == 0;
    }();
    const bool hold_early_contact_phase =
        hold_wave_ascent_phase ||
        (wave_early_contact_phase_screen && native_bundle && intent.gait == GaitType::WAVE);
    static const bool wave_receiver_xy_screen = [] {
        const char* value = std::getenv("HEXAPOD_WAVE_RECEIVER_XY_SCREEN");
        return value && std::strcmp(value, "1") == 0;
    }();
    // Shorten only the contralateral prop while one receiver is already at the
    // 14 mm cap and the body is above its command. Does not raise that cap.
    static const bool wave_receiver_squat_screen = [] {
        const char* value = std::getenv("HEXAPOD_WAVE_RECEIVER_SQUAT_SCREEN");
        return value && std::strcmp(value, "1") == 0;
    }();
    // Bleed the stance down while native WAVE holds the body more than 10 mm
    // above the command. 5 mm/s, so a 17 mm surplus takes a few seconds.
    static const bool wave_body_overshoot_screen = [] {
        const char* value = std::getenv("HEXAPOD_WAVE_BODY_OVERSHOOT_SCREEN");
        return value && std::strcmp(value, "1") == 0;
    }();
    // Reverse the vx pitch lean during native WAVE so a backward command does
    // not drive the front foot targets into the ground.
    static const bool wave_reverse_lean_sign_screen = [] {
        const char* value = std::getenv("HEXAPOD_WAVE_REVERSE_LEAN_SIGN_SCREEN");
        return value && std::strcmp(value, "1") == 0;
    }();
    static const bool tripod_touchdown_anchor_screen = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_TRIPOD_TOUCHDOWN_ANCHOR");
        return value && std::strcmp(value, "1") == 0;
    }();
    const auto touchdown_clock_us = intent.timestamp_us.value;
    const bool gait_clock_reversed = !last_intent_timestamp_us_.isZero() &&
        touchdown_clock_us < last_intent_timestamp_us_.value;
    if (gait_clock_reversed || !tripod_touchdown_anchor_screen || !nativeGaitHandoffScreenEnabled() || !walking ||
        !native_bundle || intent.gait != GaitType::TRIPOD ||
        touchdown_clock_us < tripod_handoff_started_us_) {
        tripod_handoff_started_us_ = 0;
        tripod_touchdown_anchors_.fill({});
    } else if (previous_walking_gait_ == GaitType::WAVE) {
        tripod_handoff_started_us_ = touchdown_clock_us;
        tripod_touchdown_anchors_.fill({});
    }
    static const bool wave_inherited_swing_screen = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_INHERITED_SWING_LIMIT");
        return value && std::strcmp(value, "1") == 0;
    }();
    if (!wave_inherited_swing_screen || !nativeGaitHandoffScreenEnabled() || gait_clock_reversed ||
        !walking || !native_bundle || intent.gait != GaitType::WAVE) {
        inherited_wave_swing_leg_ = -1;
        inherited_wave_descent_us_ = 0;
    } else if (previous_walking_gait_ == GaitType::RIPPLE) {
        inherited_wave_swing_leg_ = -1;
        inherited_wave_descent_us_ = 0;
        int youngest = -1;
        double youngest_phase = 1.0;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (safety.leg_enabled[leg] && !gait.in_stance[leg] && committed_swing_plan_[leg].valid &&
                gait.phase[leg] < youngest_phase) {
                youngest = leg;
                youngest_phase = gait.phase[leg];
            }
        }
        if (youngest >= 0 && gait.duty_factor > 0.0 && gait.duty_factor < 1.0 &&
            gait.swing_duration_s > 0.0) {
            const double swing_phase = (youngest_phase - gait.duty_factor) / (1.0 - gait.duty_factor);
            const double flight_age_s = swing_phase * gait.swing_duration_s;
            constexpr double kServoTimeConstantS = 1.0 / hexapod_dynamics::kServoOmegaN;
            // Keep the next command interval within the first servo time
            // constant. Leave the other inherited flights alone.
            if (flight_age_s >= 0.0 && command_dt_s > 0.0 &&
                flight_age_s + command_dt_s <= kServoTimeConstantS) {
                inherited_wave_swing_leg_ = youngest;
            }
        }
    }
    static const bool wave_swing_reserve_screen = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_SWING_RESERVE");
        return value && std::strcmp(value, "1") == 0;
    }();
    const bool preserve_wave_swing_reserve = wave_swing_reserve_screen && nativeGaitHandoffScreenEnabled() &&
        walking && native_bundle && intent.gait == GaitType::WAVE && !gait_clock_reversed;
    if (!preserve_wave_swing_reserve) {
        wave_held_swing_ = {};
    } else if (previous_walking_gait_ == GaitType::RIPPLE) {
        wave_held_swing_ = {};
        wave_held_swing_.handoff_us = touchdown_clock_us;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            wave_held_swing_.inherited_hold[leg] = safety.leg_enabled[leg] &&
                have_stance_pos_[leg] && !last_planned_stance_[leg] && !gait.in_stance[leg];
        }
    }
    if (!walking) {
        previous_walking_gait_.reset();
        wave_entered_from_walk_ = false;
    } else if (previous_walking_gait_ != intent.gait) {
        // The measured screen is a gait-to-gait handoff. A WAVE walk
        // entered directly from STAND keeps its existing policy.
        wave_entered_from_walk_ = previous_walking_gait_.has_value() && intent.gait == GaitType::WAVE;
        previous_walking_gait_ = intent.gait;
    }
    const bool retime_delayed_swing = delayed_swing_screen && native_bundle && wave_entered_from_walk_;
    const bool resumed_wave_evidence = search_wave_pair_order && !wave_entered_from_walk_ && est.sample_id &&
        raw_sim_sample && raw_sim_sample->valid && raw_sim_sample->bus_ok &&
        raw_sim_sample->sample_id == est.sample_id && raw_sim_sample->has_foot_contact_observation &&
        raw_sim_sample->has_foot_normal_impulse;
    static const bool receiving_support_screen = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_RECEIVING_SUPPORT_SCREEN");
        return value && std::strcmp(value, "1") == 0;
    }();
    if (!retime_delayed_swing && !waveSwingExecutionEnabled()) delayed_swing_start_tau_.fill(0.0);
    if (!waveSwingExecutionEnabled() || !walking) wave_execution_tau_.fill(0.0);
    static const bool wave_vertical_timing_screen = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_VERTICAL_TIMING_SCREEN");
        return value && std::strcmp(value, "1") == 0;
    }();
    // The vertical bump already starts and ends with zero slope. Screen using
    // its original phase during ascent without changing XY or descent timing.
    const bool ease_liftoff = !(wave_vertical_timing_screen && native_bundle && intent.gait == GaitType::WAVE);
    const bool motion_pi=native_bundle||nativeMotionPiSelected();
    const bool height_response=native_bundle||nativeHeightResponseSelected();
    const double trust_scale = fusionTrustScale(est);
    BodyPoseSetpoint pose =
        computeBodyPoseSetpoint(intent, cmd, gait.static_stability_margin_m, gait.stride_phase_rate_hz.value);
    if (wave_reverse_lean_sign_screen && walking && native_bundle &&
        intent.gait == GaitType::WAVE && cmd.vx_mps < 0.0) {
        pose.pitch_rad += reversePitchLeanSignFlipRad(
            cmd, gait.static_stability_margin_m, gait.stride_phase_rate_hz.value);
    }
    // Gate on commanded orientation, not lean-augmented pose. Chassis-accel
    // slew leaves residual vx/vy on STAND entry; that lean is >> 1e-6 and would
    // otherwise reset untilt every tick while the plant tips through a stop dwell.
    if (!walking && intent.requested_mode == RobotMode::STAND && est.has_body_twist_state
        && std::abs(intent.twist.twist_pos_rad.x) + std::abs(intent.twist.twist_pos_rad.y) < 1.0e-6) {
        const double roll_meas = est.body_twist_state.twist_pos_rad.x;
        const double pitch_meas = est.body_twist_state.twist_pos_rad.y;
        if (std::isfinite(roll_meas) && std::isfinite(pitch_meas)) {
            // Identity STAND freezes a prefix 3-support (body-frame hexagon is tilted in
            // world). Command a heading-level hexagon (pose = +meas) so airborne feet
            // reach the floor, then fade to identity so the chassis can untilt onto that
            // plane — the live analog of the P5 yaw-only plant. Holding pose=+meas into
            // WALK is the mixed-q SpeedLimit plant. Same 2 s settle; no STAND lengthen.
            //
            // Stop-owned STAND (airborne measured returns retained): oppose the live tip
            // with the walk tilt correction instead of holding pose=+meas. Matching the
            // delayed completed estimate chases tip growth through the restart gap, and
            // a single latch/hold policy cannot cover the H4 ±5 ms stop neighbors.
            // Sticky after ownership clears so the dwell through restart keeps opposing.
            // Ordinary STAND settle keeps the hold-then-fade plant.
            const bool stop_owned = tripod_exchange && tripod_exchange->return_owned &&
                tripod_exchange->preserve_measured_support;
            if (stop_owned || stand_untilt_stop_owned_) {
                stand_untilt_stop_owned_ = true;
                ++stand_untilt_ticks_;
                pose.roll_rad += body_controller_detail::walkTiltCorrectionRad(
                    roll_meas, pose.roll_rad, trust_scale);
                pose.pitch_rad += body_controller_detail::walkTiltCorrectionRad(
                    pitch_meas, pose.pitch_rad, trust_scale);
            } else {
                ++stand_untilt_ticks_;
                constexpr int kHoldTicks = 80;
                constexpr int kFadeTicks = 240;
                double fade = 0.0;
                if (stand_untilt_ticks_ <= kHoldTicks) {
                    fade = 1.0;
                } else if (stand_untilt_ticks_ < kHoldTicks + kFadeTicks) {
                    const double u = static_cast<double>(stand_untilt_ticks_ - kHoldTicks) /
                                     static_cast<double>(kFadeTicks);
                    fade = 0.5 * (1.0 + std::cos(3.141592653589793 * u));
                }
                pose.roll_rad = fade * roll_meas;
                pose.pitch_rad = fade * pitch_meas;
            }
        }
    } else {
        stand_untilt_ticks_ = 0;
        stand_untilt_stop_owned_ = false;
    }
    if (walking && est.has_body_twist_state) {
        const double roll_meas = est.body_twist_state.twist_pos_rad.x;
        const double pitch_meas = est.body_twist_state.twist_pos_rad.y;
        if (std::isfinite(roll_meas) && std::isfinite(pitch_meas)) {
            pose.roll_rad += body_controller_detail::walkTiltCorrectionRad(
                roll_meas, pose.roll_rad, trust_scale);
            pose.pitch_rad += body_controller_detail::walkTiltCorrectionRad(
                pitch_meas, pose.pitch_rad, trust_scale);
        }
    }

    const double commanded_body_height_m = pose.body_height_m;

    // Integrate persistent body height sag. Converges toward zero steady-state error
    // at a rate driven by actual servo compliance — no fixed compliance model assumed.
    // Decays when the body is at or above the commanded height (anti-windup).
    const bool has_measured_body_height = est.has_body_twist_state &&
                                          std::isfinite(est.body_twist_state.body_trans_m.z);
    const double measured_body_height_m =
        has_measured_body_height ? est.body_twist_state.body_trans_m.z : 0.0;
    height_hold_integral_m_ = body_controller_detail::updateBodyHeightHoldIntegralM(
        height_hold_integral_m_,
        commanded_body_height_m,
        has_measured_body_height,
        measured_body_height_m);

    const bool correct_static_overshoot =
        intent.requested_mode == RobotMode::STAND && !safety.torque_cut;
    // Screen only (default 1.0 = production). Body heave is 27-40 mm against a
    // 24-31 mm commanded swing height, so a swing foot barely clears the ground
    // (measured 20th-percentile lift 0.2-1.2 mm) and drags; heave correlates with
    // drag at r = +0.66 over 112 cases, and aborting cases carry 40 mm heave
    // versus 27 mm on clean ones. This gate asks whether the unity-gain height
    // hold is driving that heave.
    const double raw_body_height_hold_m = (body_controller_detail::bodyHeightHoldOffsetM(
                                           est,
                                           commanded_body_height_m,
                                           correct_static_overshoot)
                                       + height_hold_integral_m_)
                                      * heightHoldScale();
    const double body_height_hold_m=native_height_response_.update(
        est,raw_body_height_hold_m,intent.timestamp_us.value,
        motion_pi&&height_response);
    const double terrain_blend_scale = terrainBlendScaleForHeightHold(body_height_hold_m);
    // Protective squat is applied upstream by CommandGovernor and is already reflected in
    // commanded_body_height_m. Keep this layer responsible only for compensating measured sag;
    // applying another tilt squat here made the chassis bob down twice for the same disturbance.
    const double min_effective_body_height_m = correct_static_overshoot
        ? std::max(0.04, commanded_body_height_m - kStaticBodyHeightPullDownMaxM)
        : std::max(0.04, commanded_body_height_m);
    double overshoot_dt_s = 0.0;
    if (!intent.timestamp_us.isZero() && !last_intent_timestamp_us_.isZero() &&
        intent.timestamp_us.value > last_intent_timestamp_us_.value) {
        overshoot_dt_s = std::min(
            0.05,
            static_cast<double>(intent.timestamp_us.value - last_intent_timestamp_us_.value) * 1.0e-6);
    }
    const bool overshoot_screen_active =
        wave_body_overshoot_screen && walking && native_bundle;
    const double height_overshoot_m = has_measured_body_height
        ? measured_body_height_m - commanded_body_height_m
        : 0.0;
    wave_body_overshoot_bleed_m_ = body_controller_detail::updateBodyOvershootBleedM(
        wave_body_overshoot_bleed_m_,
        overshoot_screen_active,
        intent.gait == GaitType::WAVE,
        height_overshoot_m,
        overshoot_dt_s);
    const double effective_body_height_m = std::clamp(
        commanded_body_height_m + body_height_hold_m +
            (overshoot_screen_active ? wave_body_overshoot_bleed_m_ : 0.0),
        std::max(0.04, min_effective_body_height_m +
            (overshoot_screen_active ? wave_body_overshoot_bleed_m_ : 0.0)),
        commanded_body_height_m + kBodyHeightHoldMaxEffectiveMarginM);
    const double swing_height_hold_release_m =
        std::max(0.0, effective_body_height_m - commanded_body_height_m);
    std::array<Vec3, kNumLegs> nominal = nominalStance(effective_body_height_m);

    if (walking && terrain_snapshot != nullptr && terrain_blend_scale > 0.0) {
        applyTerrainStanceZBias(*terrain_snapshot, est, intent, foot_terrain_cfg_, terrain_blend_scale, &nominal);
    }

    const Mat3 body_rotation =
        (Mat3::rotZ(pose.yaw_rad) * Mat3::rotY(pose.pitch_rad) * Mat3::rotX(pose.roll_rad)).transpose();
    const Mat3 measured_rotation = Mat3::rotZ(est.body_twist_state.twist_pos_rad.z)
        * Mat3::rotY(est.body_twist_state.twist_pos_rad.y) * Mat3::rotX(est.body_twist_state.twist_pos_rad.x);
    Vec3 return_traction_direction_world{};
    double return_traction_blend = 0.0;
    if (return_policy != TripodReturnPolicy::Ordinary && walking) {
        const Vec3 velocity = measured_rotation * est.body_twist_state.body_trans_mps.raw();
        const double speed = std::hypot(velocity.x, velocity.y);
        if (std::isfinite(speed) && speed > 1e-6) {
            return_traction_direction_world = Vec3{velocity.x, velocity.y, 0.0} * (1.0 / speed);
            const Vec3 request = measured_rotation * cmd_twist.linear_mps;
            const double along = request.x * return_traction_direction_world.x +
                request.y * return_traction_direction_world.y;
            if (std::isfinite(along)) {
                return_traction_blend = std::clamp(1.0 - std::max(0.0, along) / speed, 0.0, 1.0);
            }
        }
    }
    const bool track_return_support = return_policy == TripodReturnPolicy::RetainReceivers && walking &&
        native_bundle && intent.gait == GaitType::TRIPOD && est.valid && est.bus_ok && est.sample_id &&
        raw_sim_sample && raw_sim_sample->valid && raw_sim_sample->bus_ok &&
        raw_sim_sample->sample_id == est.sample_id && raw_sim_sample->has_foot_contact_observation &&
        raw_sim_sample->has_foot_normal_impulse;
    const bool measured_pose_valid = est.valid && est.has_body_twist_state
        && std::isfinite(est.body_twist_state.body_trans_m.z)
        && std::isfinite(est.body_twist_state.twist_pos_rad.x)
        && std::isfinite(est.body_twist_state.twist_pos_rad.y)
        && std::isfinite(est.body_twist_state.twist_pos_rad.z)
        && std::isfinite(measured_rotation.m[2][2]) && measured_rotation.m[2][2] > 1e-6;
    if (!measured_pose_valid) {
        have_support_foot_world_z_.fill(false);
        have_support_contact_world_xy_.fill(false);
    }
    const auto reference_transport=native_height_reference_.update(
        est,intent.timestamp_us.value,motion_pi&&(native_bundle||nativeHeightReferenceSelected()));
    if(reference_transport.clear){
        have_support_foot_world_z_.fill(false);
        have_support_contact_world_xy_.fill(false);
    }
    if(reference_transport.active)
        for(std::size_t leg=0;leg<kNumLegs;++leg)
            if(have_support_foot_world_z_[leg])support_foot_world_z_[leg]+=reference_transport.shift_m;
    if (!measured_pose_valid || reference_transport.clear) {
        tripod_handoff_started_us_ = 0;
        tripod_touchdown_anchors_.fill({});
    }
    constexpr std::uint64_t kTripodAnchorCaptureWindowUs = 550'000;
    constexpr std::uint64_t kTripodAnchorHoldUs = 180'000;
    if (tripod_handoff_started_us_ != 0 &&
        touchdown_clock_us - tripod_handoff_started_us_ >= kTripodAnchorCaptureWindowUs + kTripodAnchorHoldUs) {
        tripod_handoff_started_us_ = 0;
        tripod_touchdown_anchors_.fill({});
    }
    const bool tripod_anchor_capture = tripod_handoff_started_us_ != 0 &&
        touchdown_clock_us - tripod_handoff_started_us_ <= kTripodAnchorCaptureWindowUs;
    const double contact_geometry_height_m=reference_transport.active
        ?reference_transport.geometry_height_m:est.body_twist_state.body_trans_m.z;
    // Default-on after the support/clearance campaign (leftover §3.26).
    // Keep an explicit diagnostic opt-out for same-binary comparisons.
    static const bool contact_height_enabled = [] {
        const char* value = std::getenv("HEXAPOD_SWING_CONTACT_HEIGHT");
        return value == nullptr || std::string{value} != "0";
    }();
    const Vec3 planar_body_offset = Vec3{
        intent.twist.body_trans_m.x,
        intent.twist.body_trans_m.y,
        0.0};

    const double duty = std::clamp(gait.duty_factor, 0.06, 0.94);
    const double f_hz = std::max(gait.stride_phase_rate_hz.value, 1e-6);
    const double swing_span = std::max(1.0 - duty, 1e-6);
    const double step_len = std::max(gait.step_length_m, 0.0);
    const double swing_h = std::max(gait.swing_height_m, 0.0);
    double dt_s = 0.0;
    if (!intent.timestamp_us.isZero() && !last_intent_timestamp_us_.isZero() &&
        intent.timestamp_us.value > last_intent_timestamp_us_.value) {
        dt_s = std::min(
            0.05,
            static_cast<double>(intent.timestamp_us.value - last_intent_timestamp_us_.value) * 1.0e-6);
    }
    if (!intent.timestamp_us.isZero()) {
        last_intent_timestamp_us_ = intent.timestamp_us;
    }
    if (traceFootholdReach && !walking) {
        last_traced_swing_phase_.fill(std::nullopt);
    }
    const BodyVelocityCommand baseline_motion =
        bodyVelocityForFootPlanning(kinematic_est, kinematic_twist, foot_estimator_blend_ * trust_scale);
    BodyVelocityCommand body_mot = native_motion_tracking_.update(
        kinematic_est,kinematic_twist,baseline_motion,walking && !hold_planar_body,dt_s,duty/f_hz,motion_pi,native_bundle||nativePiComponentResetSelected(),
        native_bundle||nativeLateralFeedforwardSelected(),native_bundle||nativeLateralIntegralSelected(),
        retime_delayed_swing, tripod_exchange && tripod_exchange->group_owns_stance);
    if (hold_planar_body) {
        body_mot.linear_mps.x = 0.0;
        body_mot.linear_mps.y = 0.0;
        body_mot.angular_radps.z = 0.0;
    }
    const bool foot_tracking=(native_bundle||nativeFootTrackingSelected())&&native_motion_tracking_.diagnostics().active;
    // Resolve the complete swing with the same corrected nominal motion as
    // stance: touchdown tangent, capture bound and motion-scaled clearance.
    // Keep this experiment separate from changes to phase/cadence.
    const BodyTwist swing_motion=foot_tracking ? body_mot : kinematic_twist;
    if (!walking) {
        have_stance_pos_.fill(false);
        latched_plant_pos_.fill(Vec3{});
        latched_stroke_l_m_.fill(0.0);
        last_planned_stance_.fill(false);
        last_stroke_clamp_hit_.fill(false);
        last_workspace_xy_hit_.fill(false);
        have_last_clamped_stance_.fill(false);
        last_clamped_stance_body_.fill(Vec3{});
    }

    static const bool landing_anchor_screen = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_LANDING_ANCHOR_SCREEN");
        return value && std::strcmp(value, "1") == 0;
    }();
    static const bool shared_landing_screen = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_SHARED_LANDING");
        return value && std::strcmp(value, "1") == 0;
    }();
    const Vec3 measured_origin = est.body_twist_state.body_trans_m;
    const bool landing_anchor_enabled = landing_anchor_screen && walking && native_bundle &&
        intent.gait == GaitType::WAVE && measured_pose_valid && !reference_transport.clear &&
        std::isfinite(measured_origin.x) && std::isfinite(measured_origin.y) &&
        dt_s > 0.0 && dt_s < 0.05;
    if (landing_anchor_screen && !landing_anchor_enabled) {
        landing_handoffs_.fill(LandingHandoff{});
    }
    const bool shared_landing_enabled = shared_landing_screen && landing_anchor_enabled &&
        nativeWaveReleaseClockEnabled() && issued_targets && command_dt_s > 0.0 && command_dt_s < 0.05;
    constexpr double kLandingSettleTimeS = 2.0 / hexapod_dynamics::kServoOmegaN;

    const auto feasibility_mode = nativeSwingFeasibilityMode();
    const bool assess_swing = feasibility_mode != NativeSwingFeasibility::Off &&
        walking && native_bundle && intent.gait == GaitType::WAVE && measured_pose_valid &&
        issued_targets && !reference_transport.clear && dt_s > 0.0 && dt_s < 0.05 &&
        (!terrain_snapshot || (!foot_terrain_cfg_.enable_swing_clearance &&
                               !foot_terrain_cfg_.enable_swing_xy_nudge));
    if (feasibility_mode != NativeSwingFeasibility::Off && !assess_swing) {
        swing_execution_.fill(SwingExecution{});
        stance_exit_previews_.fill(std::nullopt);
    }

    static const bool exchange_preview_enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_EXCHANGE_PREVIEW");
        return value && std::strcmp(value, "1") == 0;
    }();
    static const bool support_retention_screen = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_SUPPORT_RETENTION");
        return value && std::strcmp(value, "1") == 0;
    }();
    const bool retain_support =
        support_retention_screen && nativeGaitHandoffScreenEnabled() && assess_swing;
    static const bool stance_unload_screen = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_STANCE_UNLOAD");
        return value && std::strcmp(value, "1") == 0;
    }();
    const bool prepare_stance_exit =
        stance_unload_screen && nativeGaitHandoffScreenEnabled() && assess_swing;
    const bool preview_exchange = (exchange_preview_enabled || retain_support) && assess_swing &&
        gait.swing_duration_s > 0.0 && std::isfinite(gait.swing_duration_s);
    const std::uint64_t exchange_now = intent.timestamp_us.value;
    static const bool load_transfer_screen = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_LOAD_TRANSFER");
        return value && std::strcmp(value, "1") == 0;
    }();
    const bool coordinate_wave_transfer = deferred_exchange && wave_step;
    static const bool tripod_loaded_rebase_enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_TRIPOD_REBASE_LOADED_RELEASE");
        return value && std::string_view(value) == "1";
    }();
    if (!walking || gait_clock_reversed) {
        had_wave_support_reservation_ = false;
    } else if (tripod_loaded_rebase_enabled && wave_step && wave_step->supportReservation() &&
               wave_step->supportReservation()->backupsEnabled()) {
        had_wave_support_reservation_ = true;
    }
    const bool owned_wave_step = wave_step && wave_step->active();
    const bool rebase_loaded_swing = had_wave_support_reservation_ && walking && native_bundle &&
        (intent.gait == GaitType::TRIPOD || (intent.gait == GaitType::WAVE && !owned_wave_step)) &&
        measured_pose_valid && issued_targets &&
        command_dt_s >= .001 && command_dt_s < .05 && raw_sim_sample && raw_sim_sample->valid &&
        raw_sim_sample->bus_ok && est.sample_id && raw_sim_sample->sample_id == est.sample_id &&
        raw_sim_sample->has_foot_contact_observation && raw_sim_sample->has_foot_normal_impulse;
    if (!rebase_loaded_swing) tripod_swing_start_.fill(std::nullopt);
    static const bool measured_reservation = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_STANCE_RESERVATION");
        return value && std::string_view(value) == "1";
    }();
    static const bool support_backup_screen = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_SUPPORT_BACKUP");
        return value && std::string_view(value) == "1";
    }();
    const bool prepare_backup = measured_reservation && support_backup_screen;
    static const bool wave_load_feedback_enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_STANCE_LOAD_FEEDBACK");
        return value && std::string_view(value) == "1";
    }();
    static const bool wave_following_receivers_enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_FOLLOWING_RECEIVERS");
        return value && std::string_view(value) == "1";
    }();
    static const int alternate_support_mode = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_ALTERNATE_SUPPORT");
        return value && std::string_view(value) == "2" ? 2
            : value && std::string_view(value) == "1" ? 1 : 0;
    }();
    static const bool vertical_departure_enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_VERTICAL_DEPARTURE");
        return value && std::string_view(value) == "1";
    }();

    static const bool interval_continuation = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_SUPPORT_INTERVAL_CONTINUATION");
        return value && std::string_view(value) == "1";
    }();
    static const bool wave_support_shift_enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_EXCHANGE_REACH_SHIFT");
        return value && std::string_view(value) == "1";
    }();
    static const bool wave_ascent_wait_enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_ASCENT_WAIT");
        return value && std::string_view(value) == "1";
    }();
    const bool vertical_departure = vertical_departure_enabled && prepare_backup &&
        wave_ascent_wait_enabled && measuredHandoffEnabled();
    static const bool stance_handback_enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_STANCE_HANDBACK");
        return value && std::string_view(value) == "1";
    }();
    static const bool apex_search = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_APEX_SEARCH");
        return value && std::string_view(value) == "1";
    }();
    constexpr double kWaveSupportShiftM = 0.006;
    constexpr double kMinFittedToeRiseM = 0.004;
    constexpr double kLoadResponseS = 2.0 / hexapod_dynamics::kServoOmegaN;
    const bool await_wave_transfer = (load_transfer_screen || coordinate_wave_transfer) && walking && native_bundle &&
        intent.gait == GaitType::WAVE && retime_delayed_swing;
    unsigned finishing_receivers = 0;
    const auto clear_wave_exchange = [&](int leg) {
        if (wave_exchange_donor_ == leg) {
            wave_exchange_donor_ = -1;
            wave_receiving_group_.reset();
            wave_exchange_window_.reset();
            wave_following_booking_.reset();
            wave_following_preload_sample_ = 0;
            wave_support_shift_goal_world_ = {};
        }
        wave_load_transfers_[leg] = {};
        wave_alternate_evidence_ = {};
    };
    const auto finish_wave_handoff = [&] {
        if (!wave_step || wave_step->active() || wave_step->leg() < 0 ||
            !measuredHandoffOwnsReturn(wave_step->leg())) return;
        if (const auto outcome = wave_step->takeLastOutcome()) {
            using StepOutcome = WaveStepExecutor::Outcome;
            using Terminal = MeasuredHandoffCoordinator::Terminal;
            const auto terminal = *outcome == StepOutcome::Landed ? Terminal::Landed
                : *outcome == StepOutcome::MissedLift ? Terminal::MissedLift
                : *outcome == StepOutcome::LandingTimeout ? Terminal::Expired
                : *outcome == StepOutcome::SupportLost ? Terminal::SupportLost
                : Terminal::Interrupted;
            // The staging window can be cleared before the coordinator
            // consumes the terminal result. Match its still-owned booking.
            const auto* request = measured_handoff_.activeRequest();
            if (wave_load_feedback_enabled && *outcome == StepOutcome::Landed && request &&
                wave_load_feedback_.booked_us == request->window.booked_us) {
                wave_load_handback_receivers_ = wave_load_feedback_.receivers;
                finishing_receivers = wave_load_feedback_.receivers | (1u << wave_step->leg());
                if (issued_targets) {
                    for (int foot = 0; foot < kNumLegs; ++foot) {
                        if (!(wave_load_handback_receivers_ & (1u << foot)) || !have_stance_pos_[foot]) continue;
                        const auto& geo = geometry_.legGeometry[foot];
                        const auto issued_toe = LegFK{}.footInBodyFrame(issued_targets->leg_states[foot], geo);
                        const Vec3 toe = body_controller_detail::untiltStanceAboutCoxa(
                            body_rotation, geo.bodyCoxaOffset, issued_toe.pos_body_m);
                        // Synchronize the shadow stance with the command. Keep
                        // the already-used horizontal stroke relative to plant.
                        latched_plant_pos_[foot].x += toe.x - latched_stance_pos_[foot].x;
                        latched_plant_pos_[foot].y += toe.y - latched_stance_pos_[foot].y;
                        latched_stance_pos_[foot].x = toe.x;
                        latched_stance_pos_[foot].y = toe.y;
                    }
                }
            }
            const auto finished = measured_handoff_.finish(terminal);
            clear_wave_exchange(wave_step->leg());
            if (traceFootholdReach || measuredHandoffEnabled()) {
                std::fprintf(stderr,
                    "[measured-handoff-terminal] time_us=%llu leg=%d outcome=%d state=%d\n",
                    static_cast<unsigned long long>(exchange_now), wave_step->leg(),
                    static_cast<int>(*outcome), static_cast<int>(finished.state));
            }
        }
    };
    // A terminal result still belongs to this request after leaving WAVE or
    // after recovery disables the normal departure path.
    if (!await_wave_transfer || !coordinate_wave_transfer) finish_wave_handoff();
    const auto previous_phase = previous_wave_phase_;
    const bool changing_wave_duty = previous_wave_duty_ &&
        std::abs(duty - *previous_wave_duty_) > 1e-9;
    if (wave_support_shift_enabled && coordinate_wave_transfer && await_wave_transfer) {
        previous_wave_phase_ = gait.phase;
        previous_wave_duty_ = duty;
    } else {
        previous_wave_duty_.reset();
    }
    if ((load_transfer_screen || waveSupportExchangeEnabled()) && !await_wave_transfer) {
        wave_load_transfers_.fill({});
        wave_transfer_receivers_.fill(false);
        wave_exchange_donor_ = -1;
        wave_support_shift_goal_world_ = {};
        wave_receiving_group_.reset();
        wave_exchange_window_.reset();
        // Keep an owned InFlight/Returning handoff across gait-admission drops;
        // do not hold the exchange triangle (that broke 294/294). Preparing
        // bookings clear with the WAVE path.
        if (!measured_handoff_.ownsBoundedReturn()) measured_handoff_ = {};
    }
    const bool observed_wave_load = await_wave_transfer && est.valid && est.bus_ok &&
        est.has_foot_contact_observation && est.has_foot_normal_impulse && est.sample_id &&
        measured_pose_valid && dt_s >= .001 && dt_s < .05;
    std::optional<SupportAssessment> loaded_wave_support;
    if (observed_wave_load && !coordinate_wave_transfer) {
        for (int leg = 0; leg < kNumLegs; ++leg) {
            const int donor = contralateralSameRowPartner(leg);
            if (!gait.in_stance[leg] || !safety.leg_enabled[leg]) {
                wave_transfer_receivers_[leg] = false;
            } else if (wave_load_transfers_[donor].pending()) {
                wave_transfer_receivers_[leg] = true;
            }
        }
    }
    std::array<double, kNumLegs> exchange_support_depth_m{};
    if (coordinate_wave_transfer) wave_transfer_receivers_.fill(false);
    if (coordinate_wave_transfer && wave_exchange_donor_ >= 0) {
        const bool pending = wave_load_transfers_[wave_exchange_donor_].pending();
        const bool owns_swing = wave_step->active() && wave_step->leg() == wave_exchange_donor_;
        // Keep the prior clear rules for exchange context. Holding the booked
        // triangle for Returning/activeRequest planted receivers long enough to
        // break the 294/294 diagonal retain (live and, previously, shadow).
        // Action::Return replan runs while owns_swing is still true; competing
        // books are refused separately via inhibitsNewDeparture (live only).
        if (!pending && !owns_swing) wave_support_shift_goal_world_ = {};
        const bool hold_expired_donor = wave_exchange_window_ &&
            exchange_now >= wave_exchange_window_->deadline_us && !gait.in_stance[wave_exchange_donor_];
        if (!pending && !hold_expired_donor &&
            !owns_swing) {
            wave_exchange_donor_ = -1;
            wave_receiving_group_.reset();
            wave_exchange_window_.reset();
            if (!measured_handoff_.activeRequest()) measured_handoff_ = {};
        } else if (observed_wave_load && wave_receiving_group_) {
            const auto normalLoad = [&](int leg) {
                const double n = est.foot_normal_impulse_ns[leg] / dt_s;
                return std::isfinite(n) && n >= 0.0 ? n : 0.0;
            };
            const auto& group = *wave_receiving_group_;
            const double donor_load = normalLoad(wave_exchange_donor_);
            double total = donor_load;
            for (int leg : group.legs) total += normalLoad(leg);
            for (std::size_t index = 0; index < group.legs.size(); ++index) {
                const int leg = group.legs[index];
                if (!(gait.in_stance[leg] || gait.stability_hold_stance[leg]) ||
                    !safety.leg_enabled[leg]) continue;
                wave_transfer_receivers_[leg] = true;
                if (pending && est.foot_contacts[leg] && total > 0.0) {
                    const double deficit = group.load_share[index] - normalLoad(leg) / total;
                    exchange_support_depth_m[leg] = contact_foot_response::kMaxTouchdownExtensionM *
                        std::clamp(deficit, 0.0, donor_load / total);
                }
            }
        }
    }
    const auto* active_reservation = wave_step ? wave_step->supportReservation() : nullptr;
    const bool paired_sim_load = raw_sim_sample && raw_sim_sample->valid && raw_sim_sample->bus_ok &&
        raw_sim_sample->sample_id == est.sample_id && raw_sim_sample->has_foot_contact_observation &&
        raw_sim_sample->has_foot_normal_impulse;
    const bool raw_wave_contact = prepare_backup && observed_wave_load && paired_sim_load;
    unsigned certified_load_receivers = 0;
    std::optional<WaveEntryBooking> following;
    if (wave_following_receivers_enabled && wave_load_feedback_enabled) {
        if (raw_wave_contact && !safety.inhibit_motion && !safety.torque_cut && wave_following_booking_ &&
            wave_exchange_window_ && wave_exchange_window_->contains(exchange_now) &&
            waveReleasePending(wave_following_booking_->donor)) {
            following = wave_following_booking_;
        } else {
            wave_following_booking_.reset();
        }
        if (!wave_entry_booking && following) wave_entry_booking = &*following;
    }
    const bool hold_receiver_load = hold_planar_body && active_reservation &&
        active_reservation->allow_prequalified_backups && measured_pose_valid &&
        paired_sim_load && command_dt_s >= .001 && command_dt_s < .05;
    unsigned projected_load_mask = 0;
    std::array<double, kNumLegs> projected_load_n{};
    if (!raw_wave_contact && !hold_receiver_load) {
        wave_support_load_sample_ = 0;
    } else {
        constexpr double kForceWindowS = .5 / hexapod_dynamics::kServoOmegaN;
        constexpr double kForceLeadS = 1.0 / hexapod_dynamics::kServoOmegaN;
        const bool consecutive = wave_support_load_sample_ && est.sample_id == wave_support_load_sample_ + 1;
        const double load_dt_s = raw_wave_contact ? dt_s : command_dt_s;
        const double alpha = -std::expm1(-load_dt_s / kForceWindowS);
        for (int foot = 0; foot < kNumLegs; ++foot) {
            const double measured = raw_sim_sample->foot_normal_impulse_ns[foot] / load_dt_s;
            const double load = std::isfinite(measured) && measured >= 0.0 ? measured : 0.0;
            auto& filtered = wave_support_filtered_load_n_[foot];
            const double falling = consecutive ? std::min(load - filtered, 0.0) / kForceWindowS : 0.0;
            filtered = consecutive ? std::lerp(filtered, load, alpha) : load;
            projected_load_n[foot] = load + kForceLeadS * falling;
            if (waveSwingFootLoaded(true, projected_load_n[foot], true)) {
                projected_load_mask |= 1u << foot;
            }
        }
        wave_support_load_sample_ = est.sample_id;
    }
    const bool preparing_standby = raw_wave_contact && coordinate_wave_transfer && wave_receiving_group_ &&
        wave_exchange_donor_ >= 0 && ((active_reservation && active_reservation->backupsEnabled()) ||
            (wave_exchange_window_ && wave_exchange_window_->contains(exchange_now) &&
             wave_load_transfers_[wave_exchange_donor_].pending() &&
             ((following && following->donor == wave_exchange_donor_) ||
              exchange_now + static_cast<std::uint64_t>(command_dt_s * 1e6) >= wave_exchange_window_->release_us)));
    if (!preparing_standby) {
        wave_standby_feet_.fill({});
    } else {
        // Support preparation may finish an already-descending foot. The
        // executor only credits it after measured contact and load.
        std::array<double, 3> observed_ground{};
        bool ground_known = true;
        for (std::size_t i = 0; i < observed_ground.size(); ++i) {
            const int foot = wave_receiving_group_->legs[i];
            ground_known &= have_support_foot_world_z_[foot];
            observed_ground[i] = support_foot_world_z_[foot];
        }
        std::sort(observed_ground.begin(), observed_ground.end());
        if (ground_known && observed_ground.back() - observed_ground.front() <= .003) {
            LegFK fk;
            for (int foot = 0; foot < kNumLegs; ++foot) {
                auto& standby = wave_standby_feet_[foot];
                const auto& proof = est.joint_state_quality[foot];
                if (standby.start_us || foot == wave_exchange_donor_ || waveSupportReserved(foot) ||
                    !safety.leg_enabled[foot] || !proof.position_valid || proof.source != JointStateSource::Simulated ||
                    (!gait.in_stance[foot] && gait.phase[foot] < duty + .5 * swing_span)) continue;
                const Vec3 point = measured_rotation *
                    fk.footInBodyFrame(est.leg_states[foot], geometry_.legGeometry[foot]).pos_body_m;
                const double floor = observed_ground[1] - contact_geometry_height_m;
                if (std::abs(point.z - floor) > .002) continue;
                // Preserve the ordinary stance controller for feet already
                // assigned to support. Only finish the descent of a standby
                // whose scheduler has not handed its target back to stance.
                const bool finish_descent = !gait.in_stance[foot] && !raw_sim_sample->foot_contacts[foot];
                standby = {measured_origin + point, measured_origin.z + floor, exchange_now, finish_descent};
                if (active_reservation) wave_step->prepareStandby(foot);
                if (traceFootholdReach) {
                    std::fprintf(stderr, "[wave-standby-prepare] time_us=%llu donor=%d leg=%d gap_mm=%.3f\n",
                        static_cast<unsigned long long>(exchange_now), wave_exchange_donor_, foot,
                        1000.0 * (point.z - floor));
                }
            }
        }
    }
    if (wave_support_shift_enabled) {
        const Vec3 remaining = wave_support_shift_goal_world_ - wave_support_shift_world_;
        const double distance = vecNorm(remaining);
        const double step = kWaveSupportShiftM * dt_s / kLoadResponseS;
        if (distance > step && step > 0.0) {
            wave_support_shift_world_ = wave_support_shift_world_ + remaining * (step / distance);
        } else if (step > 0.0) {
            wave_support_shift_world_ = wave_support_shift_goal_world_;
        }
    }
    const bool exchange_clock_reset = exchange_now < last_exchange_preview_us_;
    if (!preview_exchange || exchange_clock_reset) {
        exchange_contact_history_.fill({});
        last_exchange_preview_us_ = 0;
    }
    if (!retain_support || !preview_exchange || exchange_clock_reset || exchange_now >= support_retention_.end_us ||
        (support_retention_.leg >= 0 && (!safety.leg_enabled[support_retention_.leg] ||
            gait.phase[support_retention_.leg] >= duty))) {
        support_retention_ = {};
    }

    static const bool paired_handoff_screen = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_PAIRED_HANDOFF");
        return value && std::strcmp(value, "1") == 0;
    }();
    const bool paired_handoff_enabled = paired_handoff_screen && support_retention_screen &&
        nativeGaitHandoffScreenEnabled() && walking && native_bundle && measured_pose_valid &&
        !reference_transport.clear;
    constexpr std::uint64_t kPairedExchangeWindowUs = 650'000;
    if (!paired_handoff_enabled || exchange_now < paired_handoff_.reservation_us ||
        (paired_handoff_.outgoing >= 0 &&
         exchange_now - paired_handoff_.reservation_us > kPairedExchangeWindowUs) ||
        (intent.gait != GaitType::WAVE && intent.gait != GaitType::TRIPOD)) {
        paired_handoff_ = {};
    }
    if (paired_handoff_.outgoing >= 0 && paired_handoff_.touchdown_us == 0) {
        const int outgoing = paired_handoff_.outgoing;
        const bool contact = est.foot_contacts[outgoing];
        paired_handoff_.observed_flight = paired_handoff_.observed_flight ||
            (!gait.in_stance[outgoing] && !contact);
        // A scheduled landing alone cannot transfer load. Wait for contact on the
        // leg whose WAVE release was assisted and select a still-planted neighbor.
        if (intent.gait == GaitType::TRIPOD && paired_handoff_.observed_flight &&
            gait.in_stance[outgoing] && contact && safety.leg_enabled[outgoing]) {
            paired_handoff_.touchdown_us = exchange_now;
            const Vec3 outgoing_hip = geometry_.legGeometry[outgoing].bodyCoxaOffset;
            double closest_m = std::numeric_limits<double>::infinity();
            constexpr double kBrakingStanceReserveS = 0.200;
            for (int leg = 0; leg < kNumLegs; ++leg) {
                if (leg == outgoing || leg == paired_handoff_.retained ||
                    !safety.leg_enabled[leg] || !gait.in_stance[leg] || !est.foot_contacts[leg]) {
                    continue;
                }
                const Vec3 hip = geometry_.legGeometry[leg].bodyCoxaOffset;
                const double stance_left_s = (duty - gait.phase[leg]) / f_hz;
                if (hip.y * outgoing_hip.y <= 0.0 || stance_left_s < kBrakingStanceReserveS) {
                    continue;
                }
                const double distance_m = std::hypot(hip.x - outgoing_hip.x, hip.y - outgoing_hip.y);
                if (distance_m < closest_m) {
                    closest_m = distance_m;
                    paired_handoff_.braking_leg = leg;
                }
            }
            if (traceFootholdReach) {
                std::fprintf(stderr, "[paired-touchdown] time_us=%llu outgoing=%d retained=%d brake=%d\n",
                    static_cast<unsigned long long>(exchange_now), outgoing, paired_handoff_.retained,
                    paired_handoff_.braking_leg);
            }
        }
    }

    const auto return_owned_wave_step = [&](int leg, const SupportExchangePose& pose, double ground_z,
                                            MeasuredHandoffCoordinator::Reason reason) {
        if (!wave_step || !wave_step->active() || wave_step->leg() != leg ||
            !issued_targets || !(command_dt_s > 0.0)) return;
        const double absolute_s = std::min(measured_handoff_.boundedReturnBudgetS(exchange_now),
                                           WaveStepExecutor::kMaximumSwingS);
        const double confirm_s = WaveStepExecutor::landingConfirmationReserveS(command_dt_s);
        const double motion_s = absolute_s - confirm_s;
        const bool continued = wave_step->canContinueLanding(exchange_now, absolute_s);
        bool replanned = false;
        if (!continued && motion_s > command_dt_s) {
            if (const auto recovery = fitGroundRecoveryDescent(
                    pose, geometry_.legGeometry[leg], issued_targets->leg_states[leg], est.leg_states[leg],
                    ground_z, motion_s, command_dt_s, walkSlewNoLoadFraction())) {
                replanned = wave_step->replanBoundedReturn(exchange_now, est.sample_id, *recovery,
                                                           ground_z, confirm_s, absolute_s);
            }
        }
        std::fprintf(stderr,
            "[measured-handoff-return] time_us=%llu leg=%d reason=%d "
            "budget_ms=%.3f confirm_ms=%.3f replanned=%d continued_landing=%d\n",
            static_cast<unsigned long long>(exchange_now), leg, static_cast<int>(reason),
            absolute_s * 1000.0, confirm_s * 1000.0, static_cast<int>(replanned), static_cast<int>(continued));
    };
    // Leaving WAVE clears its preparation state. An active staged step
    // still owns the return and must process the replacement gait command.
    if (walking && native_bundle && intent.gait == GaitType::TRIPOD && measured_pose_valid &&
        issued_targets && command_dt_s >= .001 && command_dt_s < .05 && wave_step && wave_step->active() &&
        wave_step->fittedPlan().world_departure && measuredHandoffOwnsReturn(wave_step->leg()) &&
        safety.leg_enabled[wave_step->leg()] &&
        wave_step->observedReservedSupport(exchange_now, est.sample_id) &&
        raw_sim_sample && raw_sim_sample->valid && raw_sim_sample->bus_ok &&
        raw_sim_sample->sample_id == est.sample_id && raw_sim_sample->has_foot_contact_observation &&
        raw_sim_sample->has_foot_normal_impulse && exchange_now < measured_handoff_.returnDeadlineUs()) {
        const auto decision = measured_handoff_.update(exchange_now, false, std::nullopt);
        if (decision.action == MeasuredHandoffCoordinator::Action::Return) {
            const SupportExchangePose pose{measured_origin, est.body_twist_state.twist_pos_rad,
                measured_rotation * est.body_twist_state.body_trans_mps.raw(), est.body_twist_state.twist_vel_radps};
            return_owned_wave_step(wave_step->leg(), pose, wave_step->groundZ(), decision.reason);
        }
    }

    const auto swingInputs = [&](const Vec3& anchor, double swing_f_hz, double tau) {
        SwingFootInputs sw{};
        sw.anchor = anchor;
        sw.stance_end = (native_bundle || exactStanceEndScreen) && est.estimation_evidence.simulated
            ? TwistField::worldFixedContactBodyPointPlanar(body_mot, anchor, duty / swing_f_hz)
            : anchor + supportFootVelocityAt(anchor, body_mot) * (duty / swing_f_hz);
        sw.v_liftoff_body = supportFootVelocityAt(sw.stance_end, body_mot);
        sw.tau01 = tau;
        sw.swing_span = swing_span;
        sw.f_hz = swing_f_hz;
        sw.step_length_m = step_len;
        sw.swing_height_m = swing_h;
        sw.cmd_accel_body_x_mps2 = gait.cmd_accel_body_x_mps2;
        sw.cmd_accel_body_y_mps2 = gait.cmd_accel_body_y_mps2;
        sw.stance_lookahead_s = (duty / swing_f_hz) * 0.48;
        sw.static_stability_margin_m = gait.static_stability_margin_m;
        sw.swing_time_ease_01 = gait.swing_time_ease_01;
        return sw;
    };
    const auto swingWaypoint = [&](const SwingPlanCommit& plan, const LegGeometry& leg,
                                   double phase, double release_tau, double anchor_z) {
        Vec3 point{}, unused_velocity{};
        evalSwingPlan(plan, phase, point, unused_velocity, ease_liftoff);
        if (release_tau > 0.0) {
            const double blend = phase * phase * (3.0 - 2.0 * phase);
            point.z += blend * (anchor_z + swing_height_hold_release_m - plan.anchor_z);
        } else {
            point.z += swing_height_hold_release_m;
        }
        return foot_reachability::clampFootPositionBody(leg, body_rotation * point, kFootReachInsetM);
    };

    constexpr std::uint64_t kSupportAscentReleaseGraceUs = 25'000;
    constexpr std::uint64_t kSupportAscentBudgetUs = 350'000;
    const bool support_ascent_enabled = retain_support && nativeWaveReleaseClockEnabled();
    auto& ascent = support_ascent_;
    if (!support_ascent_enabled || exchange_clock_reset) {
        recovering_late_receiver_ = false;
    }
    if (!support_ascent_enabled || exchange_now < ascent.forecast_us ||
        (ascent.leg >= 0 && ((!ascent.applied_us &&
            exchange_now > ascent.release_us + kSupportAscentReleaseGraceUs) ||
            (ascent.applied_us && exchange_now - ascent.applied_us > kSupportAscentBudgetUs)))) {
        ascent = {};
    }

    double saturated_receiver_gap_m = 0.0;
    std::array<bool, kNumLegs> saturated_receiver{};
    for (int leg = 0; leg < kNumLegs; ++leg) {
        Vec3 target = nominal[leg] - planar_body_offset;
        Vec3 target_vel = walking
                              ? Vec3{}
                              : Vec3{-intent.twist.body_trans_mps.x,
                                     -intent.twist.body_trans_mps.y,
                                     -intent.twist.body_trans_mps.z};
        bool apply_workspace_clamp = true;
        bool used_stance_kinematics = false;
        bool preview_supported_stance = false;
        bool trace_planned_stance = false;
        bool first_stance_target = false;
        double trace_swing_tau_raw = -1.0;
        double trace_swing_tau_used = -1.0;
        int trace_contact_phase = -1;
        double trace_contact_screen_delta_z_m = 0.0;
        double swing_lift_m = 0.0;
        double swing_lift_fraction = 0.0;
        double trace_release_tau = 0.0;
        bool ordinary_stance_release = false;
        bool ordinary_held_release = false;
        bool flight_gate_eligible = false;
        double trace_receiving_support_dz_m = 0.0;
        const bool trace_had_support_height = have_support_foot_world_z_[leg];
        const double trace_prior_support_height = support_foot_world_z_[leg];
        if (contact_height_enabled && measured_pose_valid &&
            (!walking || gait.in_stance[leg]) && est.foot_contacts[leg]) {
            LegFK fk;
            const Vec3 measured_foot = fk.footInBodyFrame(est.leg_states[leg], geometry_.legGeometry[leg]).pos_body_m.raw();
            const double z = contact_geometry_height_m + (measured_rotation * measured_foot).z;
            if (std::isfinite(z)) {
                support_foot_world_z_[leg] = z;
                have_support_foot_world_z_[leg] = true;
                const Vec3 origin = est.body_twist_state.body_trans_m;
                const Vec3 world = origin + (measured_rotation * measured_foot);
                if (std::isfinite(world.x) && std::isfinite(world.y)) {
                    support_contact_world_xy_[leg] = Vec3{world.x, world.y, 0.0};
                    have_support_contact_world_xy_[leg] = true;
                }
            } else {
                have_support_foot_world_z_[leg] = false;
                have_support_contact_world_xy_[leg] = false;
            }
        }
        bool r2_swing_this_leg = false;
        bool unload_wave_donor = false;
        bool prepared_receivers_certified = false;
        SwingFootInputs r2_sw{};
        Vec3 r2_planned_pre_rot{};
        Vec3 r2_untilted{};
        Vec3 r2_terrain_xy_delta{};
        SwingFootPlanDecomposition r2_foothold{};

        if (walking) {
            double ph = clamp01(gait.phase[leg]);
            const Vec3 anchor = nominal[leg] - planar_body_offset;
            const Vec3 v_foot = supportFootVelocityAt(anchor, body_mot);
            const std::size_t leg_index = static_cast<std::size_t>(leg);
            const ContactPhase contact_phase = est.foot_contact_fusion[leg_index].phase;
            trace_contact_phase = static_cast<int>(contact_phase);
            const LegContactDecision* contact_decision =
                contact_modes != nullptr ? &(*contact_modes)[leg_index] : nullptr;
            bool planned_stance =
                contact_decision != nullptr ? contact_decision->planned_stance : ph < duty;
            const bool load_known = est.has_foot_normal_impulse && dt_s > 0.0;
            const double load_n = load_known ? est.foot_normal_impulse_ns[leg_index] / dt_s : 0.0;
            const bool execution_loaded = waveSwingFootLoaded(load_known, load_n, false);
            // A stability hold already keeps the foot in stance kinematics and the
            // delayed-swing release restarts tau at zero when that hold clears.
            // Forcing planned stance here sets the previous-stance latch, so the
            // release never fires and the first WAVE foot stays down.
            const bool support_covers_slot =
                waveSwingExecutionEnabled() && intent.gait == GaitType::WAVE &&
                waveSwingSupportCoversSlotNow(est, intent, gait, safety, leg);
            trace_planned_stance = planned_stance;
            double& release_tau = delayed_swing_start_tau_[leg_index];
            const bool completed_delayed_swing = planned_stance && release_tau > 0.0;
            if (planned_stance) {
                tripod_swing_start_[leg_index].reset();
                // Swing planning is only reachable with `planned_stance` false, so
                // dropping the commit here yields exactly one commit per swing.
                committed_swing_plan_[leg_index] = SwingPlanCommit{};
                wave_execution_tau_[leg_index] = 0.0;
            }
            const bool support_hold =
                contact_decision != nullptr
                    ? (contact_decision->mode == LegContactMode::HeldStance ||
                       contact_decision->mode == LegContactMode::LostCandidate)
                    : (gait.stability_hold_stance[leg_index] &&
                       (est.foot_contacts[leg_index] || contact_phase == ContactPhase::LostCandidate));
            const bool effective_stance =
                contact_decision != nullptr ? contact_decision->effective_stance : (planned_stance || support_hold);
            const bool recovery_touchdown =
                contact_decision != nullptr
                    ? contact_decision->mode == LegContactMode::RecoveryTouchdown
                    : (gait.stride_phase_rate_hz.value <= 1e-6 &&
                       !effective_stance &&
                       !est.foot_contacts[leg_index] &&
                       contact_phase != ContactPhase::LostCandidate);
            if (recovery_touchdown) {
                // During recovery hold the gait cadence is frozen. Unsupported swing legs still
                // need to finish their touchdown arc instead of hovering mid-swing, so bias them
                // to the late-swing segment while supported legs are held in stance.
                ph = std::max(ph, duty + 0.98 * swing_span);
            }
            // When transitioning to swing the foot is still touching ground while the servo
            // begins to lift. Raw contact during early swing with a ConfirmedStance fusion
            // phase is a liftoff artifact: sending stance targets creates a deadlock where
            // the server never commands lift. Allow swing kinematics during this grace window
            // so the servo can actually drive the foot off the ground.
            const double tau_swing_prelim =
                contact_decision != nullptr ? contact_decision->swing_tau
                                            : (effective_stance ? 0.0 : clamp01((ph - duty) / swing_span));
            // Grace fires on any contact during early swing regardless of fusion phase.
            // The ConfirmedStance check was too strict: fusion transitions away quickly,
            // leaving 50%+ of early-swing contacts incorrectly locked to stance targets.
            const bool liftoff_grace =
                contact_decision != nullptr
                    ? contact_decision->mode == LegContactMode::ContactGrace
                    : (!effective_stance && est.foot_contacts[leg_index] && tau_swing_prelim < 0.45);
            const bool lost_candidate_grace =
                contact_decision != nullptr
                    ? contact_decision->mode == LegContactMode::LostCandidate
                    : (effective_stance && contact_phase == ContactPhase::LostCandidate);
            bool use_stance_kinematics =
                contact_decision != nullptr
                    ? contact_decision->use_stance_kinematics
                    : (effective_stance || lost_candidate_grace);
            if (swing_unload_hold_screen && !planned_stance && est.foot_contacts[leg_index] &&
                tau_swing_prelim < 0.15) {
                use_stance_kinematics = true;
            }

            // A reservation can defer this leg after the ordinary release gate.
            // Keep its stance command through a contact-phase change while the
            // measured toe remains near the plant. This adds no support evidence.
            if (raw_wave_contact && measured_pose_valid && deferred_exchange && (*deferred_exchange)[leg] &&
                gait.stability_hold_stance[leg] && !planned_stance && !use_stance_kinematics &&
                !gait.support_liftoff_safe_to_lift[leg] && have_stance_pos_[leg_index] &&
                have_support_foot_world_z_[leg] && safety.leg_enabled[leg] &&
                est.joint_state_quality[leg].position_valid &&
                est.joint_state_quality[leg].source == JointStateSource::Simulated &&
                (!wave_step || !wave_step->active() || wave_step->leg() != leg)) {
                constexpr double kDeferredHoldPlaneBandM = 0.002;
                const Vec3 toe = LegFK{}.footInBodyFrame(est.leg_states[leg], geometry_.legGeometry[leg]).pos_body_m;
                const double gap = contact_geometry_height_m + (measured_rotation * toe).z - support_foot_world_z_[leg];
                if (std::isfinite(gap) && std::abs(gap) <= kDeferredHoldPlaneBandM) {
                    use_stance_kinematics = true;
                    if (traceFootholdReach) {
                        std::fprintf(stderr, "[wave-require-departure-proof] time_us=%llu leg=%d gap_mm=%.3f\n",
                            static_cast<unsigned long long>(exchange_now), leg, gap * 1000.0);
                    }
                }
            }

            if (await_wave_transfer) {
                auto& transfer = wave_load_transfers_[leg_index];
                const bool expired = coordinate_wave_transfer && wave_exchange_donor_ == leg &&
                    wave_exchange_window_ && exchange_now >= wave_exchange_window_->deadline_us;
                // Start preparing while the scheduled swing still has stance
                // kinematics. Waiting for the first raised command spends that
                // lead time without helping the receiving foot land.
                const bool starting_from_stance = have_stance_pos_[leg_index] && est.foot_contacts[leg];
                const bool can_prepare = safety.leg_enabled[leg] && !recovery_touchdown &&
                    !(wave_step && wave_step->active());
                const double lead_s = (duty - ph) / swing_span * gait.swing_duration_s;
                const bool approaching_departure = coordinate_wave_transfer && planned_stance &&
                    lead_s >= 0.0 && lead_s <= kLoadResponseS;
                const bool swing_window = !planned_stance && safety.leg_enabled[leg] && !recovery_touchdown &&
                    !(wave_step && wave_step->active() && wave_step->leg() == leg);
                const bool reserved = coordinate_wave_transfer && transfer.pending() && wave_exchange_window_;
                const bool preparation_window = reserved
                    ? can_prepare && wave_exchange_window_->contains(exchange_now)
                    : swing_window || (can_prepare && approaching_departure);
                const bool was_loaded = observed_wave_load &&
                    waveSwingFootLoaded(true, load_n, est.foot_contacts[leg]);
                const int receiver = contralateralSameRowPartner(leg);
                const bool missing_receiver = gait.in_stance[receiver] && safety.leg_enabled[receiver] &&
                    !est.foot_contacts[receiver] && have_support_foot_world_z_[receiver];
                const bool scheduled_safe = gait.support_liftoff_safe_to_lift[leg];
                const double time_left = reserved
                    ? wave_exchange_window_->swingBudget(exchange_now)
                    : swing_window ? (1.0 - ph) / swing_span * gait.swing_duration_s
                                   : preparation_window ? gait.swing_duration_s : 0.0;
                const bool propose_transfer = starting_from_stance && was_loaded &&
                    missing_receiver && !scheduled_safe;
                const bool retry_deferred = coordinate_wave_transfer && (*deferred_exchange)[leg] &&
                    starting_from_stance && scheduled_safe;
                const auto& preview = stance_exit_previews_[leg_index];
                const bool prepare_fitted_release = coordinate_wave_transfer && allow_independent_wave_fit &&
                    starting_from_stance && was_loaded && scheduled_safe &&
                    (!use_stance_kinematics || approaching_departure) &&
                    preview &&
                    preview->nominal_minimum_s.value_or(0.0) > time_left;
                const bool prepared_entry_donor = wave_entry_booking && wave_entry_booking->donor == leg &&
                    have_stance_pos_[leg_index];
                double loaded_margin = -1.0;
                bool receiver_fills_gap = false;
                std::optional<SupportAssessment> planning_support;
                int planned_receiver = -1;
                const LocomotionStabilityConfig policy{};
                const double tilt = std::hypot(est.body_twist_state.twist_pos_rad.x,
                                               est.body_twist_state.twist_pos_rad.y);
                const double margin_required = policy.min_margin_required_m + std::clamp(0.04 * tilt, 0.0, 0.05);
                if (observed_wave_load && preparation_window &&
                    (transfer.pending() || propose_transfer || retry_deferred ||
                        prepare_fitted_release || prepared_entry_donor)) {
                    if (!loaded_wave_support) {
                        loaded_wave_support = assessSupportState(est, intent, gait, geometry_, safety);
                        loaded_wave_support->foot_xy_body_m = loaded_wave_support->actual_foot_xy_body_m;
                        for (int other = 0; other < kNumLegs; ++other) {
                            // An expected landing or a touching but unloaded foot
                            // does not enlarge the support polygon.
                            loaded_wave_support->effective_support[other] = safety.leg_enabled[other] &&
                                (gait.in_stance[other] || (coordinate_wave_transfer &&
                                    gait.stability_hold_stance[other] && waveSupportReserved(other))) &&
                                est.foot_contacts[other] &&
                                loaded_wave_support->support_point_source[other] == SupportPointSource::JointFk &&
                                waveSwingFootLoaded(true, est.foot_normal_impulse_ns[other] / dt_s, true);
                        }
                    }
                    loaded_margin = supportPolygonClearanceExcludingLeg(
                        *loaded_wave_support, leg, margin_required, policy.support_inset_m);
                    if (propose_transfer && loaded_margin < 0.0 &&
                        loaded_wave_support->support_point_source[receiver] == SupportPointSource::JointFk) {
                        auto with_receiver = *loaded_wave_support;
                        with_receiver.effective_support[receiver] = true;
                        receiver_fills_gap = supportPolygonClearanceExcludingLeg(
                            with_receiver, leg, margin_required, policy.support_inset_m) >= 0.0;
                        if (coordinate_wave_transfer) {
                            planning_support = with_receiver;
                            planned_receiver = receiver;
                        }
                    } else if (retry_deferred || prepare_fitted_release || prepared_entry_donor) {
                        planning_support = *loaded_wave_support;
                    }
                    if (coordinate_wave_transfer && transfer.pending() && wave_receiving_group_) {
                        auto observed_group = *loaded_wave_support;
                        observed_group.effective_support.fill(false);
                        for (int support_leg : wave_receiving_group_->legs) {
                            observed_group.effective_support[support_leg] =
                                loaded_wave_support->effective_support[support_leg];
                        }
                        loaded_margin = supportPolygonClearanceExcludingLeg(
                            observed_group, leg, margin_required, policy.support_inset_m);
                    }
                }
                const bool has_receiving_stance = swing_window && observed_wave_load &&
                    std::isfinite(load_n) && load_n >= 0.0 && loaded_margin >= 0.0 && scheduled_safe &&
                    (!use_stance_kinematics || coordinate_wave_transfer) &&
                    (!coordinate_wave_transfer || wave_receiving_group_) &&
                    time_left >= waveSwingActuatorBudgetS();
                const bool in_release_window = has_receiving_stance &&
                    (!reserved || exchange_now >= wave_exchange_window_->release_us);
                const bool donor_ready = in_release_window && !was_loaded;
                bool ready = donor_ready;
                // Support evidence excludes the donor. Observe it on
                // every eligible prepared sample, including one with a
                // loaded donor that cannot yet depart.
                // Prepare load transfer in the pre-release interval of
                // the actual successor booking. Admission itself still
                // requires the original release time and live evidence.
                const bool following_preload = following && following->donor == leg && has_receiving_stance;
                const bool sample_prepared_support = reserved && measured_reservation && prepare_backup &&
                    alternate_support_mode == 2 && prepared_entry_donor && (in_release_window || following_preload);
                const SupportExchangePose exchange_pose{
                    measured_origin, est.body_twist_state.twist_pos_rad,
                    measured_rotation * est.body_twist_state.body_trans_mps.raw(),
                    est.body_twist_state.twist_vel_radps};
                const auto alternate_request = [&](unsigned primary, int replace, double preparation_s) {
                    WaveAlternateSupportRequest request;
                    request.pose = exchange_pose;
                    request.primary_mask = primary;
                    request.replace_leg = replace;
                    request.margin_m = margin_required;
                    request.inset_m = policy.support_inset_m;
                    request.preparation_s = preparation_s;
                    request.dt_s = command_dt_s;
                    request.rate_scale = walkSlewNoLoadFraction();
                    const auto com = loaded_wave_support->projected_com_xy_m;
                    request.projected_com_body_m = {com.x, com.y, 0.0};
                    LegFK fk;
                    for (int foot = 0; foot < kNumLegs; ++foot) {
                        const auto& quality = est.joint_state_quality[foot];
                        if (foot == leg || !safety.leg_enabled[foot] || !quality.position_valid ||
                            quality.source != JointStateSource::Simulated) continue;
                        const auto& geo = geometry_.legGeometry[foot];
                        const auto measured = fk.footInBodyFrame(est.leg_states[foot], geo).pos_body_m;
                        request.feet[foot] = WaveApproachFoot{issued_targets->leg_states[foot],
                            est.leg_states[foot], exchange_pose.toWorld(measured, 0.0)};
                        request.eligible_mask |= 1u << foot;
                    }
                    return request;
                };
                const auto support_horizon = [&](const WaveReceivingGroup& group, double max_s, bool brake = false,
                                                 WaveSupportProjection plane = WaveSupportProjection::BodyPlane) {
                    std::array<Vec3, 3> anchors{};
                    for (std::size_t index = 0; index < group.legs.size(); ++index) {
                        const int foot = group.legs[index];
                        if (!safety.leg_enabled[foot] ||
                            (!est.foot_contacts[foot] && !have_support_foot_world_z_[foot])) {
                            return WaveSupportForecast{0.0, WaveSupportForecast::Limit::MissingGeometry, foot};
                        }
                        anchors[index] = exchange_pose.toWorld(LegFK{}.footInBodyFrame(
                            est.leg_states[foot], geometry_.legGeometry[foot]).pos_body_m, 0.0);
                        if (!est.foot_contacts[foot]) {
                            anchors[index].z = support_foot_world_z_[foot] +
                                measured_origin.z - contact_geometry_height_m;
                        }
                    }
                    const auto com = loaded_wave_support->projected_com_xy_m;
                    if (brake) {
                        return forecastBrakedSupport(exchange_pose, geometry_.legGeometry, group.legs, anchors,
                            {com.x, com.y, 0.0}, max_s, margin_required, policy.support_inset_m, kLoadResponseS);
                    }
                    return forecastWaveSupport(exchange_pose, geometry_.legGeometry, group.legs, anchors,
                        {com.x, com.y, 0.0}, max_s, margin_required, policy.support_inset_m, 0.0, plane);
                };
                int next_donor = -1;
                unsigned following_receiver_mask = 0;
                Vec3 nominal_exchange_landing_body;
                const double exchange_cycle_s = gait.swing_duration_s / swing_span;
                const auto lead_to_departure = [&](int foot) {
                    const double phase = gait.phase[foot];
                    return phase < duty ? (duty - phase) * exchange_cycle_s
                        : (*deferred_exchange)[foot] ? 0.0 : exchange_cycle_s;
                };
                const auto fit_exchange_swing = [&](double available_s, double delay_s,
                                                    const WaveReceivingGroup& group) {
                    const auto& quality = est.joint_state_quality[leg];
                    if (!have_support_foot_world_z_[leg] || !quality.position_valid || !quality.velocity_valid ||
                        quality.source != JointStateSource::Simulated) return RateFeasibleSwingResult{};
                    const auto& geo = geometry_.legGeometry[leg];
                    const auto sw = swingInputs(anchor, f_hz, 0.0);
                    const auto plan = resolveSwingPlan(kinematic_est, swing_motion, sw);
                    const Vec3 up = measured_rotation.transpose() * Vec3{0, 0, 1};
                    const double ground = support_foot_world_z_[leg] - contact_geometry_height_m;
                    Vec3 landing = swingWaypoint(plan, geo, 1.0, 0.0, anchor.z);
                    const double landing_height = up.x * landing.x + up.y * landing.y + up.z * landing.z;
                    landing = landing + up * (ground - landing_height);
                    nominal_exchange_landing_body = landing;
                    const double slot_s = std::min(available_s, WaveStepExecutor::kMaximumSwingS);
                    double next_lead_s = delay_s + slot_s;
                    for (int candidate : group.legs) {
                        if (!safety.leg_enabled[candidate]) continue;
                        const double lead = lead_to_departure(candidate);
                        if (lead < next_lead_s) {
                            next_lead_s = lead;
                            next_donor = candidate;
                        }
                    }
                    std::function<double(const RateFeasibleSwing&, const Vec3&)> following_support;
                    if (next_donor >= 0 && delay_s + slot_s < next_lead_s + gait.swing_duration_s) {
                        std::array<std::optional<Vec3>, kNumLegs> anchors{};
                        const double touchdown_s = delay_s + slot_s;
                        for (int foot = 0; foot < kNumLegs; ++foot) {
                            const auto& proof = est.joint_state_quality[foot];
                            const bool reserved_support =
                                std::find(group.legs.begin(), group.legs.end(), foot) != group.legs.end();
                            const bool still_planted = gait.in_stance[foot] &&
                                (duty - gait.phase[foot]) * exchange_cycle_s >= touchdown_s;
                            if (foot == leg || foot == next_donor || !safety.leg_enabled[foot] ||
                                !proof.position_valid || proof.source != JointStateSource::Simulated ||
                                !(reserved_support || still_planted)) continue;
                            const auto& support_geo = geometry_.legGeometry[foot];
                            if (est.foot_contacts[foot]) {
                                anchors[foot] = exchange_pose.toWorld(LegFK{}.footInBodyFrame(
                                    est.leg_states[foot], support_geo).pos_body_m, 0.0);
                            } else if (still_planted && have_last_emitted_target_[foot] &&
                                       have_support_foot_world_z_[foot]) {
                                // A scheduled stance foot still finishing its
                                // landing is conditional until the bus observes load.
                                Vec3 receiver = exchange_pose.toWorld(last_emitted_target_[foot], 0.0);
                                receiver.z = support_foot_world_z_[foot] + measured_origin.z -
                                    contact_geometry_height_m;
                                const auto target = LegIK::solveReachableFoot(
                                    FootTarget{exchange_pose.toBody(receiver, 0.0)}, support_geo);
                                if (!target) continue;
                                const double rate_scale = walkSlewNoLoadFraction();
                                const auto issued = swingJointTravelTime(
                                    issued_targets->leg_states[foot], *target, support_geo, rate_scale);
                                const auto measured = swingJointTravelTime(
                                    est.leg_states[foot], *target, support_geo, rate_scale);
                                if (issued && measured && std::max(*issued, *measured) <= touchdown_s) {
                                    anchors[foot] = receiver;
                                    following_receiver_mask |= 1u << foot;
                                }
                            }
                        }
                        const auto com = loaded_wave_support->projected_com_xy_m;
                        following_support = [&, anchors, com](
                            const RateFeasibleSwing& fitted, const Vec3& predicted_toe) {
                            const double start_s = delay_s + fitted.duration_s;
                            auto available_anchors = anchors;
                            Vec3 planted = exchange_pose.toWorld(predicted_toe, start_s);
                            planted.z = measured_origin.z + ground;
                            available_anchors[leg] = planted;
                            return forecastFollowingWaveSupport(exchange_pose, geometry_,
                                available_anchors, leg, next_donor, {com.x, com.y, 0.0}, start_s,
                                kLoadResponseS + WaveStepExecutor::kMaximumSwingS + WaveStepExecutor::kLandingGraceS,
                                margin_required, policy.support_inset_m);
                        };
                    }
                    const RateFeasibleSwingRequest request{
                        issued_targets->leg_states[leg], est.leg_states[leg],
                        swingWaypoint(plan, geo, 0.5, 0.0, anchor.z), landing, up, ground,
                        slot_s, command_dt_s, walkSlewNoLoadFraction(),
                        wave_ascent_wait_enabled || vecNorm(wave_support_shift_goal_world_) > 0.0,
                        wave_ascent_wait_enabled ? kMinFittedToeRiseM : 0.0
                    };
                    const auto fit = selectRateFeasibleSwing(request, geo, true, following_support);
                    static const bool sampled_flight_audit = [] {
                        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_SAMPLED_FLIGHT_AUDIT");
                        return value && value[0] == '1' && value[1] == '\0';
                    }();
                    if (sampled_flight_audit && traceFootholdReach && wave_ascent_wait_enabled && delay_s == 0.0 &&
                        wave_exchange_window_ && raw_sim_sample &&
                        raw_sim_sample->valid && raw_sim_sample->bus_ok &&
                        raw_sim_sample->sample_id == est.sample_id && raw_sim_sample->has_foot_contact_observation &&
                        raw_sim_sample->has_foot_normal_impulse &&
                        raw_sim_sample->foot_normal_impulse_ns[leg] >= 0.0 &&
                        raw_sim_sample->foot_normal_impulse_ns[leg] <= kWaveSwingReleaseLoadN * command_dt_s) {
                        const double landing_grace_s = wave_exchange_window_->landing_grace_s;
                        auto sampled = fitSampledWaveSwing(request, geo, exchange_pose.orientation,
                            exchange_pose.angular_rate_body, exchange_pose.velocity_world.z, landing_grace_s);
                        std::fprintf(stderr,
                            "{\"kind\":\"sampled_wave_flight_audit\",\"schema_version\":1,"
                            "\"time_us\":%llu,\"leg\":%d,\"fit\":%s,\"ordinary_fit\":%s,\"slot_s\":%.6f,"
                            "\"predicted_middle_clearance_m\":%.6f,\"predicted_arrival_s\":%.6f}\n",
                            static_cast<unsigned long long>(exchange_now), leg, sampled ? "true" : "false",
                            fit.plan ? "true" : "false", slot_s,
                            sampled ? sampled->predicted_middle_clearance_m : -1.0,
                            sampled ? sampled->predicted_arrival_s : -1.0);
                    }
                    return fit;
                };
                std::optional<RateFeasibleSwing> fitted_swing;
                double fitted_clearance_m = 0.0;
                std::optional<WaveExchangeWindow> proposed_window;
                std::optional<WaveReceivingGroup> proposed_group;
                // The support deadline covers motion and touchdown together.
                // Reserve actuator response and two distinct contact samples.
                const double kGraceS = reserved ? wave_exchange_window_->landing_grace_s
                    : wave_ascent_wait_enabled
                        ? std::min(WaveStepExecutor::kLandingGraceS,
                                   1.0 / hexapod_dynamics::kServoOmegaN + 2.0 * command_dt_s)
                        : WaveStepExecutor::kLandingGraceS;
                const double preparation_s = std::max(kLoadResponseS, approaching_departure ? lead_s : 0.0);
                WaveSupportForecast proposed_horizon{};
                WaveSupportForecast fitted_horizon{};
                std::optional<double> fitted_following_support_s;
                std::optional<body_foothold::WaveBookingBudget> shadow_booking;
                const auto post_clearance_motion_s = [](const RateFeasibleSwing& swing) {
                    const double descent_start_s =
                        !swing.world_departure && swing.profile == SwingJointProfile::Smoothstep
                            ? swing.lift_s : swing.descent_start_s;
                    return swing.duration_s - descent_start_s;
                };
                const bool offered_entry_donor = !wave_entry_booking || prepared_entry_donor;
                if (coordinate_wave_transfer && offered_entry_donor && preparation_window &&
                    wave_exchange_donor_ == -1 && !wave_step->active() && planning_support) {
                    // A lightly loaded, measured stance foot may take load
                    // during preparation. Release still uses the observed
                    // loaded hull and the same selected three feet.
                    for (int foot = 0; foot < kNumLegs; ++foot) {
                        const double normal = est.foot_normal_impulse_ns[foot] / dt_s;
                        if (gait.in_stance[foot] && safety.leg_enabled[foot] && est.foot_contacts[foot] &&
                            std::isfinite(normal) && normal > 0.0 &&
                            planning_support->support_point_source[foot] == SupportPointSource::JointFk) {
                            planning_support->effective_support[foot] = true;
                        }
                    }
                    if (wave_entry_booking) {
                        // Carry the prepared primary into the ordinary
                        // reach, timing and measured release checks.
                        for (int foot = 0; foot < kNumLegs; ++foot) {
                            if (!(wave_entry_booking->primary_mask & (1u << foot))) {
                                planning_support->effective_support[foot] = false;
                            }
                        }
                    }
                    proposed_group = selectWaveReceivingGroup(
                        *planning_support, leg, planned_receiver, margin_required, policy.support_inset_m,
                        [&](const WaveReceivingGroup& group) {
                            return support_horizon(
                                group, preparation_s + WaveStepExecutor::kMaximumSwingS + kGraceS).duration_s;
                        });
                    if (proposed_group) {
                        proposed_horizon = support_horizon(
                            *proposed_group, preparation_s + WaveStepExecutor::kMaximumSwingS + kGraceS);
                    }
                }
                bool start = coordinate_wave_transfer
                    ? observed_wave_load && preparation_window && wave_exchange_donor_ == -1 && !wave_step->active() &&
                        proposed_group.has_value()
                    : propose_transfer && receiver_fills_gap;
                if (coordinate_wave_transfer &&
                    ((!wave_step->active() && transfer.pending() && (ready || sample_prepared_support)) || start)) {
                    const auto& group = start ? *proposed_group : *wave_receiving_group_;
                    const auto support_plane = prepared_entry_donor
                        ? WaveSupportProjection::GravityPlane : WaveSupportProjection::BodyPlane;
                    const auto forecast = start ? proposed_horizon
                        : support_horizon(group, time_left + kGraceS, false, support_plane);
                    double horizon_s = forecast.duration_s;
                    if (!start && prepared_entry_donor && issued_targets) {
                        // The fitted swing has to fit both receiving
                        // triangles. A long primary forecast by itself must
                        // not spend the alternate's shorter stance window.
                        const unsigned alternate = wave_entry_booking->alternate_mask;
                        WaveReceivingGroup backup{};
                        unsigned members = 0;
                        for (int foot = 0; foot < kNumLegs; ++foot) {
                            if (alternate & (1u << foot)) backup.legs[members++] = foot;
                        }
                        const double primary_s = horizon_s;
                        horizon_s = std::min(horizon_s, support_horizon(backup, horizon_s, false, support_plane).duration_s);
                        const unsigned reserved_feet = wave_entry_booking->primary_mask | alternate;
                        for (int foot = 0; foot < kNumLegs && horizon_s >= command_dt_s; ++foot) {
                            if (!(reserved_feet & (1u << foot))) continue;
                            const auto& geo = geometry_.legGeometry[foot];
                            const auto& issued = issued_targets->leg_states[foot];
                            const auto anchor = exchange_pose.toWorld(
                                LegFK{}.footInBodyFrame(issued, geo).pos_body_m, 0.0);
                            const auto travel = forecastFixedFootTravel(exchange_pose, geo, issued, anchor,
                                horizon_s, command_dt_s, walkSlewNoLoadFraction());
                            horizon_s = travel ? std::min(horizon_s, travel->reachable_s) : 0.0;
                            if (travel && travel->first_over_rate_s) {
                                horizon_s = std::min(horizon_s,
                                    std::max(0.0, *travel->first_over_rate_s - command_dt_s));
                            }
                        }
                        if (traceFootholdReach) {
                            std::fprintf(stderr,
                                "[wave-prepared-window] time_us=%llu donor=%d primary_s=%.6f common_s=%.6f alternate=%u\n",
                                static_cast<unsigned long long>(exchange_now), leg, primary_s, horizon_s, alternate);
                        }
                    }
                    // Leave one tick for the two-sample release decision and
                    // rounding of the scheduler's wall-clock reservation.
                    const double swing_s = horizon_s - (start ? preparation_s : 0.0) - kGraceS - command_dt_s;
                    const auto fit = fit_exchange_swing(swing_s, start ? preparation_s : 0.0, group);
                    fitted_swing = fit.plan;
                    fitted_clearance_m = fit.predicted_clearance_m;
                    fitted_horizon = forecast;
                    fitted_following_support_s = fit.following_support_s;
                    if (body_foothold::shadowEnabled()) {
                        auto& booking = shadow_booking.emplace();
                        booking.donor = leg;
                        // Same clock as the existing fit. The final tick is
                        // reserved for release confirmation and rounding.
                        booking.support_s = horizon_s;
                        booking.prepare_s = (start ? preparation_s : 0.0) + command_dt_s;
                        booking.touchdown_proof_s = kGraceS;
                        if (fitted_swing) {
                            booking.travel_and_descent_s = post_clearance_motion_s(*fitted_swing);
                        }
                        if (next_donor >= 0) {
                            booking.minimum_following_support_s =
                                body_foothold::Request{}.min_following_support_s;
                            booking.following_support_s = fitted_following_support_s;
                        }
                        const bool fresh = raw_sim_sample && raw_sim_sample->valid && raw_sim_sample->bus_ok &&
                            raw_sim_sample->sample_id == est.sample_id && raw_sim_sample->has_foot_contact_observation &&
                            raw_sim_sample->has_foot_normal_impulse && dt_s > 0.0;
                        for (const int foot : group.legs) {
                            booking.receiving_mask |= 1u << foot;
                            const auto& quality = est.joint_state_quality[foot];
                            if (fresh && safety.leg_enabled[foot] && quality.position_valid &&
                                quality.source == JointStateSource::Simulated &&
                                raw_sim_sample->foot_contacts[foot] && waveSwingFootLoaded(
                                    true, raw_sim_sample->foot_normal_impulse_ns[foot] / dt_s, true)) {
                                booking.freshly_loaded_mask |= 1u << foot;
                            }
                        }
                        // A braked geometry horizon is a comparison only. It
                        // does not carry the continuation path's motion fit.
                        const auto braked_s = start ? std::optional{
                            support_horizon(group, preparation_s + WaveStepExecutor::kMaximumSwingS + kGraceS,
                                            true).duration_s} : std::nullopt;
                        body_foothold::traceWaveBooking(booking, exchange_now, est.sample_id,
                                                       start ? "proposal" : "release_screen",
                                                       "staged_from_legacy_fit", braked_s);

                        const auto& donor_quality = est.joint_state_quality[leg];
                        if (fresh && issued_targets && measured_pose_valid && loaded_wave_support &&
                            !gait_clock_reversed && have_support_foot_world_z_[leg] &&
                            donor_quality.position_valid && donor_quality.velocity_valid &&
                            donor_quality.source == JointStateSource::Simulated &&
                            booking.freshly_loaded_mask == booking.receiving_mask) {
                            body_foothold::WavePathRequest request;
                            request.measured_pose = exchange_pose;
                            const auto com = loaded_wave_support->projected_com_xy_m;
                            request.projected_com_body = {com.x, com.y, 0.0};
                            request.issued = issued_targets->leg_states[leg];
                            request.measured = est.leg_states[leg];
                            request.budget = booking;
                            request.budget.support_s = start
                                ? booking.prepare_s + std::min(gait.swing_duration_s,
                                    WaveStepExecutor::kMaximumSwingS) + kGraceS
                                : time_left + kGraceS;
                            const auto& geo = geometry_.legGeometry[leg];
                            // Keep one world landing for the comparison, even when
                            // the legacy continuation has no fitted swing.
                            const Vec3 landing_body = fitted_swing
                                ? LegFK{}.footInBodyFrame(fitted_swing->landing, geo).pos_body_m.raw()
                                : nominal_exchange_landing_body;
                            const double reference_arrival_s = fitted_swing ? fitted_swing->arrival_s
                                : request.budget.support_s - request.budget.prepare_s - kGraceS;
                            request.landing_world = exchange_pose.toWorld(landing_body,
                                (start ? preparation_s : 0.0) + std::max(0.0, reference_arrival_s));
                            request.landing_world.z = support_foot_world_z_[leg];
                            // Determine the next due leg against this screen's
                            // deadline. The legacy path may have used a shorter slot.
                            double next_lead_s = request.budget.support_s;
                            request.budget.minimum_following_support_s.reset();
                            for (const int foot : group.legs) {
                                const double lead = lead_to_departure(foot);
                                if (lead < next_lead_s) {
                                    next_lead_s = lead;
                                    request.next_donor = foot;
                                }
                            }
                            if (request.next_donor >= 0) {
                                request.budget.minimum_following_support_s =
                                    body_foothold::Request{}.min_following_support_s;
                            }
                            const double following_end_s = request.budget.support_s +
                                request.budget.minimum_following_support_s.value_or(0.0);
                            for (int foot = 0; foot < kNumLegs; ++foot) {
                                const auto& quality = est.joint_state_quality[foot];
                                const bool reserved_foot = (booking.receiving_mask & (1u << foot)) != 0u;
                                const bool remains_in_stance = gait.in_stance[foot] &&
                                    (duty - gait.phase[foot]) * exchange_cycle_s >= following_end_s;
                                if (foot != leg && (reserved_foot || remains_in_stance) &&
                                    safety.leg_enabled[foot] && quality.position_valid &&
                                    quality.source == JointStateSource::Simulated &&
                                    raw_sim_sample->foot_contacts[foot] && waveSwingFootLoaded(
                                        true, raw_sim_sample->foot_normal_impulse_ns[foot] / dt_s, true)) {
                                    request.measured_plants_world[foot] = exchange_pose.toWorld(
                                        LegFK{}.footInBodyFrame(est.leg_states[foot],
                                            geometry_.legGeometry[foot]).pos_body_m, 0.0);
                                    if (reserved_foot) request.issued_receivers[foot] = issued_targets->leg_states[foot];
                                }
                            }
                            request.dt_s = command_dt_s;
                            request.rate_scale = walkSlewNoLoadFraction();
                            request.margin_m = margin_required;
                            request.inset_m = policy.support_inset_m;
                            request.brake_response_s = kLoadResponseS;
                            for (const auto& path : body_foothold::previewWavePaths(request, geometry_)) {
                                body_foothold::traceWavePath(path, exchange_now, est.sample_id,
                                                           start ? "proposal" : "release_screen");
                            }
                        }
                    }
                    if (start && fitted_swing) {
                        proposed_window = WaveExchangeWindow::book(exchange_now, preparation_s,
                            fitted_swing->duration_s, kGraceS, horizon_s);
                        if (proposed_window && prepared_entry_donor) {
                            proposed_window->prepared_support_s =
                                fit.shortest_candidate_slot_s.value_or(fitted_swing->duration_s) +
                                kGraceS + command_dt_s;
                        }
                    }
                    if (traceFootholdReach) {
                        unsigned support_mask = 0;
                        for (int foot : group.legs) support_mask |= 1u << foot;
                        std::fprintf(stderr, "[wave-exchange-fit] time_us=%llu leg=%d donor_n=%.6f "
                            "left_s=%.6f support_s=%.6f support_limit=%d support_leg=%d budget_s=%.6f shortest_s=%.6f "
                            "fit=%d stage=%s selected_s=%.6f predicted_clearance_mm=%.3f support_mask=%u\n",
                            static_cast<unsigned long long>(exchange_now), leg, load_n, time_left,
                            horizon_s, static_cast<int>(forecast.limit), forecast.limiting_leg, swing_s,
                            fit.shortest_candidate_slot_s.value_or(-1.0), fitted_swing.has_value(),
                            start ? "prepare" : "release", fitted_swing ? fitted_swing->duration_s : -1.0,
                            fitted_swing ? fit.predicted_clearance_m * 1000.0 : -1.0, support_mask);
                        if (fit.following_support_s) {
                            std::fprintf(stderr, "[wave-following-support] time_us=%llu leg=%d next=%d "
                                "first_s=%.6f selected_s=%.6f shift_m=%.6f stage=%s receivers=%u\n",
                                static_cast<unsigned long long>(exchange_now), leg, next_donor,
                                *fit.first_fit_following_support_s, *fit.following_support_s,
                                fit.landing_shift_m, start ? "prepare" : "release", following_receiver_mask);
                        }
                    }
                    start = start && proposed_window.has_value();
                }
                const auto fit_vertical_departure = [&](const RateFeasibleSwing& fit, double landing_frame_s) {
                    const auto& geo = geometry_.legGeometry[leg];
                    Vec3 landing = exchange_pose.toWorld(
                        LegFK{}.footInBodyFrame(fit.landing, geo).pos_body_m, landing_frame_s);
                    landing.z = support_foot_world_z_[leg];
                    const auto& quality = est.joint_state_quality[leg];
                    const bool reserve_plant_timing = native_bundle &&
                        wavePlantTimingMode() == WavePlantTimingMode::Gate &&
                        quality.position_valid && quality.velocity_valid &&
                        quality.source == JointStateSource::Simulated;
                    return fitWaveWorldDeparture(exchange_pose, geo, issued_targets->leg_states[leg],
                        est.leg_states[leg], landing, fit.duration_s, kGraceS, command_dt_s,
                        walkSlewNoLoadFraction(), {.reserve_plant_timing = reserve_plant_timing,
                            .continue_issued_start = following && following->donor == leg});
                };
                std::optional<RateFeasibleSwing> vertical_fit;
                std::optional<WaveStepExecutor::SupportReservation> stance_reservation;
                if (coordinate_wave_transfer && transfer.pending()) {
                    ready = fitted_swing.has_value();
                    if (ready && measured_reservation) {
                        ready = raw_sim_sample && raw_sim_sample->valid && raw_sim_sample->bus_ok &&
                            raw_sim_sample->sample_id == est.sample_id && raw_sim_sample->has_foot_contact_observation &&
                            raw_sim_sample->has_foot_normal_impulse;
                        WaveStepExecutor::SupportReservation candidate;
                        const double duration_s = fitted_swing->duration_s + kGraceS;
                        for (const int foot : wave_receiving_group_->legs) {
                            if (!ready || !raw_sim_sample->foot_contacts[foot] ||
                                !waveSwingFootLoaded(true, raw_sim_sample->foot_normal_impulse_ns[foot] / dt_s, true)) {
                                ready = false;
                                break;
                            }
                            if (prepare_backup) {
                                candidate.primary_mask |= 1u << foot;
                                continue;
                            }
                            const auto& geo = geometry_.legGeometry[foot];
                            LegFK fk;
                            const Vec3 issued = exchange_pose.toWorld(
                                fk.footInBodyFrame(issued_targets->leg_states[foot], geo).pos_body_m, 0.0);
                            const Vec3 measured = exchange_pose.toWorld(
                                fk.footInBodyFrame(est.leg_states[foot], geo).pos_body_m, 0.0);
                            const auto in_reach = [&](const Vec3& world) {
                                for (const double t : {0.0, duration_s * .5, duration_s}) {
                                    if (!LegIK::solveReachableFoot(FootTarget{exchange_pose.toBody(world, t)}, geo)) {
                                        return false;
                                    }
                                }
                                return true;
                            };
                            if (in_reach(issued)) {
                                candidate.stance_world[foot] = issued;
                            } else if (in_reach(measured)) {
                                // The measured anchor is inside reach. Preserve as much of the
                                // preceding command as the forecast allows before holding it.
                                double inside = 0.0;
                                double outside = 1.0;
                                for (int i = 0; i < 6; ++i) {
                                    const double middle = (inside + outside) * .5;
                                    if (in_reach(measured + (issued - measured) * middle)) inside = middle;
                                    else outside = middle;
                                }
                                candidate.stance_world[foot] = measured + (issued - measured) * inside;
                            } else {
                                ready = false;
                                break;
                            }
                        }
                        if (prepare_backup) {
                            for (int foot = 0; foot < kNumLegs; ++foot) {
                                if (wave_standby_feet_[foot].start_us) candidate.standby_mask |= 1u << foot;
                            }
                            const bool continue_issued_stance = prepared_entry_donor && alternate_support_mode == 2;
                            if (continue_issued_stance) {
                                candidate.standby_mask &= wave_entry_booking->alternate_mask & ~candidate.primary_mask;
                            }
                            ready = ready && candidate.backupsEnabled() && loaded_wave_support.has_value();
                            if (ready) {
                                const unsigned pool = candidate.primary_mask | candidate.standby_mask;
                                unsigned loaded_mask = 0;
                                for (int foot = 0; foot < kNumLegs; ++foot) {
                                    const auto& proof = est.joint_state_quality[foot];
                                    if ((pool & (1u << foot)) && proof.position_valid &&
                                        proof.source == JointStateSource::Simulated && safety.leg_enabled[foot] &&
                                        raw_sim_sample->foot_contacts[foot] &&
                                        waveSwingFootLoaded(true, raw_sim_sample->foot_normal_impulse_ns[foot] / dt_s, true)) {
                                        loaded_mask |= 1u << foot;
                                    }
                                }
                                auto world_support = *loaded_wave_support;
                                projectWaveSupportToGravityPlane(world_support, est, geometry_);
                                candidate.initial_triangles = waveLoadedTriangles(world_support,
                                    loaded_mask, pool, margin_required, policy.support_inset_m);
                                candidate.allow_interval_continuation = interval_continuation;
                                candidate.allow_apex_search = apex_search && fitted_clearance_m <= kMinFittedToeRiseM;
                                const auto predicted = waveLoadedTriangles(world_support,
                                    loaded_mask & projected_load_mask, pool, margin_required, policy.support_inset_m);
                                ready = predicted &&
                                    (candidate.initial_triangles & (std::uint64_t{1} << candidate.primary_mask));
                                if (alternate_support_mode && issued_targets) {
                                    int replace = fitted_horizon.limiting_leg;
                                    if (replace < 0 || !(candidate.primary_mask & (1u << replace))) {
                                        const auto& primary = wave_receiving_group_->legs;
                                        replace = *std::min_element(primary.begin(), primary.end(),
                                            [&](int a, int b) { return projected_load_n[a] < projected_load_n[b]; });
                                    }
                                    const double preparation_s = std::max(0.0,
                                        (static_cast<double>(wave_exchange_window_->deadline_us) -
                                         static_cast<double>(exchange_now)) * 1e-6 - duration_s);
                                    const auto request = alternate_request(candidate.primary_mask, replace, preparation_s);
                                    const auto proposal = planWaveAlternateSupport(request, geometry_);
                                    std::array<std::optional<Vec3>, kNumLegs> issued_anchors{};
                                    bool issued_path_fits = true;
                                    if (continue_issued_stance) {
                                        issued_path_fits = (pool & wave_entry_booking->alternate_mask) ==
                                            wave_entry_booking->alternate_mask;
                                        for (int foot = 0; foot < kNumLegs && issued_path_fits; ++foot) {
                                            if (!(pool & (1u << foot))) continue;
                                            if (!request.feet[foot]) {
                                                issued_path_fits = false;
                                                break;
                                            }
                                            const auto& member = *request.feet[foot];
                                            const auto& geo = geometry_.legGeometry[foot];
                                            const auto anchor = exchange_pose.toWorld(
                                                LegFK{}.footInBodyFrame(member.issued, geo).pos_body_m, 0.0);
                                            const auto issued_path = forecastFixedFootTravel(exchange_pose, geo,
                                                member.issued, anchor, duration_s, command_dt_s, request.rate_scale);
                                            const auto measured_path = forecastFixedFootTravel(exchange_pose, geo,
                                                member.issued, member.planted_world, duration_s, command_dt_s,
                                                request.rate_scale);
                                            issued_path_fits = issued_path && measured_path &&
                                                issued_path->initial_alignment_s <= command_dt_s &&
                                                issued_path->reachable_s >= duration_s && !issued_path->first_over_rate_s &&
                                                measured_path->reachable_s >= duration_s && !measured_path->first_over_rate_s;
                                            issued_anchors[foot] = anchor;
                                        }
                                    }
                                    std::uint64_t observed = 0;
                                    for (auto offered = candidate.initial_triangles & predicted; offered; offered &= offered - 1) {
                                        const unsigned mask = std::countr_zero(offered);
                                        if (mask & (1u << request.replace_leg)) continue;
                                        if (continue_issued_stance &&
                                            (!issued_path_fits || mask != wave_entry_booking->alternate_mask)) continue;
                                        std::array<int, 3> legs{};
                                        std::array<Vec3, 3> anchors{};
                                        std::size_t i = 0;
                                        bool rate_feasible = true;
                                        for (int foot = 0; foot < kNumLegs; ++foot) {
                                            if (!(mask & (1u << foot))) continue;
                                            const auto& member = *request.feet[foot];
                                            legs[i] = foot;
                                            anchors[i++] = member.planted_world;
                                            if (!continue_issued_stance) {
                                                const auto travel = forecastFixedFootTravel(exchange_pose,
                                                    geometry_.legGeometry[foot], member.issued, member.planted_world,
                                                    duration_s, command_dt_s, request.rate_scale);
                                                rate_feasible &= travel && travel->initial_alignment_s <= command_dt_s &&
                                                    travel->reachable_s >= duration_s && !travel->first_over_rate_s;
                                            }
                                        }
                                        const auto support = forecastWaveSupport(exchange_pose, geometry_.legGeometry,
                                            legs, anchors, request.projected_com_body_m, duration_s,
                                            margin_required, policy.support_inset_m, 0.0,
                                            prepared_entry_donor ? WaveSupportProjection::GravityPlane
                                                                 : WaveSupportProjection::BodyPlane);
                                        if (rate_feasible && support.duration_s >= duration_s) observed |= std::uint64_t{1} << mask;
                                    }
                                    const auto previous = wave_alternate_evidence_;
                                    const auto qualified = previous.sample && est.sample_id == previous.sample + 1 &&
                                    // An issued alternate already excludes the limiting foot
                                    // on each sample. The same measured triangle can cover
                                    // a different limiting primary foot on the next sample.
                                        previous.primary == candidate.primary_mask &&
                                        (continue_issued_stance || previous.replaced_leg == request.replace_leg)
                                        ? previous.triangles & observed : std::uint64_t{0};
                                    wave_alternate_evidence_ = {
                                        est.sample_id, observed, candidate.primary_mask, request.replace_leg};
                                    prepared_receivers_certified = continue_issued_stance && qualified != 0;
                                    bool measured_receiving_pair = false;
                                    if (following_preload && exchange_now < wave_exchange_window_->release_us) {
                                        // Grounded unloading can use both live
                                        // receiving footprints while the
                                        // future limiting receiver is unresolved.
                                        // These samples never count as release proof.
                                        const auto pair = (std::uint64_t{1} << candidate.primary_mask) |
                                            (std::uint64_t{1} << following->alternate_mask);
                                        measured_receiving_pair = (candidate.initial_triangles & pair) == pair;
                                        prepared_receivers_certified = measured_receiving_pair && wave_following_preload_sample_ &&
                                            est.sample_id == wave_following_preload_sample_ + 1;
                                        wave_following_preload_sample_ = measured_receiving_pair ? est.sample_id : 0;
                                    }
                                    if (wave_load_feedback_enabled && prepared_receivers_certified) {
                                        certified_load_receivers = candidate.primary_mask | wave_entry_booking->alternate_mask;
                                    }
                                    if (traceFootholdReach) {
                                        std::fprintf(stderr, "[wave-alternate-support] time_us=%llu leg=%d sample=%llu "
                                            "primary=%u replace=%d proposed=%u shift_mm=%.3f preparation_fits=%d "
                                            "observed=%llu qualified=%llu limit=%d limit_leg=%d "
                                            "preload_pair=%d preload_certified=%d\n",
                                            static_cast<unsigned long long>(exchange_now), leg,
                                            static_cast<unsigned long long>(est.sample_id), candidate.primary_mask,
                                            request.replace_leg, proposal.backup_mask, 1000.0 * vecNorm(proposal.body_shift_world),
                                            proposal.preparation_fits, static_cast<unsigned long long>(observed),
                                            static_cast<unsigned long long>(qualified), static_cast<int>(proposal.limit),
                                            proposal.limiting_leg, static_cast<int>(measured_receiving_pair),
                                            static_cast<int>(prepared_receivers_certified && following_preload &&
                                                exchange_now < wave_exchange_window_->release_us));
                                    }
                                    if (alternate_support_mode == 2) {
                                        ready &= qualified != 0;
                                        candidate.initial_triangles = qualified | (std::uint64_t{1} << candidate.primary_mask);
                                        candidate.allow_prequalified_backups = true;
                                        candidate.prefer_measured_backup = true;
                                        if (continue_issued_stance && ready) {
                                            candidate.tracks_issued_stance = true;
                                            candidate.tracks_issued_height = wave_load_feedback_enabled;
                                            candidate.stance_world = issued_anchors;
                                            if (interval_continuation && wave_load_feedback_enabled) {
                                                // The commit sample already has measured endpoint
                                                // proof. Carry that geometry into the existing
                                                // one-interval check on the first owned sample.
                                                auto& release_z = candidate.initial_support_toe_z.emplace();
                                                for (int foot = 0; foot < kNumLegs; ++foot) {
                                                    if (!(pool & (1u << foot))) continue;
                                                    const Vec3 toe = LegFK{}.footInBodyFrame(est.leg_states[foot],
                                                        geometry_.legGeometry[foot]).pos_body_m;
                                                    release_z[foot] = exchange_pose.toWorld(toe, 0.0).z;
                                                }
                                            }
                                        }
                                    }
                                }
                                if (raw_wave_contact && issued_targets && measured_pose_valid &&
                                    (vertical_departure || traceFootholdReach)) {
                                    const auto& geo = geometry_.legGeometry[leg];
                                    const auto preview = previewWaveDeparture(exchange_pose, geo,
                                        issued_targets->leg_states[leg], est.leg_states[leg],
                                        candidate.primary_mask, projected_load_n);
                                    if (vertical_departure && ready && preview &&
                                        (projected_load_mask & candidate.primary_mask) == candidate.primary_mask) {
                                        vertical_fit = fit_vertical_departure(*fitted_swing, fitted_swing->arrival_s);
                                    }
                                    if (traceFootholdReach && preview) {
                                        std::fprintf(stderr, "[wave-departure-preview] time_us=%llu donor=%d "
                                            "weakest_foot=%d projected_n=%.6f separation_m=%.6f "
                                            "tracking_error_rad=%.6f backup_proven=%d vertical_fit=%d\n",
                                            static_cast<unsigned long long>(exchange_now), leg,
                                            preview->limiting_foot, preview->weakest_projected_load_n,
                                            preview->donor_target_separation_m, preview->donor_tracking_error_rad,
                                            (predicted & ~(std::uint64_t{1} << candidate.primary_mask)) != 0,
                                            vertical_fit.has_value());
                                    }
                                }
                                if (vertical_departure) ready = ready && vertical_fit.has_value();

                                if (!ready && traceFootholdReach) {
                                    std::fprintf(stderr, "[wave-load-preview] time_us=%llu leg=%d loaded=%u projected=%u\n",
                                        static_cast<unsigned long long>(exchange_now), leg, loaded_mask, projected_load_mask);
                                }
                            }
                        }
                        if (sample_prepared_support) {
                            ready &= donor_ready;
                            if (wave_load_feedback_enabled && vertical_departure) {
                                // Keep the existing two-sample handoff proof. The
                                // vertical preparation can run before the free fit
                                // owns the foot, under the certified receivers.
                                ready &= raw_wave_contact &&
                                    (raw_sim_sample->foot_plane_clearance_valid_mask & (1u << leg)) &&
                                    !raw_sim_sample->foot_contacts[leg] &&
                                    raw_sim_sample->foot_plane_clearance_m[leg] > 0.0;
                            }
                        }
                        if (ready) stance_reservation = candidate;
                        if (traceFootholdReach) {
                            std::fprintf(stderr, "[wave-stance-reservation] time_us=%llu leg=%d action=%s\n",
                                static_cast<unsigned long long>(exchange_now), leg, ready ? "ready" : "defer");
                        }
                    }
                }
                const bool handoff_live = measuredHandoffEnabled() && coordinate_wave_transfer;
                const bool handoff_shadow = measuredHandoffShadowEnabled() && coordinate_wave_transfer;
                const bool handoff_caller = handoff_live || handoff_shadow;
                // Continuity uses the pre-slew requested demand vs the booked
                // request (not slew-limited cmd_twist). Stop/reverse/heading
                // while InFlight requests Return; Preparing still cancels.
                const PlanarMotionCommand requested_demand = planarMotionCommand(intent);
                bool same_command = intent.requested_mode == RobotMode::WALK;
                if (const auto* active = measured_handoff_.activeRequest();
                    active && active->booked_demand.valid) {
                    same_command = requestedMotionContinues(
                        active->booked_demand.vx_mps, active->booked_demand.vy_mps,
                        active->booked_demand.yaw_rate_radps, requested_demand.vx_mps,
                        requested_demand.vy_mps, requested_demand.yaw_rate_radps, true,
                        intent.requested_mode == RobotMode::WALK);
                }
                MeasuredHandoffCoordinator::Decision handoff_decision{};
                bool handoff_release = false;
                if (handoff_live && wave_step && leg == wave_step->leg()) {
                    finish_wave_handoff();
                }
                if (handoff_caller && measured_handoff_.activeRequest() &&
                    measured_handoff_.activeRequest()->donor == leg && wave_receiving_group_ &&
                    wave_exchange_window_) {
                    unsigned loaded_mask = 0;
                    for (int foot = 0; foot < kNumLegs; ++foot) {
                        if (safety.leg_enabled[foot] && est.foot_contacts[foot] &&
                            waveSwingFootLoaded(observed_wave_load,
                                est.foot_normal_impulse_ns[foot] / dt_s, true)) {
                            loaded_mask |= 1u << foot;
                        }
                    }
                    unsigned support_mask = 0;
                    for (int foot : wave_receiving_group_->legs) support_mask |= 1u << foot;
                    const bool donor_ready =
                        ready && exchange_now >= wave_exchange_window_->release_us;
                    // Path membership: tip within WAVE tilt limit and projected COM
                    // still inside the booked triangle with the exchange margin.
                    const double tip_rad = std::hypot(est.body_twist_state.twist_pos_rad.x,
                                                      est.body_twist_state.twist_pos_rad.y);
                    bool body_within_path = false;
                    if (est.has_body_twist_state) {
                        SupportAssessment path_support =
                            loaded_wave_support ? *loaded_wave_support
                                                : assessSupportState(est, intent, gait, geometry_, safety);
                        if (!loaded_wave_support) {
                            path_support.foot_xy_body_m = path_support.actual_foot_xy_body_m;
                        }
                        body_within_path = measuredHandoffBodyWithinPath(
                            tip_rad, path_support, wave_receiving_group_->legs, margin_required,
                            policy.support_inset_m);
                    }
                    MeasuredHandoffCoordinator::Feedback feedback{
                        est.sample_id, exchange_now, loaded_mask, donor_ready, body_within_path,
                        std::nullopt, std::nullopt};
                    if (fitted_swing) {
                        feedback.fitted_swing_s = fitted_swing->duration_s;
                        feedback.measured_support = MeasuredHandoffCoordinator::SupportProof{
                            support_mask, fitted_horizon};
                    }
                    feedback.reserved_support_observed = measured_pose_valid &&
                        tip_rad <= kWaveSwingTiltLimitRad && wave_step && wave_step->leg() == leg &&
                        wave_step->observedReservedSupport(exchange_now, est.sample_id);
                    // Prefer booked world anchors over rebuilt hull membership when the
                    // reservation recorded a path; still require tip/COM membership.
                    if (const auto* active = measured_handoff_.activeRequest();
                        active && active->booked_path.valid && issued_targets && measured_pose_valid) {
                        unsigned measured_points = 0;
                        for (int foot : wave_receiving_group_->legs) {
                            const auto& geo = geometry_.legGeometry[foot];
                            LegFK fk;
                            const Vec3 world = exchange_pose.toWorld(
                                fk.footInBodyFrame(est.leg_states[foot], geo).pos_body_m, 0.0);
                            if (std::isfinite(world.x) && std::isfinite(world.y) &&
                                std::isfinite(world.z)) {
                                feedback.measured_receiver_world[foot] = world;
                                ++measured_points;
                            }
                        }
                        feedback.has_measured_receivers = measured_points == 3;
                        if (feedback.has_measured_receivers) {
                            const auto path = assessBookedSupportPath(
                                active->booked_path, support_mask, loaded_mask,
                                feedback.measured_receiver_world, true);
                            body_within_path = body_within_path && path.anchors_held;
                            feedback.body_within_path = body_within_path;
                        }
                    }
                    handoff_decision = measured_handoff_.update(exchange_now, same_command, feedback);
                    if (traceFootholdReach || handoff_caller) {
                        std::fprintf(stderr,
                            "[measured-handoff] time_us=%llu leg=%d state=%d reason=%d action=%d\n",
                            static_cast<unsigned long long>(exchange_now), leg,
                            static_cast<int>(handoff_decision.state),
                            static_cast<int>(handoff_decision.reason),
                            static_cast<int>(handoff_decision.action));
                    }
                    if (handoff_live) {
                        // Coordinator owns release confirmation; avoid stacking a
                        // second two-sample ready gate on WaveLoadTransfer.
                        ready = false;
                        handoff_release =
                            handoff_decision.action == MeasuredHandoffCoordinator::Action::Release;
                        if (handoff_decision.action == MeasuredHandoffCoordinator::Action::Return &&
                            have_support_foot_world_z_[leg]) {
                            return_owned_wave_step(leg, exchange_pose, support_foot_world_z_[leg],
                                                   handoff_decision.reason);
                        }
                    }
                }
                auto decision = transfer.update(preparation_window, start, est.sample_id, ready);
                struct BodyFootholdIo {
                    body_foothold::MeasuredSnapshot snapshot;
                    body_foothold::Request request;
                    unsigned receiving_mask{};
                };
                const auto build_body_foothold_io = [&]() -> std::optional<BodyFootholdIo> {
                    const WaveReceivingGroup* group =
                        proposed_group ? &*proposed_group
                                       : (wave_receiving_group_ ? &*wave_receiving_group_ : nullptr);
                    const WaveExchangeWindow* window =
                        proposed_window ? &*proposed_window
                                        : (wave_exchange_window_ ? &*wave_exchange_window_ : nullptr);
                    if (!group || (!window && !fitted_swing)) {
                        return std::nullopt;
                    }
                    // Planner contract is Z-up with body XY horizontal (same as host
                    // fixtures). Physics world is Y-up — evaluate in a body-horizontal
                    // working frame so annulus/touchdown screens see coherent points.
                    const double height = commanded_body_height_m;
                    BodyFootholdIo io{};
                    io.snapshot.command_time_us = exchange_now;
                    io.snapshot.acquisition_time_us = exchange_now;
                    io.snapshot.sample_id = est.sample_id;
                    io.snapshot.frame_epoch = 1;
                    io.snapshot.pose_valid = measured_pose_valid || est.has_body_twist_state;
                    io.snapshot.body_position_world = {0.0, 0.0, height};
                    io.snapshot.body_rpy_rad = {};
                    const Vec3 body_twist = measured_rotation.transpose() * exchange_pose.velocity_world;
                    io.snapshot.body_twist_world_mps = {body_twist.x, body_twist.y, 0.0};
                    io.snapshot.body_yaw_rate_radps = exchange_pose.angular_rate_body.z;
                    io.snapshot.intent_generation = 1;
                    io.snapshot.command_identity = 1;
                    io.snapshot.floor_height_m = 0.0;
                    io.snapshot.landing_patch_known = true;
                    for (int foot : group->legs) io.receiving_mask |= 1u << foot;
                    LegFK fk;
                    for (int foot = 0; foot < kNumLegs; ++foot) {
                        auto& evidence = io.snapshot.legs[static_cast<std::size_t>(foot)];
                        evidence.joints_valid = std::isfinite(
                            est.leg_states[foot].joint_state[0].pos_rad.value);
                        evidence.contact_raw = est.foot_contacts[foot];
                        evidence.contact_fused = est.foot_contacts[foot];
                        evidence.load_n = est.foot_normal_impulse_ns[foot] / std::max(dt_s, 1e-6);
                        evidence.joint_age_us = 0;
                        evidence.measured_joints_rad = {
                            est.leg_states[foot].joint_state[0].pos_rad.value,
                            est.leg_states[foot].joint_state[1].pos_rad.value,
                            est.leg_states[foot].joint_state[2].pos_rad.value};
                        const LegState& joints = issued_targets ? issued_targets->leg_states[foot]
                                                               : est.leg_states[foot];
                        evidence.issued_joints_rad = {
                            joints.joint_state[0].pos_rad.value,
                            joints.joint_state[1].pos_rad.value,
                            joints.joint_state[2].pos_rad.value};
                        const Vec3 toe_body =
                            fk.footInBodyFrame(joints, geometry_.legGeometry[foot]).pos_body_m;
                        // Working-frame "world": body toe expressed with chassis at z=height.
                        evidence.stance_anchor_world = {toe_body.x, toe_body.y, toe_body.z + height};
                        // Receiving feet: prefer measured/actual support points so release
                        // screens and fresh search judge the fitted alternate against the
                        // real triangle that must carry the handback / following transition.
                        if (loaded_wave_support && (io.receiving_mask & (1u << foot)) != 0u &&
                            loaded_wave_support->effective_support[static_cast<std::size_t>(foot)]) {
                            const auto& actual =
                                loaded_wave_support
                                    ->actual_foot_xy_body_m[static_cast<std::size_t>(foot)];
                            if (std::isfinite(actual.x) && std::isfinite(actual.y)) {
                                evidence.stance_anchor_world = {actual.x, actual.y, 0.0};
                            }
                        }
                    }
                    io.request.intent_generation = 1;
                    io.request.proposal_identity = est.sample_id;
                    io.request.command_identity = 1;
                    io.request.donor = leg;
                    io.request.next_donor = next_donor;
                    io.request.receiving_mask = io.receiving_mask;
                    io.request.nominal_lift_s = preparation_s;
                    // Window endpoints already net preparation and landing grace;
                    // leave Request reserves at 0 so motionBudgetS / need do not
                    // double-count them (fixtures that pass absolute times still
                    // set reserves explicitly).
                    io.request.preparation_reserve_s = 0.0;
                    io.request.landing_proof_reserve_s = 0.0;
                    io.request.stance_height_m = height;
                    io.request.margin_m = margin_required;
                    io.request.inset_m = policy.support_inset_m;
                    io.request.measured_support_horizon_s = fitted_horizon.duration_s > 0.0
                        ? fitted_horizon.duration_s
                        : proposed_horizon.duration_s;
                    // Only require following when a forecast exists; inventing support
                    // would hide DeadEndNextStep without evidence.
                    io.request.following_support_horizon_s =
                        fitted_following_support_s.value_or(0.0);
                    io.request.following_step_required =
                        next_donor >= 0 && fitted_following_support_s.has_value();
                    io.request.command_dt_s = command_dt_s;
                    io.request.rate_scale = walkSlewNoLoadFraction();
                    if (window) {
                        io.request.earliest_release_s =
                            std::max(0.0, (window->release_us - exchange_now) * 1e-6);
                        io.request.confirm_by_s =
                            std::max(0.0, (window->deadline_us - exchange_now) * 1e-6);
                    } else {
                        io.request.earliest_release_s = preparation_s;
                        io.request.confirm_by_s =
                            preparation_s + fitted_swing->duration_s + kGraceS;
                    }
                    io.request.nominal_touchdown_s =
                        fitted_swing ? fitted_swing->arrival_s : io.request.confirm_by_s;
                    io.request.required_swing_s =
                        fitted_swing ? fitted_swing->duration_s : io.request.confirm_by_s;
                    // Prefer the already-fitted exchange start as donor issued
                    // evidence so planner finalist rate-fit sees the same slot
                    // the controller closed, not a mid-prep plant.
                    if (fitted_swing) {
                        auto& donor_ev =
                            io.snapshot.legs[static_cast<std::size_t>(leg)];
                        donor_ev.issued_joints_rad = {
                            fitted_swing->start.joint_state[0].pos_rad.value,
                            fitted_swing->start.joint_state[1].pos_rad.value,
                            fitted_swing->start.joint_state[2].pos_rad.value};
                        donor_ev.joints_valid = true;
                    }
                    // Seed touchdown from the fitted landing (body XY at floor), not the
                    // current plant — the plant is outside the reach budget mid-exchange.
                    if (fitted_swing) {
                        const Vec3 land_body =
                            fk.footInBodyFrame(fitted_swing->landing, geometry_.legGeometry[leg])
                                .pos_body_m;
                        io.request.nominal_touchdown_world = {land_body.x, land_body.y, 0.0};
                    } else if (io.snapshot.legs[static_cast<std::size_t>(leg)].stance_anchor_world) {
                        const Vec3& plant =
                            *io.snapshot.legs[static_cast<std::size_t>(leg)].stance_anchor_world;
                        io.request.nominal_touchdown_world = {plant.x, plant.y, 0.0};
                    }
                    return io;
                };
                const auto emit_body_foothold_shadow = [&](const char* event) {
                    if (!body_foothold::shadowEnabled()) {
                        return;
                    }
                    if (const auto io = build_body_foothold_io()) {
                        // Observation only: never gates release or mutates ownership.
                        (void)body_foothold::evaluateShadow(io->snapshot, io->request, &geometry_,
                                                            exchange_now, event);
                    }
                };
                std::optional<body_foothold::Decision> live_planner_decision;
                unsigned live_planner_mask = 0;
                const auto publish_body_foothold_live =
                    [&](MeasuredHandoffCoordinator::Request::BookedSupportPath& booked_path) {
                        if (!body_foothold::liveEnabled()) {
                            return;
                        }
                        const auto io = build_body_foothold_io();
                        if (!io) {
                            return;
                        }
                        const auto planner =
                            body_foothold::evaluate(io->snapshot, io->request, &geometry_);
                        booked_path.planner_published = true;
                        booked_path.planner_feasible =
                            planner.kind == body_foothold::DecisionKind::Feasible;
                        booked_path.planner_binding = static_cast<int>(planner.binding);
                        booked_path.planner_sample_id = io->snapshot.sample_id;
                        if (planner.proposal) {
                            booked_path.planner_body_path =
                                static_cast<int>(planner.proposal->body_path);
                            booked_path.donor_touchdown_world = planner.proposal->touchdown_world;
                            booked_path.planner_fitted_arrival_s = planner.proposal->fitted_arrival_s;
                            booked_path.planner_fitted_duration_s =
                                planner.proposal->fitted_duration_s;
                            booked_path.planner_support_reserve_s =
                                planner.proposal->support_reserve_s;
                            booked_path.planner_reach_reserve_m = planner.proposal->reach_reserve_m;
                        }
                        // Publish references into the owner only; swing/body commands stay
                        // on the existing exchange path so unset-flag digests are intact.
                        live_planner_decision = planner;
                        live_planner_mask = io->receiving_mask;
                    };
                if (coordinate_wave_transfer && preparation_window &&
                    (propose_transfer || prepare_fitted_release || retry_deferred || prepared_entry_donor)) {
                    if (traceFootholdReach) {
                        std::fprintf(stderr, "[wave-exchange-proposal] time_us=%llu leg=%d loaded_margin_m=%.6f "
                            "receiver_fills=%d fitted_departure=%d deferred=%d group=%d busy=%d\n",
                            static_cast<unsigned long long>(exchange_now), leg, loaded_margin, receiver_fills_gap,
                            prepare_fitted_release, retry_deferred, proposed_group.has_value(), wave_exchange_donor_ >= 0);
                    }
                    emit_body_foothold_shadow("proposal");
                }
                const auto trace_exchange_timing = [&](double prepare_s, double ascent_wait_s,
                                                       double window_s, double horizon_limit_s) {
                    if (!supportExchangeTimingTraceEnabled() || !wave_receiving_group_ || !fitted_swing ||
                        !raw_sim_sample || !raw_sim_sample->valid || !raw_sim_sample->bus_ok ||
                        raw_sim_sample->sample_id != est.sample_id) return;
                    unsigned receivers = 0;
                    for (int foot : wave_receiving_group_->legs) receivers |= 1u << foot;
                    traceSupportExchangeTiming({
                        TimePointUs{exchange_now}, est.sample_id, GaitType::WAVE, leg, receivers,
                        fitted_horizon, support_horizon(*wave_receiving_group_, horizon_limit_s, true),
                        next_donor, fitted_following_support_s,
                        support_foot_world_z_[leg] - contact_geometry_height_m,
                        command_dt_s, ascent_wait_s, window_s, prepare_s,
                    }, *fitted_swing, est.leg_states[leg], geometry_.legGeometry[leg],
                        measured_rotation.transpose() * Vec3{0.0, 0.0, 1.0});
                };
                using Transfer = WaveLoadTransfer::Decision;
                if (handoff_live && measured_handoff_.inhibitsNewDeparture() &&
                    decision == Transfer::Started &&
                    !(measured_handoff_.activeRequest() &&
                      measured_handoff_.activeRequest()->donor == leg)) {
                    // Keep remaining feet planted: refuse a competing WAVE book
                    // while the coordinator still owns the active boundary.
                    wave_load_transfers_[leg] = {};
                    decision = Transfer::Inactive;
                    if (traceFootholdReach || handoff_live) {
                        std::fprintf(stderr,
                            "[measured-handoff-inhibit] time_us=%llu leg=%d state=%d\n",
                            static_cast<unsigned long long>(exchange_now), leg,
                            static_cast<int>(measured_handoff_.state()));
                    }
                }
                if (coordinate_wave_transfer && decision == Transfer::Started) {
                    wave_exchange_donor_ = leg;
                    wave_receiving_group_ = proposed_group;
                    wave_exchange_window_ = proposed_window;
                    wave_alternate_evidence_ = {};
                    bool handoff_booked = true;
                    if (handoff_caller && proposed_group && proposed_window) {
                        unsigned support_mask = 0;
                        for (int foot : proposed_group->legs) support_mask |= 1u << foot;
                        if (alternate_support_mode && traceFootholdReach && issued_targets && loaded_wave_support) {
                            const double before_release_s = (proposed_window->release_us - exchange_now) * 1e-6;
                            for (int receiver : proposed_group->legs) {
                                const auto request = alternate_request(support_mask, receiver, before_release_s);
                                const auto preparation = planWaveAlternateSupport(request, geometry_);
                                std::fprintf(stderr, "[wave-alternate-booking] time_us=%llu leg=%d sample=%llu "
                                    "primary=%u replace=%d proposed=%u shift_mm=%.3f fits=%d preparation_ms=%.3f limit=%d limit_leg=%d\n",
                                    static_cast<unsigned long long>(exchange_now), leg,
                                    static_cast<unsigned long long>(est.sample_id), support_mask, receiver,
                                    preparation.backup_mask, 1000.0 * vecNorm(preparation.body_shift_world),
                                    preparation.preparation_fits, before_release_s * 1000.0,
                                    static_cast<int>(preparation.limit), preparation.limiting_leg);
                            }
                        }
                        const PlanarMotionCommand booked = planarMotionCommand(intent);
                        MeasuredHandoffCoordinator::Request::BookedSupportPath booked_path{};
                        booked_path.acquisition_sample_id = est.sample_id;
                        booked_path.acquisition_us = exchange_now;
                        booked_path.margin_m = margin_required;
                        booked_path.inset_m = policy.support_inset_m;
                        if (issued_targets && measured_pose_valid) {
                            unsigned anchored = 0;
                            const bool matched_contacts = raw_sim_sample && raw_sim_sample->valid &&
                                raw_sim_sample->bus_ok && raw_sim_sample->sample_id == est.sample_id &&
                                raw_sim_sample->has_foot_contact_observation;
                            for (int foot : proposed_group->legs) {
                                const auto& geo = geometry_.legGeometry[foot];
                                const auto& quality = est.joint_state_quality[foot];
                                const bool contact = matched_contacts ? raw_sim_sample->foot_contacts[foot]
                                                                      : est.foot_contacts[foot];
                                const bool observed_plant = contact && quality.position_valid &&
                                    quality.source == JointStateSource::Simulated;
                                // Drift of a planted receiver is relative to where it actually
                                // touches down. For a provisional receiver keep the issued goal.
                                const auto& joints = observed_plant ? est.leg_states[foot]
                                                                    : issued_targets->leg_states[foot];
                                const Vec3 world = exchange_pose.toWorld(
                                    LegFK{}.footInBodyFrame(joints, geo).pos_body_m, 0.0);
                                if (std::isfinite(world.x) && std::isfinite(world.y) &&
                                    std::isfinite(world.z)) {
                                    booked_path.receiver_world[foot] = world;
                                    ++anchored;
                                }
                            }
                            booked_path.valid = anchored == 3;
                            if (traceFootholdReach && booked_path.valid && matched_contacts &&
                                raw_sim_sample->has_foot_normal_impulse && dt_s > 0.0) {
                                const auto& primary = proposed_group->legs;
                                std::array<Vec3, 3> primary_world{};
                                std::array<double, 3> primary_load_n{};
                                for (std::size_t i = 0; i < primary.size(); ++i) {
                                    const int foot = primary[i];
                                    const auto& quality = est.joint_state_quality[foot];
                                    primary_world[i] = *booked_path.receiver_world[foot];
                                    if (raw_sim_sample->foot_contacts[foot] && quality.position_valid &&
                                        quality.source == JointStateSource::Simulated) {
                                        primary_load_n[i] = raw_sim_sample->foot_normal_impulse_ns[foot] / dt_s;
                                    }
                                }
                                for (int standby = 0; standby < kNumLegs; ++standby) {
                                    if (standby == leg || (support_mask & (1u << standby)) ||
                                        !gait.in_stance[standby]) continue;
                                    const auto& quality = est.joint_state_quality[standby];
                                    if (!quality.position_valid ||
                                        quality.source != JointStateSource::Simulated) continue;
                                    const Vec3 world = exchange_pose.toWorld(LegFK{}.footInBodyFrame(
                                        est.leg_states[standby], geometry_.legGeometry[standby]).pos_body_m, 0.0);
                                    const auto load = previewWaveStandbyLoad(primary_world, world,
                                        primary_load_n, kWaveSwingReleaseLoadN);
                                    if (!load) continue;
                                    const auto& change = load->primary_change_per_newton;
                                    std::fprintf(stderr, "[wave-standby-load-preview] time_us=%llu donor=%d "
                                        "standby=%d primary=%d,%d,%d contact=%d measured_n=%.6f "
                                        "static_additional_n=%.6f primary_delta_per_n=%.6f,%.6f,%.6f\n",
                                        static_cast<unsigned long long>(exchange_now), leg, standby,
                                        primary[0], primary[1], primary[2], raw_sim_sample->foot_contacts[standby],
                                        raw_sim_sample->foot_normal_impulse_ns[standby] / dt_s,
                                        load->additional_standby_load_n, change[0], change[1], change[2]);
                                }
                            }
                        }
                        publish_body_foothold_live(booked_path);
                        // The planner uses a body-horizontal frame for this screen.
                        // Store its proposal in the same world frame as the booked support.
                        if (live_planner_decision && live_planner_decision->proposal) {
                            const Vec3 touchdown_body = body_foothold::workingFrameTouchdownToBody(
                                live_planner_decision->proposal->touchdown_world,
                                commanded_body_height_m);
                            booked_path.donor_touchdown_world =
                                exchange_pose.toWorld(touchdown_body, 0.0);
                        }
                        handoff_booked = measured_handoff_.book(
                            {leg, support_mask, *proposed_window, 10'000,
                             {booked.vx_mps, booked.vy_mps, booked.yaw_rate_radps, true},
                             booked_path});
                        if (live_planner_decision) {
                            body_foothold::traceLivePublish(
                                *live_planner_decision, exchange_now, leg, live_planner_mask,
                                handoff_booked);
                        }
                        if (traceFootholdReach || handoff_caller) {
                            std::fprintf(stderr,
                                "[measured-handoff-book] time_us=%llu leg=%d support_mask=%u booked=%d\n",
                                static_cast<unsigned long long>(exchange_now), leg, support_mask,
                                static_cast<int>(handoff_booked));
                        }
                        if (wave_following_receivers_enabled && wave_load_feedback_enabled && !wave_entry_booking &&
                            handoff_booked && handoff_live && vertical_departure && alternate_support_mode == 2 &&
                            finishing_receivers && raw_wave_contact && issued_targets && loaded_wave_support) {
                            // Choose a currently observed alternate for the actual
                            // successor booking, using only feet from the handback.
                            unsigned loaded = 0;
                            for (int foot = 0; foot < kNumLegs; ++foot) {
                                const auto bit = 1u << foot;
                                if (foot != leg && (finishing_receivers & bit) && raw_sim_sample->foot_contacts[foot] &&
                                    waveSwingFootLoaded(true, raw_sim_sample->foot_normal_impulse_ns[foot] / dt_s, true)) {
                                    loaded |= bit;
                                }
                            }
                            auto support = *loaded_wave_support;
                            projectWaveSupportToGravityPlane(support, est, geometry_);
                            const auto triangles = waveLoadedTriangles(support, loaded, loaded, margin_required,
                                                                          policy.support_inset_m);
                            const double lead_s = (proposed_window->release_us - exchange_now) * 1e-6;
                            // Prefer replacing the primary member with the least
                            // measured load, or the first feasible loaded alternate.
                            auto receivers = proposed_group->legs;
                            std::stable_sort(receivers.begin(), receivers.end(), [&](int a, int b) {
                                return raw_sim_sample->foot_normal_impulse_ns[a] < raw_sim_sample->foot_normal_impulse_ns[b];
                            });
                            for (const int replace : receivers) {
                                auto request = alternate_request(support_mask, replace, lead_s);
                                request.eligible_mask &= loaded;
                                const auto plan = planWaveAlternateSupport(request, geometry_);
                                if (!plan.preparation_fits ||
                                    !(triangles & (std::uint64_t{1} << support_mask)) ||
                                    !(triangles & (std::uint64_t{1} << plan.backup_mask))) continue;
                                wave_following_booking_ = WaveEntryBooking{leg, support_mask, plan.backup_mask};
                                certified_load_receivers = support_mask | plan.backup_mask;
                                // Hold the two triangles at their issued stance.
                                wave_load_handback_receivers_ &= ~certified_load_receivers;
                                if (traceFootholdReach) {
                                    std::fprintf(stderr, "[wave-following-receivers] time_us=%llu donor=%d "
                                        "primary=%u alternate=%u deadline_us=%llu\n",
                                        static_cast<unsigned long long>(exchange_now), leg, support_mask, plan.backup_mask,
                                        static_cast<unsigned long long>(proposed_window->deadline_us));
                                }
                                break;
                            }
                        }
                        if (!handoff_booked && handoff_live) {
                            // Live mode requires the coordinator to own the reservation.
                            wave_load_transfers_[leg] = {};
                            wave_exchange_donor_ = -1;
                            wave_receiving_group_.reset();
                            wave_exchange_window_.reset();
                            decision = Transfer::Inactive;
                        }
                    }
                    if (decision == Transfer::Started && fitted_swing) {
                        const double ascent_wait_s = wave_ascent_wait_enabled
                            ? std::max(0.0, fitted_swing->duration_s - fitted_swing->arrival_s - command_dt_s)
                            : 0.0;
                        trace_exchange_timing(preparation_s, ascent_wait_s, kGraceS,
                            preparation_s + WaveStepExecutor::kMaximumSwingS + kGraceS);
                    }
                    if (decision == Transfer::Started && wave_support_shift_enabled && retry_deferred) {
                        std::array<Vec3, 3> anchors{};
                        const auto& group = *wave_receiving_group_;
                        bool observed = true;
                        for (std::size_t i = 0; i < group.legs.size(); ++i) {
                            const int foot = group.legs[i];
                            observed &= est.foot_contacts[foot];
                            anchors[i] = exchange_pose.toWorld(LegFK{}.footInBodyFrame(
                                est.leg_states[foot], geometry_.legGeometry[foot]).pos_body_m, 0.0);
                        }
                        if (observed) {
                            const auto com = loaded_wave_support->projected_com_xy_m;
                            wave_support_shift_goal_world_ = proposeWaveSupportBodyShift(exchange_pose,
                                geometry_.legGeometry, group.legs, anchors, {com.x, com.y, 0.0},
                                margin_required, policy.support_inset_m, kWaveSupportShiftM);
                        }
                    }
                    if (decision == Transfer::Started && proposed_group && proposed_window) {
                        emit_body_foothold_shadow("book");
                    }
                    if (decision == Transfer::Started && traceFootholdReach) {
                        std::fprintf(stderr, "[wave-exchange-book] time_us=%llu leg=%d release_us=%llu deadline_us=%llu\n",
                            static_cast<unsigned long long>(exchange_now), leg,
                            static_cast<unsigned long long>(wave_exchange_window_->release_us),
                            static_cast<unsigned long long>(wave_exchange_window_->deadline_us));
                        if (vecNorm(wave_support_shift_goal_world_) > 0.0) {
                            std::fprintf(stderr, "[wave-reach-shift] time_us=%llu leg=%d world_xy_m=%.6f,%.6f\n",
                                static_cast<unsigned long long>(exchange_now), leg,
                                wave_support_shift_goal_world_.x, wave_support_shift_goal_world_.y);
                        }
                    }
                }
                if (handoff_live && handoff_release) {
                    // Mirror WaveLoadTransfer::Released clearing so unload/stance
                    // hold ends when the coordinator authorizes departure.
                    wave_load_transfers_[leg] = {};
                    decision = Transfer::Released;
                }
                if (coordinate_wave_transfer && decision == Transfer::Released) {
                    const double confirm_s =
                        WaveStepExecutor::landingConfirmationReserveS(command_dt_s);
                    // At departure: if issued motion plus cadence confirmation cannot
                    // finish inside the remaining absolute deadline, refuse the commit
                    // so the owner can clear and a later foothold can be chosen.
                    bool departure_unreachable = false;
                    if (handoff_live && fitted_swing && wave_exchange_window_ && command_dt_s > 0.0) {
                        const double remain_s = std::max(
                            0.0, (wave_exchange_window_->deadline_us - exchange_now) * 1e-6);
                        if (fitted_swing->duration_s + confirm_s > remain_s + 1e-12) {
                            departure_unreachable = true;
                            if (traceFootholdReach || handoff_caller) {
                                std::fprintf(stderr,
                                    "[measured-handoff-departure] time_us=%llu leg=%d "
                                    "unreachable motion_ms=%.3f confirm_ms=%.3f remain_ms=%.3f\n",
                                    static_cast<unsigned long long>(exchange_now), leg,
                                    fitted_swing->duration_s * 1000.0, confirm_s * 1000.0,
                                    remain_s * 1000.0);
                            }
                        }
                    }
                    bool touchdown_applied = false;
                    struct LiveRetargetTrace {
                        bool active{false};
                        std::uint64_t planner_sample_id{};
                        Vec3 booked_world{};
                        Vec3 land_body{};
                        Vec3 baseline_body{};
                        body_foothold::RetargetResult result{};
                        double exchange_remain_s{};
                        double owner_remain_s{};
                        const char* diagnostic_kind{nullptr};
                        int diagnostic_binding{-1};
                    } live_retarget_trace;
                    if (!departure_unreachable && handoff_live && fitted_swing &&
                        body_foothold::liveEnabled() && measured_handoff_.activeRequest() &&
                        issued_targets) {
                        // Carry the booked planner foothold into the executor. Preserve the
                        // stored world touchdown from booking — refreshed proposals live in
                        // the body-horizontal working frame and must not be treated as world
                        // (translated-chassis probe saw ~492 mm error before the apply limit).
                        const auto* active = measured_handoff_.activeRequest();
                        const auto& path = active->booked_path;
                        if (path.planner_feasible && path.donor_touchdown_world &&
                            path.planner_sample_id != 0) {
                            LegFK fk;
                            const auto& geo = geometry_.legGeometry[leg];
                            const Vec3 baseline_body =
                                fk.footInBodyFrame(fitted_swing->landing, geo).pos_body_m;
                            Vec3 land_body =
                                exchange_pose.toBody(*path.donor_touchdown_world, 0.0);
                            const double exchange_remain_s = wave_exchange_window_
                                ? std::max(0.0, (wave_exchange_window_->deadline_us - exchange_now) *
                                                     1e-6)
                                : fitted_swing->duration_s;
                            const double owner_remain_s =
                                measured_handoff_.returnDeadlineUs() > exchange_now
                                    ? (measured_handoff_.returnDeadlineUs() - exchange_now) * 1e-6
                                    : 0.0;
                            // Keep the release-baseline swing duration. Never stretch the
                            // exchange slot to absorb the retarget, and never commit past
                            // the original owner return deadline.
                            const double baseline_slot_s = fitted_swing->duration_s;
                            const double raw_shift = std::hypot(land_body.x - baseline_body.x,
                                                                land_body.y - baseline_body.y);
                            static const bool force_refuse = [] {
                                const char* value =
                                    std::getenv("HEXAPOD_NATIVE_BODY_FOOTHOLD_FORCE_REFUSE");
                                return value && value[0] != '\0' && value[0] != '0';
                            }();
                            static const bool clamp_apply = [] {
                                const char* value =
                                    std::getenv("HEXAPOD_NATIVE_BODY_FOOTHOLD_CLAMP_APPLY");
                                return value && value[0] != '\0' && value[0] != '0';
                            }();
                            const Vec3 booked_land_body = land_body;
                            body_foothold::RetargetResult retarget{};
                            // Same-tick following-forecast A/B: emit each role/plant once.
                            std::uint64_t following_forecast_tick_us = 0;
                            std::array<bool, 2> following_forecast_logged{{false, false}};
                            const auto screen_exact_commit =
                                [&](const RateFeasibleSwing& swing,
                                    body_foothold::RetargetResult& outcome) -> bool {
                                const auto io = build_body_foothold_io();
                                if (!io) {
                                    outcome.status = body_foothold::RetargetStatus::ScreenFail;
                                    outcome.swing.reset();
                                    return false;
                                }
                                // Exact commit landing: issued-start retarget joints →
                                // working-frame touchdown used by clearance / following screens.
                                const Vec3 commit_body =
                                    fk.footInBodyFrame(swing.landing, geo).pos_body_m;
                                const Vec3 touchdown_world{
                                    commit_body.x, commit_body.y,
                                    commit_body.z + io->request.stance_height_m};
                                // Forecast only through the owner return — not the longer
                                // exchange remainder — so measured motion does not invent a
                                // ReachInset miss beyond the commit budget.
                                const double screen_lead_s = owner_remain_s;
                                auto screen_request = io->request;
                                screen_request.required_swing_s = swing.duration_s;
                                // Handback / following transition: the receiving-group
                                // next_donor is often unset (-1) when no receiver swings
                                // before this slot ends. Resolve the next gait swing leg
                                // (the first missed-exchange risk) so the alternate is
                                // screened against that transition with actual receivers.
                                double next_donor_lead_s =
                                    std::numeric_limits<double>::quiet_NaN();
                                if (screen_request.next_donor < 0) {
                                    const double cycle_s =
                                        gait.swing_duration_s / std::max(swing_span, 1e-6);
                                    double best_lead = std::numeric_limits<double>::infinity();
                                    int following = -1;
                                    for (int candidate = 0; candidate < kNumLegs; ++candidate) {
                                        if (candidate == leg || !safety.leg_enabled[candidate]) {
                                            continue;
                                        }
                                        const double phase = gait.phase[candidate];
                                        const double lead =
                                            phase < duty
                                                ? (duty - phase) * cycle_s
                                                : ((deferred_exchange &&
                                                    (*deferred_exchange)[candidate])
                                                       ? 0.0
                                                       : cycle_s);
                                        if (lead < best_lead) {
                                            best_lead = lead;
                                            following = candidate;
                                        }
                                    }
                                    screen_request.next_donor = following;
                                    if (following >= 0 && std::isfinite(best_lead)) {
                                        next_donor_lead_s = best_lead;
                                    }
                                }
                                // Handback parity vs the release baseline plant: geometry
                                // always screens; following is compared so an alternate
                                // cannot regress the next-exchange horizon below baseline
                                // (even when absolute min_following is unmet by both).
                                body_foothold::ReleaseCommitScreen baseline_screen{};
                                const bool have_following = screen_request.next_donor >= 0;
                                const Vec3 baseline_world{
                                    baseline_body.x, baseline_body.y,
                                    baseline_body.z + io->request.stance_height_m};
                                if (have_following) {
                                    auto baseline_request = screen_request;
                                    baseline_request.following_step_required = false;
                                    baseline_request.required_swing_s = baseline_slot_s;
                                    baseline_screen = body_foothold::screenReleaseCommitTarget(
                                        io->snapshot, baseline_request, geometry_,
                                        baseline_world, screen_lead_s);
                                    if (following_forecast_tick_us != exchange_now) {
                                        following_forecast_tick_us = exchange_now;
                                        following_forecast_logged = {{false, false}};
                                    }
                                    if (!following_forecast_logged[0]) {
                                        following_forecast_logged[0] = true;
                                        body_foothold::traceFollowingSupportForecast(
                                            exchange_now, "baseline", leg,
                                            screen_request.next_donor, next_donor_lead_s,
                                            baseline_request, io->snapshot, baseline_world,
                                            baseline_screen);
                                    }
                                }
                                screen_request.following_step_required = false;
                                const auto screen = body_foothold::screenReleaseCommitTarget(
                                    io->snapshot, screen_request, geometry_, touchdown_world,
                                    screen_lead_s);
                                // Prefer logging the first screened candidate (typically the
                                // compacted fitter plant) for same-tick A/B review.
                                if (following_forecast_tick_us != exchange_now) {
                                    following_forecast_tick_us = exchange_now;
                                    following_forecast_logged = {{false, false}};
                                }
                                if (!following_forecast_logged[1]) {
                                    following_forecast_logged[1] = true;
                                    body_foothold::traceFollowingSupportForecast(
                                        exchange_now, "candidate", leg,
                                        screen_request.next_donor, next_donor_lead_s,
                                        screen_request, io->snapshot, touchdown_world, screen);
                                }
                                live_retarget_trace.diagnostic_binding =
                                    static_cast<int>(screen.binding);
                                if (!screen.ok) {
                                    outcome.status = body_foothold::RetargetStatus::ScreenFail;
                                    outcome.swing.reset();
                                    live_retarget_trace.diagnostic_kind = "screen_fail";
                                    return false;
                                }
                                if (have_following) {
                                    // Require the same min following horizon the planner
                                    // uses for DeadEndNextStep, evaluated against actual
                                    // receivers and the next gait swing leg. Prior tip
                                    // plants cleared a disabled following check, then the
                                    // first missed exchange booked at −67 mm margin.
                                    if (!(std::isfinite(screen.following_support_s) &&
                                          screen.following_support_s >=
                                              screen_request.min_following_support_s -
                                                  1e-12)) {
                                        outcome.status =
                                            body_foothold::RetargetStatus::ScreenFail;
                                        outcome.swing.reset();
                                        live_retarget_trace.diagnostic_kind =
                                            "following_unproven";
                                        live_retarget_trace.diagnostic_binding = static_cast<int>(
                                            body_foothold::BindingConstraint::DeadEndNextStep);
                                        return false;
                                    }
                                    if (baseline_screen.ok &&
                                        std::isfinite(baseline_screen.following_support_s) &&
                                        screen.following_support_s + 1e-9 <
                                            baseline_screen.following_support_s) {
                                        outcome.status =
                                            body_foothold::RetargetStatus::ScreenFail;
                                        outcome.swing.reset();
                                        live_retarget_trace.diagnostic_kind =
                                            "following_regress";
                                        live_retarget_trace.diagnostic_binding = static_cast<int>(
                                            body_foothold::BindingConstraint::DeadEndNextStep);
                                        return false;
                                    }
                                }
                                return true;
                            };
                            const auto try_screened_landing =
                                [&](const Vec3& candidate_body, double requested_shift) -> bool {
                                land_body = candidate_body;
                                if (!body_foothold::fitsOwnerDeadline(
                                        baseline_slot_s, kGraceS, owner_remain_s)) {
                                    retarget = {};
                                    retarget.status = body_foothold::RetargetStatus::OwnerDeadline;
                                    retarget.requested_shift_m = requested_shift;
                                    retarget.slot_s = baseline_slot_s;
                                    return false;
                                }

                                retarget = body_foothold::tryRetargetSwingTouchdownDetailed(
                                    *fitted_swing, geo, land_body, command_dt_s,
                                    walkSlewNoLoadFraction());
                                retarget.requested_shift_m = requested_shift;
                                if (!retarget.swing) {
                                    return false;
                                }

                                // Keep the same clearance and ascent-wait screen as the
                                // reference release. A reachable endpoint alone is insufficient.
                                const Vec3 lift_b = fk.footInBodyFrame(
                                    retarget.swing->lift, geo).pos_body_m;
                                const Vec3 land_b = fk.footInBodyFrame(
                                    retarget.swing->landing, geo).pos_body_m;
                                constexpr double kMinIssuedLiftClearanceM = 0.008;
                                constexpr double kMinAscentWaitS = 0.012;
                                const double ascent_left_s =
                                    retarget.swing->duration_s - retarget.swing->arrival_s - command_dt_s;
                                if (!(lift_b.z - land_b.z >= kMinIssuedLiftClearanceM - 1e-12) ||
                                    !(ascent_left_s >= kMinAscentWaitS - 1e-12)) {
                                    retarget.status = body_foothold::RetargetStatus::ScreenFail;
                                    retarget.swing.reset();
                                    live_retarget_trace.diagnostic_kind = "issued_clearance";
                                    live_retarget_trace.diagnostic_binding = static_cast<int>(
                                        body_foothold::BindingConstraint::Clearance);
                                    return false;
                                }
                                if (!screen_exact_commit(*retarget.swing, retarget)) {
                                    return false;
                                }
                                fitted_swing = *retarget.swing;
                                touchdown_applied = true;
                                return true;
                            };

                            if (force_refuse) {
                                land_body.x += body_foothold::kMaxLiveTouchdownApplyM + 0.030;
                                retarget = body_foothold::tryRetargetSwingTouchdownDetailed(
                                    *fitted_swing, geo, land_body, command_dt_s,
                                    walkSlewNoLoadFraction());
                            } else {
                                bool applied = false;
                                // 1) Booked target when it still fits the live apply budget.
                                if (std::isfinite(raw_shift) &&
                                    raw_shift <= body_foothold::kMaxLiveTouchdownApplyM + 1e-9) {
                                    applied = try_screened_landing(booked_land_body, raw_shift);
                                } else if (std::isfinite(raw_shift)) {
                                    retarget.status = body_foothold::RetargetStatus::ShiftCap;
                                    retarget.requested_shift_m = raw_shift;
                                    retarget.slot_s = baseline_slot_s;
                                }
                                // 2) Fresh WAVE fitter alternate under its own identity
                                // (correct working→body conversion). Prefer this over
                                // XY-bias clamp sweeps when hunting for a positive apply.
                                const bool seek_fresh_alternate =
                                    clamp_apply ||
                                    retarget.status ==
                                        body_foothold::RetargetStatus::ScreenFail ||
                                    retarget.status ==
                                        body_foothold::RetargetStatus::OwnerDeadline;
                                if (!applied && seek_fresh_alternate) {
                                    if (auto io = build_body_foothold_io();
                                        io && body_foothold::fitsOwnerDeadline(
                                            baseline_slot_s, kGraceS, owner_remain_s)) {
                                        // Fit the release search under the same owner
                                        // swing+confirmation budget the commit will use.
                                        io->request.earliest_release_s = 0.0;
                                        io->request.confirm_by_s = baseline_slot_s + kGraceS;
                                        io->request.required_swing_s = baseline_slot_s;
                                        io->request.nominal_touchdown_s = std::min(
                                            io->request.nominal_touchdown_s, baseline_slot_s);
                                        io->request.preparation_reserve_s = 0.0;
                                        io->request.landing_proof_reserve_s = kGraceS;
                                        // Preserve the measured support horizon from the
                                        // exchange IO. Raising it to the search slot would
                                        // hide InsufficientTime and admit plants that cannot
                                        // hand back through the following transition.
                                        // Resolve gait-wide next donor for evaluate's
                                        // following score, but leave following_step_required
                                        // as the exchange IO set it — the commit screen is
                                        // what enforces handback parity vs baseline.
                                        if (io->request.next_donor < 0) {
                                            const double cycle_s =
                                                gait.swing_duration_s / std::max(swing_span, 1e-6);
                                            double best_lead =
                                                std::numeric_limits<double>::infinity();
                                            int following = -1;
                                            for (int candidate = 0; candidate < kNumLegs;
                                                 ++candidate) {
                                                if (candidate == leg ||
                                                    !safety.leg_enabled[candidate]) {
                                                    continue;
                                                }
                                                const double phase = gait.phase[candidate];
                                                const double lead =
                                                    phase < duty
                                                        ? (duty - phase) * cycle_s
                                                        : ((deferred_exchange &&
                                                            (*deferred_exchange)[candidate])
                                                               ? 0.0
                                                               : cycle_s);
                                                if (lead < best_lead) {
                                                    best_lead = lead;
                                                    following = candidate;
                                                }
                                            }
                                            io->request.next_donor = following;
                                        }
                                        // Seed toward the booked plant but inside the apply
                                        // cap so evaluate's ±15 mm neighbors are apply-able
                                        // and not just the baseline plant itself.
                                        if (std::isfinite(raw_shift) && raw_shift > 1e-9) {
                                            const double seed_shift = std::min(
                                                0.015, std::min(
                                                           raw_shift,
                                                           body_foothold::kMaxLiveTouchdownApplyM));
                                            io->request.nominal_touchdown_world = {
                                                baseline_body.x +
                                                    (booked_land_body.x - baseline_body.x) /
                                                        raw_shift * seed_shift,
                                                baseline_body.y +
                                                    (booked_land_body.y - baseline_body.y) /
                                                        raw_shift * seed_shift,
                                                0.0};
                                        } else {
                                            io->request.nominal_touchdown_world = {
                                                baseline_body.x, baseline_body.y, 0.0};
                                        }
                                        const auto fresh = body_foothold::evaluate(
                                            io->snapshot, io->request, &geometry_);
                                        live_retarget_trace.diagnostic_kind =
                                            fresh.kind == body_foothold::DecisionKind::Feasible
                                                ? "feasible"
                                                : fresh.kind ==
                                                          body_foothold::DecisionKind::Prepare
                                                      ? "prepare"
                                                      : "refuse";
                                        live_retarget_trace.diagnostic_binding =
                                            static_cast<int>(fresh.binding);
                                        body_foothold::traceLivePublish(
                                            fresh, exchange_now, leg, io->receiving_mask, true,
                                            false, false);
                                        if (fresh.kind == body_foothold::DecisionKind::Feasible &&
                                            fresh.proposal) {
                                            // Candidate list under the fitter's feasible
                                            // neighborhood: prefer the booked-direction
                                            // search seed (exchange travel) before the raw
                                            // proposal, which can score +Y travel that tips
                                            // the following TRIPOD on this route. Reuse
                                            // booking conversion; keep baseline landing z.
                                            struct FreshCand {
                                                double dx;
                                                double dy;
                                            };
                                            FreshCand cands[2]{};
                                            int cand_count = 0;
                                            const Vec3 seed_working =
                                                io->request.nominal_touchdown_world;
                                            {
                                                const Vec3 seed_body =
                                                    body_foothold::workingFrameTouchdownToBody(
                                                        seed_working, commanded_body_height_m);
                                                cands[cand_count++] = {
                                                    seed_body.x - baseline_body.x,
                                                    seed_body.y - baseline_body.y};
                                            }
                                            {
                                                const Vec3 fresh_body =
                                                    body_foothold::workingFrameTouchdownToBody(
                                                        fresh.proposal->touchdown_world,
                                                        commanded_body_height_m);
                                                const FreshCand proposal{
                                                    fresh_body.x - baseline_body.x,
                                                    fresh_body.y - baseline_body.y};
                                                // Skip a duplicate of the seed.
                                                if (cand_count == 0 ||
                                                    std::hypot(proposal.dx - cands[0].dx,
                                                               proposal.dy - cands[0].dy) >
                                                        1e-4) {
                                                    cands[cand_count++] = proposal;
                                                }
                                            }
                                            // Compact toward baseline before growing out.
                                            const double try_scales[] = {0.7, 0.8, 1.0, 0.5,
                                                                         0.6};
                                            for (int ci = 0; ci < cand_count && !applied;
                                                 ++ci) {
                                                const double fresh_dx = cands[ci].dx;
                                                const double fresh_dy = cands[ci].dy;
                                                const double fresh_shift =
                                                    std::hypot(fresh_dx, fresh_dy);
                                                for (double scale : try_scales) {
                                                    double try_shift = fresh_shift * scale;
                                                    if (!(try_shift > 1e-4)) {
                                                        continue;
                                                    }
                                                    if (try_shift >
                                                        body_foothold::kMaxLiveTouchdownApplyM +
                                                            1e-9) {
                                                        try_shift = body_foothold::
                                                            kMaxLiveTouchdownApplyM;
                                                    }
                                                    const double use_scale =
                                                        fresh_shift > 1e-9
                                                            ? try_shift / fresh_shift
                                                            : 0.0;
                                                    Vec3 apply_body = baseline_body;
                                                    apply_body.x = baseline_body.x +
                                                        fresh_dx * use_scale;
                                                    apply_body.y = baseline_body.y +
                                                        fresh_dy * use_scale;
                                                    apply_body.z = baseline_body.z;
                                                    if (try_screened_landing(apply_body, try_shift)) {
                                                        applied = true;
                                                        live_retarget_trace.planner_sample_id =
                                                            io->snapshot.sample_id;
                                                        live_retarget_trace.booked_world =
                                                            exchange_pose.toWorld(apply_body,
                                                                                   0.0);
                                                        break;
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                                // 3) Hold prior clamp-and-apply (including the merge's
                                // opposite-Y travel alternate). No new XY-bias sweeps —
                                // only the known held directions, each fully screened.
                                if (!applied && clamp_apply && std::isfinite(raw_shift) &&
                                    raw_shift > 0.010 + 1e-9) {
                                    const char* shift_env = std::getenv(
                                        "HEXAPOD_NATIVE_BODY_FOOTHOLD_CLAMP_SHIFT_M");
                                    const char* y_bias_env =
                                        std::getenv("HEXAPOD_NATIVE_BODY_FOOTHOLD_CLAMP_Y_BIAS");
                                    const double first_shift_m =
                                        (shift_env && shift_env[0] != '\0') ? std::atof(shift_env)
                                                                           : 0.0105;
                                    const double y_bias =
                                        (y_bias_env && y_bias_env[0] != '\0')
                                            ? std::atof(y_bias_env)
                                            : -0.199;
                                    const double try_shifts_m[] = {
                                        first_shift_m,
                                        0.0105,
                                        0.012,
                                        0.015,
                                        std::min(raw_shift,
                                                 body_foothold::kMaxLiveTouchdownApplyM),
                                    };
                                    const double booked_dx =
                                        booked_land_body.x - baseline_body.x;
                                    const double booked_dy =
                                        booked_land_body.y - baseline_body.y;
                                    struct Dir {
                                        double x;
                                        double y;
                                    };
                                    Dir dirs[2] = {{booked_dx, booked_dy}, {booked_dx, booked_dy}};
                                    if (std::abs(booked_dy) > std::abs(booked_dx) + 1e-6) {
                                        const double sign_y = (booked_dy >= 0.0) ? 1.0 : -1.0;
                                        // Held opposite-Y travel alternate from merge.
                                        dirs[0] = {-0.98, sign_y * y_bias};
                                    }
                                    for (const Dir& dir : dirs) {
                                        const double dir_norm = std::hypot(dir.x, dir.y);
                                        for (double try_shift : try_shifts_m) {
                                            if (!(try_shift > 0.010 + 1e-9) ||
                                                try_shift > raw_shift + 1e-12 ||
                                                !(dir_norm > 1e-9)) {
                                                continue;
                                            }
                                            Vec3 candidate = baseline_body;
                                            candidate.x = baseline_body.x +
                                                dir.x / dir_norm * try_shift;
                                            candidate.y = baseline_body.y +
                                                dir.y / dir_norm * try_shift;
                                            candidate.z = baseline_body.z;
                                            if (try_screened_landing(candidate, raw_shift)) {
                                                applied = true;
                                                break;
                                            }
                                        }
                                        if (applied) {
                                            break;
                                        }
                                    }
                                }
                            }
                            live_retarget_trace.active = true;
                            if (live_retarget_trace.planner_sample_id == 0) {
                                live_retarget_trace.planner_sample_id = path.planner_sample_id;
                                live_retarget_trace.booked_world = *path.donor_touchdown_world;
                            }
                            live_retarget_trace.land_body = land_body;
                            live_retarget_trace.baseline_body = baseline_body;
                            if (!touchdown_applied && retarget.status == body_foothold::RetargetStatus::ScreenFail) {
                                retarget.accepted_shift_m = std::numeric_limits<double>::quiet_NaN();
                            }
                            live_retarget_trace.result = retarget;
                            live_retarget_trace.exchange_remain_s = exchange_remain_s;
                            live_retarget_trace.owner_remain_s = owner_remain_s;
                            if (live_retarget_trace.diagnostic_kind == nullptr) {
                                if (const auto io = build_body_foothold_io()) {
                                    const auto refreshed = body_foothold::evaluate(
                                        io->snapshot, io->request, &geometry_);
                                    live_retarget_trace.diagnostic_kind =
                                        refreshed.kind == body_foothold::DecisionKind::Feasible
                                            ? "feasible"
                                            : refreshed.kind ==
                                                      body_foothold::DecisionKind::Prepare
                                                  ? "prepare"
                                                  : "refuse";
                                    live_retarget_trace.diagnostic_binding =
                                        static_cast<int>(refreshed.binding);
                                    body_foothold::traceLivePublish(
                                        refreshed, exchange_now, leg, io->receiving_mask, true,
                                        touchdown_applied, false);
                                }
                            }
                        }
                    }
                    if (vertical_departure && !departure_unreachable && fitted_swing) {
                        // A changed touchdown needs a fresh joint-rate fit in the
                        // same reserved window. Keep the coordinator's release proof.
                        if (touchdown_applied) vertical_fit = fit_vertical_departure(*fitted_swing, 0.0);
                        if (vertical_fit) fitted_swing = std::move(vertical_fit);
                        else departure_unreachable = true;
                    }
                    const double ascent_wait_s = wave_ascent_wait_enabled && fitted_swing &&
                        !fitted_swing->world_departure
                        ? std::max(0.0, fitted_swing->duration_s - fitted_swing->arrival_s - command_dt_s)
                        : 0.0;
                    // Preserve prior loaded-window policy for digest noninterference;
                    // cadence confirm is used for Return replans and unreachable checks.
                    // Applied windows must already fit the original owner deadline.
                    std::optional<double> loaded_landing_window;
                    if (touchdown_applied || wave_ascent_wait_enabled) {
                        loaded_landing_window = kGraceS;
                    }
                    // Baseline commits still honor the same owner deadline when owned.
                    if (loaded_landing_window && fitted_swing && handoff_live &&
                        measured_handoff_.returnDeadlineUs() > exchange_now) {
                        const double owner_remain_s =
                            (measured_handoff_.returnDeadlineUs() - exchange_now) * 1e-6;
                        if (!body_foothold::fitsOwnerDeadline(
                                fitted_swing->duration_s, *loaded_landing_window,
                                owner_remain_s)) {
                            // Prefer shrinking only when confirmation reserve still fits;
                            // otherwise keep baseline grace and let unreachable/commit fail.
                            const double max_window =
                                std::max(0.0, owner_remain_s - fitted_swing->duration_s);
                            if (max_window + 1e-12 >=
                                WaveStepExecutor::landingConfirmationReserveS(command_dt_s)) {
                                loaded_landing_window = std::min(*loaded_landing_window, max_window);
                            }
                        }
                    }
                    bool timing_fits = true;
                    const auto timing_mode = wavePlantTimingMode();
                    if (timing_mode != WavePlantTimingMode::Off && native_bundle &&
                        fitted_swing && fitted_swing->world_departure) {
                        const auto& quality = est.joint_state_quality[leg];
                        const auto timing = quality.position_valid && quality.velocity_valid &&
                            quality.source == JointStateSource::Simulated
                            ? forecastWorldSwingTiming(*fitted_swing, exchange_pose,
                                geometry_.legGeometry[leg], est.leg_states[leg],
                                support_foot_world_z_[leg], command_dt_s,
                                loaded_landing_window.value_or(WaveStepExecutor::kLandingGraceS))
                            : std::nullopt;
                        timing_fits = timing && timing->fits();
                        if (traceFootholdReach) {
                            std::fprintf(stderr, "[wave-plant-timing] stage=release time_us=%llu leg=%d "
                                "fit=%d clear_s=%.6f band_s=%.6f slack_s=%.6f peak_mm=%.3f\n",
                                static_cast<unsigned long long>(exchange_now), leg, timing_fits,
                                timing ? timing->clear_s.value_or(-1.0) : -1.0,
                                timing ? timing->plane_band_s.value_or(-1.0) : -1.0,
                                timing ? timing->confirmation_slack_s.value_or(-1.0) : -1.0,
                                timing ? 1000.0 * timing->peak_clearance_m : 0.0);
                        }
                        if (timing_mode == WavePlantTimingMode::Audit) timing_fits = true;
                    }
                    const bool committed = timing_fits && !departure_unreachable && fitted_swing &&
                        wave_step->commit(
                        leg, exchange_now, est.sample_id, true, *fitted_swing, support_foot_world_z_[leg],
                        wave_ascent_wait_enabled || vecNorm(wave_support_shift_goal_world_) > 0.0,
                        ascent_wait_s, loaded_landing_window, stance_reservation, touchdown_applied);
                    use_stance_kinematics = !committed;
                    if (handoff_live && handoff_release) {
                        if (committed) {
                            measured_handoff_.acknowledgeCommit(exchange_now);
                        } else {
                            // Unreachable or executor refusal: clear ownership so a
                            // later book can choose a different foothold.
                            measured_handoff_.finish(
                                MeasuredHandoffCoordinator::Terminal::CommitFailed);
                            clear_wave_exchange(leg);
                        }
                    }
                    if (live_retarget_trace.active) {
                        body_foothold::traceLiveRetarget(
                            exchange_now, leg, live_retarget_trace.planner_sample_id,
                            live_retarget_trace.booked_world, live_retarget_trace.land_body,
                            live_retarget_trace.baseline_body, live_retarget_trace.result, committed,
                            live_retarget_trace.exchange_remain_s, live_retarget_trace.owner_remain_s,
                            live_retarget_trace.exchange_remain_s, live_retarget_trace.diagnostic_kind,
                            live_retarget_trace.diagnostic_binding);
                    }
                    if (committed && shadow_booking) {
                        auto& booking = *shadow_booking;
                        booking.prepare_s = 0.0;
                        booking.touchdown_proof_s =
                            loaded_landing_window.value_or(WaveStepExecutor::kLandingGraceS);
                        // Legacy trajectories can travel while ascending and
                        // can delay descent. Only staged trajectories have a
                        // distinct interval reserved after measured clearance.
                        const bool staged = fitted_swing->world_departure.has_value();
                        booking.travel_and_descent_s = staged
                            ? std::optional{post_clearance_motion_s(*fitted_swing)} : std::nullopt;
                        const double reserved_s = fitted_swing->duration_s + booking.touchdown_proof_s;
                        booking.support_s = std::min(booking.support_s, reserved_s);
                        if (measured_handoff_.returnDeadlineUs() > exchange_now) {
                            booking.support_s = std::min(booking.support_s,
                                (measured_handoff_.returnDeadlineUs() - exchange_now) * 1e-6);
                        }
                        // A new endpoint invalidates the legacy continuation
                        // forecast unless it has its own following-step check.
                        if (touchdown_applied || fitted_swing->world_departure) {
                            booking.following_support_s.reset();
                        }
                        body_foothold::traceWaveBooking(booking, exchange_now, est.sample_id, "commit",
                                                       staged ? "world_departure" : "legacy_swing");
                    }
                    if (committed) {
                        trace_exchange_timing(0.0, ascent_wait_s,
                            loaded_landing_window.value_or(WaveStepExecutor::kLandingGraceS), time_left + kGraceS);
                    }
                    if (committed && (traceFootholdReach || touchdown_applied || live_retarget_trace.active)) {
                        const std::uint64_t owner_deadline_us =
                            measured_handoff_.returnDeadlineUs() != 0
                                ? measured_handoff_.returnDeadlineUs()
                                : exchange_now + static_cast<std::uint64_t>(std::llround(
                                      (wave_step->duration() +
                                       loaded_landing_window.value_or(0.0)) *
                                      1e6));
                        std::fprintf(stderr, "[wave-step-commit] time_us=%llu leg=%d slot_ms=%.3f "
                            "loaded_window_ms=%.3f owner_deadline_us=%llu touchdown_applied=%d staged_cutoff_ms=%.3f\n",
                            static_cast<unsigned long long>(exchange_now), leg, wave_step->duration() * 1000.0,
                            1000.0 * loaded_landing_window.value_or(0.0),
                            static_cast<unsigned long long>(owner_deadline_us),
                            static_cast<int>(touchdown_applied),
                            fitted_swing->world_departure ? 1000.0 * fitted_swing->descent_start_s : 0.0);
                        if (fitted_swing->world_departure) {
                            const auto& path = *fitted_swing->world_departure;
                            std::fprintf(stderr, "[wave-vertical-departure] time_us=%llu leg=%d "
                                "lift_s=%.6f departure_s=%.6f arrival_s=%.6f rise_m=%.6f travel_m=%.6f\n",
                                static_cast<unsigned long long>(exchange_now), leg, fitted_swing->lift_s,
                                fitted_swing->descent_start_s, fitted_swing->arrival_s,
                                path.apex_world.z - path.start_world.z,
                                std::hypot(path.landing_world.x - path.start_world.x,
                                           path.landing_world.y - path.start_world.y));
                        }
                        if (wave_ascent_wait_enabled) {
                            std::fprintf(stderr, "[wave-ascent-wait] time_us=%llu leg=%d lift_s=%.6f "
                                "arrival_s=%.6f budget_s=%.6f\n",
                                static_cast<unsigned long long>(exchange_now), leg, fitted_swing->lift_s,
                                fitted_swing->arrival_s, ascent_wait_s);
                        }
                    }
                }
                unload_wave_donor = transfer.pending() && loaded_margin >= 0.0 && scheduled_safe &&
                    (!coordinate_wave_transfer || wave_receiving_group_) &&
                    time_left >= waveSwingActuatorBudgetS();
                if (transfer.pending() || (expired && !planned_stance)) use_stance_kinematics = true;
                if (traceFootholdReach && (decision == Transfer::Started ||
                        decision == Transfer::Released || decision == Transfer::Skipped)) {
                    unsigned support_mask = 0;
                    if (coordinate_wave_transfer && wave_receiving_group_) {
                        for (int support_leg : wave_receiving_group_->legs) support_mask |= 1u << support_leg;
                    }
                    std::fprintf(stderr,
                        "[wave-load-transfer] time_us=%llu leg=%d action=%s donor_n=%.6f margin_m=%.6f left_s=%.6f scheduled_safe=%d support_mask=%u coordinated=%d\n",
                        static_cast<unsigned long long>(exchange_now), leg,
                        decision == Transfer::Started ? "wait" : decision == Transfer::Released ? "release" : "skip",
                        load_n, loaded_margin, time_left, static_cast<int>(scheduled_safe), support_mask,
                        coordinate_wave_transfer);
                }
                if (coordinate_wave_transfer && decision == Transfer::Skipped) wave_receiving_group_.reset();
            }

            // Diagnostic: log kinematics selection when in early-swing contact.
            // Enable with HEXAPOD_DIAG_LOG=1.
            if (est.foot_contacts[leg_index] && !planned_stance) {
                static bool s_diag_init = false;
                static bool s_diag_enabled = false;
                if (!s_diag_init) {
                    const char* v = std::getenv("HEXAPOD_DIAG_LOG");
                    s_diag_enabled = v && v[0] != '\0' && v[0] != '0';
                    s_diag_init = true;
                }
                if (s_diag_enabled) {
                    std::fprintf(stderr,
                        "[DIAG_SVR] leg=%d ph=%.3f tau_sw=%.3f grace=%d hold=%d use_stance=%d fusion=%d\n",
                        leg,
                        ph,
                        tau_swing_prelim,
                        static_cast<int>(liftoff_grace),
                        static_cast<int>(support_hold),
                        static_cast<int>(use_stance_kinematics),
                        static_cast<int>(contact_phase));
                    std::fflush(stderr);
                }
            }

            if (use_stance_kinematics) {
                std::optional<Vec3> compact_plant;
                if (assess_swing) {
                    auto& execution = swing_execution_[leg_index];
                    if (planned_stance && execution.preserve_landing && execution.plan &&
                        exchange_now >= execution.start_us &&
                        (exchange_now - execution.start_us) * 1e-6 >= execution.plan->arrival_s &&
                        resumed_wave_evidence && raw_sim_sample->foot_contacts[leg] &&
                        waveSwingFootLoaded(true, raw_sim_sample->foot_normal_impulse_ns[leg] / command_dt_s, true)) {
                        const auto& geo = geometry_.legGeometry[leg];
                        const Vec3 toe = LegFK{}.footInBodyFrame(issued_targets->leg_states[leg], geo).pos_body_m;
                        if (std::isfinite(toe.x) && std::isfinite(toe.y) && std::isfinite(toe.z)) {
                            compact_plant = body_controller_detail::untiltStanceAboutCoxa(
                                body_rotation, geo.bodyCoxaOffset, toe);
                        }
                    }
                    if (execution.slot_s > 0.0) {
                        const double actual_s = (intent.timestamp_us.value - execution.start_us) * 1e-6;
                        std::fprintf(stderr,
                            "[wave-swing-slot] time_us=%llu leg=%d predicted_ms=%.3f actual_ms=%.3f planned_stance=%d candidate=%d\n",
                            static_cast<unsigned long long>(intent.timestamp_us.value), leg,
                            1000.0 * execution.slot_s, 1000.0 * actual_s, static_cast<int>(planned_stance),
                            static_cast<int>(execution.plan.has_value()));
                    }
                    execution = {};
                    auto& preview = stance_exit_previews_[leg_index];
                    const auto& quality = est.joint_state_quality[leg_index];
                    if (!est.foot_contacts[leg_index] || !safety.leg_enabled[leg_index] ||
                        !quality.position_valid || quality.source != JointStateSource::Simulated ||
                        (planned_stance && preview && preview->held_after_preview)) {
                        preview.reset();
                    } else if (!planned_stance && preview) {
                        preview->held_after_preview = true;
                    }
                    preview_supported_stance = planned_stance && !support_hold &&
                        est.foot_contacts[leg_index] && safety.leg_enabled[leg_index] &&
                        quality.position_valid && quality.source == JointStateSource::Simulated;
                }
                release_tau = 0.0;
                apply_workspace_clamp = false;
                used_stance_kinematics = true;
                Vec3 p{};
                Vec3 v{};
                const bool new_plant = !have_stance_pos_[leg_index];
                // A reserved donor is still on the same plant across nominal phase wrap.
                const bool replant_planned =
                    !new_plant && planned_stance && !last_planned_stance_[leg_index] && !support_hold &&
                    !(coordinate_wave_transfer && waveReleasePending(leg));
                if (new_plant || replant_planned) {
                    if (compact_plant) {
                        // The settled compact path is the stance origin. A
                        // new nominal origin would step a loaded foot in XY.
                        p = *compact_plant;
                        v = supportFootVelocityAt(p, body_mot);
                        if (traceFootholdReach) {
                            std::fprintf(stderr, "[wave-resume-stance] time_us=%llu leg=%d\n",
                                static_cast<unsigned long long>(exchange_now), leg);
                        }
                    } else if (planned_stance) {
                        StanceFootInputs st{};
                        st.anchor = anchor;
                        st.v_foot_body = v_foot;
                        // New plants start at the stance origin. Using gait φ here jumped
                        // STAND→WALK feet to a mid-stroke target when first-stride coverage
                        // seeds Φ away from 0. After this sample the latch integrates v dt.
                        st.phase = new_plant ? 0.0 : ph;
                        st.f_hz = f_hz;
                        planStanceFoot(st, p, v);
                    } else {
                        // Hold first plant: keep the swing foothold XY.
                        // Snapping to stance_end parked the next stance at the back of
                        // the disk (workspace XY gone, Cartesian collapsed).
                        const double swing_f_hz = recovery_touchdown ? 1.0 : f_hz;
                        const double tau = clamp01((ph - duty) / swing_span);
                        double tau_use = tau;
                        double swing_extra_down_z = 0.0;
                        contact_foot_response::adjustSwingTauAndVerticalExtension(
                            true,
                            est.foot_contacts[leg_index],
                            est,
                            tau,
                            tau_use,
                            swing_extra_down_z,
                            &est.foot_contact_fusion[leg_index],
                            hold_early_contact_phase);
                        trace_swing_tau_raw = tau;
                        trace_swing_tau_used = tau_use;
                        const auto sw = swingInputs(anchor, swing_f_hz, tau_use);
                        evalSwingPlan(commitSwingPlan(leg_index, kinematic_est, swing_motion, sw),
                                      sw.tau01, p, v);
                        v = supportFootVelocityAt(p, body_mot);
                    }
                } else {
                    auto& handoff = landing_handoffs_[leg_index];
                    double velocity_scale = 1.0;
                    if (landing_anchor_enabled && handoff.stance_seen) {
                        handoff.settling_s = std::min(handoff.settling_s + dt_s, kLandingSettleTimeS);
                        const double u = handoff.settling_s / kLandingSettleTimeS;
                        velocity_scale = u*u*(3.0-2.0*u);
                    }
                    const Vec3 v_now =
                        supportFootVelocityAt(latched_stance_pos_[leg_index], body_mot) * velocity_scale;
                    p = latched_stance_pos_[leg_index] + v_now * dt_s;
                    v = supportFootVelocityAt(p, body_mot) * velocity_scale;
                }
                first_stance_target = planned_stance && (new_plant || replant_planned);
                if (completed_delayed_swing && have_last_emitted_target_[leg_index]) {
                    const Vec3 coxa = geometry_.legGeometry[leg].bodyCoxaOffset;
                    const Vec3 prior = body_controller_detail::untiltStanceAboutCoxa(
                        body_rotation, coxa, last_emitted_target_[leg_index]);
                    p.x = prior.x;
                    p.y = prior.y;
                    v = supportFootVelocityAt(p, body_mot);
                }
                target = p;
                target.z = anchor.z;
                target_vel = target_vel + v;
                if (terrain_blend_scale > 0.0 && foot_terrain_cfg_.enable_stance_tilt_leveling &&
                    est.foot_contacts[leg_index]) {
                    target.z += terrain_blend_scale * trust_scale *
                                contact_foot_response::stanceTiltLevelingDeltaZ(est, intent, anchor.x, anchor.y);
                }
                if (new_plant || replant_planned) {
                    latched_plant_pos_[leg_index] = target;
                    const double v_xy = std::hypot(v_foot.x, v_foot.y);
                    latched_stroke_l_m_[leg_index] = v_xy * (duty / f_hz);
                }
                // A budget latched at an almost stationary plant cannot
                // represent a later accelerating/reversing twist. Re-evaluate
                // the SAME speed-times-stance formula, with no extra distance
                // multiplier, plant rebase or change to the reachable annulus.
                if(foot_tracking&&planned_stance&&!support_hold)
                    latched_stroke_l_m_[leg_index]=nativeTrackingStrokeBudget(
                        latched_stroke_l_m_[leg_index],v_foot,duty,gait.stride_phase_rate_hz.value);
                last_stroke_clamp_hit_[leg_index] = clampPlanarStrokeFromPlant(
                    latched_plant_pos_[leg_index], latched_stroke_l_m_[leg_index], target);
                have_stance_pos_[leg_index] = true;
                latched_stance_pos_[leg_index] = target;
                last_planned_stance_[leg_index] = planned_stance;
            } else {
                ordinary_stance_release = have_stance_pos_[leg_index] &&
                    last_planned_stance_[leg_index] && !recovery_touchdown;
                const bool released_hold = have_stance_pos_[leg_index] && !last_planned_stance_[leg_index] &&
                    have_last_emitted_target_[leg_index] && !recovery_touchdown;
                ordinary_held_release = released_hold;
                have_stance_pos_[leg_index] = false;
                latched_plant_pos_[leg_index] = Vec3{};
                latched_stroke_l_m_[leg_index] = 0.0;
                last_planned_stance_[leg_index] = false;
                have_last_clamped_stance_[leg_index] = false;
                last_clamped_stance_body_[leg_index] = Vec3{};
                const double swing_f_hz = recovery_touchdown ? 1.0 : f_hz;
                const double tau = clamp01((ph - duty) / swing_span);
                const bool start_delayed =
                    (retime_delayed_swing ||
                     (waveSwingExecutionEnabled() && intent.gait == GaitType::WAVE)) &&
                    released_hold && tau > 0.0 && tau < 1.0;
                if (start_delayed) release_tau = tau;
                if (recovery_touchdown) release_tau = 0.0;
                const double remaining = 1.0 - release_tau;
                double swing_tau = clamp01((tau - release_tau) / remaining);
                constexpr std::uint64_t kHeldSwingHandoffWindowUs = 375'000;
                constexpr double kHeldSwingClockDurationS = 0.405;
                constexpr double kHeldSwingClockEndPhase = 0.72;
                const auto handoff_us = wave_held_swing_.handoff_us;
                if (handoff_us != 0 && exchange_now >= handoff_us &&
                    exchange_now - handoff_us <= kHeldSwingHandoffWindowUs &&
                    wave_held_swing_.inherited_hold[leg_index] &&
                    gait.support_liftoff_safe_to_lift[leg_index] && safety.leg_enabled[leg_index] &&
                    command_dt_s > 0.0) {
                    auto& release_us = wave_held_swing_.release_us[leg_index];
                    if (start_delayed && release_us == 0) {
                        release_us = exchange_now;
                    }
                    if (release_us != 0 && exchange_now >= release_us) {
                        // The RIPPLE-to-WAVE blend can stall or rewind the remapped phase.
                        // Advance the inherited release using elapsed command time while
                        // leaving support holds and touchdown response in control.
                        const double elapsed_s = (exchange_now - release_us) * 1e-6 + command_dt_s;
                        swing_tau = std::max(swing_tau,
                            std::min(elapsed_s / kHeldSwingClockDurationS, kHeldSwingClockEndPhase));
                    }
                }
                const double tau_for_terrain_xy = tau;
                double tau_use = swing_tau;
                double swing_extra_down_z = 0.0;
                if (!start_delayed) {
                    const auto& quality = est.joint_state_quality[leg_index];
                    const bool ordinary_tripod_phase = issuedTripodLiftFirst && !planned_stance &&
                        walking && native_bundle && !gait_clock_reversed && intent.gait == GaitType::TRIPOD &&
                        issued_targets && safety.leg_enabled[leg_index] && quality.position_valid &&
                        quality.source == JointStateSource::Simulated && !recovery_touchdown &&
                        release_tau == 0.0 &&
                        (!tripod_exchange || !tripod_exchange->returns[leg_index].start_us);
                    const bool own_entry_phase = issuedTripodEntryPhaseHold && ordinary_tripod_phase &&
                        swing_tau < .5 && issued_swing_entries_[leg_index].has_value();
                    flight_gate_eligible = issuedTripodFlightTouchdown && ordinary_tripod_phase &&
                        measured_pose_valid && have_support_foot_world_z_[leg_index];
                    auto& flight = flight_touchdowns_[leg_index];
                    if (flight_gate_eligible && flight) {
                        const Vec3 foot = LegFK{}.footInBodyFrame(
                            est.leg_states[leg_index], geometry_.legGeometry[leg_index]).pos_body_m;
                        const double clearance = contact_geometry_height_m + (measured_rotation * foot).z -
                            support_foot_world_z_[leg_index];
                        contact_foot_response::applyFlightOwnedTouchdown(
                            *flight, est.foot_contacts[leg_index], est, clearance, swing_tau,
                            tau_use, swing_extra_down_z);
                    } else {
                        const bool flight_entry_tick = flight_gate_eligible && ordinary_stance_release &&
                            (issuedTripodStartAtUs == 1 || issuedTripodStartAtUs == exchange_now) &&
                            gait.support_liftoff_safe_to_lift[leg_index] &&
                            (.5 - tau) * gait.swing_duration_s > 2.0 * command_dt_s;
                        contact_foot_response::adjustSwingTauAndVerticalExtension(
                            true, est.foot_contacts[leg_index], est, swing_tau, tau_use, swing_extra_down_z,
                            &est.foot_contact_fusion[leg_index],
                            hold_early_contact_phase || own_entry_phase || flight_entry_tick);
                    }
                }
                trace_swing_tau_raw = tau;
                trace_swing_tau_used = tau_use;
                trace_release_tau = release_tau;

                auto sw = swingInputs(anchor, swing_f_hz, tau_use);
                Vec3 p{};
                Vec3 v{};
                auto& plan = committed_swing_plan_[leg_index];
                if (start_delayed) {
                    const Vec3 start = body_controller_detail::delayedSwingStartFromEmitted(
                        body_rotation, last_emitted_target_[leg_index]);
                    plan = retimeSwingFromPlantedTarget(
                        resolveSwingPlan(kinematic_est, swing_motion, sw), start, remaining);
                    if (delayedSwingRateTraceEnabled()) {
                        const double landing_delta_z =
                            anchor.z + swing_height_hold_release_m - plan.anchor_z;
                        const body_controller_detail::DelayedSwingRateEstimate estimate =
                            body_controller_detail::delayedSwingRateEstimate(
                                plan,
                                geometry_,
                                leg,
                                body_rotation,
                                landing_delta_z,
                                ease_liftoff,
                                std::array<double, kJointsPerLeg>{});
                        std::cerr << std::setprecision(12)
                                  << "{\"kind\":\"delayed_swing_rate_trace\",\"schema_version\":1"
                                  << ",\"time_us\":" << intent.timestamp_us.value
                                  << ",\"leg\":" << leg
                                  << ",\"release_tau\":" << release_tau
                                  << ",\"available_s\":" << estimate.available_s
                                  << ",\"required_s\":" << estimate.required_s
                                  << ",\"ratio\":" << estimate.ratio
                                  << ",\"max_segment_s\":" << estimate.max_segment_s
                                  << ",\"max_segment_joint\":" << estimate.max_segment_joint
                                  << ",\"coxa_travel_rad\":" << estimate.joint_travel_rad[COXA]
                                  << ",\"femur_travel_rad\":" << estimate.joint_travel_rad[FEMUR]
                                  << ",\"tibia_travel_rad\":" << estimate.joint_travel_rad[TIBIA]
                                  << ",\"samples\":" << estimate.samples
                                  << ",\"finite\":" << (estimate.finite ? "true" : "false")
                                  << ",\"gravity_joint_bias_rad\":0"
                                  << "}\n";
                    }
                }
                if (release_tau == 0.0) commitSwingPlan(leg_index, kinematic_est, swing_motion, sw);
                if (rebase_loaded_swing) {
                    auto& start = tripod_swing_start_[leg_index];
                    const auto& quality = est.joint_state_quality[leg_index];
                    const bool ordinary_release = release_tau == 0.0 && !recovery_touchdown &&
                        safety.leg_enabled[leg_index] && quality.position_valid &&
                        quality.source == JointStateSource::Simulated &&
                        (!tripod_exchange || !tripod_exchange->returns[leg_index].start_us);
                    if (!ordinary_release) {
                        start.reset();
                    } else if (ordinary_stance_release &&
                        (raw_sim_sample->foot_contacts[leg_index] || waveSwingFootLoaded(true,
                            raw_sim_sample->foot_normal_impulse_ns[leg_index] / command_dt_s, true))) {
                        const auto& geo = geometry_.legGeometry[leg_index];
                        const Vec3 issued = LegFK{}.footInBodyFrame(
                            issued_targets->leg_states[leg_index], geo).pos_body_m;
                        const Vec3 origin = body_controller_detail::delayedSwingStartFromEmitted(
                            body_rotation, issued);
                        const double jump_m = std::hypot(origin.x - plan.p0x, origin.y - plan.p0y);
                        // The integrated stance can end far from the nominal point
                        // predicted using the current twist. Keep the actual entry
                        // for this swing when the loaded seam exceeds the lift scale.
                        if (jump_m > plan.swing_height_m) {
                            start = origin;
                            if (traceFootholdReach) {
                                std::fprintf(stderr, "[tripod-swing-rebase] time_us=%llu leg=%zu jump_mm=%.3f\n",
                                    static_cast<unsigned long long>(exchange_now), leg_index, 1000.0 * jump_m);
                            }
                        }
                    }
                    if (start) {
                        plan.p0x = start->x;
                        plan.p0y = start->y;
                    }
                }
                if (waveSwingExecutionEnabled() && intent.gait == GaitType::WAVE && plan.valid) {
                    const auto estimate = body_controller_detail::delayedSwingRateEstimate(
                        plan, geometry_, leg, body_rotation, 0.0, ease_liftoff, {});
                    tau_use = limitSwingTauToActuator(
                        tau_use, estimate.available_s,
                        estimate.finite ? estimate.required_s : 0.0);
                    swing_tau = tau_use;
                    trace_swing_tau_used = tau_use;
                    sw.tau01 = tau_use;
                    if (start_delayed) {
                        std::fprintf(stderr,
                            "[wave-swing-execution] time_us=%llu leg=%d phase=%s tau=%.6f load_n=%.6f booked_ms=%.3f executed_ms=0 support=%d\n",
                            static_cast<unsigned long long>(intent.timestamp_us.value), leg,
                            execution_loaded ? "authorized" : "lifting", tau_use, load_n,
                            gait.swing_duration_s * 1000.0, static_cast<int>(support_covers_slot));
                    }
                }
                wave_execution_tau_[leg_index] = tau_use;
                if (assess_swing && !swing_execution_[leg_index].assessed) {
                    auto& execution = swing_execution_[leg_index];
                    execution.assessed = true;
                    const auto& quality = est.joint_state_quality[leg_index];
                    auto preview = std::exchange(stance_exit_previews_[leg_index], std::nullopt);
                    if (preview) {
                        const auto& actual = issued_targets->leg_states[leg_index];
                        const auto& geo = geometry_.legGeometry[leg_index];
                        const auto error = [&](const LegState& estimate) {
                            double peak = 0.0;
                            for (int joint = 0; joint < kJointsPerLeg; ++joint) {
                                peak = std::max(peak, std::abs(estimate.joint_state[joint].pos_rad.value -
                                                             actual.joint_state[joint].pos_rad.value));
                            }
                            return peak;
                        };
                        LegFK fk;
                        const double foot_error_m = vecNorm(fk.footInBodyFrame(preview->projected, geo).pos_body_m -
                                                          fk.footInBodyFrame(actual, geo).pos_body_m);
                        std::fprintf(stderr,
                            "[wave-stance-preview] time_us=%llu leg=%d predicted_lead_ms=%.3f elapsed_ms=%.3f held=%d safe=%d projected_error_rad=%.6f held_command_error_rad=%.6f projected_foot_error_mm=%.3f predicted_slot_ms=%.3f predicted_nominal_ms=%.3f predicted_trapezoid_slot_ms=%.3f\n",
                            static_cast<unsigned long long>(intent.timestamp_us.value), leg, 1000.0 * preview->lead_s,
                            0.001 * (intent.timestamp_us.value - preview->timestamp_us),
                            static_cast<int>(preview->held_after_preview),
                            static_cast<int>(gait.support_liftoff_safe_to_lift[leg_index]),
                            error(preview->projected), error(preview->issued), 1000.0 * foot_error_m,
                            1000.0 * preview->swing_slot_s, 1000.0 * preview->nominal_minimum_s.value_or(-0.001),
                            1000.0 * preview->nominal_trapezoid_slot_s.value_or(-0.001));
                    }
                    if (gait.support_liftoff_safe_to_lift[leg_index] && !recovery_touchdown &&
                        have_support_foot_world_z_[leg_index] && safety.leg_enabled[leg_index] &&
                        quality.position_valid && quality.velocity_valid &&
                        quality.source == JointStateSource::Simulated) {
                        const double nominal_slot_s = (1.0 - tau) * gait.swing_duration_s;
                        const double phase_advance = std::remainder(gait.phase[leg] - previous_phase[leg], 1.0);
                        // The blended offset moves independently of the cadence.
                        // Use the observed advance to bound the wall time to wrap.
                        const double wrap_s = (changing_wave_duty && phase_advance > 0.0 && dt_s > 0.0)
                            ? (1.0 - gait.phase[leg]) * dt_s / phase_advance : nominal_slot_s;
                        const RateFeasibleSwingRequest request{
                            issued_targets->leg_states[leg_index], est.leg_states[leg_index],
                            swingWaypoint(plan, geometry_.legGeometry[leg_index], 0.5, release_tau, anchor.z),
                            swingWaypoint(plan, geometry_.legGeometry[leg_index], 1.0, release_tau, anchor.z),
                            measured_rotation.transpose() * Vec3{0, 0, 1},
                            support_foot_world_z_[leg_index] - contact_geometry_height_m,
                            nominal_slot_s, command_dt_s,
                            walkSlewNoLoadFraction()};
                        const auto logJoints = [](const LegState& state, bool velocity) {
                            for (int joint = 0; joint < kJointsPerLeg; ++joint) {
                                const auto& value = state.joint_state[joint];
                                std::fprintf(stderr, "%s%.9f", joint ? "," : "",
                                    velocity ? value.vel_radps.value : value.pos_rad.value);
                            }
                        };
                        std::fprintf(stderr, "[wave-swing-request] time_us=%llu leg=%d issued=",
                                     static_cast<unsigned long long>(intent.timestamp_us.value), leg);
                        logJoints(request.issued, false);
                        std::fprintf(stderr, " measured=");
                        logJoints(request.measured, false);
                        std::fprintf(stderr, " measured_rates=");
                        logJoints(request.measured, true);
                        std::fprintf(stderr,
                            " nominal_lift=%.9f,%.9f,%.9f nominal_landing=%.9f,%.9f,%.9f up=%.9f,%.9f,%.9f ground=%.9f\n",
                            request.nominal_lift.x, request.nominal_lift.y, request.nominal_lift.z,
                            request.nominal_landing.x, request.nominal_landing.y, request.nominal_landing.z,
                            request.world_up_body.x, request.world_up_body.y, request.world_up_body.z,
                            request.ground_projection_m);
                        auto decision = selectRateFeasibleSwing(request, geometry_.legGeometry[leg_index]);
                        // A live rate bound must confirm the shortfall in
                        // the stance preview. Compact an already approved
                        // swing within its existing phase window.
                        if (resumed_wave_evidence && !decision.plan &&
                            preview->nominal_trapezoid_slot_s.value_or(0.0) > nominal_slot_s &&
                            decision.nominal_trapezoid_slot_s.value_or(0.0) >
                                nominal_slot_s + 1.0 / hexapod_dynamics::kServoOmegaN &&
                            raw_sim_sample->foot_contacts[leg] &&
                            waveSwingFootLoaded(true, raw_sim_sample->foot_normal_impulse_ns[leg] / command_dt_s, true)) {
                            auto compact = request;
                            const Vec3 up = compact.world_up_body;
                            const Vec3 landing = compact.nominal_landing;
                            const double nominal_z = up.x * landing.x + up.y * landing.y + up.z * landing.z;
                            compact.nominal_landing = landing + up * (compact.ground_projection_m - nominal_z);
                            compact.minimum_issued_rise_m = kMinFittedToeRiseM;
                            auto candidate = selectRateFeasibleSwing(compact, geometry_.legGeometry[leg_index], true);
                            if (candidate.plan) {
                                decision = candidate;
                                execution.preserve_landing = true;
                            }
                            if (traceFootholdReach) std::fprintf(stderr,
                                "[wave-resume-short-fit] time_us=%llu leg=%d fit=%d lift_mm=%.3f\n",
                                static_cast<unsigned long long>(exchange_now), leg,
                                candidate.plan.has_value(), 1000.0 * candidate.predicted_clearance_m);
                        }
                        if (traceFootholdReach && wrap_s + command_dt_s < nominal_slot_s) {
                            auto short_request = request;
                            short_request.available_s = wrap_s;
                            short_request.prefer_touchdown = true;
                            const auto short_fit = selectRateFeasibleSwing(
                                short_request, geometry_.legGeometry[leg_index], true);
                            std::fprintf(stderr, "[wave-blended-slot] time_us=%llu leg=%d nominal_ms=%.3f "
                                "wrap_ms=%.3f fit=%d clearance_mm=%.3f\n",
                                static_cast<unsigned long long>(exchange_now), leg, 1000.0 * nominal_slot_s,
                                1000.0 * wrap_s, short_fit.plan.has_value(),
                                1000.0 * short_fit.predicted_clearance_m);
                        }
                        execution.start_us = intent.timestamp_us.value;
                        execution.slot_s = request.available_s;
                        if (feasibility_mode == NativeSwingFeasibility::Execute && decision.plan) {
                            if (!wave_step || (coordinate_wave_transfer && wave_exchange_donor_ != leg)) {
                                execution.plan = decision.plan;
                            } else if (!coordinate_wave_transfer && wave_step->commit(leg, exchange_now, est.sample_id,
                                           !gait.stability_hold_stance[leg_index], *decision.plan,
                                           est.body_twist_state.body_trans_m.z + request.ground_projection_m)) {
                                if (traceFootholdReach) {
                                    std::fprintf(stderr, "[wave-step-commit] time_us=%llu leg=%d slot_ms=%.3f\n",
                                        static_cast<unsigned long long>(exchange_now), leg,
                                        wave_step->duration() * 1000.0);
                                }
                            }
                        }
                        std::fprintf(stderr,
                            "[wave-swing-feasibility] time_us=%llu leg=%d available_ms=%.3f nominal_ms=%.3f shortest_slot_ms=%.3f candidate=%d clearance_mm=%.3f landing_error_mm=%.3f shift_mm=%.3f nominal_smoothstep_slot_ms=%.3f nominal_trapezoid_slot_ms=%.3f "
                            "issued_lift_travel_ms=%.3f measured_lift_travel_ms=%.3f measured_trapezoid_slot_ms=%.3f\n",
                            static_cast<unsigned long long>(intent.timestamp_us.value), leg,
                            1000.0 * request.available_s, 1000.0 * decision.nominal_minimum_s.value_or(-1.0),
                            1000.0 * decision.shortest_candidate_slot_s.value_or(-1.0),
                            static_cast<int>(decision.plan.has_value()), 1000.0 * decision.predicted_clearance_m,
                            1000.0 * decision.predicted_landing_error_m, 1000.0 * decision.landing_shift_m,
                            1000.0 * decision.nominal_smoothstep_slot_s.value_or(-0.001),
                            1000.0 * decision.nominal_trapezoid_slot_s.value_or(-0.001),
                            1000.0 * decision.nominal_lift_travel_s.value_or(-0.001),
                            1000.0 * decision.measured_lift_travel_s.value_or(-0.001),
                            1000.0 * decision.measured_nominal_trapezoid_slot_s.value_or(-0.001));
                    }
                }
                evalSwingPlan(plan, sw.tau01, p, v, ease_liftoff);
                if (leg == kR2SwingDumpLeg) {
                    r2_swing_this_leg = true;
                    r2_sw = sw;
                    r2_planned_pre_rot = p;
                    r2_foothold = computeSwingFootPlacement(kinematic_est, swing_motion, sw);
                }
                target = p;
                // Height hold deliberately pushes planted feet below their unloaded nominal
                // position to counter servo compliance. A swing foot must not inherit that
                // support preload: doing so consumes most of the clearance arc and leaves the
                // 18 mm contact sphere dragging through nearly the entire swing.
                if (release_tau > 0.0) {
                    const double blend = tau_use * tau_use * (3.0 - 2.0 * tau_use);
                    const double landing_delta_z = anchor.z + swing_height_hold_release_m - plan.anchor_z;
                    target.z += blend * landing_delta_z;
                    v.z += 6.0 * tau_use * (1.0 - tau_use) * landing_delta_z * plan.f_hz / plan.swing_span;
                } else {
                    target.z += swing_height_hold_release_m;
                }
                swing_lift_m = std::max(0.0, p.z - (release_tau > 0.0 ? plan.anchor_z : sw.anchor.z));
                const double resolved_height = committed_swing_plan_[leg_index].swing_height_m;
                swing_lift_fraction = resolved_height > 1e-9
                    ? std::clamp(swing_lift_m / resolved_height, 0.0, 1.0) : 0.0;
                const Vec3 before_terrain = target;
                if (terrain_snapshot != nullptr) {
                    applyTerrainSwingXYNudge(*terrain_snapshot, est, foot_terrain_cfg_, tau_for_terrain_xy, &target);
                    applyTerrainSwingClearance(*terrain_snapshot, est, foot_terrain_cfg_, &target);
                }
                target.z -= swing_extra_down_z;
                if (hold_wave_ascent_phase && tau < 0.40 &&
                    have_last_emitted_target_[leg_index]) {
                    // Keep most of the planned lift and only a fraction of the
                    // horizontal step so the slew budget is not spent on XY.
                    const Vec3 prior = body_controller_detail::delayedSwingStartFromEmitted(
                        body_rotation, last_emitted_target_[leg_index]);
                    target.x = prior.x + 0.35 * (target.x - prior.x);
                    target.y = prior.y + 0.35 * (target.y - prior.y);
                }
                if (r2_swing_this_leg) {
                    r2_terrain_xy_delta = Vec3{target.x - before_terrain.x, target.y - before_terrain.y, 0.0};
                    r2_untilted = target;
                }
                target_vel = target_vel + v;
            }
        } else if (intent.requested_mode == RobotMode::STAND &&
                   est.foot_contacts[static_cast<std::size_t>(leg)]) {
            if (terrain_blend_scale > 0.0 && foot_terrain_cfg_.enable_stance_tilt_leveling) {
                target.z += terrain_blend_scale * trust_scale *
                            contact_foot_response::stanceTiltLevelingDeltaZ(est, intent, target.x, target.y);
            }
        }

        if (used_stance_kinematics) {
            // Stance lean about the coxa, not the body origin, so pitch/roll do not
            // translate the untilted plant in body XY before the stroke projector.
            const Vec3 coxa = geometry_.legGeometry[leg].bodyCoxaOffset;
            target = body_controller_detail::tiltStanceAboutCoxa(body_rotation, coxa, target);
            target_vel = body_rotation * target_vel;
        } else {
            target = body_rotation * target;
            target_vel = body_rotation * target_vel;
        }
        target_vel = target_vel + cross(intent.twist.twist_vel_radps, target);

        if (contact_height_enabled && walking && !used_stance_kinematics &&
            measured_pose_valid && have_support_foot_world_z_[leg]) {
            // A loaded stance target can lie below the observed contact point.
            // Do not spend the swing clearance merely releasing that preload.
            // Use the existing smooth lift profile (zero at either endpoint),
            // not a new gain or a discontinuous target jump at liftoff.
            const double world_z = contact_geometry_height_m + (measured_rotation * target).z;
            const double missing_clearance = support_foot_world_z_[leg] + swing_lift_m - world_z;
            target.z += swing_lift_fraction * std::max(0.0, missing_clearance) / measured_rotation.m[2][2];
        }

        const Vec3 pre_reach_trace_target = target;
        const Vec3 pre_reach_trace_velocity = target_vel;
        if (apply_workspace_clamp) {
            const Vec3 target_before_reach = target;
            target = foot_reachability::clampFootPositionBody(geometry_.legGeometry[leg], target, kFootReachInsetM);
            foot_reachability::clipVelocityForReachClamp(target_before_reach, target, &target_vel);
        } else if (used_stance_kinematics) {
            const Vec3 target_before_reach = target;
            const std::size_t leg_index = static_cast<std::size_t>(leg);
            const Vec3* last_in_reach =
                have_last_clamped_stance_[leg_index] ? &last_clamped_stance_body_[leg_index] : nullptr;
            const foot_reachability::StrokeAlongStrokeResult projected =
                foot_reachability::clampPlantedFootPosition(
                    geometry_.legGeometry[leg], last_in_reach, target, kFootReachInsetM);
            target = projected.pos_body_m;
            last_workspace_xy_hit_[leg_index] = projected.planar_xy_hit;
            foot_reachability::clipVelocityForReachClamp(target_before_reach, target, &target_vel);
            last_clamped_stance_body_[leg_index] = target;
            have_last_clamped_stance_[leg_index] = true;
            const double planar_shift =
                std::hypot(target.x - target_before_reach.x, target.y - target_before_reach.y);
            if (planar_shift > 1e-9) {
                const Vec3 coxa = geometry_.legGeometry[leg].bodyCoxaOffset;
                Vec3 mixed = target_before_reach;
                mixed.x = target.x;
                mixed.y = target.y;
                const Vec3 untilted = body_controller_detail::untiltStanceAboutCoxa(
                    body_rotation, coxa, mixed);
                latched_stance_pos_[leg_index].x = untilted.x;
                latched_stance_pos_[leg_index].y = untilted.y;
            }
        }

        if (retime_delayed_swing && receiving_support_screen && trace_planned_stance &&
            used_stance_kinematics && measured_pose_valid && have_support_foot_world_z_[leg]) {
            // Fade the ground reference at liftoff and touchdown. Lower only
            // as far as the already-projected stance XY can reach.
            const double stance_progress = clamp01(gait.phase[leg] / duty);
            const double ramp = clamp01(5.0 * std::min(stance_progress, 1.0 - stance_progress));
            const double blend = ramp * ramp * (3.0 - 2.0 * ramp);
            double target_world_z = contact_geometry_height_m + (measured_rotation * target).z;
            double raw_gap = target_world_z - support_foot_world_z_[leg];
            if (wave_receiver_xy_screen && !est.foot_contacts[leg] &&
                have_support_contact_world_xy_[leg] &&
                raw_gap > contact_foot_response::kMaxTouchdownExtensionM) {
                // The 14 mm lower is already saturated. Step XY toward the last
                // contact, at most 15 mm, so that same cap can reach the plane.
                const Vec3 origin = est.body_twist_state.body_trans_m;
                const Vec3 world_delta{
                    support_contact_world_xy_[leg].x - origin.x,
                    support_contact_world_xy_[leg].y - origin.y,
                    0.0};
                const Vec3 desired = measured_rotation.transpose() * world_delta;
                Vec3 step{desired.x - target.x, desired.y - target.y, 0.0};
                const double mag = std::hypot(step.x, step.y);
                constexpr double kMaxReceiverXyStepM = 0.015;
                if (mag > kMaxReceiverXyStepM) {
                    step.x *= kMaxReceiverXyStepM / mag;
                    step.y *= kMaxReceiverXyStepM / mag;
                }
                if (mag > 1e-6) {
                    Vec3 shifted = target;
                    shifted.x += step.x;
                    shifted.y += step.y;
                    const auto clamped = foot_reachability::clampFootPositionAlongStroke(
                        geometry_.legGeometry[leg], &target, shifted, kFootReachInsetM);
                    target.x = clamped.pos_body_m.x;
                    target.y = clamped.pos_body_m.y;
                    target_world_z = contact_geometry_height_m + (measured_rotation * target).z;
                    raw_gap = target_world_z - support_foot_world_z_[leg];
                }
            }
            if (!est.foot_contacts[leg] &&
                raw_gap > contact_foot_response::kMaxTouchdownExtensionM) {
                saturated_receiver[static_cast<std::size_t>(leg)] = true;
                saturated_receiver_gap_m = std::max(
                    saturated_receiver_gap_m,
                    raw_gap - contact_foot_response::kMaxTouchdownExtensionM);
            }
            const double excess = std::clamp(raw_gap,
                                             0.0, contact_foot_response::kMaxTouchdownExtensionM);
            if (excess > 0.0 && blend > 0.0) {
                Vec3 lower = target;
                lower.z -= blend * excess / measured_rotation.m[2][2];
                const auto reachable = foot_reachability::clampFootPositionAlongStroke(
                    geometry_.legGeometry[leg], &target, lower, kFootReachInsetM);
                if (!reachable.planar_xy_hit) {
                    trace_receiving_support_dz_m = std::min(0.0, reachable.pos_body_m.z - target.z);
                    target.z += trace_receiving_support_dz_m;
                    foot_reachability::clipVelocityForReachClamp(lower, target, &target_vel);
                }
            }
        }

        if (support_retention_.leg == leg && trace_planned_stance &&
            used_stance_kinematics && have_support_foot_world_z_[leg]) {
            const auto& geo = geometry_.legGeometry[leg];
            const Vec3 origin{measured_origin.x, measured_origin.y, contact_geometry_height_m};
            constexpr double kRampInUs = 25'000.0;
            constexpr double kRampOutUs = 75'000.0;
            const std::uint64_t elapsed_us = exchange_now >= support_retention_.start_us
                ? exchange_now - support_retention_.start_us : 0;
            const double fade_in = std::clamp(elapsed_us / kRampInUs, 0.0, 1.0);
            const double fade_out =
                std::clamp((support_retention_.end_us - exchange_now) / kRampOutUs, 0.0, 1.0);
            const Vec3 goal = measured_rotation.transpose() * (support_retention_.world_anchor - origin);
            const Vec3 blended = target + (goal - target) * std::min(fade_in, fade_out);
            const auto feasible = foot_reachability::clampFootPositionAlongStroke(
                geo, &target, blended, kFootReachInsetM);
            foot_reachability::clipVelocityForReachClamp(target, feasible.pos_body_m, &target_vel);
            target = feasible.pos_body_m;
        }

        // Ease excess preload out of a reachable stance target before its
        // scheduled release. The observed support gate and normal swing still own takeoff.
        auto& unload_started_us = stance_unload_started_us_[leg];
        if (!prepare_stance_exit || !trace_planned_stance || !used_stance_kinematics ||
            !gait.support_liftoff_safe_to_lift[leg] || !have_support_foot_world_z_[leg] ||
            !safety.leg_enabled[leg] || !est.foot_contacts[leg] || exchange_now < unload_started_us) {
            unload_started_us = 0;
        } else {
            const auto& geo = geometry_.legGeometry[leg];
            const Vec3 up = measured_rotation.transpose() * Vec3{0, 0, 1};
            const double ground = support_foot_world_z_[leg] - contact_geometry_height_m;
            const double target_height = (measured_rotation * target).z;
            const double lead_s = (duty - gait.phase[leg]) * gait.swing_duration_s / swing_span;
            constexpr double kPreloadDepthM = 0.020;
            constexpr double kServoResponseS = 2.0 / hexapod_dynamics::kServoOmegaN;
            if (unload_started_us == 0 && last_workspace_xy_hit_[leg] &&
                ground - target_height >= kPreloadDepthM && lead_s > 0.0 && lead_s <= kServoResponseS) {
                const auto sw = swingInputs(nominal[leg] - planar_body_offset, f_hz, 0.0);
                const auto plan = resolveSwingPlan(kinematic_est, swing_motion, sw);
                const Vec3 apex = swingWaypoint(plan, geo, 0.5, 0.0, sw.anchor.z);
                const double apex_height = (measured_rotation * apex).z;
                constexpr double kActuatorResponseS = 1.0 / hexapod_dynamics::kServoOmegaN;
                constexpr double kLowApexReserveM = 0.020;
                // A shallow apex and a tight actuator slot can consume the
                // entire lift while the joint command is still catching up.
                bool short_apex_budget = false;
                if (preserve_wave_swing_reserve && apex_height > ground &&
                    apex_height - ground < kLowApexReserveM &&
                    lead_s + command_dt_s <= kActuatorResponseS &&
                    issued_targets && command_dt_s > 0.0) {
                    const auto lift = LegIK::solveReachableFoot(FootTarget{apex}, geo);
                    const auto landing = LegIK::solveReachableFoot(
                        FootTarget{swingWaypoint(plan, geo, 1.0, 0.0, sw.anchor.z)}, geo);
                    if (lift && landing) {
                        const auto& issued = issued_targets->leg_states[leg];
                        const double rate_scale = walkSlewNoLoadFraction();
                        const auto slot = minimumSwingSlot(issued, *lift, *landing, geo, command_dt_s,
                            rate_scale, SwingJointProfile::TrapezoidalVelocity);
                        const auto ascent = swingJointTravelTime(issued, *lift, geo, rate_scale);
                        short_apex_budget = slot && ascent &&
                            *slot > gait.swing_duration_s + kActuatorResponseS &&
                            *ascent + kActuatorResponseS > .5 * gait.swing_duration_s;
                    }
                }
                if (apex_height <= ground || short_apex_budget) {
                    unload_started_us = exchange_now;
                    if (traceFootholdReach) {
                        std::fprintf(stderr,
                            "[wave-stance-unload] time_us=%llu leg=%d lead_ms=%.3f depth_mm=%.3f apex_mm=%.3f\n",
                            static_cast<unsigned long long>(exchange_now), leg, lead_s * 1000.0,
                            (ground - target_height) * 1000.0, (apex_height - ground) * 1000.0);
                    }
                }
            }
            if (unload_started_us != 0) {
                constexpr double kRampUs = 25'000.0;
                constexpr double kContactDepthM = 0.003;
                const double blend = std::clamp((exchange_now - unload_started_us) / kRampUs, 0.0, 1.0);
                const double lift = std::max(0.0, ground - kContactDepthM - target_height) * blend;
                const Vec3 goal = target + up * lift;
                const auto feasible = foot_reachability::clampFootPositionAlongStroke(
                    geo, &target, goal, kFootReachInsetM);
                foot_reachability::clipVelocityForReachClamp(target, feasible.pos_body_m, &target_vel);
                target = feasible.pos_body_m;
            }
        }

        if (intent.gait == GaitType::TRIPOD && paired_handoff_.braking_leg == leg &&
            trace_planned_stance && used_stance_kinematics && have_support_foot_world_z_[leg] &&
            safety.leg_enabled[leg]) {
            const auto& geo = geometry_.legGeometry[leg];
            const Vec3 up = measured_rotation.transpose() * Vec3{0, 0, 1};
            const auto elapsed_us = exchange_now - paired_handoff_.touchdown_us;
            constexpr double kBrakingDepthM = 0.006;
            constexpr double kBrakingRampInUs = 30'000.0;
            constexpr double kBrakingRampOutUs = 60'000.0;
            constexpr double kBrakingDurationUs = 200'000.0;
            const double ramp = std::min(std::clamp(elapsed_us / kBrakingRampInUs, 0.0, 1.0),
                std::clamp((kBrakingDurationUs - elapsed_us) / kBrakingRampOutUs, 0.0, 1.0));
            // Preserve the stance stroke in the ground plane while sharing the
            // returning foot's load with a contact that can brake the body.
            const Vec3 goal = target - up * (kBrakingDepthM * ramp);
            const auto feasible = foot_reachability::clampFootPositionAlongStroke(
                geo, &target, goal, kFootReachInsetM);
            foot_reachability::clipVelocityForReachClamp(target, feasible.pos_body_m, &target_vel);
            target = feasible.pos_body_m;
        }

        // Add a smooth contact-referenced liftoff floor after reach projection.
        // Fade it out as commanded yaw
        // builds so a mixed-command transition cannot drop the correction in
        // one tick. Reproject into the same annulus after raising Z.
        if (contactClearanceEnabled && std::hypot(cmd.vx_mps, cmd.vy_mps) > 1e-9 &&
            walking && !used_stance_kinematics &&
            measured_pose_valid && have_support_foot_world_z_[leg] &&
            trace_swing_tau_raw >= 0.0 && trace_swing_tau_raw < 1.0 &&
            swing_lift_m > 0.0) {
            const auto smooth01 = [](const double u) {
                const double t = std::clamp(u, 0.0, 1.0);
                return t * t * (3.0 - 2.0 * t);
            };
            const double yaw_weight =
                1.0 - smooth01(std::abs(cmd.yaw_rate_radps) / 0.20);
            const double alpha = yaw_weight
                * smooth01(trace_swing_tau_raw / 0.20)
                * smooth01((1.0 - trace_swing_tau_raw) / 0.20);
            const double world_z = contact_geometry_height_m +
                                   (measured_rotation * target).z;
            const double desired_world_z = support_foot_world_z_[leg] + swing_lift_m;
            const double deficit = std::max(0.0, desired_world_z - world_z);
            if (deficit > 0.0 && alpha > 0.0) {
                const Vec3 before_correction = target;
                target.z += alpha * deficit / measured_rotation.m[2][2];
                target = foot_reachability::clampFootPositionBody(
                    geometry_.legGeometry[leg], target, kFootReachInsetM);
                foot_reachability::clipVelocityForReachClamp(
                    before_correction, target, &target_vel);
                trace_contact_screen_delta_z_m = target.z - before_correction.z;
            }
        }

        if (const auto& execution = swing_execution_[static_cast<std::size_t>(leg)];
            assess_swing && !used_stance_kinematics && execution.plan) {
            const double elapsed_s = (intent.timestamp_us.value - execution.start_us) * 1e-6 + command_dt_s;
            LegFK fk;
            const auto& geo = geometry_.legGeometry[leg];
            target = fk.footInBodyFrame(execution.plan->sample(elapsed_s), geo).pos_body_m;
            const Vec3 next = fk.footInBodyFrame(
                execution.plan->sample(elapsed_s + command_dt_s), geo).pos_body_m;
            target_vel = (next - target) * (1.0 / command_dt_s);
        }

        if (ascent.leg == leg && measured_pose_valid && have_support_foot_world_z_[leg] &&
            safety.leg_enabled[leg]) {
            const auto& geo = geometry_.legGeometry[leg];
            const double ground = support_foot_world_z_[leg] - contact_geometry_height_m;
            const Vec3 up = measured_rotation.transpose() * Vec3{0.0, 0.0, 1.0};
            const double target_height = (measured_rotation * target).z;
            constexpr double kPreparationLeadS = 0.040;
            constexpr double kMinPreloadM = 0.008;
            constexpr double kRetainedDepthM = 0.003;
            constexpr double kPreloadRampUs = 30'000.0;
            constexpr double kMaxStartPhase = 0.10;
            constexpr double kTargetClearanceM = 0.026;
            constexpr double kLiftRisePhase = 0.27;
            constexpr double kFadeStartPhase = 0.38;
            constexpr double kFadeSpan = 0.34;
            constexpr double kFadeEndPhase = 0.72;
            double lift = 0.0;
            if (trace_planned_stance && used_stance_kinematics && !ascent.released &&
                gait.support_liftoff_safe_to_lift[leg] && est.foot_contacts[leg] && ascent.shared_landing) {
                const double lead_s = (duty - gait.phase[leg]) * gait.swing_duration_s / swing_span;
                const double depth = ground - target_height;
                if (lead_s > 0.0 && lead_s + command_dt_s <= kPreparationLeadS && depth >= kMinPreloadM) {
                    if (!ascent.applied_us) {
                        ascent.applied_us = exchange_now;
                        if (traceFootholdReach) {
                            std::fprintf(stderr, "[support-ascent-preload] time_us=%llu leg=%d receiver=%d\n",
                                static_cast<unsigned long long>(exchange_now), leg, ascent.receiver);
                        }
                    }
                    lift = std::max(0.0, depth - kRetainedDepthM) *
                        clamp01((exchange_now - ascent.applied_us) / kPreloadRampUs);
                }
            } else if (!trace_planned_stance && !used_stance_kinematics) {
                const double u = trace_swing_tau_raw;
                if (!ascent.released && u >= 0.0 && u <= kMaxStartPhase && gait.support_liftoff_safe_to_lift[leg] &&
                    est.foot_contacts[leg]) {
                    ascent.released = true;
                    ascent.applied_us = exchange_now;
                    recovering_late_receiver_ = recovering_late_receiver_ || ascent.starts_late_receiver_recovery;
                    if (traceFootholdReach) {
                        std::fprintf(stderr, "[support-ascent-release] time_us=%llu leg=%d receiver=%d\n",
                            static_cast<unsigned long long>(exchange_now), leg, ascent.receiver);
                    }
                }
                if (ascent.released && u >= 0.0 && u <= kFadeEndPhase) {
                    const auto smooth = [](double value) {
                        const double t = clamp01(value);
                        return t * t * (3.0 - 2.0 * t);
                    };
                    const double fade = 1.0 - smooth((u - kFadeStartPhase) / kFadeSpan);
                    lift = std::max(0.0, ground + kTargetClearanceM * smooth(u / kLiftRisePhase) - target_height) * fade;
                }
            }
            if (lift > 0.0) {
                const auto feasible = foot_reachability::clampFootPositionAlongStroke(
                    geo, &target, target + up * lift, kFootReachInsetM);
                foot_reachability::clipVelocityForReachClamp(target, feasible.pos_body_m, &target_vel);
                target = feasible.pos_body_m;
            }
        }

        // A receiving foot hands one horizontal reference to stance. A contact
        // flag alone cannot distinguish a landing from a foot that kept dragging.
        if (landing_anchor_enabled) {
            const std::size_t index = static_cast<std::size_t>(leg);
            auto& handoff = landing_handoffs_[index];
            const bool contact = est.foot_contacts[index];
            const auto& quality = est.joint_state_quality[index];
            if (!safety.leg_enabled[index] || !quality.position_valid ||
                quality.source != JointStateSource::Simulated ||
                (handoff.stance_seen && !used_stance_kinematics && !contact)) {
                handoff = {};
            } else {
                const auto& geo = geometry_.legGeometry[index];
                const Vec3 measured = LegFK{}.footInBodyFrame(est.leg_states[index], geo).pos_body_m.raw();
                const double floor_gap = contact_geometry_height_m + (measured_rotation * measured).z -
                    support_foot_world_z_[index];
                if (!used_stance_kinematics && !contact && !handoff.active) {
                    handoff.airborne_s += dt_s;
                    if (have_support_foot_world_z_[index] && std::isfinite(floor_gap)) {
                        handoff.flight_clearance_m = std::max(handoff.flight_clearance_m, floor_gap);
                    }
                }
                const Vec3 coxa = geo.bodyCoxaOffset;
                const auto& servo = geo.servoDynamics[COXA];
                const double rate_limit = std::min(servo.positive_direction.vmax_radps,
                                                   servo.negative_direction.vmax_radps);
                const double time_constant = 1.0 / hexapod_dynamics::kServoOmegaN;
                const double band = std::hypot(measured.x - coxa.x, measured.y - coxa.y) *
                    rate_limit * time_constant;
                const double error = std::hypot(target.x - measured.x, target.y - measured.y);
                constexpr double kFlightClearanceM = 0.001;
                const bool descending = !used_stance_kinematics && trace_swing_tau_raw >= 0.65;
                if (!handoff.active && contact && (descending || first_stance_target) &&
                    handoff.airborne_s >= time_constant && handoff.flight_clearance_m >= kFlightClearanceM &&
                    std::isfinite(error) && band > 0.0 && error > 2.0 * band) {
                    handoff.active = true;
                    handoff.anchor_world = measured_origin + measured_rotation * measured;
                    if (traceFootholdReach) {
                        std::fprintf(stderr,
                            "[landing-handoff] arm time_us=%llu leg=%d contact=1 error_mm=%.3f gap_mm=%.3f peak_gap_mm=%.3f\n",
                            static_cast<unsigned long long>(intent.timestamp_us.value), leg,
                            1000.0 * error, 1000.0 * floor_gap, 1000.0 * handoff.flight_clearance_m);
                    }
                }
                const bool planned_plant = used_stance_kinematics && trace_planned_stance;
                const bool transfer_allowed = shared_landing_enabled && planned_plant;
                if (!transfer_allowed) {
                    handoff.transfer_active = false;
                }
                std::optional<Vec3> transfer_seed;
                if (transfer_allowed && handoff.active && !handoff.stance_seen && contact &&
                    have_last_emitted_target_[index]) {
                    const Vec3 issued = LegFK{}.footInBodyFrame(issued_targets->leg_states[index], geo).pos_body_m;
                    const Vec3 requested_world = measured_rotation * (target - issued);
                    const Vec3 landing_world = measured_rotation * (measured - issued);
                    constexpr double kMaxVerticalChangeM = 0.010;
                    // Preserve the ordinary vertical response when stance is
                    // asking for a large change. Select swings whose new stance
                    // target would move the command away from the landed foot.
                    if (std::abs(requested_world.z) <= kMaxVerticalChangeM &&
                        requested_world.x * landing_world.x + requested_world.y * landing_world.y < 0.0) {
                        transfer_seed = issued;
                    }
                }
                if (handoff.active && !handoff.stance_seen) {
                    const auto anchored = body_controller_detail::horizontalTargetForWorldAnchor(
                        measured_rotation, measured_origin, handoff.anchor_world, target);
                    if (anchored) {
                        const auto reachable = foot_reachability::clampFootPositionAlongStroke(
                            geo, &target, *anchored, kFootReachInsetM);
                        if (std::abs(reachable.pos_body_m.z - target.z) <= 1e-9) {
                            target.x = reachable.pos_body_m.x;
                            target.y = reachable.pos_body_m.y;
                            const BodyVelocityCommand measured_motion{
                                kinematic_est.body_twist_state.body_trans_mps.raw(),
                                kinematic_est.body_twist_state.twist_vel_radps.raw()};
                            const Vec3 velocity = supportFootVelocityAt(target, measured_motion);
                            target_vel.x = velocity.x;
                            target_vel.y = velocity.y;
                        }
                    }
                    if (used_stance_kinematics && trace_planned_stance) {
                        const Vec3 untilted =
                            body_controller_detail::untiltStanceAboutCoxa(body_rotation, coxa, target);
                        latched_stance_pos_[index].x = untilted.x;
                        latched_stance_pos_[index].y = untilted.y;
                        if (first_stance_target) {
                            latched_plant_pos_[index].x = untilted.x;
                            latched_plant_pos_[index].y = untilted.y;
                        }
                        handoff.stance_seen = true;
                    }
                } else if (!handoff.active && trace_planned_stance) {
                    handoff = {};
                }

                bool seed_stance = false;
                if (transfer_seed) {
                    const Vec3 previous = last_emitted_target_[index];
                    const double stance_jump_m = vecNorm(target - previous);
                    const double transfer_jump_m = vecNorm(*transfer_seed - previous);
                    // An already smooth landing can have substantial joint
                    // lag. Require the issued seed to improve the Cartesian
                    // boundary too, after the usual anchor and reach checks.
                    const auto previous_goal = LegIK::solveReachableFoot(FootTarget{previous}, geo);
                    const auto& issued = issued_targets->leg_states[index];
                    const double rate_scale = walkSlewNoLoadFraction();
                    const auto outstanding_s = previous_goal
                        ? swingJointTravelTime(issued, *previous_goal, geo, rate_scale) : std::nullopt;
                    const auto landing_travel_s = swingJointTravelTime(
                        issued, est.leg_states[index], geo, rate_scale);
                    const auto stance_goal = LegIK::solveReachableFoot(FootTarget{target}, geo);
                    const auto stance_travel_s = stance_goal
                        ? swingJointTravelTime(issued, *stance_goal, geo, rate_scale) : std::nullopt;
                    // Carry the issued seed when the ordinary stance needs more
                    // than the settling window and the landing correction fits.
                    // Smoothstep's peak slope is 1.5 times its mean slope.
                    if (stance_jump_m > 0.0 && transfer_jump_m <= 0.5 * stance_jump_m &&
                        outstanding_s && *outstanding_s <= command_dt_s &&
                        landing_travel_s && 1.5 * *landing_travel_s <= kLandingSettleTimeS &&
                        stance_travel_s && *stance_travel_s > kLandingSettleTimeS) {
                        handoff.transfer_active = true;
                        handoff.transfer_elapsed_s = 0.0;
                        handoff.landing_delta_world = measured_rotation * (measured - *transfer_seed);
                        handoff.landing_delta_world.z = 0.0;
                        handoff.transfer_height_delta_m = transfer_seed->z - target.z;
                        handoff.settling_s = 0.0;
                        target = *transfer_seed;
                        target_vel = {};
                        seed_stance = true;
                        if (traceFootholdReach) {
                            std::fprintf(stderr, "[shared-landing] time_us=%llu leg=%d jump_mm=%.3f seed_mm=%.3f\n",
                                static_cast<unsigned long long>(exchange_now), leg,
                                1e3 * stance_jump_m, 1e3 * transfer_jump_m);
                        }
                    }
                }
                if (handoff.transfer_active) {
                    if (!seed_stance) {
                        const auto smooth = [](double u) { return u*u*(3.0-2.0*u); };
                        const double before = smooth(handoff.transfer_elapsed_s / kLandingSettleTimeS);
                        handoff.transfer_elapsed_s = std::min(
                            kLandingSettleTimeS, handoff.transfer_elapsed_s + dt_s);
                        const double after = smooth(handoff.transfer_elapsed_s / kLandingSettleTimeS);
                        Vec3 goal = target;
                        goal.z += handoff.transfer_height_delta_m * (1.0 - after);
                        const Vec3 shift_world = handoff.landing_delta_world * (after - before);
                        const Vec3 current_world = measured_origin + measured_rotation * goal;
                        if (const auto horizontal = body_controller_detail::horizontalTargetForWorldAnchor(
                                measured_rotation, measured_origin, current_world + shift_world, goal)) {
                            goal = *horizontal;
                        }
                        const Vec3 issued = LegFK{}.footInBodyFrame(
                            issued_targets->leg_states[index], geo).pos_body_m;
                        target = foot_reachability::clampFootPositionAlongStroke(
                            geo, &issued, goal, kFootReachInsetM).pos_body_m;
                        target_vel = (target - issued) * (1.0 / command_dt_s);
                    }
                    const Vec3 untilted = body_controller_detail::untiltStanceAboutCoxa(
                        body_rotation, coxa, target);
                    latched_stance_pos_[index].x = untilted.x;
                    latched_stance_pos_[index].y = untilted.y;
                    if (seed_stance) {
                        latched_plant_pos_[index].x = untilted.x;
                        latched_plant_pos_[index].y = untilted.y;
                    }
                    handoff.transfer_active = handoff.transfer_elapsed_s < kLandingSettleTimeS;
                }
            }
        }

        // Part of the rejected `HEXAPOD_SWING_PLAN_COMMIT` screen, default off.
        // Even with the swing plan committed, the contact-reactive tau advance and
        // the stance/swing branch switch step this target 65-107 mm inside one 5 ms
        // sample when a swinging foot touches down early. Bounding the emitted step
        // to the leg's Cartesian actuator envelope removes those steps entirely and
        // still regressed every screen; see leftover §3.15.
        const std::size_t emit_index = static_cast<std::size_t>(leg);
        if (intent.requested_mode == RobotMode::WALK && swingPlanCommitEnabled()
            && have_last_emitted_target_[emit_index] && dt_s > 0.0) {
            const Vec3 step = target - last_emitted_target_[emit_index];
            const double step_mag = vecNorm(step);
            const Vec3 coxa = geometry_.legGeometry[leg].bodyCoxaOffset;
            const double radius = std::max(vecNorm(target - coxa), kMinFootLeverArmM);
            const double envelope_mps =
                kFootEnvelopeNoLoadFraction * hexapod_dynamics::kServoNoLoadSpeedRadPerSec * radius;
            const double allowed =
                std::max(kPlannerSpeedMargin * vecNorm(target_vel), envelope_mps) * dt_s;
            if (step_mag > allowed && step_mag > 1e-12) {
                const double scale = allowed / step_mag;
                target = last_emitted_target_[emit_index] + step * scale;
                target_vel = target_vel * scale;
            }
        }
        if (preview_supported_stance && swing_span > 0.0) {
            auto& preview = stance_exit_previews_[emit_index];
            const double lead_s = (duty - gait.phase[leg]) * gait.swing_duration_s / swing_span;
            // Forecast once within two servo time constants of scheduled liftoff.
            // Use the resolved stance target and hold its current height and lean.
            if (!preview && lead_s > 0.0 && lead_s <= 2.0 / hexapod_dynamics::kServoOmegaN) {
                const auto& geo = geometry_.legGeometry[emit_index];
                const Vec3 coxa = geo.bodyCoxaOffset;
                const Vec3 untilted = body_controller_detail::untiltStanceAboutCoxa(body_rotation, coxa, target);
                Vec3 exit = TwistField::worldFixedContactBodyPointPlanar(body_mot, untilted, lead_s);
                clampPlanarStrokeFromPlant(latched_plant_pos_[emit_index], latched_stroke_l_m_[emit_index], exit);
                exit = body_controller_detail::tiltStanceAboutCoxa(body_rotation, coxa, exit);
                exit = foot_reachability::clampPlantedFootPosition(geo, &target, exit, kFootReachInsetM).pos_body_m;
                if (auto requested = LegIK::solveReachableFoot(FootTarget{exit}, geo)) {
                    const auto& issued = issued_targets->leg_states[emit_index];
                    const double rate_scale = walkSlewNoLoadFraction();
                    if (const auto travel_s = swingJointTravelTime(issued, *requested, geo, rate_scale)) {
                        const double fraction = *travel_s > lead_s ? lead_s / *travel_s : 1.0;
                        for (int joint = 0; joint < kJointsPerLeg; ++joint) {
                            auto& q = requested->joint_state[joint].pos_rad.value;
                            q = std::lerp(issued.joint_state[joint].pos_rad.value, q, fraction);
                        }
                        const auto sw = swingInputs(nominal[leg] - planar_body_offset, f_hz, 0.0);
                        const auto plan = resolveSwingPlan(kinematic_est, swing_motion, sw);
                        const auto lift = LegIK::solveReachableFoot(
                            FootTarget{swingWaypoint(plan, geo, 0.5, 0.0, sw.anchor.z)}, geo);
                        const auto landing = LegIK::solveReachableFoot(
                            FootTarget{swingWaypoint(plan, geo, 1.0, 0.0, sw.anchor.z)}, geo);
                        std::optional<double> minimum_s;
                        std::optional<double> trapezoid_slot_s;
                        if (lift && landing) {
                            trapezoid_slot_s = minimumSwingSlot(
                                *requested, *lift, *landing, geo, command_dt_s, rate_scale,
                                SwingJointProfile::TrapezoidalVelocity);
                            const auto up_s = swingJointTravelTime(*requested, *lift, geo, rate_scale);
                            const auto down_s = swingJointTravelTime(*lift, *landing, geo, rate_scale);
                            if (up_s && down_s) minimum_s = *up_s + *down_s;
                        }
                        preview = StanceExitPreview{issued, *requested, intent.timestamp_us.value, lead_s,
                                                    gait.swing_duration_s, minimum_s, trapezoid_slot_s};
                    }
                }
            }
        }
        if (tripod_handoff_started_us_ != 0) {
            auto& landing = tripod_touchdown_anchors_[emit_index];
            const auto& quality = est.joint_state_quality[emit_index];
            const bool contact = est.foot_contacts[emit_index];
            if (!safety.leg_enabled[emit_index] || !quality.position_valid ||
                quality.source != JointStateSource::Simulated || !have_support_foot_world_z_[emit_index]) {
                landing = {};
            } else {
                constexpr double kLateSwingPhase = 0.65;
                const auto& geo = geometry_.legGeometry[emit_index];
                const Vec3 origin{measured_origin.x, measured_origin.y, contact_geometry_height_m};
                if (!trace_planned_stance && !used_stance_kinematics && !contact) {
                    landing.observed_flight = true;
                }
                // Scheduled stance can begin before a returning foot reaches the ground.
                // The actual touchdown still needs the same measured XY handoff.
                const bool after_schedule = nativeWaveReleaseClockEnabled() &&
                    trace_planned_stance && used_stance_kinematics && gait.phase[leg] <= duty * 0.20;
                const bool late_flight = !trace_planned_stance && !used_stance_kinematics &&
                    trace_swing_tau_raw >= kLateSwingPhase;
                if (tripod_anchor_capture && landing.contact_us == 0 && landing.observed_flight &&
                    contact && (late_flight || after_schedule)) {
                    // An early-stance anchor is a touchdown decision. A rejected
                    // correction should not be recaptured as the tracking error shrinks.
                    if (after_schedule) {
                        landing.observed_flight = false;
                    }
                    const Vec3 measured = LegFK{}.footInBodyFrame(est.leg_states[emit_index], geo).pos_body_m;
                    const Vec3 world = origin + measured_rotation * measured;
                    const Vec3 error = measured_rotation * (target - measured);
                    const Vec3 coxa = geo.bodyCoxaOffset;
                    const auto& rate = geo.servoDynamics[COXA];
                    const double rate_radps = std::min(rate.positive_direction.vmax_radps,
                                                       rate.negative_direction.vmax_radps);
                    const double tracking_band_m = std::hypot(measured.x - coxa.x, measured.y - coxa.y) *
                        rate_radps * (2.0 / hexapod_dynamics::kServoOmegaN);
                    const double planar_error_m = std::hypot(error.x, error.y);
                    // Bound the correction added after stance already owns the target.
                    constexpr double kMaxEarlyStanceAnchorErrorM = 0.060;
                    if (std::isfinite(world.x) && std::isfinite(world.y) &&
                        tracking_band_m > 0.0 &&
                        planar_error_m > (after_schedule ? 0.75 : 1.0) * tracking_band_m &&
                        (!after_schedule || planar_error_m <= kMaxEarlyStanceAnchorErrorM)) {
                        landing.anchor_world = world;
                        landing.contact_us = touchdown_clock_us;
                        if (traceFootholdReach) {
                            std::fprintf(stderr, "[tripod-touchdown-anchor] time_us=%llu leg=%d error_mm=%.3f\n",
                                static_cast<unsigned long long>(touchdown_clock_us), leg, planar_error_m * 1000.0);
                        }
                    }
                }
                // A confirmed touchdown ends the horizontal swing. Preserve
                // the planned vertical target and the existing reach limits.
                if (landing.contact_us != 0 && touchdown_clock_us - landing.contact_us < kTripodAnchorHoldUs) {
                    const auto anchored = body_controller_detail::horizontalTargetForWorldAnchor(
                        measured_rotation, origin, landing.anchor_world, target);
                    if (anchored) {
                        const auto feasible = foot_reachability::clampFootPositionAlongStroke(
                            geo, &target, *anchored, kFootReachInsetM);
                        foot_reachability::clipVelocityForReachClamp(target, feasible.pos_body_m, &target_vel);
                        target = feasible.pos_body_m;
                    }
                }
            }
        }
        if (inherited_wave_swing_leg_ == leg) {
            constexpr double kLiftPhaseBeforeDescentLimit = 0.36;
            if (trace_planned_stance || !safety.leg_enabled[emit_index]) {
                inherited_wave_swing_leg_ = -1;
                inherited_wave_descent_us_ = 0;
            } else if (assess_swing && !used_stance_kinematics && have_support_foot_world_z_[emit_index] &&
                       trace_swing_tau_raw >= kLiftPhaseBeforeDescentLimit && !est.foot_contacts[emit_index]) {
                constexpr double kInheritedSwingApexM = 0.026;
                const auto& geo = geometry_.legGeometry[emit_index];
                const Vec3 up = measured_rotation.transpose() * Vec3{0, 0, 1};
                const double limit_m = support_foot_world_z_[emit_index] + kInheritedSwingApexM;
                const double excess_m = contact_geometry_height_m + (measured_rotation * target).z - limit_m;
                if (excess_m > 0.0) {
                    if (inherited_wave_descent_us_ == 0) {
                        inherited_wave_descent_us_ = exchange_now;
                        if (traceFootholdReach) {
                            std::fprintf(stderr, "[wave-inherited-swing] time_us=%llu leg=%d phase=%.3f excess_mm=%.3f\n",
                                static_cast<unsigned long long>(exchange_now), leg, trace_swing_tau_raw,
                                excess_m * 1000.0);
                        }
                    }
                    constexpr double kDescentRampUs = 25'000.0;
                    const double blend = std::clamp(
                        (exchange_now - inherited_wave_descent_us_) / kDescentRampUs, 0.0, 1.0);
                    const Vec3 goal = target - up * (excess_m * blend);
                    const auto feasible = foot_reachability::clampFootPositionAlongStroke(
                        geo, &target, goal, kFootReachInsetM);
                    foot_reachability::clipVelocityForReachClamp(target, feasible.pos_body_m, &target_vel);
                    target = feasible.pos_body_m;
                }
            }
        }
        if (tripod_exchange && walking && native_bundle && intent.gait==GaitType::TRIPOD &&
            measured_pose_valid && safety.leg_enabled[leg] && have_support_foot_world_z_[leg] &&
            est.joint_state_quality[leg].position_valid &&
            est.joint_state_quality[leg].source==JointStateSource::Simulated) {
            const auto& geo = geometry_.legGeometry[leg];
            const Vec3 origin{measured_origin.x,measured_origin.y,contact_geometry_height_m};
            const auto project = [&](const Vec3& goal) {
                const auto feasible = foot_reachability::clampFootPositionAlongStroke(
                    geo, &target, goal, kFootReachInsetM);
                foot_reachability::clipVelocityForReachClamp(goal, feasible.pos_body_m, &target_vel);
                target = feasible.pos_body_m;
            };
            auto& anchor = tripod_support_anchor_;
            if (anchor.generation != tripod_exchange->anchor_generation) {
                anchor = {};
                anchor.generation = tripod_exchange->anchor_generation;
            }
            if (leg==tripod_exchange->anchor_leg && exchange_now<tripod_exchange->anchor_until_us &&
                trace_planned_stance && used_stance_kinematics) {
                if (!anchor.contact_us && est.foot_contacts[leg]) {
                    const Vec3 measured = LegFK{}.footInBodyFrame(est.leg_states[leg],geo).pos_body_m;
                    anchor.contact_us = exchange_now;
                    anchor.world = origin + measured_rotation*measured;
                }
                if (anchor.contact_us && exchange_now-anchor.contact_us<=375'000) {
                    constexpr double kAnchorPlanarLimitM = .008;
                    constexpr double kAnchorDepthM = .003;
                    const double blend = clamp01((exchange_now-anchor.contact_us+5'000.0)/35'000.0) *
                        clamp01((tripod_exchange->anchor_until_us-exchange_now)/40'000.0);
                    Vec3 correction = anchor.world - (origin+measured_rotation*target);
                    const double scale = std::min(1.0,kAnchorPlanarLimitM/
                        std::max(std::hypot(correction.x,correction.y),1e-9));
                    correction.x *= scale;
                    correction.y *= scale;
                    correction.z = std::min(0.0,correction.z-kAnchorDepthM);
                    project(target+measured_rotation.transpose()*(correction*blend));
                }
            }

            const auto& timed = tripod_exchange->returns[leg];
            const bool follow_return = timed.start_us && exchange_now>=timed.start_us &&
                !trace_planned_stance && !used_stance_kinematics;
            auto& height = tripod_return_heights_[leg];
            if (issued_targets && (tripod_exchange->preview_requested[leg] ||
                                   (follow_return && exchange_now==timed.start_us))) {
                const auto sw = swingInputs(nominal[leg]-planar_body_offset,f_hz,0.0);
                const auto plan = resolveSwingPlan(kinematic_est,swing_motion,sw);
                const Vec3 apex = swingWaypoint(plan,geo,.5,0.0,sw.anchor.z);
                const Vec3 up = measured_rotation.transpose()*Vec3{0,0,1};
                if (tripod_exchange->preview_requested[leg] && up.z>.5) {
                    tripod_travel_previews_[leg] = {exchange_now, apex,
                        swingWaypoint(plan,geo,1.0,0.0,sw.anchor.z), walkSlewNoLoadFraction()};
                }
                if (follow_return && exchange_now==timed.start_us) {
                    const Vec3 issued = LegFK{}.footInBodyFrame(issued_targets->leg_states[leg],geo).pos_body_m;
                    const double ground = support_foot_world_z_[leg];
                    height = {timed.start_us,origin.z+(measured_rotation*issued).z,ground,
                        std::max(ground+gait.swing_height_m,origin.z+(measured_rotation*apex).z)};
                }
            }
            if (follow_return && height.start_us==timed.start_us) {
                const double phase = timed.phase;
                const auto smooth = [](double u) {
                    u = clamp01(u);
                    return u*u*(3.0-2.0*u);
                };
                const double z = phase<=.5
                    ? std::lerp(height.initial_z,height.apex_z,smooth(phase*2.0))
                    : std::lerp(height.apex_z,height.ground_z,smooth(phase*2.0-1.0));
                const Vec3 up = measured_rotation.transpose()*Vec3{0,0,1};
                project(target+up*(z-(origin.z+(measured_rotation*target).z)));
            }
        }
        auto& entry = issued_swing_entries_[emit_index];
        auto& flight = flight_touchdowns_[emit_index];
        if (!flight_gate_eligible) flight.reset();
        const auto& quality = est.joint_state_quality[emit_index];
        const bool ordinary_tripod_swing = issuedTripodStartAtUs && walking && native_bundle &&
            !gait_clock_reversed && intent.gait == GaitType::TRIPOD && issued_targets &&
            safety.leg_enabled[emit_index] && quality.position_valid &&
            quality.source == JointStateSource::Simulated && !trace_planned_stance &&
            !used_stance_kinematics && trace_release_tau == 0.0 &&
            trace_swing_tau_raw >= 0.0 && trace_swing_tau_raw < .5 &&
            (!tripod_exchange || !tripod_exchange->returns[emit_index].start_us);
        if (!ordinary_tripod_swing) {
            entry.reset();
        } else {
            const auto& geo = geometry_.legGeometry[emit_index];
            const bool requested_entry = issuedTripodStartAtUs == 1 || issuedTripodStartAtUs == exchange_now;
            bool first_tick = false;
            if (requested_entry && ordinary_stance_release && gait.support_liftoff_safe_to_lift[emit_index] &&
                (.5 - trace_swing_tau_raw) * gait.swing_duration_s > 2.0 * command_dt_s) {
                const Vec3 prior = LegFK{}.footInBodyFrame(issued_targets->leg_states[emit_index], geo).pos_body_m;
                if (std::isfinite(prior.x) && std::isfinite(prior.y) && std::isfinite(prior.z)) {
                    const Vec3 offset = prior - target;
                    const Vec3 lift_offset = issuedTripodLiftFirst && measured_pose_valid
                        ? body_controller_detail::issuedSwingLiftOffset(
                            offset, measured_rotation.transpose() * Vec3{0, 0, 1})
                        : Vec3{};
                    entry = IssuedSwingEntry{offset, lift_offset, trace_swing_tau_raw, trace_swing_tau_raw};
                    if (flight_gate_eligible) flight.emplace();
                    target = prior;
                    first_tick = true;
                    if (traceFootholdReach) {
                        std::fprintf(stderr, "[tripod-issued-start] time_us=%llu leg=%d offset_mm=%.3f\n",
                            static_cast<unsigned long long>(intent.timestamp_us.value), leg,
                            1000.0 * vecNorm(entry->offset));
                    }
                }
            }
            if (entry && !first_tick) {
                const bool advancing = trace_swing_tau_raw >= entry->phase;
                entry->phase = std::max(entry->phase, trace_swing_tau_raw);
                const double span = .5 - entry->release_phase;
                const double progress = (entry->phase - entry->release_phase) / span;
                const Vec3 corrected = target + body_controller_detail::issuedSwingEntryCorrection(
                    entry->offset, entry->lift_offset, progress);
                const auto projected = foot_reachability::clampFootPositionAlongStroke(
                    geo, &target, corrected, kFootReachInsetM);
                if (advancing && gait.swing_duration_s > 0.0) {
                    const Vec3 correction_slope = (entry->offset - entry->lift_offset) *
                        body_controller_detail::issuedSwingEntrySlope(progress) + entry->lift_offset *
                        (2.0 * body_controller_detail::issuedSwingEntrySlope(2.0 * progress));
                    target_vel = target_vel + correction_slope * (1.0 / (span * gait.swing_duration_s));
                }
                foot_reachability::clipVelocityForReachClamp(corrected, projected.pos_body_m, &target_vel);
                target = projected.pos_body_m;
            }
        }
        if (tripod_exchange && tripod_exchange->recent_group_landing[emit_index] &&
            !tripod_exchange->returns[emit_index].start_us &&
            !used_stance_kinematics && trace_swing_tau_raw >= 0.0 && trace_swing_tau_raw < .5 &&
            gait.support_liftoff_safe_to_lift[emit_index] && measured_pose_valid && issued_targets &&
            est.foot_contacts[emit_index] && est.has_foot_normal_impulse &&
            est.foot_normal_impulse_ns[emit_index] > kWaveSwingReleaseLoadN * dt_s) {
            const auto& geo = geometry_.legGeometry[emit_index];
            const Vec3 prior = LegFK{}.footInBodyFrame(issued_targets->leg_states[emit_index], geo).pos_body_m;
            const Vec3 up = measured_rotation.transpose() * Vec3{0, 0, 1};
            const Vec3 change = target - prior;
            const double rise = change.x * up.x + change.y * up.y + change.z * up.z;
            if (rise > 0.0) {
                target = foot_reachability::clampPlantedFootPosition(
                    geo, &prior, prior + up * rise, kFootReachInsetM).pos_body_m;
                target_vel = (target - prior) * (1.0 / command_dt_s);
                if (traceFootholdReach && ordinary_stance_release) std::fprintf(stderr,
                    "[tripod-group-lift-first] time_us=%llu leg=%zu\n",
                    static_cast<unsigned long long>(exchange_now), emit_index);
            }
        }
        if (traceTripodTravel && walking && native_bundle && intent.gait == GaitType::TRIPOD &&
            trace_planned_stance && used_stance_kinematics && issued_targets &&
            safety.leg_enabled[emit_index] && est.joint_state_quality[emit_index].position_valid &&
            est.joint_state_quality[emit_index].source == JointStateSource::Simulated) {
            const double lead_s = (duty - gait.phase[emit_index]) * gait.swing_duration_s / (1.0 - duty);
            if (lead_s >= 0.0 && lead_s <= .175) {
                const auto& geo = geometry_.legGeometry[emit_index];
                const auto sw = swingInputs(nominal[emit_index] - planar_body_offset, f_hz, 0.0);
                const auto plan = resolveSwingPlan(kinematic_est, swing_motion, sw);
                const auto apex = LegIK::solveReachableFoot(
                    FootTarget{swingWaypoint(plan, geo, .5, 0.0, sw.anchor.z)}, geo);
                const auto landing = LegIK::solveReachableFoot(
                    FootTarget{swingWaypoint(plan, geo, 1.0, 0.0, sw.anchor.z)}, geo);
                if (apex && landing) {
                    const auto& issued = issued_targets->leg_states[emit_index];
                    const double scale = walkSlewNoLoadFraction();
                    const auto rise = swingJointTravelTime(issued, *apex, geo, scale);
                    const auto fall = swingJointTravelTime(*apex, *landing, geo, scale);
                    const auto slot = minimumSwingSlot(issued, *apex, *landing, geo,
                        command_dt_s, scale, SwingJointProfile::TrapezoidalVelocity);
                    if (rise && fall && slot) {
                        constexpr int kTravelSegments = 20;
                        std::optional<double> sampled_floor = 0.0;
                        LegState previous = issued;
                        const Vec3 takeoff = swingWaypoint(plan, geo, 0.0, 0.0, sw.anchor.z);
                        const Vec3 offset = LegFK{}.footInBodyFrame(issued, geo).pos_body_m - takeoff;
                        const Vec3 lift_offset = issuedTripodLiftFirst && measured_pose_valid
                            ? body_controller_detail::issuedSwingLiftOffset(
                                offset, measured_rotation.transpose() * Vec3{0, 0, 1})
                            : Vec3{};
                        const bool forecast_entry = issuedTripodStartAtUs == 1 ||
                            (issuedTripodStartAtUs >= exchange_now && issuedTripodStartAtUs - exchange_now <= 175'000);
                        for (int index = 0; index <= kTravelSegments; ++index) {
                            const double phase = static_cast<double>(index) / kTravelSegments;
                            Vec3 waypoint = swingWaypoint(plan, geo, phase, 0.0, sw.anchor.z);
                            if (forecast_entry && phase < .5) {
                                const Vec3 corrected = waypoint + body_controller_detail::issuedSwingEntryCorrection(
                                    offset, lift_offset, 2.0 * phase);
                                waypoint = index == 0 ? takeoff + offset
                                    : foot_reachability::clampFootPositionAlongStroke(
                                        geo, &waypoint, corrected, kFootReachInsetM).pos_body_m;
                            }
                            const auto joints = LegIK::solveReachableFoot(FootTarget{waypoint}, geo);
                            const auto step = joints ? swingJointTravelTime(previous, *joints, geo, scale)
                                                     : std::nullopt;
                            if (!step) {
                                sampled_floor.reset();
                                break;
                            }
                            *sampled_floor += *step;
                            previous = *joints;
                        }
                        std::ostringstream line;
                        line << std::setprecision(12)
                             << "{\"kind\":\"tripod_travel_preview\",\"schema_version\":1"
                             << ",\"time_us\":" << intent.timestamp_us.value
                             << ",\"sample_id\":" << est.sample_id << ",\"leg\":" << leg
                             << ",\"lead_s\":" << lead_s << ",\"swing_s\":" << gait.swing_duration_s
                             << ",\"waypoint_floor_s\":" << *rise + *fall << ",\"slot_s\":" << *slot
                             << ",\"sampled_floor_s\":";
                        if (sampled_floor) line << *sampled_floor;
                        else line << "null";
                        const auto append_rates = [&](bool positive) {
                            line << '[';
                            for (int joint = 0; joint < kJointsPerLeg; ++joint) {
                                const auto& dynamics = geo.servoDynamics[joint];
                                line << (joint > 0 ? "," : "") << scale * (positive
                                    ? dynamics.positive_direction.vmax_radps : dynamics.negative_direction.vmax_radps);
                            }
                            line << ']';
                        };
                        line << ",\"positive_radps\":";
                        append_rates(true);
                        line << ",\"negative_radps\":";
                        append_rates(false);
                        line << "}\n";
                        std::fputs(line.str().c_str(), stderr);
                    }
                }
            }
        }
        if (observed_wave_load && used_stance_kinematics && have_support_foot_world_z_[leg] &&
            (wave_transfer_receivers_[leg] || unload_wave_donor)) {
            // Use the last physically observed ground for the receiving foot.
            // Once the other feet can support the body, ease the donor's
            // commanded preload back to ground height using the same bound.
            const auto& geo = geometry_.legGeometry[leg];
            const Vec3 up = measured_rotation.transpose() * Vec3{0, 0, 1};
            const double ground_gap = contact_geometry_height_m + (measured_rotation * target).z -
                support_foot_world_z_[leg];
            const double limit = contact_foot_response::kMaxTouchdownExtensionM;
            bool used_measured_unload = false;
            if (unload_wave_donor && prepared_receivers_certified && raw_wave_contact && issued_targets &&
                (raw_sim_sample->foot_plane_clearance_valid_mask & (1u << leg))) {
                // Unload from the actual issued command. A servo under
                // load can already be commanded above the ground while
                // its physical toe is still compressed against it.
                constexpr double kGroundBandM = .002;
                const double gap = raw_sim_sample->foot_plane_clearance_m[leg];
                if (std::isfinite(gap) && std::abs(gap) <= kGroundBandM) {
                    const auto& issued = issued_targets->leg_states[leg];
                    const Vec3 prior = LegFK{}.footInBodyFrame(issued, geo).pos_body_m;
                    const Vec3 correction = up * (.5 * kGroundBandM - gap);
                    for (int halve = 0; halve < 6; ++halve) {
                        const Vec3 candidate = prior + correction * std::ldexp(1.0, -halve);
                        const auto joints = LegIK::solveReachableFoot(FootTarget{candidate}, geo);
                        const auto travel = joints
                            ? swingJointTravelTime(issued, *joints, geo, walkSlewNoLoadFraction()) : std::nullopt;
                        if (travel && *travel <= command_dt_s + 1e-9) {
                            trace_contact_screen_delta_z_m += candidate.z - target.z;
                            target = candidate;
                            target_vel = (target - prior) * (1.0 / command_dt_s);
                            used_measured_unload = true;
                            break;
                        }
                    }
                }
            }
            if (!used_measured_unload) {
                const double correction = unload_wave_donor ? std::clamp(-ground_gap, 0.0, limit)
                    : -std::clamp(ground_gap + exchange_support_depth_m[leg], 0.0, limit);
                const Vec3 corrected = target + up * correction;
                const auto feasible = foot_reachability::clampFootPositionAlongStroke(
                    geo, &target, corrected, kFootReachInsetM);
                if (!feasible.planar_xy_hit) {
                    trace_contact_screen_delta_z_m += feasible.pos_body_m.z - target.z;
                    target = feasible.pos_body_m;
                }
            }
        }
        if (wave_support_shift_enabled && measured_pose_valid && used_stance_kinematics &&
            vecNorm(wave_support_shift_world_) > 0.0) {
            const Vec3 offset = measured_rotation.transpose() * wave_support_shift_world_;
            target = foot_reachability::clampFootPositionAlongStroke(
                geometry_.legGeometry[leg], &target, target - offset, kFootReachInsetM).pos_body_m;
        }
        if (return_traction_blend > 0.0 && trace_planned_stance && used_stance_kinematics &&
            measured_pose_valid && est.has_foot_normal_impulse && dt_s >= .001 && dt_s < .05 &&
            est.foot_contacts[leg] && est.joint_state_quality[leg].position_valid &&
            est.joint_state_quality[leg].source == JointStateSource::Simulated &&
            waveSwingFootLoaded(true, est.foot_normal_impulse_ns[leg] / dt_s, true)) {
            const auto& geo = geometry_.legGeometry[leg];
            const Vec3 measured = LegFK{}.footInBodyFrame(est.leg_states[leg], geo).pos_body_m;
            const Vec3 error_world = measured_rotation * (measured - target);
            const double drive_m = error_world.x * return_traction_direction_world.x +
                error_world.y * return_traction_direction_world.y;
            if (std::isfinite(drive_m) && drive_m > 0.0) {
                const Vec3 adjustment = measured_rotation.transpose() * return_traction_direction_world *
                    (drive_m * return_traction_blend);
                const Vec3 rebalanced = foot_reachability::clampFootPositionAlongStroke(
                    geo, &target, target + adjustment, kFootReachInsetM).pos_body_m;
                const Vec3 stance_delta = body_rotation.transpose() * (rebalanced - target);
                latched_stance_pos_[leg].x += stance_delta.x;
                latched_stance_pos_[leg].y += stance_delta.y;
                target = rebalanced;
                if (traceFootholdReach) {
                    std::fprintf(stderr, "[tripod-return-traction] time_us=%llu leg=%d blend=%.6f drive_m=%.6f\n",
                        static_cast<unsigned long long>(exchange_now), leg, return_traction_blend, drive_m);
                }
            }
        }
        if (track_return_support && trace_planned_stance && used_stance_kinematics &&
            measured_pose_valid && safety.leg_enabled[leg] && have_support_foot_world_z_[leg] &&
            est.joint_state_quality[leg].position_valid &&
            est.joint_state_quality[leg].source == JointStateSource::Simulated &&
            raw_sim_sample->foot_contacts[leg] && std::isfinite(raw_sim_sample->foot_normal_impulse_ns[leg]) &&
            raw_sim_sample->foot_normal_impulse_ns[leg] > 0.0) {
            // A receiving stance can lose its load when the transition's
            // pose or reach projection lifts the commanded toe above ground.
            // Keep the existing stroke and only lower toward observed contact.
            const double gap = contact_geometry_height_m + (measured_rotation * target).z -
                support_foot_world_z_[leg];
            if (std::isfinite(gap) && gap > 0.0) {
                const auto& geo = geometry_.legGeometry[leg];
                const Vec3 up = measured_rotation.transpose() * Vec3{0, 0, 1};
                const double lower = std::min(gap, contact_foot_response::kMaxTouchdownExtensionM);
                const Vec3 corrected = target - up * lower;
                const auto reachable = foot_reachability::clampFootPositionAlongStroke(
                    geo, &target, corrected, kFootReachInsetM);
                foot_reachability::clipVelocityForReachClamp(target, reachable.pos_body_m, &target_vel);
                const double applied = (measured_rotation * (target - reachable.pos_body_m)).z;
                target = reachable.pos_body_m;
                if (traceFootholdReach && applied > 0.0) {
                    std::fprintf(stderr, "[tripod-receiver-support] time_us=%llu leg=%d gap_m=%.6f applied_m=%.6f\n",
                        static_cast<unsigned long long>(exchange_now), leg, gap, applied);
                }
            }
        }
        const bool measured_exchange_live = tripod_exchange &&
            (tripod_exchange->return_owned ||
             (walking && intent.gait == GaitType::TRIPOD));
        if (measured_exchange_live &&
            used_stance_kinematics && issued_targets && tripod_exchange->measured_handoff_feet[leg]) {
            const auto& geo = geometry_.legGeometry[leg];
            const Vec3 prior = LegFK{}.footInBodyFrame(issued_targets->leg_states[leg], geo).pos_body_m;
            const double blend = tripod_exchange->measured_handoff_blend;
            Vec3 handback = prior + (target - prior) * (1.0 - blend);
            if (tripod_exchange->group_owns_stance && measured_pose_valid && have_support_foot_world_z_[leg]) {
                // Blend the stance command without adding preload beyond the landing
                // search bound or commanding a planted foot off its ground reference.
                const double ground = support_foot_world_z_[leg] + measured_origin.z - contact_geometry_height_m;
                const double prior_z = measured_origin.z + (measured_rotation * prior).z;
                const double planned_z = measured_origin.z + (measured_rotation * handback).z;
                const double deepest = std::min(prior_z, ground - contact_foot_response::kMaxTouchdownExtensionM);
                const double highest = std::max(prior_z, ground);
                const Vec3 up = measured_rotation.transpose() * Vec3{0, 0, 1};
                handback = handback + up * (std::clamp(planned_z, deepest, highest) - planned_z);
            }
            const auto reachable = foot_reachability::clampFootPositionAlongStroke(
                geo, &prior, handback, kFootReachInsetM);
            target = reachable.pos_body_m;
            target_vel = (target - prior) * (1.0 / command_dt_s);
            const Vec3 stance = body_controller_detail::untiltStanceAboutCoxa(
                body_rotation, geo.bodyCoxaOffset, target);
            latched_stance_pos_[leg].x = stance.x;
            latched_stance_pos_[leg].y = stance.y;
            if (blend >= 1.0) {
                latched_plant_pos_[leg].x = stance.x;
                latched_plant_pos_[leg].y = stance.y;
            }
        }
        if (measured_exchange_live &&
            (used_stance_kinematics || tripod_exchange->return_owned) && measured_pose_valid &&
            issued_targets && tripod_exchange->measured_plants_world[leg]) {
            const auto& geo = geometry_.legGeometry[leg];
            const Vec3 previous = LegFK{}.footInBodyFrame(issued_targets->leg_states[leg], geo).pos_body_m;
            const Vec3 goal = measured_rotation.transpose() *
                (*tripod_exchange->measured_plants_world[leg] - measured_origin);
            // Keep the anchor correction continuous from the last issued foot.
            const double u = std::clamp(command_dt_s * hexapod_dynamics::kServoOmegaN, 0.0, 1.0);
            const auto reachable = foot_reachability::clampFootPositionAlongStroke(
                geo, &previous, previous + (goal - previous) * u, kFootReachInsetM);
            target = reachable.pos_body_m;
            target_vel = (target - previous) * (1.0 / command_dt_s);
        }
        if (measured_exchange_live &&
            !used_stance_kinematics && tripod_exchange->returns[leg].compact) {
            const auto& compact = *tripod_exchange->returns[leg].compact;
            const auto& geo = geometry_.legGeometry[emit_index];
            const auto fk = [&](const LegState& joints) { return LegFK{}.footInBodyFrame(joints, geo).pos_body_m.raw(); };
            target = fk(compact.current);
            const Vec3 next = fk(compact.next);
            target_vel = (next-target)*(1.0/command_dt_s);
            if (measured_pose_valid && compact.measured_landing) {
                const Vec3 up = measured_rotation.transpose() * Vec3{0, 0, 1};
                const double landing_z = measured_origin.z + (measured_rotation * fk(*compact.measured_landing)).z;
                const double limit = contact_foot_response::kMaxTouchdownExtensionM;
                const double correction = std::clamp(landing_z - compact.ground_world_z, -limit, limit);
                const double descent = std::clamp(correction * compact.landing_blend + compact.descent_extension_m,
                    -limit, limit);
                const Vec3 goal = target - up * descent;
                const auto reachable = foot_reachability::clampFootPositionAlongStroke(
                    geo, &target, goal, kFootReachInsetM);
                Vec3 landing_target = reachable.pos_body_m;
                const auto world_z = [&](const Vec3& foot) {
                    return measured_origin.z + (measured_rotation * foot).z;
                };
                if (tripod_exchange->group_owns_stance && compact.landing_blend == 1.0 &&
                    compact.descent_extension_m > 0.0 && reachable.z_only_hit &&
                    world_z(reachable.pos_body_m) > compact.ground_world_z) {
                    // Trade a bounded amount of horizontal reach for landing depth.
                    // Keep the selected depth only while the foot is seeking load.
                    const auto grounded = foot_reachability::clampPlantedFootPosition(
                        geo, &target, goal, kFootReachInsetM).pos_body_m;
                    const Vec3 adjustment = grounded - goal;
                    const double sideways = vecNorm(adjustment - up *
                        (adjustment.x * up.x + adjustment.y * up.y + adjustment.z * up.z));
                    if (sideways <= limit && world_z(grounded) < world_z(reachable.pos_body_m)) {
                        landing_target = grounded;
                        if (traceFootholdReach) std::fprintf(stderr,
                            "[tripod-group-landing-reach] time_us=%llu leg=%d ground_m=%.6f "
                            "held_xy_z_m=%.6f corrected_z_m=%.6f sideways_m=%.6f\n",
                            static_cast<unsigned long long>(exchange_now), leg, compact.ground_world_z,
                            world_z(reachable.pos_body_m), world_z(grounded), sideways);
                    }
                }
                target = landing_target;
            } else if (measured_pose_valid && compact.at_landing) {
                const Vec3 up = measured_rotation.transpose()*Vec3{0,0,1};
                const double error = contact_geometry_height_m + (measured_rotation*target).z - compact.ground_world_z;
                const double limit = contact_foot_response::kMaxTouchdownExtensionM;
                const Vec3 goal = target - up*std::clamp(error, -limit, limit);
                target = foot_reachability::clampFootPositionAlongStroke(
                    geo, &target, goal, kFootReachInsetM).pos_body_m;
            }
        }
        const bool preparing_vertical_departure = vertical_departure && raw_wave_contact &&
            used_stance_kinematics && unload_wave_donor && wave_exchange_donor_ == leg &&
            wave_exchange_window_ && measured_handoff_.state() == MeasuredHandoffCoordinator::State::Preparing &&
            est.joint_state_quality[leg].position_valid &&
            est.joint_state_quality[leg].source == JointStateSource::Simulated;
        if (preparing_vertical_departure) {
            // Take out the queued ground stroke during preparation. Preserve
            // the commanded unloading height and approach measured world XY.
            const auto& geo = geometry_.legGeometry[emit_index];
            const Vec3 measured = LegFK{}.footInBodyFrame(est.leg_states[leg], geo).pos_body_m;
            Vec3 correction = measured - target;
            const Vec3 up = measured_rotation.transpose() * Vec3{0.0, 0.0, 1.0};
            correction = correction - up *
                (correction.x * up.x + correction.y * up.y + correction.z * up.z);
            const double blend = std::clamp((exchange_now - wave_exchange_window_->booked_us) *
                1e-6 / kLoadResponseS, 0.0, 1.0);
            target = foot_reachability::clampFootPositionAlongStroke(geo, &target,
                target + correction * blend, kFootReachInsetM).pos_body_m;
        }
        if (wave_load_feedback_enabled && preparing_vertical_departure && !prepared_receivers_certified &&
            wave_load_feedback_.receivers && wave_load_feedback_.booked_us == wave_exchange_window_->booked_us &&
            issued_targets && command_dt_s > 0.0) {
            // Withdrawal of the preparation proof stops further lift. Return
            // along the normal from the actual command, instead of replacing
            // it with the ordinary stance reference in one sample.
            const auto& geo = geometry_.legGeometry[emit_index];
            const auto& issued = issued_targets->leg_states[leg];
            const Vec3 prior = LegFK{}.footInBodyFrame(issued, geo).pos_body_m;
            const double lower_m = std::min(0.0, (measured_rotation * (target - prior)).z);
            const Vec3 up = measured_rotation.transpose() * Vec3{0, 0, 1};
            const Vec3 return_goal = prior + up * (lower_m * -std::expm1(-command_dt_s / kLoadResponseS));
            const auto joints = LegIK::solveReachableFoot(FootTarget{return_goal}, geo);
            const auto travel = joints
                ? swingJointTravelTime(issued, *joints, geo, walkSlewNoLoadFraction()) : std::nullopt;
            target = travel && *travel <= command_dt_s + 1e-9 ? return_goal : prior;
            target_vel = (target - prior) * (1.0 / command_dt_s);
        }
        auto& stance_handback = wave_stance_handbacks_[emit_index];
        if (stance_handback_enabled && vertical_departure && native_bundle && walking &&
            intent.gait == GaitType::WAVE && used_stance_kinematics && measured_pose_valid && issued_targets && command_dt_s > 0.0 &&
            safety.leg_enabled[leg] && !safety.torque_cut && !safety.inhibit_motion &&
            !(wave_step && wave_step->active() && wave_step->leg() == leg)) {
            const auto& geo = geometry_.legGeometry[emit_index];
            const Vec3 issued = LegFK{}.footInBodyFrame(issued_targets->leg_states[leg], geo).pos_body_m;
            Vec3 world = measured_origin + measured_rotation * target;
            const auto height = stance_handback.update(exchange_now, preparing_vertical_departure,
                measured_origin.z + (measured_rotation * issued).z, world.z, kLoadResponseS);
            if (height) {
                world.z = *height;
                const Vec3 requested = measured_rotation.transpose() * (world - measured_origin);
                target = foot_reachability::clampFootPositionAlongStroke(
                    geo, &target, requested, kFootReachInsetM).pos_body_m;
                Vec3 velocity_world = measured_rotation * target_vel;
                velocity_world.z = (measured_rotation * (target - issued)).z / command_dt_s;
                target_vel = measured_rotation.transpose() * velocity_world;
            }
        } else {
            stance_handback = {};
        }
        const bool retain_capture_hold = wave_capture_stance && !walking &&
            gait.in_stance[leg] && safety.leg_enabled[leg] &&
            !safety.inhibit_motion && !safety.torque_cut &&
            (*wave_capture_stance)[leg].has_value();
        if (wave_capture_stance && safety.leg_enabled[leg] && (used_stance_kinematics || retain_capture_hold)) {
            if (const auto& capture = (*wave_capture_stance)[leg]) {
                target = capture->pos_body_m;
                target_vel = capture->vel_body_mps;
                trace_planned_stance |= retain_capture_hold;
                used_stance_kinematics |= retain_capture_hold;
            }
        }
        if (wave_step && wave_step->active() && wave_step->leg() == leg) {
            const auto& geo = geometry_.legGeometry[emit_index];
            LegFK fk;
            target = fk.footInBodyFrame(wave_step->sample(exchange_now, 0.0), geo).pos_body_m;
            Vec3 next = fk.footInBodyFrame(wave_step->sample(exchange_now, command_dt_s), geo).pos_body_m;
            const auto& angle = est.body_twist_state.twist_pos_rad;
            const Vec3 world_up = (Mat3::rotX(-angle.x) * Mat3::rotY(-angle.y)) * Vec3{0, 0, 1};
            const auto world_target = wave_step->worldTarget(exchange_now, 0.0);
            if (world_target && measured_pose_valid) {
                const SupportExchangePose pose{measured_origin, angle,
                    measured_rotation * est.body_twist_state.body_trans_mps.raw(),
                    est.body_twist_state.twist_vel_radps};
                target = pose.toBody(*world_target, 0.0);
                next = pose.toBody(*wave_step->worldTarget(exchange_now, command_dt_s), command_dt_s);
            } else if (world_target && issued_targets) {
                target = next = fk.footInBodyFrame(issued_targets->leg_states[leg], geo).pos_body_m;
            } else if (wave_step->followsGround() && measured_pose_valid) {
                const Vec3 landing = fk.footInBodyFrame(wave_step->landing(), geo).pos_body_m;
                const double error_m = measured_origin.z + (measured_rotation * landing).z - wave_step->groundZ();
                const double limit = contact_foot_response::kMaxTouchdownExtensionM;
                const double correction_m = std::clamp(error_m, -limit, limit);
                const auto correct = [&](const Vec3& point, double lead_s) {
                    const Vec3 corrected = point - world_up *
                        (correction_m * wave_step->landingBlend(exchange_now, lead_s));
                    return foot_reachability::clampFootPositionAlongStroke(
                        geo, &point, corrected, kFootReachInsetM).pos_body_m;
                };
                target = correct(target, 0.0);
                next = correct(next, command_dt_s);
            }
            const double rise = wave_step->apexExtension(exchange_now, 0.0);
            if (rise > 0.0) {
                const auto raise = [&](const Vec3& point, double lift) {
                    return foot_reachability::clampFootPositionAlongStroke(
                        geo, &point, point + world_up * lift, kFootReachInsetM).pos_body_m;
                };
                target = raise(target, rise);
                next = raise(next, wave_step->apexExtension(exchange_now, command_dt_s));
            }
            target_vel = (next - target) * (1.0 / command_dt_s);
            if (wave_step->descentExtension() > 0.0) {
                const Vec3 lowered = target - world_up * wave_step->descentExtension();
                target = foot_reachability::clampFootPositionAlongStroke(
                    geo, &target, lowered, kFootReachInsetM).pos_body_m;
            }
        } else if (ordinary_held_release && walking && native_bundle &&
                   (intent.gait == GaitType::WAVE || intent.gait == GaitType::TRIPOD) &&
                   !trace_planned_stance && !used_stance_kinematics && measured_pose_valid &&
                   gait.support_liftoff_safe_to_lift[emit_index] && safety.leg_enabled[emit_index] &&
                   have_support_foot_world_z_[emit_index] && std::isfinite(support_foot_world_z_[emit_index])) {
            released_held_feet_[emit_index] = support_foot_world_z_[emit_index];
        }
        if (rebase_loaded_swing && intent.gait == GaitType::TRIPOD && used_stance_kinematics &&
            gait.swing_height_m > 0.0) {
            // An ordinary TRIPOD stance command still has to reach its target.
            // Only a step taller than the swing is spread across the joint budget.
            const auto& geo = geometry_.legGeometry[leg];
            const auto& issued_state = issued_targets->leg_states[leg];
            const Vec3 issued = LegFK{}.footInBodyFrame(issued_state, geo).pos_body_m;
            const double jump_m = std::hypot(target.x - issued.x, target.y - issued.y);
            if (jump_m > gait.swing_height_m) {
                const auto requested = LegIK::solveReachableFoot(FootTarget{target}, geo);
                const auto travel = requested
                    ? swingJointTravelTime(issued_state, *requested, geo, walkSlewNoLoadFraction())
                    : std::nullopt;
                if (travel && *travel > command_dt_s + 1e-9) {
                    const double fraction = command_dt_s / *travel;
                    LegState stepped = issued_state;
                    for (int joint = 0; joint < kJointsPerLeg; ++joint) {
                        auto& angle = stepped.joint_state[joint].pos_rad.value;
                        angle = std::lerp(angle, requested->joint_state[joint].pos_rad.value, fraction);
                    }
                    target = LegFK{}.footInBodyFrame(stepped, geo).pos_body_m;
                    target_vel = (target - issued) * (1.0 / command_dt_s);
                    if (traceFootholdReach) {
                        std::fprintf(stderr, "[tripod-stance-rebase] time_us=%llu leg=%d jump_mm=%.3f fraction=%.3f\n",
                            static_cast<unsigned long long>(exchange_now), leg, 1000.0 * jump_m, fraction);
                    }
                }
            }
        }
        if (rebase_loaded_swing && intent.gait == GaitType::WAVE && used_stance_kinematics &&
            gait.swing_height_m > 0.0 && !(wave_step && wave_step->active() && wave_step->leg() == leg)) {
            // A WAVE entry after an owned reservation can ask a planted foot
            // to cover more ground than the swing is tall. Keep the issued
            // horizontal command so that correction cannot throw the body.
            const auto& geo = geometry_.legGeometry[leg];
            const Vec3 issued = LegFK{}.footInBodyFrame(issued_targets->leg_states[leg], geo).pos_body_m;
            const double jump_m = std::hypot(target.x - issued.x, target.y - issued.y);
            if (jump_m > gait.swing_height_m) {
                Vec3 held = issued;
                held.z = target.z;
                target = foot_reachability::clampFootPositionAlongStroke(
                    geo, &issued, held, kFootReachInsetM).pos_body_m;
                target_vel = (target - issued) * (1.0 / command_dt_s);
                if (traceFootholdReach) {
                    std::fprintf(stderr, "[wave-stance-rebase] time_us=%llu leg=%d jump_mm=%.3f\n",
                        static_cast<unsigned long long>(exchange_now), leg, 1000.0 * jump_m);
                }
            }
        }
        last_emitted_target_[emit_index] = target;
        have_last_emitted_target_[emit_index] = true;

        out.feet[leg].pos_body_m = target;
        out.feet[leg].vel_body_mps = target_vel;
        if (traceFootholdReach && (walking || retain_capture_hold)) {
            auto& previous_phase = last_traced_swing_phase_[emit_index];
            const double phase = (gait.phase[leg] - duty) / swing_span;
            const bool phase_available = !trace_planned_stance &&
                std::isfinite(phase) && phase >= 0.0 && phase < 1.0;
            const std::optional<double> swing_phase_rate = phase_available && previous_phase &&
                overshoot_dt_s > 0.0 && overshoot_dt_s < 0.05
                ? std::optional<double>{(phase - *previous_phase) / overshoot_dt_s} : std::nullopt;
            previous_phase = phase_available ? std::optional{phase} : std::nullopt;
            const SwingPlanCommit& plan = committed_swing_plan_[static_cast<std::size_t>(leg)];
            std::ostringstream line;
            const auto writeVec = [&line](const Vec3& p) {
                line << '[' << p.x << ',' << p.y << ',' << p.z << ']';
            };
            line << std::setprecision(12)
                      << "{\"kind\":\"foothold_reach_trace\",\"schema_version\":1"
                      << ",\"time_us\":" << intent.timestamp_us.value
                      << ",\"sample_id\":" << est.sample_id
                      << ",\"leg\":" << leg
                      << ",\"phase\":" << gait.phase[leg]
                      << ",\"duty\":" << duty
                      << ",\"planned_stance\":" << (trace_planned_stance ? "true" : "false")
                      << ",\"stance_kinematics\":" << (used_stance_kinematics ? "true" : "false")
                      << ",\"liftoff_safe\":" << (gait.support_liftoff_safe_to_lift[leg] ? "true" : "false")
                      << ",\"liftoff_clearance_m\":" << gait.support_liftoff_clearance_m[leg]
                      << ",\"fused_contact\":" << (est.foot_contacts[leg] ? "true" : "false")
                      << ",\"contact_phase\":" << trace_contact_phase
                      << ",\"swing_tau_raw\":" << trace_swing_tau_raw
                      << ",\"swing_tau_used\":" << trace_swing_tau_used
                      << ",\"entry_flight_stage\":" << (flight ? static_cast<int>(flight->stage()) : -1)
                      << ",\"release_tau\":" << trace_release_tau
                      << ",\"observed_swing_phase_rate_hz\":";
            if (swing_phase_rate) {
                line << *swing_phase_rate;
            } else {
                line << "null";
            }
            line << ",\"nominal_swing_duration_s\":" << gait.swing_duration_s
                      << ",\"receiving_support_dz_m\":" << trace_receiving_support_dz_m
                      << ",\"swing_lift_m\":" << swing_lift_m
                      << ",\"command_yaw_radps\":" << cmd.yaw_rate_radps
                      << ",\"shaped_vx_mps\":" << cmd_twist.linear_mps.x
                      << ",\"shaped_vy_mps\":" << cmd_twist.linear_mps.y
                      << ",\"kinematic_body_demand_x_mps\":" << body_mot.linear_mps.x
                      << ",\"kinematic_body_demand_y_mps\":" << body_mot.linear_mps.y
                      << ",\"kinematic_body_demand_yaw_radps\":" << body_mot.angular_radps.z
                      << ",\"kinematic_measured_x_mps\":" << kinematic_est.body_twist_state.body_trans_mps.x
                      << ",\"kinematic_measured_y_mps\":" << kinematic_est.body_twist_state.body_trans_mps.y
                      << ",\"measured_yaw_rad\":" << est.body_twist_state.twist_pos_rad.z
                      << ",\"contact_screen_delta_z_m\":" << trace_contact_screen_delta_z_m
                      << ",\"workspace_xy_hit\":" << (last_workspace_xy_hit_[leg] ? "true" : "false")
                      << ",\"effective_height_m\":" << effective_body_height_m
                      << ",\"height_hold_m\":" << body_height_hold_m
                      << ",\"raw_height_hold_m\":" << raw_body_height_hold_m
                      << ",\"height_hold_integral_m\":" << height_hold_integral_m_
                      << ",\"measured_height_m\":" << measured_body_height_m
                      << ",\"completed_estimate_us\":" << est.probabilistic_control.estimate_us
                      << ",\"height_response_selected\":" << (height_response?"true":"false")
                      << ",\"reference_shift_m\":" << reference_transport.shift_m
                      << ",\"contact_geometry_height_m\":" << contact_geometry_height_m
                      << ",\"pose_pitch_rad\":" << pose.pitch_rad
                      << ",\"measured_pitch_rad\":" << est.body_twist_state.twist_pos_rad.y
                      << ",\"support_world_z_m\":";
            if (have_support_foot_world_z_[leg]) {
                line << support_foot_world_z_[leg];
            } else {
                line << "null";
            }
            line << ",\"prior_support_world_z_m\":";
            if (trace_had_support_height) line << trace_prior_support_height;
            else line << "null";
            line << ",\"emitted_world_z_m\":";
            if (measured_pose_valid) {
                line << est.body_twist_state.body_trans_m.z +
                             (measured_rotation * target).z;
            } else {
                line << "null";
            }
            line
                      << ",\"nominal_body_m\":";
            writeVec(nominal[leg]);
            line << ",\"swing_p3_xy_m\":";
            if (plan.valid) {
                line << '[' << plan.p3x << ',' << plan.p3y << ']';
            } else {
                line << "null";
            }
            line << ",\"pre_reach_body_m\":";
            writeVec(pre_reach_trace_target);
            line << ",\"emitted_body_m\":";
            writeVec(target);
            LegFK measured_fk;
            const LegState* issued = issued_targets ? &issued_targets->leg_states[emit_index] : nullptr;
            const bool issued_position_valid = issued &&
                std::all_of(issued->joint_state.begin(), issued->joint_state.end(),
                            [](const JointState& joint) { return std::isfinite(joint.pos_rad.value); });
            line << ",\"previous_issued_joints_rad\":";
            if (issued_position_valid) {
                line << '[';
                for (int joint = 0; joint < kJointsPerLeg; ++joint) {
                    if (joint != 0) line << ',';
                    line << issued->joint_state[joint].pos_rad.value;
                }
                line << ']';
            } else {
                line << "null";
            }
            line << ",\"previous_issued_foot_body_m\":";
            if (issued_position_valid) {
                writeVec(measured_fk.footInBodyFrame(*issued, geometry_.legGeometry[leg]).pos_body_m);
            } else {
                line << "null";
            }
            line << ",\"previous_issued_foot_world_m\":";
            if (issued_position_valid && measured_pose_valid) {
                writeVec(measured_origin + measured_rotation * measured_fk.footInBodyFrame(
                    *issued, geometry_.legGeometry[leg]).pos_body_m.raw());
            } else {
                line << "null";
            }
            if (wave_step && wave_step->active() && wave_step->leg() == leg &&
                est.joint_state_quality[leg].position_valid && est.joint_state_quality[leg].velocity_valid) {
                const auto& joints = est.leg_states[leg].joint_state;
                const bool finite_state = std::all_of(joints.begin(), joints.end(), [](const JointState& joint) {
                    return std::isfinite(joint.pos_rad.value) && std::isfinite(joint.vel_radps.value);
                });
                if (finite_state) {
                    line << ",\"owned_start_us\":" << wave_step->committedUs()
                         << ",\"measured_joints_rad\":[" << joints[COXA].pos_rad.value << ','
                         << joints[FEMUR].pos_rad.value << ',' << joints[TIBIA].pos_rad.value
                         << "],\"measured_joint_rates_radps\":[" << joints[COXA].vel_radps.value << ','
                         << joints[FEMUR].vel_radps.value << ',' << joints[TIBIA].vel_radps.value << ']';
                }
            }
            const Vec3 measured_foot = measured_fk.footInBodyFrame(
                est.leg_states[leg], geometry_.legGeometry[leg]).pos_body_m.raw();
            const bool have_measured_foot = std::isfinite(measured_foot.x) &&
                                            std::isfinite(measured_foot.y) &&
                                            std::isfinite(measured_foot.z);
            const Vec3 coxa_for_trace = geometry_.legGeometry[leg].bodyCoxaOffset;
            const auto coxaDistance = [](const Vec3& point, const Vec3& coxa) {
                return std::hypot(point.x - coxa.x, point.y - coxa.y, point.z - coxa.z);
            };
            line << ",\"measured_foot_body_m\":";
            if (have_measured_foot) writeVec(measured_foot);
            else line << "null";
            line << ",\"commanded_coxa_distance_m\":" << coxaDistance(target, coxa_for_trace)
                      << ",\"measured_coxa_distance_m\":";
            if (have_measured_foot) line << coxaDistance(measured_foot, coxa_for_trace);
            else line << "null";
            const auto remaining_stroke = used_stance_kinematics
                ? foot_reachability::planarTravelToReachBoundaryM(
                    geometry_.legGeometry[leg], target, pre_reach_trace_velocity, 0.25, kFootReachInsetM)
                : std::nullopt;
            line << ",\"remaining_stance_travel_m\":";
            if (remaining_stroke) line << *remaining_stroke;
            else line << "null";
            line << "}\n";
            std::cerr << line.str();
        }
        maybeRecordR2SwingPlannerDump(
            leg,
            r2_swing_this_leg,
            gait,
            r2_sw,
            kinematic_twist,
            kinematic_est,
            r2_planned_pre_rot,
            target);
        if (r2_swing_this_leg) {
            const Vec3 coxa = geometry_.legGeometry[leg].bodyCoxaOffset;
            last_r2_swing_decomp_.valid = true;
            last_r2_swing_decomp_.anchor = r2_sw.anchor;
            last_r2_swing_decomp_.stance_end = r2_sw.stance_end;
            last_r2_swing_decomp_.v_liftoff_body = r2_sw.v_liftoff_body;
            last_r2_swing_decomp_.tau01 = r2_sw.tau01;
            last_r2_swing_decomp_.swing_span = r2_sw.swing_span;
            last_r2_swing_decomp_.f_hz = r2_sw.f_hz;
            last_r2_swing_decomp_.step_length_m = r2_sw.step_length_m;
            last_r2_swing_decomp_.swing_height_m = r2_sw.swing_height_m;
            last_r2_swing_decomp_.cmd_accel_body_x_mps2 = r2_sw.cmd_accel_body_x_mps2;
            last_r2_swing_decomp_.cmd_accel_body_y_mps2 = r2_sw.cmd_accel_body_y_mps2;
            last_r2_swing_decomp_.stance_lookahead_s = r2_sw.stance_lookahead_s;
            last_r2_swing_decomp_.static_stability_margin_m = r2_sw.static_stability_margin_m;
            last_r2_swing_decomp_.swing_time_ease_01 = r2_sw.swing_time_ease_01;
            last_r2_swing_decomp_.kinematic_twist = kinematic_twist;
            last_r2_swing_decomp_.est_valid = kinematic_est.valid;
            last_r2_swing_decomp_.est_has_body_twist = kinematic_est.has_body_twist_state;
            if (kinematic_est.has_body_twist_state) {
                last_r2_swing_decomp_.est_linear_mps = kinematic_est.body_twist_state.body_trans_mps.raw();
                last_r2_swing_decomp_.est_angular_radps = kinematic_est.body_twist_state.twist_vel_radps.raw();
            }
            last_r2_swing_decomp_.planned_pre_rot = r2_planned_pre_rot;
            last_r2_swing_decomp_.after_terrain = r2_untilted;
            last_r2_swing_decomp_.origin_rot = body_rotation * r2_untilted;
            last_r2_swing_decomp_.coxa_rot = coxa + (body_rotation * (r2_untilted - coxa));
            last_r2_swing_decomp_.coxa = coxa;
            last_r2_swing_decomp_.target_clamped = target;
            last_r2_swing_decomp_.foothold_nominal = r2_foothold.nominal_body;
            last_r2_swing_decomp_.capture_body = r2_foothold.capture_body;
            last_r2_swing_decomp_.foothold_final = r2_foothold.final_body;
            last_r2_swing_decomp_.terrain_xy_delta = r2_terrain_xy_delta;
            last_r2_swing_decomp_.capture_limit_m = r2_foothold.capture_limit_m;
            last_r2_swing_decomp_.clamp_dxy = std::hypot(
                last_r2_swing_decomp_.origin_rot.x - target.x,
                last_r2_swing_decomp_.origin_rot.y - target.y);
            last_r2_swing_decomp_.roll_rad = pose.roll_rad;
            last_r2_swing_decomp_.pitch_rad = pose.pitch_rad;
            last_r2_swing_decomp_.yaw_rad = pose.yaw_rad;
        }
    }

    if (preview_exchange) {
        const std::uint64_t now = intent.timestamp_us.value;
        const SupportExchangePose exchange_pose{
            {measured_origin.x, measured_origin.y, contact_geometry_height_m},
            est.body_twist_state.twist_pos_rad,
            measured_rotation * est.body_twist_state.body_trans_mps.raw(),
            est.body_twist_state.twist_vel_radps};
        const auto writeVec = [](std::ostream& line, const Vec3& v) {
            line << '[' << v.x << ',' << v.y << ',' << v.z << ']';
        };
        if (exchange_preview_enabled) {
            std::ostringstream line;
            line << std::setprecision(17)
                 << "{\"kind\":\"wave_exchange_pose\",\"schema_version\":1,\"time_us\":" << now
                 << ",\"sample_id\":" << est.sample_id << ",\"geometry_origin_world_m\":";
            writeVec(line, exchange_pose.origin_world);
            line << ",\"measured_origin_world_m\":";
            writeVec(line, measured_origin);
            line << ",\"attitude_rpy_rad\":";
            writeVec(line, exchange_pose.orientation.raw());
            line << ",\"velocity_world_mps\":";
            writeVec(line, exchange_pose.velocity_world);
            line << ",\"angular_rate_body_radps\":";
            writeVec(line, exchange_pose.angular_rate_body.raw());
            line << ",\"commanded_velocity_world_mps\":";
            writeVec(line, measured_rotation * cmd_twist.linear_mps);
            line << ",\"commanded_angular_rate_body_radps\":";
            writeVec(line, cmd_twist.angular_radps);
            line << "}\n";
            std::fputs(line.str().c_str(), stderr);
        }
        for (int leg = 0; leg < kNumLegs; ++leg) {
            auto& history = exchange_contact_history_[leg];
            const bool planned_stance = gait.phase[leg] < duty;
            if (!planned_stance && history.planned_stance) {
                history.landing_world.reset();
            }
            const bool contact = planned_stance && est.foot_contacts[leg];
            if (!contact) {
                history.contact_since_us = 0;
            } else if (history.contact_since_us == 0) {
                history.contact_since_us = now;
            }
            history.planted_this_stance = planned_stance && (history.planted_this_stance || contact);
            history.planned_stance = planned_stance;
        }

        constexpr double kPreviewPeriodUs = 1e6 / hexapod_dynamics::kServoOmegaN;
        const bool regular_preview = last_exchange_preview_us_ == 0 ||
            now - last_exchange_preview_us_ >= kPreviewPeriodUs;
        constexpr std::uint64_t kPairedPreviewPeriodUs = 10'000;
        const bool paired_preview = paired_handoff_enabled && retain_support &&
            support_retention_.leg < 0 &&
            (now < paired_handoff_.last_preview_us ||
             now - paired_handoff_.last_preview_us >= kPairedPreviewPeriodUs);
        if (regular_preview || paired_preview) {
            if (regular_preview) last_exchange_preview_us_ = now;
            if (paired_preview) paired_handoff_.last_preview_us = now;
            SupportExchangeRequest request{};
            request.pose = exchange_pose;
            request.duty = duty;
            request.swing_s = gait.swing_duration_s;
            request.control_dt_s = command_dt_s;
            request.rate_scale = walkSlewNoLoadFraction();
            request.audit_shared_landing_support = regular_preview && exchange_preview_enabled;
            request.need_measured_arrival_travel = regular_preview && support_ascent_enabled && ascent.leg < 0;
            const double cycle_s = request.swing_s / swing_span;
            for (int leg = 0; leg < kNumLegs; ++leg) {
                auto& foot = request.feet[leg];
                auto& history = exchange_contact_history_[leg];
                const auto& geo = geometry_.legGeometry[leg];
                const auto& quality = est.joint_state_quality[leg];
                foot.phase = gait.phase[leg];
                foot.enabled = safety.leg_enabled[leg];
                foot.contact = est.foot_contacts[leg];
                foot.observed_contact_age_s = history.contact_since_us > 0
                    ? (now - history.contact_since_us) * 1e-6 : 0.0;
                foot.planted_this_stance = history.planted_this_stance;
                foot.has_joint_state = quality.position_valid && quality.source == JointStateSource::Simulated;
                foot.has_joint_velocity = foot.has_joint_state && quality.velocity_valid;
                foot.issued = issued_targets->leg_states[leg];
                foot.measured = est.leg_states[leg];
                if (have_support_contact_world_xy_[leg] && have_support_foot_world_z_[leg]) {
                    foot.planted_world = Vec3{support_contact_world_xy_[leg].x,
                                              support_contact_world_xy_[leg].y,
                                              support_foot_world_z_[leg]};
                }
                if (request.audit_shared_landing_support && history.planned_stance && foot.contact) {
                    foot.resolved_stance_world = request.pose.toWorld(out.feet[leg].pos_body_m, 0.0);
                }
                const auto sw = swingInputs(nominal[leg] - planar_body_offset, f_hz, 0.0);
                const auto& committed = committed_swing_plan_[leg];
                const SwingPlanCommit plan = committed.valid
                    ? committed : resolveSwingPlan(kinematic_est, swing_motion, sw);
                foot.nominal_apex_body = swingWaypoint(plan, geo, 0.5, 0.0, sw.anchor.z);
                foot.nominal_landing_body = swingWaypoint(plan, geo, 1.0, 0.0, sw.anchor.z);
                if (have_support_foot_world_z_[leg] && foot.phase >= 0.0 && foot.phase < 1.0) {
                    const double landing_s = (1.0 - foot.phase) * cycle_s;
                    Vec3 landing = request.pose.toWorld(foot.nominal_landing_body, landing_s);
                    landing.z = support_foot_world_z_[leg];
                    if (!history.planned_stance) {
                        history.landing_world = landing;
                    }
                    foot.landing_world = history.planted_this_stance
                        ? std::optional<Vec3>{landing} : history.landing_world;
                }
            }

            const auto forecasts = previewSupportExchanges(request, geometry_);
            static const bool audit_wave_pair = [] {
                const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_MOTION_SHADOW");
                return value && std::string_view(value) == "1";
            }();
            if (audit_wave_pair && regular_preview && observed_wave_load && raw_sim_sample &&
                raw_sim_sample->sample_id == est.sample_id && raw_sim_sample->has_foot_contact_observation &&
                raw_sim_sample->has_foot_normal_impulse && forecasts[0].outgoing >= 0 && forecasts[1].outgoing >= 0) {
                const auto& support = assessSupportState(est, intent, gait, geometry_, safety);
                const Vec3 com{support.projected_com_xy_m.x, support.projected_com_xy_m.y, 0.0};
                std::array<std::optional<Vec3>, kNumLegs> plants{};
                for (int leg = 0; leg < kNumLegs; ++leg) {
                    if (request.feet[leg].enabled && gait.in_stance[leg] && raw_sim_sample->foot_contacts[leg] &&
                        raw_sim_sample->foot_normal_impulse_ns[leg] > kWaveSwingReleaseLoadN * command_dt_s &&
                        request.feet[leg].has_joint_state) {
                        plants[leg] = exchange_pose.toWorld(LegFK{}.footInBodyFrame(
                            request.feet[leg].measured, geometry_.legGeometry[leg]).pos_body_m, 0.0);
                    }
                }
                const auto report = [&](std::array<int, 2> donors, int order) {
                    const auto pair = previewWavePair(request, geometry_, plants, donors, com,
                                                      cmd_twist.linear_mps, cmd_twist.angular_radps, order == 2);
                    const auto second_receivers = pair.following ? pair.following->supports : std::array{-1, -1, -1};
                    std::fprintf(stderr, "{\"kind\":\"wave_pair_preview\",\"schema_version\":1,"
                        "\"time_us\":%llu,\"sample_id\":%llu,\"donors\":[%d,%d],\"order\":%d,\"outcome\":%d,"
                        "\"first_support_s\":%.6f,\"first_release_s\":%.6f,\"first_swing_s\":%.6f,"
                        "\"second_support_s\":%.6f,\"second_swing_s\":%.6f,\"second_release_s\":%.6f,"
                        "\"first_receivers\":[%d,%d,%d],\"second_receivers\":[%d,%d,%d],"
                        "\"first_current_slot_s\":%.6f}\n",
                        static_cast<unsigned long long>(now), static_cast<unsigned long long>(est.sample_id),
                        donors[0], donors[1], order, static_cast<int>(pair.outcome), pair.first_support_s,
                        pair.first_release_s, pair.first_swing_s,
                        pair.following ? pair.following->support_s : pair.best_following_budget.support_s,
                        pair.following ? pair.following->swing_s : pair.best_following_budget.available_s,
                        pair.second_release_s, pair.first_receivers[0], pair.first_receivers[1], pair.first_receivers[2],
                        second_receivers[0], second_receivers[1], second_receivers[2],
                        pair.first_current_slot_s.value_or(0.0));
                };
                report({forecasts[0].outgoing, forecasts[1].outgoing}, 0);
                report({forecasts[1].outgoing, forecasts[0].outgoing}, 1);
                if (search_wave_pair_order) {
                    for (int first = 0; first < kNumLegs; ++first) {
                        if (!plants[first]) continue;
                        for (int second = 0; second < kNumLegs; ++second) {
                            if (first != second && plants[second]) report({first, second}, 2);
                        }
                    }
                }
            }
            if (support_ascent_enabled && ascent.leg < 0 && regular_preview) {
                const auto& first = forecasts[0];
                const auto& second = forecasts[1];
                const auto deficit = first.first_swing_support_shortfall_s;
                constexpr double kMinLeadS = 0.020;
                constexpr double kMaxLeadS = 0.075;
                constexpr double kMinContinuingMarginM = 0.020;
                constexpr double kMinFirstReserveS = 0.035;
                constexpr double kNextReleaseShortfallS = 0.010;
                constexpr double kMinSlotRatio = 2.5;
                constexpr double kMinReceiverGapM = 0.010;
                constexpr double kMaxReceiverTravelOverrunS = 0.060;
                const bool eligible_release = first.outgoing >= 0 && second.outgoing >= 0 &&
                    first.lead_s >= kMinLeadS && first.lead_s <= kMaxLeadS &&
                    first.continuing_margin_m > kMinContinuingMarginM && deficit &&
                    first.outgoing_trapezoid_slot_s &&
                    *first.outgoing_trapezoid_slot_s > kMinSlotRatio * gait.swing_duration_s &&
                    gait.support_liftoff_safe_to_lift[first.outgoing] && request.feet[first.outgoing].contact;
                // After a reachable receiver has missed its arrival budget,
                // prepare another eligible release if reserve disappears at its boundary.
                if (eligible_release && recovering_late_receiver_ && second.continuing_margin_m < 0.0 &&
                    *deficit - first.lead_s <= 2.0 * command_dt_s) {
                    ascent = {first.outgoing, -1, now,
                              now + static_cast<std::uint64_t>(first.lead_s * 1e6)};
                    if (traceFootholdReach) {
                        std::fprintf(stderr, "[support-ascent-followup] time_us=%llu outgoing=%d\n",
                                     static_cast<unsigned long long>(now), first.outgoing);
                    }
                } else if (eligible_release && *deficit - first.lead_s > kMinFirstReserveS &&
                    second.first_swing_support_shortfall_s &&
                    *second.first_swing_support_shortfall_s - second.lead_s < kNextReleaseShortfallS) {
                    for (int item = 0; item < kNumLegs; ++item) {
                        const auto& receiver = second.feet[item];
                        if (receiver.role != ExchangeSupportRole::Receiving || receiver.conditional_support ||
                            request.feet[item].contact || !receiver.observed_ground_gap_m ||
                            *receiver.observed_ground_gap_m < kMinReceiverGapM) {
                            continue;
                        }
                        // Compare both joint states at the scheduled arrival pose.
                        // A reachable landing may still be too far away in joint travel.
                        const bool unreachable =
                            receiver.reach_margin_m && *receiver.reach_margin_m < 0.0;
                        constexpr double kMinArrivalTravelOverrunS = 0.020;
                        const bool late_but_reachable = receiver.scheduled_contact_s > 0.0 &&
                            receiver.support_path_min_inset_margin_m && *receiver.support_path_min_inset_margin_m > 0.0 &&
                            receiver.arrival_issued_travel_s && receiver.arrival_measured_travel_s &&
                            std::min(*receiver.arrival_issued_travel_s, *receiver.arrival_measured_travel_s) -
                                receiver.scheduled_contact_s > kMinArrivalTravelOverrunS;
                        if (second.continuing_margin_m <= 0.0 && !unreachable && !late_but_reachable) {
                            continue;
                        }

                        if (receiver.issued_travel_s && receiver.measured_travel_s &&
                            std::max(*receiver.issued_travel_s, *receiver.measured_travel_s) -
                                receiver.scheduled_contact_s > kMaxReceiverTravelOverrunS) {
                            continue;
                        }
                        ascent = {first.outgoing, item, now,
                            now + static_cast<std::uint64_t>(first.lead_s * 1e6), 0,
                            receiver.shared_landing_world.has_value(), false,
                            second.continuing_margin_m <= 0.0 && late_but_reachable};
                        if (traceFootholdReach) {
                            std::fprintf(stderr, "[support-ascent-plan] time_us=%llu outgoing=%d receiver=%d shared=%d\n",
                                static_cast<unsigned long long>(now), ascent.leg, item, ascent.shared_landing);
                        }
                        break;
                    }
                }
            }
            if (regular_preview && retain_support && support_retention_.leg < 0) {
                const auto& next = forecasts.front();
                const auto shortfall = next.first_swing_support_shortfall_s;
                const auto persistent = std::count_if(next.feet.begin(), next.feet.end(),
                    [](const auto& foot) { return foot.continuing_through_swing; });
                constexpr double kMinLeadS = 0.080;
                constexpr double kMaxLeadS = 0.125;
                constexpr double kNearReleaseGapS = 0.030;
                // Prepare an exchange that starts with support and loses it
                // during early flight. The live authorization still owns release.
                if (next.outgoing >= 0 && shortfall && persistent == 1 &&
                    next.continuing_margin_m > 0.0 && next.lead_s >= kMinLeadS &&
                    next.lead_s <= kMaxLeadS && *shortfall > next.lead_s &&
                    *shortfall - next.lead_s <= kNearReleaseGapS &&
                    est.foot_contacts[next.outgoing] && gait.support_liftoff_safe_to_lift[next.outgoing]) {
                    for (int leg = 0; leg < kNumLegs; ++leg) {
                        const auto& foot = request.feet[leg];
                        if (!next.feet[leg].continuing_through_swing || !foot.contact ||
                            !foot.has_joint_state || !foot.planted_world) {
                            continue;
                        }
                        constexpr double kMinRisingTargetGapM = 0.004;
                        const Vec3 toe = out.feet[leg].pos_body_m;
                        if (request.pose.toWorld(toe, 0.0).z - foot.planted_world->z < kMinRisingTargetGapM) {
                            continue;
                        }
                        constexpr double kPreloadM = 0.012;
                        support_retention_ = {leg, *foot.planted_world, now + 15'000, now + 275'000};
                        support_retention_.world_anchor.z -= kPreloadM;
                        break;
                    }
                }
            }
            // Find a standing contact whose unloading would remove the
            // predicted support at the next release. Leave live liftoff
            // authorization in charge of lifting the outgoing foot.
            const auto& next = forecasts.front();
            constexpr double kPairedMinLeadS = 0.125;
            constexpr double kPairedMaxLeadS = 0.220;
            constexpr double kPairedNearReleaseS = 0.030;
            if (paired_handoff_enabled && retain_support && support_retention_.leg < 0 &&
                next.outgoing >= 0 && next.lead_s >= kPairedMinLeadS && next.lead_s <= kPairedMaxLeadS &&
                next.continuing_margin_m > 0.0 && est.foot_contacts[next.outgoing] &&
                (!next.first_swing_support_shortfall_s ||
                 *next.first_swing_support_shortfall_s > next.lead_s + kPairedNearReleaseS)) {
                for (int leg = 0; leg < kNumLegs; ++leg) {
                    const auto& foot = request.feet[leg];
                    const auto& support = next.feet[leg];
                    constexpr double kObservedStanceS = 0.080;
                    constexpr double kRisingIssuedGapM = 0.008;
                    constexpr double kSupportReachReserveM = 0.005;
                    if (!support.continuing_through_swing || !foot.planted_world ||
                        !foot.has_joint_state || foot.observed_contact_age_s < kObservedStanceS ||
                        support.issued_ground_gap_m.value_or(0.0) < kRisingIssuedGapM ||
                        support.support_path_min_inset_margin_m.value_or(0.0) < kSupportReachReserveM) {
                        continue;
                    }
                    auto without = request;
                    without.feet[leg].planted_world.reset();
                    const auto reduced = previewSupportExchanges(without, geometry_).front();
                    if (!reduced.first_swing_support_shortfall_s ||
                        *reduced.first_swing_support_shortfall_s > next.lead_s + kPairedNearReleaseS) {
                        continue;
                    }
                    const auto& geo = geometry_.legGeometry[leg];
                    const Vec3 live = LegFK{}.footInBodyFrame(foot.measured, geo).pos_body_m;
                    Vec3 anchor = request.pose.toWorld(live, 0.0);
                    constexpr double kPairedPreloadM = 0.005;
                    anchor.z = foot.planted_world->z - kPairedPreloadM;
                    if (!foot_reachability::footInReachAnnulus(geo, request.pose.toBody(anchor, next.lead_s))) {
                        continue;
                    }
                    constexpr std::uint64_t kPairedRetentionUs = 260'000;
                    support_retention_ = {leg, anchor, now, now + kPairedRetentionUs};
                    paired_handoff_.outgoing = next.outgoing;
                    paired_handoff_.retained = leg;
                    paired_handoff_.braking_leg = -1;
                    paired_handoff_.reservation_us = now;
                    paired_handoff_.touchdown_us = 0;
                    paired_handoff_.observed_flight = false;
                    if (traceFootholdReach) {
                        std::fprintf(stderr,
                            "[paired-support] time_us=%llu leg=%d outgoing=%d lead_ms=%.3f reduced_shortfall_ms=%.3f\n",
                            static_cast<unsigned long long>(now), leg, next.outgoing, next.lead_s * 1000.0,
                            *reduced.first_swing_support_shortfall_s * 1000.0);
                    }
                    break;
                }
            }
            for (std::size_t event = 0; regular_preview && exchange_preview_enabled && event < forecasts.size(); ++event) {
                const auto& exchange = forecasts[event];
                if (exchange.outgoing < 0) {
                    continue;
                }
                const auto candidates = selectSupportExchangeCandidates(exchange);
                std::ostringstream line;
                line << std::setprecision(17)
                     << "{\"kind\":\"wave_exchange_preview\",\"schema_version\":1,\"time_us\":" << now
                     << ",\"event\":" << event + 1
                     << ",\"outgoing\":" << exchange.outgoing
                     << ",\"lead_s\":" << exchange.lead_s
                     << ",\"long_horizon\":"
                     << (exchange.lead_s > 2.0 / hexapod_dynamics::kServoOmegaN ? "true" : "false")
                     << ",\"swing_s\":" << request.swing_s
                     << ",\"outgoing_travel_s\":";
                const auto optionalNumber = [&](const std::optional<double>& value) {
                    if (value && std::isfinite(*value)) line << *value;
                    else line << "null";
                };
                optionalNumber(exchange.outgoing_travel_s);
                line << ",\"outgoing_smoothstep_slot_s\":";
                optionalNumber(exchange.outgoing_smoothstep_slot_s);
                line << ",\"outgoing_trapezoid_slot_s\":";
                optionalNumber(exchange.outgoing_trapezoid_slot_s);
                line << ",\"cadence_scale_from_travel\":";
                optionalNumber(exchange.cadence_scale_from_travel);
                line << ",\"outgoing_start_reachable\":";
                if (exchange.outgoing_start_reachable) {
                    line << (*exchange.outgoing_start_reachable ? "true" : "false");
                } else {
                    line << "null";
                }
                line << ",\"continuing_margin_m\":" << exchange.continuing_margin_m
                     << ",\"conditional_margin_m\":" << exchange.conditional_margin_m
                     << ",\"continuing_swing_margin_m\":";
                optionalNumber(exchange.continuing_swing_margin_m);
                line << ",\"conditional_swing_margin_m\":";
                optionalNumber(exchange.conditional_swing_margin_m);
                line << ",\"first_swing_support_shortfall_s\":";
                optionalNumber(exchange.first_swing_support_shortfall_s);
                line << ",\"feet\":[";
                for (int leg = 0; leg < kNumLegs; ++leg) {
                    const auto& foot = exchange.feet[leg];
                    if (leg != 0) line << ',';
                    line << "{\"role\":" << static_cast<int>(foot.role)
                         << ",\"reachable\":" << (foot.reachable ? "true" : "false")
                         << ",\"conditional_support\":" << (foot.conditional_support ? "true" : "false")
                         << ",\"continuing_through_swing\":"
                         << (foot.continuing_through_swing ? "true" : "false")
                         << ",\"continuing_with_reach_reserve\":"
                         << (candidates.continuing_with_reach_reserve[leg] ? "true" : "false")
                         << ",\"receiver_needs_observation\":"
                         << (candidates.receivers_needing_observation[leg] ? "true" : "false")
                         << ",\"scheduled_contact_s\":" << foot.scheduled_contact_s
                         << ",\"issued_travel_s\":";
                    optionalNumber(foot.issued_travel_s);
                    line << ",\"measured_travel_s\":";
                    optionalNumber(foot.measured_travel_s);
                    line << ",\"arrival_issued_travel_s\":";
                    optionalNumber(foot.arrival_issued_travel_s);
                    line << ",\"arrival_measured_travel_s\":";
                    optionalNumber(foot.arrival_measured_travel_s);
                    line << ",\"issued_gap_m\":";
                    optionalNumber(foot.issued_ground_gap_m);
                    line << ",\"observed_gap_m\":";
                    optionalNumber(foot.observed_ground_gap_m);
                    line << ",\"observed_planar_speed_mps\":";
                    optionalNumber(foot.observed_planar_speed_mps);
                    line << ",\"descent_eta_s\":";
                    optionalNumber(foot.descent_eta_s);
                    line << ",\"contact_age_s\":" << foot.observed_contact_age_s
                         << ",\"reach_margin_m\":";
                    optionalNumber(foot.reach_margin_m);
                    line << ",\"support_path_min_inset_margin_m\":";
                    optionalNumber(foot.support_path_min_inset_margin_m);
                    line << ",\"resolved_stance_inset_horizon_s\":";
                    optionalNumber(foot.resolved_stance_inset_horizon_s);
                    line << ",\"observed_stance_inset_horizon_s\":";
                    optionalNumber(foot.observed_stance_inset_horizon_s);
                    if (foot.resolved_stance_inset_horizon_s && foot.observed_stance_inset_horizon_s) {
                        const auto& stance = request.feet[leg];
                        const auto& geo = geometry_.legGeometry[leg];
                        line << ",\"resolved_stance_world_m\":";
                        writeVec(line, *stance.resolved_stance_world);
                        line << ",\"observed_stance_world_m\":";
                        writeVec(line, *stance.planted_world);
                        line << ",\"coxa_body_m\":";
                        writeVec(line, geo.bodyCoxaOffset);
                        line << ",\"leg_lengths_m\":";
                        writeVec(line, {geo.coxaLength.value, geo.femurLength.value, geo.tibiaLength.value});
                        line << ",\"planning_inset_m\":" << kFootReachInsetM;
                    }
                    line << ",\"shared_landing_shift_m\":";
                    optionalNumber(foot.shared_landing_shift_m);
                    line << ",\"shared_landing_world_m\":";
                    if (foot.shared_landing_world) {
                        const auto& point = *foot.shared_landing_world;
                        line << '[' << point.x << ',' << point.y << ',' << point.z << ']';
                    } else {
                        line << "null";
                    }
                    line << ",\"shared_landing_travel_s\":";
                    optionalNumber(foot.shared_landing_travel_s);
                    line << ",\"shared_landing_coverage_delta_s\":";
                    if (foot.shared_landing_coverage_delta_s) {
                        const auto& delta = *foot.shared_landing_coverage_delta_s;
                        line << '[' << delta[0] << ',' << delta[1] << ']';
                    } else {
                        line << "null";
                    }
                    line << '}';
                }
                line << "]}\n";
                std::fputs(line.str().c_str(), stderr);
            }
        }
    }

    const int saturated_leg = body_controller_detail::soleSaturatedReceiver(saturated_receiver);
    const int prop_leg = contralateralSameRowPartner(saturated_leg);
    // A prop is commanded at least 1 mm below its own remembered contact.
    constexpr double kPropBelowContactM = 0.001;
    bool partner_is_prop = false;
    if (saturated_leg >= 0 && prop_leg >= 0 && est.foot_contacts[prop_leg] &&
        have_support_foot_world_z_[static_cast<std::size_t>(prop_leg)] && measured_pose_valid) {
        const double emitted_world_z =
            contact_geometry_height_m +
            (measured_rotation * out.feet[prop_leg].pos_body_m).z;
        partner_is_prop =
            emitted_world_z <
            support_foot_world_z_[static_cast<std::size_t>(prop_leg)] - kPropBelowContactM;
    }
    const bool squat_window = wave_receiver_squat_screen && walking && native_bundle &&
                              intent.gait == GaitType::WAVE && retime_delayed_swing &&
                              receiving_support_screen && partner_is_prop;
    const double body_overshoot_m =
        measured_pose_valid ? measured_body_height_m - commanded_body_height_m : 0.0;
    const double squat_gap_m = partner_is_prop ? saturated_receiver_gap_m : 0.0;
    wave_receiver_squat_m_ = body_controller_detail::updateWaveReceiverSquatM(
        wave_receiver_squat_m_, squat_window, body_overshoot_m, squat_gap_m, dt_s);
    if (wave_receiver_squat_m_ > 1e-6 && partner_is_prop && measured_pose_valid &&
        measured_rotation.m[2][2] > 1e-6) {
        const double body_dz = wave_receiver_squat_m_ / measured_rotation.m[2][2];
        for (int leg = 0; leg < kNumLegs; ++leg) {
            const std::size_t index = static_cast<std::size_t>(leg);
            if (!body_controller_detail::waveReceiverSquatAppliesToFoot(
                    leg, saturated_leg, est.foot_contacts[index], true)) {
                continue;
            }
            const Vec3 before = out.feet[leg].pos_body_m;
            Vec3 raised = before;
            raised.z += body_dz;
            const auto clamped = foot_reachability::clampFootPositionAlongStroke(
                geometry_.legGeometry[leg], &before, raised, kFootReachInsetM);
            if (clamped.planar_xy_hit) {
                continue;
            }
            out.feet[leg].pos_body_m = clamped.pos_body_m;
            last_emitted_target_[index] = clamped.pos_body_m;
            have_last_emitted_target_[index] = true;
        }
    }

    if (const auto* reservation = wave_step ? wave_step->supportReservation() : nullptr) {
        const Vec3 omega = est.body_twist_state.twist_vel_radps.raw();
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (const auto& world = reservation->stance_world[leg]) {
                Vec3 anchor = *world;
                if (reservation->tracks_issued_height && issued_targets) {
                    const auto& geo = geometry_.legGeometry[leg];
                    const auto prior = LegFK{}.footInBodyFrame(issued_targets->leg_states[leg], geo);
                    anchor.z = measured_origin.z + (measured_rotation * prior.pos_body_m).z;
                }
                const Vec3 held = measured_rotation.transpose() * (anchor - measured_origin);
                if (reservation->tracks_issued_stance && issued_targets) {
                    const auto& geo = geometry_.legGeometry[leg];
                    const auto& issued = issued_targets->leg_states[leg];
                    const auto joints = LegIK::solveReachableFoot(FootTarget{held}, geo);
                    const auto travel = joints
                        ? swingJointTravelTime(issued, *joints, geo, walkSlewNoLoadFraction()) : std::nullopt;
                    if (!travel || *travel > command_dt_s + 1e-9) {
                        out.feet[leg] = LegFK{}.footInBodyFrame(issued, geo);
                        last_emitted_target_[leg] = out.feet[leg].pos_body_m;
                        have_last_emitted_target_[leg] = true;
                        continue;
                    }
                }
                out.feet[leg].pos_body_m = held;
                out.feet[leg].vel_body_mps = Vec3{} - est.body_twist_state.body_trans_mps.raw() -
                    Vec3{omega.y * held.z - omega.z * held.y, omega.z * held.x - omega.x * held.z,
                         omega.x * held.y - omega.y * held.x};
                last_emitted_target_[leg] = held;
                have_last_emitted_target_[leg] = true;
            }
        }
    }

    if (hold_receiver_load && !active_reservation->hold_prepared_receivers) {
        const unsigned receivers = active_reservation->primary_mask | active_reservation->standby_mask;
        double total_n = 0.0;
        unsigned count = 0;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (!(receivers & (1u << leg)) || !safety.leg_enabled[leg]) continue;
            total_n += wave_support_filtered_load_n_[leg];
            ++count;
        }
        if (count && total_n > 0.0) {
            // Keep lightly loaded receivers available to catch a transfer.
            // Half the equal share leaves the other half of the weight free
            // to follow the actual wrench distribution. Adjust world Z only.
            const double reserve_share = 0.5 / count;
            const Vec3 world_up = measured_rotation.transpose() * Vec3{0, 0, 1};
            for (int leg = 0; leg < kNumLegs; ++leg) {
                if (!(receivers & (1u << leg)) || !safety.leg_enabled[leg]) continue;
                const double deficit = std::max(0.0, reserve_share - wave_support_filtered_load_n_[leg] / total_n);
                const Vec3 before = out.feet[leg].pos_body_m;
                const Vec3 lowered = before - world_up * (contact_foot_response::kMaxTouchdownExtensionM * deficit);
                const auto target = foot_reachability::clampFootPositionAlongStroke(
                    geometry_.legGeometry[leg], &before, lowered, kFootReachInsetM);
                out.feet[leg].pos_body_m = target.pos_body_m;
                last_emitted_target_[leg] = target.pos_body_m;
            }
        }
    }

    if (raw_wave_contact) {
        for (int leg = 0; leg < kNumLegs; ++leg) {
            const auto& standby = wave_standby_feet_[leg];
            const auto* held = wave_step ? wave_step->supportReservation() : nullptr;
            if (held && held->tracks_issued_stance && held->stance_world[leg]) continue;
            if (!standby.finish_descent || !standby.start_us || standby.start_us > exchange_now ||
                !safety.leg_enabled[leg]) continue;
            const double elapsed = static_cast<double>(exchange_now - standby.start_us) * 1e-6;
            Vec3 world = standby.seed_world;
            world.z = std::min(standby.seed_world.z, standby.ground_world_z) -
                .002 * std::clamp(elapsed / .020, 0.0, 1.0);
            const Vec3 goal = measured_rotation.transpose() * (world - measured_origin);
            const auto& geo = geometry_.legGeometry[leg];
            const Vec3 prior = out.feet[leg].pos_body_m;
            const auto reachable = foot_reachability::clampFootPositionAlongStroke(geo, &prior, goal, kFootReachInsetM);
            out.feet[leg].pos_body_m = reachable.pos_body_m;
            out.feet[leg].vel_body_mps = {};
            last_emitted_target_[leg] = reachable.pos_body_m;
            have_last_emitted_target_[leg] = true;
        }
    }

    if (wave_load_feedback_enabled) {
        const auto* stance = wave_step ? wave_step->supportReservation() : nullptr;
        const bool owns_prepared_stance = stance && stance->tracks_issued_stance;
        const bool following_preparation = wave_following_booking_ &&
            wave_following_booking_->donor == wave_exchange_donor_;
        const bool preparing = wave_exchange_donor_ >= 0 &&
            (following_preparation || (wave_entry_booking && wave_entry_booking->donor == wave_exchange_donor_)) &&
            measured_handoff_.state() == MeasuredHandoffCoordinator::State::Preparing;
        if (vertical_departure && raw_wave_contact && wave_exchange_window_ && issued_targets &&
            wave_exchange_window_->contains(exchange_now) && !safety.inhibit_motion && !safety.torque_cut &&
            (owns_prepared_stance || preparing)) {
            auto& state = wave_load_feedback_;
            const auto booking = wave_exchange_window_->booked_us;
            if (state.booked_us != booking) state = {};
            const unsigned pool = state.receivers ? state.receivers : certified_load_receivers;
            std::array<std::optional<Vec3>, kNumLegs> feet{};
            std::array<Vec3, kNumLegs> previous{};
            const Vec3 origin = state.receivers ? state.origin_world : measured_origin;
            bool valid = pool != 0;
            for (int foot = 0; valid && foot < kNumLegs; ++foot) {
                if (!(pool & (1u << foot))) continue;
                const auto& quality = est.joint_state_quality[foot];
                valid = safety.leg_enabled[foot] && quality.position_valid &&
                    quality.source == JointStateSource::Simulated;
                if (!valid) break;
                const auto& geo = geometry_.legGeometry[foot];
                const Vec3 measured = LegFK{}.footInBodyFrame(est.leg_states[foot], geo).pos_body_m;
                previous[foot] = LegFK{}.footInBodyFrame(issued_targets->leg_states[foot], geo).pos_body_m;
                feet[foot] = measured_origin + measured_rotation * measured - origin;
            }
            if (valid && !state.receivers) {
                state.booked_us = booking;
                state.receivers = pool;
                state.origin_world = origin;
                for (int foot = 0; foot < kNumLegs; ++foot) {
                    if (!feet[foot]) continue;
                    const auto& p = *feet[foot];
                    state.wrench = state.wrench + Vec3{1.0, p.x, p.y} * wave_support_filtered_load_n_[foot];
                    state.issued_world[foot] = measured_origin + measured_rotation * previous[foot];
                    if (following_preparation && preparing) {
                        out.feet[foot] = FootTarget{previous[foot]};
                        last_emitted_target_[foot] = previous[foot];
                        have_last_emitted_target_[foot] = true;
                    }
                }
            } else if (valid && state.wrench.x > 0.0) {
                const auto loads = allocateWaveNormalLoads(feet, wave_support_filtered_load_n_,
                    state.wrench, kWaveSwingReleaseLoadN);
                if (loads) {
                    const auto inverse = measured_rotation.transpose();
                    // Keep the booked body XY while taking load off the
                    // donor. Command each stance increment from its last
                    // issued pose and continue to forecast the measured twist.
                    const Vec3 position_error = state.origin_world - measured_origin;
                    const Vec3 planar_step{position_error.x * command_dt_s / kLoadResponseS,
                                           position_error.y * command_dt_s / kLoadResponseS, 0.0};
                    const double limit = contact_foot_response::kMaxTouchdownExtensionM;
                    const double gain = command_dt_s / kLoadResponseS * limit / state.wrench.x;
                    unsigned applied = 0;
                    for (int foot = 0; foot < kNumLegs; ++foot) {
                        if (!feet[foot]) continue;
                        const auto& geo = geometry_.legGeometry[foot];
                        const auto& issued = issued_targets->leg_states[foot];
                        const Vec3 prior_world = measured_origin + measured_rotation * previous[foot];
                        const double last_z = prior_world.z;
                        Vec3 goal = following_preparation && preparing ? prior_world - planar_step
                            : measured_origin + measured_rotation * out.feet[foot].pos_body_m;
                        const double error_n = (*loads)[foot] - wave_support_filtered_load_n_[foot];
                        goal.z = std::clamp(last_z - gain * error_n,
                                            state.issued_world[foot].z - limit, state.issued_world[foot].z + limit);
                        const Vec3 body_goal = inverse * (goal - measured_origin);
                        const auto joints = LegIK::solveReachableFoot(FootTarget{body_goal}, geo);
                        const auto travel = joints
                            ? swingJointTravelTime(issued, *joints, geo, walkSlewNoLoadFraction()) : std::nullopt;
                        if (!travel || *travel > command_dt_s + 1e-9) {
                            if (following_preparation && preparing) {
                                out.feet[foot] = FootTarget{previous[foot]};
                                last_emitted_target_[foot] = previous[foot];
                                have_last_emitted_target_[foot] = true;
                            }
                            continue;
                        }
                        out.feet[foot] = FootTarget{body_goal, (body_goal - previous[foot]) * (1.0 / command_dt_s)};
                        last_emitted_target_[foot] = body_goal;
                        have_last_emitted_target_[foot] = true;
                        applied |= 1u << foot;
                    }
                    if (traceFootholdReach) {
                        std::fprintf(stderr, "[wave-stance-load-feedback] time_us=%llu donor=%d mask=%u applied=%u "
                            "target_n=%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                            static_cast<unsigned long long>(exchange_now), wave_exchange_donor_, pool, applied,
                            (*loads)[0], (*loads)[1], (*loads)[2], (*loads)[3], (*loads)[4], (*loads)[5]);
                    }
                }
            }
        } else {
            wave_load_feedback_ = {};
        }
    }

    if (wave_load_handback_receivers_) {
        if (!await_wave_transfer || !paired_sim_load || !issued_targets ||
            !(command_dt_s >= .001 && command_dt_s < .05) ||
            safety.inhibit_motion || safety.torque_cut || gait_clock_reversed) {
            wave_load_handback_receivers_ = 0;
        } else {
            const auto* stance = wave_step ? wave_step->supportReservation() : nullptr;
            for (int foot = 0; foot < kNumLegs; ++foot) {
                const unsigned bit = 1u << foot;
                if (!(wave_load_handback_receivers_ & bit)) continue;
                if (!safety.leg_enabled[foot] || (stance && stance->stance_world[foot]) ||
                    (wave_step && wave_step->active() && wave_step->leg() == foot) ||
                    !(gait.in_stance[foot] || gait.stability_hold_stance[foot] || waveSupportReserved(foot))) {
                    wave_load_handback_receivers_ &= ~bit;
                    continue;
                }

                const auto& geo = geometry_.legGeometry[foot];
                const auto& issued = issued_targets->leg_states[foot];
                const auto prior = LegFK{}.footInBodyFrame(issued, geo).pos_body_m;
                const auto requested = LegIK::solveReachableFoot(out.feet[foot], geo);
                const auto travel = requested
                    ? swingJointTravelTime(issued, *requested, geo, walkSlewNoLoadFraction()) : std::nullopt;
                if (travel && *travel <= command_dt_s + 1e-9) {
                    wave_load_handback_receivers_ &= ~bit;
                    continue;
                }
                // Carry each receiver toward the stance controller's target
                // from its last command with the same directional joint cap.
                LegState bounded = issued;
                if (travel) {
                    const double fraction = command_dt_s / *travel;
                    for (int joint = 0; joint < kJointsPerLeg; ++joint) {
                        auto& angle = bounded.joint_state[joint].pos_rad.value;
                        angle = std::lerp(angle, requested->joint_state[joint].pos_rad.value, fraction);
                    }
                }
                const Vec3 target = LegFK{}.footInBodyFrame(bounded, geo).pos_body_m;
                out.feet[foot] = FootTarget{target, (target - prior) * (1.0 / command_dt_s)};
                last_emitted_target_[foot] = target;
                have_last_emitted_target_[foot] = true;
            }
            if (traceFootholdReach) {
                std::fprintf(stderr, "[wave-load-handback] time_us=%llu mask=%u\n",
                    static_cast<unsigned long long>(exchange_now), wave_load_handback_receivers_);
            }
        }
    }

    return out;
}
