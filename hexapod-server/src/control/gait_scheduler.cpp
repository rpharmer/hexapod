#include "gait_scheduler.hpp"

#include "gait_params.hpp"
#include "geometry_config.hpp"
#include "leg_fk.hpp"
#include "motion_intent_utils.hpp"
#include "native_foot_tracking_screen.hpp"
#include "native_motion_tracking_screen.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace {

UnifiedGaitDescription walkEntryStance(const UnifiedGaitDescription& target) {
    // Start the gait blend from a stationary, all-stance description.  In particular, do not
    // start a tripod at phase 0.5: BodyController interprets that as mid-swing and generates a
    // discontinuous foot target immediately after STAND.
    UnifiedGaitDescription out = target;
    out.duty_factor = 0.94;
    out.phase_offset.fill(0.0);
    out.step_length_m = 0.0;
    out.swing_height_m = 0.0;
    const double hz = std::max(out.step_frequency_hz, 1e-6);
    out.stance_duration_s = out.duty_factor / hz;
    out.swing_duration_s = (1.0 - out.duty_factor) / hz;
    return out;
}

// Ordered replay bursts are 0.36 s. Starting Φ at 0 with ~0.9 Hz cadence never lets
// Group A cross duty, so only the 2-left/1-right tripod swings and the body crabs.
// Seed Φ far enough that both groups appear at the adaptive cadence, without a 2 Hz
// floor that starved the stance stroke. BodyController plants a new stance spell at
// φ=0 so this seed does not jump the feet to a mid-stroke target.
constexpr double kFirstStridePhaseSeed = 0.35;

/**
 * Load-aware phase hold. Leftover §3.15 measured planned-swing feet still in
 * contact for 30-64% of their swing and realised support of 4.2-4.5 feet
 * against 3.0 planned: cadence keeps advancing while the plant has not
 * executed the previous liftoff, so the next stance is scheduled onto a leg
 * that never left the ground. Slowing the stride integrator while a scheduled
 * swing is still loaded makes cadence a function of what the plant achieved.
 *
 * Early swing legitimately still touches, so the grace fraction ignores the
 * first quarter of swing. The hold reuses the governor's existing 0.25 cadence
 * floor rather than freezing, and it is budgeted to one swing duration so a
 * permanently loaded foot cannot deadlock the gait.
 */
constexpr double kLoadPhaseGraceFraction = 0.25;
constexpr double kLoadPhaseHoldScale = 0.25;
constexpr double kLoadPhaseMaxHoldFraction = 1.0;

bool loadAwarePhaseEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_WALK_LOAD_PHASE");
        return value != nullptr && value[0] != '\0' && std::string{value} != "0";
    }();
    return enabled;
}

bool waveInterleavedOrderEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_INTERLEAVE_SCREEN");
        return value != nullptr && std::string{value} == "1";
    }();
    return enabled;
}

bool rippleInterleavedOrderEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_RIPPLE_INTERLEAVE_SCREEN");
        return value != nullptr && std::string{value} == "1";
    }();
    return enabled;
}

bool measuredLiftClockEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_WAVE_MEASURED_LIFT_CLOCK");
        return value != nullptr && std::string{value} == "1";
    }();
    return enabled;
}

constexpr double kFootSphereRadiusM = 0.018;

constexpr std::array<double, kNumLegs> kInterleavedPhaseOffsets = {
    0.0, 3.0 / 6.0, 4.0 / 6.0, 1.0 / 6.0, 2.0 / 6.0, 5.0 / 6.0};

} // namespace

bool nativeGaitHandoffScreenEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_GAIT_HANDOFF_SCREEN");
        return value && value[0] == '1' && value[1] == '\0';
    }();
    return enabled;
}

bool nativeWaveReleaseClockEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_RELEASE_CLOCK");
        return value && value[0] == '1' && value[1] == '\0';
    }();
    return enabled;
}

namespace gait_scheduler_detail {

double measuredLiftClockScale(const bool screen_enabled,
                              const bool native_wave,
                              const double swing_tau,
                              const double measured_clearance_m,
                              const double stretch_age_s) {
    if (!screen_enabled || !native_wave) {
        return 1.0;
    }
    if (!(swing_tau < 0.40)) {
        return 1.0;
    }
    if (!(measured_clearance_m < 0.010)) {
        return 1.0;
    }
    if (!(stretch_age_s < 0.150)) {
        return 1.0;
    }
    return 0.5;
}

} // namespace gait_scheduler_detail

GaitScheduler::GaitScheduler(control_config::GaitConfig config)
    : config_(config) {}

double GaitScheduler::wrap01(const double x) const {
    return gaitWrap01(x);
}

bool GaitScheduler::adoptTripodTouchdown(const GaitState& scheduled, int landed_leg) {
    if (!committed_initialized_ || committed_gait_ != GaitType::TRIPOD || !was_walking_ ||
        !transition_start_us_.isZero() || scheduled.timestamp_us.value != last_update_us_.value ||
        landed_leg < 0 || landed_leg >= kNumLegs || scheduled.in_stance[landed_leg]) {
        return false;
    }
    const double phase = scheduled.phase[landed_leg];
    if (!(phase >= scheduled.duty_factor && phase < 1.0)) return false;
    phase_accum_ = wrap01(phase_accum_ + (1.0 - phase));
    drag_hold_s_ = 0.0;
    return true;
}

void GaitScheduler::reset() {
    phase_accum_ = 0.0;
    last_update_us_ = TimePointUs{};
    committed_gait_ = GaitType::TRIPOD;
    committed_initialized_ = false;
    transition_from_snap_ = UnifiedGaitDescription{};
    last_blended_ = UnifiedGaitDescription{};
    transition_start_us_ = TimePointUs{};
    have_last_blended_ = false;
    walk_entry_blend_ = false;
    transition_duration_s_ = config_.transition_blend_s;
    transition_delay_s_ = 0.0;
    finite_tripod_entry_ = false;
    wave_to_tripod_blend_ = false;
    previous_raw_phase_.fill(0.0);
    reverse_wrap_hold_.fill(false);
    was_walking_ = false;
    last_cmd_vx_mps_ = 0.0;
    last_cmd_vy_mps_ = 0.0;
    measured_lift_stretch_s_ = 0.0;
}

void GaitScheduler::debugRestore(const GaitState& gait) {
    phase_accum_ = gait.phase.empty() ? 0.0 : gait.phase[0];
    last_update_us_ = gait.timestamp_us;
    committed_gait_ = GaitType::TRIPOD;
    committed_initialized_ = true;
    have_last_blended_ = false;
    transition_start_us_ = {};
    walk_entry_blend_ = false;
    transition_duration_s_ = config_.transition_blend_s;
    transition_delay_s_ = 0.0;
    finite_tripod_entry_ = false;
    wave_to_tripod_blend_ = false;
    previous_raw_phase_.fill(0.0);
    reverse_wrap_hold_.fill(false);
    was_walking_ = true;
}

GaitState GaitScheduler::preview(const RobotState& est,
                                 const MotionIntent& intent,
                                 const SafetyState& safety,
                                 const BodyTwist& cmd_twist,
                                 const CommandGovernorState& governor) {
    return compute(est, intent, safety, cmd_twist, governor, false);
}

GaitState GaitScheduler::update(const RobotState& est,
                                const MotionIntent& intent,
                                const SafetyState& safety,
                                const BodyTwist& cmd_twist,
                                const CommandGovernorState& governor) {
    return compute(est, intent, safety, cmd_twist, governor, true);
}

GaitState GaitScheduler::compute(const RobotState& est,
                                 const MotionIntent& intent,
                                 const SafetyState& safety,
                                 const BodyTwist& cmd_twist,
                                 const CommandGovernorState& governor,
                                 const bool commit_state) {
    GaitState out{};
    const TimePointUs now = intent.timestamp_us.isZero() ? now_us() : intent.timestamp_us;
    out.timestamp_us = now;

    double phase_accum = phase_accum_;
    double drag_hold_s = drag_hold_s_;
    double measured_lift_stretch_s = measured_lift_stretch_s_;
    TimePointUs last_update_us = last_update_us_;
    GaitType committed_gait = committed_gait_;
    bool committed_initialized = committed_initialized_;
    UnifiedGaitDescription transition_from_snap = transition_from_snap_;
    UnifiedGaitDescription last_blended = last_blended_;
    TimePointUs transition_start_us = transition_start_us_;
    bool have_last_blended = have_last_blended_;
    bool walk_entry_blend = walk_entry_blend_;
    double transition_duration_s = transition_duration_s_;
    double transition_delay_s = transition_delay_s_;
    bool finite_tripod_entry = finite_tripod_entry_;
    bool wave_to_tripod_blend = wave_to_tripod_blend_;
    auto reverse_wrap_hold = reverse_wrap_hold_;
    bool was_walking = was_walking_;
    double last_cmd_vx_mps = last_cmd_vx_mps_;
    double last_cmd_vy_mps = last_cmd_vy_mps_;

    const bool walking =
        (intent.requested_mode == RobotMode::WALK) &&
        !safety.inhibit_motion &&
        !safety.torque_cut;

    if (!walking) {
        was_walking = false;
        drag_hold_s = 0.0;
        last_cmd_vx_mps = cmd_twist.linear_mps.x;
        last_cmd_vy_mps = cmd_twist.linear_mps.y;
        for (int i = 0; i < kNumLegs; ++i) {
            out.phase[i] = 0.0;
            out.in_stance[i] = true;
            out.phase_offset[static_cast<std::size_t>(i)] = 0.0;
            out.stability_hold_stance[static_cast<std::size_t>(i)] = false;
            out.support_liftoff_clearance_m[static_cast<std::size_t>(i)] = 0.0;
            out.support_liftoff_safe_to_lift[static_cast<std::size_t>(i)] = false;
        }
        out.duty_factor = 0.5;
        out.step_length_m = 0.06;
        out.swing_height_m = 0.03;
        out.stance_duration_s = 0.5;
        out.swing_duration_s = 0.5;
        out.stride_phase_rate_hz = FrequencyHz{1.0};
        out.swing_time_ease_01 = 1.0;
        out.static_stability_margin_m = 0.0;
        out.cmd_accel_body_x_mps2 = 0.0;
        out.cmd_accel_body_y_mps2 = 0.0;
        if (commit_state) {
            last_cmd_vx_mps_ = last_cmd_vx_mps;
            last_cmd_vy_mps_ = last_cmd_vy_mps;
            was_walking_ = was_walking;
            wave_to_tripod_blend_ = false;
            reverse_wrap_hold_.fill(false);
            drag_hold_s_ = drag_hold_s;
            last_update_us_ = out.timestamp_us;
        }
        return out;
    }

    if (last_update_us.isZero()) {
        last_update_us = now;
    }

    const DurationSec dt{static_cast<double>((now - last_update_us).value) * 1e-6};
    last_update_us = now;

    const PlanarMotionCommand cmd = planarMotionFromCommandTwist(cmd_twist);
    double cmd_ax = 0.0;
    double cmd_ay = 0.0;
    if (dt.value > 1e-9) {
        const double inv_dt = 1.0 / dt.value;
        cmd_ax = std::clamp((cmd.vx_mps - last_cmd_vx_mps) * inv_dt, -8.0, 8.0);
        cmd_ay = std::clamp((cmd.vy_mps - last_cmd_vy_mps) * inv_dt, -8.0, 8.0);
    }
    last_cmd_vx_mps = cmd.vx_mps;
    last_cmd_vy_mps = cmd.vy_mps;

    UnifiedGaitDescription target{};
    const auto yaw_normalization = (est.probabilistic_control.native_simulation_bundle||
        (nativeYawNormalizationSelected()&&nativeMotionPiSelected()&&nativeFootTrackingSelected()))&&nativeMotionTrackingEvidence(est)
        ? GaitYawNormalization::Dimensionless : GaitYawNormalization::LegacyRadiusWeighted;
    if (intent.gait == GaitType::TRIPOD) {
        target = buildAdaptiveTripodCrawlGait(cmd.vx_mps, cmd.vy_mps, cmd.yaw_rate_radps, cmd_ax, cmd_ay, config_,yaw_normalization);
    } else if (intent.gait == GaitType::RIPPLE) {
        target = buildAdaptiveRippleCrawlGait(cmd.vx_mps, cmd.vy_mps, cmd.yaw_rate_radps, cmd_ax, cmd_ay, config_,yaw_normalization);
        if (rippleInterleavedOrderEnabled() && est.probabilistic_control.native_simulation_bundle) {
            target.phase_offset = kInterleavedPhaseOffsets;
        }
    } else if (intent.gait == GaitType::WAVE) {
        target = buildAdaptiveWaveCrawlGait(cmd.vx_mps, cmd.vy_mps, cmd.yaw_rate_radps, cmd_ax, cmd_ay, config_,yaw_normalization);
        if (waveInterleavedOrderEnabled() && est.probabilistic_control.native_simulation_bundle) {
            // Alternate sides and longitudinal stations so two adjacent
            // swing slots leave a support polygon around the chassis centre.
            target.phase_offset = kInterleavedPhaseOffsets;
        }
    } else {
        target = buildTargetUnifiedGait(
            intent.gait, cmd.vx_mps, cmd.vy_mps, cmd.yaw_rate_radps, config_, cmd_ax, cmd_ay,yaw_normalization);
    }

    const bool handoff_screen = nativeGaitHandoffScreenEnabled() &&
        est.probabilistic_control.native_simulation_bundle;
    const bool walk_entry = !was_walking;
    if (walk_entry || !handoff_screen || now.value < last_update_us_.value) {
        reverse_wrap_hold.fill(false);
        wave_to_tripod_blend = false;
    }
    if (walk_entry) {
        // The scheduler is dormant in STAND.  Blend into WALK from a common all-stance phase,
        // just as we blend when changing gait types, to preserve foot-target continuity.
        // Planar bursts seed Φ so both tripods appear in 0.36 s. Yaw-dominant in-place
        // turns keep Φ=0. Use the intent command, not the slewed cmd_twist: loco-cmd
        // ramps yaw from 0, so the first STAND→WALK frame would otherwise look planar
        // and eat the counter-yaw stroke.
        const double intent_planar_mps =
            std::hypot(intent.cmd_vx_mps.value, intent.cmd_vy_mps.value);
        const double yaw_equiv_mps = std::abs(intent.cmd_yaw_radps.value) * 0.11;
        const bool yaw_dominant = yaw_equiv_mps > intent_planar_mps + 1e-6;
        phase_accum = yaw_dominant ? 0.0 : kFirstStridePhaseSeed;
        transition_from_snap = walkEntryStance(target);
        transition_start_us = now;
        have_last_blended = true;
        walk_entry_blend = true;
        finite_tripod_entry = handoff_screen && !yaw_dominant && intent_planar_mps > 1e-6 &&
            intent.gait == GaitType::TRIPOD;
    } else if (committed_initialized && intent.gait != committed_gait) {
        reverse_wrap_hold.fill(false);
        wave_to_tripod_blend = handoff_screen &&
            committed_gait == GaitType::WAVE && intent.gait == GaitType::TRIPOD;
        transition_from_snap = have_last_blended ? last_blended : target;
        transition_start_us = now;
        walk_entry_blend = false;
        finite_tripod_entry = false;
        transition_duration_s = config_.transition_blend_s;
        transition_delay_s = 0.0;
        if (handoff_screen) {
            if (intent.gait == GaitType::WAVE) {
                transition_duration_s += 0.080;
            } else if (intent.gait == GaitType::TRIPOD || intent.gait == GaitType::RIPPLE) {
                if (intent.gait == GaitType::TRIPOD && committed_gait == GaitType::WAVE) {
                    transition_duration_s *= 1.45;
                } else {
                    transition_duration_s *= 1.5;
                }
                if (intent.gait == GaitType::RIPPLE) transition_delay_s = 0.010;
            }
        }
    }
    if (!committed_initialized && !walk_entry) {
        transition_from_snap = target;
    }
    committed_gait = intent.gait;
    committed_initialized = true;
    was_walking = true;

    double alpha = 1.0;
    if (!transition_start_us.isZero()) {
        const double elapsed_s = static_cast<double>((now - transition_start_us).value) * 1e-6;
        const double blend_s = walk_entry_blend
            ? config_.walk_entry_blend_s
            : transition_duration_s;
        const double delay_s = walk_entry_blend ? 0.0 : transition_delay_s;
        alpha = std::clamp((elapsed_s - delay_s) / std::max(blend_s, 1e-4), 0.0, 1.0);
    }

    UnifiedGaitDescription blended =
        (alpha >= 1.0 - 1e-9) ? target : blendUnifiedGait(transition_from_snap, target, alpha);
    if (handoff_screen && finite_tripod_entry) {
        if (!transition_start_us.isZero()) {
            constexpr std::uint64_t kInitialSupportUs = 5'000;
            const auto elapsed = (now - transition_start_us).value;
            if (elapsed < kInitialSupportUs || governor.freeze_phase) {
                blended = transition_from_snap;
                phase_accum = 0.0;
                alpha = 0.0;
            } else {
                blended = target;
                phase_accum = 0.0;
                alpha = 1.0;
            }
        }
        if (alpha == 1.0 && !governor.freeze_phase) {
            constexpr double kOpeningSwingS = 0.300;
            if (phase_accum < 0.5) {
                blended.step_frequency_hz = std::max(blended.step_frequency_hz, 0.5 / kOpeningSwingS);
            } else {
                finite_tripod_entry = false;
            }
        }
    }
    if (alpha >= 1.0 - 1e-9) {
        transition_start_us = {};
    }

    last_blended = blended;
    have_last_blended = true;

    const double governor_cadence_scale =
        governor.freeze_phase ? 0.0 : std::clamp(governor.cadence_scale, 0.25, 1.0);
    const double governor_swing_floor_m = std::max(0.0, governor.swing_height_floor_m);
    const double step_hz =
        governor.freeze_phase ? 0.0 : std::max(blended.step_frequency_hz * governor_cadence_scale, 1e-6);
    out.stride_phase_rate_hz = FrequencyHz{step_hz};
    out.duty_factor = blended.duty_factor;
    out.step_length_m = blended.step_length_m;
    out.swing_height_m = std::max(blended.swing_height_m, governor_swing_floor_m);
    out.swing_time_ease_01 = blended.swing_time_ease;
    out.stance_duration_s = governor.freeze_phase ? 0.0 : out.duty_factor / step_hz;
    out.swing_duration_s = governor.freeze_phase ? 0.0 : (1.0 - out.duty_factor) / step_hz;
    out.phase_offset = blended.phase_offset;

    // Hold the stride integrator while a scheduled swing is still carrying load,
    // so the next stance is not scheduled onto a foot that never lifted.
    double load_phase_scale = 1.0;
    if (loadAwarePhaseEnabled() && !governor.freeze_phase) {
        const double duty = std::clamp(blended.duty_factor, 0.0, 1.0);
        const double swing_span = std::max(1.0 - duty, 1e-6);
        bool loaded_swing = false;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            const std::size_t leg_index = static_cast<std::size_t>(leg);
            const double p = wrap01(phase_accum + blended.phase_offset[leg_index]);
            if (p < duty) {
                continue;
            }
            const double swing_progress = (p - duty) / swing_span;
            if (swing_progress > kLoadPhaseGraceFraction && est.foot_contacts[leg_index]) {
                loaded_swing = true;
                break;
            }
        }
        const double budget_s = kLoadPhaseMaxHoldFraction * out.swing_duration_s;
        if (!loaded_swing) {
            drag_hold_s = 0.0;
        } else if (drag_hold_s < budget_s) {
            load_phase_scale = kLoadPhaseHoldScale;
            drag_hold_s += dt.value;
        }
    }

    double measured_lift_scale = 1.0;
    const bool native_wave = est.probabilistic_control.native_simulation_bundle
        && intent.gait == GaitType::WAVE;
    const bool pose_ok = est.has_body_twist_state
        && std::isfinite(est.body_twist_state.body_trans_m.z)
        && std::isfinite(est.body_twist_state.twist_pos_rad.x)
        && std::isfinite(est.body_twist_state.twist_pos_rad.y)
        && std::isfinite(est.body_twist_state.twist_pos_rad.z);
    if (measuredLiftClockEnabled() && native_wave && pose_ok && !governor.freeze_phase) {
        const Mat3 measured_rotation = Mat3::rotZ(est.body_twist_state.twist_pos_rad.z)
            * Mat3::rotY(est.body_twist_state.twist_pos_rad.y)
            * Mat3::rotX(est.body_twist_state.twist_pos_rad.x);
        const double duty = std::clamp(blended.duty_factor, 0.0, 1.0);
        const double swing_span = std::max(1.0 - duty, 1e-6);
        LegFK fk;
        const HexapodGeometry geometry = defaultHexapodGeometry();
        bool low_foot = false;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            const std::size_t leg_index = static_cast<std::size_t>(leg);
            const double p = wrap01(phase_accum + blended.phase_offset[leg_index]);
            if (p < duty) {
                continue;
            }
            const double tau = (p - duty) / swing_span;
            const Vec3 foot = fk.footInBodyFrame(
                est.leg_states[leg], geometry.legGeometry[leg]).pos_body_m.raw();
            const double clearance = est.body_twist_state.body_trans_m.z
                + (measured_rotation * foot).z - kFootSphereRadiusM;
            const double leg_scale = gait_scheduler_detail::measuredLiftClockScale(
                true, true, tau, clearance, measured_lift_stretch_s);
            measured_lift_scale = std::min(measured_lift_scale, leg_scale);
            if (tau < 0.40 && clearance < 0.010) {
                low_foot = true;
            }
        }
        if (low_foot) {
            measured_lift_stretch_s += std::max(0.0, dt.value);
        } else {
            measured_lift_stretch_s = 0.0;
        }
    } else {
        measured_lift_stretch_s = 0.0;
    }

    if (!governor.freeze_phase) {
        phase_accum = wrap01(phase_accum + dt.value * step_hz * load_phase_scale * measured_lift_scale);
    }

    static const bool trace_reverse_wrap = [] {
        const char* value = std::getenv("HEXAPOD_FOOTHOLD_REACH_TRACE");
        return value && value[0] != '\0' && value[0] != '0';
    }();
    std::array<double, kNumLegs> raw_phase{};
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const double off = blended.phase_offset[static_cast<std::size_t>(leg)];
        const double p = wrap01(phase_accum + off);
        raw_phase[leg] = p;
        const bool in_stance = p < blended.duty_factor;
        const double previous = previous_raw_phase_[leg];
        // The blend can move a planted foot backward through phase zero.
        // Keep stance until the raw schedule returns to stance, so the
        // next launch comes from a forward crossing of the duty boundary.
        const bool reverse_wrap = wave_to_tripod_blend && alpha < 1.0 &&
            previous < last_blended_.duty_factor && p - previous > 0.5;
        reverse_wrap_hold[leg] = !in_stance && (reverse_wrap_hold[leg] || reverse_wrap);
        if (commit_state && reverse_wrap && !in_stance && trace_reverse_wrap) {
            std::fprintf(stderr, "[tripod-reverse-wrap] time_us=%llu leg=%d prior=%.9f scheduled=%.9f\n",
                static_cast<unsigned long long>(now.value), leg, previous, p);
        }
        out.phase[leg] = reverse_wrap_hold[leg] ? 0.0 : p;
        out.in_stance[leg] = in_stance || reverse_wrap_hold[leg];
        out.stability_hold_stance[static_cast<std::size_t>(leg)] = false;
        out.support_liftoff_clearance_m[static_cast<std::size_t>(leg)] = 0.0;
        out.support_liftoff_safe_to_lift[static_cast<std::size_t>(leg)] = false;
    }
    out.static_stability_margin_m = 0.0;
    out.cmd_accel_body_x_mps2 = cmd_ax;
    out.cmd_accel_body_y_mps2 = cmd_ay;

    if (commit_state) {
        phase_accum_ = phase_accum;
        drag_hold_s_ = drag_hold_s;
        measured_lift_stretch_s_ = measured_lift_stretch_s;
        last_update_us_ = last_update_us;
        committed_gait_ = committed_gait;
        committed_initialized_ = committed_initialized;
        transition_from_snap_ = transition_from_snap;
        last_blended_ = last_blended;
        transition_start_us_ = transition_start_us;
        have_last_blended_ = have_last_blended;
        walk_entry_blend_ = walk_entry_blend;
        transition_duration_s_ = transition_duration_s;
        transition_delay_s_ = transition_delay_s;
        finite_tripod_entry_ = finite_tripod_entry;
        wave_to_tripod_blend_ = wave_to_tripod_blend && alpha < 1.0;
        previous_raw_phase_ = raw_phase;
        reverse_wrap_hold_ = reverse_wrap_hold;
        was_walking_ = was_walking;
        last_cmd_vx_mps_ = last_cmd_vx_mps;
        last_cmd_vy_mps_ = last_cmd_vy_mps;
    }

    return out;
}
