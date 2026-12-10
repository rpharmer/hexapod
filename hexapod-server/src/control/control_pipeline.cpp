#include "control_pipeline.hpp"

#include "geometry_config.hpp"
#include "foot_reachability.hpp"
#include "hexapod_dynamics_constants.hpp"
#include "joint_angle_gravity_feedforward.hpp"
#include "leg_fk.hpp"
#include "leg_ik.hpp"
#include "locomotion_command.hpp"
#include "motion_intent_utils.hpp"
#include "native_foot_tracking_screen.hpp"
#include "requested_motion_change.hpp"
#include "servo_dynamics_clamp.hpp"
#include "support_assessment.hpp"
#include "support_exchange_preview.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string>
#include <string_view>

void InPlaceTurnHold::apply(const RobotState& estimated, const MotionIntent& intent,
                           BodyTwist& command, bool enabled) {
    const auto planar = planarMotionCommand(intent);
    const Vec3 position = estimated.body_twist_state.body_trans_m;
    const double yaw = estimated.body_twist_state.twist_pos_rad.z;
    // Do not anchor an intentional arc/translation, even if yaw dominates.
    if (!enabled || intent.requested_mode != RobotMode::WALK
        || !estimated.bus_ok || !estimated.has_body_twist_state
        || !std::isfinite(planar.vx_mps) || !std::isfinite(planar.vy_mps)
        || !std::isfinite(planar.yaw_rate_radps)
        || std::hypot(planar.vx_mps, planar.vy_mps) > 1e-6
        || std::abs(planar.yaw_rate_radps) * .11 <= 1e-6
        || !std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(yaw)) {
        reset();
        return;
    }
    if (!valid_) { origin_ = position; valid_ = true; return; }
    const double dx = position.x-origin_.x, dy = position.y-origin_.y;
    const double c = std::cos(yaw), s = std::sin(yaw);
    double vx = -.20*(c*dx+s*dy), vy = -.20*(-s*dx+c*dy);
    const double speed = std::hypot(vx, vy);
    if (speed > .03) { vx *= .03/speed; vy *= .03/speed; }
    command.linear_mps.x += vx;
    command.linear_mps.y += vy;
}

ControlPipeline::ControlPipeline(control_config::GaitConfig gait_config,
                                 control_config::LocomotionCommandConfig loco_config,
                                 control_config::SafetyConfig safety_config,
                                 control_config::CommandGovernorConfig governor_config,
                                 control_config::FootTerrainConfig foot_terrain_config,
                                 control_config::GravityFeedforwardConfig gravity_feedforward_config,
                                 control_config::LocomotionRedesignConfig locomotion_redesign_config,
                                 runtime_resource_monitoring::Profiler* profiler,
                                 bool absolute_position_feedback)
    : profiler_(profiler),
      command_governor_(governor_config, safety_config),
      gait_(gait_config),
      loco_cmd_(loco_config),
      body_(gait_config, foot_terrain_config, loco_config),
      gravity_feedforward_(gravity_feedforward_config),
      locomotion_redesign_(locomotion_redesign_config),
      absolute_position_feedback_(absolute_position_feedback) {}

void ControlPipeline::reset() {
    command_governor_.reset();
    gait_.reset();
    loco_cmd_.reset();
    locomotion_stability_.reset();
    body_.reset();
    resetJointAngleGravityFeedforwardState();
    last_gait_state_ = GaitState{};
    have_last_gait_state_ = false;
    held_wave_releases_.fill({});
    previous_release_gait_.reset();
    ripple_to_wave_release_start_ = {};
    previous_reservation_gait_.reset();
    wave_reservation_.reset();
    wave_reservation_entry_ = false;
    wave_reservation_tick_us_ = 0;
    wave_step_ = {};
    wave_step_previous_gait_.reset();
    wave_step_admit_ = false;
    wave_handoff_ = {};
    wave_entry_preparation_ = {};
    contact_wave_fallback_ = {};
    issued_wave_flights_.fill({});
    outgoing_wave_intent_.reset();
    wave_restart_after_stop_ = false;
    wave_opening_return_after_stop_ = false;
    wave_opening_return_traction_until_us_ = 0;
    ordinary_wave_releases_.fill(OrdinaryWaveRelease::Scheduled);
    contact_referenced_landing_us_ = 0;
    tripod_entry_body_height_m_.reset();
    outgoing_wave_height_m_.reset();
    tripod_height_descend_after_us_ = 0;
    last_wave_motion_preview_us_ = 0;
    wave_step_finished_.fill(false);
    wave_step_deferred_.fill(false);
    ordinary_wave_steps_ = {};
    turn_hold_.reset();
    tripod_exchange_.reset();
    have_tripod_exchange_cmd_ = false;
    previous_exchange_cmd_vx_ = 0.0;
    previous_exchange_cmd_vy_ = 0.0;
    previous_exchange_cmd_yaw_ = 0.0;
    previous_commanded_stop_ = false;
}

namespace {

bool tripodBoundedReturnEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_TRIPOD_BOUNDED_RETURN");
        return value && std::string_view(value) == "1";
    }();
    return enabled;
}

bool inPlaceTurnHoldEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_TURN_INPLACE_HOLD");
        return value == nullptr || std::string{value} != "0";
    }();
    return enabled;
}

} // namespace

void ControlPipeline::applyInPlaceTurnTranslationHold(const RobotState& estimated,
                                                      const MotionIntent& intent,
                                                      BodyTwist& cmd_twist) {
    turn_hold_.apply(estimated, intent, cmd_twist,
                     absolute_position_feedback_ && inPlaceTurnHoldEnabled());
}

void ControlPipeline::debugRestoreGaitHistory(const GaitState& gait) {
    last_gait_state_ = gait;
    have_last_gait_state_ = true;
    gait_.debugRestore(gait);
    command_governor_.reset();
}

const control_config::CommandGovernorConfig& ControlPipeline::commandGovernorConfig() const {
    return command_governor_.config();
}

void ControlPipeline::applyHeldWaveReleaseClock(
    const RobotState& estimated, const MotionIntent& intent, const SafetyState& safety,
    const TimePointUs clock, const double control_dt_s, const bool walking,
    const bool phase_frozen, GaitState& gait) {
    if (!nativeWaveReleaseClockEnabled() || !nativeGaitHandoffScreenEnabled() ||
        !estimated.probabilistic_control.native_simulation_bundle) {
        return;
    }

    if (!walking || intent.gait != GaitType::WAVE) {
        ripple_to_wave_release_start_ = {};
        held_wave_releases_.fill({});
    } else if (previous_release_gait_ == GaitType::RIPPLE) {
        ripple_to_wave_release_start_ = clock;
    }
    previous_release_gait_ = walking ? std::optional{intent.gait} : std::nullopt;
    if (ripple_to_wave_release_start_.isZero()) {
        return;
    }
    if (phase_frozen || clock.value < ripple_to_wave_release_start_.value ||
        !(control_dt_s > 0.0 && control_dt_s < 0.05)) {
        ripple_to_wave_release_start_ = {};
        held_wave_releases_.fill({});
        return;
    }

    const double duty = gait.duty_factor;
    const double swing_span = 1.0 - duty;
    if (!(swing_span > 0.0 && swing_span < 1.0)) {
        return;
    }
    // Simulation screen. Admit late in the RIPPLE-to-WAVE blend and keep a
    // minimum travel budget for the more compressed, settled WAVE swing.
    constexpr std::uint64_t kHandoffWindowUs = 800'000;
    constexpr std::uint64_t kMaxWaitUs = 80'000;
    constexpr double kLateBlendDuty = 0.768;
    constexpr double kSettledWaveDuty = 0.80;
    constexpr double kBlendingReserveS = 0.120;
    constexpr double kSettledReserveS = 0.142;
    constexpr double kServoResponseS = 1.0 / hexapod_dynamics::kServoOmegaN;
    const auto wave_age_us = clock.value - ripple_to_wave_release_start_.value;
    const bool may_admit = wave_age_us <= kHandoffWindowUs && duty >= kLateBlendDuty;
    static const bool trace = [] {
        const char* value = std::getenv("HEXAPOD_FOOTHOLD_REACH_TRACE");
        return value && std::string_view(value) == "1";
    }();
    for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
        auto& slot = held_wave_releases_[leg];
        const bool safe = gait.support_liftoff_safe_to_lift[leg];
        const bool planned_stance = gait.in_stance[leg];
        if (!safety.leg_enabled[leg] || clock.value < slot.hold_us || clock.value < slot.release_us ||
            (slot.release_us == 0 && (!estimated.foot_contacts[leg] || planned_stance))) {
            slot = {};
            continue;
        }

        const bool hold_ended = have_last_gait_state_ && !last_gait_state_.in_stance[leg] &&
            last_gait_state_.stability_hold_stance[leg] && !gait.stability_hold_stance[leg];
        if (slot.hold_us == 0 && may_admit && hold_ended && !safe) {
            const double remaining_s = (1.0 - gait.phase[leg]) / swing_span * gait.swing_duration_s;
            const double reserve_s = duty >= kSettledWaveDuty ? kSettledReserveS : kBlendingReserveS;
            if (std::isfinite(remaining_s) && remaining_s >= reserve_s) {
                slot.hold_us = clock.value;
                slot.swing_s = std::ceil(remaining_s / control_dt_s + 1.0) * control_dt_s;
                if (trace) {
                    std::fprintf(stderr, "[wave-release-clock] hold_us=%llu leg=%zu swing_ms=%.3f\n",
                        static_cast<unsigned long long>(clock.value), leg, slot.swing_s * 1000.0);
                }
            }
        }
        // Retiming an authorized release also gives the foot a full ascent
        // when earlier ticks spent a large part of a short slot in stance.
        if (slot.hold_us == 0 && hold_ended && safe &&
            wave_age_us > kHandoffWindowUs && duty >= kSettledWaveDuty) {
            const double used_s = (gait.phase[leg] - duty) / swing_span * gait.swing_duration_s;
            const double remaining_s = gait.swing_duration_s - used_s;
            if (used_s >= 1.5 * kServoResponseS &&
                remaining_s >= 3.0 * kServoResponseS && remaining_s <= 4.0 * kServoResponseS) {
                slot.hold_us = clock.value;
                slot.release_us = clock.value;
                slot.swing_s = std::ceil((remaining_s + 0.5 * kServoResponseS) / control_dt_s) * control_dt_s;
                if (trace) {
                    std::fprintf(stderr, "[wave-release-clock] ready_us=%llu leg=%zu available_ms=%.3f swing_ms=%.3f\n",
                        static_cast<unsigned long long>(clock.value), leg,
                        remaining_s * 1000.0, slot.swing_s * 1000.0);
                }
            }
        }
        if (slot.hold_us == 0) {
            continue;
        }

        // Window expiry is not support authorization. Preserve the foot's
        // stance kinematics until the live polygon accepts its release. Once
        // the wait budget expires keep the foot planted until its next stance.
        if (slot.release_us == 0 && safe && clock.value - slot.hold_us <= kMaxWaitUs) {
            slot.release_us = clock.value;
            if (trace) {
                std::fprintf(stderr, "[wave-release-clock] release_us=%llu leg=%zu\n",
                    static_cast<unsigned long long>(clock.value), leg);
            }
        }
        const double elapsed_s = slot.release_us != 0 ? (clock.value - slot.release_us) * 1e-6 : 0.0;
        if (slot.release_us != 0 && elapsed_s >= slot.swing_s) {
            slot = {};
            continue;
        }

        // Keep the other legs' phase and lift decisions. This clock changes the
        // foot trajectory consumed below, including its stance re-entry.
        const double tau = std::clamp((elapsed_s + control_dt_s) / slot.swing_s, 0.0001, 0.999);
        gait.phase[leg] = duty + swing_span * tau;
        gait.in_stance[leg] = false;
        if (slot.release_us == 0) {
            gait.stability_hold_stance[leg] = true;
        }
    }
}

void ControlPipeline::applyOrdinaryWaveReleaseGate(const RobotState& estimated, const SafetyState& safety,
                                                       TimePointUs command_clock, bool enabled, bool trace_steps,
                                                       GaitState& gait) {
    if (!enabled) {
        ordinary_wave_releases_.fill(OrdinaryWaveRelease::Scheduled);
        return;
    }
    const auto trace = [&](int leg, const char* action) {
        if (trace_steps) std::fprintf(stderr, "[wave-ordinary-release] time_us=%llu leg=%d action=%s\n",
            static_cast<unsigned long long>(command_clock.value), leg, action);
    };
    // Wait on the ordinary slot without requesting a fitted exchange.
    // A fitted exchange with existing ownership keeps its own deadline.
    for (int leg = 0; leg < kNumLegs; ++leg) {
        auto& departure = ordinary_wave_releases_[leg];
        if (gait.in_stance[leg] || !safety.leg_enabled[leg] ||
            (wave_step_.active() && wave_step_.leg() == leg) ||
            body_.waveReleasePending(leg) || wave_step_deferred_[leg]) {
            departure = OrdinaryWaveRelease::Scheduled;
            continue;
        }
        const bool safe = gait.support_liftoff_safe_to_lift[leg];
        if (departure == OrdinaryWaveRelease::Scheduled && !safe && have_last_gait_state_ &&
            !last_gait_state_.in_stance[leg] && last_gait_state_.stability_hold_stance[leg] &&
            !gait.stability_hold_stance[leg] && body_.emittedStance(leg) &&
            estimated.foot_contacts[leg]) {
            departure = OrdinaryWaveRelease::Waiting;
            trace(leg, "wait");
        }
        if (departure == OrdinaryWaveRelease::Waiting) {
            const double remaining_s = (1.0 - gait.phase[leg]) * gait.swing_duration_s /
                (1.0 - gait.duty_factor);
            if (!(remaining_s >= waveSwingActuatorBudgetS())) {
                departure = OrdinaryWaveRelease::Cancelled;
                trace(leg, "cancel");
            } else if (safe && !gait.stability_hold_stance[leg]) {
                departure = OrdinaryWaveRelease::Scheduled;
                trace(leg, "authorize");
            }
        }
        if (departure == OrdinaryWaveRelease::Cancelled) {
            gait.in_stance[leg] = true;
            gait.phase[leg] = 0.0;
        }
        if (departure != OrdinaryWaveRelease::Scheduled) gait.stability_hold_stance[leg] = true;
    }
}

void ControlPipeline::applyWaveReplacementReservation(
    const RobotState& estimated, const MotionIntent& intent, const SafetyState& safety,
    const TimePointUs clock, double dt_s, bool walking, GaitState& gait) {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_SLOT_RESERVATION");
        return value && std::string_view(value) == "1";
    }();
    if (!enabled) return;
    static const bool protectSlot = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_SLOT_PROTECT_DEPARTURES");
        return value && std::string_view(value) == "1";
    }();
    static const bool trace = [] {
        const char* value = std::getenv("HEXAPOD_FOOTHOLD_REACH_TRACE");
        return value && std::string_view(value) == "1";
    }();
    const auto finish = [&](const char* reason) {
        if (wave_reservation_ && trace) {
            std::fprintf(stderr, "[wave-slot-end] time_us=%llu leg=%d start_us=%llu reason=%s\n",
                static_cast<unsigned long long>(clock.value), wave_reservation_->leg,
                static_cast<unsigned long long>(wave_reservation_->start_us), reason);
        }
        wave_reservation_.reset();
    };
    const auto previous_tick = wave_reservation_tick_us_;
    wave_reservation_tick_us_ = clock.value;
    const bool forward = previous_tick < clock.value && dt_s >= .001 && dt_s < .05 &&
        (!previous_tick || clock.value - previous_tick <= std::ceil(dt_s * 1e6));
    if (!walking || !forward || intent.gait != GaitType::WAVE) {
        finish("inactive");
        wave_reservation_entry_ = false;
        previous_reservation_gait_ = walking && forward ? std::optional{intent.gait} : std::nullopt;
        return;
    }
    if (previous_reservation_gait_ != GaitType::WAVE) {
        wave_reservation_entry_ = previous_reservation_gait_ == GaitType::TRIPOD;
    }
    previous_reservation_gait_ = intent.gait;
    if (!wave_reservation_entry_) return;

    const double duty = gait.duty_factor;
    if (!(duty > 0.0 && duty < 1.0) || gait.stride_phase_rate_hz.value <= 0.0) {
        finish("invalid_clock");
        return;
    }
    const auto claims = body_.waveSwingSlotClaims();
    const auto supported = [&](int leg, const GaitState& schedule) {
        if (!safety.leg_enabled[leg] || !schedule.support_liftoff_safe_to_lift[leg] ||
            schedule.stability_hold_stance[leg] || !estimated.has_body_twist_state) return false;
        const double tilt = std::hypot(estimated.body_twist_state.twist_pos_rad.x,
                                       estimated.body_twist_state.twist_pos_rad.y);
        if (!(tilt <= .20)) return false;
        auto support = assessSupportState(estimated, intent, schedule, geometry_config::activeHexapodGeometry(), safety);
        if (!support.observations_available) return false;
        for (int index = 0; index < kNumLegs; ++index) {
            const auto& quality = estimated.joint_state_quality[index];
            support.effective_support[index] = index != leg && safety.leg_enabled[index] &&
                estimated.foot_contacts[index] && quality.position_valid &&
                quality.source == JointStateSource::Simulated &&
                (schedule.in_stance[index] || schedule.stability_hold_stance[index]) &&
                (last_gait_state_.in_stance[index] || last_gait_state_.stability_hold_stance[index]);
        }
        const LocomotionStabilityConfig policy{};
        const double margin = policy.min_margin_required_m + std::clamp(.04 * tilt, 0.0, .05);
        return std::count(support.effective_support.begin(), support.effective_support.end(), true) >= 3 &&
            supportPolygonClearanceExcludingLeg(support, leg, margin, policy.support_inset_m) >= 0.0;
    };

    if (wave_reservation_ && clock.value >= wave_reservation_->deadline_us) {
        finish("deadline");
    }
    if (wave_reservation_ && claims[wave_reservation_->leg].start_us != wave_reservation_->start_us) {
        finish("claim_ended");
    }
    if (!wave_reservation_) {
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (!previous_tick || claims[leg].start_us != previous_tick) continue;
            wave_reservation_ = WaveSwingReservation::book(
                leg, claims[leg], clock.value, dt_s, supported(leg, gait));
            if (trace) {
                std::fprintf(stderr, "[wave-slot-book] start_us=%llu leg=%d duration_ms=%.3f granted=%d\n",
                    static_cast<unsigned long long>(claims[leg].start_us), leg,
                    claims[leg].duration_s * 1000.0, static_cast<int>(wave_reservation_.has_value()));
            }
            if (wave_reservation_) break;
        }
    }
    if (!wave_reservation_) return;
    const int leg = wave_reservation_->leg;
    GaitState protected_schedule = gait;
    if (protectSlot) {
        for (int next = 0; next < kNumLegs; ++next) {
            if (next != leg && safety.leg_enabled[next] && estimated.foot_contacts[next] &&
                !gait.in_stance[next] && !gait.stability_hold_stance[next] &&
                (last_gait_state_.in_stance[next] || last_gait_state_.stability_hold_stance[next])) {
                protected_schedule.stability_hold_stance[next] = true;
                protected_schedule.support_liftoff_safe_to_lift[next] = false;
            }
        }
    }
    const auto phase = wave_reservation_->phase(clock.value, dt_s, supported(leg, protected_schedule));
    if (!phase) {
        finish("support");
        return;
    }
    if (trace && gait.in_stance[leg] && !last_gait_state_.in_stance[leg]) {
        std::fprintf(stderr, "[wave-slot-extend] time_us=%llu leg=%d deadline_us=%llu\n",
            static_cast<unsigned long long>(clock.value), leg,
            static_cast<unsigned long long>(wave_reservation_->deadline_us));
    }
    if (trace && protectSlot) {
        for (int next = 0; next < kNumLegs; ++next) {
            if (protected_schedule.stability_hold_stance[next] && !gait.stability_hold_stance[next]) {
                std::fprintf(stderr, "[wave-slot-protect] time_us=%llu leg=%d held=%d\n",
                    static_cast<unsigned long long>(clock.value), leg, next);
            }
        }
    }
    gait = protected_schedule;
    gait.phase[leg] = duty + (1.0 - duty) * *phase;
    gait.in_stance[leg] = false;
}

PipelineStepResult ControlPipeline::runStep(const RobotState& estimated,
                                            const MotionIntent& requested_intent,
                                            const SafetyState& safety_state,
                                            bool bus_ok,
                                            uint64_t loop_counter,
                                            const LocalMapSnapshot* terrain_snapshot,
                                            double control_dt_s,
                                            const JointTargets* issued_targets,
                                            const RobotState* raw_sim_sample) {
    const auto pipeline_scope =
        profiler_ ? profiler_->scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::ControlPipeline))
                  : runtime_resource_monitoring::Profiler::Scope{};

    RobotMode active_mode = requested_intent.requested_mode;
    if (safety_state.active_fault != FaultCode::NONE) {
        active_mode = RobotMode::FAULT;
    }

    const auto stamp = requested_intent.timestamp_us.isZero()
        ? estimated.timestamp_us.value : requested_intent.timestamp_us.value;
    const bool stage_safe = active_mode == RobotMode::WALK && bus_ok && estimated.valid && estimated.bus_ok &&
        estimated.probabilistic_control.native_simulation_bundle &&
        !safety_state.inhibit_motion && !safety_state.torque_cut;
    static const bool contact_wave_enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_CONTACT_WAVE_FALLBACK");
        return value && std::string_view(value) == "1";
    }();
    static const bool contact_wave_owned_steps = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_CONTACT_WAVE_OWNED_STEPS");
        return value && std::string_view(value) == "1";
    }();
    static const bool pending_wave_capture = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_PENDING_WAVE_CAPTURE");
        return value && std::string_view(value) == "1";
    }();
    const bool capture_enabled = pending_wave_capture && contact_wave_owned_steps;
    static const bool feedback_brake_requested = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_PENDING_WAVE_BRAKE_ONLY");
        return value && std::string_view(value) == "1";
    }();
    static const bool reacquired_lifts_requested = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_REACQUIRED_LIFTS");
        return value && std::string_view(value) == "1";
    }();
    const bool feedback_brake = capture_enabled && (feedback_brake_requested || reacquired_lifts_requested);
    static const bool approach_brake_requested = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_APPROACH_BRAKE");
        return value && std::string_view(value) == "1";
    }();
    const bool approach_brake = feedback_brake && approach_brake_requested;
    static const bool owned_approach_return = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_OWNED_APPROACH_RETURN");
        return value && std::string_view(value) == "1";
    }();
    const bool approach_flight_tracking = owned_approach_return && approach_brake && stage_safe;
    const bool approach_contact_fresh = approach_flight_tracking && raw_sim_sample &&
        raw_sim_sample->valid && raw_sim_sample->bus_ok && estimated.sample_id != 0 &&
        raw_sim_sample->sample_id == estimated.sample_id &&
        raw_sim_sample->has_foot_contact_observation && raw_sim_sample->has_foot_normal_impulse;
    unsigned previously_issued_stance = 0;
    if (owned_approach_return) {
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (body_.emittedStance(leg)) previously_issued_stance |= 1u << leg;
            auto& flight = issued_wave_flights_[leg];
            if (!approach_flight_tracking || !safety_state.leg_enabled[leg] || body_.emittedStance(leg)) {
                flight = {};
                continue;
            }
            if (!flight.deadline_us || estimated.sample_id <= flight.sample_id) continue;
            const bool clear = approach_contact_fresh &&
                (raw_sim_sample->foot_plane_clearance_valid_mask & (1u << leg)) &&
                !raw_sim_sample->foot_contacts[leg] && raw_sim_sample->foot_plane_clearance_m[leg] >= .002;
            flight.clear_samples = clear ? (flight.sample_id + 1 == estimated.sample_id
                ? std::min(2u, flight.clear_samples + 1) : 1u) : 0u;
            flight.sample_id = estimated.sample_id;
        }
    }
    static const bool quiet_hold_requested = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_QUIET_HOLD");
        return value && std::string_view(value) == "1";
    }();
    const bool quiet_hold = approach_brake && quiet_hold_requested;
    const bool reacquired_lifts = quiet_hold && reacquired_lifts_requested && !feedback_brake_requested;
    static const bool restore_lift_stance_requested = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_RESTORE_LIFT_STANCE");
        return value && std::string_view(value) == "1";
    }();
    const bool restore_lift_stance = reacquired_lifts && restore_lift_stance_requested;
    static const bool recover_grounded_reach_requested = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_GROUNDED_REACH");
        return value && std::string_view(value) == "1";
    }();
    const bool recover_grounded_reach = restore_lift_stance && recover_grounded_reach_requested;
    static const bool prepare_lift_support_requested = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_PREPARE_LIFT_SUPPORT");
        return value && std::string_view(value) == "1";
    }();
    const bool prepare_lift_support = recover_grounded_reach && prepare_lift_support_requested;
    static const bool receiver_dwell_requested = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_RECEIVER_DWELL");
        return value && std::string_view(value) == "1";
    }();
    auto& fallback = contact_wave_fallback_;
    const bool requested_tripod = contact_wave_enabled && waveSupportExchangeEnabled() &&
        (estimated.probabilistic_control.native_simulation_bundle || fallback.active) &&
        requested_intent.requested_mode == RobotMode::WALK && requested_intent.gait == GaitType::TRIPOD;
    if (!requested_tripod) {
        fallback = {};
        if (capture_enabled && stage_safe && requested_intent.gait == GaitType::WAVE) {
            outgoing_wave_intent_ = requested_intent;
        } else {
            outgoing_wave_intent_.reset();
        }
    } else if (!fallback.active && wave_step_previous_gait_ == GaitType::WAVE) {
        fallback.active = true;
        fallback.queued_us = stamp;
        if (approach_brake) {
            fallback.approach_cycle_s = std::clamp(last_gait_state_.stance_duration_s +
                last_gait_state_.swing_duration_s, 0.0, 5.0);
        }
    }
    const bool capture_pending = fallback.active && capture_enabled && outgoing_wave_intent_.has_value();
    const bool receiver_dwell = prepare_lift_support && receiver_dwell_requested &&
        fallback.first_lift_support && std::popcount(fallback.completed_legs) == 1;
    constexpr double kCaptureResponseS = 2.0 / hexapod_dynamics::kServoOmegaN;
    constexpr double kCapturePathS = 3.0 * kCaptureResponseS;
    constexpr double kDrainLimitS = WaveStepExecutor::kMaximumSwingS + WaveStepExecutor::kLandingGraceS;
    std::array<std::optional<FootTarget>, kNumLegs> capture_stance{};
    std::uint64_t capture_candidates = 0;
    std::uint64_t capture_load_triangles = 0;
    std::uint64_t capture_ready_triangles = 0;
    double approach_accel_budget_mps2 = 0.0;
    double approach_toe_speed_mps = 0.0;
    bool approaching_stance = false;
    std::uint64_t sustained_triangles = 0;
    MotionIntent fallback_intent;
    double fallback_scale = 0.0;
    bool restart_fallback_wave = false;
    std::uint64_t confirmed_support = 0;
    std::uint64_t confirmed_approach_support = 0;
    unsigned released_legs = 0;
    bool settled_support = false;
    const bool restoring_stance = fallback.stance_return.has_value();
    bool adjusting_stance = false;
    double reach_drop_step_m = 0.0;
    unsigned reach_receivers = 0;
    double backup_preload_step_m = 0.0;
    double backup_planar_step_m = 0.0;
    int backup_preload_leg = -1;
    if (fallback.active) {
        fallback_intent = requested_intent;
        fallback_intent.gait = GaitType::WAVE;
        const auto& pose = estimated.body_twist_state;
        unsigned loaded = 0;
        std::uint64_t restore_support = 0;
        std::uint64_t reach_candidates = 0;
        double backup_preload_m = 0.0;
        Vec3 planar_direction_world{};
        double planar_limit_m = 0.0;
        int extended_receiver = -1;
        const bool valid = stage_safe && raw_sim_sample && raw_sim_sample->valid && raw_sim_sample->bus_ok &&
            estimated.sample_id && raw_sim_sample->sample_id == estimated.sample_id &&
            raw_sim_sample->has_foot_contact_observation && raw_sim_sample->has_foot_normal_impulse &&
            estimated.has_body_twist_state && control_dt_s >= .001 && control_dt_s < .05 &&
            std::isfinite(pose.twist_pos_rad.z) &&
            std::hypot(pose.twist_pos_rad.x, pose.twist_pos_rad.y) <= kWaveSwingTiltLimitRad;
        const bool sequential_feedback = valid && (fallback.sample_id == 0 ||
            estimated.sample_id == fallback.sample_id + 1);
        bool all_targets_in_stance = valid && !wave_step_.active();
        bool all_planted = all_targets_in_stance;
        const auto& policy = command_governor_.config();
        const double speed = std::hypot(pose.body_trans_mps.x, pose.body_trans_mps.y);
        const double rates = vecNorm(pose.twist_vel_radps.raw());
        const bool body_rate_ok = std::isfinite(rates) && rates <= policy.body_rate_soft_radps;
        if (valid) {
            const auto& geometry = geometry_config::activeHexapodGeometry();
            auto support = assessSupportState(estimated, fallback_intent, last_gait_state_, geometry, safety_state);
            const Vec3 com_body{support.projected_com_xy_m.x, support.projected_com_xy_m.y, 0.0};
            support.foot_xy_body_m = support.actual_foot_xy_body_m;
            projectWaveSupportToGravityPlane(support, estimated, geometry);
            unsigned unloaded = 0;
            for (int leg = 0; leg < kNumLegs; ++leg) {
                const bool stance = safety_state.leg_enabled[leg] && body_.emittedStance(leg) &&
                    support.support_point_source[leg] == SupportPointSource::JointFk;
                all_targets_in_stance &= stance;
                const bool planted = stance && raw_sim_sample->foot_contacts[leg];
                all_planted &= planted;
                if (!planted) continue;
                const double load_n = raw_sim_sample->foot_normal_impulse_ns[leg] / control_dt_s;
                if (waveSwingFootLoaded(true, load_n, true)) {
                    loaded |= 1u << leg;
                } else if (std::isfinite(load_n) && load_n >= 0.0) {
                    unloaded |= 1u << leg;
                }
            }
            const LocomotionStabilityConfig stability{};
            const double margin = stability.min_margin_required_m +
                std::clamp(.04 * std::hypot(pose.twist_pos_rad.x, pose.twist_pos_rad.y), 0.0, .05);
            auto triangles = waveLoadedTriangles(support, loaded, loaded, margin, stability.support_inset_m);
            capture_load_triangles = triangles;
            std::uint64_t planted_load_triangles = all_planted ? triangles : 0;
            bool approach_ready = !approach_brake;
            if (capture_pending && approach_brake && !fallback.capture && !fallback.capture_aborted) {
                const auto& request = *outgoing_wave_intent_;
                const auto motion = rawLocomotionTwistFromIntent(request, planarMotionCommand(request));
                const Mat3 rotation = Mat3::rotZ(pose.twist_pos_rad.z) * Mat3::rotY(pose.twist_pos_rad.y) *
                    Mat3::rotX(pose.twist_pos_rad.x);
                const SupportExchangePose moving{pose.body_trans_m, pose.twist_pos_rad,
                    rotation * pose.body_trans_mps.raw(), pose.twist_vel_radps, kCaptureResponseS};
                // Moving support and settled lift certificates have different
                // horizons. Keep the matched endpoints before the stationary gate.
                confirmed_approach_support = sequential_feedback ? triangles & fallback.approach_triangles : 0;
                auto shared = confirmed_approach_support;
                double reachable_radius = 0.0;
                for (; shared; shared &= shared - 1) {
                    const unsigned mask = std::countr_zero(shared);
                    auto triangle = support;
                    bool reachable = true;
                    double radius = 0.0;
                    for (int leg = 0; leg < kNumLegs; ++leg) {
                        triangle.effective_support[leg] = (mask & (1u << leg)) != 0;
                        if (!triangle.effective_support[leg]) continue;
                        const auto& geo = geometry.legGeometry[leg];
                        const Vec3 foot = LegFK{}.footInBodyFrame(estimated.leg_states[leg], geo).pos_body_m;
                        const Vec3 anchor = moving.toWorld(foot, 0.0);
                        reachable &= LegIK::solveReachableFoot(
                            FootTarget{moving.toBody(anchor, kCaptureResponseS)}, geo).has_value();
                        const auto& xy = support.foot_xy_body_m[leg];
                        radius = std::max(radius, std::hypot(xy.x, xy.y));
                    }
                    if (!reachable || !(pose.body_trans_m.z > 0.0)) continue;
                    // Convert the unloaded geometric margin into a conservative
                    // quasi-static acceleration budget. Actual load and reach
                    // determine whether any of it may be used this sample.
                    const double clearance = supportPolygonClearanceExcludingLeg(
                        triangle, -1, margin, stability.support_inset_m);
                    const double budget = hexapod_dynamics::kStandardGravityMps2 * clearance / pose.body_trans_m.z;
                    if (budget > approach_accel_budget_mps2) {
                        approach_accel_budget_mps2 = budget;
                        reachable_radius = radius;
                    }
                }
                // A returning foot can produce a large one-sample impulse.
                // Prepare on a triangle observed throughout a servo response
                // interval after the schedule has issued a full stance.
                for (unsigned mask = 0; mask < fallback.loaded_s.size(); ++mask) {
                    const auto bit = std::uint64_t{1} << mask;
                    auto& elapsed = fallback.loaded_s[mask];
                    const bool supported = (triangles & fallback.approach_triangles & bit) != 0;
                    if (fallback.approach_drain_us && all_targets_in_stance && sequential_feedback && supported) {
                        elapsed += control_dt_s;
                        if (elapsed >= kCaptureResponseS) capture_ready_triangles |= bit;
                    } else {
                        elapsed = 0.0;
                    }
                }
                fallback.approach_triangles = triangles;
                approach_toe_speed_mps = speed + reachable_radius * rates;
                if (std::isfinite(approach_accel_budget_mps2) && approach_accel_budget_mps2 > 0.0) {
                    const double demand = std::hypot(motion.linear_mps.x, motion.linear_mps.y) +
                        reachable_radius * std::abs(motion.angular_radps.z);
                    // Keep the demand ramp smooth over at least one outgoing
                    // swing. The configured command slew still caps actuation.
                    const double swing_s = std::clamp(last_gait_state_.swing_duration_s,
                        kCaptureResponseS, WaveStepExecutor::kMaximumSwingS);
                    const double reduction = std::min(control_dt_s / swing_s,
                        demand > 0.0 ? control_dt_s * approach_accel_budget_mps2 / demand : 1.0);
                    fallback.approach_scale = std::max(0.0, fallback.approach_scale - reduction);
                    approach_ready = fallback.approach_scale <= 0.0 &&
                        approach_toe_speed_mps * kCaptureResponseS <= stability.min_margin_required_m;
                    if (approach_ready && !fallback.approach_drain_us) {
                        fallback.approach_drain_us = stamp;
                    }
                }
            }
            if (capture_pending && !fallback.capture && !fallback.capture_aborted &&
                triangles && (!approach_brake || capture_ready_triangles) &&
                all_planted && body_rate_ok && issued_targets && std::isfinite(speed) &&
                std::isfinite(pose.body_trans_m.z) && std::isfinite(requested_intent.twist.body_trans_m.z) &&
                (!feedback_brake || sequential_feedback) && approach_ready) {
                capture_candidates = approach_brake ? capture_ready_triangles : triangles;
                const Mat3 rotation = Mat3::rotZ(pose.twist_pos_rad.z) * Mat3::rotY(pose.twist_pos_rad.y) *
                    Mat3::rotX(pose.twist_pos_rad.x);
                Vec3 velocity = rotation * pose.body_trans_mps.raw();
                velocity.z = 0.0;
                SupportExchangePose brake{pose.body_trans_m, pose.twist_pos_rad, velocity,
                    pose.twist_vel_radps, kCaptureResponseS};
                WaveCapture plan{.brake = brake, .start_us = stamp};
                LegFK fk{};
                for (int leg = 0; leg < kNumLegs; ++leg) {
                    const auto& geo = geometry.legGeometry[leg];
                    plan.issued_anchors[leg] = brake.toWorld(
                        fk.footInBodyFrame(issued_targets->leg_states[leg], geo).pos_body_m, 0.0);
                }
                const auto fits_travel = [&](double drop_m) {
                    brake.velocity_world.z = -drop_m / kCaptureResponseS;
                    for (int leg = 0; leg < kNumLegs; ++leg) {
                        const auto travel = forecastFixedFootTravel(brake, geometry.legGeometry[leg],
                            issued_targets->leg_states[leg], *plan.issued_anchors[leg],
                            kCapturePathS, control_dt_s, walkSlewNoLoadFraction());
                        if (!travel || travel->reachable_s < kCapturePathS || travel->first_over_rate_s) return false;
                    }
                    return true;
                };
                // Recover only as much height overshoot as the issued stance
                // can fit. Forecast the measured plants on that exact path.
                double upper_drop_m = std::max(0.0, pose.body_trans_m.z -
                    std::max(0.04, requested_intent.twist.body_trans_m.z));
                double lower_drop_m = upper_drop_m;
                bool travel_fits = fits_travel(upper_drop_m);
                if (!travel_fits) {
                    lower_drop_m = 0.0;
                    travel_fits = fits_travel(0.0);
                    if (travel_fits) {
                        while (upper_drop_m - lower_drop_m > .125 * foot_reachability::kPlanningInsetM) {
                            const double mid = .5 * (lower_drop_m + upper_drop_m);
                            if (fits_travel(mid)) lower_drop_m = mid;
                            else upper_drop_m = mid;
                        }
                    }
                }
                brake.velocity_world.z = -lower_drop_m / kCaptureResponseS;
                plan.brake = brake;
                double best_load_n = 0.0;
                for (auto remaining = capture_candidates; travel_fits && remaining; remaining &= remaining - 1) {
                    const unsigned mask = std::countr_zero(remaining);
                    std::array<int, 3> legs{};
                    std::array<Vec3, 3> anchors{};
                    unsigned i = 0;
                    double weakest_load_n = 0.0;
                    for (int leg = 0; leg < kNumLegs; ++leg) {
                        if (!(mask & (1u << leg))) continue;
                        const double load_n = raw_sim_sample->foot_normal_impulse_ns[leg] / control_dt_s;
                        weakest_load_n = i == 0 ? load_n : std::min(weakest_load_n, load_n);
                        legs[i] = leg;
                        anchors[i++] = brake.toWorld(
                            fk.footInBodyFrame(estimated.leg_states[leg], geometry.legGeometry[leg]).pos_body_m, 0.0);
                    }
                    const auto fit = forecastRecoveringWaveSupport(brake, geometry.legGeometry, legs, anchors, com_body,
                        kCapturePathS, margin, stability.support_inset_m);
                    if (fit.duration_s >= kCapturePathS && weakest_load_n > best_load_n) {
                        plan.support_mask = mask;
                        best_load_n = weakest_load_n;
                    }
                }
                if (plan.support_mask) {
                    fallback.capture = std::move(plan);
                    fallback.approach_return.reset();
                    fallback.loaded_s.fill(0.0);
                }
            }
            unsigned within_inset = loaded;
            if (capture_pending && fallback.capture) {
                for (int leg = 0; leg < kNumLegs; ++leg) {
                    if (!(loaded & (1u << leg))) continue;
                    const auto& geo = geometry.legGeometry[leg];
                    const Vec3 foot = LegFK{}.footInBodyFrame(estimated.leg_states[leg], geo).pos_body_m;
                    if (!foot_reachability::footInReachAnnulus(geo, foot)) within_inset &= ~(1u << leg);
                }
                triangles = waveLoadedTriangles(support, within_inset, within_inset, margin, stability.support_inset_m);
            }
            if (contact_wave_owned_steps) {
                // The ordinary low-speed gate includes deliberate walking.
                // A held step can spend only the minimum support margin on residual
                // body motion over the swing and its confirmation window.
                double radius_m = 0.0;
                for (int leg = 0; leg < kNumLegs; ++leg) {
                    if (!(loaded & (1u << leg))) continue;
                    const auto& foot = support.foot_xy_body_m[leg];
                    radius_m = std::max(radius_m, std::hypot(foot.x, foot.y));
                }
                const double toe_speed = speed + radius_m * rates;
                const double owner_s = WaveStepExecutor::kMaximumSwingS + WaveStepExecutor::kLandingGraceS;
                if (!(toe_speed * owner_s <= stability.min_margin_required_m)) {
                    triangles = 0;
                    planted_load_triangles = 0;
                }
            }
            // Receivers still need live contacts and load. During the
            // post-touchdown hold, a non-receiver can stay in stance even
            // if its near-plane contact is absent at a sample boundary.
            auto dwell_triangles = all_planted ? triangles : std::uint64_t{0};
            if (receiver_dwell && all_targets_in_stance) {
                constexpr unsigned all_feet = (1u << kNumLegs) - 1u;
                constexpr double kHeldFootPlaneBandM = .001;
                unsigned near_plane = 0;
                for (int leg = 0; leg < kNumLegs; ++leg) {
                    const unsigned bit = 1u << leg;
                    if ((raw_sim_sample->foot_plane_clearance_valid_mask & bit) &&
                        std::abs(raw_sim_sample->foot_plane_clearance_m[leg]) <= kHeldFootPlaneBandM) {
                        near_plane |= bit;
                    }
                }
                dwell_triangles = 0;
                for (auto offered = triangles; offered; offered &= offered - 1) {
                    const unsigned mask = std::countr_zero(offered);
                    if ((mask | near_plane) == all_feet) dwell_triangles |= std::uint64_t{1} << mask;
                }
            }
            if (estimated.sample_id > fallback.sample_id) {
                const bool consecutive = estimated.sample_id == fallback.sample_id + 1;
                if (consecutive) {
                    confirmed_support = triangles & fallback.triangles;
                    released_legs = unloaded & fallback.unloaded;
                }
                if (restoring_stance) {
                    const unsigned returning = 1u << fallback.stance_return->leg;
                    // The grounded adjustment still requires the ordinary
                    // all-contact history before issuing another correction.
                    const auto held_support = receiver_dwell
                        ? confirmed_support & fallback.planted_load_triangles : confirmed_support;
                    for (auto remaining = held_support; remaining; remaining &= remaining - 1) {
                        const unsigned mask = std::countr_zero(remaining);
                        if (!(mask & returning)) restore_support |= std::uint64_t{1} << mask;
                    }
                }
                adjusting_stance = restoring_stance && restore_support && all_planted;
                if (recover_grounded_reach && consecutive && !triangles && !adjusting_stance &&
                    body_rate_ok && std::popcount(fallback.completed_legs) == 1 &&
                    stamp >= fallback.last_reach_adjustment_us &&
                    (stamp - fallback.last_reach_adjustment_us) * 1e-6 >= kCaptureResponseS) {
                    reach_candidates = planted_load_triangles & fallback.planted_load_triangles;
                }
                const auto observed_twice = planted_load_triangles & fallback.planted_load_triangles;
                fallback.planted_load_triangles = planted_load_triangles;
                if (capture_pending && fallback.capture && !fallback.capture_aborted) {
                    auto& capture = *fallback.capture;
                    const double elapsed_s = stamp >= capture.start_us ? (stamp - capture.start_us) * 1e-6 : 0.0;
                    for (unsigned mask = 0; mask < fallback.loaded_s.size(); ++mask) {
                        const auto bit = std::uint64_t{1} << mask;
                        auto& duration = fallback.loaded_s[mask];
                        if (!adjusting_stance && elapsed_s >= kCapturePathS && (dwell_triangles & bit)) {
                            const bool held_interval = !restoring_stance || fallback.stance_return->previous_sample_holding;
                            duration = consecutive && held_interval && (confirmed_support & bit) ? duration + control_dt_s : 0.0;
                            if (duration >= kCaptureResponseS) sustained_triangles |= bit;
                        } else {
                            duration = 0.0;
                        }
                    }
                    confirmed_support &= sustained_triangles;
                }
                if (prepare_lift_support && capture_pending && fallback.capture && !fallback.capture_aborted &&
                    all_planted && !fallback.completed_legs && confirmed_support &&
                    !released_legs && !fallback.first_lift_support) {
                    // No ordinary release is ready. Find a donor with five
                    // geometrically usable receivers across two triangles.
                    const unsigned stance = ((1u << kNumLegs) - 1u);
                    const auto geometric = waveLoadedTriangles(support, stance, stance, margin, stability.support_inset_m);
                    double lightest_donor = std::numeric_limits<double>::infinity();
                    double lowest_backup_deficit = std::numeric_limits<double>::infinity();
                    for (auto primary_set = confirmed_support; primary_set; primary_set &= primary_set - 1) {
                        const unsigned primary = std::countr_zero(primary_set);
                        for (auto backups = geometric; backups; backups &= backups - 1) {
                            const unsigned backup = std::countr_zero(backups);
                            const unsigned receivers = primary | backup;
                            if (std::popcount(receivers) != kNumLegs - 1) continue;
                            const unsigned donor_mask = stance & ~receivers;
                            unsigned compulsory = stance;
                            for (auto proven = confirmed_support; proven; proven &= proven - 1) {
                                const unsigned mask = std::countr_zero(proven);
                                if (!(mask & donor_mask)) compulsory &= mask;
                            }
                            if (backup & compulsory) continue;
                            const int donor = std::countr_zero(donor_mask);
                            const auto load = [&](int leg) {
                                return raw_sim_sample->foot_normal_impulse_ns[leg] / control_dt_s;
                            };
                            const double donor_load = load(donor);
                            double deficit = 0.0;
                            for (int leg = 0; leg < kNumLegs; ++leg) {
                                if (backup & (1u << leg)) deficit += std::max(0.0, kWaveSwingReleaseLoadN - load(leg));
                            }
                            if (std::isfinite(donor_load) && donor_load >= 0.0 &&
                                (donor_load < lightest_donor ||
                                 (donor_load == lightest_donor && deficit < lowest_backup_deficit))) {
                                fallback.first_lift_support = ContactWaveFallback::FirstLiftSupport{donor, primary, backup};
                                lightest_donor = donor_load;
                                lowest_backup_deficit = deficit;
                            }
                        }
                    }
                }
                if (const auto& preparation = fallback.first_lift_support;
                    preparation && !fallback.completed_legs && consecutive && body_rate_ok &&
                    (observed_twice & (std::uint64_t{1} << preparation->primary)) &&
                    stamp >= fallback.last_reach_adjustment_us &&
                    (stamp - fallback.last_reach_adjustment_us) * 1e-6 >= kCaptureResponseS) {
                    const unsigned stance = ((1u << kNumLegs) - 1u);
                    const auto geometric = waveLoadedTriangles(support, stance, stance, margin, stability.support_inset_m);
                    const auto backup_bit = std::uint64_t{1} << preparation->backup;
                    if ((geometric & backup_bit) && !(confirmed_support & backup_bit)) {
                        unsigned backup_reach = 0;
                        double largest_reach_m = 0.0;
                        for (int leg = 0; leg < kNumLegs; ++leg) {
                            if (!(preparation->backup & (1u << leg))) continue;
                            const auto& geo = geometry.legGeometry[leg];
                            const Vec3 foot = LegFK{}.footInBodyFrame(estimated.leg_states[leg], geo).pos_body_m;
                            if (foot_reachability::footInReachAnnulus(geo, foot)) {
                                backup_reach |= 1u << leg;
                            } else if (const double reach_m = foot_reachability::femurPlaneDistanceM(geo, foot);
                                       reach_m > largest_reach_m) {
                                largest_reach_m = reach_m;
                                extended_receiver = leg;
                            }
                        }
                        if (backup_reach != preparation->backup) {
                            reach_candidates = std::uint64_t{1} << preparation->backup;
                            if (extended_receiver >= 0) {
                                const auto projected = support.foot_xy_body_m[extended_receiver];
                                const auto com = support.projected_com_xy_m;
                                const Vec3 toward{projected.x - com.x, projected.y - com.y, 0.0};
                                const double length = vecNorm(toward);
                                if (length > 0.0) planar_direction_world = toward * (1.0 / length);
                                planar_limit_m = foot_reachability::kPlanningInsetM - preparation->planar_shift_m;
                                auto triangle = support;
                                for (const unsigned mask : {preparation->primary, preparation->backup}) {
                                    for (int leg = 0; leg < kNumLegs; ++leg) {
                                        triangle.effective_support[leg] = (mask & (1u << leg)) != 0;
                                    }
                                    planar_limit_m = std::min(planar_limit_m,
                                        supportPolygonClearanceExcludingLeg(triangle, -1, margin, stability.support_inset_m));
                                }
                            }
                        } else {
                            // Prepare a reserve above the release floor. As
                            // in the flight load controller, target half an
                            // equal share of the available receiver load.
                            double receiver_load_n = 0.0;
                            for (int leg = 0; leg < kNumLegs; ++leg) {
                                if (leg == preparation->donor) continue;
                                const double load = raw_sim_sample->foot_normal_impulse_ns[leg] / control_dt_s;
                                if (std::isfinite(load) && load > 0.0) receiver_load_n += load;
                            }
                            const double reserve_n = std::max(kWaveSwingReleaseLoadN,
                                receiver_load_n * .5 / (kNumLegs - 1));
                            double deficit = 0.0;
                            const unsigned available_receivers = preparation->backup & ~preparation->primary;
                            for (int leg = 0; leg < kNumLegs; ++leg) {
                                if (!(available_receivers & (1u << leg))) continue;
                                const double load = raw_sim_sample->foot_normal_impulse_ns[leg] / control_dt_s;
                                if (std::isfinite(load) && load >= 0.0 && reserve_n - load > deficit) {
                                    deficit = reserve_n - load;
                                    backup_preload_leg = leg;
                                }
                            }
                            const double limit = foot_reachability::kPlanningInsetM;
                            backup_preload_m = std::min(limit - preparation->preload_m, limit * .25 *
                                (deficit / reserve_n));
                        }
                    }
                }
                if (restoring_stance) {
                    fallback.stance_return->previous_sample_holding = !adjusting_stance;
                }
                fallback.unloaded = unloaded;
                fallback.sample_id = estimated.sample_id;
                // A credited interval requires both of its endpoints.
                fallback.triangles = reacquired_lifts ? dwell_triangles : triangles;
            }
        } else {
            fallback.sample_id = 0;
            fallback.triangles = 0;
            fallback.unloaded = 0;
            fallback.approach_triangles = 0;
            fallback.planted_load_triangles = 0;
            fallback.loaded_s.fill(0.0);
        }
        if (capture_pending && (!valid || stamp < fallback.queued_us ||
            (fallback.capture && stamp < fallback.capture->start_us) ||
            (!fallback.capture && !fallback.approach_drain_us &&
                (stamp - fallback.queued_us) * 1e-6 >= kDrainLimitS + fallback.approach_cycle_s) ||
            (!fallback.capture && fallback.approach_drain_us &&
                stamp >= fallback.approach_drain_us && (stamp - fallback.approach_drain_us) * 1e-6 >= kDrainLimitS))) {
            fallback.capture_aborted = true;
        }
        settled_support = confirmed_support && all_planted && body_rate_ok &&
            speed <= policy.low_speed_planar_cutoff_mps &&
            (!capture_pending || (fallback.capture && !fallback.capture_aborted));
        // A paused adjustment can reveal a different support triangle. Treat
        // the restored pose as optional once the current stance has its own proof.
        if (restoring_stance && settled_support) fallback.stance_return.reset();
        const bool draining = capture_pending && !fallback.capture && !fallback.capture_aborted;
        approaching_stance = approach_brake && draining;
        if (draining) {
            fallback_intent = *outgoing_wave_intent_;
            fallback_intent.timestamp_us = requested_intent.timestamp_us;
            fallback_intent.sample_id = requested_intent.sample_id;
            fallback.braking = false;
        } else if (contact_wave_owned_steps || !confirmed_support || !body_rate_ok) {
            fallback.braking = true;
        } else if (settled_support) {
            restart_fallback_wave = fallback.braking;
            fallback.braking = false;
        }
        // The normal command slew performs the braking. Use half of the
        // incoming demand for the continuation until TRIPOD has a full entry.
        fallback_scale = draining ? (approaching_stance ? fallback.approach_scale : 1.0)
                                  : (fallback.braking ? 0.0 : .5);
        fallback_intent.speed_mps = LinearRateMps{fallback_intent.speed_mps.value * fallback_scale};
        fallback_intent.cmd_vx_mps = LinearRateMps{fallback_intent.cmd_vx_mps.value * fallback_scale};
        fallback_intent.cmd_vy_mps = LinearRateMps{fallback_intent.cmd_vy_mps.value * fallback_scale};
        fallback_intent.cmd_yaw_radps = AngularRateRadPerSec{fallback_intent.cmd_yaw_radps.value * fallback_scale};
        fallback_intent.twist.body_trans_mps.x *= fallback_scale;
        fallback_intent.twist.body_trans_mps.y *= fallback_scale;
        fallback_intent.twist.twist_vel_radps.z *= fallback_scale;
        if (outgoing_wave_height_m_) {
            fallback_intent.twist.body_trans_m.z =
                std::max(fallback_intent.twist.body_trans_m.z, *outgoing_wave_height_m_);
        }
        if (capture_pending && feedback_brake && issued_targets && (fallback.capture || fallback.capture_aborted)) {
            // A refusal or a missing observation retains the last issued stance.
            const auto& geometry = geometry_config::activeHexapodGeometry();
            // The hold-only control isolates whether the stance handed back
            // by WAVE needs any further actuation to settle.
            const bool drive = !quiet_hold && valid && sequential_feedback &&
                fallback.capture && !fallback.capture_aborted &&
                raw_sim_sample->foot_plane_clearance_valid_mask == ((1u << kNumLegs) - 1u);
            const SupportExchangePose measured{pose.body_trans_m, pose.twist_pos_rad, {}, {}};
            double total_load_n = 0.0;
            if (drive) {
                for (int foot = 0; foot < kNumLegs; ++foot) {
                    const double impulse = raw_sim_sample->foot_normal_impulse_ns[foot];
                    if (raw_sim_sample->foot_contacts[foot] && std::isfinite(impulse) && impulse > 0.0) {
                        total_load_n += impulse / control_dt_s;
                    }
                }
            }
            for (int leg = 0; leg < kNumLegs; ++leg) {
                if (!body_.emittedStance(leg) || !safety_state.leg_enabled[leg]) continue;
                const auto& geo = geometry.legGeometry[leg];
                const auto& issued = issued_targets->leg_states[leg];
                const Vec3 prior = LegFK{}.footInBodyFrame(issued, geo).pos_body_m;
                capture_stance[leg] = FootTarget{prior};
                if (!drive || stamp <= fallback.capture->start_us ||
                    !estimated.joint_state_quality[leg].position_valid ||
                    estimated.joint_state_quality[leg].source != JointStateSource::Simulated) continue;
                const auto& capture = *fallback.capture;
                const auto bit = std::uint64_t{1} << capture.support_mask;
                const Vec3 foot = LegFK{}.footInBodyFrame(estimated.leg_states[leg], geo).pos_body_m;
                const double gap = raw_sim_sample->foot_plane_clearance_m[leg];
                const double load_n = raw_sim_sample->foot_normal_impulse_ns[leg] / control_dt_s;
                if (!std::isfinite(gap) || !std::isfinite(load_n) || load_n < 0.0) continue;
                const Vec3 from = measured.toWorld(prior, 0.0);
                const double ground_z = measured.toWorld(foot, 0.0).z - gap;
                const double time_s = std::min(kCapturePathS, (stamp - capture.start_us) * 1e-6);
                Vec3 goal = measured.toWorld(capture.brake.toBody(*capture.issued_anchors[leg], time_s), 0.0);
                // Pitch and roll bias the normal effort through the stance moment
                // arms. Limit withdrawal at the measured plane, and seek contact
                // when normal load has fallen below the existing support floor.
                const double roll = pose.twist_pos_rad.x + pose.twist_vel_radps.x * kCaptureResponseS;
                const double pitch = pose.twist_pos_rad.y + pose.twist_vel_radps.y * kCaptureResponseS;
                // Reserve half an equal share for the receiving triangle.
                // Prepare a light receiver before it crosses the release floor.
                const bool receiver = (capture.support_mask & (1u << leg)) != 0;
                const double reserve_n = receiver ? std::max(kWaveSwingReleaseLoadN, total_load_n / 6.0)
                                                   : kWaveSwingReleaseLoadN;
                const double deficit = std::clamp(1.0 - load_n / reserve_n, 0.0, 1.0);
                const double ceiling = ground_z - foot_reachability::kPlanningInsetM * deficit;
                goal.z = std::clamp(std::min(goal.z + roll * foot.y - pitch * foot.x, ceiling),
                                   ground_z - contact_foot_response::kMaxTouchdownExtensionM, ceiling);
                const auto fit = [&](Vec3 start, Vec3 end, Vec3 initial) {
                    // First fit normal effort, then spend any remaining joint
                    // travel on the planar request. Both use the issued state.
                    for (int halve = 0; halve < 6; ++halve) {
                        const Vec3 world = start + (end - start) * std::ldexp(1.0, -halve);
                        const Vec3 target = measured.toBody(world, 0.0);
                        auto joints = LegIK::solveReachableFoot(FootTarget{target}, geo);
                        if (!joints) continue;
                        const auto duration = swingJointTravelTime(issued, *joints, geo, walkSlewNoLoadFraction());
                        if (duration && *duration <= control_dt_s + 1e-9) return target;
                    }
                    return initial;
                };
                Vec3 normal = fit(from, {from.x, from.y, goal.z}, prior);
                const bool seeking_plane = gap > 0.0 && !raw_sim_sample->foot_contacts[leg] && capture_load_triangles;
                if (seeking_plane) {
                    // A free leg near extension needs an inward component to
                    // descend. Fit the closest point at the measured plane
                    // with the other feet still providing measured support.
                    const Vec3 plane = measured.toBody({from.x, from.y, ground_z}, 0.0);
                    const auto projection = foot_reachability::clampPlantedFootPosition(
                        geo, &prior, plane, foot_reachability::kPlanningInsetM).pos_body_m;
                    const Vec3 landing = measured.toWorld(projection, 0.0);
                    const double sideways = std::hypot(landing.x - from.x, landing.y - from.y);
                    if (sideways <= contact_foot_response::kMaxTouchdownExtensionM &&
                        landing.z < measured.toWorld(normal, 0.0).z) {
                        normal = fit(from, landing, normal);
                    }
                }
                const Vec3 normal_world = measured.toWorld(normal, 0.0);
                const Vec3 target = !seeking_plane && (capture_load_triangles & bit)
                    ? fit(normal_world, {goal.x, goal.y, normal_world.z}, normal) : normal;
                capture_stance[leg] = FootTarget{target, (target - prior) * (1.0 / control_dt_s)};
            }
            if (reach_candidates && !fallback.capture_aborted) {
                const Vec3 origin = pose.body_trans_m;
                const Vec3 up_body = measured.toBody(origin + Vec3{0.0, 0.0, 1.0}, 0.0);
                const double max_drop = std::min(foot_reachability::kPlanningInsetM - fallback.reach_drop_m,
                    origin.z - fallback_intent.twist.body_trans_m.z);
                double drop = max_drop;
                for (; reach_candidates && drop > 0.0; reach_candidates &= reach_candidates - 1) {
                    const unsigned mask = std::countr_zero(reach_candidates);
                    const auto fits = [&](double dz) {
                        for (int leg = 0; leg < kNumLegs; ++leg) {
                            const unsigned receivers = fallback.first_lift_support && !fallback.completed_legs
                                ? mask | fallback.first_lift_support->primary : mask;
                            if (!(receivers & (1u << leg))) continue;
                            const auto& geo = geometry.legGeometry[leg];
                            const Vec3 foot = LegFK{}.footInBodyFrame(estimated.leg_states[leg], geo).pos_body_m;
                            if (!foot_reachability::footInReachAnnulus(geo, foot + up_body * dz)) return false;
                        }
                        return true;
                    };
                    if (!fits(drop)) continue;
                    double lo = 0.0;
                    double hi = drop;
                    while (hi - lo > 1e-6) {
                        const double mid = (lo + hi) * .5;
                        if (fits(mid)) hi = mid;
                        else lo = mid;
                    }
                    drop = hi;
                    reach_receivers = mask;
                }
                // One common change of frame preserves the planned world
                // anchors. Refuse the whole increment if any joint cannot fit.
                const auto apply_translation = [&](const Vec3& direction, double distance) {
                    for (int halve = 0; halve < 6; ++halve) {
                        const double step = std::ldexp(distance, -halve);
                        const Vec3 delta = direction * step;
                        auto targets = capture_stance;
                        bool feasible = true;
                        for (int leg = 0; leg < kNumLegs; ++leg) {
                            if (!targets[leg]) {
                                feasible = false;
                                break;
                            }
                            const auto& geo = geometry.legGeometry[leg];
                            const Vec3 target = targets[leg]->pos_body_m.raw() + delta;
                            const auto joints = LegIK::solveReachableFoot(FootTarget{target}, geo);
                            const auto travel = joints ? swingJointTravelTime(issued_targets->leg_states[leg],
                                *joints, geo, walkSlewNoLoadFraction()) : std::nullopt;
                            if (!travel || *travel > control_dt_s + 1e-9) {
                                feasible = false;
                                break;
                            }
                            targets[leg] = FootTarget{target, delta * (1.0 / control_dt_s)};
                        }
                        if (!feasible) continue;
                        capture_stance = targets;
                        fallback.last_reach_adjustment_us = stamp;
                        fallback.stance_return.reset();
                        fallback.planted_load_triangles = 0;
                        fallback.triangles = 0;
                        fallback.unloaded = 0;
                        fallback.loaded_s.fill(0.0);
                        return step;
                    }
                    return 0.0;
                };
                if (reach_receivers) {
                    reach_drop_step_m = apply_translation(up_body, drop);
                    fallback.reach_drop_m += reach_drop_step_m;
                }
                if (reach_drop_step_m == 0.0 && planar_limit_m > 1e-6 && extended_receiver >= 0) {
                    const auto& preparation = *fallback.first_lift_support;
                    const unsigned receivers = preparation.primary | preparation.backup;
                    const Vec3 change = measured.toBody(origin - planar_direction_world, 0.0);
                    const auto fits = [&](double distance) {
                        for (int leg = 0; leg < kNumLegs; ++leg) {
                            if (!(receivers & (1u << leg))) continue;
                            const auto& geo = geometry.legGeometry[leg];
                            const Vec3 foot = LegFK{}.footInBodyFrame(estimated.leg_states[leg], geo).pos_body_m;
                            // Aim just inside the boundary to give the
                            // currently extended receiver room to settle.
                            const double inset = foot_reachability::kPlanningInsetM *
                                (leg == extended_receiver ? 1.125 : 1.0);
                            if (!foot_reachability::footInReachAnnulus(geo, foot + change * distance, inset)) return false;
                        }
                        return true;
                    };
                    if (fits(planar_limit_m)) {
                        double lo = 0.0;
                        double hi = planar_limit_m;
                        while (hi - lo > 1e-6) {
                            const double mid = (lo + hi) * .5;
                            if (fits(mid)) hi = mid;
                            else lo = mid;
                        }
                        backup_planar_step_m = apply_translation(change, hi);
                        fallback.first_lift_support->planar_shift_m += backup_planar_step_m;
                    }
                }
            }
            if (backup_preload_m > 0.0 && !fallback.capture_aborted && capture_stance[backup_preload_leg]) {
                auto& stance = *capture_stance[backup_preload_leg];
                const auto& issued = issued_targets->leg_states[backup_preload_leg];
                const auto& geo = geometry.legGeometry[backup_preload_leg];
                const Vec3 prior = stance.pos_body_m;
                const Vec3 origin = pose.body_trans_m;
                const Vec3 up_body = measured.toBody(origin + Vec3{0.0, 0.0, 1.0}, 0.0);
                for (int halve = 0; halve < 6; ++halve) {
                    const double dz = std::ldexp(backup_preload_m, -halve);
                    const Vec3 delta = up_body * -dz;
                    const Vec3 target = prior + delta;
                    const auto joints = LegIK::solveReachableFoot(FootTarget{target}, geo);
                    const auto travel = joints ? swingJointTravelTime(issued, *joints, geo, walkSlewNoLoadFraction())
                                               : std::nullopt;
                    if (!travel || *travel > control_dt_s + 1e-9) continue;
                    stance = FootTarget{target, delta * (1.0 / control_dt_s)};
                    backup_preload_step_m = dz;
                    fallback.first_lift_support->preload_m += dz;
                    fallback.last_reach_adjustment_us = stamp;
                    fallback.planted_load_triangles = 0;
                    fallback.triangles = 0;
                    fallback.unloaded = 0;
                    fallback.loaded_s.fill(0.0);
                    break;
                }
            }
            if (adjusting_stance && !fallback.capture_aborted) {
                const auto& stage = *fallback.stance_return;
                const auto& geo = geometry.legGeometry[stage.leg];
                const auto& issued = issued_targets->leg_states[stage.leg];
                const auto travel = swingJointTravelTime(issued, stage.target, geo, walkSlewNoLoadFraction());
                if (travel) {
                    const Vec3 prior = LegFK{}.footInBodyFrame(issued, geo).pos_body_m;
                    const double blend = *travel <= control_dt_s ? 1.0 : control_dt_s / *travel;
                    LegState command = issued;
                    for (int joint = 0; joint < kJointsPerLeg; ++joint) {
                        command.joint_state[joint].pos_rad.value = std::lerp(
                            issued.joint_state[joint].pos_rad.value, stage.target.joint_state[joint].pos_rad.value, blend);
                    }
                    const Vec3 foot = LegFK{}.footInBodyFrame(command, geo).pos_body_m;
                    const auto fitted = LegIK::solveReachableFoot(FootTarget{foot}, geo);
                    const auto fitted_travel = fitted
                        ? swingJointTravelTime(issued, *fitted, geo, walkSlewNoLoadFraction()) : std::nullopt;
                    if (fitted_travel && *fitted_travel <= control_dt_s + 1e-9) {
                        capture_stance[stage.leg] = FootTarget{foot, (foot - prior) * (1.0 / control_dt_s)};
                        if (blend == 1.0) {
                            fallback.stance_return.reset();
                            fallback.triangles = 0;
                            fallback.unloaded = 0;
                        }
                    }
                }
            }
        } else if (capture_pending && fallback.capture && valid && !fallback.capture_aborted &&
            issued_targets && stamp >= fallback.capture->start_us) {
            auto& capture = *fallback.capture;
            const double elapsed_s = (stamp - capture.start_us) * 1e-6;
            const auto& geometry = geometry_config::activeHexapodGeometry();
            for (int leg = 0; leg < kNumLegs; ++leg) {
                auto& anchor = capture.issued_anchors[leg];
                if ((wave_step_.active() && wave_step_.leg() == leg) || !body_.emittedStance(leg)) {
                    anchor.reset();
                    continue;
                }
                if (!anchor) {
                    const Vec3 issued = LegFK{}.footInBodyFrame(
                        issued_targets->leg_states[leg], geometry.legGeometry[leg]).pos_body_m;
                    anchor = capture.brake.toWorld(issued, elapsed_s);
                }
                const Vec3 target = capture.brake.toBody(*anchor, elapsed_s);
                const Vec3 next = capture.brake.toBody(*anchor, elapsed_s + control_dt_s);
                capture_stance[leg] = FootTarget{target, (next - target) * (1.0 / control_dt_s)};
            }
        }
    }
    const MotionIntent& intent = fallback.active ? fallback_intent : requested_intent;
    const bool braking_wave = fallback.active && fallback.braking;
    const bool owned_fallback = fallback.active && contact_wave_owned_steps && !approaching_stance;
    const bool capture_fences_departures = capture_pending &&
        (!approaching_stance || fallback.approach_drain_us != 0 || fallback.approach_return);
    static const bool return_traction_screen = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_TRIPOD_RETURN_TRACTION_SCREEN");
        return value && std::string_view(value) == "1";
    }();
    MotionIntent height_shaped_intent = intent;
    const double measured_height = estimated.body_twist_state.body_trans_m.z;
    const double requested_height = intent.twist.body_trans_m.z;
    constexpr std::uint64_t kTripodReturnTractionUs = 1'900'000;
    auto& handoff = wave_handoff_;
    if (!stage_safe || intent.gait != GaitType::TRIPOD) {
        wave_opening_return_traction_until_us_ = 0;
        wave_opening_return_after_stop_ = false;
    } else if (return_traction_screen && handoff.supported_height_m > 0.0 &&
               wave_step_previous_gait_ == GaitType::WAVE) {
        // Ordinary WAVE landings can leave the same loaded stance traction as
        // a fitted landing. Limit the existing correction to this handback.
        wave_opening_return_traction_until_us_ = stamp + kTripodReturnTractionUs;
        wave_opening_return_after_stop_ = handoff.after_stop;
    }
    const bool wave_handoff_requested = stage_safe && intent.gait == GaitType::WAVE &&
        waveSupportExchangeEnabled();
    const bool wave_handoff_evidence = wave_handoff_requested && raw_sim_sample && raw_sim_sample->valid && raw_sim_sample->bus_ok &&
        estimated.sample_id != 0 && raw_sim_sample->sample_id == estimated.sample_id &&
        raw_sim_sample->has_foot_contact_observation && raw_sim_sample->has_foot_normal_impulse &&
        estimated.has_body_twist_state && std::isfinite(measured_height) && measured_height > 0.0 &&
        std::isfinite(requested_height) && control_dt_s >= .001 && control_dt_s < .05;
    static const bool trace_handoff = [] {
        const char* value = std::getenv("HEXAPOD_FOOTHOLD_REACH_TRACE");
        return value && value[0] != '\0' && value[0] != '0';
    }();
    const auto log_handoff = [&](const char* event) {
        if (trace_handoff) {
            std::fprintf(stderr, "[wave-handoff] time_us=%llu action=%s\n",
                static_cast<unsigned long long>(stamp), event);
        }
    };
    if (!wave_handoff_requested) {
        const bool interrupted = handoff.deadline_us || (handoff.supported_height_m > 0.0 &&
            (handoff.waiting_for_schedule || stamp < handoff.height_until_us));
        wave_restart_after_stop_ = active_mode == RobotMode::STAND && bus_ok &&
            (interrupted || wave_restart_after_stop_);
        if (interrupted) log_handoff("mode_changed");
        handoff = {};
    } else if (!wave_handoff_evidence) {
        if (handoff.command) log_handoff("evidence_lost");
        handoff.command.reset();
        handoff.supported_height_m = 0.0;
        // Keep unfinished departures fenced while fresh evidence is missing.
        handoff.touchdowns.discardEvidence();
    } else {
        const auto command = planarMotionCommand(intent);
        const auto restart_from_stance = [&] {
            handoff = {};
            handoff.command = rawLocomotionTwistFromIntent(intent, command);
            handoff.restarting_from_stance = true;
            handoff.touchdowns.begin(safety_state.leg_enabled);
            handoff.deadline_us = stamp + static_cast<std::uint64_t>(
                (WaveStepExecutor::kMaximumSwingS + WaveStepExecutor::kLandingGraceS) * 1e6);
            log_handoff("restart_wait");
        };
        if (wave_restart_after_stop_) {
            wave_restart_after_stop_ = false;
            restart_from_stance();
            handoff.after_stop = true;
        } else if (handoff.command) {
            const auto planned = planarMotionFromCommandTwist(*handoff.command);
            const double dot = planned.vx_mps * command.vx_mps + planned.vy_mps * command.vy_mps;
            const bool turning_in_place = std::hypot(planned.vx_mps, planned.vy_mps) <= 1e-12 &&
                std::hypot(command.vx_mps, command.vy_mps) <= 1e-12;
            if (dot < 0.0 || (turning_in_place && planned.yaw_rate_radps * command.yaw_rate_radps < 0.0)) {
                // A reversal during the schedule blend has no incoming
                // flight to finish. Establish a new opening from raw stance.
                log_handoff("reversed");
                if (handoff.waiting_for_schedule) {
                    restart_from_stance();
                } else {
                    handoff.command.reset();
                    handoff.supported_height_m = 0.0;
                }
            }
        } else if (!handoff.deadline_us && !handoff.opening && wave_step_previous_gait_ == GaitType::TRIPOD &&
                   tripod_exchange_.completedMeasuredGroup() && have_last_gait_state_) {
            std::array<bool, kNumLegs> outgoing{};
            for (int leg = 0; leg < kNumLegs; ++leg) {
                outgoing[leg] = safety_state.leg_enabled[leg] && !body_.emittedStance(leg);
            }
            handoff.touchdowns.begin(outgoing);
            if (!handoff.touchdowns.complete()) {
                handoff.command = rawLocomotionTwistFromIntent(intent, command);
                handoff.deadline_us = stamp + static_cast<std::uint64_t>(
                    (WaveStepExecutor::kMaximumSwingS + WaveStepExecutor::kLandingGraceS) * 1e6);
                log_handoff("drain");
            }
        }
    }
    bool loaded_wave_restart = restart_fallback_wave && wave_handoff_evidence;
    if (loaded_wave_restart) {
        // A paused WAVE schedule can already be midway into a planned swing.
        // Restart through the same all-stance opening used after a loaded stop.
        handoff = {};
        handoff.command = rawLocomotionTwistFromIntent(intent, planarMotionCommand(intent));
        handoff.opening = handoff.waiting_for_schedule = true;
        handoff.supported_height_m = measured_height;
        gait_.reset();
        log_handoff("contact_fallback_restart");
    }
    if (handoff.deadline_us) {
        if (wave_handoff_evidence) {
            std::array<bool, kNumLegs> issued_stance{};
            for (int leg = 0; leg < kNumLegs; ++leg) issued_stance[leg] = body_.emittedStance(leg);
            handoff.touchdowns.observe(*raw_sim_sample, control_dt_s, safety_state, issued_stance);
        }
        if (handoff.touchdowns.complete()) {
            handoff.deadline_us = 0;
            handoff.opening = handoff.waiting_for_schedule = true;
            handoff.supported_height_m = handoff.command ? measured_height : 0.0;
            gait_.reset();
            loaded_wave_restart = handoff.restarting_from_stance && handoff.command.has_value();
            log_handoff(handoff.restarting_from_stance ? "restart_loaded" : "touchdown");
            handoff.restarting_from_stance = false;
        } else if (stamp >= handoff.deadline_us) {
            handoff = {};
            log_handoff("deadline");
        }
    }
    const bool waiting_for_touchdown = handoff.deadline_us != 0;
    const bool finishing_tripod = waiting_for_touchdown && !handoff.restarting_from_stance;
    if (finishing_tripod) height_shaped_intent.gait = GaitType::TRIPOD;
    // The receiving stance must keep the chassis up while the opening
    // swing is using its joint travel to rise. Let the existing governor
    // decide any further height reduction.
    if (wave_handoff_evidence && handoff.supported_height_m > 0.0 &&
        (handoff.waiting_for_schedule || stamp < handoff.height_until_us)) {
        height_shaped_intent.twist.body_trans_m.z = std::max(requested_height, handoff.supported_height_m);
        if (trace_handoff) {
            std::fprintf(stderr, "[wave-opening-height] time_us=%llu requested_m=%.8f issued_m=%.8f\n",
                static_cast<unsigned long long>(stamp), requested_height, height_shaped_intent.twist.body_trans_m.z);
        }
    }
    // Complete the outgoing flights first. On restart suppress partial
    // swings from the phase blend until the schedule offers a full departure.
    const auto retain_braking_stance = [&](GaitState& gait) {
        if (!braking_wave && !capture_fences_departures) return;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if ((wave_step_.active() && wave_step_.leg() == leg) ||
                (!body_.emittedStance(leg) && have_last_gait_state_)) {
                fallback.retained_phases[leg].reset();
                continue;
            }
            const double end = std::nextafter(gait.duty_factor, 0.0);
            double phase = end;
            if (capture_pending) {
                auto& retained = fallback.retained_phases[leg];
                if (!retained && gait.in_stance[leg] && !braking_wave) continue;
                if (!retained) retained = std::clamp(last_gait_state_.phase[leg], 0.0, end);
                phase = std::min(*retained, end);
            }
            gait.in_stance[leg] = true;
            gait.phase[leg] = phase;
            gait.stability_hold_stance[leg] = true;
            gait.support_liftoff_safe_to_lift[leg] = false;
        }
    };
    const auto protect_departures = [&](GaitState& gait, bool preview) {
        retain_braking_stance(gait);
        if (!waiting_for_touchdown && !handoff.opening) return;
        const bool blending = handoff.waiting_for_schedule && (preview || gait_.blending());
        if (!finishing_tripod && !blending && handoff.waiting_for_schedule) {
            for (int leg = 0; leg < kNumLegs; ++leg) handoff.partial[leg] = !gait.in_stance[leg];
            handoff.waiting_for_schedule = false;
            const double cycle_s = gait.swing_duration_s / (1.0 - gait.duty_factor);
            if (std::isfinite(cycle_s) && cycle_s > 0.0 && cycle_s < 5.0) {
                handoff.height_until_us = stamp + static_cast<std::uint64_t>(cycle_s * 1e6);
            }
            log_handoff("wave_schedule");
        }
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (!finishing_tripod && !preview && gait.in_stance[leg]) handoff.partial[leg] = false;
            // A foot already issuing stance cannot take off again during
            // the drain, even if a sample gap invalidated its load proof.
            const bool preserve = handoff.restarting_from_stance ||
                (finishing_tripod ? body_.emittedStance(leg) || !handoff.touchdowns.waitingFor(leg)
                                  : blending || handoff.partial[leg]);
            if (preserve && !gait.in_stance[leg]) {
                gait.in_stance[leg] = true;
                gait.phase[leg] = 0.0;
                gait.stability_hold_stance[leg] = true;
            }
        }
        if (!finishing_tripod && !preview && !blending &&
            std::none_of(handoff.partial.begin(), handoff.partial.end(), [](bool v) { return v; })) {
            handoff.opening = false;
        }
    };
    const bool recent_wave_placement = contact_referenced_landing_us_ &&
        stamp >= contact_referenced_landing_us_ && stamp - contact_referenced_landing_us_ <= kTripodReturnTractionUs;
    const double height_slew = command_governor_.config().body_height_delta_slew_mps;
    const bool stage_return_height = return_traction_screen && tripodBoundedReturnEnabled() &&
        active_mode == RobotMode::WALK && intent.gait == GaitType::TRIPOD &&
        bus_ok && estimated.valid && estimated.bus_ok && estimated.has_body_twist_state &&
        estimated.probabilistic_control.native_simulation_bundle && !safety_state.inhibit_motion &&
        !safety_state.torque_cut && std::isfinite(measured_height) && measured_height > 0.0 &&
        std::isfinite(requested_height) && height_slew > 0.0 && control_dt_s > 0.0 && control_dt_s < .05;
    if (!stage_return_height) {
        tripod_entry_body_height_m_.reset();
    } else {
        // Begin the rise from the supported posture after a measured WAVE
        // touchdown. A lower request and the governor's squat take effect immediately.
        if (recent_wave_placement && wave_step_previous_gait_ == GaitType::WAVE) {
            tripod_entry_body_height_m_ = std::min(requested_height, measured_height);
        } else if (tripod_entry_body_height_m_) {
            *tripod_entry_body_height_m_ = std::min(requested_height,
                *tripod_entry_body_height_m_ + height_slew * control_dt_s);
        }
        if (tripod_entry_body_height_m_) {
            height_shaped_intent.twist.body_trans_m.z = *tripod_entry_body_height_m_;
            if (*tripod_entry_body_height_m_ >= requested_height) tripod_entry_body_height_m_.reset();
        }
    }

    // Give the opening TRIPOD step time to lift before requesting a
    // lower posture when the outgoing WAVE did not finish a fitted landing.
    const bool walking_wave = active_mode == RobotMode::WALK && intent.gait == GaitType::WAVE &&
        bus_ok && estimated.valid && estimated.bus_ok && estimated.probabilistic_control.native_simulation_bundle &&
        !safety_state.inhibit_motion && !safety_state.torque_cut && std::isfinite(requested_height);
    const bool stage_lowering = stage_return_height && waveSupportExchangeEnabled() && !recent_wave_placement &&
        raw_sim_sample && raw_sim_sample->sample_id == estimated.sample_id &&
        raw_sim_sample->has_foot_contact_observation && raw_sim_sample->has_foot_normal_impulse;
    if (walking_wave) {
        outgoing_wave_height_m_ = requested_height;
        tripod_height_descend_after_us_ = 0;
    } else if (stage_lowering && outgoing_wave_height_m_ && have_last_gait_state_ && wave_step_admit_ &&
               wave_step_previous_gait_ == GaitType::WAVE) {
        const double hold_s = std::min(last_gait_state_.swing_duration_s, WaveStepExecutor::kMaximumSwingS);
        *outgoing_wave_height_m_ = std::min(*outgoing_wave_height_m_, measured_height);
        if (hold_s > 0.0 && requested_height < *outgoing_wave_height_m_) {
            tripod_height_descend_after_us_ = stamp + static_cast<std::uint64_t>(hold_s * 1e6);
        }
    }
    if (stage_lowering && stamp < tripod_height_descend_after_us_ && outgoing_wave_height_m_) {
        height_shaped_intent.twist.body_trans_m.z = std::max(requested_height, *outgoing_wave_height_m_);
    } else if (!walking_wave) {
        tripod_height_descend_after_us_ = 0;
        outgoing_wave_height_m_.reset();
    }

    MotionIntent preview_intent = height_shaped_intent;
    const CommandGovernorState preview_governor =
        command_governor_.preview(estimated, preview_intent, safety_state, last_gait_state_);
    const PlanarMotionCommand preview_planar = planarMotionCommand(preview_intent);
    const BodyTwist preview_twist = rawLocomotionTwistFromIntent(preview_intent, preview_planar);
    const uint64_t demand_now=intent.timestamp_us.isZero()?estimated.timestamp_us.value:intent.timestamp_us.value;
    const bool coordinate_gait=(estimated.probabilistic_control.native_simulation_bundle||
        (nativeGaitDemandSelected()&&nativeMotionPiSelected()&&nativeFootTrackingSelected()&&
         nativeLateralFeedforwardSelected()&&nativeLateralIntegralSelected()))&&
        active_mode==RobotMode::WALK&&!safety_state.inhibit_motion&&!safety_state.torque_cut;
    const auto preview_demand=nativeGaitDemand(estimated,preview_twist,body_.nativeMotionTrackingDiagnostics(),
        demand_now,coordinate_gait&&preview_governor.recovery_stage!=RecoveryStage::ActiveHold&&
        preview_governor.recovery_stage!=RecoveryStage::Settling);
    GaitState preview_gait = gait_.preview(estimated, preview_intent, safety_state, preview_demand.twist, preview_governor);
    protect_departures(preview_gait, true);
    const SupportAssessment current_support = assessSupportState(
        estimated, preview_intent, preview_gait, geometry_config::activeHexapodGeometry(), safety_state);

    static const bool prepare_entry_alternate = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_PREPARE_ENTRY_ALTERNATE");
        return value && std::string_view(value) == "1";
    }();
    auto& entry = wave_entry_preparation_;
    const bool entry_evidence = prepare_entry_alternate && wave_handoff_evidence &&
        !fallback.active && issued_targets && !gravity_feedforward_.enabled &&
        !wave_step_.active() && !preview_governor.freeze_phase;
    if (!entry_evidence) {
        entry = {};
    } else if (wave_step_previous_gait_ == GaitType::TRIPOD && !entry.deadline_us) {
        const auto report = previewWaveMotion(estimated, preview_gait, safety_state, current_support,
            geometry_config::activeHexapodGeometry(), preview_twist, control_dt_s);
        if (report) {
            entry.donor = report->donor;
            entry.deadline_us = stamp + static_cast<std::uint64_t>(kDrainLimitS * 1e6);
            if (trace_handoff) {
                std::fprintf(stderr, "[wave-entry-prepare] time_us=%llu donor=%d deadline_us=%llu\n",
                    static_cast<unsigned long long>(stamp), entry.donor,
                    static_cast<unsigned long long>(entry.deadline_us));
            }
        }
    }
    static const bool wave_motion_shadow = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_MOTION_SHADOW");
        return value && std::string_view(value) == "1";
    }();
    if (wave_motion_shadow && coordinate_gait && intent.gait == GaitType::WAVE && bus_ok &&
        estimated.probabilistic_control.native_simulation_bundle && estimated.estimation_evidence.simulated &&
        estimated.sample_id != 0 && demand_now != 0 && !wave_step_.active() && !preview_governor.freeze_phase &&
        preview_governor.recovery_stage != RecoveryStage::ActiveHold &&
        preview_governor.recovery_stage != RecoveryStage::Settling) {
        constexpr auto period_us = static_cast<std::uint64_t>(1e6 / hexapod_dynamics::kServoOmegaN);
        if (last_wave_motion_preview_us_ == 0 || demand_now < last_wave_motion_preview_us_ ||
            demand_now - last_wave_motion_preview_us_ >= period_us) {
            last_wave_motion_preview_us_ = demand_now;
            const auto report = previewWaveMotion(estimated, preview_gait, safety_state, current_support,
                geometry_config::activeHexapodGeometry(), preview_twist, control_dt_s);
            if (report) {
                std::fprintf(stderr,
                    "{\"kind\":\"wave_motion_shadow\",\"schema_version\":1,"
                    "\"time_us\":%llu,\"sample_id\":%llu,\"donor\":%d,"
                    "\"receivers\":[%d,%d,%d],\"lead_s\":%.9f,\"minimum_support_s\":%.9f,"
                    "\"nominal_support_s\":%.9f,\"scheduled_support_s\":%.9f,\"measured_horizon_s\":%.9f,"
                    "\"settling_horizon_s\":%.9f,\"half_planar_horizon_s\":%.9f,"
                    "\"limiting_legs\":[%d,%d,%d]}\n",
                    static_cast<unsigned long long>(demand_now),
                    static_cast<unsigned long long>(estimated.sample_id), report->donor,
                    report->receivers[0], report->receivers[1], report->receivers[2], report->lead_s,
                    report->minimum_support_s, report->nominal_support_s, report->scheduled_support_s,
                    report->measured_twist.duration_s,
                    report->settling_to_request.duration_s, report->settling_to_half_planar_request.duration_s,
                    report->measured_twist.limiting_leg, report->settling_to_request.limiting_leg,
                    report->settling_to_half_planar_request.limiting_leg);
            }
        }
    }

    MotionIntent governed_intent = height_shaped_intent;
    CommandGovernorState governor =
        command_governor_.apply(estimated, governed_intent, safety_state, last_gait_state_, &current_support);

    const PlanarMotionCommand planar = planarMotionCommand(governed_intent);
    TimePointUs command_clock = intent.timestamp_us;
    if (command_clock.isZero()) {
        command_clock = estimated.timestamp_us;
    }
    BodyTwist cmd_twist{};
    const bool recovery_hold_stage =
        governor.recovery_stage == RecoveryStage::ActiveHold ||
        governor.recovery_stage == RecoveryStage::Settling;
    {
        const auto loco_scope =
            profiler_ ? profiler_->scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::ControlPipelineLocoCommand))
                      : runtime_resource_monitoring::Profiler::Scope{};
        cmd_twist = recovery_hold_stage ? loco_cmd_.snapTo(BodyTwist{}, command_clock)
                                        : loco_cmd_.update(governed_intent, planar, command_clock);
        if (!recovery_hold_stage) {
            applyInPlaceTurnTranslationHold(estimated, governed_intent, cmd_twist);
        } else {
            turn_hold_.reset();
        }
        (void)loco_scope;
    }

    GaitState gait_state{};
    const auto gait_demand=nativeGaitDemand(estimated,cmd_twist,body_.nativeMotionTrackingDiagnostics(),
        command_clock.value,coordinate_gait&&!recovery_hold_stage);
    {
        const auto gait_scope =
            profiler_ ? profiler_->scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::ControlPipelineGait))
                      : runtime_resource_monitoring::Profiler::Scope{};
        gait_state = gait_.update(estimated, governed_intent, safety_state, gait_demand.twist, governor);
        protect_departures(gait_state, false);
        (void)gait_scope;
    }

    const auto& pose = estimated.body_twist_state;
    const bool exchange_requested = tripodBoundedReturnEnabled();
    const bool exchange_enabled = exchange_requested && nativeGaitHandoffScreenEnabled() &&
        estimated.probabilistic_control.native_simulation_bundle && coordinate_gait && bus_ok &&
        estimated.bus_ok && estimated.has_body_twist_state && !governor.freeze_phase &&
        !recovery_hold_stage && std::isfinite(pose.body_trans_m.z) &&
        std::isfinite(pose.twist_pos_rad.x) && std::isfinite(pose.twist_pos_rad.y) &&
        std::isfinite(pose.twist_pos_rad.z);
    static const bool independent_wave_step = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_STEP_EXECUTOR");
        return value && std::string_view(value) == "1";
    }();
    const bool coordinated_wave_exchange = waveSupportExchangeEnabled();
    const bool wave_step_screen = independent_wave_step || coordinated_wave_exchange;
    static const bool trace_steps = [] {
        const char* value = std::getenv("HEXAPOD_FOOTHOLD_REACH_TRACE");
        return value && std::string_view(value) == "1";
    }();
    const bool step_evidence = wave_step_screen && coordinate_gait && bus_ok && estimated.bus_ok &&
        estimated.valid && estimated.probabilistic_control.native_simulation_bundle &&
        !governor.freeze_phase && !recovery_hold_stage && estimated.has_foot_contact_observation &&
        estimated.has_body_twist_state && issued_targets && !gravity_feedforward_.enabled &&
        control_dt_s >= .001 && control_dt_s < .05 &&
        std::isfinite(pose.twist_pos_rad.z) && std::hypot(pose.twist_pos_rad.x, pose.twist_pos_rad.y) <= .20;
    const bool native_wave_step = step_evidence && governed_intent.gait == GaitType::WAVE;
    if (!step_evidence ||
        (governed_intent.gait != GaitType::WAVE && governed_intent.gait != GaitType::TRIPOD) ||
        (governed_intent.gait == GaitType::WAVE && wave_step_previous_gait_ != GaitType::WAVE) ||
        command_clock.value < contact_referenced_landing_us_) {
        contact_referenced_landing_us_ = 0;
    }
    if (coordinated_wave_exchange && trace_steps && governed_intent.gait == GaitType::WAVE &&
        (command_clock.value % 100'000 == 7'000)) {
        std::fprintf(stderr, "[wave-exchange-authority] time_us=%llu clock=%d native=%d valid=%d bus=%d "
                     "held=%d contacts=%d pose=%d issued=%d gravity_ff=%d dt_s=%.6f tilt=%.6f enabled=%d\n",
            static_cast<unsigned long long>(command_clock.value), coordinate_gait,
            estimated.probabilistic_control.native_simulation_bundle, estimated.valid, bus_ok && estimated.bus_ok,
            governor.freeze_phase || recovery_hold_stage, estimated.has_foot_contact_observation,
            estimated.has_body_twist_state, issued_targets != nullptr, gravity_feedforward_.enabled, control_dt_s,
            std::hypot(pose.twist_pos_rad.x, pose.twist_pos_rad.y), native_wave_step);
    }
    if (!native_wave_step) {
        wave_step_admit_ = false;
    } else if (loaded_wave_restart) {
        // Resume the coordinated WAVE path only after fresh stance has
        // replaced the interrupted opening.
        wave_step_admit_ = true;
    } else if (wave_step_previous_gait_ != GaitType::WAVE) {
        wave_step_admit_ = wave_step_previous_gait_ == GaitType::TRIPOD;
    }
    wave_step_previous_gait_ = step_evidence ? std::optional{governed_intent.gait} : std::nullopt;
    bool wave_step_recovery = false;
    const auto log_step_end = [&](const char* reason) {
        if (trace_steps) {
            std::fprintf(stderr, "[wave-step-end] time_us=%llu leg=%d start_us=%llu outcome=%s\n",
                static_cast<unsigned long long>(command_clock.value), wave_step_.leg(),
                static_cast<unsigned long long>(wave_step_.committedUs()), reason);
        }
    };
    const auto observed_toe_z = [&](int leg) {
        const Mat3 rotation = Mat3::rotZ(pose.twist_pos_rad.z) * Mat3::rotY(pose.twist_pos_rad.y) *
            Mat3::rotX(pose.twist_pos_rad.x);
        const Vec3 foot = LegFK{}.footInBodyFrame(estimated.leg_states[leg],
            geometry_config::activeHexapodGeometry().legGeometry[leg]).pos_body_m;
        return pose.body_trans_m.z + (rotation * foot).z;
    };
    const auto load_observed = [&](int leg) {
        return estimated.has_foot_normal_impulse && control_dt_s > 0.0 &&
            waveSwingFootLoaded(true, estimated.foot_normal_impulse_ns[leg] / control_dt_s, true);
    };
    const auto usable_joint_positions = [&](int leg) {
        const auto& quality = estimated.joint_state_quality[leg];
        return safety_state.leg_enabled[leg] && quality.position_valid &&
            quality.source == JointStateSource::Simulated;
    };
    const auto log_ordinary_end = [&](int leg, const char* reason) {
        std::fprintf(stderr, "[wave-step-ordinary-end] time_us=%llu leg=%d start_us=%llu outcome=%s\n",
            static_cast<unsigned long long>(command_clock.value), leg,
            static_cast<unsigned long long>(ordinary_wave_steps_[leg].startUs()), reason);
    };
    for (int leg = 0; wave_step_screen && leg < kNumLegs; ++leg) {
        auto& ordinary = ordinary_wave_steps_[leg];
        if (ordinary.active()) {
            const bool usable = step_evidence && usable_joint_positions(leg) &&
                (governed_intent.gait == GaitType::WAVE || governed_intent.gait == GaitType::TRIPOD);
            const auto outcome = ordinary.observe(command_clock.value, estimated.sample_id, usable,
                estimated.foot_contacts[leg], usable ? observed_toe_z(leg) - ordinary.groundZ() : 0.0,
                usable && load_observed(leg));
            if (outcome != DeferredWaveSwing::Outcome::Running) {
                log_ordinary_end(leg, outcome == DeferredWaveSwing::Outcome::Landed ? "landed" :
                    outcome == DeferredWaveSwing::Outcome::MissedLift ? "missed_lift" :
                    outcome == DeferredWaveSwing::Outcome::LandingTimeout ? "landing_timeout" : "interrupted");
            }
        }
        if (!step_evidence || gait_state.in_stance[leg]) {
            wave_step_finished_[leg] = false;
            // A measured-support reservation owns its own deadline across phase wrap.
            if (wave_step_deferred_[leg] && trace_steps && !ordinary.started() &&
                !(native_wave_step && body_.waveReleasePending(leg))) {
                std::fprintf(stderr, "[wave-step-skip] time_us=%llu leg=%d\n",
                    static_cast<unsigned long long>(command_clock.value), leg);
            }
            wave_step_deferred_[leg] = false;
            if (!ordinary.active()) ordinary = {};
        }
    }
    int completed_staged_wave_leg = -1;
    if (wave_step_.active()) {
        const int leg = wave_step_.leg();
        // Keep an owned measured return alive when ordinary WAVE admission
        // drops (mode/gait gate); joints and contact evidence still required.
        const bool owned_return = body_.measuredHandoffOwnsReturn(leg);
        const bool usable = (step_evidence || owned_return) && usable_joint_positions(leg);
        const unsigned previous_support_mask = wave_step_.currentSupportMask();
        bool contacting = estimated.foot_contacts[leg];
        bool loaded = usable && load_observed(leg);
        std::optional<WaveStepExecutor::SupportSample> reserved_sample;
        const auto* reservation = wave_step_.supportReservation();
        const bool fresh = usable && control_dt_s > 0.0 && raw_sim_sample &&
            raw_sim_sample->valid && raw_sim_sample->bus_ok &&
            raw_sim_sample->sample_id == estimated.sample_id &&
            raw_sim_sample->has_foot_contact_observation && raw_sim_sample->has_foot_normal_impulse;
        const bool use_plane_clearance = reservation && reservation->requires_plane_clearance;
        const bool has_plane_clearance = fresh && (raw_sim_sample->foot_plane_clearance_valid_mask & (1u << leg));
        const double gap = use_plane_clearance
            ? (has_plane_clearance ? raw_sim_sample->foot_plane_clearance_m[leg] : 0.0)
            : (usable ? observed_toe_z(leg) - wave_step_.groundZ() : 0.0);
        if (trace_steps && use_plane_clearance && has_plane_clearance) {
            std::fprintf(stderr,
                "{\"kind\":\"contact_wave_owned_clearance\",\"schema_version\":1,\"sample_id\":%llu,"
                "\"leg\":%d,\"clearance_m\":%.9g}\n",
                static_cast<unsigned long long>(estimated.sample_id), leg, gap);
        }
        if (reservation || wave_step_.needsAlternateLandingSample(command_clock.value)) {
            contacting = fresh && raw_sim_sample->foot_contacts[leg];
            loaded = contacting &&
                waveSwingFootLoaded(true, raw_sim_sample->foot_normal_impulse_ns[leg] / control_dt_s, true);
        }
        if (reservation) {
            if (fresh) {
                const auto& geometry = geometry_config::activeHexapodGeometry();
                auto support = assessSupportState(estimated, governed_intent, gait_state, geometry, safety_state);
                support.foot_xy_body_m = support.actual_foot_xy_body_m;
                if (reservation->backupsEnabled()) {
                    projectWaveSupportToGravityPlane(support, estimated, geometry);
                }
                const LocomotionStabilityConfig policy{};
                const double tilt = std::hypot(pose.twist_pos_rad.x, pose.twist_pos_rad.y);
                const double margin = policy.min_margin_required_m + std::clamp(.04 * tilt, 0.0, .05);
                const SupportExchangePose measured{pose.body_trans_m, pose.twist_pos_rad, {}, {}};
                unsigned outgoing = wave_step_.currentSupportMask();
                unsigned observed = 0;
                unsigned interval_loaded = 0;
                bool anchors_reachable = true;
                unsigned command_rejected = 0;
                for (int foot = 0; foot < kNumLegs; ++foot) {
                    if (const auto& anchor = reservation->stance_world[foot]) {
                        const auto& geo = geometry.legGeometry[foot];
                        Vec3 held = *anchor;
                        if (reservation->tracks_issued_height && issued_targets) {
                            const auto prior = LegFK{}.footInBodyFrame(issued_targets->leg_states[foot], geo);
                            held.z = measured.toWorld(prior.pos_body_m, 0.0).z;
                        }
                        const auto target = LegIK::solveReachableFoot(FootTarget{measured.toBody(held, 0.0)}, geo);
                        if (reservation->tracks_issued_stance) {
                            const auto travel = target && issued_targets
                                ? swingJointTravelTime(issued_targets->leg_states[foot], *target, geo,
                                                       walkSlewNoLoadFraction()) : std::nullopt;
                            // A foot whose issued anchor can no longer be
                            // followed cannot certify a receiving triangle.
                            if (!travel || *travel > control_dt_s + 1e-9) {
                                command_rejected |= 1u << foot;
                                continue;
                            }
                        } else {
                            outgoing |= 1u << foot;
                            anchors_reachable &= target.has_value();
                        }
                    }
                    if (usable_joint_positions(foot) && support.support_point_source[foot] == SupportPointSource::JointFk) {
                        const double raw_n = raw_sim_sample->foot_normal_impulse_ns[foot] / control_dt_s;
                        const bool raw_loaded = waveSwingFootLoaded(true, raw_n, true);
                        // A booked receiver can miss one impulse sample while its
                        // toe is still on the plane. Keep that foot in the existing
                        // one-interval bridge. Live triangles still require contact
                        // and the raw load gate.
                        bool planted_hold = false;
                        if (!raw_loaded && reservation->tracks_issued_height && reservation->stance_world[foot] &&
                            (raw_sim_sample->foot_plane_clearance_valid_mask & (1u << foot))) {
                            const double clearance = raw_sim_sample->foot_plane_clearance_m[foot];
                            planted_hold = std::isfinite(clearance) && std::abs(clearance) <= .001;
                            if (planted_hold && trace_steps) {
                                std::fprintf(stderr, "[wave-owned-load-hold] time_us=%llu leg=%d foot=%d "
                                    "raw_n=%.3f clearance_m=%.6f\n",
                                    static_cast<unsigned long long>(command_clock.value), leg, foot, raw_n, clearance);
                            }
                        }
                        if (raw_loaded || planted_hold) {
                            interval_loaded |= 1u << foot;
                            if (raw_loaded && raw_sim_sample->foot_contacts[foot]) observed |= 1u << foot;
                        }
                    }
                }
                const auto carries = [&](unsigned members) {
                    return waveLoadedTriangles(support, observed, members, margin, policy.support_inset_m) != 0;
                };
                const bool outgoing_loaded = carries(outgoing);
                reserved_sample = WaveStepExecutor::SupportSample{anchors_reachable && outgoing_loaded, 0};
                if (trace_steps && !reserved_sample->outgoing_loaded) {
                    std::fprintf(stderr,
                        "[wave-stance-support] time_us=%llu leg=%d reserved_mask=%u loaded_mask=%u reach=%d margin=%d command_rejected=%u\n",
                        static_cast<unsigned long long>(command_clock.value), leg, outgoing, observed,
                        anchors_reachable, outgoing_loaded, command_rejected);
                }
                if (reservation->allow_interval_continuation) {
                    reserved_sample->interval_supported = anchors_reachable &&
                        waveLoadedTriangles(support, interval_loaded, outgoing, margin, policy.support_inset_m) != 0;
                    for (int foot = 0; foot < kNumLegs; ++foot) {
                        if ((reservation->primary_mask | reservation->standby_mask) & (1u << foot)) {
                            reserved_sample->toe_world_z[foot] = observed_toe_z(foot);
                        }
                    }
                }
                if (reservation->backupsEnabled()) {
                    const unsigned pool = reservation->primary_mask | reservation->standby_mask;
                    const unsigned donor = 1u << leg;
                    reserved_sample->backup_triangles = waveLoadedTriangles(
                        support, observed, pool, margin, policy.support_inset_m);
                    if (reservation->allow_prequalified_backups && anchors_reachable) {
                        reserved_sample->interval_triangles = waveLoadedTriangles(
                            support, interval_loaded, pool, margin, policy.support_inset_m);
                    }
                    if (loaded) {
                        reserved_sample->incoming_triangles = waveLoadedTriangles(
                            support, observed, pool | donor, margin, policy.support_inset_m)
                            & ~reserved_sample->backup_triangles;
                    }
                } else if (loaded) {
                    for (int foot = 0; foot < kNumLegs; ++foot) {
                        if (!(outgoing & (1u << foot))) continue;
                        const unsigned incoming = (outgoing & ~(1u << foot)) | (1u << leg);
                        if (carries(incoming)) reserved_sample->incoming_triangles |= std::uint64_t{1} << incoming;
                    }
                }
            }
        }
        const auto pre_lift_stance = restore_lift_stance && fallback.owns_step && !fallback.completed_legs
            ? std::optional{wave_step_.fittedPlan().start} : std::nullopt;
        const auto outcome = wave_step_.observe(command_clock.value, estimated.sample_id,
                                                usable && (!use_plane_clearance || has_plane_clearance),
                                                contacting, gap, loaded, owned_fallback && fallback.owns_step,
                                                reserved_sample);
        if (outcome == WaveStepExecutor::Outcome::Running) {
            if (trace_steps && (wave_step_.usedIntervalContinuation() ||
                                previous_support_mask != wave_step_.currentSupportMask())) {
                std::fprintf(stderr, "[wave-standby-continue] time_us=%llu leg=%d from=%u to=%u interval=%d\n",
                    static_cast<unsigned long long>(command_clock.value), leg, previous_support_mask,
                    wave_step_.currentSupportMask(), wave_step_.usedIntervalContinuation());
            }
            const double duty = gait_state.duty_factor;
            gait_state.phase[leg] = duty + (1.0 - duty) * wave_step_.phase(command_clock.value, control_dt_s);
            gait_state.in_stance[leg] = false;
        } else {
            if (fallback.approach_return && fallback.approach_return->outgoing_leg == leg) {
                auto& approach = *fallback.approach_return;
                if (outcome == WaveStepExecutor::Outcome::Landed && issued_targets) {
                    approach.landed = true;
                    const auto& geometry = geometry_config::activeHexapodGeometry();
                    const Vec3 body = LegFK{}.footInBodyFrame(issued_targets->leg_states[leg],
                                                            geometry.legGeometry[leg]).pos_body_m;
                    const double elapsed_s = (command_clock.value - approach.hold.start_us) * 1e-6;
                    approach.hold.issued_anchors[leg] = approach.hold.brake.toWorld(body, elapsed_s);
                    gait_state.in_stance[leg] = true;
                    gait_state.stability_hold_stance[leg] = true;
                } else {
                    fallback.step_failed = true;
                    fallback.capture_aborted = true;
                }
            }
            if (owned_fallback && fallback.owns_step) {
                fallback.owns_step = false;
                if (outcome == WaveStepExecutor::Outcome::Landed) {
                    fallback.completed_legs |= 1u << leg;
                    if (pre_lift_stance) {
                        fallback.stance_return = ContactWaveFallback::StanceReturn{leg, *pre_lift_stance};
                        fallback.last_reach_adjustment_us = stamp;
                    }
                } else {
                    fallback.step_failed = true;
                    if (reacquired_lifts) fallback.capture_aborted = true;
                }
                if (reacquired_lifts && issued_targets) {
                    // End the owner on the last issued pose. The ordinary
                    // stance phase can be far from this foot after a hold.
                    const auto& geo = geometry_config::activeHexapodGeometry().legGeometry[leg];
                    capture_stance[leg] = FootTarget{
                        LegFK{}.footInBodyFrame(issued_targets->leg_states[leg], geo).pos_body_m};
                    gait_state.in_stance[leg] = true;
                    gait_state.stability_hold_stance[leg] = true;
                }
                if (trace_steps) {
                    std::fprintf(stderr,
                        "{\"kind\":\"contact_wave_owned_end\",\"schema_version\":1,\"time_us\":%llu,\"sample_id\":%llu,"
                        "\"leg\":%d,\"landed\":%s,\"outcome\":%d}\n",
                        static_cast<unsigned long long>(command_clock.value),
                        static_cast<unsigned long long>(estimated.sample_id), leg,
                        outcome == WaveStepExecutor::Outcome::Landed ? "true" : "false",
                        static_cast<int>(outcome));
                }
            }
            if (outcome == WaveStepExecutor::Outcome::Landed && wave_step_.followsGround()) {
                contact_referenced_landing_us_ = command_clock.value;
                if (wave_step_.stagedDeparture()) completed_staged_wave_leg = leg;
            }
            wave_step_finished_[leg] = !gait_state.in_stance[leg];
            wave_step_recovery = outcome == WaveStepExecutor::Outcome::LandingTimeout ||
                outcome == WaveStepExecutor::Outcome::Interrupted ||
                outcome == WaveStepExecutor::Outcome::SupportLost;
            log_step_end(outcome == WaveStepExecutor::Outcome::Landed ? "landed" :
                outcome == WaveStepExecutor::Outcome::MissedLift ? "missed_lift" :
                outcome == WaveStepExecutor::Outcome::LandingTimeout ? "landing_timeout" :
                outcome == WaveStepExecutor::Outcome::SupportLost ? "support_lost" : "interrupted");
        }
    }
    // Probe two serialized lifts with zero planar and yaw demand. The
    // settled hold establishes release proof independently of gait phase.
    if (owned_fallback && (!feedback_brake || reacquired_lifts) && native_wave_step &&
        settled_support && !fallback.step_failed &&
        std::popcount(fallback.completed_legs) < 2 && !wave_step_.active()) {
        const auto& geometry = geometry_config::activeHexapodGeometry();
        const SupportExchangePose stationary{pose.body_trans_m, pose.twist_pos_rad, {}, {}};
        const auto* preparation = !fallback.completed_legs && fallback.first_lift_support
            ? &*fallback.first_lift_support : nullptr;
        unsigned candidates = released_legs & ~fallback.completed_legs;
        if (preparation) {
            const auto pair = (std::uint64_t{1} << preparation->primary) | (std::uint64_t{1} << preparation->backup);
            candidates = (confirmed_support & pair) == pair &&
                backup_preload_step_m == 0.0 && reach_drop_step_m == 0.0 && backup_planar_step_m == 0.0
                ? candidates & (1u << preparation->donor) : 0;
        }
        for (int leg = 0; leg < kNumLegs; ++leg) {
            const unsigned donor = 1u << leg;
            if (!(candidates & donor) || !usable_joint_positions(leg) ||
                !(raw_sim_sample->foot_plane_clearance_valid_mask & donor)) continue;
            std::uint64_t triangles = confirmed_support;
            for (auto remaining = triangles; remaining; remaining &= remaining - 1) {
                const unsigned mask = std::countr_zero(remaining);
                if (mask & donor) triangles &= ~(std::uint64_t{1} << mask);
            }
            if (!triangles) continue;
            const auto& geo = geometry.legGeometry[leg];
            const auto& issued = issued_targets->leg_states[leg];
            const Vec3 measured = stationary.toWorld(
                LegFK{}.footInBodyFrame(estimated.leg_states[leg], geo).pos_body_m, 0.0);
            Vec3 landing = measured;
            if (reacquired_lifts) {
                const double gap = raw_sim_sample->foot_plane_clearance_m[leg];
                if (!std::isfinite(gap)) continue;
                // Exercise vertical lift and return at the same XY. Use the
                // collision plane to remove the measured toe's opening gap.
                landing = stationary.toWorld(LegFK{}.footInBodyFrame(issued, geo).pos_body_m, 0.0);
                landing.z = measured.z - gap;
            }
            // Start at the issued target so the first tick stays on the rate envelope.
            const auto plan = fitWaveWorldDeparture(stationary, geo, issued, issued, landing,
                WaveStepExecutor::kMaximumSwingS, WaveStepExecutor::kLandingGraceS,
                control_dt_s, walkSlewNoLoadFraction(), {.hold_apex = true, .prefer_clearance = reacquired_lifts});
            if (!plan) {
                if (trace_steps && command_clock.value % 100'000 == 7'000) {
                    std::fprintf(stderr, "[contact-wave-owned-fit] time_us=%llu leg=%d refused\\n",
                        static_cast<unsigned long long>(command_clock.value), leg);
                }
                continue;
            }
            WaveStepExecutor::SupportReservation reservation;
            reservation.initial_triangles = preparation
                ? (std::uint64_t{1} << preparation->primary) | (std::uint64_t{1} << preparation->backup)
                : triangles;
            reservation.primary_mask = preparation ? preparation->primary : std::countr_zero(triangles);
            reservation.prefer_measured_backup = preparation != nullptr;
            reservation.standby_mask = ((1u << kNumLegs) - 1u) & ~(reservation.primary_mask | donor);
            reservation.allow_interval_continuation = true;
            reservation.allow_prequalified_backups = true;
            reservation.allow_late_vertical_landing = true;
            reservation.requires_plane_clearance = true;
            reservation.accept_fixed_xy_touchdown = restore_lift_stance;
            reservation.hold_prepared_receivers = recover_grounded_reach && fallback.reach_drop_m > 0.0;
            auto& release_heights = reservation.initial_support_toe_z.emplace();
            for (int foot = 0; foot < kNumLegs; ++foot) {
                if (foot != leg) release_heights[foot] = observed_toe_z(foot);
            }
            if (!wave_step_.commit(leg, command_clock.value, estimated.sample_id, true,
                    *plan, landing.z, true, 0.0, WaveStepExecutor::kLandingGraceS, reservation)) continue;
            fallback.owns_step = true;
            gait_state.in_stance[leg] = false;
            gait_state.phase[leg] = std::nextafter(gait_state.duty_factor, 1.0);
            gait_state.stability_hold_stance[leg] = false;
            if (trace_steps) {
                std::fprintf(stderr,
                    "{\"kind\":\"contact_wave_owned_start\",\"schema_version\":1,\"time_us\":%llu,\"sample_id\":%llu,"
                    "\"leg\":%d,\"support_mask\":%u,\"backup_mask\":%u,\"receiver_dwell\":%s}\n",
                    static_cast<unsigned long long>(command_clock.value),
                    static_cast<unsigned long long>(estimated.sample_id), leg,
                    reservation.primary_mask, preparation ? preparation->backup : 0, receiver_dwell ? "true" : "false");
            }
            break;
        }
    }
    const bool manage_tripod_return = return_traction_screen && exchange_enabled &&
        governed_intent.gait == GaitType::TRIPOD && contact_referenced_landing_us_ &&
        command_clock.value - contact_referenced_landing_us_ <= kTripodReturnTractionUs;
    static const bool reserve_measured_return = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_TRIPOD_MEASURED_RETURN");
        return value && std::string_view(value) == "1";
    }();
    static const bool reserve_tripod_group = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_TRIPOD_GROUP_RETURN");
        return value && std::string_view(value) == "1";
    }();
    const auto* raw_sim_contacts = reserve_tripod_group && raw_sim_sample &&
        raw_sim_sample->sample_id == estimated.sample_id && raw_sim_sample->has_foot_normal_impulse &&
        raw_sim_sample->has_foot_contact_observation ? &raw_sim_sample->foot_contacts : nullptr;
    const TripodSupportExchange::Sample exchange_sample{estimated, safety_state,
        geometry_config::activeHexapodGeometry(), governed_intent.gait, command_clock.value, control_dt_s,
        manage_tripod_return, reserve_measured_return, reserve_tripod_group, raw_sim_contacts,
        completed_staged_wave_leg};
    const bool commanded_stop = intent.requested_mode == RobotMode::STAND &&
        active_mode == RobotMode::STAND && bus_ok && !safety_state.inhibit_motion && !safety_state.torque_cut;
    // Pre-slew requested demand: slew-limited cmd_twist cannot reverse past the
    // cosine gate in one 5 ms tick under the default linear accel cap.
    const PlanarMotionCommand requested_exchange = planarMotionCommand(intent);
    const auto requested_change = classifyRequestedMotionChange(
        previous_exchange_cmd_vx_, previous_exchange_cmd_vy_, previous_exchange_cmd_yaw_,
        requested_exchange.vx_mps, requested_exchange.vy_mps, requested_exchange.yaw_rate_radps,
        have_tripod_exchange_cmd_, intent.requested_mode == RobotMode::WALK);
    const bool command_reversed = exchange_enabled && tripod_exchange_.hasActiveMeasuredReturn() &&
        (requested_change == RequestedMotionChange::Reverse ||
         requested_change == RequestedMotionChange::Heading);
    const bool soft_stop_retain = exchange_enabled && tripod_exchange_.hasActiveMeasuredReturn() &&
        requested_change == RequestedMotionChange::Stop;
    if (bus_ok && !safety_state.inhibit_motion && !safety_state.torque_cut) {
        previous_exchange_cmd_vx_ = requested_exchange.vx_mps;
        previous_exchange_cmd_vy_ = requested_exchange.vy_mps;
        previous_exchange_cmd_yaw_ = requested_exchange.yaw_rate_radps;
        have_tripod_exchange_cmd_ = true;
    }
    if (exchange_requested && commanded_stop) {
        // STAND drops coordinate_gait / exchange_enabled. Hand the airborne
        // measured returns to the stop owner once on entry, then keep prepare
        // live while ownsActiveReturn() remains true.
        if (!previous_commanded_stop_) tripod_exchange_.reset(command_clock.value);
    } else if (command_reversed || soft_stop_retain) {
        tripod_exchange_.retainActiveReturns(
            command_clock.value, TripodSupportExchange::ReturnOwnership::CommandChange);
    } else if (exchange_requested && !exchange_enabled && !tripod_exchange_.ownsActiveReturn()) {
        tripod_exchange_.reset();
    }
    previous_commanded_stop_ = commanded_stop;
    const bool run_tripod_exchange = !wave_step_.active() &&
        (exchange_enabled || tripod_exchange_.ownsActiveReturn());
    if (run_tripod_exchange) {
        // Keep the scheduler phase from before the exchange substitutes foot targets.
        const auto scheduled = gait_state;
        tripod_exchange_.prepare(exchange_sample, have_last_gait_state_ ? &last_gait_state_ : nullptr, gait_state);
        if (const int leg = tripod_exchange_.targets().landed_tripod_leg; leg >= 0 &&
            gait_.adoptTripodTouchdown(scheduled, leg) && trace_steps) {
            std::fprintf(stderr, "[tripod-touchdown-phase] time_us=%llu leg=%d\n",
                static_cast<unsigned long long>(command_clock.value), leg);
        }
    }

    if (!braking_wave && !capture_fences_departures && coordinated_wave_exchange && native_wave_step && !wave_step_.active()) {
        const int donor = body_.waveReservedReleaseLeg(command_clock.value);
        if (donor >= 0 && safety_state.leg_enabled[donor] && gait_state.in_stance[donor]) {
            gait_state.phase[donor] = std::nextafter(gait_state.duty_factor, 1.0);
            gait_state.in_stance[donor] = false;
        }
    }

    {
        const auto stability_scope =
            profiler_ ? profiler_->scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::ControlPipelineStability))
                      : runtime_resource_monitoring::Profiler::Scope{};
        const LocomotionFeasibility pre_stability_feasibility = computeLocomotionFeasibility(
            estimated,
            governed_intent,
            gait_state,
            last_gait_state_,
            safety_state,
            geometry_config::activeHexapodGeometry(),
            locomotion_redesign_);
        locomotion_stability_.apply(
            estimated,
            governed_intent,
            gait_state,
            locomotion_redesign_.enable_feasibility_lift_gating ? &pre_stability_feasibility : nullptr,
            safety_state);
        (void)stability_scope;
    }

    if (run_tripod_exchange) {
        tripod_exchange_.resolve(exchange_sample, gravity_feedforward_.enabled ? nullptr : issued_targets,
                                 body_.tripodTravelPreviews(), gait_state);
    }

    applyHeldWaveReleaseClock(estimated, governed_intent, safety_state, command_clock, control_dt_s,
                             coordinate_gait, governor.freeze_phase, gait_state);
    if (!wave_step_screen) {
        applyWaveReplacementReservation(estimated, governed_intent, safety_state, command_clock, control_dt_s,
                                        coordinate_gait && bus_ok && estimated.bus_ok &&
                                            estimated.probabilistic_control.native_simulation_bundle &&
                                            nativeGaitHandoffScreenEnabled() &&
                                            !governor.freeze_phase && !recovery_hold_stage,
                                        gait_state);
    }

    applyOrdinaryWaveReleaseGate(estimated, safety_state, command_clock,
                                 native_wave_step && coordinated_wave_exchange && wave_step_admit_,
                                 trace_steps, gait_state);
    if (step_evidence && (native_wave_step || wave_step_.active())) {
        for (int leg = 0; leg < kNumLegs; ++leg) {
            const bool owned = wave_step_.active() && wave_step_.leg() == leg;
            if (coordinated_wave_exchange && native_wave_step && safety_state.leg_enabled[leg] &&
                body_.waveFollowingReceiverReserved(leg, command_clock.value)) {
                // A pending WAVE owner is already preparing this receiver.
                // Keep stance kinematics through the scheduler's phase wrap.
                if (!gait_state.in_stance[leg]) wave_step_deferred_[leg] = true;
                gait_state.in_stance[leg] = true;
                gait_state.phase[leg] = std::min(gait_state.phase[leg], std::nextafter(gait_state.duty_factor, 0.0));
                gait_state.stability_hold_stance[leg] = true;
                gait_state.support_liftoff_safe_to_lift[leg] = false;
                continue;
            }
            if (const auto* reservation = wave_step_.supportReservation(); reservation &&
                (reservation->stance_world[leg] ||
                    ((reservation->primary_mask | reservation->standby_mask) & (1u << leg)))) {
                gait_state.stability_hold_stance[leg] = true;
                gait_state.support_liftoff_safe_to_lift[leg] = false;
                if (!gait_state.in_stance[leg]) wave_step_deferred_[leg] = true;
                continue;
            }
            if (owned || gait_state.in_stance[leg]) continue;
            if (!estimated.foot_contacts[leg]) {
                if (coordinated_wave_exchange && wave_step_deferred_[leg]) {
                    gait_state.stability_hold_stance[leg] = true;
                } else if (!gait_state.stability_hold_stance[leg]) {
                    wave_step_deferred_[leg] = false;
                }
                continue;
            }
            const bool continuing = have_last_gait_state_ && !last_gait_state_.in_stance[leg] &&
                !last_gait_state_.stability_hold_stance[leg];
            const bool reserved = coordinated_wave_exchange && body_.waveSupportReserved(leg);
            if (wave_step_finished_[leg] ||
                (!continuing && (wave_step_.active() || reserved))) {
                gait_state.support_liftoff_safe_to_lift[leg] = false;
                gait_state.stability_hold_stance[leg] = true;
                if (!wave_step_finished_[leg] && !wave_step_deferred_[leg] && trace_steps) {
                    auto& ordinary = ordinary_wave_steps_[leg];
                    if (ordinary.active()) log_ordinary_end(leg, "interrupted");
                    ordinary = {};
                    std::fprintf(stderr, "[wave-step-defer] time_us=%llu leg=%d\n",
                        static_cast<unsigned long long>(command_clock.value), leg);
                }
                wave_step_deferred_[leg] = !wave_step_finished_[leg];
            } else if (wave_step_deferred_[leg]) {
                if (coordinated_wave_exchange) {
                    gait_state.stability_hold_stance[leg] = true;
                } else if (!gait_state.stability_hold_stance[leg]) {
                    wave_step_deferred_[leg] = false;
                }
            }
        }
        if (wave_step_.active() &&
            gait_state.stability_hold_stance[wave_step_.leg()] &&
            estimated.foot_contacts[wave_step_.leg()]) {
            const auto* stance = wave_step_.supportReservation();
            const int donor = wave_step_.leg();
            const double elapsed_s = (command_clock.value - wave_step_.startUs()) * 1e-6;
            // A staged ascent can still be touching during its vertical
            // segment. The issued reservation already checked support
            // this sample. Defer to its cutoff while the donor is unloaded.
            const bool prepared_ascent = stance && stance->tracks_issued_stance &&
                wave_step_.stagedDeparture() && wave_step_.fittedPlan().world_departure &&
                elapsed_s < wave_step_.fittedPlan().descent_start_s &&
                wave_step_.observedReservedSupport(command_clock.value, estimated.sample_id) &&
                !wave_step_.usedIntervalContinuation() && raw_sim_sample &&
                raw_sim_sample->sample_id == estimated.sample_id;
            const double normal_n = prepared_ascent
                ? raw_sim_sample->foot_normal_impulse_ns[donor] / control_dt_s : 0.0;
            const bool continuing_ascent = prepared_ascent && std::isfinite(normal_n) &&
                normal_n >= 0.0 && normal_n <= kWaveSwingReleaseLoadN;
            if (!continuing_ascent) {
                log_step_end("interrupted");
                wave_step_.interrupt();
                wave_step_recovery = true;
            }
        }
    }
    if (coordinated_wave_exchange && step_evidence && governed_intent.gait == GaitType::TRIPOD) {
        for (int leg = 0; leg < kNumLegs; ++leg) {
            // A deferral survives the ordinary phase gate. Retain an emitted
            // stance until this foot receives an authorized departure.
            if (wave_step_deferred_[leg] && !gait_state.in_stance[leg] &&
                !gait_state.support_liftoff_safe_to_lift[leg] && body_.emittedStance(leg)) {
                gait_state.stability_hold_stance[leg] = true;
            }
        }
    }
    static const bool verify_restart_release = [] {
        const char* reservation = std::getenv("HEXAPOD_NATIVE_WAVE_STANCE_RESERVATION");
        const char* backup = std::getenv("HEXAPOD_NATIVE_WAVE_SUPPORT_BACKUP");
        return reservation && std::string_view(reservation) == "1" &&
            backup && std::string_view(backup) == "1";
    }();
    if (loaded_wave_restart && verify_restart_release) handoff.restart_release.emplace();
    int restart_departure = -1;
    if (handoff.restart_release && governed_intent.gait == GaitType::WAVE) {
        unsigned staying = 0;
        unsigned candidates = 0;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (!safety_state.leg_enabled[leg] || !body_.emittedStance(leg)) continue;
            staying |= 1u << leg;
            if (!gait_state.in_stance[leg]) candidates |= 1u << leg;
        }

        WaveRestartReleaseProof::Triangles available{};
        unsigned loaded = 0;
        const bool fresh = wave_handoff_evidence && native_wave_step && have_last_gait_state_;
        if (fresh) {
            const auto& geometry = geometry_config::activeHexapodGeometry();
            auto support = assessSupportState(estimated, governed_intent, gait_state, geometry, safety_state);
            projectWaveSupportToGravityPlane(support, estimated, geometry);
            const LocomotionStabilityConfig policy{};
            const double tilt = std::hypot(pose.twist_pos_rad.x, pose.twist_pos_rad.y);
            const double margin = policy.min_margin_required_m + std::clamp(.04 * tilt, 0.0, .05);
            for (int leg = 0; leg < kNumLegs; ++leg) {
                if ((staying & (1u << leg)) && usable_joint_positions(leg) &&
                    support.support_point_source[leg] == SupportPointSource::JointFk &&
                    raw_sim_sample->foot_contacts[leg] &&
                    waveSwingFootLoaded(true, raw_sim_sample->foot_normal_impulse_ns[leg] / control_dt_s, true)) {
                    loaded |= 1u << leg;
                }
            }
            for (int leg = 0; leg < kNumLegs; ++leg) {
                available[leg] = waveLoadedTriangles(
                    support, loaded, staying & ~(1u << leg), margin, policy.support_inset_m);
            }
        }
        const auto confirmed = handoff.restart_release->observe(
            fresh ? raw_sim_sample->sample_id : 0, available);
        // Keep all other candidates planted so no simultaneous departure can
        // consume a member of the triangle that authorizes this one.
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (!(candidates & (1u << leg))) continue;
            if (restart_departure < 0 && confirmed[leg] &&
                gait_state.support_liftoff_safe_to_lift[leg] && !gait_state.stability_hold_stance[leg]) {
                restart_departure = leg;
                continue;
            }
            gait_state.in_stance[leg] = true;
            gait_state.phase[leg] = 0.0;
            gait_state.stability_hold_stance[leg] = true;
            gait_state.support_liftoff_safe_to_lift[leg] = false;
        }
        if (trace_steps && candidates) {
            const auto triangles = restart_departure >= 0 ? confirmed[restart_departure] : 0;
            std::fprintf(stderr,
                "[wave-restart-release-proof] time_us=%llu candidates=%u loaded=%u admit=%d triangles=%llu\n",
                static_cast<unsigned long long>(command_clock.value), candidates, loaded, restart_departure,
                static_cast<unsigned long long>(triangles));
        }
    }
    const bool no_leg_safe_to_lift = std::none_of(
        gait_state.support_liftoff_safe_to_lift.begin(),
        gait_state.support_liftoff_safe_to_lift.end(),
        [](const bool safe) { return safe; });
    const bool all_legs_held = std::all_of(
        gait_state.stability_hold_stance.begin(),
        gait_state.stability_hold_stance.end(),
        [](const bool hold) { return hold; });
    const SupportAssessment post_stability_support = assessSupportState(
        estimated, governed_intent, gait_state, geometry_config::activeHexapodGeometry(), safety_state);
    LocomotionFeasibility locomotion_feasibility = computeLocomotionFeasibility(
        estimated,
        governed_intent,
        gait_state,
        last_gait_state_,
        safety_state,
        geometry_config::activeHexapodGeometry(),
        locomotion_redesign_);
    const bool high_demand_walk =
        governor.requested_planar_speed_mps >= 0.18 ||
        governor.requested_yaw_rate_radps >= 0.35;
    const bool support_deadlocked = no_leg_safe_to_lift && all_legs_held;
    const bool sparse_support_deadlocked =
        post_stability_support.support_count <= 2 &&
        post_stability_support.uncertain_support_count == 0;
    const bool legacy_force_recovery_hold =
        governed_intent.requested_mode == RobotMode::WALK &&
        high_demand_walk &&
        sparse_support_deadlocked &&
        gait_state.static_stability_margin_m <= 0.0 &&
        support_deadlocked;
    const bool force_recovery_hold = wave_step_recovery || (locomotion_redesign_.enable_feasibility_recovery
                                         ? locomotion_feasibility.recovery_recommended
                                         : legacy_force_recovery_hold);
    if (force_recovery_hold &&
        governor.recovery_stage != RecoveryStage::ActiveHold &&
        governor.recovery_stage != RecoveryStage::Settling) {
        command_governor_.latchRecoveryHold(command_clock);
    }

    const bool hold_like_stage_before_finalize =
        force_recovery_hold ||
        governor.recovery_stage == RecoveryStage::ActiveHold ||
        governor.recovery_stage == RecoveryStage::Settling;
    if (hold_like_stage_before_finalize) {
        wave_reservation_.reset();
        if (wave_step_.active()) log_step_end("interrupted");
        wave_step_.interrupt();
        gait_state.in_stance.fill(true);
        gait_state.stability_hold_stance.fill(true);
        gait_state.step_length_m = 0.0;
        gait_state.stride_phase_rate_hz = FrequencyHz{0.0};
    }

    const SupportAssessment final_support = assessSupportState(
        estimated, governed_intent, gait_state, geometry_config::activeHexapodGeometry(), safety_state);
    governor = command_governor_.finalizeRecovery(
        estimated, governed_intent, safety_state, gait_state, final_support, governor, command_clock);
    locomotion_feasibility.height = evaluateHeightPolicySnapshot(
        estimated, governed_intent, gait_state, governor, locomotion_redesign_);

    MotionIntent body_intent = governed_intent;
    const bool recovery_force_stand =
        governor.recovery_stage == RecoveryStage::ActiveHold ||
        governor.recovery_stage == RecoveryStage::Settling;
    if (recovery_force_stand) {
        wave_reservation_.reset();
        if (wave_step_.active()) log_step_end("interrupted");
        wave_step_.interrupt();
        cmd_twist = loco_cmd_.snapTo(BodyTwist{}, command_clock);
        gait_state.in_stance.fill(true);
        gait_state.stability_hold_stance.fill(true);
        gait_state.step_length_m = 0.0;
        gait_state.stride_phase_rate_hz = FrequencyHz{0.0};
        body_intent.requested_mode = RobotMode::STAND;
        body_intent.speed_mps = LinearRateMps{};
        body_intent.cmd_vx_mps = LinearRateMps{};
        body_intent.cmd_vy_mps = LinearRateMps{};
        body_intent.cmd_yaw_radps = AngularRateRadPerSec{};
        body_intent.twist.body_trans_m.x = 0.0;
        body_intent.twist.body_trans_m.y = 0.0;
        body_intent.twist.body_trans_mps = VelocityMps3{};
        body_intent.twist.twist_vel_radps = AngularVelocityRadPerSec3{};
    }

    if (exchange_enabled && (hold_like_stage_before_finalize || recovery_force_stand)) {
        tripod_exchange_.reset();
    }

    retain_braking_stance(gait_state);
    static const bool approach_plan_shadow = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_APPROACH_PLAN_SHADOW");
        return value && std::string_view(value) == "1";
    }();
    if ((approach_plan_shadow || approach_flight_tracking) && approaching_stance &&
        !capture_fences_departures && stage_safe && issued_targets && !wave_step_.active() &&
        !hold_like_stage_before_finalize && !recovery_force_stand) {
        // Use the pre-output sample and the last commands that reached IK.
        // This observes the scheduler's proposed departure without replacing it.
        const auto& geometry = geometry_config::activeHexapodGeometry();
        const LocomotionStabilityConfig stability{};
        const Mat3 rotation = Mat3::rotZ(pose.twist_pos_rad.z) *
            Mat3::rotY(pose.twist_pos_rad.y) * Mat3::rotX(pose.twist_pos_rad.x);
        WaveApproachRequest request;
        request.brake = {pose.body_trans_m, pose.twist_pos_rad, rotation * pose.body_trans_mps.raw(),
                         pose.twist_vel_radps, kCaptureResponseS};
        request.projected_com_body_m = {current_support.projected_com_xy_m.x,
                                        current_support.projected_com_xy_m.y, 0.0};
        request.loaded_triangles = confirmed_approach_support;
        request.dt_s = control_dt_s;
        request.rate_scale = walkSlewNoLoadFraction();
        request.margin_m = stability.min_margin_required_m +
            std::clamp(.04 * std::hypot(pose.twist_pos_rad.x, pose.twist_pos_rad.y), 0.0, .05);
        request.inset_m = stability.support_inset_m;
        const bool fresh = raw_sim_sample && raw_sim_sample->valid && raw_sim_sample->bus_ok &&
            raw_sim_sample->sample_id == estimated.sample_id &&
            raw_sim_sample->has_foot_contact_observation && raw_sim_sample->has_foot_normal_impulse;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (!safety_state.leg_enabled[leg]) continue;
            if (body_.emittedStance(leg)) request.stance_mask |= 1u << leg;
            else request.flight_in_progress = true;
            if (!fresh || !usable_joint_positions(leg)) continue;
            const auto measured_foot = LegFK{}.footInBodyFrame(
                estimated.leg_states[leg], geometry.legGeometry[leg]).pos_body_m;
            request.plants[leg] = WaveApproachFoot{issued_targets->leg_states[leg],
                estimated.leg_states[leg], request.brake.toWorld(measured_foot, 0.0)};
        }
        unsigned flight_mask = 0;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (safety_state.leg_enabled[leg] && !body_.emittedStance(leg)) flight_mask |= 1u << leg;
        }
        // Reserve the brake as soon as a single inherited flight has
        // physical proof and the next scheduled donor can stay planted.
        int next_donor = -1;
        if (approach_contact_fresh && std::popcount(flight_mask) == 1 &&
            issued_wave_flights_[std::countr_zero(flight_mask)].clear_samples >= 2) {
            for (int leg = 0; leg < kNumLegs; ++leg) {
                if (!(request.stance_mask & (1u << leg))) continue;
                if (next_donor < 0 || !gait_state.in_stance[leg] ||
                    gait_state.phase[leg] > gait_state.phase[next_donor]) next_donor = leg;
            }
        }
        for (int leg = 0; leg < kNumLegs; ++leg) {
            const auto bit = 1u << leg;
            if (!(request.stance_mask & bit) || (gait_state.in_stance[leg] && leg != next_donor)) continue;
            request.donor = leg;
            request.donor_unloaded = (released_legs & bit) != 0;
            request.remaining_s = gait_state.in_stance[leg] ? kCapturePathS : gait_state.swing_duration_s *
                std::clamp((1.0 - gait_state.phase[leg]) / (1.0 - gait_state.duty_factor), 0.0, 1.0);
            const bool plane_known = fresh && request.plants[leg] &&
                (raw_sim_sample->foot_plane_clearance_valid_mask & bit) &&
                std::isfinite(raw_sim_sample->foot_plane_clearance_m[leg]);
            WaveApproachPlan plan;
            if (plane_known) {
                // First compare a vertical return at current XY. This
                // separates release feasibility from a new foothold choice.
                request.touchdown_world = request.plants[leg]->planted_world;
                request.touchdown_world.z -= raw_sim_sample->foot_plane_clearance_m[leg];
                plan = planWaveApproach(request, geometry);
            }
            std::fprintf(stderr,
                "{\"kind\":\"wave_approach_plan_shadow\",\"schema_version\":1,"
                "\"time_us\":%llu,\"sample_id\":%llu,\"leg\":%d,\"remaining_s\":%.9g,"
                "\"stance_mask\":%u,\"triangles\":%llu,\"unloaded\":%s,"
                "\"prior_flight\":%s,\"brake_mask\":%u,\"flight_mask\":%u,\"limit\":%d}\n",
                static_cast<unsigned long long>(command_clock.value),
                static_cast<unsigned long long>(estimated.sample_id), leg, request.remaining_s,
                request.stance_mask, static_cast<unsigned long long>(request.loaded_triangles),
                request.donor_unloaded ? "true" : "false",
                request.flight_in_progress ? "true" : "false", plan.brake_mask, plan.flight_mask,
                static_cast<int>(plan.limit));
            if (!approach_contact_fresh || !plane_known || std::popcount(flight_mask) != 1 ||
                !plan.brake_mask || plan.swing) continue;
            const int outgoing = std::countr_zero(flight_mask);
            const auto& flight = issued_wave_flights_[outgoing];
            if (flight.clear_samples < 2 || flight.deadline_us <= command_clock.value ||
                !request.plants[outgoing] ||
                !(raw_sim_sample->foot_plane_clearance_valid_mask & flight_mask)) continue;

            const double remaining_s = (flight.deadline_us - command_clock.value) * 1e-6;
            request.remaining_s = std::max(remaining_s, kCapturePathS);
            const double ground_z = request.plants[outgoing]->planted_world.z -
                raw_sim_sample->foot_plane_clearance_m[outgoing];
            const auto fit_return = [&](const SupportExchangePose& brake) {
                auto fitted = fitWaveApproachReturn(brake, geometry.legGeometry[outgoing],
                    issued_targets->leg_states[outgoing], ground_z, remaining_s, control_dt_s,
                    request.rate_scale);
                const auto timing_mode = wavePlantTimingMode();
                if (!fitted || timing_mode == WavePlantTimingMode::Off) return fitted;
                const auto timing = estimated.joint_state_quality[outgoing].velocity_valid
                    ? forecastWorldSwingTiming(*fitted, brake, geometry.legGeometry[outgoing],
                        estimated.leg_states[outgoing], ground_z, control_dt_s,
                        WaveStepExecutor::landingConfirmationReserveS(control_dt_s), true)
                    : std::nullopt;
                const bool fits = timing && timing->fits();
                if (trace_steps) {
                    std::fprintf(stderr, "[wave-plant-timing] stage=return time_us=%llu leg=%d "
                        "fit=%d clear_s=%.6f band_s=%.6f slack_s=%.6f peak_mm=%.3f\n",
                        static_cast<unsigned long long>(command_clock.value), outgoing, fits,
                        timing ? timing->clear_s.value_or(-1.0) : -1.0,
                        timing ? timing->plane_band_s.value_or(-1.0) : -1.0,
                        timing ? timing->confirmation_slack_s.value_or(-1.0) : -1.0,
                        timing ? 1000.0 * timing->peak_clearance_m : 0.0);
                }
                if (timing_mode == WavePlantTimingMode::Gate && !fits) fitted.reset();
                return fitted;
            };
            auto hold = planWaveApproach(request, geometry);
            auto fitted = hold.brake_mask ? fit_return(request.brake) : std::nullopt;
            bool recover_height = false;
            const double requested_height = requested_intent.twist.body_trans_m.z;
            if (!fitted && std::isfinite(requested_height) && requested_height >= .04 &&
                requested_height < request.brake.origin_world.z) {
                // An overshoot spends swing and receiver reach. Evaluate a
                // return toward the requested height on the same path for
                // every planted joint and the returning foot.
                auto recovery = request;
                recovery.brake.velocity_world.z =
                    (requested_height - recovery.brake.origin_world.z) / kCaptureResponseS;
                const auto lowered_hold = planWaveApproach(recovery, geometry);
                if (lowered_hold.brake_mask) {
                    if (const auto lowered = fit_return(recovery.brake)) {
                        request.brake = recovery.brake;
                        hold = lowered_hold;
                        fitted = lowered;
                        recover_height = true;
                    }
                }
            }
            if (trace_steps) {
                std::fprintf(stderr, "[wave-approach-return-fit] time_us=%llu leg=%d deadline_us=%llu stance=%u fit=%d recover_height=%d\n",
                    static_cast<unsigned long long>(command_clock.value), outgoing,
                    static_cast<unsigned long long>(flight.deadline_us), hold.brake_mask,
                    fitted.has_value(), recover_height);
            }
            if (!fitted) continue;

            WaveStepExecutor::SupportReservation support;
            support.primary_mask = hold.brake_mask;
            support.standby_mask = request.stance_mask & ~hold.brake_mask;
            support.initial_triangles = request.loaded_triangles;
            support.requires_plane_clearance = true;
            support.accept_fixed_xy_touchdown = true;
            support.allow_interval_continuation = true;
            support.initial_support_toe_z.emplace();
            for (int foot = 0; foot < kNumLegs; ++foot) {
                if (request.stance_mask & (1u << foot)) {
                    (*support.initial_support_toe_z)[foot] = observed_toe_z(foot);
                }
            }
            if (!wave_step_.adoptGroundReturn(outgoing, command_clock.value, estimated.sample_id, true,
                    flight.deadline_us, *fitted, ground_z,
                    WaveStepExecutor::landingConfirmationReserveS(control_dt_s), support)) continue;

            WaveCapture capture{.brake = request.brake, .start_us = command_clock.value,
                                .support_mask = hold.brake_mask};
            for (int foot = 0; foot < kNumLegs; ++foot) {
                if (!(request.stance_mask & (1u << foot))) continue;
                capture.issued_anchors[foot] = request.brake.toWorld(LegFK{}.footInBodyFrame(
                    issued_targets->leg_states[foot], geometry.legGeometry[foot]).pos_body_m, 0.0);
            }
            fallback.approach_return = ContactWaveFallback::ApproachReturn{capture, outgoing};
            fallback.approach_scale = 0.0;
            if (trace_steps) {
                std::fprintf(stderr, "[wave-approach-return-start] time_us=%llu leg=%d held=%d support=%u\n",
                    static_cast<unsigned long long>(command_clock.value), outgoing, leg, hold.brake_mask);
            }
            break;
        }
    }
    if (fallback.approach_return && !fallback.approach_return->landed && !wave_step_.active()) {
        fallback.capture_aborted = true;
        fallback.step_failed = true;
    }
    const bool hold_approach = fallback.approach_return && !fallback.capture_aborted &&
        stage_safe && !hold_like_stage_before_finalize && !recovery_force_stand;
    if (hold_approach) {
        const auto& approach = *fallback.approach_return;
        const auto& hold = approach.hold;
        const double elapsed_s = (command_clock.value - hold.start_us) * 1e-6;
        for (int foot = 0; foot < kNumLegs; ++foot) {
            const auto& anchor = hold.issued_anchors[foot];
            if (!anchor || !safety_state.leg_enabled[foot]) continue;
            capture_stance[foot] = FootTarget{hold.brake.toBody(*anchor, elapsed_s)};
            gait_state.in_stance[foot] = true;
            gait_state.stability_hold_stance[foot] = true;
            gait_state.support_liftoff_safe_to_lift[foot] = false;
        }
        if (!approach.landed && wave_step_.active()) {
            gait_state.in_stance[approach.outgoing_leg] = false;
            gait_state.stability_hold_stance[approach.outgoing_leg] = false;
        }
    }
    if (reacquired_lifts && fallback.step_failed && issued_targets) {
        // The recovery governor can request STAND before the output stage.
        // Retain the issued pose through that hold, including the former donor.
        const auto& geometry = geometry_config::activeHexapodGeometry();
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (!safety_state.leg_enabled[leg]) continue;
            capture_stance[leg] = FootTarget{LegFK{}.footInBodyFrame(
                issued_targets->leg_states[leg], geometry.legGeometry[leg]).pos_body_m};
        }
    }
    bool use_entry_stance_targets = false;
    std::optional<BodyController::WaveEntryBooking> entry_booking;
    const bool entry_booked = entry_evidence && entry.transfer && entry.donor >= 0 &&
        body_.waveReleasePending(entry.donor);
    if (entry_booked) {
        entry.ready = true;
        entry_booking = BodyController::WaveEntryBooking{
            entry.donor, entry.transfer->support_mask, entry.backup_mask};
    }
    const int entry_release_donor = entry_booked ? body_.waveReservedReleaseLeg(command_clock.value) : -1;
    bool hold_entry = entry_evidence && entry.deadline_us && entry.donor >= 0 &&
        (!entry.ready || entry_booked) &&
        !hold_like_stage_before_finalize && !recovery_force_stand && !wave_step_.active();
    if (hold_entry && !entry_booked && stamp >= entry.deadline_us) {
        hold_entry = false;
        entry.ready = true;
        if (trace_handoff) {
            std::fprintf(stderr, "[wave-entry-prepare-end] time_us=%llu outcome=deadline\n",
                static_cast<unsigned long long>(stamp));
        }
    }
    if (hold_entry) {
        const auto& geometry = geometry_config::activeHexapodGeometry();
        const auto& pose = estimated.body_twist_state;
        const LocomotionStabilityConfig policy{};
        const SupportExchangePose measured{pose.body_trans_m, pose.twist_pos_rad, {}, {}};
        auto support = assessSupportState(estimated, governed_intent, gait_state, geometry, safety_state);
        support.foot_xy_body_m = support.actual_foot_xy_body_m;
        const Vec3 com{support.projected_com_xy_m.x, support.projected_com_xy_m.y, 0.0};
        projectWaveSupportToGravityPlane(support, estimated, geometry);
        const double margin = policy.min_margin_required_m +
            std::clamp(.04 * std::hypot(pose.twist_pos_rad.x, pose.twist_pos_rad.y), 0.0, .05);
        unsigned loaded = 0;
        unsigned planted = 0;
        unsigned issuing_stance = 0;
        double stance_load_n = 0.0;
        WaveAlternateSupportRequest request;
        request.pose = measured;
        request.projected_com_body_m = com;
        request.margin_m = margin;
        request.inset_m = policy.support_inset_m;
        request.dt_s = control_dt_s;
        request.rate_scale = walkSlewNoLoadFraction();
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (!usable_joint_positions(leg) || !body_.emittedStance(leg)) continue;
            const auto bit = 1u << leg;
            issuing_stance |= bit;
            if (!gait_state.in_stance[leg] && leg != entry_release_donor) {
                // Own the stance command even if the ordinary schedule has
                // entered swing and this prospective receiver is unloaded.
                const double end = std::nextafter(gait_state.duty_factor, 0.0);
                gait_state.phase[leg] = std::clamp(last_gait_state_.phase[leg], 0.0, end);
                gait_state.in_stance[leg] = true;
                gait_state.stability_hold_stance[leg] = true;
                gait_state.support_liftoff_safe_to_lift[leg] = false;
            }
            if (!(raw_sim_sample->foot_plane_clearance_valid_mask & bit) ||
                !(std::abs(raw_sim_sample->foot_plane_clearance_m[leg]) <= .002)) continue;
            planted |= bit;
            const auto& geo = geometry.legGeometry[leg];
            const auto& state = estimated.leg_states[leg];
            const Vec3 foot = measured.toWorld(LegFK{}.footInBodyFrame(state, geo).pos_body_m, 0.0);
            request.feet[leg] = WaveApproachFoot{issued_targets->leg_states[leg], state, foot};
            const double normal_n = raw_sim_sample->foot_normal_impulse_ns[leg] / control_dt_s;
            if (raw_sim_sample->foot_contacts[leg] && std::isfinite(normal_n) && normal_n > 0.0) {
                stance_load_n += normal_n;
                if (waveSwingFootLoaded(true, normal_n, true)) loaded |= bit;
            }
        }
        request.eligible_mask = planted & ~(1u << entry.donor);
        request.maximum_body_drop_m = std::clamp(
            pose.body_trans_m.z - governed_intent.twist.body_trans_m.z, 0.0, foot_reachability::kPlanningInsetM);
        const auto triangles = waveLoadedTriangles(support, loaded, request.eligible_mask,
                                                    margin, policy.support_inset_m);
        // The donor remains planted during preparation. Its fresh load
        // may back a stationary ground recovery, but never a release.
        const bool grounded_recovery = waveLoadedTriangles(support, loaded, planted,
            margin, policy.support_inset_m) != 0;
        if (entry.transfer) {
            auto& path = *entry.transfer;
            const auto live = std::uint64_t{1} << path.support_mask;
            const auto backup = std::uint64_t{1} << entry.backup_mask;
            const bool contact_ready = (triangles & live) && (triangles & backup);
            const bool consecutive = entry.last_sample && estimated.sample_id == entry.last_sample + 1;
            const unsigned previous_samples = entry.prepared_samples;
            entry.prepared_samples = contact_ready ?
                (consecutive ? std::min(2u, entry.prepared_samples + 1) : 1u) : 0u;
            entry.last_sample = estimated.sample_id;
            if (!entry_booked && entry.prepared_samples >= 2) {
                entry_booking = BodyController::WaveEntryBooking{entry.donor, path.support_mask, entry.backup_mask};
                // Offer a whole departure slot to the coordinator with the
                // prepared donor still issuing stance.
                gait_state.phase[entry.donor] = std::nextafter(gait_state.duty_factor, 0.0);
                gait_state.in_stance[entry.donor] = true;
                if (trace_handoff && previous_samples < 2) {
                    std::fprintf(stderr, "[wave-entry-prepare-end] time_us=%llu outcome=ready primary=%u alternate=%u\n",
                        static_cast<unsigned long long>(stamp), path.support_mask, entry.backup_mask);
                }
            }
            // Retain the preceding issued stance through an endpoint gap.
            // A gap clears release evidence and spends the original deadline.
            if (triangles && consecutive) {
                entry.advance_s = std::min(entry.advance_s + control_dt_s, entry.transfer_s);
            }
        } else if (issuing_stance == ((1u << kNumLegs) - 1u) && triangles) {
            double best_clearance = -1.0;
            for (auto offered = triangles; offered; offered &= offered - 1) {
                const unsigned mask = std::countr_zero(offered);
                auto candidate = support;
                for (int foot = 0; foot < kNumLegs; ++foot) {
                    candidate.effective_support[foot] = (mask & (1u << foot)) != 0;
                }
                const double clearance = supportPolygonClearanceExcludingLeg(candidate, -1, margin,
                                                                             policy.support_inset_m);
                if (clearance > best_clearance) {
                    best_clearance = clearance;
                    request.primary_mask = mask;
                }
            }
            std::array<int, 3> receivers{};
            std::array<Vec3, 3> anchors{};
            std::size_t count = 0;
            for (int foot = 0; foot < kNumLegs; ++foot) {
                if (!(request.primary_mask & (1u << foot))) continue;
                receivers[count] = foot;
                anchors[count++] = request.feet[foot]->planted_world;
            }
            const Mat3 rotation = Mat3::rotZ(pose.twist_pos_rad.z) * Mat3::rotY(pose.twist_pos_rad.y) *
                Mat3::rotX(pose.twist_pos_rad.x);
            SupportExchangePose moving = measured;
            // The support must survive the requested WAVE motion after the
            // temporary drain has slowed the chassis.
            moving.velocity_world = rotation * preview_twist.linear_mps;
            moving.angular_rate_body = preview_twist.angular_radps;
            request.replace_leg = forecastWaveSupport(moving, geometry.legGeometry, receivers, anchors,
                com, kDrainLimitS, margin, policy.support_inset_m).limiting_leg;
            if (request.replace_leg < 0) {
                request.replace_leg = *std::min_element(receivers.begin(), receivers.end(), [&](int a, int b) {
                    return raw_sim_sample->foot_normal_impulse_ns[a] < raw_sim_sample->foot_normal_impulse_ns[b];
                });
            }
            const double settling_s = kCaptureResponseS + WaveStepExecutor::landingConfirmationReserveS(control_dt_s);
            request.preparation_s = (entry.deadline_us - stamp) * 1e-6 - settling_s;
            auto adjustment = planWaveAlternateSupport(request, geometry);
            if (trace_handoff) {
                std::fprintf(stderr, "[wave-entry-alternate-fit] time_us=%llu donor=%d primary=%u replace=%d "
                    "alternate=%u shift_mm=%.3f drop_mm=%.3f fits=%d limit=%d limit_leg=%d available_ms=%.3f\n",
                    static_cast<unsigned long long>(stamp), entry.donor, request.primary_mask,
                    request.replace_leg, adjustment.backup_mask, 1e3 * std::hypot(
                        adjustment.body_shift_world.x, adjustment.body_shift_world.y),
                    -1e3 * adjustment.body_shift_world.z, adjustment.preparation_fits, static_cast<int>(adjustment.limit), adjustment.limiting_leg,
                    request.preparation_s * 1e3);
            }
            if (adjustment.preparation_fits) {
                WaveCapture transfer{.brake = measured, .support_mask = request.primary_mask};
                transfer.brake.velocity_world = adjustment.body_shift_world * (1.0 / request.preparation_s);
                entry.transfer = transfer;
                entry.transfer_s = request.preparation_s;
                entry.backup_mask = adjustment.backup_mask;
            }
        }
        if (entry.transfer || grounded_recovery) {
            const unsigned reserved_feet = entry.transfer
                ? entry.backup_mask | entry.transfer->support_mask : planted;
            // While the outgoing tripod is still landing, reserve half an
            // equal share of the current stance load for each planted
            // receiver. Correct it while a measured triangle is still live.
            const double reserve_n = entry.transfer ? kWaveSwingReleaseLoadN :
                std::max(kWaveSwingReleaseLoadN, stance_load_n / kNumLegs);
            Vec3 body_step{};
            if (entry.transfer) {
                const auto& transfer = *entry.transfer;
                const Vec3 reference = transfer.brake.toWorld({}, entry.advance_s);
                const Vec3 feedforward = entry.advance_s < entry.transfer_s
                    ? transfer.brake.velocity_world : Vec3{};
                Vec3 velocity = feedforward + (reference - measured.origin_world) * (1.0 / kCaptureResponseS);
                if (entry_booked && (triangles & (std::uint64_t{1} << transfer.support_mask))) {
                    // The settled body and stance feet can drift after
                    // booking. Correct against the current measured overlap
                    // while the booked primary still supports the chassis.
                    auto correction = request;
                    correction.primary_mask = transfer.support_mask;
                    correction.eligible_mask = entry.backup_mask;
                    correction.replace_leg = std::countr_zero(transfer.support_mask & ~entry.backup_mask);
                    correction.preparation_s = kCaptureResponseS;
                    correction.maximum_body_drop_m = std::clamp(measured.origin_world.z - reference.z,
                        0.0, request.maximum_body_drop_m);
                    correction.supported_s = body_.wavePreparedSupportS(entry.donor, command_clock.value);
                    const Mat3 rotation = Mat3::rotZ(pose.twist_pos_rad.z) *
                        Mat3::rotY(pose.twist_pos_rad.y) * Mat3::rotX(pose.twist_pos_rad.x);
                    correction.pose.velocity_world = rotation * pose.body_trans_mps.raw();
                    correction.pose.angular_rate_body = pose.twist_vel_radps;
                    correction.clearance_reserve_m = policy.support_inset_m;
                    auto recapture = planWaveAlternateSupport(correction, geometry);
                    if (correction.supported_s > 0.0 && !recapture.preparation_fits) {
                        // If the measured twist cannot be sustained, seek
                        // the overlap while coming to rest. Release is
                        // still tested against the measured twist.
                        correction.pose.brake_response_s = kCaptureResponseS;
                        recapture = planWaveAlternateSupport(correction, geometry);
                    }
                    if (trace_handoff) {
                        std::fprintf(stderr,
                            "[wave-entry-corridor] time_us=%llu donor=%d support_ms=%.3f shift_mm=%.3f fits=%d brake=%d limit=%d leg=%d\n",
                            static_cast<unsigned long long>(stamp), entry.donor, 1e3 * correction.supported_s,
                            1e3 * vecNorm(recapture.body_shift_world), recapture.preparation_fits,
                            correction.pose.brake_response_s > 0.0, static_cast<int>(recapture.limit), recapture.limiting_leg);
                    }
                    if (correction.supported_s > 0.0 && recapture.preparation_fits) {
                        entry.support_goal_world = measured.origin_world + recapture.body_shift_world;
                    }
                }
                if (entry_booked && entry.support_goal_world) {
                    velocity = (*entry.support_goal_world - measured.origin_world) * (1.0 / kCaptureResponseS);
                }
                body_step = velocity * control_dt_s;
            }
            for (int leg = 0; leg < kNumLegs; ++leg) {
                const unsigned bit = 1u << leg;
                // Preserve an already planted receiver while the last
                // incoming flights finish, before choosing a triangle pair.
                if (!entry.transfer && !(planted & bit)) continue;
                // The exchange owns donor unloading after booking.
                if (entry_booked && leg == entry.donor) continue;
                const auto& geo = geometry.legGeometry[leg];
                const auto& issued = issued_targets->leg_states[leg];
                const Vec3 previous = LegFK{}.footInBodyFrame(issued, geo).pos_body_m;
                Vec3 target = previous;
                if (triangles || grounded_recovery) {
                    // Correct the measured body's progress toward the
                    // overlap while preserving the previously issued stance.
                    const Vec3 world_previous = measured.toWorld(previous, 0.0);
                    Vec3 goal = triangles ? measured.toBody(world_previous - body_step, 0.0) : previous;
                    if ((reserved_feet & bit) && usable_joint_positions(leg) &&
                        (raw_sim_sample->foot_plane_clearance_valid_mask & bit)) {
                        const double gap = raw_sim_sample->foot_plane_clearance_m[leg];
                        const double load = raw_sim_sample->foot_normal_impulse_ns[leg] / control_dt_s;
                        if (std::isfinite(gap) && std::abs(gap) <= contact_foot_response::kMaxTouchdownExtensionM &&
                            std::isfinite(load) && load >= 0.0) {
                            const Vec3 toe = LegFK{}.footInBodyFrame(estimated.leg_states[leg], geo).pos_body_m;
                            const double plane = measured.toWorld(toe, 0.0).z - gap;
                            if (entry_booked && (loaded & bit)) {
                                // Spend the booked interval approaching the
                                // measured plant while there is load reserve.
                                // The existing release check still verifies
                                // the remaining alignment and full path.
                                Vec3 alignment = measured.toWorld(toe, 0.0) - world_previous;
                                if (alignment.z > 0.0) {
                                    alignment.z *= std::clamp(1.0 - reserve_n / load, 0.0, 1.0);
                                }
                                const double portion = std::min(1.0, control_dt_s / kCaptureResponseS);
                                goal = measured.toBody(measured.toWorld(goal, 0.0) + alignment * portion, 0.0);
                            }
                            const double deficit = std::clamp(1.0 - load / reserve_n, 0.0, 1.0);
                            if (deficit > 0.0 || !raw_sim_sample->foot_contacts[leg]) {
                                // Preparing a new receiver can unload a member
                                // of the original set. Restore its normal effort
                                // using the same local plane and joint limit.
                                const double ceiling = plane - foot_reachability::kPlanningInsetM * deficit;
                                Vec3 world = measured.toWorld(goal, 0.0);
                                world.z = std::clamp(std::min({world.z, world_previous.z, ceiling}),
                                    plane - contact_foot_response::kMaxTouchdownExtensionM, ceiling);
                                goal = measured.toBody(world, 0.0);
                                if (!raw_sim_sample->foot_contacts[leg] && gap > 0.0 &&
                                    !LegIK::solveReachableFoot(FootTarget{goal}, geo)) {
                                    // The issued anchor can extend beyond
                                    // usable workspace before the physical
                                    // foot moves. Approach the plane at the
                                    // measured foot's horizontal location.
                                    Vec3 plant = measured.toWorld(toe, 0.0);
                                    plant.z = world.z;
                                    const Vec3 rebased = measured.toBody(plant, 0.0);
                                    const auto feasible = foot_reachability::clampPlantedFootPosition(
                                        geo, &previous, rebased, foot_reachability::kPlanningInsetM);
                                    if (measured.toWorld(feasible.pos_body_m, 0.0).z < world_previous.z) {
                                        goal = feasible.pos_body_m;
                                    }
                                }
                            }
                        }
                    }
                    // Follow the proposed path only as far as the issued
                    // joint envelope allows on this observation.
                    for (int halve = 0; halve < 6; ++halve) {
                        const Vec3 step = previous + (goal - previous) * std::ldexp(1.0, -halve);
                        const auto joints = LegIK::solveReachableFoot(FootTarget{step}, geo);
                        if (!joints) continue;
                        const auto travel = swingJointTravelTime(issued, *joints, geo, request.rate_scale);
                        if (travel && *travel <= control_dt_s + 1e-9) {
                            target = step;
                            break;
                        }
                    }
                }
                if (!entry.transfer && vecNorm(target - previous) <= 1e-9) continue;
                use_entry_stance_targets = true;
                capture_stance[leg] = FootTarget{target, (target - previous) * (1.0 / control_dt_s)};
            }
        }
    }
    const LegTargets leg_targets = [&]() {
        const auto body_scope =
            profiler_ ? profiler_->scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::ControlPipelineBody))
                      : runtime_resource_monitoring::Profiler::Scope{};
        const auto* contact_modes =
            locomotion_redesign_.enable_contact_mode_planning ? &locomotion_feasibility.contact : nullptr;
        BodyTwist support_twist = cmd_twist;
        const auto& reservation = tripod_exchange_.targets();
        const double drive = reservation.preserve_measured_support ? 0.0 : 1.0 - reservation.measured_handoff_blend;
        support_twist.linear_mps.x *= drive;
        support_twist.linear_mps.y *= drive;
        support_twist.angular_radps.z *= drive;
        const bool opening_return = exchange_enabled && stamp < wave_opening_return_traction_until_us_;
        const auto return_policy = opening_return && wave_opening_return_after_stop_
            ? TripodReturnPolicy::RetainReceivers
            : (manage_tripod_return || opening_return ? TripodReturnPolicy::Traction : TripodReturnPolicy::Ordinary);
        const bool publish_tripod_exchange =
            (exchange_enabled || tripod_exchange_.ownsActiveReturn()) &&
            !hold_like_stage_before_finalize && !recovery_force_stand;
        const bool deliver_wave_terminal = !wave_step_.active() && wave_step_.leg() >= 0 &&
            body_.measuredHandoffOwnsReturn(wave_step_.leg());
        const bool publish_wave_step = deliver_wave_terminal ||
            (((native_wave_step && (wave_step_admit_ || coordinated_wave_exchange)) || wave_step_.active()) &&
             !hold_like_stage_before_finalize && !recovery_force_stand);
        const LegTargets targets =
            body_.update(estimated, body_intent, gait_state, safety_state, support_twist, terrain_snapshot,
                         contact_modes, gravity_feedforward_.enabled ? nullptr : issued_targets, control_dt_s,
                         publish_tripod_exchange ? &tripod_exchange_.targets() : nullptr,
                         publish_wave_step ? &wave_step_ : nullptr,
                         coordinated_wave_exchange && native_wave_step && (!hold_entry || entry_booking || entry_booked) &&
                                 !hold_like_stage_before_finalize && !recovery_force_stand
                             ? &wave_step_deferred_ : nullptr,
                         !hold_entry && !hold_approach && !braking_wave && !capture_fences_departures &&
                             !handoff.restart_release && (!coordinated_wave_exchange || wave_step_admit_),
                         return_policy,
                         raw_sim_sample, !hold_entry && !owned_fallback && coordinated_wave_exchange &&
                             native_wave_step && wave_step_admit_,
                         braking_wave && owned_fallback && (!wave_step_.active() || fallback.owns_step),
                         use_entry_stance_targets || hold_approach || (capture_pending && (fallback.capture || (feedback_brake && fallback.capture_aborted)))
                             ? &capture_stance : nullptr,
                         entry_booking ? &*entry_booking : nullptr);
        (void)body_scope;
        return targets;
    }();
    if (wave_step_.active()) {
        const int leg = wave_step_.leg();
        if (ordinary_wave_steps_[leg].active()) {
            log_ordinary_end(leg, "interrupted");
            ordinary_wave_steps_[leg] = {};
        }
        wave_step_deferred_[leg] = false;
    }

    if (approach_flight_tracking && governed_intent.gait == GaitType::WAVE &&
        !hold_like_stage_before_finalize && !recovery_force_stand) {
        for (int leg = 0; leg < kNumLegs; ++leg) {
            auto& flight = issued_wave_flights_[leg];
            if (body_.emittedStance(leg) || !safety_state.leg_enabled[leg] ||
                (wave_step_.active() && wave_step_.leg() == leg)) {
                flight = {};
                continue;
            }
            if (flight.deadline_us || !(previously_issued_stance & (1u << leg))) continue;
            const double remaining_s = gait_state.swing_duration_s *
                std::clamp((1.0 - gait_state.phase[leg]) / (1.0 - gait_state.duty_factor), 0.0, 1.0);
            if (!(remaining_s > 0.0 && remaining_s <= WaveStepExecutor::kMaximumSwingS)) continue;
            flight.deadline_us = command_clock.value +
                static_cast<std::uint64_t>((remaining_s + WaveStepExecutor::kLandingGraceS) * 1e6);
        }
    }

    if (restart_departure >= 0 && !body_.emittedStance(restart_departure)) {
        handoff.restart_release.reset();
    }

    JointTargets joint_targets = [&]() {
        const auto ik_scope =
            profiler_ ? profiler_->scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::ControlPipelineIK))
                      : runtime_resource_monitoring::Profiler::Scope{};
        JointTargets targets = ik_.solve(estimated, leg_targets, safety_state);
        (void)ik_scope;
        return targets;
    }();
    // The original WAVE step may defer a departure after TRIPOD selection
    // while it still owns the outgoing swing. Track the eventual command.
    if (trace_steps && step_evidence && (native_wave_step || governed_intent.gait == GaitType::TRIPOD) &&
        !hold_like_stage_before_finalize && !recovery_force_stand) {
        for (int leg = 0; leg < kNumLegs; ++leg) {
            const auto ground = body_.releasedHeldFeet()[leg];
            if (!wave_step_deferred_[leg] || !ground || !usable_joint_positions(leg)) continue;
            // A loaded toe at its established ground reference can lack a fused
            // contact bit during unload. This seeds the observer only.
            const double gap = observed_toe_z(leg) - *ground;
            if (!std::isfinite(gap) ||
                (!estimated.foot_contacts[leg] && !(std::abs(gap) <= .001 && load_observed(leg)))) continue;
            if (ordinary_wave_steps_[leg].start(command_clock.value, estimated.sample_id, *ground)) {
                std::fprintf(stderr, "[wave-step-ordinary] time_us=%llu leg=%d\n",
                    static_cast<unsigned long long>(command_clock.value), leg);
            }
        }
    }
    applyJointAngleGravityFeedforward(
        gravity_feedforward_,
        geometry_config::activeHexapodGeometry(),
        estimated,
        gait_state,
        joint_targets,
        locomotion_redesign_.enable_contact_mode_planning ? &locomotion_feasibility.contact : nullptr,
        control_dt_s);
    (void)pipeline_scope;

    if (capture_pending && trace_handoff) {
        const char* stage = fallback.capture_aborted ? "aborted" : backup_preload_step_m > 0.0 ? "preload_adjusting" :
            (reach_drop_step_m > 0.0 || backup_planar_step_m > 0.0) ? "reach_adjusting" :
            adjusting_stance ? "restoring" :
            fallback.capture ? "brake" :
            approaching_stance && !fallback.approach_drain_us ? "approach" : "drain";
        std::fprintf(stderr,
            "{\"kind\":\"pending_wave_capture\",\"schema_version\":1,\"sample_id\":%llu,"
            "\"time_us\":%llu,\"stage\":\"%s\",\"candidate_triangles\":%llu,\"sustained_triangles\":%llu,\"load_triangles\":%llu,\"selected_mask\":%u,\"ready_triangles\":%llu,\"approach_scale\":%.9g,\"accel_budget_mps2\":%.9g,\"approach_toe_speed_mps\":%.9g}\n",
            static_cast<unsigned long long>(estimated.sample_id), static_cast<unsigned long long>(stamp), stage,
            static_cast<unsigned long long>(capture_candidates), static_cast<unsigned long long>(sustained_triangles),
            static_cast<unsigned long long>(capture_load_triangles), fallback.capture ? fallback.capture->support_mask : 0,
            static_cast<unsigned long long>(capture_ready_triangles), fallback.approach_scale,
            approach_accel_budget_mps2, approach_toe_speed_mps);
    }
    if (reach_drop_step_m > 0.0 && trace_handoff) {
        std::fprintf(stderr,
            "{\"kind\":\"wave_grounded_reach\",\"schema_version\":1,\"sample_id\":%llu,"
            "\"support_mask\":%u,\"drop_m\":%.9g,\"total_drop_m\":%.9g}\n",
            static_cast<unsigned long long>(estimated.sample_id), reach_receivers,
            reach_drop_step_m, fallback.reach_drop_m);
    }
    if (trace_handoff && fallback.first_lift_support && !fallback.completed_legs) {
        const auto& preparation = *fallback.first_lift_support;
        std::fprintf(stderr,
            "{\"kind\":\"wave_first_lift_support\",\"schema_version\":1,\"sample_id\":%llu,"
            "\"donor\":%d,\"primary\":%u,\"backup\":%u,\"preload_leg\":%d,\"preload_m\":%.9g,"
            "\"planar_step_m\":%.9g}\n",
            static_cast<unsigned long long>(estimated.sample_id), preparation.donor,
            preparation.primary, preparation.backup, backup_preload_leg, backup_preload_step_m,
            backup_planar_step_m);
    }
    if (fallback.active && trace_handoff) {
        std::fprintf(stderr,
            "{\"kind\":\"contact_wave_fallback\",\"schema_version\":1,\"sample_id\":%llu,"
            "\"time_us\":%llu,\"braking\":%s,\"confirmed_support\":%llu,\"demand_scale\":%.3f,\"walking\":%s}\n",
            static_cast<unsigned long long>(estimated.sample_id), static_cast<unsigned long long>(stamp),
            braking_wave ? "true" : "false", static_cast<unsigned long long>(confirmed_support), fallback_scale,
            active_mode == RobotMode::WALK ? "true" : "false");
    }
    ControlStatus status{};
    status.active_mode = active_mode;
    status.estimator_valid = !estimated.timestamp_us.isZero();
    status.bus_ok = bus_ok;
    status.active_fault = safety_state.active_fault;
    status.loop_counter = loop_counter;

    PipelineStepResult result{};
    result.shaped_command = cmd_twist;
    result.native_motion_tracking = body_.nativeMotionTrackingDiagnostics();
    result.leg_targets = leg_targets;
    result.joint_targets = joint_targets;
    result.status = status;
    result.gait_state = gait_state;
    result.command_governor = governor;
    result.locomotion_feasibility = locomotion_feasibility;
    result.stroke_clamp_hit = body_.lastStrokeClampHit();
    result.workspace_xy_hit = body_.lastWorkspaceXyHit();
    result.ik_reach_clamp_hit = ik_.lastReachClampHit();
    result.latched_stroke_length_m = body_.latchedStrokeLengthM();
    result.latched_plant_position_m = body_.latchedPlantPositionM();
    result.r2_swing_decomp = body_.lastR2SwingDecomp();
    if (wave_step_.active()) {
        result.fitted_wave_swing_leg = wave_step_.leg();
    }
    last_gait_state_ = gait_state;
    have_last_gait_state_ = true;
    return result;
}
