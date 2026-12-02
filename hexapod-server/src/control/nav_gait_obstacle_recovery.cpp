#include "nav_gait_obstacle_recovery.hpp"

#include <cmath>

namespace nav_recovery {
namespace {

double hypot2(double x, double y) {
    return std::sqrt(x * x + y * y);
}

}  // namespace

GaitHysteresisTable observationHysteresis() {
    // Seeded from §3 DEFAULT_PROFILE_STUB speeds — observation only.
    GaitHysteresisTable table;
    table.enter_tripod_mps = 0.08;
    table.exit_tripod_mps = 0.05;
    table.min_stable_ticks = 3;
    table.ripple_auto_allowed = false;
    table.defaults_promoted = false;
    return table;
}

RecoveryLimits observationRecoveryLimits() {
    RecoveryLimits limits;
    limits.max_endpoint_shift_m = 0.20;
    limits.max_recovery_offset_m = 0.15;  // matches §6.1 max_lateral_correction
    limits.max_recovery_steps = 4;
    limits.goal_tolerance_m = 0.05;
    limits.defaults_promoted = false;
    return limits;
}

GaitChoiceDecision evaluateGaitChoice(
    const GaitChoiceInput& input, const GaitHysteresisTable& table) {
    GaitChoiceDecision out;
    out.previous = input.current;
    out.selected = input.current;
    out.defaults_promoted = table.defaults_promoted;
    out.live_authority = false;

    if (input.request_ripple && !table.ripple_auto_allowed) {
        out.verdict = Verdict::Refuse;
        out.reason = Reason::RippleNotAutomatic;
        out.selected = input.current;
        return out;
    }

    if (input.request_rollback_wave) {
        if (input.current == GaitLabel::Wave) {
            out.verdict = Verdict::Hold;
            out.reason = Reason::None;
            out.selected = GaitLabel::Wave;
            return out;
        }
        if (!input.support_boundary_safe) {
            out.verdict = Verdict::Hold;
            out.reason = Reason::SupportBoundaryUnsafe;
            out.hysteresis_applied = true;
            return out;
        }
        out.verdict = Verdict::Transition;
        out.reason = Reason::SpeedBelowExit;
        out.selected = GaitLabel::Wave;
        return out;
    }

    const bool above_enter = input.commanded_speed_mps >= table.enter_tripod_mps;
    const bool below_exit = input.commanded_speed_mps <= table.exit_tripod_mps;
    const bool in_band = !above_enter && !below_exit;
    const bool stable = input.stable_ticks_at_speed >= table.min_stable_ticks;

    if (in_band) {
        out.verdict = Verdict::Hold;
        out.reason = Reason::InHysteresisBand;
        out.hysteresis_applied = true;
        out.selected = input.current;
        return out;
    }

    if (input.current == GaitLabel::Wave && above_enter) {
        if (!stable) {
            // Would chatter without dwell — hold until stable.
            out.verdict = Verdict::Hold;
            out.reason = Reason::ChatterAvoidance;
            out.hysteresis_applied = true;
            return out;
        }
        if (!input.support_boundary_safe) {
            out.verdict = Verdict::Hold;
            out.reason = Reason::SupportBoundaryUnsafe;
            out.hysteresis_applied = true;
            return out;
        }
        out.verdict = Verdict::Transition;
        out.reason = Reason::SpeedAboveEnter;
        out.selected = GaitLabel::Tripod;
        return out;
    }

    if (input.current == GaitLabel::Tripod && below_exit) {
        if (!stable) {
            out.verdict = Verdict::Hold;
            out.reason = Reason::ChatterAvoidance;
            out.hysteresis_applied = true;
            return out;
        }
        if (!input.support_boundary_safe) {
            out.verdict = Verdict::Hold;
            out.reason = Reason::SupportBoundaryUnsafe;
            out.hysteresis_applied = true;
            return out;
        }
        out.verdict = Verdict::Transition;
        out.reason = Reason::SpeedBelowExit;
        out.selected = GaitLabel::Wave;
        return out;
    }

    // Already in the gait that speed demands.
    out.verdict = Verdict::Hold;
    out.reason = Reason::None;
    out.selected = input.current;
    return out;
}

EndpointReplanDecision evaluateEndpointReplan(
    const EndpointReplanInput& input, const RecoveryLimits& limits) {
    EndpointReplanDecision out;
    out.active_endpoint = input.goal;
    out.defaults_promoted = limits.defaults_promoted;
    out.live_authority = false;

    if (input.path_clear || !input.obstacle_ahead) {
        out.verdict = Verdict::Hold;
        out.reason = Reason::PathClear;
        out.shift_m = 0.0;
        return out;
    }

    const double dx = input.proposed_alternate.x_m - input.goal.x_m;
    const double dy = input.proposed_alternate.y_m - input.goal.y_m;
    const double shift = hypot2(dx, dy);
    out.shift_m = shift;

    if (shift > limits.max_endpoint_shift_m + 1e-12) {
        out.verdict = Verdict::StopFallback;
        out.reason = Reason::ReplanExceedsBound;
        return out;
    }

    if (!input.occupancy_clear_on_alternate) {
        if (input.stop_available) {
            out.verdict = Verdict::StopFallback;
            out.reason = Reason::NoAlternateEndpoint;
            return out;
        }
        out.verdict = Verdict::Refuse;
        out.reason = Reason::NoAlternateEndpoint;
        return out;
    }

    out.verdict = Verdict::Replan;
    out.reason = Reason::LateralAlternateAvailable;
    out.active_endpoint = input.proposed_alternate;
    return out;
}

ObstacleRecoveryDecision evaluateObstacleRecovery(
    const ObstacleRecoveryInput& input, const RecoveryLimits& limits) {
    ObstacleRecoveryDecision out;
    out.defaults_promoted = limits.defaults_promoted;
    out.live_authority = false;
    const std::uint32_t remaining =
        input.recovery_steps_used >= limits.max_recovery_steps
            ? 0u
            : (limits.max_recovery_steps - input.recovery_steps_used);
    out.steps_remaining = remaining;

    if (input.path_now_clear) {
        out.verdict = Verdict::Hold;
        out.reason = Reason::RecoveryClear;
        out.applied_offset_m = 0.0;
        return out;
    }

    if (!input.obstacle_present) {
        out.verdict = Verdict::Hold;
        out.reason = Reason::PathClear;
        out.applied_offset_m = 0.0;
        return out;
    }

    if (remaining == 0u) {
        out.verdict = Verdict::StopFallback;
        out.reason = Reason::RecoveryBoundExhausted;
        out.applied_offset_m = 0.0;
        return out;
    }

    const double abs_offset = std::abs(input.requested_lateral_offset_m);
    if (abs_offset > limits.max_recovery_offset_m + 1e-12 || !input.occupancy_ok) {
        if (input.stop_available) {
            out.verdict = Verdict::StopFallback;
            out.reason = Reason::StopAvailableFallback;
            return out;
        }
        out.verdict = Verdict::Refuse;
        out.reason = Reason::RecoveryBoundExhausted;
        return out;
    }

    out.verdict = Verdict::Recover;
    out.reason = Reason::RecoveryOffsetAvailable;
    out.applied_offset_m = input.requested_lateral_offset_m;
    return out;
}

Fixture makeFixture(FixtureId id) {
    Fixture f;
    f.id = id;
    f.hysteresis = observationHysteresis();
    f.limits = observationRecoveryLimits();
    f.gait.support_boundary_safe = true;
    f.gait.stable_ticks_at_speed = 4;
    f.replan.path_clear = true;
    f.replan.stop_available = true;
    f.replan.occupancy_clear_on_alternate = true;
    f.recovery.stop_available = true;
    f.recovery.occupancy_ok = true;

    switch (id) {
        case FixtureId::HoldTripodInHysteresisBand:
            f.capability = Capability::GaitChoice;
            f.label = "HoldTripodInHysteresisBand";
            f.gait.current = GaitLabel::Tripod;
            f.gait.commanded_speed_mps = 0.065;  // between 0.05 and 0.08
            f.expected_verdict = Verdict::Hold;
            f.expected_reason = Reason::InHysteresisBand;
            f.expected_gait = GaitLabel::Tripod;
            break;
        case FixtureId::EnterTripodFromWave:
            f.capability = Capability::GaitChoice;
            f.label = "EnterTripodFromWave";
            f.gait.current = GaitLabel::Wave;
            f.gait.commanded_speed_mps = 0.10;
            f.expected_verdict = Verdict::Transition;
            f.expected_reason = Reason::SpeedAboveEnter;
            f.expected_gait = GaitLabel::Tripod;
            break;
        case FixtureId::ExitTripodToWave:
            f.capability = Capability::GaitChoice;
            f.label = "ExitTripodToWave";
            f.gait.current = GaitLabel::Tripod;
            f.gait.commanded_speed_mps = 0.04;
            f.expected_verdict = Verdict::Transition;
            f.expected_reason = Reason::SpeedBelowExit;
            f.expected_gait = GaitLabel::Wave;
            break;
        case FixtureId::RefuseRippleAutomatic:
            f.capability = Capability::GaitChoice;
            f.label = "RefuseRippleAutomatic";
            f.gait.current = GaitLabel::Tripod;
            f.gait.commanded_speed_mps = 0.06;
            f.gait.request_ripple = true;
            f.expected_verdict = Verdict::Refuse;
            f.expected_reason = Reason::RippleNotAutomatic;
            f.expected_gait = GaitLabel::Tripod;
            break;
        case FixtureId::ChatterBlockedHold:
            f.capability = Capability::GaitChoice;
            f.label = "ChatterBlockedHold";
            f.gait.current = GaitLabel::Wave;
            f.gait.commanded_speed_mps = 0.10;
            f.gait.stable_ticks_at_speed = 1;  // below min_stable_ticks
            f.expected_verdict = Verdict::Hold;
            f.expected_reason = Reason::ChatterAvoidance;
            f.expected_gait = GaitLabel::Wave;
            break;
        case FixtureId::UnsafeSupportBoundaryHold:
            f.capability = Capability::GaitChoice;
            f.label = "UnsafeSupportBoundaryHold";
            f.gait.current = GaitLabel::Wave;
            f.gait.commanded_speed_mps = 0.10;
            f.gait.support_boundary_safe = false;
            f.expected_verdict = Verdict::Hold;
            f.expected_reason = Reason::SupportBoundaryUnsafe;
            f.expected_gait = GaitLabel::Wave;
            break;
        case FixtureId::DirectTravelNoObstacleHold:
            f.capability = Capability::EndpointReplan;
            f.label = "DirectTravelNoObstacleHold";
            f.replan.goal = {1.0, 0.0};
            f.replan.proposed_alternate = {1.0, 0.10};
            f.replan.obstacle_ahead = false;
            f.replan.path_clear = true;
            f.expected_verdict = Verdict::Hold;
            f.expected_reason = Reason::PathClear;
            break;
        case FixtureId::ReplanLateralOffsetProgress:
            f.capability = Capability::EndpointReplan;
            f.label = "ReplanLateralOffsetProgress";
            f.replan.goal = {1.0, 0.0};
            f.replan.proposed_alternate = {1.0, 0.12};
            f.replan.obstacle_ahead = true;
            f.replan.path_clear = false;
            f.replan.occupancy_clear_on_alternate = true;
            f.expected_verdict = Verdict::Replan;
            f.expected_reason = Reason::LateralAlternateAvailable;
            break;
        case FixtureId::ReplanBeyondBoundStop:
            f.capability = Capability::EndpointReplan;
            f.label = "ReplanBeyondBoundStop";
            f.replan.goal = {1.0, 0.0};
            f.replan.proposed_alternate = {1.0, 0.35};  // > 0.20 m
            f.replan.obstacle_ahead = true;
            f.replan.path_clear = false;
            f.expected_verdict = Verdict::StopFallback;
            f.expected_reason = Reason::ReplanExceedsBound;
            break;
        case FixtureId::OccupancyBlockedNoAlternateStop:
            f.capability = Capability::EndpointReplan;
            f.label = "OccupancyBlockedNoAlternateStop";
            f.replan.goal = {1.0, 0.0};
            f.replan.proposed_alternate = {1.0, 0.08};
            f.replan.obstacle_ahead = true;
            f.replan.path_clear = false;
            f.replan.occupancy_clear_on_alternate = false;
            f.replan.stop_available = true;
            f.expected_verdict = Verdict::StopFallback;
            f.expected_reason = Reason::NoAlternateEndpoint;
            break;
        case FixtureId::RecoveryLateralProgress:
            f.capability = Capability::ObstacleRecovery;
            f.label = "RecoveryLateralProgress";
            f.recovery.obstacle_present = true;
            f.recovery.path_now_clear = false;
            f.recovery.requested_lateral_offset_m = 0.10;
            f.recovery.recovery_steps_used = 1;
            f.expected_verdict = Verdict::Recover;
            f.expected_reason = Reason::RecoveryOffsetAvailable;
            break;
        case FixtureId::RecoveryClearExitProgress:
            f.capability = Capability::ObstacleRecovery;
            f.label = "RecoveryClearExitProgress";
            f.recovery.obstacle_present = true;
            f.recovery.path_now_clear = true;  // exit condition
            f.recovery.requested_lateral_offset_m = 0.10;
            f.recovery.recovery_steps_used = 2;
            f.expected_verdict = Verdict::Hold;
            f.expected_reason = Reason::RecoveryClear;
            break;
        case FixtureId::RecoveryBoundExhaustedStop:
            f.capability = Capability::ObstacleRecovery;
            f.label = "RecoveryBoundExhaustedStop";
            f.recovery.obstacle_present = true;
            f.recovery.path_now_clear = false;
            f.recovery.requested_lateral_offset_m = 0.10;
            f.recovery.recovery_steps_used = 4;  // == max
            f.expected_verdict = Verdict::StopFallback;
            f.expected_reason = Reason::RecoveryBoundExhausted;
            break;
        case FixtureId::ObstacleNegotiateThenStopFallback:
            f.capability = Capability::ObstacleRecovery;
            f.label = "ObstacleNegotiateThenStopFallback";
            f.recovery.obstacle_present = true;
            f.recovery.path_now_clear = false;
            f.recovery.requested_lateral_offset_m = 0.25;  // > max 0.15
            f.recovery.recovery_steps_used = 0;
            f.recovery.stop_available = true;
            f.expected_verdict = Verdict::StopFallback;
            f.expected_reason = Reason::StopAvailableFallback;
            break;
    }
    return f;
}

const char* capabilityName(Capability c) {
    switch (c) {
        case Capability::GaitChoice:
            return "gait_choice";
        case Capability::EndpointReplan:
            return "endpoint_replan";
        case Capability::ObstacleRecovery:
            return "obstacle_recovery";
    }
    return "unknown";
}

const char* verdictName(Verdict v) {
    switch (v) {
        case Verdict::Hold:
            return "hold";
        case Verdict::Transition:
            return "transition";
        case Verdict::Replan:
            return "replan";
        case Verdict::Recover:
            return "recover";
        case Verdict::StopFallback:
            return "stop_fallback";
        case Verdict::Refuse:
            return "refuse";
    }
    return "unknown";
}

const char* reasonName(Reason r) {
    switch (r) {
        case Reason::None:
            return "none";
        case Reason::SpeedAboveEnter:
            return "speed_above_enter";
        case Reason::SpeedBelowExit:
            return "speed_below_exit";
        case Reason::InHysteresisBand:
            return "in_hysteresis_band";
        case Reason::RippleNotAutomatic:
            return "ripple_not_automatic";
        case Reason::ChatterAvoidance:
            return "chatter_avoidance";
        case Reason::SupportBoundaryUnsafe:
            return "support_boundary_unsafe";
        case Reason::PathClear:
            return "path_clear";
        case Reason::LateralAlternateAvailable:
            return "lateral_alternate_available";
        case Reason::ReplanExceedsBound:
            return "replan_exceeds_bound";
        case Reason::NoAlternateEndpoint:
            return "no_alternate_endpoint";
        case Reason::RecoveryOffsetAvailable:
            return "recovery_offset_available";
        case Reason::RecoveryClear:
            return "recovery_clear";
        case Reason::RecoveryBoundExhausted:
            return "recovery_bound_exhausted";
        case Reason::StopAvailableFallback:
            return "stop_available_fallback";
    }
    return "unknown";
}

const char* gaitLabelName(GaitLabel g) {
    switch (g) {
        case GaitLabel::Tripod:
            return "TRIPOD";
        case GaitLabel::Wave:
            return "WAVE";
        case GaitLabel::Ripple:
            return "RIPPLE";
    }
    return "unknown";
}

const char* fixtureName(FixtureId id) {
    return makeFixture(id).label;
}

GaitType toGaitType(GaitLabel g) {
    switch (g) {
        case GaitLabel::Tripod:
            return GaitType::TRIPOD;
        case GaitLabel::Wave:
            return GaitType::WAVE;
        case GaitLabel::Ripple:
            return GaitType::RIPPLE;
    }
    return GaitType::WAVE;
}

}  // namespace nav_recovery
