#include "nav_executable_motion.hpp"

#include <algorithm>
#include <cmath>

namespace nav_executable {
namespace {

Pose2d goalInBody(const Pose2d& pose, const Pose2d& goal) {
    const double dx = goal.x_m - pose.x_m;
    const double dy = goal.y_m - pose.y_m;
    const double c = std::cos(pose.yaw_rad);
    const double s = std::sin(pose.yaw_rad);
    // Body +X forward, +Y left.
    return Pose2d{c * dx + s * dy, -s * dx + c * dy, goal.yaw_rad - pose.yaw_rad};
}

double clampAbs(double value, double limit) {
    if (limit < 0.0) {
        return 0.0;
    }
    return std::clamp(value, -limit, limit);
}

double wrapPi(double rad) {
    while (rad > kPi) {
        rad -= 2.0 * kPi;
    }
    while (rad < -kPi) {
        rad += 2.0 * kPi;
    }
    return rad;
}

bool commonStops(const QualifiedEnvelope& envelope, const Request& request, Decision& out) {
    out.request_id = request.request_id;
    out.mode = request.mode;
    if (request.cancel) {
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::Cancelled;
        out.detail = "cancel requested";
        return true;
    }
    if (!envelope.available) {
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::EnvelopeUnavailable;
        out.detail = "qualified envelope unavailable";
        return true;
    }
    if (request.requested_gait != envelope.gait) {
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::GaitNotInEnvelope;
        out.detail = "requested gait outside qualified envelope";
        return true;
    }
    return false;
}

double chooseSpeed(const Request& request, double max_axis, double nominal, bool* clamped) {
    double desired = request.requested_speed_mps;
    if (desired <= kEpsM) {
        desired = nominal;
    }
    *clamped = desired > max_axis + kEpsM;
    if (*clamped) {
        desired = max_axis;
    }
    return clampAbs(desired, max_axis);
}

double chooseYawRate(const Request& request, double max_yaw, double nominal, bool* clamped) {
    double desired = request.requested_yaw_rate_radps;
    if (desired <= kEpsRad) {
        desired = nominal;
    }
    *clamped = desired > max_yaw + kEpsRad;
    if (*clamped) {
        desired = max_yaw;
    }
    return clampAbs(desired, max_yaw);
}

}  // namespace

QualifiedEnvelope tripodLevelFloorSeedEnvelope() {
    // Mirrors scripts/list_gait_operating_envelopes.py DEFAULT_PROFILE_STUB
    // supported speeds. Observation seed only — not a promoted release.
    QualifiedEnvelope env;
    env.gait = GaitType::TRIPOD;
    env.max_forward_mps = 0.20;
    env.max_reverse_mps = 0.20;
    env.max_strafe_mps = 0.05;
    env.max_yaw_radps = 0.45;
    env.nominal_forward_mps = 0.08;
    env.nominal_yaw_radps = kDefaultNominalYawRadps;
    env.nominal_strafe_mps = kDefaultNominalStrafeMps;
    env.goal_tolerance_m = kDefaultGoalToleranceM;
    env.cross_track_tolerance_m = kDefaultCrossTrackToleranceM;
    env.yaw_tolerance_rad = kDefaultYawToleranceRad;
    env.long_goal_min_range_m = kDefaultLongGoalMinRangeM;
    env.max_lateral_correction_m = kDefaultMaxLateralCorrectionM;
    env.available = true;
    return env;
}

const char* outcomeKindName(OutcomeKind kind) {
    switch (kind) {
        case OutcomeKind::Progress:
            return "progress";
        case OutcomeKind::Adjust:
            return "adjust";
        case OutcomeKind::Stop:
            return "stop";
    }
    return "unknown";
}

const char* stopReasonName(StopReason reason) {
    switch (reason) {
        case StopReason::None:
            return "none";
        case StopReason::Cancelled:
            return "cancelled";
        case StopReason::GoalReached:
            return "goal_reached";
        case StopReason::GaitNotInEnvelope:
            return "gait_not_in_envelope";
        case StopReason::OffAxisGoal:
            return "off_axis_goal";
        case StopReason::Overshoot:
            return "overshoot";
        case StopReason::ZeroDisplacementGoal:
            return "zero_displacement_goal";
        case StopReason::EnvelopeUnavailable:
            return "envelope_unavailable";
        case StopReason::YawNotInEnvelope:
            return "yaw_not_in_envelope";
        case StopReason::LateralOutOfScope:
            return "lateral_out_of_scope";
        case StopReason::StrafeNotInEnvelope:
            return "strafe_not_in_envelope";
        case StopReason::GoalReplaced:
            return "goal_replaced";
        case StopReason::PlanBlocked:
            return "plan_blocked";
    }
    return "unknown";
}

const char* adjustReasonName(AdjustReason reason) {
    switch (reason) {
        case AdjustReason::None:
            return "none";
        case AdjustReason::SpeedClampedToEnvelope:
            return "speed_clamped_to_envelope";
        case AdjustReason::ProjectedOntoApproachAxis:
            return "projected_onto_approach_axis";
        case AdjustReason::YawRateClampedToEnvelope:
            return "yaw_rate_clamped_to_envelope";
    }
    return "unknown";
}

const char* approachModeName(ApproachMode mode) {
    switch (mode) {
        case ApproachMode::Straight:
            return "straight";
        case ApproachMode::TurnAndWalk:
            return "turn_and_walk";
        case ApproachMode::LateralCorrection:
            return "lateral_correction";
    }
    return "unknown";
}

const char* approachPhaseName(ApproachPhase phase) {
    switch (phase) {
        case ApproachPhase::None:
            return "none";
        case ApproachPhase::Turning:
            return "turning";
        case ApproachPhase::Walking:
            return "walking";
        case ApproachPhase::SettlingYaw:
            return "settling_yaw";
        case ApproachPhase::Strafing:
            return "strafing";
    }
    return "unknown";
}

Decision evaluateStraightApproach(const QualifiedEnvelope& envelope, const Request& request) {
    Decision out;
    if (commonStops(envelope, request, out)) {
        return out;
    }

    const Pose2d body_goal = goalInBody(request.pose, request.goal);
    out.progress_along_approach_m = 0.0;
    out.remaining_along_approach_m = body_goal.x_m;
    out.cross_track_m = body_goal.y_m;
    out.path_bearing_rad = request.pose.yaw_rad;
    out.heading_error_rad = 0.0;

    const double planar = std::hypot(body_goal.x_m, body_goal.y_m);
    const double yaw_error_to_goal = wrapPi(request.goal.yaw_rad - request.pose.yaw_rad);
    if (planar <= envelope.goal_tolerance_m || planar <= kEpsM) {
        // Coincident / XY-reached straight goals still settle yaw when asked —
        // the live NavigationManager path requires this for yaw-only requests.
        if (request.require_final_yaw &&
            std::abs(yaw_error_to_goal) > envelope.yaw_tolerance_rad) {
            if (envelope.max_yaw_radps <= kEpsRad) {
                out.kind = OutcomeKind::Stop;
                out.stop = StopReason::YawNotInEnvelope;
                out.detail = "final yaw settle needs yaw in envelope";
                return out;
            }
            bool yaw_clamped = false;
            const double rate = chooseYawRate(
                request, envelope.max_yaw_radps, envelope.nominal_yaw_radps, &yaw_clamped);
            if (rate <= kEpsRad) {
                out.kind = OutcomeKind::Stop;
                out.stop = StopReason::YawNotInEnvelope;
                out.detail = "yaw rate limit is zero";
                return out;
            }
            BodyMotionCommand cmd;
            cmd.gait = envelope.gait;
            cmd.vx_body_mps = 0.0;
            cmd.vy_body_mps = 0.0;
            cmd.yaw_rate_radps = (yaw_error_to_goal >= 0.0) ? rate : -rate;
            out.command = cmd;
            out.phase = ApproachPhase::SettlingYaw;
            out.heading_error_rad = yaw_error_to_goal;
            out.path_bearing_rad = request.goal.yaw_rad;
            out.commanded_yaw_rate_radps = cmd.yaw_rate_radps;
            out.commanded_speed_mps = 0.0;
            if (yaw_clamped) {
                out.kind = OutcomeKind::Adjust;
                out.adjust = AdjustReason::YawRateClampedToEnvelope;
                out.detail = "straight final yaw settle; yaw rate clamped to envelope";
            } else {
                out.kind = OutcomeKind::Progress;
                out.detail = "straight final yaw settle after XY arrival";
            }
            return out;
        }
        out.kind = OutcomeKind::Stop;
        out.stop = planar <= kEpsM ? StopReason::ZeroDisplacementGoal : StopReason::GoalReached;
        out.detail = request.require_final_yaw ? "XY and yaw within tolerance"
                                              : (planar <= kEpsM ? "zero displacement goal"
                                                                : "within goal tolerance");
        return out;
    }

    const double axis_remaining = body_goal.x_m;

    // Straight approach: hold heading and travel body ±X only.
    // Dominant cross-track with remaining along-track work is not a lateral
    // correction in this slice.
    if (std::abs(body_goal.y_m) > envelope.cross_track_tolerance_m &&
        std::abs(body_goal.y_m) >= std::abs(body_goal.x_m) &&
        std::abs(axis_remaining) > envelope.goal_tolerance_m) {
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::OffAxisGoal;
        out.detail = "straight approach rejects dominant cross-track goal";
        return out;
    }

    // Along-track settled inside tolerance but planar error remains → overshoot /
    // side miss (final settling / short lateral leftover after approach).
    if (std::abs(axis_remaining) <= envelope.goal_tolerance_m &&
        planar > envelope.goal_tolerance_m) {
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::Overshoot;
        out.detail = "along-track settled but cross-track remains (overshoot/side miss)";
        return out;
    }

    const bool reverse = body_goal.x_m < 0.0;
    const double max_axis = reverse ? envelope.max_reverse_mps : envelope.max_forward_mps;
    bool speed_clamped = false;
    const double desired =
        chooseSpeed(request, max_axis, envelope.nominal_forward_mps, &speed_clamped);
    if (desired <= kEpsM) {
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::EnvelopeUnavailable;
        out.detail = "axis speed limit is zero";
        return out;
    }

    BodyMotionCommand cmd;
    cmd.gait = envelope.gait;
    cmd.vx_body_mps = reverse ? -desired : desired;
    cmd.vy_body_mps = 0.0;
    cmd.yaw_rate_radps = 0.0;

    const bool projected = std::abs(body_goal.y_m) > kEpsM &&
                           std::abs(body_goal.y_m) <= envelope.cross_track_tolerance_m;

    out.command = cmd;
    out.commanded_speed_mps = desired;
    out.commanded_yaw_rate_radps = 0.0;
    out.phase = ApproachPhase::Walking;
    out.remaining_along_approach_m = axis_remaining;
    out.progress_along_approach_m = axis_remaining;

    if (speed_clamped || projected) {
        out.kind = OutcomeKind::Adjust;
        if (speed_clamped) {
            out.adjust = AdjustReason::SpeedClampedToEnvelope;
            out.detail = "speed clamped to qualified envelope";
        } else {
            out.adjust = AdjustReason::ProjectedOntoApproachAxis;
            out.detail = "small cross-track ignored; projected onto approach axis";
        }
        return out;
    }

    out.kind = OutcomeKind::Progress;
    out.adjust = AdjustReason::None;
    out.detail = reverse ? "straight reverse approach" : "straight forward approach";
    return out;
}

Decision evaluateTurnAndWalk(const QualifiedEnvelope& envelope, const Request& request) {
    Decision out;
    if (commonStops(envelope, request, out)) {
        return out;
    }

    const double dx = request.goal.x_m - request.pose.x_m;
    const double dy = request.goal.y_m - request.pose.y_m;
    const double planar = std::hypot(dx, dy);
    const Pose2d body_goal = goalInBody(request.pose, request.goal);
    out.cross_track_m = body_goal.y_m;
    out.remaining_along_approach_m = planar;
    out.progress_along_approach_m = planar;

    const bool xy_reached = planar <= envelope.goal_tolerance_m;
    const double yaw_error_to_goal = wrapPi(request.goal.yaw_rad - request.pose.yaw_rad);

    if (xy_reached) {
        if (request.require_final_yaw &&
            std::abs(yaw_error_to_goal) > envelope.yaw_tolerance_rad) {
            if (envelope.max_yaw_radps <= kEpsRad) {
                out.kind = OutcomeKind::Stop;
                out.stop = StopReason::YawNotInEnvelope;
                out.detail = "final yaw settle needs yaw in envelope";
                return out;
            }
            bool yaw_clamped = false;
            const double rate = chooseYawRate(
                request, envelope.max_yaw_radps, envelope.nominal_yaw_radps, &yaw_clamped);
            if (rate <= kEpsRad) {
                out.kind = OutcomeKind::Stop;
                out.stop = StopReason::YawNotInEnvelope;
                out.detail = "yaw rate limit is zero";
                return out;
            }
            BodyMotionCommand cmd;
            cmd.gait = envelope.gait;
            cmd.vx_body_mps = 0.0;
            cmd.vy_body_mps = 0.0;
            cmd.yaw_rate_radps = (yaw_error_to_goal >= 0.0) ? rate : -rate;
            out.command = cmd;
            out.phase = ApproachPhase::SettlingYaw;
            out.heading_error_rad = yaw_error_to_goal;
            out.path_bearing_rad = request.goal.yaw_rad;
            out.commanded_yaw_rate_radps = cmd.yaw_rate_radps;
            out.commanded_speed_mps = 0.0;
            if (yaw_clamped) {
                out.kind = OutcomeKind::Adjust;
                out.adjust = AdjustReason::YawRateClampedToEnvelope;
                out.detail = "final yaw settle; yaw rate clamped to envelope";
            } else {
                out.kind = OutcomeKind::Progress;
                out.detail = "final yaw settle after XY arrival";
            }
            return out;
        }
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::GoalReached;
        out.detail = request.require_final_yaw ? "XY and yaw within tolerance"
                                              : "within goal tolerance";
        return out;
    }

    if (planar <= kEpsM) {
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::ZeroDisplacementGoal;
        out.detail = "zero displacement goal";
        return out;
    }

    const double path_bearing = std::atan2(dy, dx);
    const double heading_error = wrapPi(path_bearing - request.pose.yaw_rad);
    out.path_bearing_rad = path_bearing;
    out.heading_error_rad = heading_error;

    // Turn phase: face the path before walking.
    if (std::abs(heading_error) > envelope.yaw_tolerance_rad) {
        if (envelope.max_yaw_radps <= kEpsRad) {
            out.kind = OutcomeKind::Stop;
            out.stop = StopReason::YawNotInEnvelope;
            out.detail = "turn-and-walk needs yaw in envelope";
            return out;
        }
        bool yaw_clamped = false;
        const double rate = chooseYawRate(
            request, envelope.max_yaw_radps, envelope.nominal_yaw_radps, &yaw_clamped);
        if (rate <= kEpsRad) {
            out.kind = OutcomeKind::Stop;
            out.stop = StopReason::YawNotInEnvelope;
            out.detail = "yaw rate limit is zero";
            return out;
        }
        BodyMotionCommand cmd;
        cmd.gait = envelope.gait;
        cmd.vx_body_mps = 0.0;
        cmd.vy_body_mps = 0.0;
        cmd.yaw_rate_radps = (heading_error >= 0.0) ? rate : -rate;
        out.command = cmd;
        out.phase = ApproachPhase::Turning;
        out.commanded_yaw_rate_radps = cmd.yaw_rate_radps;
        out.commanded_speed_mps = 0.0;
        if (yaw_clamped) {
            out.kind = OutcomeKind::Adjust;
            out.adjust = AdjustReason::YawRateClampedToEnvelope;
            out.detail = "turn phase; yaw rate clamped to envelope";
        } else {
            out.kind = OutcomeKind::Progress;
            out.detail = "turn phase toward path bearing";
        }
        return out;
    }

    // Walk phase: heading aligned; drive forward along body +X (path ahead).
    bool speed_clamped = false;
    const double desired =
        chooseSpeed(request, envelope.max_forward_mps, envelope.nominal_forward_mps, &speed_clamped);
    if (desired <= kEpsM) {
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::EnvelopeUnavailable;
        out.detail = "forward speed limit is zero";
        return out;
    }
    BodyMotionCommand cmd;
    cmd.gait = envelope.gait;
    cmd.vx_body_mps = desired;
    cmd.vy_body_mps = 0.0;
    cmd.yaw_rate_radps = 0.0;
    out.command = cmd;
    out.phase = ApproachPhase::Walking;
    out.commanded_speed_mps = desired;
    out.commanded_yaw_rate_radps = 0.0;
    out.remaining_along_approach_m = body_goal.x_m;
    out.progress_along_approach_m = body_goal.x_m;
    if (speed_clamped) {
        out.kind = OutcomeKind::Adjust;
        out.adjust = AdjustReason::SpeedClampedToEnvelope;
        out.detail = "walk phase; speed clamped to envelope";
    } else {
        out.kind = OutcomeKind::Progress;
        out.detail = "walk phase along path bearing";
    }
    return out;
}

Decision evaluateLateralCorrection(const QualifiedEnvelope& envelope, const Request& request) {
    Decision out;
    if (commonStops(envelope, request, out)) {
        return out;
    }

    const Pose2d body_goal = goalInBody(request.pose, request.goal);
    // Lateral remaining is signed body +Y; along-track leak reported as cross_track.
    out.remaining_along_approach_m = body_goal.y_m;
    out.progress_along_approach_m = body_goal.y_m;
    out.cross_track_m = body_goal.x_m;
    out.path_bearing_rad = request.pose.yaw_rad;
    out.heading_error_rad = 0.0;

    const double planar = std::hypot(body_goal.x_m, body_goal.y_m);
    if (planar <= envelope.goal_tolerance_m) {
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::GoalReached;
        out.detail = "within goal tolerance";
        return out;
    }
    if (planar <= kEpsM) {
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::ZeroDisplacementGoal;
        out.detail = "zero displacement goal";
        return out;
    }

    // Short lateral only: reject dominant along-track or long range.
    if (std::abs(body_goal.x_m) > envelope.cross_track_tolerance_m &&
        std::abs(body_goal.x_m) >= std::abs(body_goal.y_m)) {
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::LateralOutOfScope;
        out.detail = "lateral correction rejects dominant along-track goal";
        return out;
    }
    if (std::abs(body_goal.y_m) > envelope.max_lateral_correction_m + kEpsM) {
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::LateralOutOfScope;
        out.detail = "lateral correction range exceeds short-correction limit";
        return out;
    }
    if (envelope.max_strafe_mps <= kEpsM) {
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::StrafeNotInEnvelope;
        out.detail = "strafe speed not in qualified envelope";
        return out;
    }

    bool speed_clamped = false;
    const double desired =
        chooseSpeed(request, envelope.max_strafe_mps, envelope.nominal_strafe_mps, &speed_clamped);
    if (desired <= kEpsM) {
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::StrafeNotInEnvelope;
        out.detail = "strafe speed limit is zero";
        return out;
    }

    BodyMotionCommand cmd;
    cmd.gait = envelope.gait;
    cmd.vx_body_mps = 0.0;
    cmd.vy_body_mps = (body_goal.y_m >= 0.0) ? desired : -desired;
    cmd.yaw_rate_radps = 0.0;
    out.command = cmd;
    out.phase = ApproachPhase::Strafing;
    out.commanded_speed_mps = desired;
    out.commanded_yaw_rate_radps = 0.0;
    if (speed_clamped) {
        out.kind = OutcomeKind::Adjust;
        out.adjust = AdjustReason::SpeedClampedToEnvelope;
        out.detail = "strafe speed clamped to qualified envelope";
    } else {
        out.kind = OutcomeKind::Progress;
        out.detail = body_goal.y_m >= 0.0 ? "short lateral left (+vy)" : "short lateral right (-vy)";
    }
    return out;
}

Decision evaluate(const QualifiedEnvelope& envelope, const Request& request) {
    if (request.mode == ApproachMode::TurnAndWalk) {
        return evaluateTurnAndWalk(envelope, request);
    }
    if (request.mode == ApproachMode::LateralCorrection) {
        return evaluateLateralCorrection(envelope, request);
    }
    return evaluateStraightApproach(envelope, request);
}

LifecycleDecision evaluateLifecycle(const QualifiedEnvelope& envelope, const LifecycleInput& input) {
    LifecycleDecision out;

    if (input.plan_blocked) {
        Decision blocked;
        blocked.kind = OutcomeKind::Stop;
        blocked.stop = StopReason::PlanBlocked;
        blocked.mode = input.request.mode;
        blocked.request_id = input.request.request_id;
        blocked.detail = "local plan blocked; no executable body motion";
        out.current = blocked;
        return out;
    }

    if (input.active_request.has_value() &&
        input.active_request->request_id != input.request.request_id &&
        !input.request.cancel) {
        Decision replaced;
        replaced.kind = OutcomeKind::Stop;
        replaced.stop = StopReason::GoalReplaced;
        replaced.mode = input.active_request->mode;
        replaced.request_id = input.active_request->request_id;
        replaced.detail = "active goal superseded by replacement request";
        out.superseded = replaced;
    }

    out.current = evaluate(envelope, input.request);
    return out;
}

Fixture makeFixture(FixtureId id) {
    Fixture fixture;
    fixture.id = id;
    fixture.envelope = tripodLevelFloorSeedEnvelope();
    fixture.request.requested_gait = GaitType::TRIPOD;
    fixture.request.hold_heading = true;
    fixture.request.mode = ApproachMode::Straight;
    fixture.request.request_id = static_cast<std::uint64_t>(id) + 1;

    switch (id) {
        case FixtureId::StraightApproachProgress:
            fixture.label = "straight_approach_progress";
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.20, 0.0, 0.0};
            fixture.request.requested_speed_mps = 0.0;
            fixture.expected_kind = OutcomeKind::Progress;
            fixture.expected_phase = ApproachPhase::Walking;
            break;
        case FixtureId::SpeedClampAdjust:
            fixture.label = "speed_clamp_adjust";
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.40, 0.0, 0.0};
            fixture.request.requested_speed_mps = 0.50;
            fixture.expected_kind = OutcomeKind::Adjust;
            fixture.expected_adjust = AdjustReason::SpeedClampedToEnvelope;
            fixture.expected_phase = ApproachPhase::Walking;
            break;
        case FixtureId::GoalReachedStop:
            fixture.label = "goal_reached_stop";
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.02, 0.0, 0.0};
            fixture.expected_kind = OutcomeKind::Stop;
            fixture.expected_stop = StopReason::GoalReached;
            break;
        case FixtureId::CancelStop:
            fixture.label = "cancel_stop";
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.20, 0.0, 0.0};
            fixture.request.cancel = true;
            fixture.expected_kind = OutcomeKind::Stop;
            fixture.expected_stop = StopReason::Cancelled;
            break;
        case FixtureId::ReverseApproachProgress:
            fixture.label = "reverse_approach_progress";
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {-0.20, 0.0, 0.0};
            fixture.request.requested_speed_mps = 0.0;
            fixture.expected_kind = OutcomeKind::Progress;
            fixture.expected_phase = ApproachPhase::Walking;
            break;
        case FixtureId::OffAxisRejectStop:
            fixture.label = "off_axis_reject_stop";
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.10, 0.20, 0.0};
            fixture.expected_kind = OutcomeKind::Stop;
            fixture.expected_stop = StopReason::OffAxisGoal;
            break;
        case FixtureId::OvershootStop:
            fixture.label = "overshoot_stop";
            fixture.request.pose = {0.20, 0.0, 0.0};
            fixture.request.goal = {0.20, 0.10, 0.0};
            fixture.expected_kind = OutcomeKind::Stop;
            fixture.expected_stop = StopReason::Overshoot;
            break;
        case FixtureId::TurnAndWalkTurnPhaseProgress:
            fixture.label = "turn_and_walk_turn_phase_progress";
            fixture.request.mode = ApproachMode::TurnAndWalk;
            fixture.request.hold_heading = false;
            // Long diagonal goal; heading 0 → need ~π/4 turn first.
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.50, 0.50, 0.0};
            fixture.expected_kind = OutcomeKind::Progress;
            fixture.expected_phase = ApproachPhase::Turning;
            break;
        case FixtureId::TurnAndWalkWalkPhaseProgress:
            fixture.label = "turn_and_walk_walk_phase_progress";
            fixture.request.mode = ApproachMode::TurnAndWalk;
            fixture.request.hold_heading = false;
            // Heading already on path bearing (π/4).
            fixture.request.pose = {0.0, 0.0, kPi / 4.0};
            fixture.request.goal = {0.50, 0.50, 0.0};
            fixture.expected_kind = OutcomeKind::Progress;
            fixture.expected_phase = ApproachPhase::Walking;
            break;
        case FixtureId::TurnAndWalkYawClampAdjust:
            fixture.label = "turn_and_walk_yaw_clamp_adjust";
            fixture.request.mode = ApproachMode::TurnAndWalk;
            fixture.request.hold_heading = false;
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.50, 0.50, 0.0};
            fixture.request.requested_yaw_rate_radps = 1.0;  // above 0.45
            fixture.expected_kind = OutcomeKind::Adjust;
            fixture.expected_adjust = AdjustReason::YawRateClampedToEnvelope;
            fixture.expected_phase = ApproachPhase::Turning;
            break;
        case FixtureId::TurnAndWalkFinalYawSettle:
            fixture.label = "turn_and_walk_final_yaw_settle";
            fixture.request.mode = ApproachMode::TurnAndWalk;
            fixture.request.hold_heading = false;
            fixture.request.require_final_yaw = true;
            fixture.request.pose = {0.50, 0.50, 0.0};
            fixture.request.goal = {0.50, 0.50, kPi / 2.0};
            fixture.expected_kind = OutcomeKind::Progress;
            fixture.expected_phase = ApproachPhase::SettlingYaw;
            break;
        case FixtureId::TurnAndWalkGoalReachedStop:
            fixture.label = "turn_and_walk_goal_reached_stop";
            fixture.request.mode = ApproachMode::TurnAndWalk;
            fixture.request.hold_heading = false;
            fixture.request.require_final_yaw = true;
            fixture.request.pose = {0.50, 0.50, kPi / 2.0};
            fixture.request.goal = {0.52, 0.50, kPi / 2.0};  // within XY+yaw tol
            fixture.expected_kind = OutcomeKind::Stop;
            fixture.expected_stop = StopReason::GoalReached;
            break;
        case FixtureId::TurnAndWalkYawUnavailableStop:
            fixture.label = "turn_and_walk_yaw_unavailable_stop";
            fixture.request.mode = ApproachMode::TurnAndWalk;
            fixture.request.hold_heading = false;
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.50, 0.50, 0.0};
            fixture.envelope.max_yaw_radps = 0.0;
            fixture.expected_kind = OutcomeKind::Stop;
            fixture.expected_stop = StopReason::YawNotInEnvelope;
            break;
        case FixtureId::LateralLeftProgress:
            fixture.label = "lateral_left_progress";
            fixture.request.mode = ApproachMode::LateralCorrection;
            fixture.request.hold_heading = true;
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.0, 0.10, 0.0};
            fixture.expected_kind = OutcomeKind::Progress;
            fixture.expected_phase = ApproachPhase::Strafing;
            break;
        case FixtureId::LateralRightProgress:
            fixture.label = "lateral_right_progress";
            fixture.request.mode = ApproachMode::LateralCorrection;
            fixture.request.hold_heading = true;
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.0, -0.10, 0.0};
            fixture.expected_kind = OutcomeKind::Progress;
            fixture.expected_phase = ApproachPhase::Strafing;
            break;
        case FixtureId::LateralSpeedClampAdjust:
            fixture.label = "lateral_speed_clamp_adjust";
            fixture.request.mode = ApproachMode::LateralCorrection;
            fixture.request.hold_heading = true;
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.0, 0.10, 0.0};
            fixture.request.requested_speed_mps = 0.20;  // above strafe 0.05
            fixture.expected_kind = OutcomeKind::Adjust;
            fixture.expected_adjust = AdjustReason::SpeedClampedToEnvelope;
            fixture.expected_phase = ApproachPhase::Strafing;
            break;
        case FixtureId::LateralGoalReachedStop:
            fixture.label = "lateral_goal_reached_stop";
            fixture.request.mode = ApproachMode::LateralCorrection;
            fixture.request.hold_heading = true;
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.0, 0.02, 0.0};
            fixture.expected_kind = OutcomeKind::Stop;
            fixture.expected_stop = StopReason::GoalReached;
            break;
        case FixtureId::LateralRangeTooLongStop:
            fixture.label = "lateral_range_too_long_stop";
            fixture.request.mode = ApproachMode::LateralCorrection;
            fixture.request.hold_heading = true;
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.0, 0.30, 0.0};  // > 0.15 short limit
            fixture.expected_kind = OutcomeKind::Stop;
            fixture.expected_stop = StopReason::LateralOutOfScope;
            break;
        case FixtureId::LateralAlongTrackRejectStop:
            fixture.label = "lateral_along_track_reject_stop";
            fixture.request.mode = ApproachMode::LateralCorrection;
            fixture.request.hold_heading = true;
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.20, 0.05, 0.0};  // along-track dominates
            fixture.expected_kind = OutcomeKind::Stop;
            fixture.expected_stop = StopReason::LateralOutOfScope;
            break;
        case FixtureId::LateralStrafeUnavailableStop:
            fixture.label = "lateral_strafe_unavailable_stop";
            fixture.request.mode = ApproachMode::LateralCorrection;
            fixture.request.hold_heading = true;
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.0, 0.10, 0.0};
            fixture.envelope.max_strafe_mps = 0.0;
            fixture.expected_kind = OutcomeKind::Stop;
            fixture.expected_stop = StopReason::StrafeNotInEnvelope;
            break;
        case FixtureId::LifecycleCancelTurnAndWalk:
            fixture.label = "lifecycle_cancel_turn_and_walk";
            fixture.request.mode = ApproachMode::TurnAndWalk;
            fixture.request.hold_heading = false;
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.50, 0.50, 0.0};
            fixture.request.cancel = true;
            fixture.expected_kind = OutcomeKind::Stop;
            fixture.expected_stop = StopReason::Cancelled;
            break;
        case FixtureId::LifecycleCancelLateral:
            fixture.label = "lifecycle_cancel_lateral";
            fixture.request.mode = ApproachMode::LateralCorrection;
            fixture.request.hold_heading = true;
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.0, 0.10, 0.0};
            fixture.request.cancel = true;
            fixture.expected_kind = OutcomeKind::Stop;
            fixture.expected_stop = StopReason::Cancelled;
            break;
        case FixtureId::LifecycleGoalReplacement: {
            fixture.label = "lifecycle_goal_replacement";
            fixture.use_lifecycle = true;
            Request prior{};
            prior.mode = ApproachMode::Straight;
            prior.hold_heading = true;
            prior.pose = {0.0, 0.0, 0.0};
            prior.goal = {0.40, 0.0, 0.0};
            prior.request_id = 100;
            fixture.lifecycle.active_request = prior;
            fixture.lifecycle.request.mode = ApproachMode::LateralCorrection;
            fixture.lifecycle.request.hold_heading = true;
            fixture.lifecycle.request.pose = {0.0, 0.0, 0.0};
            fixture.lifecycle.request.goal = {0.0, 0.10, 0.0};
            fixture.lifecycle.request.request_id = 200;
            fixture.request = fixture.lifecycle.request;
            fixture.expect_superseded = true;
            fixture.expected_superseded_stop = StopReason::GoalReplaced;
            fixture.expected_kind = OutcomeKind::Progress;
            fixture.expected_phase = ApproachPhase::Strafing;
            break;
        }
        case FixtureId::LifecycleBlockedPlan:
            fixture.label = "lifecycle_blocked_plan";
            fixture.use_lifecycle = true;
            fixture.lifecycle.plan_blocked = true;
            fixture.lifecycle.request.mode = ApproachMode::Straight;
            fixture.lifecycle.request.pose = {0.0, 0.0, 0.0};
            fixture.lifecycle.request.goal = {0.20, 0.0, 0.0};
            fixture.lifecycle.request.request_id = 50;
            fixture.request = fixture.lifecycle.request;
            fixture.expected_kind = OutcomeKind::Stop;
            fixture.expected_stop = StopReason::PlanBlocked;
            break;
        case FixtureId::LifecycleOvershootStraight:
            // Same geometry as OvershootStop — named lifecycle exercise alias.
            fixture.label = "lifecycle_overshoot_straight";
            fixture.request.pose = {0.20, 0.0, 0.0};
            fixture.request.goal = {0.20, 0.10, 0.0};
            fixture.expected_kind = OutcomeKind::Stop;
            fixture.expected_stop = StopReason::Overshoot;
            break;
        case FixtureId::LifecycleFinalSettlingComplete:
            fixture.label = "lifecycle_final_settling_complete";
            fixture.request.mode = ApproachMode::TurnAndWalk;
            fixture.request.hold_heading = false;
            fixture.request.require_final_yaw = true;
            fixture.request.pose = {0.50, 0.50, kPi / 2.0};
            fixture.request.goal = {0.50, 0.50, kPi / 2.0};
            fixture.expected_kind = OutcomeKind::Stop;
            fixture.expected_stop = StopReason::GoalReached;
            break;
    }
    return fixture;
}

}  // namespace nav_executable
