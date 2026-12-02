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
    env.goal_tolerance_m = kDefaultGoalToleranceM;
    env.cross_track_tolerance_m = kDefaultCrossTrackToleranceM;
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
    }
    return "unknown";
}

Decision evaluateStraightApproach(const QualifiedEnvelope& envelope, const Request& request) {
    Decision out;
    out.request_id = request.request_id;

    if (request.cancel) {
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::Cancelled;
        out.detail = "cancel requested";
        return out;
    }
    if (!envelope.available) {
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::EnvelopeUnavailable;
        out.detail = "qualified envelope unavailable";
        return out;
    }
    if (request.requested_gait != envelope.gait) {
        out.kind = OutcomeKind::Stop;
        out.stop = StopReason::GaitNotInEnvelope;
        out.detail = "requested gait outside qualified envelope";
        return out;
    }

    const Pose2d body_goal = goalInBody(request.pose, request.goal);
    out.progress_along_approach_m = 0.0;
    out.remaining_along_approach_m = body_goal.x_m;
    out.cross_track_m = body_goal.y_m;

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

    const double max_axis =
        reverse ? envelope.max_reverse_mps : envelope.max_forward_mps;
    double desired = request.requested_speed_mps;
    if (desired <= kEpsM) {
        desired = envelope.nominal_forward_mps;
    }
    bool speed_clamped = false;
    if (desired > max_axis + kEpsM) {
        desired = max_axis;
        speed_clamped = true;
    }
    desired = clampAbs(desired, max_axis);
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
    if (!request.hold_heading) {
        // Straight-approach slice still refuses yaw commands; report adjust.
        // Future turn-and-walk belongs in a later slice.
        cmd.yaw_rate_radps = 0.0;
    }

    const bool projected = std::abs(body_goal.y_m) > kEpsM &&
                           std::abs(body_goal.y_m) <= envelope.cross_track_tolerance_m;

    out.command = cmd;
    out.commanded_speed_mps = desired;
    // Signed remaining along body ±X (positive = goal still ahead).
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

Fixture makeFixture(FixtureId id) {
    Fixture fixture;
    fixture.id = id;
    fixture.envelope = tripodLevelFloorSeedEnvelope();
    fixture.request.requested_gait = GaitType::TRIPOD;
    fixture.request.hold_heading = true;
    fixture.request.request_id = static_cast<std::uint64_t>(id) + 1;

    switch (id) {
        case FixtureId::StraightApproachProgress:
            fixture.label = "straight_approach_progress";
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.20, 0.0, 0.0};
            fixture.request.requested_speed_mps = 0.0;  // nominal
            fixture.expected_kind = OutcomeKind::Progress;
            break;
        case FixtureId::SpeedClampAdjust:
            fixture.label = "speed_clamp_adjust";
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.40, 0.0, 0.0};
            fixture.request.requested_speed_mps = 0.50;  // above 0.20 envelope
            fixture.expected_kind = OutcomeKind::Adjust;
            fixture.expected_adjust = AdjustReason::SpeedClampedToEnvelope;
            break;
        case FixtureId::GoalReachedStop:
            fixture.label = "goal_reached_stop";
            fixture.request.pose = {0.0, 0.0, 0.0};
            fixture.request.goal = {0.02, 0.0, 0.0};  // inside 0.05 m tol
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
            break;
        case FixtureId::OffAxisRejectStop:
            fixture.label = "off_axis_reject_stop";
            fixture.request.pose = {0.0, 0.0, 0.0};
            // Along-track still outside tolerance; lateral dominates.
            fixture.request.goal = {0.10, 0.20, 0.0};
            fixture.expected_kind = OutcomeKind::Stop;
            fixture.expected_stop = StopReason::OffAxisGoal;
            break;
        case FixtureId::OvershootStop:
            fixture.label = "overshoot_stop";
            // Along-track error 0; cross-track 0.10 m > goal tolerance.
            fixture.request.pose = {0.20, 0.0, 0.0};
            fixture.request.goal = {0.20, 0.10, 0.0};
            fixture.expected_kind = OutcomeKind::Stop;
            fixture.expected_stop = StopReason::Overshoot;
            break;
    }
    return fixture;
}

}  // namespace nav_executable
