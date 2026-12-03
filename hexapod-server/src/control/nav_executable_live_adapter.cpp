#include "nav_executable_live_adapter.hpp"

#include "nav_to_locomotion.hpp"

#include <cmath>
#include <cstdlib>
#include <string_view>

namespace nav_executable_live {
namespace {

bool envFlagIsOne(const char* name) {
    const char* value = std::getenv(name);
    return value != nullptr && std::string_view(value) == "1";
}

MotionIntent stopFromWalkBase(const MotionIntent& walk_base) {
    MotionIntent out = walk_base;
    applyNavCommandToMotionIntent(NavCommand{}, out);
    return out;
}

MotionIntent intentFromDecision(const MotionIntent& walk_base,
                                const nav_executable::Decision& decision) {
    MotionIntent out = walk_base;
    if (decision.command.has_value()) {
        applyNavCommandToMotionIntent(bodyMotionToNavCommand(*decision.command), out);
        out.gait = decision.command->gait;
    } else {
        applyNavCommandToMotionIntent(NavCommand{}, out);
    }
    return out;
}

bool isTerminalStop(nav_executable::StopReason reason) {
    using nav_executable::StopReason;
    switch (reason) {
        case StopReason::Cancelled:
        case StopReason::GoalReached:
        case StopReason::PlanBlocked:
        case StopReason::Overshoot:
        case StopReason::OffAxisGoal:
        case StopReason::GaitNotInEnvelope:
        case StopReason::YawNotInEnvelope:
        case StopReason::StrafeNotInEnvelope:
        case StopReason::LateralOutOfScope:
        case StopReason::EnvelopeUnavailable:
        case StopReason::ZeroDisplacementGoal:
            return true;
        case StopReason::None:
        case StopReason::GoalReplaced:
            return false;
    }
    return true;
}

}  // namespace

bool envLiveEnabled() {
    static const bool enabled = envFlagIsOne("HEXAPOD_NAV_EXECUTABLE_LIVE");
    return enabled;
}

bool liveEnabled(bool config_flag) {
    return config_flag || envLiveEnabled();
}

nav_executable::ApproachMode selectApproachMode(
    const NavPose2d& pose, const NavPose2d& goal,
    const nav_executable::QualifiedEnvelope& envelope) {
    const double dx = goal.x_m - pose.x_m;
    const double dy = goal.y_m - pose.y_m;
    const double c = std::cos(pose.yaw_rad);
    const double s = std::sin(pose.yaw_rad);
    const double body_x = c * dx + s * dy;
    const double body_y = -s * dx + c * dy;
    const double range_m = std::hypot(body_x, body_y);
    if (range_m <= envelope.goal_tolerance_m) {
        return nav_executable::ApproachMode::Straight;
    }
    const bool short_range =
        range_m + nav_executable::kEpsM < envelope.long_goal_min_range_m;
    // Pure short lateral: dominant body-Y with along-track inside cross-track
    // tol. A 120×120 mm diagonal has significant X and Y — Straight would stop
    // OffAxis, so use TurnAndWalk instead of LateralCorrection.
    const bool pure_short_lateral =
        short_range &&
        std::abs(body_y) > envelope.cross_track_tolerance_m &&
        std::abs(body_x) <= envelope.cross_track_tolerance_m + nav_executable::kEpsM &&
        std::abs(body_y) <= envelope.max_lateral_correction_m + nav_executable::kEpsM;
    if (pure_short_lateral) {
        return nav_executable::ApproachMode::LateralCorrection;
    }
    // Turn for off-axis legs that do not fit the short strafe envelope, or
    // when the along-axis tolerance would stop short of planar arrival.
    if (!short_range || std::abs(body_y) > envelope.cross_track_tolerance_m ||
        std::abs(body_x) <= envelope.goal_tolerance_m) {
        return nav_executable::ApproachMode::TurnAndWalk;
    }
    return nav_executable::ApproachMode::Straight;
}

nav_executable::Request makeRequest(const TickInput& input,
                                    nav_executable::ApproachMode mode) {
    nav_executable::Request request{};
    request.pose = nav_executable::Pose2d{input.pose.x_m, input.pose.y_m, input.pose.yaw_rad};
    request.goal = nav_executable::Pose2d{input.goal.x_m, input.goal.y_m, input.goal.yaw_rad};
    request.requested_gait = input.requested_gait;
    request.mode = mode;
    request.cancel = input.cancel;
    request.hold_heading = (mode != nav_executable::ApproachMode::TurnAndWalk);
    // Honour final-yaw for Straight / Lateral coincident goals as well as
    // TurnAndWalk — otherwise a 0.8 rad yaw-only goal completes at once.
    request.require_final_yaw = input.require_final_yaw;
    request.request_id = input.request_id;
    return request;
}

NavCommand bodyMotionToNavCommand(const nav_executable::BodyMotionCommand& cmd) {
    NavCommand nav{};
    nav.vx_mps = cmd.vx_body_mps;
    nav.vy_mps = cmd.vy_body_mps;
    nav.yaw_rate_radps = cmd.yaw_rate_radps;
    nav.stop_at_goal = false;
    return nav;
}

TickResult evaluateTick(const TickInput& input) {
    TickResult result{};
    result.sensor_authority = false;
    result.release_authority_measured_owner = true;
    result.defaults_promoted = false;
    result.live_applied = true;

    result.selected_mode = selectApproachMode(input.pose, input.goal, input.envelope);
    // Keep tracking the path bearing as the robot turns and approaches this
    // waypoint. Reclassifying from the changing body frame can stop short.
    const auto& previous = input.active_request;
    if (previous && previous->request_id == input.request_id &&
        previous->goal.x_m == input.goal.x_m && previous->goal.y_m == input.goal.y_m &&
        previous->mode == nav_executable::ApproachMode::TurnAndWalk) {
        result.selected_mode = previous->mode;
    }
    result.request_used = makeRequest(input, result.selected_mode);

    nav_executable::LifecycleInput life{};
    life.request = result.request_used;
    life.plan_blocked = input.plan_blocked;
    life.active_request = input.active_request;

    result.lifecycle = nav_executable::evaluateLifecycle(input.envelope, life);
    const nav_executable::Decision& decision = result.lifecycle.current;

    if (decision.kind == nav_executable::OutcomeKind::Stop) {
        result.intent = stopFromWalkBase(input.walk_base);
        result.stop_navigation = isTerminalStop(decision.stop);
        result.detail = decision.detail;
        return result;
    }

    result.intent = intentFromDecision(input.walk_base, decision);
    result.stop_navigation = false;
    result.detail = decision.detail;
    return result;
}

const char* stopReasonName(nav_executable::StopReason reason) {
    return nav_executable::stopReasonName(reason);
}

bool isGoalArrivalStop(nav_executable::StopReason reason) {
    return reason == nav_executable::StopReason::GoalReached ||
           reason == nav_executable::StopReason::ZeroDisplacementGoal;
}

WaypointTickResult evaluateWaypointRouteTick(const WaypointTickInput& input) {
    WaypointTickResult out{};
    out.request_id = input.request_id;
    out.waypoint_index = input.index;

    if (input.waypoints == nullptr || input.waypoints->empty()) {
        out.empty_route = true;
        out.route_complete = true;
        out.tick.sensor_authority = false;
        out.tick.release_authority_measured_owner = true;
        out.tick.defaults_promoted = false;
        out.tick.live_applied = true;
        out.tick.stop_navigation = true;
        out.tick.intent = input.walk_base;
        applyNavCommandToMotionIntent(NavCommand{}, out.tick.intent);
        out.tick.detail = "empty_waypoint_route";
        return out;
    }

    std::size_t index = input.index;
    if (index >= input.waypoints->size()) {
        index = input.waypoints->size() - 1;
    }

    std::optional<nav_executable::Request> active = input.active_request;
    std::uint64_t request_id = input.request_id == 0 ? 1 : input.request_id;
    // At most one advance per tick (arrival → next), then evaluate the active goal.
    for (int pass = 0; pass < 2; ++pass) {
        TickInput tick_in{};
        tick_in.walk_base = input.walk_base;
        tick_in.pose = input.pose;
        tick_in.goal = (*input.waypoints)[index];
        tick_in.requested_gait = input.requested_gait;
        tick_in.cancel = input.cancel;
        tick_in.plan_blocked = input.plan_blocked;
        tick_in.require_final_yaw = (index + 1 == input.waypoints->size());
        tick_in.request_id = request_id;
        tick_in.active_request = active;
        tick_in.envelope = input.envelope;

        TickResult tick = evaluateTick(tick_in);
        out.tick = tick;
        out.waypoint_index = index;
        out.request_id = request_id;

        const bool arrival =
            tick.lifecycle.current.kind == nav_executable::OutcomeKind::Stop &&
            isGoalArrivalStop(tick.lifecycle.current.stop);
        if (arrival && index + 1 < input.waypoints->size()) {
            ++index;
            ++request_id;
            active.reset();
            out.advanced = true;
            continue;
        }

        if (arrival && index + 1 >= input.waypoints->size()) {
            out.route_complete = true;
            out.tick.stop_navigation = true;
        }
        break;
    }
    return out;
}

}  // namespace nav_executable_live
