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
    const double range_m = std::hypot(goal.x_m - pose.x_m, goal.y_m - pose.y_m);
    if (range_m + nav_executable::kEpsM >= envelope.long_goal_min_range_m) {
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
    request.require_final_yaw =
        (mode == nav_executable::ApproachMode::TurnAndWalk) && input.require_final_yaw;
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

}  // namespace nav_executable_live
