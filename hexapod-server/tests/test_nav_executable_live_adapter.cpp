#include "nav_executable_live_adapter.hpp"
#include "navigation_manager.hpp"

#include "motion_intent_utils.hpp"

#include <cstdlib>
#include <iostream>
#include <string_view>

namespace {

void check(bool condition, const char* message) {
    if (condition) {
        return;
    }
    std::cerr << "FAIL: " << message << '\n';
    std::exit(EXIT_FAILURE);
}

void fillState(RobotState& est, const NavPose2d& pose, TimePointUs now, uint64_t sample_id) {
    est.valid = true;
    est.has_body_twist_state = true;
    est.body_twist_state.body_trans_m.x = pose.x_m;
    est.body_twist_state.body_trans_m.y = pose.y_m;
    est.body_twist_state.twist_pos_rad.z = pose.yaw_rad;
    est.sample_id = sample_id;
    est.timestamp_us = now;
}

void testDefaultsOff() {
    check(!nav_executable_live::liveEnabled(false), "config+env default off");
}

void testModeSelection() {
    const auto env = nav_executable::tripodLevelFloorSeedEnvelope();
    const auto short_mode = nav_executable_live::selectApproachMode(
        NavPose2d{0.0, 0.0, 0.0}, NavPose2d{0.10, 0.0, 0.0}, env);
    check(short_mode == nav_executable::ApproachMode::Straight, "short → straight");
    const auto long_mode = nav_executable_live::selectApproachMode(
        NavPose2d{0.0, 0.0, 0.0}, NavPose2d{0.50, 0.10, 0.2}, env);
    check(long_mode == nav_executable::ApproachMode::TurnAndWalk, "long → turn-and-walk");
}

void testTickProgressNoAuthority() {
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    nav_executable_live::TickInput input{};
    input.walk_base = walk;
    input.pose = NavPose2d{0.0, 0.0, 0.0};
    input.goal = NavPose2d{0.40, 0.0, 0.0};
    input.request_id = 1;
    const auto result = nav_executable_live::evaluateTick(input);
    check(result.live_applied, "live applied");
    check(!result.sensor_authority, "no sensor authority");
    check(result.release_authority_measured_owner, "owner retains release");
    check(!result.defaults_promoted, "defaults off");
    check(result.lifecycle.current.kind != nav_executable::OutcomeKind::Stop ||
              result.lifecycle.current.stop == nav_executable::StopReason::None,
          "expect motion or non-stop");
    check(result.selected_mode == nav_executable::ApproachMode::TurnAndWalk, "long goal mode");
    check(std::abs(result.intent.cmd_vx_mps.value) > 1e-9 ||
              std::abs(result.intent.cmd_yaw_radps.value) > 1e-9,
          "commands planar motion");
}

void testTickGoalReachedStops() {
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    nav_executable_live::TickInput input{};
    input.walk_base = walk;
    input.pose = NavPose2d{0.40, 0.0, 0.0};
    input.goal = NavPose2d{0.40, 0.0, 0.0};
    input.require_final_yaw = false;
    input.request_id = 2;
    // Force straight short-range by placing already at goal.
    const auto result = nav_executable_live::evaluateTick(input);
    check(result.lifecycle.current.kind == nav_executable::OutcomeKind::Stop, "stop");
    check(result.lifecycle.current.stop == nav_executable::StopReason::GoalReached ||
              result.lifecycle.current.stop == nav_executable::StopReason::ZeroDisplacementGoal,
          "goal terminal");
    check(result.stop_navigation, "stop navigation");
    check(!result.sensor_authority, "no sensor authority");
}

void testTickPlanBlocked() {
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    nav_executable_live::TickInput input{};
    input.walk_base = walk;
    input.pose = NavPose2d{0.0, 0.0, 0.0};
    input.goal = NavPose2d{0.40, 0.0, 0.0};
    input.plan_blocked = true;
    input.request_id = 3;
    const auto result = nav_executable_live::evaluateTick(input);
    check(result.lifecycle.current.kind == nav_executable::OutcomeKind::Stop, "stop");
    check(result.lifecycle.current.stop == nav_executable::StopReason::PlanBlocked, "blocked");
    check(result.stop_navigation, "stop navigation");
}

void testNavigationManagerLivePath() {
    control_config::NavBridgeConfig bridge{};
    bridge.executable_footholds_live = true;  // opt-in via config; env stays off
    NavigationManager nav(LocalMapConfig{}, LocalPlannerConfig{}, bridge);
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    nav.startNavigateToPose(walk, NavPose2d{0.40, 0.0, 0.0});
    check(nav.monitor().executable_footholds_live, "monitor shows live");

    RobotState est{};
    fillState(est, NavPose2d{0.0, 0.0, 0.0}, TimePointUs{1'000'000}, 1);
    const MotionIntent out = nav.mergeIntent(walk, est, TimePointUs{1'020'000});
    check(nav.active(), "still active");
    check(nav.monitor().executable_footholds_live, "live tick");
    check(std::string_view{nav.monitor().executable_outcome} == "progress" ||
              std::string_view{nav.monitor().executable_outcome} == "adjust",
          "progress/adjust outcome");
    check(std::abs(out.cmd_vx_mps.value) > 1e-9 || std::abs(out.cmd_yaw_radps.value) > 1e-9,
          "live command nonzero");
    check(!nav_executable_live::envLiveEnabled() || bridge.executable_footholds_live,
          "enabled via config");
}

void testNavigationManagerDefaultOffUsesLegacy() {
    NavigationManager nav(LocalMapConfig{}, LocalPlannerConfig{});  // flag false
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    // Raw waypoints path (non map-aware) should not mark executable live.
    nav.startRawFollowWaypoints(walk, {NavPose2d{0.2, 0.0, 0.0}});
    check(!nav.monitor().executable_footholds_live, "raw waypoints not live");
}

}  // namespace

int main() {
    // Ensure env gate is off for deterministic host tests.
    unsetenv("HEXAPOD_NAV_EXECUTABLE_LIVE");
    testDefaultsOff();
    testModeSelection();
    testTickProgressNoAuthority();
    testTickGoalReachedStops();
    testTickPlanBlocked();
    testNavigationManagerLivePath();
    testNavigationManagerDefaultOffUsesLegacy();
    std::cout << "ok\n";
    return EXIT_SUCCESS;
}
