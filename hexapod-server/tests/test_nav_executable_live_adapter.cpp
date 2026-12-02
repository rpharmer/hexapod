#include "nav_executable_live_adapter.hpp"
#include "navigation_manager.hpp"

#include "motion_intent_utils.hpp"

#include <cstdlib>
#include <iostream>
#include <string_view>
#include <vector>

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
    const auto result = nav_executable_live::evaluateTick(input);
    check(result.lifecycle.current.kind == nav_executable::OutcomeKind::Stop, "stop");
    check(nav_executable_live::isGoalArrivalStop(result.lifecycle.current.stop), "goal terminal");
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

void testWaypointRouteAdvances() {
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    const std::vector<NavPose2d> wps{
        NavPose2d{0.10, 0.0, 0.0},
        NavPose2d{0.40, 0.0, 0.0},
    };
    nav_executable_live::WaypointTickInput input{};
    input.walk_base = walk;
    input.pose = NavPose2d{0.10, 0.0, 0.0};  // already at first WP
    input.waypoints = &wps;
    input.index = 0;
    input.request_id = 1;
    const auto result = nav_executable_live::evaluateWaypointRouteTick(input);
    check(result.advanced, "advanced past first waypoint");
    check(result.waypoint_index == 1u, "now on second waypoint");
    check(!result.route_complete, "route not complete");
    check(!result.tick.sensor_authority, "no sensor authority");
    check(result.tick.release_authority_measured_owner, "owner retains release");
    check(std::abs(result.tick.intent.cmd_vx_mps.value) > 1e-9 ||
              std::abs(result.tick.intent.cmd_yaw_radps.value) > 1e-9,
          "commands toward next waypoint");
}

void testWaypointRouteCompletes() {
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    const std::vector<NavPose2d> wps{NavPose2d{0.20, 0.0, 0.0}};
    nav_executable_live::WaypointTickInput input{};
    input.walk_base = walk;
    input.pose = NavPose2d{0.20, 0.0, 0.0};
    input.waypoints = &wps;
    input.index = 0;
    input.request_id = 4;
    const auto result = nav_executable_live::evaluateWaypointRouteTick(input);
    check(result.route_complete, "route complete");
    check(result.tick.stop_navigation, "stop navigation");
    check(nav_executable_live::isGoalArrivalStop(result.tick.lifecycle.current.stop), "arrival");
}

void testNavigationManagerLiveGoto() {
    control_config::NavBridgeConfig bridge{};
    bridge.executable_footholds_live = true;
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
}

void testNavigationManagerLiveWaypoints() {
    control_config::NavBridgeConfig bridge{};
    bridge.executable_footholds_live = true;
    NavigationManager nav(LocalMapConfig{}, LocalPlannerConfig{}, bridge);
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    nav.startRawFollowWaypoints(
        walk, {NavPose2d{0.10, 0.0, 0.0}, NavPose2d{0.40, 0.0, 0.0}});
    check(nav.monitor().executable_footholds_live, "waypoints start live");
    check(nav.monitor().executable_waypoint_index == 0u, "start at index 0");

    RobotState est{};
    // Sit on first waypoint so the route advances in one tick.
    fillState(est, NavPose2d{0.10, 0.0, 0.0}, TimePointUs{2'000'000}, 2);
    const MotionIntent out = nav.mergeIntent(walk, est, TimePointUs{2'020'000});
    check(nav.active(), "still active after advance");
    check(nav.monitor().executable_footholds_live, "live waypoints tick");
    check(nav.monitor().executable_waypoint_index == 1u, "advanced to index 1");
    check(std::abs(out.cmd_vx_mps.value) > 1e-9 || std::abs(out.cmd_yaw_radps.value) > 1e-9,
          "commands second waypoint");
    check(!nav.monitor().bridge.active, "legacy bridge idle");
}

void testNavigationManagerDefaultOffUsesLegacy() {
    NavigationManager nav(LocalMapConfig{}, LocalPlannerConfig{});
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    nav.startRawFollowWaypoints(walk, {NavPose2d{0.2, 0.0, 0.0}});
    check(!nav.monitor().executable_footholds_live, "raw waypoints not live by default");
    check(nav.monitor().bridge.active, "legacy bridge active when flag off");
}

}  // namespace

int main() {
    unsetenv("HEXAPOD_NAV_EXECUTABLE_LIVE");
    testDefaultsOff();
    testModeSelection();
    testTickProgressNoAuthority();
    testTickGoalReachedStops();
    testTickPlanBlocked();
    testWaypointRouteAdvances();
    testWaypointRouteCompletes();
    testNavigationManagerLiveGoto();
    testNavigationManagerLiveWaypoints();
    testNavigationManagerDefaultOffUsesLegacy();
    std::cout << "ok\n";
    return EXIT_SUCCESS;
}
