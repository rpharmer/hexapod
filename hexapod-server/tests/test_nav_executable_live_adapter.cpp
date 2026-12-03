#include "nav_executable_live_adapter.hpp"
#include "navigation_manager.hpp"

#include "motion_intent_utils.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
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

void stepPose(NavPose2d& pose, const MotionIntent& intent, const double dt_s) {
    const PlanarMotionCommand cmd = planarMotionCommand(intent);
    const double c = std::cos(pose.yaw_rad);
    const double s = std::sin(pose.yaw_rad);
    pose.x_m += (c * cmd.vx_mps - s * cmd.vy_mps) * dt_s;
    pose.y_m += (s * cmd.vx_mps + c * cmd.vy_mps) * dt_s;
    pose.yaw_rad = navWrapAngleRad(pose.yaw_rad + cmd.yaw_rate_radps * dt_s);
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
    const auto lateral_mode = nav_executable_live::selectApproachMode(
        NavPose2d{0.0, 0.0, 0.0}, NavPose2d{0.0, 0.15, 0.0}, env);
    check(lateral_mode == nav_executable::ApproachMode::LateralCorrection,
          "150 mm sideways → short lateral");
    const auto diagonal_mode = nav_executable_live::selectApproachMode(
        NavPose2d{0.0, 0.0, 0.0}, NavPose2d{0.12, 0.12, 0.0}, env);
    check(diagonal_mode == nav_executable::ApproachMode::TurnAndWalk,
          "120×120 mm diagonal → turn-and-walk (not Straight OffAxis)");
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

// Repair cases: live goto must plan through NavigationManager (not bypass).
void testLiveOccupiedGoalBlocksAndReplans() {
    control_config::NavBridgeConfig bridge{};
    bridge.executable_footholds_live = true;
    auto source = std::make_shared<SyntheticLocalMapObservationSource>();
    // Occupied cells at the 0.25 m goal (the held-out live bug drove at ~0.08 m/s
    // with replan_count==0 instead of blocking).
    source->setStaticSamples({
        LocalMapObservationSample{0.25, 0.00, LocalMapCellState::Occupied},
        LocalMapObservationSample{0.25, 0.05, LocalMapCellState::Occupied},
        LocalMapObservationSample{0.25, -0.05, LocalMapCellState::Occupied},
        LocalMapObservationSample{0.20, 0.00, LocalMapCellState::Occupied},
        LocalMapObservationSample{0.30, 0.00, LocalMapCellState::Occupied},
    });
    NavigationManager nav(LocalMapConfig{}, LocalPlannerConfig{}, bridge);
    nav.addObservationSource(source);
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    MotionIntent stand = makeMotionIntent(RobotMode::STAND, GaitType::TRIPOD, 0.07);
    nav.startNavigateToPose(walk, NavPose2d{0.25, 0.0, 0.0});

    RobotState est{};
    fillState(est, NavPose2d{}, TimePointUs{10'000'000}, 9001);
    const MotionIntent out = nav.mergeIntent(stand, est, TimePointUs{10'020'000});
    check(nav.monitor().executable_footholds_live, "occupied goal uses live path");
    check(nav.monitor().replan_count >= 1, "occupied goal plans through manager");
    check(nav.monitor().lifecycle == NavigationLifecycleState::Blocked,
          "occupied goal reports Blocked");
    check(std::abs(out.cmd_vx_mps.value) < 1e-9 && std::abs(out.cmd_vy_mps.value) < 1e-9 &&
              std::abs(out.cmd_yaw_radps.value) < 1e-9,
          "occupied goal commands a safe stop");
}

void testLiveMidRouteObstacleReplans() {
    control_config::NavBridgeConfig bridge{};
    bridge.executable_footholds_live = true;
    auto source = std::make_shared<SyntheticLocalMapObservationSource>();
    NavigationManager nav(LocalMapConfig{}, LocalPlannerConfig{}, bridge);
    nav.addObservationSource(source);
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    MotionIntent stand = makeMotionIntent(RobotMode::STAND, GaitType::TRIPOD, 0.07);
    nav.startNavigateToPose(walk, NavPose2d{0.5, 0.0, 0.0});

    RobotState est{};
    NavPose2d sim{};
    const double dt_s = 0.02;
    for (uint64_t i = 1; i < 5000; ++i) {
        const TimePointUs now{11'000'000 + static_cast<uint64_t>(i * 20'000)};
        fillState(est, sim, now, 10000 + i);
        if (i == 40) {
            source->setStaticSamples({
                LocalMapObservationSample{0.22, 0.00, LocalMapCellState::Occupied},
                LocalMapObservationSample{0.27, 0.00, LocalMapCellState::Occupied},
            });
        }
        const MotionIntent last = nav.mergeIntent(stand, est, now);
        if (!nav.active()) {
            break;
        }
        stepPose(sim, last, dt_s);
    }
    check(nav.monitor().executable_footholds_live || nav.monitor().replan_count >= 2,
          "live mid-route path exercised");
    check(nav.monitor().replan_count >= 2,
          "mid-route obstacle insertion triggers replan through manager");
    check(nav.monitor().lifecycle != NavigationLifecycleState::MapUnavailable,
          "replanned live navigation keeps a usable lifecycle");
}

void testLiveYawOnlySettlesHeading() {
    control_config::NavBridgeConfig bridge{};
    bridge.executable_footholds_live = true;
    NavigationManager nav(LocalMapConfig{}, LocalPlannerConfig{}, bridge);
    nav.addObservationSource(std::make_shared<SyntheticLocalMapObservationSource>());
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    MotionIntent stand = makeMotionIntent(RobotMode::STAND, GaitType::TRIPOD, 0.07);
    FollowWaypoints::Params params{};
    params.go_to.rotate_first = false;
    nav.startNavigateToPose(walk, NavPose2d{0.0, 0.0, 0.8}, params);

    RobotState est{};
    NavPose2d yaw_pose{};
    const double dt_s = 0.02;
    bool saw_yaw_command = false;
    for (uint64_t i = 1; i < 1000; ++i) {
        const TimePointUs now{12'000'000 + i * 20'000};
        fillState(est, yaw_pose, now, 11000 + i);
        const MotionIntent command = nav.mergeIntent(stand, est, now);
        if (i == 1) {
            check(nav.active(), "yaw-only live goal stays active while heading is open");
            check(nav.monitor().executable_footholds_live, "yaw-only uses live path");
        }
        saw_yaw_command |= command.cmd_yaw_radps.value > 0.05;
        stepPose(yaw_pose, command, dt_s);
        if (!nav.active()) {
            break;
        }
    }
    check(saw_yaw_command, "yaw-only live goal issues a turn command");
    check(nav.monitor().lifecycle == NavigationLifecycleState::Completed,
          "yaw-only live goal completes after settling heading");
    check(std::abs(navWrapAngleRad(0.8 - yaw_pose.yaw_rad)) < 0.2,
          "completed live yaw-only pose satisfies requested heading");
}

// HLC-39: horizon-truncated A* segment ending at 0.55 m must not complete a 1.0 m goal.
class TruncatedHorizonPlanner final : public ILocalPlanner {
public:
    LocalPlanResult plan(const LocalPlanRequest& request) const override {
        LocalPlanResult result{};
        result.status = LocalPlanStatus::Ready;
        const double goal_range =
            std::hypot(request.goal_pose.x_m - request.current_pose.x_m,
                       request.goal_pose.y_m - request.current_pose.y_m);
        if (goal_range <= 0.08) {
            result.status = LocalPlanStatus::GoalReached;
            result.waypoints = {request.goal_pose};
            return result;
        }
        // First call from origin → partial segment to 0.55 m (review reproduction).
        // Later calls from near 0.55 m → remainder toward the true 1.0 m goal.
        if (request.current_pose.x_m < 0.40) {
            result.waypoints = {NavPose2d{0.55, 0.0, request.current_pose.yaw_rad}};
            result.path_length_m = 0.55 - request.current_pose.x_m;
            return result;
        }
        result.waypoints = {request.goal_pose};
        result.path_length_m =
            std::hypot(request.goal_pose.x_m - request.current_pose.x_m,
                       request.goal_pose.y_m - request.current_pose.y_m);
        return result;
    }
};

void testLivePartialSegmentDoesNotCompleteGoal() {
    control_config::NavBridgeConfig bridge{};
    bridge.executable_footholds_live = true;
    NavigationManager nav(LocalMapConfig{}, LocalPlannerConfig{}, bridge,
                          std::make_unique<TruncatedHorizonPlanner>());
    nav.addObservationSource(std::make_shared<SyntheticLocalMapObservationSource>());
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    MotionIntent stand = makeMotionIntent(RobotMode::STAND, GaitType::TRIPOD, 0.07);
    nav.startNavigateToPose(walk, NavPose2d{1.0, 0.0, 0.0});

    RobotState est{};
    NavPose2d sim{};
    const double dt_s = 0.02;
    bool saw_segment_replan = false;
    for (uint64_t i = 1; i < 8000; ++i) {
        const TimePointUs now{20'000'000 + static_cast<uint64_t>(i * 20'000)};
        fillState(est, sim, now, 20000 + i);
        const MotionIntent last = nav.mergeIntent(stand, est, now);
        if (std::string_view{nav.monitor().executable_stop_reason} == "segment_replan") {
            saw_segment_replan = true;
            check(nav.active(), "segment replan keeps navigation active");
            check(nav.monitor().lifecycle != NavigationLifecycleState::Completed,
                  "0.55 m segment arrival must not complete a 1.0 m goal");
            check(sim.x_m < 0.70, "segment replan happens near the truncated horizon");
        }
        if (!nav.active()) {
            break;
        }
        stepPose(sim, last, dt_s);
    }
    check(saw_segment_replan, "live goto replans after partial-segment arrival");
    check(nav.monitor().lifecycle == NavigationLifecycleState::Completed,
          "1.0 m goal eventually completes after remainder replan");
    check(sim.x_m > 0.90, "completed pose is near the true 1.0 m goal, not 0.55 m");
}

void testLiveShortLateralLegProgresses() {
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    nav_executable_live::TickInput input{};
    input.walk_base = walk;
    input.pose = NavPose2d{0.0, 0.0, 0.0};
    input.goal = NavPose2d{0.0, 0.15, 0.0};  // 150 mm sideways planner waypoint
    input.require_final_yaw = false;
    input.request_id = 9;
    const auto result = nav_executable_live::evaluateTick(input);
    check(result.selected_mode == nav_executable::ApproachMode::LateralCorrection,
          "150 mm sideways selects lateral");
    check(result.lifecycle.current.kind != nav_executable::OutcomeKind::Stop,
          "short lateral must not stop as overshoot");
    check(result.intent.cmd_vy_mps.value > 1e-9, "short lateral commands +vy");
}

// HLC-43: 120×120 mm diagonal must progress (TurnAndWalk), not Straight OffAxis.
void testLiveShortDiagonalProgresses() {
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    nav_executable_live::TickInput input{};
    input.walk_base = walk;
    input.pose = NavPose2d{0.0, 0.0, 0.0};
    input.goal = NavPose2d{0.12, 0.12, 0.0};
    input.require_final_yaw = false;
    input.request_id = 10;
    const auto result = nav_executable_live::evaluateTick(input);
    check(result.selected_mode == nav_executable::ApproachMode::TurnAndWalk,
          "120×120 mm selects turn-and-walk");
    check(result.lifecycle.current.kind != nav_executable::OutcomeKind::Stop,
          "short diagonal must not reject as OffAxis/Overshoot");
    check(std::abs(result.intent.cmd_vx_mps.value) > 1e-9 ||
              std::abs(result.intent.cmd_yaw_radps.value) > 1e-9,
          "short diagonal commands turn or walk");
}

void testLiveLocalRoutesReachPositionAndYaw() {
    control_config::NavBridgeConfig bridge{};
    bridge.executable_footholds_live = true;
    const MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    const MotionIntent stand = makeMotionIntent(RobotMode::STAND, GaitType::TRIPOD, 0.14);
    for (const auto& goal : {NavPose2d{.12, .12, 0.0},
                             NavPose2d{0.0, .20, 0.0},
                             NavPose2d{0.0, .10, .4}}) {
        NavigationManager nav(LocalMapConfig{}, LocalPlannerConfig{}, bridge);
        nav.startNavigateToPose(walk, goal);
        RobotState est{};
        NavPose2d pose{};
        for (uint64_t tick = 1; tick <= 5000 && nav.active(); ++tick) {
            const TimePointUs now{tick * 5000};
            fillState(est, pose, now, tick);
            const auto command = nav.mergeIntent(stand, est, now);
            stepPose(pose, command, .005);
        }
        check(nav.monitor().lifecycle == NavigationLifecycleState::Completed,
              "local diagonal and lateral routes must reach their terminal pose");
        check(std::hypot(goal.x_m - pose.x_m, goal.y_m - pose.y_m) <=
                  nav_executable::kDefaultGoalToleranceM,
              "terminal position stays within the live envelope");
        check(std::abs(navWrapAngleRad(goal.yaw_rad - pose.yaw_rad)) <=
                  nav_executable::kDefaultYawToleranceRad,
              "terminal yaw stays within the live envelope");
    }
}

// HLC-43: 25 mm grid — evaluator GoalReached at ~40 mm must agree with manager
// terminal arrival (no replan loop).
void testLiveNearGoalArrivalAgreesOnFineGrid() {
    control_config::NavBridgeConfig bridge{};
    bridge.executable_footholds_live = true;
    LocalMapConfig map{};
    map.resolution_m = 0.025;
    NavigationManager nav(map, LocalPlannerConfig{}, bridge);
    nav.addObservationSource(std::make_shared<SyntheticLocalMapObservationSource>());
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    MotionIntent stand = makeMotionIntent(RobotMode::STAND, GaitType::TRIPOD, 0.07);
    nav.startNavigateToPose(walk, NavPose2d{0.20, 0.0, 0.0});

    RobotState est{};
    // Sit 40 mm from goal — inside §6.1 50 mm tol, outside the old 30 mm manager tol.
    const NavPose2d near{0.16, 0.0, 0.0};
    std::size_t replan_loops = 0;
    NavigationLifecycleState last = NavigationLifecycleState::Idle;
    for (uint64_t i = 1; i < 40; ++i) {
        const TimePointUs now{30'000'000 + i * 20'000};
        fillState(est, near, now, 30001 + i);
        (void)nav.mergeIntent(stand, est, now);
        if (std::string_view{nav.monitor().executable_stop_reason} == "segment_replan") {
            ++replan_loops;
        }
        last = nav.monitor().lifecycle;
        if (last == NavigationLifecycleState::Completed) {
            break;
        }
    }
    check(replan_loops == 0, "near-goal must not replan-loop when evaluator has arrived");
    check(last == NavigationLifecycleState::Completed,
          "40 mm from goal on 25 mm grid completes under aligned arrival tol");

    NavigationManager legacy(map, LocalPlannerConfig{});
    legacy.startNavigateToPose(walk, NavPose2d{0.20, 0.0, 0.0});
    (void)legacy.mergeIntent(stand, est, est.timestamp_us);
    check(legacy.active(), "legacy fine-grid arrival still requires the original 30 mm tolerance");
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
    testLiveOccupiedGoalBlocksAndReplans();
    testLiveMidRouteObstacleReplans();
    testLiveYawOnlySettlesHeading();
    testLivePartialSegmentDoesNotCompleteGoal();
    testLiveShortLateralLegProgresses();
    testLiveShortDiagonalProgresses();
    testLiveLocalRoutesReachPositionAndYaw();
    testLiveNearGoalArrivalAgreesOnFineGrid();
    std::cout << "ok\n";
    return EXIT_SUCCESS;
}
