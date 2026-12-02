#include "nav_obstacle_live_adapter.hpp"
#include "navigation_manager.hpp"

#include "motion_intent_utils.hpp"

#include <cstdlib>
#include <iostream>
#include <string_view>

namespace {

using nav_recovery::GaitLabel;
using nav_recovery::Reason;
using nav_recovery::Verdict;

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
    check(!nav_obstacle_live::liveEnabled(false), "config+env default off");
}

void testGaitTransitionProposalNoAuthority() {
    nav_obstacle_live::ProposalTickInput input{};
    input.gait.current = GaitLabel::Wave;
    input.gait.commanded_speed_mps = 0.10;
    input.gait.stable_ticks_at_speed = 4;
    input.gait.support_boundary_safe = true;
    input.eval_replan = false;
    input.eval_recovery = false;

    const auto result = nav_obstacle_live::evaluateProposalTick(input);
    check(result.live_applied, "live applied");
    check(result.gait_emitted, "gait emitted");
    check(!result.sensor_authority, "no sensor authority");
    check(!result.live_authority, "no live authority");
    check(result.release_authority_measured_owner, "owner retains release");
    check(!result.defaults_promoted, "defaults off");
    check(result.gait.verdict == Verdict::Transition, "transition");
    check(result.gait.selected == GaitLabel::Tripod, "to tripod");
    check(!result.gait.live_authority, "gait proposal only");
    check(!result.gait.defaults_promoted, "gait defaults off");
}

void testRecoveryProposalBounded() {
    nav_obstacle_live::ProposalTickInput input{};
    input.eval_gait = false;
    input.eval_replan = false;
    input.recovery.obstacle_present = true;
    input.recovery.path_now_clear = false;
    input.recovery.requested_lateral_offset_m = 0.10;
    input.recovery.recovery_steps_used = 1;
    input.recovery.occupancy_ok = true;
    input.recovery.stop_available = true;

    const auto result = nav_obstacle_live::evaluateProposalTick(input);
    check(result.recovery_emitted, "recovery emitted");
    check(result.recovery.verdict == Verdict::Recover, "recover");
    check(!result.recovery.live_authority, "proposal only");
    check(!result.sensor_authority, "no sensor authority");
}

void testReplanBeyondBoundStop() {
    nav_obstacle_live::ProposalTickInput input{};
    input.eval_gait = false;
    input.eval_recovery = false;
    input.replan.goal = {1.0, 0.0};
    input.replan.proposed_alternate = {1.0, 0.35};
    input.replan.obstacle_ahead = true;
    input.replan.path_clear = false;
    input.replan.stop_available = true;

    const auto result = nav_obstacle_live::evaluateProposalTick(input);
    check(result.replan_emitted, "replan emitted");
    check(result.replan.verdict == Verdict::StopFallback, "stop fallback");
    check(result.replan.reason == Reason::ReplanExceedsBound, "bound");
    check(!result.live_authority, "no live authority");
}

void testNavigationManagerLiveObstacleMonitor() {
    control_config::NavBridgeConfig bridge{};
    bridge.obstacle_recovery_live = true;
    NavigationManager nav(LocalMapConfig{}, LocalPlannerConfig{}, bridge);
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    walk.cmd_vx_mps = LinearRateMps{0.08};
    nav.startNavigateToPose(walk, NavPose2d{0.40, 0.0, 0.0});
    check(nav.monitor().obstacle_recovery_live, "monitor shows obstacle live");

    RobotState est{};
    fillState(est, NavPose2d{0.0, 0.0, 0.0}, TimePointUs{1'000'000}, 1);
    (void)nav.mergeIntent(walk, est, TimePointUs{1'020'000});
    check(nav.monitor().obstacle_recovery_live, "still live");
    check(nav.monitor().obstacle_proposal_emitted, "proposal emitted");
    check(!nav.monitor().obstacle_sensor_authority, "no sensor authority");
    check(!nav.monitor().obstacle_live_authority, "no live authority");
    check(nav.monitor().obstacle_release_authority_measured_owner, "owner retains");
    check(std::string_view{nav.monitor().obstacle_gait_verdict} != "", "gait verdict");
}

void testNavigationManagerDefaultOff() {
    NavigationManager nav(LocalMapConfig{}, LocalPlannerConfig{});
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    nav.startNavigateToPose(walk, NavPose2d{0.40, 0.0, 0.0});
    check(!nav.monitor().obstacle_recovery_live, "obstacle live defaults off");
}

}  // namespace

int main() {
    unsetenv("HEXAPOD_NAV_OBSTACLE_LIVE");
    testDefaultsOff();
    testGaitTransitionProposalNoAuthority();
    testRecoveryProposalBounded();
    testReplanBeyondBoundStop();
    testNavigationManagerLiveObstacleMonitor();
    testNavigationManagerDefaultOff();
    std::cout << "ok\n";
    return EXIT_SUCCESS;
}
