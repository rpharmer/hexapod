#pragma once

#include "nav_command.hpp"
#include "nav_executable_motion.hpp"
#include "types.hpp"

#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

/** Opt-in live adapter: wire `nav_executable::evaluate` / `evaluateLifecycle`
 * into NavigationManager for `nav.goto` and `nav.waypoints` (roadmap §6 live path).
 *
 * Default off. Enable with `HEXAPOD_NAV_EXECUTABLE_LIVE=1` and/or
 * `nav_bridge.executable_footholds_live` / Tuning.NavExecutableFootholdsLive.
 *
 * Perception / planner may influence stop (plan_blocked); the measured owner
 * retains release authority. `sensor_authority` is always false.
 */
namespace nav_executable_live {

/** Env gate only (`HEXAPOD_NAV_EXECUTABLE_LIVE=1`). Cached for process life. */
[[nodiscard]] bool envLiveEnabled();

/** True when config flag or env gate is on. Defaults remain off. */
[[nodiscard]] bool liveEnabled(bool config_flag);

struct TickInput {
    MotionIntent walk_base{};
    NavPose2d pose{};
    NavPose2d goal{};
    GaitType requested_gait{GaitType::TRIPOD};
    bool cancel{false};
    bool plan_blocked{false};
    bool require_final_yaw{true};
    std::uint64_t request_id{1};
    /** Prior in-flight request for goal-replacement lifecycle. */
    std::optional<nav_executable::Request> active_request{};
    nav_executable::QualifiedEnvelope envelope{nav_executable::tripodLevelFloorSeedEnvelope()};
};

struct TickResult {
    MotionIntent intent{};
    nav_executable::LifecycleDecision lifecycle{};
    nav_executable::Request request_used{};
    nav_executable::ApproachMode selected_mode{nav_executable::ApproachMode::Straight};
    bool stop_navigation{false};
    bool sensor_authority{false};
    bool release_authority_measured_owner{true};
    bool defaults_promoted{false};
    bool live_applied{true};
    const char* detail{""};
};

/** Select straight / turn-and-walk / short lateral from body-frame range. */
[[nodiscard]] nav_executable::ApproachMode selectApproachMode(
    const NavPose2d& pose, const NavPose2d& goal,
    const nav_executable::QualifiedEnvelope& envelope);

/** Build a §6.1 request for the current pose/goal. */
[[nodiscard]] nav_executable::Request makeRequest(const TickInput& input,
                                                  nav_executable::ApproachMode mode);

/** Evaluate one live tick and map Progress/Adjust/Stop onto a MotionIntent. */
[[nodiscard]] TickResult evaluateTick(const TickInput& input);

[[nodiscard]] const char* stopReasonName(nav_executable::StopReason reason);
[[nodiscard]] NavCommand bodyMotionToNavCommand(const nav_executable::BodyMotionCommand& cmd);

/** Waypoint-route tick: drive toward `waypoints[index]`, advancing on GoalReached.
 * Intermediate waypoints skip final-yaw settle; the last waypoint settles yaw.
 * Same authority invariants as `evaluateTick`.
 */
struct WaypointTickInput {
    MotionIntent walk_base{};
    NavPose2d pose{};
    const std::vector<NavPose2d>* waypoints{nullptr};
    std::size_t index{0};
    GaitType requested_gait{GaitType::TRIPOD};
    bool cancel{false};
    bool plan_blocked{false};
    std::uint64_t request_id{1};
    std::optional<nav_executable::Request> active_request{};
    nav_executable::QualifiedEnvelope envelope{nav_executable::tripodLevelFloorSeedEnvelope()};
};

struct WaypointTickResult {
    TickResult tick{};
    std::size_t waypoint_index{0};
    std::uint64_t request_id{1};
    bool advanced{false};
    bool route_complete{false};
    bool empty_route{false};
};

[[nodiscard]] WaypointTickResult evaluateWaypointRouteTick(const WaypointTickInput& input);

[[nodiscard]] bool isGoalArrivalStop(nav_executable::StopReason reason);

}  // namespace nav_executable_live
