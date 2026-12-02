#pragma once

#include "local_map.hpp"
#include "local_planner.hpp"
#include "control_config.hpp"
#include "nav_locomotion_bridge.hpp"
#include "nav_executable_live_adapter.hpp"
#include "nav_terrain_live_adapter.hpp"
#include "nav_obstacle_live_adapter.hpp"

#include <cstdint>
#include <memory>
#include <optional>
#include <mutex>
#include <vector>

enum class NavigationLifecycleState {
    Idle,
    Running,
    Paused,
    Blocked,
    MapUnavailable,
    Completed,
    Failed,
    Cancelled,
};

struct NavigationMonitorSnapshot {
    NavigationLifecycleState lifecycle{NavigationLifecycleState::Idle};
    LocalPlanStatus planner_status{LocalPlanStatus::Blocked};
    PlannerBlockReason block_reason{PlannerBlockReason::None};
    bool active{false};
    bool paused{false};
    bool map_fresh{false};
    std::size_t replan_count{0};
    std::size_t active_segment_waypoint_count{0};
    double active_segment_length_m{0.0};
    double nearest_obstacle_distance_m{-1.0};
    double blocked_elapsed_s{0.0};
    TimePointUs last_plan_timestamp{};
    NavLocomotionBridge::MonitorSnapshot bridge{};
    bool has_goal{false};
    NavPose2d goal{};
    std::vector<NavPose2d> active_segment{};
    /** True when this tick used the opt-in §6 executable footholds adapter. */
    bool executable_footholds_live{false};
    const char* executable_outcome{""};
    const char* executable_stop_reason{""};
    /** Active waypoint index when live `nav.waypoints` path is engaged. */
    std::size_t executable_waypoint_index{0};
    /** Opt-in §6.2–§6.3 live terrain foothold proposal monitor (default off). */
    bool terrain_foothold_live{false};
    bool terrain_proposal_emitted{false};
    const char* terrain_admission_verdict{""};
    const char* terrain_admission_reason{""};
    std::uint64_t terrain_proposal_id{0};
    bool terrain_sensor_authority{false};
    bool terrain_release_authority_measured_owner{true};
    /** Opt-in §6.4 live gait / replan / recovery proposal monitor (default off). */
    bool obstacle_recovery_live{false};
    bool obstacle_proposal_emitted{false};
    const char* obstacle_gait_verdict{""};
    const char* obstacle_gait_reason{""};
    const char* obstacle_gait_selected{""};
    const char* obstacle_replan_verdict{""};
    const char* obstacle_replan_reason{""};
    const char* obstacle_recovery_verdict{""};
    const char* obstacle_recovery_reason{""};
    bool obstacle_sensor_authority{false};
    bool obstacle_release_authority_measured_owner{true};
    bool obstacle_live_authority{false};
};

class NavigationManager {
public:
    NavigationManager(LocalMapConfig local_map_config = {},
                      LocalPlannerConfig local_planner_config = {},
                      control_config::NavBridgeConfig nav_bridge_config = {},
                      std::unique_ptr<ILocalPlanner> planner = std::make_unique<AStarLocalPlanner>());

    void addObservationSource(std::shared_ptr<ILocalMapObservationSource> source);
    void clearObservationSources();

    void startNavigateToPose(MotionIntent walk_base,
                             NavPose2d goal_pose,
                             FollowWaypoints::Params follow_params = {});
    void startRawFollowWaypoints(MotionIntent walk_base,
                                 std::vector<NavPose2d> waypoints,
                                 FollowWaypoints::Params follow_params = {});

    void pause();
    void resume();
    void cancel();
    void deactivate();
    void reset();
    void refreshTerrainSnapshot(const RobotState& est, TimePointUs now);

    [[nodiscard]] bool active() const;
    [[nodiscard]] bool paused() const;
    [[nodiscard]] NavigationMonitorSnapshot monitor() const;
    [[nodiscard]] LocalMapSnapshot latestMapSnapshot(TimePointUs now) const;
    /** Latest terrain snapshot suitable for physics correction; null if stale or no terrain layers. */
    [[nodiscard]] const LocalMapSnapshot* footTerrainSnapshot(TimePointUs now) const;

    MotionIntent mergeIntent(const MotionIntent& fallback, const RobotState& est, TimePointUs now);

private:
    [[nodiscard]] MotionIntent makeStopIntent() const;
    [[nodiscard]] std::vector<LocalMapObservation> collectObservations(const NavPose2d& pose,
                                                                       const RobotState& est,
                                                                       TimePointUs now) const;
    [[nodiscard]] bool activeSegmentBlocked(const LocalMapSnapshot& snapshot,
                                            const NavPose2d& current_pose) const;
    [[nodiscard]] bool terminalGoalReached(const NavPose2d& pose) const;
    void planOrBlock(const NavPose2d& pose, const LocalMapSnapshot& snapshot, TimePointUs now);
    void startBridgeFromPlan(const LocalPlanResult& plan, const NavPose2d& current_pose);
    void refreshMonitorFromBridge();
    [[nodiscard]] bool shouldRefreshTerrainSnapshot(const RobotState& est, TimePointUs now) const;
    LocalMapSnapshot refreshTerrainSnapshotLocked(const NavPose2d& pose, const RobotState& est, TimePointUs now);
    void maybeEvaluateTerrainProposalLocked(const NavPose2d& pose,
                                            const LocalMapSnapshot& snapshot,
                                            TimePointUs now);
    void maybeEvaluateObstacleProposalLocked(const NavPose2d& pose,
                                             const LocalMapSnapshot& snapshot,
                                             TimePointUs now);
    [[nodiscard]] std::optional<nav_terrain::ObservationSet> observationFromSnapshotLocked(
        const NavPose2d& pose, const LocalMapSnapshot& snapshot, TimePointUs now) const;

    LocalMapBuilder local_map_builder_{};
    LocalPlannerConfig planner_config_{};
    control_config::NavBridgeConfig nav_bridge_config_{};
    std::unique_ptr<ILocalPlanner> planner_{};
    std::vector<std::shared_ptr<ILocalMapObservationSource>> observation_sources_{};

    MotionIntent walk_base_{};
    FollowWaypoints::Params follow_params_{};
    NavPose2d goal_pose_{};
    std::vector<NavPose2d> raw_waypoints_{};
    std::vector<NavPose2d> active_segment_{};
    NavLocomotionBridge bridge_{};
    NavigationMonitorSnapshot monitor_{};
    mutable std::mutex mutex_{};

    bool map_aware_mode_{false};
    TimePointUs last_merge_timestamp_{};
    TimePointUs blocked_since_{};
    TimePointUs last_terrain_refresh_timestamp_{};
    uint64_t last_terrain_refresh_sample_id_{0};
    LocalMapSnapshot cached_map_snapshot_{};

    std::uint64_t executable_request_id_{0};
    std::size_t executable_waypoint_index_{0};
    std::optional<nav_executable::Request> executable_active_request_{};
    std::uint64_t terrain_proposal_id_{0};
    double terrain_candidate_x_m_{0.12};
    double terrain_candidate_y_m_{0.0};
    double terrain_nominal_stance_z_m_{0.0};
    std::uint32_t obstacle_recovery_steps_used_{0};
    std::uint32_t obstacle_gait_stable_ticks_{0};
    double obstacle_last_speed_mps_{0.0};
};
