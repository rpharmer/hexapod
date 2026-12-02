#pragma once

#include "kinematics/types.hpp"

#include <cmath>
#include <cstdint>
#include <optional>
#include <string_view>

/** Pure navigation → executable body-motion interface (roadmap §6.1).
 *
 * Navigation requests body motion inside the current qualified envelope and
 * receives executable progress, a feasible adjustment, or a stop reason.
 * Pure evaluator used by host fixtures and by the opt-in live adapter
 * (`nav_executable_live`, default off). Does not change production defaults.
 * Sensor / ToF authority stays deferred.
 *
 * Modes: straight approach (hold heading; body ±X), turn-and-walk for longer
 * goals (spot-turn to path bearing, then walk forward; optional final yaw
 * settle), and short lateral correction (hold heading; body ±Y within the
 * TRIPOD strafe seed).
 *
 * Lifecycle (pure): cancel, goal replacement, blocked plan, overshoot, and
 * final settling via evaluateLifecycle. Live NavigationManager wiring is
 * opt-in only (see NAVIGATION_EXECUTABLE_LIVE_ADAPTER.md).
 */
namespace nav_executable {

constexpr double kDefaultGoalToleranceM = 0.05;
constexpr double kDefaultCrossTrackToleranceM = 0.02;
constexpr double kDefaultYawToleranceRad = 0.05;
constexpr double kDefaultNominalForwardMps = 0.08;
constexpr double kDefaultNominalYawRadps = 0.30;
constexpr double kDefaultNominalStrafeMps = 0.05;
constexpr double kDefaultLongGoalMinRangeM = 0.25;
constexpr double kDefaultMaxLateralCorrectionM = 0.15;
constexpr double kEpsM = 1e-9;
constexpr double kEpsRad = 1e-9;
constexpr double kPi = 3.14159265358979323846;

enum class ApproachMode { Straight, TurnAndWalk, LateralCorrection };

enum class ApproachPhase { None, Turning, Walking, SettlingYaw, Strafing };

enum class FixtureId {
    StraightApproachProgress,
    SpeedClampAdjust,
    GoalReachedStop,
    CancelStop,
    ReverseApproachProgress,
    OffAxisRejectStop,
    OvershootStop,
    TurnAndWalkTurnPhaseProgress,
    TurnAndWalkWalkPhaseProgress,
    TurnAndWalkYawClampAdjust,
    TurnAndWalkFinalYawSettle,
    TurnAndWalkGoalReachedStop,
    TurnAndWalkYawUnavailableStop,
    LateralLeftProgress,
    LateralRightProgress,
    LateralSpeedClampAdjust,
    LateralGoalReachedStop,
    LateralRangeTooLongStop,
    LateralAlongTrackRejectStop,
    LateralStrafeUnavailableStop,
    // §6.1 lifecycle exercises
    LifecycleCancelTurnAndWalk,
    LifecycleCancelLateral,
    LifecycleGoalReplacement,
    LifecycleBlockedPlan,
    LifecycleOvershootStraight,
    LifecycleFinalSettlingComplete,
};

enum class OutcomeKind { Progress, Adjust, Stop };

enum class StopReason {
    None,
    Cancelled,
    GoalReached,
    GaitNotInEnvelope,
    OffAxisGoal,
    Overshoot,
    ZeroDisplacementGoal,
    EnvelopeUnavailable,
    YawNotInEnvelope,
    LateralOutOfScope,
    StrafeNotInEnvelope,
    GoalReplaced,
    PlanBlocked,
};

enum class AdjustReason {
    None,
    SpeedClampedToEnvelope,
    ProjectedOntoApproachAxis,
    YawRateClampedToEnvelope,
};

struct Pose2d {
    double x_m{0.0};
    double y_m{0.0};
    double yaw_rad{0.0};
};

/** Qualified level-floor envelope seed (from §3 observation stub; not a release). */
struct QualifiedEnvelope {
    GaitType gait{GaitType::TRIPOD};
    double max_forward_mps{0.20};
    double max_reverse_mps{0.20};
    double max_strafe_mps{0.05};
    double max_yaw_radps{0.45};
    double nominal_forward_mps{kDefaultNominalForwardMps};
    double nominal_yaw_radps{kDefaultNominalYawRadps};
    double nominal_strafe_mps{kDefaultNominalStrafeMps};
    double goal_tolerance_m{kDefaultGoalToleranceM};
    double cross_track_tolerance_m{kDefaultCrossTrackToleranceM};
    double yaw_tolerance_rad{kDefaultYawToleranceRad};
    /** Turn-and-walk is intended at/above this planar range (documentation hint). */
    double long_goal_min_range_m{kDefaultLongGoalMinRangeM};
    /** Short lateral correction must stay within this body-|Y| range. */
    double max_lateral_correction_m{kDefaultMaxLateralCorrectionM};
    bool available{true};
};

struct Request {
    Pose2d pose{};
    Pose2d goal{};
    GaitType requested_gait{GaitType::TRIPOD};
    ApproachMode mode{ApproachMode::Straight};
    /** 0 → use envelope nominal forward/reverse/strafe speed for the active mode. */
    double requested_speed_mps{0.0};
    /** 0 → use envelope nominal yaw rate (turn-and-walk turn / settle phases). */
    double requested_yaw_rate_radps{0.0};
    bool cancel{false};
    /** Straight / lateral policy: hold heading; do not command yaw. Ignored for TurnAndWalk. */
    bool hold_heading{true};
    /** After XY arrival, settle to goal.yaw (turn-and-walk only). */
    bool require_final_yaw{false};
    std::uint64_t request_id{0};
};

struct BodyMotionCommand {
    double vx_body_mps{0.0};
    double vy_body_mps{0.0};
    double yaw_rate_radps{0.0};
    GaitType gait{GaitType::TRIPOD};
};

struct Decision {
    OutcomeKind kind{OutcomeKind::Stop};
    StopReason stop{StopReason::None};
    AdjustReason adjust{AdjustReason::None};
    ApproachPhase phase{ApproachPhase::None};
    ApproachMode mode{ApproachMode::Straight};
    std::optional<BodyMotionCommand> command{};
    double progress_along_approach_m{0.0};
    double remaining_along_approach_m{0.0};
    double cross_track_m{0.0};
    double path_bearing_rad{0.0};
    double heading_error_rad{0.0};
    double commanded_speed_mps{0.0};
    double commanded_yaw_rate_radps{0.0};
    std::uint64_t request_id{0};
    const char* detail{""};
};

/** Optional previous active request + blocked-plan flag for lifecycle fixtures. */
struct LifecycleInput {
    Request request{};
    /** When true, refuse motion with PlanBlocked (planner/map block). */
    bool plan_blocked{false};
    /** Prior in-flight request; differing request_id → GoalReplaced then re-evaluate. */
    std::optional<Request> active_request{};
};

struct LifecycleDecision {
    /** Present when active_request was superseded by a new request_id. */
    std::optional<Decision> superseded{};
    Decision current{};
};

struct Fixture {
    FixtureId id{};
    const char* label{""};
    QualifiedEnvelope envelope{};
    Request request{};
    LifecycleInput lifecycle{};
    bool use_lifecycle{false};
    OutcomeKind expected_kind{OutcomeKind::Stop};
    StopReason expected_stop{StopReason::None};
    AdjustReason expected_adjust{AdjustReason::None};
    ApproachPhase expected_phase{ApproachPhase::None};
    bool expect_superseded{false};
    StopReason expected_superseded_stop{StopReason::None};
};

[[nodiscard]] QualifiedEnvelope tripodLevelFloorSeedEnvelope();
[[nodiscard]] Decision evaluate(const QualifiedEnvelope& envelope, const Request& request);
[[nodiscard]] Decision evaluateStraightApproach(const QualifiedEnvelope& envelope,
                                                const Request& request);
[[nodiscard]] Decision evaluateTurnAndWalk(const QualifiedEnvelope& envelope,
                                           const Request& request);
[[nodiscard]] Decision evaluateLateralCorrection(const QualifiedEnvelope& envelope,
                                                 const Request& request);
[[nodiscard]] LifecycleDecision evaluateLifecycle(const QualifiedEnvelope& envelope,
                                                  const LifecycleInput& input);
[[nodiscard]] Fixture makeFixture(FixtureId id);
[[nodiscard]] const char* outcomeKindName(OutcomeKind kind);
[[nodiscard]] const char* stopReasonName(StopReason reason);
[[nodiscard]] const char* adjustReasonName(AdjustReason reason);
[[nodiscard]] const char* approachModeName(ApproachMode mode);
[[nodiscard]] const char* approachPhaseName(ApproachPhase phase);

}  // namespace nav_executable
