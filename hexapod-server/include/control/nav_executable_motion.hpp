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
 * This module is fixture / host-test only: it does not mutate NavigationManager,
 * the plant, or production defaults. Sensor / ToF authority stays deferred.
 * Live adapters remain opt-in later.
 *
 * First slice: straight approach only (hold heading; project onto body ±X).
 */
namespace nav_executable {

constexpr double kDefaultGoalToleranceM = 0.05;
constexpr double kDefaultCrossTrackToleranceM = 0.02;
constexpr double kDefaultNominalForwardMps = 0.08;
constexpr double kEpsM = 1e-9;

enum class FixtureId {
    StraightApproachProgress,
    SpeedClampAdjust,
    GoalReachedStop,
    CancelStop,
    ReverseApproachProgress,
    OffAxisRejectStop,
    OvershootStop,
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
};

enum class AdjustReason {
    None,
    SpeedClampedToEnvelope,
    ProjectedOntoApproachAxis,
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
    double goal_tolerance_m{kDefaultGoalToleranceM};
    double cross_track_tolerance_m{kDefaultCrossTrackToleranceM};
    bool available{true};
};

struct Request {
    Pose2d pose{};
    Pose2d goal{};
    GaitType requested_gait{GaitType::TRIPOD};
    /** 0 → use envelope nominal forward/reverse speed. */
    double requested_speed_mps{0.0};
    bool cancel{false};
    /** Straight-approach policy: hold heading; do not command yaw. */
    bool hold_heading{true};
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
    std::optional<BodyMotionCommand> command{};
    double progress_along_approach_m{0.0};
    double remaining_along_approach_m{0.0};
    double cross_track_m{0.0};
    double commanded_speed_mps{0.0};
    std::uint64_t request_id{0};
    const char* detail{""};
};

struct Fixture {
    FixtureId id{};
    const char* label{""};
    QualifiedEnvelope envelope{};
    Request request{};
    OutcomeKind expected_kind{OutcomeKind::Stop};
    StopReason expected_stop{StopReason::None};
    AdjustReason expected_adjust{AdjustReason::None};
};

[[nodiscard]] QualifiedEnvelope tripodLevelFloorSeedEnvelope();
[[nodiscard]] Decision evaluateStraightApproach(const QualifiedEnvelope& envelope,
                                                const Request& request);
[[nodiscard]] Fixture makeFixture(FixtureId id);
[[nodiscard]] const char* outcomeKindName(OutcomeKind kind);
[[nodiscard]] const char* stopReasonName(StopReason reason);
[[nodiscard]] const char* adjustReasonName(AdjustReason reason);

}  // namespace nav_executable
