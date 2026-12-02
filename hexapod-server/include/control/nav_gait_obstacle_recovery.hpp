#pragma once

#include "kinematics/types.hpp"

#include <cstdint>
#include <string_view>

/** Pure gait choice / endpoint replan / bounded obstacle recovery (§6.4).
 *
 * Host-fixture only. Defaults stay off. No live NavigationManager wiring and
 * no sensor authority. Hysteresis and entry/exit conditions are data tables
 * seeded from §3 envelope observations — not promoted runtime defaults.
 *
 * Benchmarks covered as fixtures: direct travel, sideways correction,
 * obstacle negotiation, and stop fallback under the same occupancy / stop
 * rules as §6.1–§6.3.
 */
namespace nav_recovery {

/** Observation hysteresis between WAVE (slow / rollback) and TRIPOD (cruise).
 * RIPPLE is never an automatic transition target (slow_seed_only).
 *
 * Speed band [exit_tripod_mps, enter_tripod_mps] holds the current gait to
 * avoid mode chatter. Handback / transition requires a safe support boundary.
 */
struct GaitHysteresisTable {
    double enter_tripod_mps{0.08};
    double exit_tripod_mps{0.05};
    std::uint32_t min_stable_ticks{3};
    bool ripple_auto_allowed{false};
    bool defaults_promoted{false};
};

/** Bounds for endpoint replanning and obstacle recovery. */
struct RecoveryLimits {
    double max_endpoint_shift_m{0.20};
    double max_recovery_offset_m{0.15};
    std::uint32_t max_recovery_steps{4};
    double goal_tolerance_m{0.05};
    bool defaults_promoted{false};
};

enum class FixtureId {
    // Autonomous gait choice
    HoldTripodInHysteresisBand,
    EnterTripodFromWave,
    ExitTripodToWave,
    RefuseRippleAutomatic,
    ChatterBlockedHold,
    UnsafeSupportBoundaryHold,
    // Endpoint replanning
    DirectTravelNoObstacleHold,
    ReplanLateralOffsetProgress,
    ReplanBeyondBoundStop,
    OccupancyBlockedNoAlternateStop,
    // Bounded obstacle recovery
    RecoveryLateralProgress,
    RecoveryClearExitProgress,
    RecoveryBoundExhaustedStop,
    ObstacleNegotiateThenStopFallback,
};

enum class Capability {
    GaitChoice,
    EndpointReplan,
    ObstacleRecovery,
};

enum class Verdict {
    Hold,
    Transition,
    Replan,
    Recover,
    StopFallback,
    Refuse,
};

enum class Reason {
    None,
    SpeedAboveEnter,
    SpeedBelowExit,
    InHysteresisBand,
    RippleNotAutomatic,
    ChatterAvoidance,
    SupportBoundaryUnsafe,
    PathClear,
    LateralAlternateAvailable,
    ReplanExceedsBound,
    NoAlternateEndpoint,
    RecoveryOffsetAvailable,
    RecoveryClear,
    RecoveryBoundExhausted,
    StopAvailableFallback,
};

enum class GaitLabel {
    Tripod,
    Wave,
    Ripple,
};

struct GaitChoiceInput {
    GaitLabel current{GaitLabel::Wave};
    double commanded_speed_mps{0.0};
    std::uint32_t stable_ticks_at_speed{0};
    bool support_boundary_safe{true};
    bool request_ripple{false};
    bool request_rollback_wave{false};
};

struct GaitChoiceDecision {
    Verdict verdict{Verdict::Hold};
    Reason reason{Reason::None};
    GaitLabel selected{GaitLabel::Wave};
    GaitLabel previous{GaitLabel::Wave};
    bool hysteresis_applied{false};
    bool defaults_promoted{false};
    bool live_authority{false};
};

struct EndpointPose {
    double x_m{0.0};
    double y_m{0.0};
};

struct EndpointReplanInput {
    EndpointPose goal{};
    EndpointPose proposed_alternate{};
    bool obstacle_ahead{false};
    bool occupancy_clear_on_alternate{true};
    bool stop_available{true};
    bool path_clear{true};
};

struct EndpointReplanDecision {
    Verdict verdict{Verdict::Hold};
    Reason reason{Reason::None};
    EndpointPose active_endpoint{};
    double shift_m{0.0};
    bool defaults_promoted{false};
    bool live_authority{false};
};

struct ObstacleRecoveryInput {
    double requested_lateral_offset_m{0.0};
    std::uint32_t recovery_steps_used{0};
    bool obstacle_present{false};
    bool path_now_clear{false};
    bool occupancy_ok{true};
    bool stop_available{true};
};

struct ObstacleRecoveryDecision {
    Verdict verdict{Verdict::Hold};
    Reason reason{Reason::None};
    double applied_offset_m{0.0};
    std::uint32_t steps_remaining{0};
    bool defaults_promoted{false};
    bool live_authority{false};
};

struct Fixture {
    FixtureId id{FixtureId::HoldTripodInHysteresisBand};
    Capability capability{Capability::GaitChoice};
    const char* label{nullptr};
    GaitHysteresisTable hysteresis{};
    RecoveryLimits limits{};
    GaitChoiceInput gait{};
    EndpointReplanInput replan{};
    ObstacleRecoveryInput recovery{};
    Verdict expected_verdict{Verdict::Hold};
    Reason expected_reason{Reason::None};
    GaitLabel expected_gait{GaitLabel::Wave};
};

[[nodiscard]] GaitHysteresisTable observationHysteresis();
[[nodiscard]] RecoveryLimits observationRecoveryLimits();

[[nodiscard]] GaitChoiceDecision evaluateGaitChoice(
    const GaitChoiceInput& input, const GaitHysteresisTable& table);
[[nodiscard]] EndpointReplanDecision evaluateEndpointReplan(
    const EndpointReplanInput& input, const RecoveryLimits& limits);
[[nodiscard]] ObstacleRecoveryDecision evaluateObstacleRecovery(
    const ObstacleRecoveryInput& input, const RecoveryLimits& limits);

[[nodiscard]] Fixture makeFixture(FixtureId id);

[[nodiscard]] const char* capabilityName(Capability c);
[[nodiscard]] const char* verdictName(Verdict v);
[[nodiscard]] const char* reasonName(Reason r);
[[nodiscard]] const char* gaitLabelName(GaitLabel g);
[[nodiscard]] const char* fixtureName(FixtureId id);

/** Map observation labels onto kinematics GaitType without promoting defaults. */
[[nodiscard]] GaitType toGaitType(GaitLabel g);

}  // namespace nav_recovery
