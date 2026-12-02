#pragma once

#include <cstdint>
#include <string_view>

/** Roadmap §2 disturbance-matrix depth (observation / host fixtures).
 *
 * Separately attributable disturbance axes: friction, contact order, missing
 * contact samples, delayed observations, clock/link interruptions (plus the
 * existing timing / support neighbors catalogued elsewhere). Development and
 * withheld cases stay distinct. Defaults off. Physical deferred.
 */
namespace disturbance_matrix {

enum class SetKind {
    Development,  // may be exercised and scored in host fixtures
    Withheld,     // catalogued but not scored / not run as a green gate
};

enum class Axis {
    InitialPhase,
    Heading,
    Height,
    TouchdownTiming,
    Friction,
    ContactOrder,
    MissingContactSamples,
    DelayedObservation,
    ClockInterruption,
    LinkInterruption,
    SolverHold,
};

enum class FixtureId {
    // Development — new attributable rows
    FrictionLowDevelopment,
    FrictionHighDevelopment,
    ContactOrderSwapDevelopment,
    MissingContactSamplesDevelopment,
    DelayedObservationDevelopment,
    ClockInterruptionDevelopment,
    LinkInterruptionDevelopment,
    SolverHoldDevelopment,
    // Development — timing/support attribution (catalogue peers)
    TouchdownTimingEarlyDevelopment,
    HeightPerturbDevelopment,
    // Withheld — catalogued, not scored as development gates
    FrictionExtremeWithheld,
    ContactOrderChaosWithheld,
    MissingSamplesBurstWithheld,
    DelayedObservationLongWithheld,
    ClockSkewCompoundWithheld,
    LinkInterruptDuringExchangeWithheld,
};

enum class Verdict {
    AttributablePass,
    AttributableFlag,
    RefuseConfounded,
    Withheld,
};

enum class Reason {
    None,
    FrictionAttributed,
    ContactOrderAttributed,
    MissingSamplesAttributed,
    DelayedObservationAttributed,
    ClockInterruptAttributed,
    LinkInterruptAttributed,
    SolverHoldAttributed,
    TouchdownTimingAttributed,
    HeightPerturbAttributed,
    ConfoundedMultiAxis,
    WithheldNotScored,
};

struct Scenario {
    Axis axis{Axis::Friction};
    SetKind set{SetKind::Development};
    /** Isolated axis perturbation magnitude (axis-specific units). */
    double magnitude{0.0};
    /** True when a second axis is also disturbed (must refuse as confounded). */
    bool second_axis_active{false};
    Axis second_axis{Axis::Friction};
    /** Observation age / delay (us) for delayed / missing / clock rows. */
    std::uint64_t delay_us{0};
    bool contact_sample_present{true};
    bool link_alive{true};
    bool clock_monotonic{true};
    bool solver_held{false};
    std::uint32_t contact_order_hash{0};
    double friction_mu{0.6};
};

struct Decision {
    Verdict verdict{Verdict::RefuseConfounded};
    Reason reason{Reason::None};
    Axis attributed_axis{Axis::Friction};
    SetKind set{SetKind::Development};
    bool defaults_promoted{false};
    bool physical{false};
    bool sensor_authority{false};
    const char* detail{""};
};

struct Fixture {
    FixtureId id{FixtureId::FrictionLowDevelopment};
    const char* label{nullptr};
    Scenario scenario{};
    Verdict expected_verdict{Verdict::AttributablePass};
    Reason expected_reason{Reason::None};
};

[[nodiscard]] Decision evaluate(const Scenario& scenario);
[[nodiscard]] Fixture makeFixture(FixtureId id);

[[nodiscard]] const char* axisName(Axis a);
[[nodiscard]] const char* setKindName(SetKind s);
[[nodiscard]] const char* verdictName(Verdict v);
[[nodiscard]] const char* reasonName(Reason r);
[[nodiscard]] const char* fixtureName(FixtureId id);

}  // namespace disturbance_matrix
