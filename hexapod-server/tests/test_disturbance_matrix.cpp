#include "disturbance_matrix.hpp"

#include <cstdlib>
#include <iostream>
#include <string>

namespace {

int failures = 0;

void check(bool cond, const char* msg) {
    if (!cond) {
        std::cerr << "FAIL: " << msg << '\n';
        ++failures;
    }
}

void expectFixture(disturbance_matrix::FixtureId id) {
    using namespace disturbance_matrix;
    const Fixture f = makeFixture(id);
    const Decision d = evaluate(f.scenario);
    check(d.verdict == f.expected_verdict, f.label);
    check(d.reason == f.expected_reason, f.label);
    check(!d.defaults_promoted, "defaults stay off");
    check(!d.physical, "physical deferred");
    check(!d.sensor_authority, "no sensor authority");
    check(d.set == f.scenario.set, "set kind echoed");
}

}  // namespace

int main() {
    using namespace disturbance_matrix;

    // Development screens — separately attributable.
    expectFixture(FixtureId::FrictionLowDevelopment);
    expectFixture(FixtureId::FrictionHighDevelopment);
    expectFixture(FixtureId::ContactOrderSwapDevelopment);
    expectFixture(FixtureId::MissingContactSamplesDevelopment);
    expectFixture(FixtureId::DelayedObservationDevelopment);
    expectFixture(FixtureId::ClockInterruptionDevelopment);
    expectFixture(FixtureId::LinkInterruptionDevelopment);
    expectFixture(FixtureId::SolverHoldDevelopment);
    expectFixture(FixtureId::TouchdownTimingEarlyDevelopment);
    expectFixture(FixtureId::HeightPerturbDevelopment);

    // Withheld set — catalogued, not scored as development gates.
    expectFixture(FixtureId::FrictionExtremeWithheld);
    expectFixture(FixtureId::ContactOrderChaosWithheld);
    expectFixture(FixtureId::MissingSamplesBurstWithheld);
    expectFixture(FixtureId::DelayedObservationLongWithheld);
    expectFixture(FixtureId::ClockSkewCompoundWithheld);
    expectFixture(FixtureId::LinkInterruptDuringExchangeWithheld);

    // Confounded multi-axis development case refuses attribution.
    {
        Scenario s;
        s.set = SetKind::Development;
        s.axis = Axis::Friction;
        s.friction_mu = 0.3;
        s.second_axis_active = true;
        s.second_axis = Axis::LinkInterruption;
        const Decision d = evaluate(s);
        check(d.verdict == Verdict::RefuseConfounded, "confounded multi-axis");
        check(d.reason == Reason::ConfoundedMultiAxis, "confounded reason");
    }

    // Missing-sample axis without the missing observation flags.
    {
        Scenario s;
        s.set = SetKind::Development;
        s.axis = Axis::MissingContactSamples;
        s.contact_sample_present = true;
        const Decision d = evaluate(s);
        check(d.verdict == Verdict::AttributableFlag, "missing sample expected");
        check(d.reason == Reason::MissingSamplesAttributed, "missing sample reason");
    }

    // Withheld never becomes attributable_pass even when axis looks clean.
    {
        Scenario s;
        s.set = SetKind::Withheld;
        s.axis = Axis::Friction;
        s.friction_mu = 0.6;
        const Decision d = evaluate(s);
        check(d.verdict == Verdict::Withheld, "withheld overrides pass");
        check(d.reason == Reason::WithheldNotScored, "withheld reason");
    }

    check(std::string(axisName(Axis::Friction)) == "friction", "axisName friction");
    check(std::string(setKindName(SetKind::Withheld)) == "withheld", "setKindName");
    check(std::string(verdictName(Verdict::Withheld)) == "withheld", "verdictName");
    check(std::string(fixtureName(FixtureId::FrictionLowDevelopment)) ==
              "FrictionLowDevelopment",
          "fixtureName");

    if (failures != 0) {
        std::cerr << failures << " failure(s)\n";
        return EXIT_FAILURE;
    }
    std::cout << "test_disturbance_matrix: ok\n";
    return EXIT_SUCCESS;
}
