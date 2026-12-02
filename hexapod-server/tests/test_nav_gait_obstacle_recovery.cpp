#include "nav_gait_obstacle_recovery.hpp"

#include <cstdlib>
#include <iostream>
#include <string_view>

namespace {

using nav_recovery::Capability;
using nav_recovery::FixtureId;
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

void checkFixture(FixtureId id) {
    const auto fixture = nav_recovery::makeFixture(id);
    check(fixture.label != nullptr && *fixture.label != '\0', "fixture label");

    switch (fixture.capability) {
        case Capability::GaitChoice: {
            const auto d =
                nav_recovery::evaluateGaitChoice(fixture.gait, fixture.hysteresis);
            check(d.verdict == fixture.expected_verdict, fixture.label);
            check(d.reason == fixture.expected_reason, fixture.label);
            check(d.selected == fixture.expected_gait, fixture.label);
            check(d.live_authority == false, "no live authority");
            check(d.defaults_promoted == false, "defaults off");
            break;
        }
        case Capability::EndpointReplan: {
            const auto d =
                nav_recovery::evaluateEndpointReplan(fixture.replan, fixture.limits);
            check(d.verdict == fixture.expected_verdict, fixture.label);
            check(d.reason == fixture.expected_reason, fixture.label);
            check(d.live_authority == false, "no live authority");
            check(d.defaults_promoted == false, "defaults off");
            break;
        }
        case Capability::ObstacleRecovery: {
            const auto d = nav_recovery::evaluateObstacleRecovery(
                fixture.recovery, fixture.limits);
            check(d.verdict == fixture.expected_verdict, fixture.label);
            check(d.reason == fixture.expected_reason, fixture.label);
            check(d.live_authority == false, "no live authority");
            check(d.defaults_promoted == false, "defaults off");
            break;
        }
    }
}

void testAllFixtures() {
    for (const auto id : {
             FixtureId::HoldTripodInHysteresisBand,
             FixtureId::EnterTripodFromWave,
             FixtureId::ExitTripodToWave,
             FixtureId::RefuseRippleAutomatic,
             FixtureId::ChatterBlockedHold,
             FixtureId::UnsafeSupportBoundaryHold,
             FixtureId::DirectTravelNoObstacleHold,
             FixtureId::ReplanLateralOffsetProgress,
             FixtureId::ReplanBeyondBoundStop,
             FixtureId::OccupancyBlockedNoAlternateStop,
             FixtureId::RecoveryLateralProgress,
             FixtureId::RecoveryClearExitProgress,
             FixtureId::RecoveryBoundExhaustedStop,
             FixtureId::ObstacleNegotiateThenStopFallback,
         }) {
        checkFixture(id);
    }
}

void testHysteresisData() {
    const auto table = nav_recovery::observationHysteresis();
    check(table.enter_tripod_mps > table.exit_tripod_mps, "hysteresis gap");
    check(table.ripple_auto_allowed == false, "ripple not auto");
    check(table.defaults_promoted == false, "defaults off");
    check(table.min_stable_ticks >= 1u, "dwell ticks");
}

void testEnterExitConditions() {
    auto table = nav_recovery::observationHysteresis();
    nav_recovery::GaitChoiceInput in;
    in.current = GaitLabel::Wave;
    in.commanded_speed_mps = table.enter_tripod_mps;
    in.stable_ticks_at_speed = table.min_stable_ticks;
    in.support_boundary_safe = true;
    auto d = nav_recovery::evaluateGaitChoice(in, table);
    check(d.verdict == Verdict::Transition, "enter at threshold");
    check(d.selected == GaitLabel::Tripod, "to tripod");

    in.current = GaitLabel::Tripod;
    in.commanded_speed_mps = table.exit_tripod_mps;
    d = nav_recovery::evaluateGaitChoice(in, table);
    check(d.verdict == Verdict::Transition, "exit at threshold");
    check(d.selected == GaitLabel::Wave, "to wave");
}

void testNames() {
    check(std::string_view{nav_recovery::verdictName(Verdict::Replan)} == "replan",
          "replan name");
    check(std::string_view{nav_recovery::reasonName(Reason::InHysteresisBand)} ==
              "in_hysteresis_band",
          "hysteresis name");
    check(std::string_view{nav_recovery::capabilityName(Capability::GaitChoice)} ==
              "gait_choice",
          "capability name");
    check(std::string_view{nav_recovery::gaitLabelName(GaitLabel::Ripple)} == "RIPPLE",
          "ripple name");
    check(nav_recovery::toGaitType(GaitLabel::Tripod) == GaitType::TRIPOD, "gait map");
}

}  // namespace

int main() {
    testAllFixtures();
    testHysteresisData();
    testEnterExitConditions();
    testNames();
    std::cout << "ok\n";
    return EXIT_SUCCESS;
}
