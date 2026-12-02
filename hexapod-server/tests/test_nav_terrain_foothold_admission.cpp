#include "nav_terrain_foothold_admission.hpp"

#include <cstdlib>
#include <iostream>
#include <string_view>

namespace {

using nav_foothold_admit::FixtureId;
using nav_foothold_admit::RefuseReason;
using nav_foothold_admit::Verdict;

void check(bool condition, const char* message) {
    if (condition) {
        return;
    }
    std::cerr << "FAIL: " << message << '\n';
    std::exit(EXIT_FAILURE);
}

void testAllFixtures() {
    for (const auto id : {
             FixtureId::ModestHeightAdmit,
             FixtureId::StopFallbackAdmit,
             FixtureId::HeightTooLargeRefuse,
             FixtureId::OutOfReachRefuse,
             FixtureId::DescentClearanceRefuse,
             FixtureId::NoBackupOrStopRefuse,
             FixtureId::ContactNotFreshRefuse,
             FixtureId::MappedTouchdownDisagreeRefuse,
             FixtureId::TerrainUnknownRefuse,
             FixtureId::SensorAuthorityRequestRefuse,
         }) {
        const auto fixture = nav_foothold_admit::makeFixture(id);
        check(fixture.label != nullptr && *fixture.label != '\0', "fixture label");
        const auto decision = nav_foothold_admit::evaluate(
            fixture.proposal, fixture.evidence, fixture.limits);
        check(decision.verdict == fixture.expected_verdict, fixture.label);
        check(decision.reason == fixture.expected_reason, fixture.label);
        check(decision.sensor_authority == false, "no sensor authority");
        check(decision.release_authority_measured_owner == true, "owner retains release");
        check(decision.perception_influenced == true, "perception influenced");
        check(decision.proposal_id == fixture.proposal.proposal_id, "proposal id");
    }
}

void testAdmitKeepsOwner() {
    const auto fixture = nav_foothold_admit::makeFixture(FixtureId::ModestHeightAdmit);
    const auto decision = nav_foothold_admit::evaluate(
        fixture.proposal, fixture.evidence, fixture.limits);
    check(decision.verdict == Verdict::Admit, "admit");
    check(decision.reason == RefuseReason::None, "no refuse");
    check(decision.height_change_m < 0.030 + 1e-12, "modest height");
}

void testStopFallback() {
    const auto fixture = nav_foothold_admit::makeFixture(FixtureId::StopFallbackAdmit);
    const auto decision = nav_foothold_admit::evaluate(
        fixture.proposal, fixture.evidence, fixture.limits);
    check(decision.verdict == Verdict::StopFallback, "stop fallback");
    check(decision.release_authority_measured_owner, "owner still owns release");
}

void testMapDisagree() {
    const auto fixture =
        nav_foothold_admit::makeFixture(FixtureId::MappedTouchdownDisagreeRefuse);
    const auto decision = nav_foothold_admit::evaluate(
        fixture.proposal, fixture.evidence, fixture.limits);
    check(decision.verdict == Verdict::Refuse, "refuse");
    check(decision.reason == RefuseReason::MappedTouchdownDisagree, "disagree");
    check(decision.map_touchdown_error_m > 0.015, "error above tol");
}

void testNames() {
    check(std::string_view{nav_foothold_admit::verdictName(Verdict::Admit)} == "admit", "admit");
    check(std::string_view{nav_foothold_admit::refuseReasonName(
              RefuseReason::SensorAuthorityForbidden)} == "sensor_authority_forbidden",
          "authority name");
}

}  // namespace

int main() {
    testAllFixtures();
    testAdmitKeepsOwner();
    testStopFallback();
    testMapDisagree();
    testNames();
    std::cout << "ok\n";
    return EXIT_SUCCESS;
}
