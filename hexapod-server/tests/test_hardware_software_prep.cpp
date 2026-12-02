#include "hardware_software_prep.hpp"

#include <cstdlib>
#include <iostream>
#include <string_view>

namespace {

using hw_software_prep::FixtureId;
using hw_software_prep::Reason;
using hw_software_prep::Verdict;

void check(bool condition, const char* message) {
    if (condition) {
        return;
    }
    std::cerr << "FAIL: " << message << '\n';
    std::exit(EXIT_FAILURE);
}

void testAllFixtures() {
    for (const auto id : {
             FixtureId::FirmwareCompatMatch,
             FixtureId::FirmwareVersionMismatchRefuse,
             FixtureId::FirmwareMissingWatchdogCapsRefuse,
             FixtureId::LinkLeaseClaimHold,
             FixtureId::LinkLeaseForeignRefuse,
             FixtureId::LinkLeaseTimeoutRelease,
             FixtureId::TelemetryAlignedPass,
             FixtureId::TelemetrySkewRefuse,
             FixtureId::TelemetryStaleAgeRefuse,
             FixtureId::WatchdogArmedHold,
             FixtureId::WatchdogExpiryTerminal,
             FixtureId::WatchdogFaultBlocksRerearm,
             FixtureId::RecoveryServerLoss,
             FixtureId::RecoveryBridgeLoss,
             FixtureId::RecoveryActuationLeaseLoss,
         }) {
        const auto fixture = hw_software_prep::makeFixture(id);
        check(fixture.label != nullptr && *fixture.label != '\0', "label");
        const auto decision = hw_software_prep::evaluate(fixture);
        check(decision.verdict == fixture.expected_verdict, fixture.label);
        check(decision.reason == fixture.expected_reason, fixture.label);
        check(decision.sensor_authority == false, "no sensor authority");
        check(decision.defaults_promoted == false, "defaults off");
        check(decision.physical == false, "physical deferred");
    }
}

void testWatchdogConstants() {
    check(hw_software_prep::kTargetWatchdogTimeoutUs == 250'000, "250 ms watchdog");
    check(hw_software_prep::kHostLivenessTimeoutUs == 2'000'000, "2 s host liveness");
    check(hw_software_prep::kExpectedProtocolVersion == PROTOCOL_VERSION, "protocol version");
    check((hw_software_prep::kRequiredWatchdogCaps & CAPABILITY_TARGET_WATCHDOG) != 0,
          "watchdog cap");
}

void testTelemetryRecordsMotionTarget() {
    const auto fixture = hw_software_prep::makeFixture(FixtureId::TelemetryAlignedPass);
    const auto decision = hw_software_prep::evaluate(fixture);
    check(decision.verdict == Verdict::Pass, "aligned");
    check(decision.observation_age_us == fixture.telemetry.observation_age_us, "age recorded");
    check(decision.observation_quality == fixture.telemetry.observation_quality, "quality");
    check(decision.motion_target_vx_mps == fixture.telemetry.motion_target_vx_mps, "motion target");
}

void testWatchdogExpiryDisablesOutputs() {
    const auto fixture = hw_software_prep::makeFixture(FixtureId::WatchdogExpiryTerminal);
    const auto decision = hw_software_prep::evaluate(fixture);
    check(decision.verdict == Verdict::Terminal, "terminal");
    check(decision.outputs_enabled == false, "outputs off");
    check(decision.fault_latched, "fault latched");
    check(decision.requires_firmware_reset, "needs reset");
}

void testNames() {
    check(std::string_view{hw_software_prep::verdictName(Verdict::Recover)} == "recover",
          "recover name");
    check(std::string_view{hw_software_prep::reasonName(Reason::ServerLeaseLost)} ==
              "server_lease_lost",
          "server loss name");
    check(std::string_view{hw_software_prep::domainName(
              hw_software_prep::Domain::WatchdogTerminal)} == "watchdog_terminal",
          "domain name");
}

}  // namespace

int main() {
    testAllFixtures();
    testWatchdogConstants();
    testTelemetryRecordsMotionTarget();
    testWatchdogExpiryDisablesOutputs();
    testNames();
    std::cout << "ok\n";
    return EXIT_SUCCESS;
}
