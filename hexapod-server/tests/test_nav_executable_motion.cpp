#include "nav_executable_motion.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string_view>

namespace {

using nav_executable::AdjustReason;
using nav_executable::FixtureId;
using nav_executable::OutcomeKind;
using nav_executable::StopReason;

void check(bool condition, const char* message) {
    if (condition) {
        return;
    }
    std::cerr << "FAIL: " << message << '\n';
    std::exit(EXIT_FAILURE);
}

void testAllFixtures() {
    for (const auto id : {
             FixtureId::StraightApproachProgress,
             FixtureId::SpeedClampAdjust,
             FixtureId::GoalReachedStop,
             FixtureId::CancelStop,
             FixtureId::ReverseApproachProgress,
             FixtureId::OffAxisRejectStop,
             FixtureId::OvershootStop,
         }) {
        const auto fixture = nav_executable::makeFixture(id);
        check(fixture.label != nullptr && *fixture.label != '\0', "fixture label");
        const auto decision =
            nav_executable::evaluateStraightApproach(fixture.envelope, fixture.request);
        check(decision.kind == fixture.expected_kind, fixture.label);
        check(decision.stop == fixture.expected_stop, fixture.label);
        check(decision.adjust == fixture.expected_adjust, fixture.label);
        check(decision.request_id == fixture.request.request_id, "request id echoed");
        if (decision.kind == OutcomeKind::Progress || decision.kind == OutcomeKind::Adjust) {
            check(decision.command.has_value(), "progress/adjust carry a command");
            check(decision.command->gait == fixture.envelope.gait, "command gait matches envelope");
            check(decision.command->yaw_rate_radps == 0.0, "straight approach holds yaw");
            check(decision.command->vy_body_mps == 0.0, "straight approach holds lateral");
        } else {
            check(!decision.command.has_value(), "stop carries no motion command");
        }
    }
}

void testStraightForwardCommand() {
    const auto fixture = nav_executable::makeFixture(FixtureId::StraightApproachProgress);
    const auto decision =
        nav_executable::evaluateStraightApproach(fixture.envelope, fixture.request);
    check(decision.kind == OutcomeKind::Progress, "forward progress");
    check(decision.command->vx_body_mps > 0.0, "forward +vx");
    check(std::abs(decision.command->vx_body_mps - fixture.envelope.nominal_forward_mps) < 1e-12,
          "uses nominal forward speed");
    check(decision.remaining_along_approach_m > 0.0, "remaining ahead");
}

void testReverseCommand() {
    const auto fixture = nav_executable::makeFixture(FixtureId::ReverseApproachProgress);
    const auto decision =
        nav_executable::evaluateStraightApproach(fixture.envelope, fixture.request);
    check(decision.kind == OutcomeKind::Progress, "reverse progress");
    check(decision.command->vx_body_mps < 0.0, "reverse -vx");
    check(decision.remaining_along_approach_m < 0.0, "remaining behind");
}

void testSpeedClamp() {
    const auto fixture = nav_executable::makeFixture(FixtureId::SpeedClampAdjust);
    const auto decision =
        nav_executable::evaluateStraightApproach(fixture.envelope, fixture.request);
    check(decision.kind == OutcomeKind::Adjust, "speed clamp is adjust");
    check(decision.adjust == AdjustReason::SpeedClampedToEnvelope, "clamp reason");
    check(std::abs(decision.commanded_speed_mps - fixture.envelope.max_forward_mps) < 1e-12,
          "clamped to max forward");
    check(std::abs(decision.command->vx_body_mps - fixture.envelope.max_forward_mps) < 1e-12,
          "command matches clamp");
}

void testSeedEnvelopeMatchesCatalogue() {
    const auto env = nav_executable::tripodLevelFloorSeedEnvelope();
    check(env.gait == GaitType::TRIPOD, "TRIPOD seed");
    check(std::abs(env.nominal_forward_mps - 0.08) < 1e-12, "nominal 0.08");
    check(std::abs(env.max_forward_mps - 0.20) < 1e-12, "max forward 0.20");
    check(std::abs(env.max_reverse_mps - 0.20) < 1e-12, "max reverse 0.20");
    check(std::abs(env.max_strafe_mps - 0.05) < 1e-12, "strafe 0.05");
    check(env.available, "seed available");
}

void testGaitMismatchStops() {
    auto fixture = nav_executable::makeFixture(FixtureId::StraightApproachProgress);
    fixture.request.requested_gait = GaitType::WAVE;
    const auto decision =
        nav_executable::evaluateStraightApproach(fixture.envelope, fixture.request);
    check(decision.kind == OutcomeKind::Stop, "gait mismatch stops");
    check(decision.stop == StopReason::GaitNotInEnvelope, "gait not in envelope");
}

void testNames() {
    check(std::string_view{nav_executable::outcomeKindName(OutcomeKind::Progress)} == "progress",
          "progress name");
    check(std::string_view{nav_executable::stopReasonName(StopReason::Cancelled)} == "cancelled",
          "cancel name");
    check(std::string_view{nav_executable::adjustReasonName(AdjustReason::SpeedClampedToEnvelope)} ==
              "speed_clamped_to_envelope",
          "adjust name");
}

}  // namespace

int main() {
    testAllFixtures();
    testStraightForwardCommand();
    testReverseCommand();
    testSpeedClamp();
    testSeedEnvelopeMatchesCatalogue();
    testGaitMismatchStops();
    testNames();
    std::cout << "ok\n";
    return EXIT_SUCCESS;
}
