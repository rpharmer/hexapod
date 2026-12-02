#include "nav_executable_motion.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string_view>

namespace {

using nav_executable::AdjustReason;
using nav_executable::ApproachMode;
using nav_executable::ApproachPhase;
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
             FixtureId::TurnAndWalkTurnPhaseProgress,
             FixtureId::TurnAndWalkWalkPhaseProgress,
             FixtureId::TurnAndWalkYawClampAdjust,
             FixtureId::TurnAndWalkFinalYawSettle,
             FixtureId::TurnAndWalkGoalReachedStop,
             FixtureId::TurnAndWalkYawUnavailableStop,
         }) {
        const auto fixture = nav_executable::makeFixture(id);
        check(fixture.label != nullptr && *fixture.label != '\0', "fixture label");
        const auto decision = nav_executable::evaluate(fixture.envelope, fixture.request);
        check(decision.kind == fixture.expected_kind, fixture.label);
        check(decision.stop == fixture.expected_stop, fixture.label);
        check(decision.adjust == fixture.expected_adjust, fixture.label);
        check(decision.phase == fixture.expected_phase, fixture.label);
        check(decision.request_id == fixture.request.request_id, "request id echoed");
        check(decision.mode == fixture.request.mode, "mode echoed");
        if (decision.kind == OutcomeKind::Progress || decision.kind == OutcomeKind::Adjust) {
            check(decision.command.has_value(), "progress/adjust carry a command");
            check(decision.command->gait == fixture.envelope.gait, "command gait matches envelope");
            check(decision.command->vy_body_mps == 0.0, "no lateral in these modes");
        } else {
            check(!decision.command.has_value(), "stop carries no motion command");
        }
        if (fixture.request.mode == ApproachMode::Straight &&
            (decision.kind == OutcomeKind::Progress || decision.kind == OutcomeKind::Adjust)) {
            check(decision.command->yaw_rate_radps == 0.0, "straight approach holds yaw");
        }
    }
}

void testStraightForwardCommand() {
    const auto fixture = nav_executable::makeFixture(FixtureId::StraightApproachProgress);
    const auto decision = nav_executable::evaluate(fixture.envelope, fixture.request);
    check(decision.kind == OutcomeKind::Progress, "forward progress");
    check(decision.command->vx_body_mps > 0.0, "forward +vx");
    check(std::abs(decision.command->vx_body_mps - fixture.envelope.nominal_forward_mps) < 1e-12,
          "uses nominal forward speed");
    check(decision.remaining_along_approach_m > 0.0, "remaining ahead");
}

void testReverseCommand() {
    const auto fixture = nav_executable::makeFixture(FixtureId::ReverseApproachProgress);
    const auto decision = nav_executable::evaluate(fixture.envelope, fixture.request);
    check(decision.kind == OutcomeKind::Progress, "reverse progress");
    check(decision.command->vx_body_mps < 0.0, "reverse -vx");
    check(decision.remaining_along_approach_m < 0.0, "remaining behind");
}

void testSpeedClamp() {
    const auto fixture = nav_executable::makeFixture(FixtureId::SpeedClampAdjust);
    const auto decision = nav_executable::evaluate(fixture.envelope, fixture.request);
    check(decision.kind == OutcomeKind::Adjust, "speed clamp is adjust");
    check(decision.adjust == AdjustReason::SpeedClampedToEnvelope, "clamp reason");
    check(std::abs(decision.commanded_speed_mps - fixture.envelope.max_forward_mps) < 1e-12,
          "clamped to max forward");
}

void testTurnPhaseCommandsYawOnly() {
    const auto fixture = nav_executable::makeFixture(FixtureId::TurnAndWalkTurnPhaseProgress);
    const auto decision = nav_executable::evaluate(fixture.envelope, fixture.request);
    check(decision.phase == ApproachPhase::Turning, "turning phase");
    check(decision.command->vx_body_mps == 0.0, "turn phase no translation");
    check(decision.command->yaw_rate_radps > 0.0, "positive yaw toward +bearing");
    check(decision.heading_error_rad > 0.0, "heading error positive");
    check(std::abs(decision.path_bearing_rad - (nav_executable::kPi / 4.0)) < 1e-9, "path bearing");
}

void testWalkPhaseAfterAlign() {
    const auto fixture = nav_executable::makeFixture(FixtureId::TurnAndWalkWalkPhaseProgress);
    const auto decision = nav_executable::evaluate(fixture.envelope, fixture.request);
    check(decision.phase == ApproachPhase::Walking, "walking phase");
    check(decision.command->vx_body_mps > 0.0, "walk +vx");
    check(decision.command->yaw_rate_radps == 0.0, "walk holds yaw once aligned");
    check(std::abs(decision.heading_error_rad) <= fixture.envelope.yaw_tolerance_rad + 1e-12,
          "heading within yaw tolerance");
}

void testYawClamp() {
    const auto fixture = nav_executable::makeFixture(FixtureId::TurnAndWalkYawClampAdjust);
    const auto decision = nav_executable::evaluate(fixture.envelope, fixture.request);
    check(decision.kind == OutcomeKind::Adjust, "yaw clamp adjust");
    check(decision.adjust == AdjustReason::YawRateClampedToEnvelope, "yaw clamp reason");
    check(std::abs(std::abs(decision.commanded_yaw_rate_radps) - fixture.envelope.max_yaw_radps) <
              1e-12,
          "clamped to max yaw");
}

void testFinalYawSettle() {
    const auto fixture = nav_executable::makeFixture(FixtureId::TurnAndWalkFinalYawSettle);
    const auto decision = nav_executable::evaluate(fixture.envelope, fixture.request);
    check(decision.phase == ApproachPhase::SettlingYaw, "settling yaw");
    check(decision.command->vx_body_mps == 0.0, "settle is yaw-only");
    check(decision.command->yaw_rate_radps > 0.0, "settle toward +π/2");
}

void testSeedEnvelopeMatchesCatalogue() {
    const auto env = nav_executable::tripodLevelFloorSeedEnvelope();
    check(env.gait == GaitType::TRIPOD, "TRIPOD seed");
    check(std::abs(env.nominal_forward_mps - 0.08) < 1e-12, "nominal 0.08");
    check(std::abs(env.max_forward_mps - 0.20) < 1e-12, "max forward 0.20");
    check(std::abs(env.max_reverse_mps - 0.20) < 1e-12, "max reverse 0.20");
    check(std::abs(env.max_strafe_mps - 0.05) < 1e-12, "strafe 0.05");
    check(std::abs(env.max_yaw_radps - 0.45) < 1e-12, "spot yaw 0.45");
    check(env.available, "seed available");
}

void testGaitMismatchStops() {
    auto fixture = nav_executable::makeFixture(FixtureId::StraightApproachProgress);
    fixture.request.requested_gait = GaitType::WAVE;
    const auto decision = nav_executable::evaluate(fixture.envelope, fixture.request);
    check(decision.kind == OutcomeKind::Stop, "gait mismatch stops");
    check(decision.stop == StopReason::GaitNotInEnvelope, "gait not in envelope");
}

void testNames() {
    check(std::string_view{nav_executable::outcomeKindName(OutcomeKind::Progress)} == "progress",
          "progress name");
    check(std::string_view{nav_executable::stopReasonName(StopReason::Cancelled)} == "cancelled",
          "cancel name");
    check(std::string_view{nav_executable::stopReasonName(StopReason::YawNotInEnvelope)} ==
              "yaw_not_in_envelope",
          "yaw stop name");
    check(std::string_view{nav_executable::adjustReasonName(AdjustReason::YawRateClampedToEnvelope)} ==
              "yaw_rate_clamped_to_envelope",
          "yaw adjust name");
    check(std::string_view{nav_executable::approachModeName(ApproachMode::TurnAndWalk)} ==
              "turn_and_walk",
          "mode name");
    check(std::string_view{nav_executable::approachPhaseName(ApproachPhase::Turning)} == "turning",
          "phase name");
}

}  // namespace

int main() {
    testAllFixtures();
    testStraightForwardCommand();
    testReverseCommand();
    testSpeedClamp();
    testTurnPhaseCommandsYawOnly();
    testWalkPhaseAfterAlign();
    testYawClamp();
    testFinalYawSettle();
    testSeedEnvelopeMatchesCatalogue();
    testGaitMismatchStops();
    testNames();
    std::cout << "ok\n";
    return EXIT_SUCCESS;
}
