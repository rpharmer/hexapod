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
             FixtureId::LateralLeftProgress,
             FixtureId::LateralRightProgress,
             FixtureId::LateralSpeedClampAdjust,
             FixtureId::LateralGoalReachedStop,
             FixtureId::LateralRangeTooLongStop,
             FixtureId::LateralAlongTrackRejectStop,
             FixtureId::LateralStrafeUnavailableStop,
             FixtureId::LifecycleCancelTurnAndWalk,
             FixtureId::LifecycleCancelLateral,
             FixtureId::LifecycleGoalReplacement,
             FixtureId::LifecycleBlockedPlan,
             FixtureId::LifecycleOvershootStraight,
             FixtureId::LifecycleFinalSettlingComplete,
         }) {
        const auto fixture = nav_executable::makeFixture(id);
        check(fixture.label != nullptr && *fixture.label != '\0', "fixture label");
        nav_executable::Decision decision;
        if (fixture.use_lifecycle) {
            const auto life =
                nav_executable::evaluateLifecycle(fixture.envelope, fixture.lifecycle);
            if (fixture.expect_superseded) {
                check(life.superseded.has_value(), fixture.label);
                check(life.superseded->stop == fixture.expected_superseded_stop, fixture.label);
                check(life.superseded->kind == OutcomeKind::Stop, fixture.label);
                check(!life.superseded->command.has_value(), "superseded has no command");
            } else {
                check(!life.superseded.has_value(), fixture.label);
            }
            decision = life.current;
        } else {
            decision = nav_executable::evaluate(fixture.envelope, fixture.request);
        }
        check(decision.kind == fixture.expected_kind, fixture.label);
        check(decision.stop == fixture.expected_stop, fixture.label);
        check(decision.adjust == fixture.expected_adjust, fixture.label);
        check(decision.phase == fixture.expected_phase, fixture.label);
        check(decision.request_id == fixture.request.request_id, "request id echoed");
        check(decision.mode == fixture.request.mode, "mode echoed");
        if (decision.kind == OutcomeKind::Progress || decision.kind == OutcomeKind::Adjust) {
            check(decision.command.has_value(), "progress/adjust carry a command");
            check(decision.command->gait == fixture.envelope.gait, "command gait matches envelope");
        } else {
            check(!decision.command.has_value(), "stop carries no motion command");
        }
        if (fixture.request.mode == ApproachMode::Straight &&
            (decision.kind == OutcomeKind::Progress || decision.kind == OutcomeKind::Adjust)) {
            check(decision.command->yaw_rate_radps == 0.0, "straight approach holds yaw");
            check(decision.command->vy_body_mps == 0.0, "straight approach holds lateral");
        }
        if (fixture.request.mode == ApproachMode::LateralCorrection &&
            (decision.kind == OutcomeKind::Progress || decision.kind == OutcomeKind::Adjust)) {
            check(decision.command->vx_body_mps == 0.0, "lateral holds forward");
            check(decision.command->yaw_rate_radps == 0.0, "lateral holds yaw");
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
}

void testReverseCommand() {
    const auto fixture = nav_executable::makeFixture(FixtureId::ReverseApproachProgress);
    const auto decision = nav_executable::evaluate(fixture.envelope, fixture.request);
    check(decision.kind == OutcomeKind::Progress, "reverse progress");
    check(decision.command->vx_body_mps < 0.0, "reverse -vx");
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
}

void testWalkPhaseAfterAlign() {
    const auto fixture = nav_executable::makeFixture(FixtureId::TurnAndWalkWalkPhaseProgress);
    const auto decision = nav_executable::evaluate(fixture.envelope, fixture.request);
    check(decision.phase == ApproachPhase::Walking, "walking phase");
    check(decision.command->vx_body_mps > 0.0, "walk +vx");
    check(decision.command->yaw_rate_radps == 0.0, "walk holds yaw once aligned");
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

void testLateralLeftRight() {
    const auto left = nav_executable::makeFixture(FixtureId::LateralLeftProgress);
    const auto left_d = nav_executable::evaluate(left.envelope, left.request);
    check(left_d.phase == ApproachPhase::Strafing, "left strafing");
    check(left_d.command->vy_body_mps > 0.0, "left +vy");
    check(std::abs(left_d.command->vy_body_mps - left.envelope.nominal_strafe_mps) < 1e-12,
          "left uses nominal strafe");

    const auto right = nav_executable::makeFixture(FixtureId::LateralRightProgress);
    const auto right_d = nav_executable::evaluate(right.envelope, right.request);
    check(right_d.command->vy_body_mps < 0.0, "right -vy");
}

void testLateralSpeedClamp() {
    const auto fixture = nav_executable::makeFixture(FixtureId::LateralSpeedClampAdjust);
    const auto decision = nav_executable::evaluate(fixture.envelope, fixture.request);
    check(decision.kind == OutcomeKind::Adjust, "lateral clamp adjust");
    check(std::abs(decision.commanded_speed_mps - fixture.envelope.max_strafe_mps) < 1e-12,
          "clamped to max strafe");
    check(std::abs(decision.command->vy_body_mps - fixture.envelope.max_strafe_mps) < 1e-12,
          "command matches strafe clamp");
}

void testSeedEnvelopeMatchesCatalogue() {
    const auto env = nav_executable::tripodLevelFloorSeedEnvelope();
    check(env.gait == GaitType::TRIPOD, "TRIPOD seed");
    check(std::abs(env.nominal_forward_mps - 0.08) < 1e-12, "nominal 0.08");
    check(std::abs(env.max_forward_mps - 0.20) < 1e-12, "max forward 0.20");
    check(std::abs(env.max_strafe_mps - 0.05) < 1e-12, "strafe 0.05");
    check(std::abs(env.nominal_strafe_mps - 0.05) < 1e-12, "nominal strafe 0.05");
    check(std::abs(env.max_lateral_correction_m - 0.15) < 1e-12, "short lateral 0.15");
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

void testLifecycleGoalReplacement() {
    const auto fixture = nav_executable::makeFixture(FixtureId::LifecycleGoalReplacement);
    const auto life = nav_executable::evaluateLifecycle(fixture.envelope, fixture.lifecycle);
    check(life.superseded.has_value(), "superseded present");
    check(life.superseded->stop == StopReason::GoalReplaced, "goal replaced");
    check(life.superseded->request_id == 100, "old request id");
    check(life.current.kind == OutcomeKind::Progress, "new goal progresses");
    check(life.current.request_id == 200, "new request id");
    check(life.current.phase == ApproachPhase::Strafing, "replacement strafes");
}

void testLifecycleBlockedPlan() {
    const auto fixture = nav_executable::makeFixture(FixtureId::LifecycleBlockedPlan);
    const auto life = nav_executable::evaluateLifecycle(fixture.envelope, fixture.lifecycle);
    check(!life.superseded.has_value(), "blocked has no supersede");
    check(life.current.stop == StopReason::PlanBlocked, "plan blocked");
    check(!life.current.command.has_value(), "blocked issues no command");
}

void testNames() {
    check(std::string_view{nav_executable::outcomeKindName(OutcomeKind::Progress)} == "progress",
          "progress name");
    check(std::string_view{nav_executable::stopReasonName(StopReason::LateralOutOfScope)} ==
              "lateral_out_of_scope",
          "lateral stop name");
    check(std::string_view{nav_executable::stopReasonName(StopReason::StrafeNotInEnvelope)} ==
              "strafe_not_in_envelope",
          "strafe stop name");
    check(std::string_view{nav_executable::stopReasonName(StopReason::GoalReplaced)} ==
              "goal_replaced",
          "replaced name");
    check(std::string_view{nav_executable::stopReasonName(StopReason::PlanBlocked)} == "plan_blocked",
          "blocked name");
    check(std::string_view{nav_executable::approachModeName(ApproachMode::LateralCorrection)} ==
              "lateral_correction",
          "mode name");
    check(std::string_view{nav_executable::approachPhaseName(ApproachPhase::Strafing)} == "strafing",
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
    testLateralLeftRight();
    testLateralSpeedClamp();
    testLifecycleGoalReplacement();
    testLifecycleBlockedPlan();
    testSeedEnvelopeMatchesCatalogue();
    testGaitMismatchStops();
    testNames();
    std::cout << "ok\n";
    return EXIT_SUCCESS;
}
