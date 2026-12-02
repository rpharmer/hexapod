#include "body_foothold_planner.hpp"

#include <cstdlib>
#include <iostream>

namespace {

using body_foothold::BindingConstraint;
using body_foothold::DecisionKind;
using body_foothold::FixtureId;
using body_foothold::Request;

void check(bool condition, const char* message) {
    if (condition) {
        return;
    }
    std::cerr << "FAIL: " << message << '\n';
    std::exit(EXIT_FAILURE);
}

void testFixtureExpectations() {
    for (const auto id : {
             FixtureId::R1ShortHorizonInsufficientSupport,
             FixtureId::PositiveSupportedReturn,
             FixtureId::DiagonalPassingReference,
         }) {
        const auto fixture = body_foothold::makeFixture(id);
        check(fixture.label != nullptr && *fixture.label != '\0', "fixture has a label");
        check(body_foothold::identitiesMatch(fixture.snapshot, fixture.snapshot),
              "snapshot identities are stable");
        check(body_foothold::identitiesMatch(fixture.request, fixture.request),
              "request identities are stable");

        const auto copy_snap = fixture.snapshot;
        const auto copy_req = fixture.request;
        check(body_foothold::identitiesMatch(copy_snap, fixture.snapshot),
              "copied snapshot preserves sample/command/frame identities");
        check(body_foothold::identitiesMatch(copy_req, fixture.request),
              "copied request preserves proposal identities");

        const auto decision = body_foothold::evaluate(fixture.snapshot, fixture.request);
        check(decision.kind == fixture.expected_kind, fixture.label);
        check(decision.binding == fixture.expected_binding, fixture.label);
        if (decision.kind == DecisionKind::Feasible) {
            check(decision.proposal.has_value(), "feasible decisions carry a proposal");
            check(decision.proposal->following_feasible, "feasible next stance is admissible");
            check(decision.proposal->source_sample_id == fixture.snapshot.sample_id,
                  "proposal carries source sample identity");
            check(decision.proposal->command_identity == fixture.request.command_identity,
                  "proposal carries command identity");
        }
        if (decision.kind == DecisionKind::Prepare) {
            check(decision.proposal.has_value(), "prepare decisions carry a hold/brake proposal");
        }
    }
}

void testR1BindingIsInsufficientTime() {
    const auto fixture = body_foothold::makeFixture(FixtureId::R1ShortHorizonInsufficientSupport);
    const auto decision = body_foothold::evaluate(fixture.snapshot, fixture.request);
    check(decision.kind == DecisionKind::Prepare, "R1 short horizon prepares rather than releases");
    check(decision.binding == BindingConstraint::InsufficientTime,
          "R1 binding constraint is insufficient time");
    check(fixture.request.measured_support_horizon_s < fixture.request.required_swing_s,
          "fixture encodes measured horizon shorter than swing need");
}

void testUnknownGroundRefuses() {
    auto fixture = body_foothold::makeFixture(FixtureId::PositiveSupportedReturn);
    fixture.snapshot.landing_patch_known = false;
    const auto decision = body_foothold::evaluate(fixture.snapshot, fixture.request);
    check(decision.kind == DecisionKind::Refuse, "unknown landing patch refuses");
    check(decision.binding == BindingConstraint::UnknownGround, "binding is unknown ground");
}

void testShortDeadlineRefusesOrPrepares() {
    auto fixture = body_foothold::makeFixture(FixtureId::PositiveSupportedReturn);
    fixture.request.confirm_by_s = 0.030;
    fixture.request.required_swing_s = 0.200;
    const auto decision = body_foothold::evaluate(fixture.snapshot, fixture.request);
    check(decision.kind != DecisionKind::Feasible, "tiny confirm-by cannot release");
    check(decision.binding == BindingConstraint::InsufficientTime ||
              decision.binding == BindingConstraint::Reach ||
              decision.binding == BindingConstraint::ExhaustedBudget,
          "short deadline surfaces a time/reach binding");
}

void testDeadEndNextStepPrepares() {
    auto fixture = body_foothold::makeFixture(FixtureId::PositiveSupportedReturn);
    fixture.request.following_support_horizon_s = 0.020;
    fixture.request.min_following_support_s = 0.080;
    fixture.request.following_step_required = true;
    const auto decision = body_foothold::evaluate(fixture.snapshot, fixture.request);
    check(decision.kind == DecisionKind::Prepare, "dead-end next step prepares");
    check(decision.binding == BindingConstraint::DeadEndNextStep,
          "binding is dead-end next step");
    check(decision.proposal && !decision.proposal->following_feasible,
          "proposal reports following infeasible");
}

void testInvalidEvidenceRefuses() {
    auto fixture = body_foothold::makeFixture(FixtureId::DiagonalPassingReference);
    fixture.snapshot.pose_valid = false;
    auto decision = body_foothold::evaluate(fixture.snapshot, fixture.request);
    check(decision.kind == DecisionKind::Refuse &&
              decision.binding == BindingConstraint::InvalidEvidence,
          "invalid pose refuses");

    fixture = body_foothold::makeFixture(FixtureId::DiagonalPassingReference);
    fixture.snapshot.legs[0].joints_valid = false;
    decision = body_foothold::evaluate(fixture.snapshot, fixture.request);
    check(decision.kind == DecisionKind::Refuse &&
              decision.binding == BindingConstraint::InvalidEvidence,
          "invalid joints refuse");
}

}  // namespace

int main() {
    testFixtureExpectations();
    testR1BindingIsInsufficientTime();
    testUnknownGroundRefuses();
    testShortDeadlineRefusesOrPrepares();
    testDeadEndNextStepPrepares();
    testInvalidEvidenceRefuses();
    std::cout << "ok\n";
    return EXIT_SUCCESS;
}
