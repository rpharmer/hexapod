#include "body_foothold_planner.hpp"

#include "foot_reachability.hpp"
#include "geometry_config.hpp"
#include "leg_fk.hpp"
#include "leg_ik.hpp"
#include "rate_feasible_swing.hpp"
#include "support_exchange_preview.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

using body_foothold::BindingConstraint;
using body_foothold::DecisionKind;
using body_foothold::FixtureId;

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

void testAlignedNominalTouchdownInAnnulus() {
    const HexapodGeometry geometry = defaultHexapodGeometry();
    auto fixture = body_foothold::makeFixture(FixtureId::PositiveSupportedReturn);
    body_foothold::alignFixtureToGeometry(fixture, geometry);
    const SupportExchangePose pose{
        fixture.snapshot.body_position_world,
        EulerAnglesRad3{fixture.snapshot.body_rpy_rad.x, fixture.snapshot.body_rpy_rad.y,
                        fixture.snapshot.body_rpy_rad.z},
        fixture.snapshot.body_twist_world_mps,
        AngularVelocityRadPerSec3{0.0, 0.0, fixture.snapshot.body_yaw_rate_radps},
    };
    const int donor = fixture.request.donor;
    const Vec3 body = pose.toBody(fixture.request.nominal_touchdown_world, 0.0);
    check(foot_reachability::footInReachAnnulus(geometry.legGeometry[donor], body),
          "aligned nominal touchdown must lie in the donor annulus");
}

void testEvaluateShadowMatchesEvaluate() {
    unsetenv("HEXAPOD_NATIVE_BODY_FOOTHOLD_SHADOW");
    unsetenv("HEXAPOD_NATIVE_BODY_FOOTHOLD_LIVE");
    check(!body_foothold::liveEnabled(), "live publish defaults off");
    const auto fixture = body_foothold::makeFixture(FixtureId::PositiveSupportedReturn);
    const auto plain = body_foothold::evaluate(fixture.snapshot, fixture.request, nullptr);
    const auto shadowed =
        body_foothold::evaluateShadow(fixture.snapshot, fixture.request, nullptr, 1);
    check(plain.kind == shadowed.kind && plain.binding == shadowed.binding,
          "shadow evaluation must match plain evaluate");
    body_foothold::traceLivePublish(plain, 1, fixture.request.donor, fixture.request.receiving_mask,
                                    true);
}

void testGeometryHelperShadowOnAlignedFixtures() {
    const HexapodGeometry geometry = defaultHexapodGeometry();
    for (const auto id : {
             FixtureId::R1ShortHorizonInsufficientSupport,
             FixtureId::PositiveSupportedReturn,
             FixtureId::DiagonalPassingReference,
         }) {
        auto fixture = body_foothold::makeFixture(id);
        const auto numeric = body_foothold::evaluate(fixture.snapshot, fixture.request, nullptr);
        body_foothold::alignFixtureToGeometry(fixture, geometry);
        const auto shadowed =
            body_foothold::evaluate(fixture.snapshot, fixture.request, &geometry);
        check(shadowed.kind == fixture.expected_kind, fixture.label);
        check(shadowed.binding == fixture.expected_binding, fixture.label);
        check(shadowed.kind == numeric.kind,
              "geometry helpers preserve decision kind vs numeric screen");
        check(shadowed.proposal.has_value() && shadowed.proposal->used_geometry_helpers,
              "geometry path records helper use");
        check(std::isfinite(shadowed.proposal->annulus_reach_margin_m),
              "annulus margin is populated");
        if (shadowed.kind == DecisionKind::Feasible) {
            check(std::isfinite(shadowed.proposal->polygon_clearance_m) &&
                      shadowed.proposal->polygon_clearance_m >= 0.0,
                  "feasible geometry path keeps non-negative polygon clearance");
            check(std::isfinite(shadowed.proposal->forecast_support_s) &&
                      shadowed.proposal->forecast_support_s > 0.0,
                  "feasible geometry path records a positive support forecast");
            check(shadowed.proposal->used_rate_fit, "feasible geometry path runs rate fit");
            check(std::isfinite(shadowed.proposal->fitted_duration_s) &&
                      shadowed.proposal->fitted_duration_s > 0.0,
                  "rate fit records a positive fitted duration");
            check(std::isfinite(shadowed.proposal->fitted_arrival_s) &&
                      shadowed.proposal->fitted_arrival_s > 0.0,
                  "rate fit records a positive fitted arrival");
        }
    }
}

void testRateFitRejectsImpossibleBudget() {
    const HexapodGeometry geometry = defaultHexapodGeometry();
    auto fixture = body_foothold::makeFixture(FixtureId::PositiveSupportedReturn);
    body_foothold::alignFixtureToGeometry(fixture, geometry);
    // Keep support evidence, but starve the rate fitter with an impossible tick.
    fixture.request.command_dt_s = 0.20;
    fixture.request.confirm_by_s = 0.30;
    fixture.request.required_swing_s = 0.22;
    const auto decision =
        body_foothold::evaluate(fixture.snapshot, fixture.request, &geometry);
    check(decision.kind != DecisionKind::Feasible,
          "impossible rate-fit budget cannot release");
    check(decision.binding == BindingConstraint::Rate ||
              decision.binding == BindingConstraint::InsufficientTime ||
              decision.binding == BindingConstraint::ExhaustedBudget,
          "impossible rate-fit budget surfaces Rate/time binding");
}

void testRetargetSwingTouchdownRespectsBudget() {
    const HexapodGeometry geometry = defaultHexapodGeometry();
    auto fixture = body_foothold::makeFixture(FixtureId::PositiveSupportedReturn);
    body_foothold::alignFixtureToGeometry(fixture, geometry);
    const auto decision =
        body_foothold::evaluate(fixture.snapshot, fixture.request, &geometry);
    check(decision.kind == DecisionKind::Feasible && decision.proposal &&
              decision.proposal->used_rate_fit,
          "aligned feasible fixture must rate-fit before retarget tests");
    const int donor = fixture.request.donor;
    const auto& geo = geometry.legGeometry[static_cast<std::size_t>(donor)];
    const LegState issued = [&] {
        LegState state{};
        const auto& joints = fixture.snapshot.legs[static_cast<std::size_t>(donor)].issued_joints_rad;
        state.joint_state[0].pos_rad = AngleRad{joints.x};
        state.joint_state[1].pos_rad = AngleRad{joints.y};
        state.joint_state[2].pos_rad = AngleRad{joints.z};
        return state;
    }();
    LegFK fk;
    const Vec3 start = fk.footInBodyFrame(issued, geo).pos_body_m;
    const Vec3 land = SupportExchangePose{
        fixture.snapshot.body_position_world,
        EulerAnglesRad3{fixture.snapshot.body_rpy_rad.x, fixture.snapshot.body_rpy_rad.y,
                        fixture.snapshot.body_rpy_rad.z},
        {},
        {},
    }.toBody(decision.proposal->touchdown_world, 0.0);
    const Vec3 apex{0.5 * (start.x + land.x), 0.5 * (start.y + land.y),
                    0.5 * (start.z + land.z) + fixture.request.lift_clearance_m};
    const auto lift = LegIK::solveReachableFoot(FootTarget{apex}, geo);
    const auto landing = LegIK::solveReachableFoot(FootTarget{land}, geo);
    check(lift && landing, "retarget fixture needs IK lift/landing");
    const auto swing = fitRateFeasibleSwing(issued, *lift, *landing, geo, 0.25, 0.005, 1.0);
    check(swing.has_value(), "baseline swing must fit");
    const Vec3 nearby{land.x + 0.010, land.y, land.z};
    const auto ok = body_foothold::tryRetargetSwingTouchdown(*swing, geo, nearby, 0.005, 1.0);
    check(ok.has_value(), "small published touchdown shift must retarget");
    const Vec3 far{land.x + 0.050, land.y, land.z};
    const auto refused = body_foothold::tryRetargetSwingTouchdown(*swing, geo, far, 0.005, 1.0);
    check(!refused, "touchdown beyond live apply budget must refuse");
}

// HLC-40: booking stores world touchdown; release must not treat the planner's
// body-horizontal working-frame point as world (translated chassis → ~492 mm).
void testReleasePreservesBookedTouchdownFrame() {
    constexpr double kHeight = 0.14;
    const SupportExchangePose working{{0.0, 0.0, kHeight}, {}, {}, {}};
    const SupportExchangePose chassis{{0.45, 0.20, kHeight}, {}, {}, {}};  // translated
    const Vec3 working_touchdown{0.12, -0.08, 0.0};  // planner working-frame proposal

    // Booking conversion used by the live path.
    const Vec3 touchdown_body = working.toBody(working_touchdown, 0.0);
    const Vec3 booked_world = chassis.toWorld(touchdown_body, 0.0);

    // Correct release: stored world → body under the live chassis pose.
    const Vec3 land_body_correct = chassis.toBody(booked_world, 0.0);
    check(std::hypot(land_body_correct.x - touchdown_body.x,
                     land_body_correct.y - touchdown_body.y) < 1e-9,
          "stored world touchdown must round-trip to the booked body landing");

    // Broken release (pre-fix): treat working-frame proposal as world.
    const Vec3 land_body_broken = chassis.toBody(working_touchdown, 0.0);
    const double broken_error_mm =
        1000.0 * std::hypot(land_body_broken.x - touchdown_body.x,
                            land_body_broken.y - touchdown_body.y);
    check(broken_error_mm > 400.0,
          "treating working-frame as world must reproduce the large translated error");
    check(broken_error_mm < 600.0, "translated-chassis probe stays near the recorded ~492 mm");
}

}  // namespace

int main() {
    testFixtureExpectations();
    testR1BindingIsInsufficientTime();
    testUnknownGroundRefuses();
    testShortDeadlineRefusesOrPrepares();
    testDeadEndNextStepPrepares();
    testInvalidEvidenceRefuses();
    testAlignedNominalTouchdownInAnnulus();
    testEvaluateShadowMatchesEvaluate();
    testGeometryHelperShadowOnAlignedFixtures();
    testRateFitRejectsImpossibleBudget();
    testRetargetSwingTouchdownRespectsBudget();
    testReleasePreservesBookedTouchdownFrame();
    std::cout << "ok\n";
    return EXIT_SUCCESS;
}
