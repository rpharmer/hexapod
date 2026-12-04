#include "body_foothold_planner.hpp"

#include "foot_reachability.hpp"
#include "geometry_config.hpp"
#include "leg_fk.hpp"
#include "leg_ik.hpp"
#include "measured_handoff_coordinator.hpp"
#include "rate_feasible_swing.hpp"
#include "support_exchange_preview.hpp"
#include "wave_step_executor.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <optional>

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

void testWaveBookingTiming() {
    using body_foothold::LoadedRiseEvidence;
    using body_foothold::WaveBookingLimit;
    body_foothold::WaveBookingBudget leg4;
    leg4.donor = 4;
    leg4.receiving_mask = leg4.freshly_loaded_mask = 38;
    leg4.support_s = .175;
    leg4.prepare_s = .005;
    leg4.travel_and_descent_s = .065;
    leg4.touchdown_proof_s = .050;
    auto outcome = body_foothold::assessWaveBooking(leg4);
    check(outcome.limit == WaveBookingLimit::LoadedRiseUnknown && outcome.clearance_budget_s &&
          std::abs(*outcome.clearance_budget_s - .055) < 1e-9,
          "legacy leg 4 fit leaves 55 ms for physical clearance and needs evidence");
    leg4.loaded_rise = LoadedRiseEvidence{LoadedRiseEvidence::Kind::StillBelowClearance, .120};
    outcome = body_foothold::assessWaveBooking(leg4);
    check(outcome.limit == WaveBookingLimit::LoadedRiseExceedsBudget && !outcome.clearance_slack_s,
          "leg 4 held support for 120 ms but never cleared its 55 ms budget");
    leg4.loaded_rise->elapsed_s = .030;
    check(body_foothold::assessWaveBooking(leg4).limit == WaveBookingLimit::LoadedRiseUnknown,
          "shorter observation cannot rule out clearance before the budget ends");

    // Independently validated response required for a feasible replacement.
    auto replacement = leg4;
    replacement.support_s = .360;
    replacement.travel_and_descent_s = .150;
    replacement.loaded_rise =
        LoadedRiseEvidence{LoadedRiseEvidence::Kind::ConservativeClearBy, .125};
    replacement.minimum_following_support_s = .080;
    check(body_foothold::assessWaveBooking(replacement).limit == WaveBookingLimit::FollowingSupportUnknown,
          "an owned landing does not establish the next receiver set");
    replacement.following_support_s = .060;
    check(body_foothold::assessWaveBooking(replacement).limit == WaveBookingLimit::FollowingSupportTooShort,
          "a feasible first departure cannot consume the following exchange");
    replacement.following_support_s = .100;
    outcome = body_foothold::assessWaveBooking(replacement);
    check(outcome.limit == WaveBookingLimit::WithinBudget && outcome.clearance_slack_s &&
          std::abs(*outcome.clearance_slack_s - .030) < 1e-9,
          "loaded rise, motion and touchdown must all fit with reserve");
    replacement.freshly_loaded_mask &= ~2u;
    check(body_foothold::assessWaveBooking(replacement).limit == WaveBookingLimit::ReceiversUnproven,
          "forecast time cannot stand in for fresh measured contact and load");
}

void testWavePathRefit() {
    using body_foothold::BodyPathKind;
    using body_foothold::WaveBookingLimit;
    const auto geometry = defaultHexapodGeometry();
    const auto& geo = geometry.legGeometry[4];
    body_foothold::WavePathRequest request;
    request.measured_pose = {{.2, -.1, .14}, {}, {-.027, .014, -.009}, {}};
    const Vec3 toe_body{-.150, .172, -.105};
    const auto joints = LegIK::solveReachableFoot(FootTarget{toe_body}, geo);
    check(joints.has_value(), "test donor is reachable");
    request.issued = request.measured = *joints;
    request.landing_world = request.measured_pose.toWorld(toe_body + Vec3{.009, -.006, 0.0}, 0.0);
    request.measured_plants_world[1] = request.measured_pose.toWorld({.145, -.125, -.105}, 0.0);
    request.measured_plants_world[2] = request.measured_pose.toWorld({.020, .200, -.105}, 0.0);
    request.measured_plants_world[5] = request.measured_pose.toWorld({-.145, -.125, -.105}, 0.0);
    for (const int receiver : {1, 2, 5}) {
        request.issued_receivers[receiver] = LegIK::solveReachableFoot(
            FootTarget{request.measured_pose.toBody(*request.measured_plants_world[receiver], 0.0)},
            geometry.legGeometry[receiver]);
        check(request.issued_receivers[receiver].has_value(), "test receiver is reachable");
    }
    request.budget.donor = 4;
    request.budget.receiving_mask = request.budget.freshly_loaded_mask = 38;
    request.budget.prepare_s = .040;
    request.budget.support_s = .340;
    request.budget.touchdown_proof_s = .050;
    request.budget.minimum_following_support_s = .080;
    request.budget.following_support_s = .200;
    request.budget.loaded_rise = body_foothold::LoadedRiseEvidence{
        body_foothold::LoadedRiseEvidence::Kind::ConservativeClearBy, .010};
    request.next_donor = 2;
    request.dt_s = .005;
    request.brake_response_s = .080;

    const auto [continuing, braking] = body_foothold::previewWavePaths(request, geometry);
    check(continuing.body_path == BodyPathKind::Continue && braking.body_path == BodyPathKind::Slowdown,
          "preview produces a continuation and a brake");
    check(vecNorm(braking.release_pose.velocity_world) < vecNorm(continuing.release_pose.velocity_world),
          "brake must slow the body before release");
    for (const auto* candidate : {&continuing, &braking}) {
        check(candidate->swing && candidate->swing->world_departure && candidate->assessment.clearance_budget_s,
              "both paths independently fit the same world landing");
        check(candidate->receiver_fit.limit == body_foothold::WaveReceiverLimit::Fits &&
              std::abs(candidate->receiver_fit.fitted_s - candidate->budget.support_s) < 1e-9,
              "issued receiver commands must fit through touchdown proof");
        const auto& swing = *candidate->swing;
        const Vec3 landed = candidate->release_pose.toWorld(
            LegFK{}.footInBodyFrame(swing.landing, geo).pos_body_m, swing.arrival_s);
        check(vecNorm(landed - request.landing_world) < 1e-8,
              "landed joint target must agree with its own body path and landing");
        check(!candidate->budget.loaded_rise && !candidate->assessment.clearance_slack_s &&
              candidate->assessment.limit == WaveBookingLimit::LoadedRiseUnknown,
              "the new swing cannot borrow loaded-rise evidence");
        check(candidate->budget.following_support_s && *candidate->budget.following_support_s <= .080 &&
              candidate->budget.support_s <= candidate->support.duration_s + 1e-9,
              "the following support and usable slot are recomputed for each path");
    }
    check(std::abs(continuing.swing->landing.joint_state[FEMUR].pos_rad.value -
                   braking.swing->landing.joint_state[FEMUR].pos_rad.value) > 1e-3,
          "different body paths must produce different joint flight fits");

    auto short_slot = request;
    short_slot.budget.support_s = .210;
    short_slot.budget.minimum_following_support_s.reset();
    short_slot.landing_world = request.measured_pose.toWorld(toe_body + Vec3{.045, 0, 0}, 0.0);
    for (const auto& candidate : body_foothold::previewWavePaths(short_slot, geometry)) {
        check(candidate.swing && candidate.swing->world_departure &&
              std::abs(candidate.landing_shift_m - body_foothold::kMaxLiveTouchdownApplyM) < 1e-9 &&
              candidate.assessment.limit == WaveBookingLimit::LoadedRiseUnknown,
              "shorter landing must pass its own rate checks in the same slot and still need measured clearance");
        const Vec3 target = candidate.swing->world_departure->landing_world;
        check(std::abs(target.x - (short_slot.landing_world.x - candidate.landing_shift_m)) < 1e-9 &&
              std::abs(target.z - short_slot.landing_world.z) < 1e-9,
              "shortening reduces lateral travel without changing touchdown height");
    }

    auto lagged_receiver = request;
    lagged_receiver.budget.prepare_s = .005;
    lagged_receiver.issued_receivers[1] = LegIK::solveReachableFoot(
        FootTarget{{.163, -.125, -.105}}, geometry.legGeometry[1]);
    check(lagged_receiver.issued_receivers[1].has_value(), "lagged receiver command is reachable");
    const auto lagged_paths = body_foothold::previewWavePaths(lagged_receiver, geometry);
    for (const auto& candidate : lagged_paths) {
        const auto& fit = candidate.receiver_fit;
        check(candidate.support.duration_s > .200 &&
              fit.limit == body_foothold::WaveReceiverLimit::Rate && fit.limiting_foot == 1 &&
              fit.fitted_s == 0.0 && fit.static_rebase_s && *fit.static_rebase_s > .005,
              "measured contact geometry does not supply the time needed to rebase a receiver");
    }
    lagged_receiver.budget.prepare_s = .080;
    for (const auto& candidate : body_foothold::previewWavePaths(lagged_receiver, geometry)) {
        check(candidate.receiver_fit.limit == body_foothold::WaveReceiverLimit::Fits,
              "sufficient preparation lets the same receiver command follow the body path");
    }
    lagged_receiver.issued_receivers[1].reset();
    for (const auto& candidate : body_foothold::previewWavePaths(lagged_receiver, geometry)) {
        check(candidate.receiver_fit.limit == body_foothold::WaveReceiverLimit::MissingCommand &&
              candidate.receiver_fit.limiting_foot == 1,
              "the measured contact alone supplies no receiver command");
    }

    request.landing_world.x -= .300;
    for (const auto& candidate : body_foothold::previewWavePaths(request, geometry)) {
        check(candidate.support.duration_s > 0.0 && !candidate.swing &&
              candidate.assessment.limit == WaveBookingLimit::MissingMotionFit,
              "a support horizon cannot stand in for reachable flight and return");
    }
    request.measured_plants_world[1].reset();
    for (const auto& candidate : body_foothold::previewWavePaths(request, geometry)) {
        check(!candidate.swing && candidate.assessment.limit == WaveBookingLimit::ReceiversUnproven,
              "each receiver needs a measured world anchor for the path screen");
    }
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
    if (ok) {
        check(ok->duration_s == swing->duration_s && ok->lift_s == swing->lift_s &&
                  ok->arrival_s == swing->arrival_s && ok->descent_start_s == swing->descent_start_s &&
                  ok->profile == swing->profile,
              "retarget must preserve the entire proved swing schedule");
    }

    const auto compact = fitRateFeasibleSwing(issued, *lift, *lift, geo, 0.25, 0.005, 1.0,
                                               SwingJointProfile::Smoothstep, true);
    check(compact.has_value(), "compact profile must fit the unchanged apex");
    if (compact) {
        const Vec3 shifted_apex{apex.x + 0.010, apex.y, apex.z};
        const auto shifted_landing = LegIK::solveReachableFoot(FootTarget{shifted_apex}, geo);
        check(shifted_landing &&
                  fitRateFeasibleSwing(issued, *lift, *shifted_landing, geo, 0.25, 0.005, 1.0),
              "shifted endpoint is reachable if the fitter can move arrival");
        const auto refused = body_foothold::tryRetargetSwingTouchdownDetailed(
            *compact, geo, shifted_apex, 0.005, 1.0);
        check(refused.status == body_foothold::RetargetStatus::RateFail && !refused.swing,
              "retarget requiring a longer descent must not spend the original confirmation reserve");
    }
    const Vec3 far{land.x + 0.050, land.y, land.z};
    const auto refused = body_foothold::tryRetargetSwingTouchdown(*swing, geo, far, 0.005, 1.0);
    check(!refused, "touchdown beyond live apply budget must refuse");
}

// HLC-40: booking stores world touchdown; release must not treat the planner's
// body-horizontal working-frame point as world (translated / rotated chassis).
void testReleasePreservesBookedTouchdownFrame() {
    constexpr double kHeight = 0.14;
    const Vec3 working_touchdown{0.12, -0.08, 0.0};  // planner working-frame proposal
    const Vec3 touchdown_body =
        body_foothold::workingFrameTouchdownToBody(working_touchdown, kHeight);

    const SupportExchangePose translated{{0.45, 0.20, kHeight}, {}, {}, {}};
    const Vec3 booked_translated = translated.toWorld(touchdown_body, 0.0);
    const Vec3 land_translated = translated.toBody(booked_translated, 0.0);
    check(std::hypot(land_translated.x - touchdown_body.x,
                     land_translated.y - touchdown_body.y) < 1e-9,
          "stored world touchdown must round-trip under translated chassis");

    // Broken release (pre-fix): treat working-frame proposal as world.
    const Vec3 land_broken = translated.toBody(working_touchdown, 0.0);
    const double broken_error_mm =
        1000.0 * std::hypot(land_broken.x - touchdown_body.x, land_broken.y - touchdown_body.y);
    check(broken_error_mm > 400.0,
          "treating working-frame as world must reproduce the large translated error");
    check(broken_error_mm < 600.0, "translated-chassis probe stays near the recorded ~492 mm");

    // Rotated chassis: same booking conversion must round-trip; treating the
    // working-frame point as world must still be wrong by tens of millimetres.
    const SupportExchangePose rotated{
        {0.30, -0.15, kHeight}, EulerAnglesRad3{0.0, 0.0, 0.55}, {}, {}};
    const Vec3 booked_rotated = rotated.toWorld(touchdown_body, 0.0);
    const Vec3 land_rotated = rotated.toBody(booked_rotated, 0.0);
    check(std::hypot(land_rotated.x - touchdown_body.x, land_rotated.y - touchdown_body.y) < 1e-9,
          "stored world touchdown must round-trip under rotated chassis");
    const Vec3 land_rotated_broken = rotated.toBody(working_touchdown, 0.0);
    const double rotated_error_mm = 1000.0 * std::hypot(land_rotated_broken.x - touchdown_body.x,
                                                        land_rotated_broken.y - touchdown_body.y);
    check(rotated_error_mm > 50.0,
          "treating working-frame as world must fail under rotated chassis too");
}

LegState jointsFromVec3(const Vec3& joints) {
    LegState state{};
    state.joint_state[0].pos_rad = AngleRad{joints.x};
    state.joint_state[1].pos_rad = AngleRad{joints.y};
    state.joint_state[2].pos_rad = AngleRad{joints.z};
    return state;
}

double jointDelta(const LegState& a, const LegState& b) {
    return std::hypot(a.joint_state[0].pos_rad.value - b.joint_state[0].pos_rad.value,
                      a.joint_state[1].pos_rad.value - b.joint_state[1].pos_rad.value) +
           std::abs(a.joint_state[2].pos_rad.value - b.joint_state[2].pos_rad.value);
}

std::optional<RateFeasibleSwing> fitSwingToBodyLanding(const LegState& start,
                                                       const LegGeometry& geo, const Vec3& land_body,
                                                       double lift_clearance_m, double slot_s,
                                                       double command_dt_s) {
    const Vec3 start_body = LegFK{}.footInBodyFrame(start, geo).pos_body_m;
    const Vec3 apex{0.5 * (start_body.x + land_body.x), 0.5 * (start_body.y + land_body.y),
                    0.5 * (start_body.z + land_body.z) + lift_clearance_m};
    const auto lift = LegIK::solveReachableFoot(FootTarget{apex}, geo);
    const auto landing = LegIK::solveReachableFoot(FootTarget{land_body}, geo);
    if (!lift || !landing) {
        return std::nullopt;
    }
    return fitRateFeasibleSwing(start, *lift, *landing, geo, slot_s, command_dt_s, 1.0);
}

// Host/component coverage only: planner picks a meaningfully different reachable
// WAVE foothold, books it, retargets, commits, and proves loaded contact with
// injected contact samples. Does not exercise the full controller release path.
void testHostWaveAlternateFootholdCoverage() {
    using StepOutcome = WaveStepExecutor::Outcome;
    using Handoff = MeasuredHandoffCoordinator;

    constexpr double kDt = 0.005;
    // Seed sits outside the planning annulus; rate-fit still closes near 0.30 s.
    constexpr double kSlotS = 0.300;
    constexpr double kSeedOutwardM = 0.030;
    constexpr std::uint64_t kStart = 1'000'000;
    const double confirm = WaveStepExecutor::landingConfirmationReserveS(kDt);

    const HexapodGeometry geometry = defaultHexapodGeometry();
    auto fixture = body_foothold::makeFixture(FixtureId::PositiveSupportedReturn);
    body_foothold::alignFixtureToGeometry(fixture, geometry);
    const Vec3 aligned = fixture.request.nominal_touchdown_world;
    // Seed the exchange landing outside the annulus so evaluate() must pick a
    // reachable ±15 mm neighbor instead of the fitted plant.
    fixture.request.nominal_touchdown_world = {aligned.x + kSeedOutwardM, aligned.y, 0.0};
    const Vec3 seed = fixture.request.nominal_touchdown_world;

    const SupportExchangePose pose{
        fixture.snapshot.body_position_world,
        EulerAnglesRad3{fixture.snapshot.body_rpy_rad.x, fixture.snapshot.body_rpy_rad.y,
                        fixture.snapshot.body_rpy_rad.z},
        {},
        {},
    };
    const int donor = fixture.request.donor;
    const auto& geo = geometry.legGeometry[static_cast<std::size_t>(donor)];
    const Vec3 seed_body = pose.toBody(seed, 0.0);
    check(!foot_reachability::footInReachAnnulus(geo, seed_body),
          "deterministic seed must sit outside the planning annulus");

    const auto decision =
        body_foothold::evaluate(fixture.snapshot, fixture.request, &geometry);
    check(decision.kind == DecisionKind::Feasible && decision.proposal &&
              decision.proposal->used_rate_fit,
          "planner must return a rate-feasible alternate foothold");
    const Vec3 selected = decision.proposal->touchdown_world;
    const double selected_shift = std::hypot(selected.x - seed.x, selected.y - seed.y);
    check(selected_shift > 0.010,
          "selected foothold must differ from the seed by more than 10 mm");
    check(foot_reachability::footInReachAnnulus(geo, pose.toBody(selected, 0.0)),
          "selected foothold must be reachable");
    check(std::isfinite(decision.proposal->polygon_clearance_m) &&
              decision.proposal->polygon_clearance_m >= fixture.request.margin_m,
          "selected foothold must keep support clearance");

    const LegState start = jointsFromVec3(
        fixture.snapshot.legs[static_cast<std::size_t>(donor)].issued_joints_rad);
    const auto baseline =
        fitSwingToBodyLanding(start, geo, seed_body, fixture.request.lift_clearance_m, kSlotS, kDt);
    check(baseline.has_value(), "planner-off baseline swing must still rate-fit to the seed");

    // --- Planner off: same initial state, commit the seed landing unchanged ---
    WaveStepExecutor off_step;
    check(off_step.commit(donor, kStart + 15'000, 11, true, *baseline, 0.0, true, 0.0, confirm),
          "planner-off path commits the seed swing");
    const LegState off_mid = off_step.sample(kStart + 15'000 + 100'000, 0.0);
    const LegState off_land = off_step.landing();
    // Consecutive sample IDs: two clear ticks prove airborne, then two loaded
    // contact ticks after arrival close Landed inside duration+confirm.
    check(off_step.observe(kStart + 40'000, 12, true, false, 0.008) == StepOutcome::Running &&
              off_step.observe(kStart + 45'000, 13, true, false, 0.008) == StepOutcome::Running &&
              off_step.observe(kStart + 320'000, 14, true, true, 0.0, true) == StepOutcome::Running &&
              off_step.observe(kStart + 325'000, 15, true, true, 0.0, true) == StepOutcome::Landed,
          "planner-off path proves loaded contact inside the original deadline");

    // --- Planner on: book → release retarget → commit → issued motion → touchdown ---
    Handoff owner;
    Handoff::Request book{};
    book.donor = donor;
    book.support_mask = fixture.request.receiving_mask;
    book.window = {kStart, kStart + 10'000, kStart + 400'000, 0.080};
    book.max_feedback_gap_us = 10'000;
    book.booked_demand = {0.10, 0.0, 0.0, true};
    book.booked_path.valid = true;
    book.booked_path.acquisition_sample_id = fixture.snapshot.sample_id;
    book.booked_path.acquisition_us = kStart;
    book.booked_path.margin_m = fixture.request.margin_m;
    book.booked_path.inset_m = fixture.request.inset_m;
    book.booked_path.planner_published = true;
    book.booked_path.planner_feasible = true;
    book.booked_path.planner_binding = static_cast<int>(decision.binding);
    book.booked_path.planner_body_path = static_cast<int>(decision.proposal->body_path);
    book.booked_path.planner_sample_id = fixture.snapshot.sample_id;
    book.booked_path.donor_touchdown_world = selected;
    book.booked_path.planner_fitted_arrival_s = decision.proposal->fitted_arrival_s;
    book.booked_path.planner_fitted_duration_s = decision.proposal->fitted_duration_s;
    book.booked_path.planner_support_reserve_s = decision.proposal->support_reserve_s;
    book.booked_path.planner_reach_reserve_m = decision.proposal->reach_reserve_m;
    for (int leg = 0; leg < body_foothold::kNumLegs; ++leg) {
        if ((book.support_mask & (1u << leg)) == 0) {
            continue;
        }
        book.booked_path.receiver_world[static_cast<std::size_t>(leg)] =
            fixture.snapshot.legs[static_cast<std::size_t>(leg)].stance_anchor_world;
    }
    check(owner.book(book), "planner-on path books the alternate foothold");

    // Forecast must cover fitted swing + window landing grace before release.
    Handoff::Feedback proof{10, kStart + 10'000, book.support_mask, true, true,
                            Handoff::SupportProof{book.support_mask,
                                                  {.500, WaveSupportForecast::Limit::None}},
                            kSlotS};
    check(owner.update(kStart + 10'000, true, proof).state == Handoff::State::Preparing,
          "first proved sample prepares the booked exchange");
    proof.sample_id = 11;
    proof.measured_us = kStart + 15'000;
    check(owner.update(kStart + 15'000, true, proof).action == Handoff::Action::Release,
          "second proved sample releases the booked exchange");

    const auto* active = owner.activeRequest();
    check(active && active->booked_path.planner_feasible && active->booked_path.donor_touchdown_world,
          "active book carries the feasible planner touchdown");
    const Vec3 land_body = pose.toBody(*active->booked_path.donor_touchdown_world, 0.0);
    auto applied = body_foothold::tryRetargetSwingTouchdown(*baseline, geo, land_body, kDt, 1.0);
    check(applied.has_value(), "release retarget must accept the booked alternate");
    const Vec3 baseline_xy = LegFK{}.footInBodyFrame(baseline->landing, geo).pos_body_m;
    const Vec3 applied_xy = LegFK{}.footInBodyFrame(applied->landing, geo).pos_body_m;
    const double applied_shift =
        std::hypot(applied_xy.x - baseline_xy.x, applied_xy.y - baseline_xy.y);
    check(applied_shift > 0.010, "applied swing landing must move by more than 10 mm");
    check(applied->duration_s + confirm <=
              (book.window.deadline_us - (kStart + 15'000)) * 1e-6 + 1e-12,
          "retargeted motion plus cadence confirm must fit the original deadline");

    WaveStepExecutor on_step;
    check(on_step.commit(donor, kStart + 15'000, 11, true, *applied, 0.0, true, 0.0, confirm),
          "planner-on path commits the retargeted swing");
    check(owner.acknowledgeCommit(kStart + 15'000), "owner acknowledges the executor commit");

    const LegState on_mid = on_step.sample(kStart + 15'000 + 100'000, 0.0);
    const LegState on_land = on_step.landing();
    check(jointDelta(on_mid, off_mid) > 1e-3 || jointDelta(on_land, off_land) > 1e-3,
          "issued mid-swing or landing joints must differ with planner on");
    check(on_step.observe(kStart + 40'000, 12, true, false, 0.008) == StepOutcome::Running &&
              on_step.observe(kStart + 45'000, 13, true, false, 0.008) == StepOutcome::Running &&
              on_step.observe(kStart + 320'000, 14, true, true, 0.0, true) == StepOutcome::Running &&
              on_step.observe(kStart + 325'000, 15, true, true, 0.0, true) == StepOutcome::Landed,
          "planner-on path proves loaded contact inside the original deadline");
    check(owner.finish(Handoff::Terminal::Landed).state == Handoff::State::Landed,
          "owner closes on the measured touchdown");

    // --- Deliberate refusal: inadmissible alternate must not apply ---
    const Vec3 far_body{seed_body.x + 0.050, seed_body.y, seed_body.z};
    check(!body_foothold::tryRetargetSwingTouchdown(*baseline, geo, far_body, kDt, 1.0),
          "touchdown beyond the live apply budget must refuse");
    // Reach-inadmissible: far lateral point that IK cannot close inside the budget.
    const Vec3 unreachable_body{seed_body.x + 0.080, seed_body.y + 0.080, seed_body.z};
    check(!body_foothold::tryRetargetSwingTouchdown(*baseline, geo, unreachable_body, kDt, 1.0),
          "unreachable alternate must refuse without silent apply");
    WaveStepExecutor refused_step;
    check(refused_step.commit(donor, kStart + 15'000, 11, true, *baseline, 0.0, true, 0.0, confirm),
          "refusal keeps the original swing available to commit");
    check(jointDelta(refused_step.landing(), off_land) < 1e-9,
          "refusal must preserve the planner-off landing joints");
}

void testOwnerDeadlineMatchesControllerAndScorer() {
    // Tip regression: slot 165 ms + expanded 60 ms window exceeds the original
    // 215 ms owner budget from release; 50 ms grace still fits.
    check(body_foothold::fitsOwnerDeadline(0.165, 0.050, 0.215),
          "original owner grace must fit the release budget");
    check(!body_foothold::fitsOwnerDeadline(0.165, 0.060, 0.215),
          "expanded landing window past owner must refuse");
    check(!body_foothold::fitsOwnerDeadline(0.165, 0.050, 0.0),
          "missing owner remain must refuse");

}

void testReleaseCommitScreenUsesClearanceAndFollowing() {
    auto fixture = body_foothold::makeFixture(body_foothold::FixtureId::DiagonalPassingReference);
    const HexapodGeometry geometry = defaultHexapodGeometry();
    body_foothold::alignFixtureToGeometry(fixture, geometry);
    // Release screens keep measured motion; start from a still body so the
    // aligned fixture matches the book-time still screen.
    fixture.snapshot.body_twist_world_mps = {};
    fixture.snapshot.body_yaw_rate_radps = 0.0;
    const auto decision =
        body_foothold::evaluate(fixture.snapshot, fixture.request, &geometry);
    check(decision.kind == body_foothold::DecisionKind::Feasible && decision.proposal,
          "aligned fixture must yield a feasible touchdown to screen");
    const auto ok = body_foothold::screenReleaseCommitTarget(
        fixture.snapshot, fixture.request, geometry, decision.proposal->touchdown_world,
        fixture.request.confirm_by_s);
    check(ok.ok && ok.binding == body_foothold::BindingConstraint::None,
          "exact feasible commit target must pass release screen");
    check(std::isfinite(ok.polygon_clearance_m) && ok.polygon_clearance_m >= 0.0,
          "release screen must report polygon clearance");
    check(std::isfinite(ok.following_support_s) &&
              ok.following_support_s >= fixture.request.min_following_support_s - 1e-12,
          "release screen must keep following support");

    // Far outward point should fail reach or clearance rather than silently pass.
    Vec3 far = decision.proposal->touchdown_world;
    far.x += 0.120;
    const auto bad = body_foothold::screenReleaseCommitTarget(
        fixture.snapshot, fixture.request, geometry, far, fixture.request.confirm_by_s);
    check(!bad.ok, "inadmissible commit target must fail the release screen");

    // With forward travel, the same point may lose following support — the
    // release screen must observe measured motion rather than always holding still.
    fixture.snapshot.body_twist_world_mps = {0.080, 0.0, 0.0};
    const auto moving = body_foothold::screenReleaseCommitTarget(
        fixture.snapshot, fixture.request, geometry, decision.proposal->touchdown_world,
        fixture.request.confirm_by_s);
    check(std::isfinite(moving.following_support_s) || !moving.ok,
          "motion-aware release screen must report following support or bind");
}

}  // namespace

int main() {
    testWaveBookingTiming();
    testWavePathRefit();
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
    testHostWaveAlternateFootholdCoverage();
    testOwnerDeadlineMatchesControllerAndScorer();
    testReleaseCommitScreenUsesClearanceAndFollowing();
    std::cout << "ok\n";
    return EXIT_SUCCESS;
}
