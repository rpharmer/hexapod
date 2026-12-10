#include "support_exchange_preview.hpp"

#include "foot_reachability.hpp"
#include "geometry_config.hpp"
#include "ground_recovery_descent.hpp"
#include "leg_fk.hpp"
#include "leg_ik.hpp"
#include "rate_feasible_swing.hpp"
#include "support_assessment.hpp"
#include "twist_field.hpp"
#include "wave_step_executor.hpp"
#include "wave_swing_execution.hpp"

#include <cmath>
#include <cstdlib>
#include <numeric>
#include <iostream>
#include <limits>

namespace {

bool near(double a, double b) {
    return std::abs(a - b) < 1e-8;
}

int fail(const char* reason) {
    std::cerr << "FAIL: " << reason << '\n';
    return EXIT_FAILURE;
}

int testWaveApproach(const HexapodGeometry& geometry) {
    using Limit = WaveApproachPlan::Limit;
    WaveApproachRequest request;
    request.brake = {{0.0, 0.0, .12}, {}, {.01, 0.0, 0.0}, {}, .08};
    request.donor = 4;
    request.dt_s = .005;
    request.remaining_s = .25;
    request.rate_scale = 1.0;
    request.margin_m = .008;
    request.inset_m = .002;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const auto& geo = geometry.legGeometry[leg];
        const auto& hip = geo.bodyCoxaOffset;
        const double radius = std::hypot(hip.x, hip.y);
        const Vec3 toe{hip.x * (1 + .11 / radius), hip.y * (1 + .11 / radius), -.12};
        const auto q = LegIK::solveReachableFoot(FootTarget{toe}, geo);
        if (!q) return fail("approach fixture must start with a reachable stance");
        request.plants[leg] = WaveApproachFoot{*q, *q, request.brake.toWorld(toe, 0.0)};
        request.stance_mask |= 1u << leg;
    }
    request.touchdown_world = request.plants[request.donor]->planted_world;
    const unsigned receiver_mask = (1u << 1) | (1u << 2) | (1u << 5);
    request.loaded_triangles = std::uint64_t{1} << receiver_mask;
    const auto loaded = planWaveApproach(request, geometry);
    if (loaded.limit != Limit::DonorLoad || loaded.brake_mask != receiver_mask || loaded.swing) {
        return fail("a loaded donor must keep a checked stance on the same brake path");
    }
    request.donor_unloaded = true;
    const auto release = planWaveApproach(request, geometry);
    if (release.limit != Limit::None || !release.swing || release.flight_mask != receiver_mask ||
        !release.swing->world_departure ||
        !near(release.swing->duration_s + WaveStepExecutor::landingConfirmationReserveS(request.dt_s),
              request.remaining_s)) {
        return fail("an unloaded donor needs a continuous swing and confirmation inside its original slot");
    }
    for (int joint = 0; joint < kJointsPerLeg; ++joint) {
        if (!near(release.swing->start.joint_state[joint].pos_rad.value,
                  request.plants[request.donor]->issued.joint_state[joint].pos_rad.value)) {
            return fail("approach swing must start from issued joints");
        }
    }
    auto donor_in_triangle = request;
    constexpr auto donor_triangle = (1u << 0) | (1u << 3) | (1u << 4);
    donor_in_triangle.loaded_triangles = std::uint64_t{1} << donor_triangle;
    const auto donor_supported = planWaveApproach(donor_in_triangle, geometry);
    if (donor_supported.brake_mask != donor_triangle || donor_supported.swing) {
        return fail("a triangle including the donor can support braking but cannot support its flight");
    }
    auto second_flight = request;
    second_flight.stance_mask &= ~(1u << 3);
    second_flight.flight_in_progress = true;
    const auto occupied = planWaveApproach(second_flight, geometry);
    if (occupied.limit != Limit::FlightInProgress || occupied.brake_mask != receiver_mask ||
        occupied.swing) {
        return fail("hold support for an existing flight without booking a competing departure");
    }
    second_flight.flight_in_progress = false;
    second_flight.stance_mask &= ~(1u << 2);
    if (planWaveApproach(second_flight, geometry).limit != Limit::FlightSupport) {
        return fail("an airborne foot cannot be a receiving anchor");
    }
    auto missing_evidence = request;
    missing_evidence.plants[2].reset();
    if (planWaveApproach(missing_evidence, geometry).limit != Limit::FlightSupport) {
        return fail("the fit cannot credit a receiver without matched measured and issued state");
    }
    auto no_load = request;
    no_load.loaded_triangles = 0;
    if (planWaveApproach(no_load, geometry).limit != Limit::FlightSupport) {
        return fail("a stale loaded triangle must not qualify from geometry alone");
    }
    auto too_fast = request;
    too_fast.brake.velocity_world = {1.0, 0.0, 0.0};
    if (planWaveApproach(too_fast, geometry).swing) {
        return fail("body travel that exhausts stance reach must reject the same swing");
    }
    request.remaining_s = .035;
    const auto spent = planWaveApproach(request, geometry);
    if (spent.limit != Limit::Window || spent.brake_mask != receiver_mask || spent.swing) {
        return fail("a spent swing slot must still report its checked fixed-stance continuation");
    }
    return EXIT_SUCCESS;
}

int testInheritedApproachReturn(const HexapodGeometry& geometry) {
    constexpr auto now_us = 1'000'000u;
    constexpr double dt_s = .005;
    constexpr double remaining_s = .15;
    constexpr double confirm_s = 2 * dt_s;
    constexpr int leg = 2;
    const auto& geo = geometry.legGeometry[leg];
    const SupportExchangePose brake{{0.0, 0.0, .14}, {}, {.02, .0, 0.0}, {}, .08};
    const auto issued = LegIK::solveReachableFoot(FootTarget{{.01, .19, -.125}}, geo);
    if (!issued) return fail("approach return fixture must be reachable");
    const auto plan = fitWaveApproachReturn(brake, geo, *issued, 0.0, remaining_s, dt_s, 1.0);
    if (!plan || !plan->world_departure ||
        !near(plan->duration_s + confirm_s, remaining_s) ||
        !(plan->arrival_s < plan->duration_s - dt_s) || plan->lift_s != 0.0 ||
        plan->descent_start_s != 0.0 ||
        fitWaveApproachReturn(brake, geo, *issued, 0.0, .015, dt_s, 1.0)) {
        return fail("inherited return must fit descent and proof inside the existing deadline");
    }

    WaveStepExecutor executor;
    WaveStepExecutor::SupportReservation support;
    support.primary_mask = 49;
    support.standby_mask = (1u << 1) | (1u << 3);
    support.requires_plane_clearance = true;
    support.accept_fixed_xy_touchdown = true;
    const auto deadline = now_us + static_cast<std::uint64_t>(remaining_s * 1e6);
    const auto adopt = [&](bool flight, std::uint64_t bound) {
        return executor.adoptGroundReturn(leg, now_us, 10, flight, bound, *plan,
                                         0.0, confirm_s, support);
    };
    if (adopt(false, deadline) || adopt(true, deadline - 1) || !adopt(true, deadline)) {
        return fail("adoption must require physical flight proof and honor the absolute deadline");
    }
    const auto at_start = executor.worldTarget(now_us, 0.0);
    if (!at_start || vecNorm(*at_start - plan->world_departure->start_world) > 1e-9 ||
        executor.stagedDeparture()) return fail("adoption must preserve the issued start and skip lift");

    WaveStepExecutor::SupportSample receivers{true};
    const auto first = executor.observe(now_us + 15'000, 13, true, false, .01, false, false, receivers);
    const auto contact = executor.observe(now_us + 20'000, 14, true, true, 0.0, false, false, receivers);
    const auto loaded = executor.observe(now_us + 25'000, 15, true, true, 0.0, true, false, receivers);
    const auto landed = executor.observe(now_us + 30'000, 16, true, true, 0.0, true, false, receivers);
    using Outcome = WaveStepExecutor::Outcome;
    if (first != Outcome::Running || contact != Outcome::Running || loaded != Outcome::Running ||
        landed != Outcome::Landed || executor.takeLastOutcome() != Outcome::Landed ||
        executor.takeLastOutcome()) {
        return fail("only consecutive loaded contact completes the inherited return exactly once");
    }
    return EXIT_SUCCESS;
}

int testWorldSwingPlantTiming(const HexapodGeometry& geometry) {
    constexpr double dt_s = .005;
    constexpr double grace_s = .080;
    const SupportExchangePose moving{{0.0, 0.0, .14}, {}, {.015, 0.0, 0.0}, {}, .08};
    const auto& geo = geometry.legGeometry[2];
    const Vec3 foot_body{.01, .19, -.125};
    const auto issued = LegIK::solveReachableFoot(FootTarget{foot_body}, geo);
    if (!issued) return fail("response fixture must start within reach");

    const auto planned = fitWaveApproachReturn(moving, geo, *issued, 0.0, .30, dt_s, 1.0);
    if (!planned) return fail("response fixture requires a rate-feasible return");
    const auto from_rest = forecastWorldSwingTiming(*planned, moving, geo, *issued, 0.0, dt_s, 2 * dt_s, true);
    auto rising = *issued;
    rising.joint_state[FEMUR].vel_radps.value = 4.0;
    const auto from_rise = forecastWorldSwingTiming(*planned, moving, geo, rising, 0.0, dt_s, 2 * dt_s, true);
    if (!from_rest || !from_rest->fits() || !from_rise ||
        !(from_rise->peak_clearance_m > from_rest->peak_clearance_m)) {
        return fail("response screen must use measured upward joint velocity");
    }
    auto fast_deadline = *planned;
    if (from_rest->plane_band_s) {
        fast_deadline.duration_s = std::max(planned->arrival_s, *from_rest->plane_band_s - dt_s);
    }
    const auto too_late = forecastWorldSwingTiming(fast_deadline, moving, geo, *issued,
                                                  0.0, dt_s, 2 * dt_s, true);
    if (!too_late || too_late->fits()) {
        return fail("arrival must leave time for two further contact samples");
    }
    auto invalid = *issued;
    invalid.joint_state[FEMUR].vel_radps.value = std::numeric_limits<double>::quiet_NaN();
    if (forecastWorldSwingTiming(*planned, moving, geo, invalid, 0.0, dt_s, 2 * dt_s, true)) {
        return fail("the fit cannot substitute issued velocity for a missing measured rate");
    }

    const Vec3 ground = moving.toWorld(foot_body, 0.0);
    const auto departure = fitWaveWorldDeparture(moving, geo, *issued, *issued, ground,
        .40, grace_s, dt_s, 1.0, {.reserve_plant_timing = true});
    if (!departure || !near(departure->duration_s, .40) ||
        !(departure->arrival_s < departure->duration_s - dt_s)) {
        return fail("plant-aware fitting must reserve earlier landing inside the original slot");
    }
    const auto preflight = forecastWorldSwingTiming(*departure, moving, geo, *issued, ground.z,
                                                  dt_s, grace_s);
    if (!preflight || !preflight->fits() || !preflight->clear_s || !preflight->plane_band_s ||
        !(*preflight->clear_s < *preflight->plane_band_s)) {
        return fail("departure forecast must leave room for clearance, landing and confirmation");
    }
    return EXIT_SUCCESS;
}

int testAlternateSupportPreparation(const HexapodGeometry& geometry) {
    WaveAlternateSupportRequest request;
    request.pose = {{0.0, 0.0, .12}, {}, {}, {}};
    request.primary_mask = (1u << 0) | (1u << 3) | (1u << 4);
    request.replace_leg = 0;
    request.eligible_mask = request.primary_mask | (1u << 2) | (1u << 5);
    request.margin_m = .008;
    request.inset_m = .002;
    request.preparation_s = .2;
    request.dt_s = .005;
    request.rate_scale = 1.0;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const auto& geo = geometry.legGeometry[leg];
        const auto hip = geo.bodyCoxaOffset;
        const double radius = std::hypot(hip.x, hip.y);
        const Vec3 toe{hip.x * (1 + .11 / radius), hip.y * (1 + .11 / radius), -.12};
        const auto q = LegIK::solveReachableFoot(FootTarget{toe}, geo);
        if (!q) return fail("alternate support fixture must start with a reachable stance");
        request.feet[leg] = WaveApproachFoot{*q, *q, request.pose.toWorld(toe, 0.0)};
    }

    const auto plan = planWaveAlternateSupport(request, geometry);
    if (!plan.backup_mask || (plan.backup_mask & 1u) || !plan.preparation_fits ||
        !near(plan.body_shift_world.x, -.010) || !near(plan.body_shift_world.y, 0.0) ||
        !near(plan.body_shift_world.z, 0.0)) {
        return fail("plan must fit the minimum shift into both inset triangles without the limiting foot");
    }
    auto swept = request;
    swept.supported_s = .200;
    swept.clearance_reserve_m = .002;
    swept.pose.velocity_world = {.020, 0.0, 0.0};
    const auto corridor = planWaveAlternateSupport(swept, geometry);
    if (!corridor.preparation_fits || corridor.backup_mask != plan.backup_mask ||
        !near(corridor.body_shift_world.x, -.016) || !near(corridor.body_shift_world.y, 0.0)) {
        return fail("the alternate needs reserve for the outward drift through touchdown");
    }
    swept.pose.velocity_world.z = .60;
    const auto outward = planWaveAlternateSupport(swept, geometry);
    if (outward.preparation_fits || outward.limit != WaveAlternateSupportPlan::Limit::Reach) {
        return fail("a feasible overlap cannot authorize a post-preparation path beyond joint reach");
    }

    auto no_time = request;
    no_time.preparation_s = request.dt_s;
    const auto infeasible = planWaveAlternateSupport(no_time, geometry);
    if (infeasible.preparation_fits || !infeasible.backup_mask ||
        !near(infeasible.body_shift_world.x, plan.body_shift_world.x)) {
        return fail("geometric overlap alone cannot certify joint travel within the time budget");
    }
    auto no_backup = request;
    no_backup.eligible_mask = request.primary_mask;
    if (planWaveAlternateSupport(no_backup, geometry).backup_mask) {
        return fail("the primary triangle cannot count as its own replacement");
    }
    return EXIT_SUCCESS;
}

int testAlternateSupportHeightAllowance(const HexapodGeometry& geometry) {
    // First checked stance after the outgoing TRIPOD feet returned in
    // the repeated-diagonal replay. R3 is extended at its issued anchor.
    struct Foot {
        int leg;
        std::array<double, 3> issued_rad;
        Vec3 measured_body_m;
    };
    const std::array<Foot, 5> feet{{
        {0, {0.157559324, 0.086101273, 0.968851621}, {0.182855905, 0.125636852, -0.134904967}},
        {2, {0.121247723, 0.355829541, 0.468851621}, {0.006006121, 0.218983727, -0.130785935}},
        {3, {0.181328565, -0.350222136, -0.500108604}, {-0.016846919, -0.196049737, -0.129885293}},
        {4, {0.162888757, 0.320485243, 0.535527181}, {-0.172528523, 0.152717674, -0.126986597}},
        {5, {0.338995290, -0.544946297, -0.180548489}, {-0.194208420, -0.083893502, -0.126104657}}
    }};
    WaveAlternateSupportRequest request;
    request.pose = {{0.0, 0.0, .149010008}, {0.001552164, -0.021313742, 0.330478083}, {}, {}};
    request.primary_mask = 25;
    request.eligible_mask = 61;
    request.replace_leg = 0;
    request.margin_m = .008 + .04 * std::hypot(request.pose.orientation.x, request.pose.orientation.y);
    request.inset_m = .002;
    request.preparation_s = .36;
    request.dt_s = .005;
    request.rate_scale = 1.0;
    for (const auto& foot : feet) {
        const auto& geo = geometry.legGeometry[foot.leg];
        LegState issued;
        for (int joint = 0; joint < kJointsPerLeg; ++joint) {
            issued.joint_state[joint].pos_rad = AngleRad{foot.issued_rad[joint]};
        }
        const auto measured = LegIK::solveReachableFoot(FootTarget{foot.measured_body_m}, geo);
        if (!measured) return fail("measured entry foothold must be reachable");
        request.feet[foot.leg] = WaveApproachFoot{issued, *measured,
            request.pose.toWorld(foot.measured_body_m, 0.0)};
    }
    const auto planar = planWaveAlternateSupport(request, geometry);
    if (planar.preparation_fits || planar.backup_mask != 44 || planar.limiting_leg != 0 ||
        planar.limit != WaveAlternateSupportPlan::Limit::Reach) {
        return fail("the planar transfer must refuse the extended primary foot");
    }
    request.maximum_body_drop_m = foot_reachability::kPlanningInsetM;
    const auto lowered = planWaveAlternateSupport(request, geometry);
    if (!lowered.preparation_fits || lowered.backup_mask != planar.backup_mask ||
        !near(lowered.body_shift_world.x, planar.body_shift_world.x) ||
        !near(lowered.body_shift_world.y, planar.body_shift_world.y) ||
        !near(lowered.body_shift_world.z, -request.maximum_body_drop_m)) {
        return fail("the bounded drop must fit the same planar overlap");
    }
    return EXIT_SUCCESS;
}

int testPreparedSupportProjection(const HexapodGeometry& geometry) {
    // R2, L2 and L1 in the booked L3 exchange. The stance is inside
    // the gravity-plane hull and outside the body-plane hull.
    const SupportExchangePose measured{{0.0, 0.0, .143}, {.044151082, -.065063956, .228342714}, {}, {}};
    const std::array legs{2, 3, 5};
    const std::array<Vec3, 3> feet{{
        {-.002344071, .214467686, -.133492156},
        {.014684709, -.200765380, -.115396835},
        {-.174936594, -.107107510, -.106816954},
    }};
    std::array<Vec3, 3> anchors{};
    for (std::size_t i = 0; i < legs.size(); ++i) anchors[i] = measured.toWorld(feet[i], 0.0);
    const double margin = .008 + .04 * std::hypot(measured.orientation.x, measured.orientation.y);
    const auto body = forecastWaveSupport(measured, geometry.legGeometry, legs, anchors, {}, .200, margin, .002);
    const auto gravity = forecastWaveSupport(measured, geometry.legGeometry, legs, anchors, {}, .200, margin, .002,
        0.0, WaveSupportProjection::GravityPlane);
    if (body.limit != WaveSupportForecast::Limit::Margin || !near(gravity.duration_s, .200)) {
        return fail("the prepared forecast must agree with gravity-plane support at nonzero tilt");
    }

    auto rising = measured;
    rising.velocity_world.z = .60;
    const auto reach = forecastWaveSupport(rising, geometry.legGeometry, legs, anchors, {}, .200, margin, .002,
        0.0, WaveSupportProjection::GravityPlane);
    if (reach.limit != WaveSupportForecast::Limit::ReachInset || !(reach.duration_s < .200)) {
        return fail("gravity-plane support still requires leg reach at the predicted body pose");
    }
    return EXIT_SUCCESS;
}

int testFixedFootTravel(const HexapodGeometry& geometry) {
    const auto& leg = geometry.legGeometry[2];
    const SupportExchangePose stand{{0.2, -0.1, .14}, {.06, -.08, .30}, {}, {}};
    const Vec3 foot_body{-.05, .18, -.11};
    const auto joints = LegIK::solveReachableFoot(FootTarget{foot_body}, leg);
    if (!joints) return fail("fixed-foot fixture must start within reach");
    auto issued = *joints;
    issued.joint_state[TIBIA].pos_rad.value += .025;
    const Vec3 anchor = stand.toWorld(foot_body, 0.0);
    const auto stationary = forecastFixedFootTravel(stand, leg, issued, anchor, .042, .005, 1.0);
    if (!stationary || !near(stationary->reachable_s, .042) || !near(stationary->peak_rate_fraction, 0.0) ||
        !(stationary->initial_alignment_s > 0.0) || stationary->first_over_rate_s) {
        return fail("stationary anchor keeps its issued alignment cost separate from stance rate");
    }

    auto moving = stand;
    moving.velocity_world = {0.0, .15, .02};
    const auto limited_rate = forecastFixedFootTravel(moving, leg, issued, anchor, .042, .005, .01);
    if (!limited_rate || !near(limited_rate->reachable_s, .042) ||
        !(limited_rate->peak_rate_fraction > 1.0) || !limited_rate->first_over_rate_s) {
        return fail("reachable anchor path can still exceed the directional joint-rate envelope");
    }
    auto rising = stand;
    rising.velocity_world.z = .40;
    const auto overreach = forecastFixedFootTravel(rising, leg, issued, anchor, 1.0, .005, 1.0);
    if (!overreach || !(overreach->reachable_s < 1.0) ||
        forecastFixedFootTravel(moving, leg, issued, anchor, .1, 0.0, 1.0)) {
        return fail("forecast must stop at the first unreachable sample and reject an invalid cadence");
    }
    return EXIT_SUCCESS;
}

int testGroundRecoveryDescent(const HexapodGeometry& geometry) {
    // An interrupted lift recovers vertically in world coordinates, even when
    // the body is tilted and the last issued joints differ from observation.
    const SupportExchangePose recovery_pose{{.2, -.1, .14}, {.06, -.08, .31}, {}, {}};
    const auto& recovery_leg = geometry.legGeometry[5];
    const Vec3 recovery_ground = recovery_pose.toWorld({-.141518, -.125350, -.109591}, 0.0);
    const auto recovery_measured = LegIK::solveReachableFoot(
        FootTarget{recovery_pose.toBody(recovery_ground + Vec3{0, 0, .012}, 0.0)}, recovery_leg);
    if (!recovery_measured) return fail("recovery fixture's measured toe must be reachable");
    auto recovery_issued = *recovery_measured;
    recovery_issued.joint_state[COXA].pos_rad.value += .015;
    const auto descent = fitGroundRecoveryDescent(recovery_pose, recovery_leg, recovery_issued,
        *recovery_measured, recovery_ground.z, .250, .005, 1.0);
    if (!descent || !(descent->arrival_s < .250) ||
        descent->start.joint_state[COXA].pos_rad.value != recovery_issued.joint_state[COXA].pos_rad.value) {
        return fail("recovery must fit from the last issued joints within the remaining slot");
    }
    const Vec3 landed = recovery_pose.toWorld(
        LegFK{}.footInBodyFrame(descent->landing, recovery_leg).pos_body_m, 0.0);
    if (!near(landed.x, recovery_ground.x) || !near(landed.y, recovery_ground.y) ||
        !near(landed.z, recovery_ground.z)) {
        return fail("recovery must target the measured toe's horizontal location at ground height");
    }
    if (fitGroundRecoveryDescent(recovery_pose, recovery_leg, recovery_issued,
            *recovery_measured, recovery_ground.z, .005, .005, 1.0) ||
        fitGroundRecoveryDescent(recovery_pose, recovery_leg, recovery_issued,
            *recovery_measured, recovery_ground.z + .020, .250, .005, 1.0)) {
        return fail("recovery must reject expired slots and upward targets");
    }
    return EXIT_SUCCESS;
}

// HLC-41/42: real fitter closes rate-feasible descent and completes handback.
int testLiveWaveFitterWithinCadenceBudget(const HexapodGeometry& geometry) {
    using StepOutcome = WaveStepExecutor::Outcome;
    constexpr double kDt = 0.005;
    constexpr double kBudget = 0.040;
    const double confirm = WaveStepExecutor::landingConfirmationReserveS(kDt);
    const double motion_budget_s = kBudget - confirm;
    if (!(std::abs(confirm - 0.010) < 1e-12) || !(std::abs(motion_budget_s - 0.030) < 1e-12)) {
        return fail("cadence confirm must leave a 30 ms motion budget inside 40 ms");
    }

    const SupportExchangePose pose{{0.20, -0.10, 0.14}, {}, {}, {}};
    const auto& leg = geometry.legGeometry[2];
    const Vec3 ground_body{-0.05, 0.18, -0.11};
    const Vec3 ground_world = pose.toWorld(ground_body, 0.0);

    // HLC-42: 6 mm above ground in 30 ms would need ~1.5× vmax if compressed —
    // refuse rather than accept an over-rate plan.
    {
        const auto measured_hi = LegIK::solveReachableFoot(
            FootTarget{pose.toBody(ground_world + Vec3{0, 0, 0.006}, 0.0)}, leg);
        if (!measured_hi) return fail("6 mm measured toe must be reachable");
        auto issued_hi = *measured_hi;
        issued_hi.joint_state[COXA].pos_rad.value += 0.008;
        if (fitGroundRecoveryDescent(pose, leg, issued_hi, *measured_hi, ground_world.z,
                                     motion_budget_s, kDt, 1.0)) {
            return fail("6 mm / 30 ms recovery must refuse rather than exceed joint rate");
        }
    }

    // ~3 mm gap: peak-slope Smoothstep fits inside 30 ms at configured vmax.
    const auto measured = LegIK::solveReachableFoot(
        FootTarget{pose.toBody(ground_world + Vec3{0, 0, 0.003}, 0.0)}, leg);
    if (!measured) return fail("captured measured toe must be reachable");
    auto issued = *measured;
    issued.joint_state[COXA].pos_rad.value += 0.008;

    const auto ground_landing =
        LegIK::solveReachableFoot(FootTarget{pose.toBody(ground_world, 0.0)}, leg);
    if (!ground_landing) return fail("ground landing must be reachable");
    if (fitRateFeasibleSwing(issued, issued, *ground_landing, leg, motion_budget_s, kDt, 1.0,
                             SwingJointProfile::TrapezoidalVelocity, true)) {
        return fail("trapezoidal floors must still refuse a 30 ms recovery slot");
    }

    const auto recovery = fitGroundRecoveryDescent(pose, leg, issued, *measured, ground_world.z,
                                                   motion_budget_s, kDt, 1.0);
    if (!recovery || !(recovery->duration_s <= motion_budget_s + 1e-12) ||
        recovery->profile != SwingJointProfile::Smoothstep ||
        recovery->start.joint_state[COXA].pos_rad.value != issued.joint_state[COXA].pos_rad.value) {
        return fail("real fitter must produce Smoothstep descent from issued joints in 30 ms");
    }
    if (!recoveryPlanRespectsJointRateLimit(*recovery, leg, kDt, 1.0)) {
        return fail("accepted recovery must stay within configured peak joint rate");
    }

    WaveStepExecutor step;
    const RateFeasibleSwing outbound{.lift_s = .05, .arrival_s = .12, .duration_s = .15,
                                     .profile = SwingJointProfile::TrapezoidalVelocity};
    constexpr std::uint64_t kStart = 1'000'000;
    if (!step.commit(2, kStart + 15'000, 11, true, outbound, ground_world.z, true) ||
        step.observe(kStart + 20'000, 12, true, false, .004) != StepOutcome::Running) {
        return fail("outbound must be airborne before the live fitter return");
    }
    if (!step.replanBoundedReturn(kStart + 25'000, 13, *recovery, ground_world.z, confirm, kBudget)) {
        return fail("replanBoundedReturn must accept the real fitter plan inside 40 ms");
    }

    // Complete handback: committed descent + two fresh loaded samples → Landed.
    if (step.observe(kStart + 30'000, 14, true, false, .004) != StepOutcome::Running ||
        step.observe(kStart + 35'000, 15, true, false, .004) != StepOutcome::Running ||
        step.observe(kStart + 50'000, 18, true, true, 0.0, true) != StepOutcome::Running ||
        step.observe(kStart + 55'000, 19, true, true, 0.0, true) != StepOutcome::Landed) {
        return fail("rate-feasible recovery must prove loaded touchdown and Landed");
    }
    const auto ended = step.takeLastOutcome();
    if (!ended || *ended != StepOutcome::Landed || step.active()) {
        return fail("executor must expose Landed once after rate-feasible recovery");
    }

    if (!step.commit(2, kStart, 21, true, outbound, ground_world.z, true, 0.0, .050) ||
        step.observe(kStart + 5'000, 22, true, false, .004) != StepOutcome::Running ||
        step.observe(kStart + 10'000, 23, true, false, .004) != StepOutcome::Running ||
        step.canContinueLanding(kStart + 10'000, .200) ||
        step.observe(kStart + 160'000, 24, true, false, .001) != StepOutcome::Running ||
        step.canContinueLanding(kStart + 160'000, .035) ||
        !step.canContinueLanding(kStart + 160'000, .040) ||
        step.descentExtension() <= 0.0 ||
        step.observe(kStart + 165'000, 25, true, true, 0.0, true) != StepOutcome::Running ||
        step.observe(kStart + 170'000, 26, true, true, 0.0, true) != StepOutcome::Landed) {
        return fail("an active touchdown search can continue within the existing Return deadline");
    }
    return EXIT_SUCCESS;
}

int testWaveStanceHandback() {
    WaveStanceHandback handback;
    constexpr std::uint64_t lost_budget_us = 46'275'000;
    constexpr double issued_z = .0207;
    constexpr double stance_z = .0064;
    constexpr double response_s = .080;
    if (handback.update(lost_budget_us - 5'000, true, issued_z, stance_z, response_s)) {
        return fail("preparation owns the stance target until it is deferred");
    }
    const auto start = handback.update(lost_budget_us, false, issued_z, stance_z, response_s);
    const auto middle = handback.update(lost_budget_us + 40'000, false, stance_z, stance_z, response_s);
    if (!start || !middle || !near(*start, issued_z) || !near(*middle, std::midpoint(issued_z, stance_z))) {
        return fail("a missed departure must return smoothly from its last issued position");
    }
    if (handback.update(lost_budget_us + 80'000, false, issued_z, stance_z, response_s) ||
        handback.update(lost_budget_us + 85'000, false, issued_z, stance_z, response_s)) {
        return fail("the deferred departure must return stance ownership on time");
    }
    handback.update(lost_budget_us + 90'000, true, issued_z, stance_z, response_s);
    if (handback.update(lost_budget_us, false, issued_z, stance_z, response_s)) {
        return fail("clock reversal must discard the handback anchor");
    }
    return EXIT_SUCCESS;
}

int testRebasedBodyPath() {
    const Vec3 point{.14, -.08, -.10};
    constexpr double preparation_s = .080;
    constexpr double flight_s = .170;
    for (const double response_s : {0.0, .080}) {
        const SupportExchangePose path{{.2, -.1, .14}, {.03, -.10, .08},
                                       {-.07, .04, -.02}, {.20, -.10, .4}, response_s};
        const auto release = path.at(preparation_s);
        const auto expected = path.toWorld(point, preparation_s + flight_s);
        const auto predicted = release.toWorld(point, flight_s);
        const auto rebased = release.toBody(expected, flight_s);
        if (vecNorm(expected - predicted) > 1e-9 || vecNorm(rebased - point) > 1e-9) {
            return fail("release pose must preserve the same translation and rotation path");
        }
    }
    return EXIT_SUCCESS;
}

int testWorldDeparture(const HexapodGeometry& geometry) {
    constexpr std::uint64_t start_us = 1'000'000;
    constexpr double dt = .005;
    constexpr double duration = .250;
    const SupportExchangePose pose{{.2, -.1, .14}, {}, {-.027, .014, -.009}, {}};
    constexpr int donor = 4;
    const auto& leg = geometry.legGeometry[donor];
    const Vec3 toe_body{-.15, .172, -.105};
    const auto measured = LegIK::solveReachableFoot(FootTarget{toe_body}, leg);
    if (!measured) return fail("world departure fixture must be reachable");
    const Vec3 toe_world = pose.toWorld(toe_body, 0.0);
    const Vec3 landing = toe_world + Vec3{.009, -.006, 0.0};
    const auto plan = fitWaveWorldDeparture(pose, leg, *measured, *measured, landing, duration, .05, dt, 1.0);
    if (!plan || !plan->world_departure || !near(plan->duration_s, duration) ||
        !(plan->lift_s < plan->descent_start_s && plan->descent_start_s < plan->arrival_s)) {
        return fail("world departure must fit the vertical stage and descent inside the original slot");
    }
    const auto hold = fitWaveWorldDeparture(pose, leg, *measured, *measured, landing, duration, .05, dt, 1.0, {.hold_apex = true});
    if (!hold || !hold->world_departure || !(hold->lift_s < plan->lift_s) ||
        !near(hold->descent_start_s, plan->descent_start_s) || !near(hold->arrival_s, plan->arrival_s) ||
        !near(hold->duration_s, plan->duration_s) ||
        vecNorm(hold->world_departure->apex_world - plan->world_departure->apex_world) > 1e-9) {
        return fail("earlier apex must preserve the staged clearance, apex and deadline");
    }
    const auto later_cutoff = fitWaveWorldDeparture(pose, leg, *measured, *measured, landing, duration, .05, dt,
        1.0, {.hold_apex = true, .minimum_clearance_time_s = plan->descent_start_s + .020});
    if (!later_cutoff || later_cutoff->descent_start_s < plan->descent_start_s + .020 - 1e-9 ||
        !near(later_cutoff->arrival_s, plan->arrival_s) || !near(later_cutoff->duration_s, plan->duration_s) ||
        fitWaveWorldDeparture(pose, leg, *measured, *measured, landing, duration, .05, dt, 1.0,
                             {.minimum_clearance_time_s = duration - dt})) {
        return fail("extra clearance time must fit inside the original flight and land at the original deadline");
    }
    if (fitWaveWorldDeparture(pose, leg, *measured, *measured, landing, .030, .05, dt, 1.0)) {
        return fail("world departure must reject an exhausted flight budget");
    }
    const auto shifted_issued = LegIK::solveReachableFoot(FootTarget{toe_body + Vec3{-.015, 0, 0}}, leg);
    if (!shifted_issued || fitWaveWorldDeparture(pose, leg, *shifted_issued, *measured, landing, duration, .05, dt, 1.0)) {
        return fail("world departure must wait for a rate-feasible rebase to the measured plant");
    }

    const Vec3 issued_start = pose.toWorld(LegFK{}.footInBodyFrame(*shifted_issued, leg).pos_body_m, 0.0);
    const Vec3 nearby_landing = issued_start + (landing - toe_world);
    const auto continuous = fitWaveWorldDeparture(pose, leg, *shifted_issued, *measured,
        nearby_landing, duration, .05, dt, 1.0, {.continue_issued_start = true});
    if (!continuous || !continuous->world_departure || !near(continuous->duration_s, duration) ||
        vecNorm(continuous->world_departure->start_world - issued_start) > 1e-9 ||
        std::hypot(continuous->world_departure->apex_world.x - issued_start.x,
                   continuous->world_departure->apex_world.y - issued_start.y) > 1e-9) {
        return fail("issued-start departure must preserve XY through the vertical rise inside the same slot");
    }

    const unsigned primary = (1u << 1) | (1u << 2) | (1u << 5);
    const auto preview = previewWaveDeparture(pose, leg, *shifted_issued, *measured, primary,
        {0.0, 2.0, 1.1, 0.0, 0.0, 5.0});
    if (!preview || !near(preview->weakest_projected_load_n, 1.1) || preview->limiting_foot != 2 ||
        !near(preview->donor_target_separation_m, .015) || preview->donor_tracking_error_rad <= 0.0) {
        return fail("departure preview must report load reserve and donor lag for the same pose");
    }

    WaveStepExecutor::SupportReservation reservation;
    reservation.primary_mask = primary;
    reservation.standby_mask = 1u;
    reservation.initial_triangles = std::uint64_t{1} << reservation.primary_mask;
    WaveStepExecutor::SupportSample support;
    support.outgoing_loaded = true;
    support.backup_triangles = reservation.initial_triangles;

    const int release_tick = static_cast<int>(std::llround(plan->descent_start_s / dt));
    for (const bool allow_clearance : {false, true}) {
        WaveStepExecutor step;
        if (!step.commit(donor, start_us, 1, true, *plan, landing.z, true, 0.0, .05, reservation)) {
            return fail("world departure must accept a verified reservation");
        }
        const int total_ticks = static_cast<int>(std::llround(duration / dt));
        for (int tick = 1; tick <= total_ticks; ++tick) {
            const auto now = start_us + static_cast<std::uint64_t>(tick) * 5'000;
            const bool clear = (allow_clearance || tick > release_tick) &&
                tick >= release_tick - 1 && tick * dt < plan->arrival_s - 1e-9;
            const auto outcome = step.observe(now, 1 + tick, true, !clear, clear ? .003 : 0.0,
                                              !clear, true, support);
            if (outcome != WaveStepExecutor::Outcome::Running) {
                const auto expected = allow_clearance ? WaveStepExecutor::Outcome::Landed
                                                      : WaveStepExecutor::Outcome::MissedLift;
                if (outcome != expected) return fail("the original slot must bound both departure outcomes");
                break;
            }
            const auto point = step.worldTarget(now, 0.0);
            if (!point) return fail("staged swing must sample world coordinates");
            if ((!allow_clearance || tick <= release_tick) &&
                (!near(point->x, toe_world.x) || !near(point->y, toe_world.y))) {
                return fail("world XY must stay at the measured plant until timely clearance proof");
            }
            if (allow_clearance && tick > release_tick && near(point->x, toe_world.x)) {
                return fail("two verified clear samples must authorize horizontal travel");
            }
        }
        if (step.active()) return fail("the staged swing must terminate by the original test slot");
    }
    return EXIT_SUCCESS;
}

int testWaveNormalAllocation() {
    const std::array<std::optional<Vec3>, kNumLegs> receivers{
        Vec3{-.2, -.2, 0}, Vec3{.2, -.2, 0}, Vec3{.2, .2, 0},
        Vec3{-.2, .2, 0}, Vec3{}, std::nullopt};
    const std::array<double, kNumLegs> measured{4, 0, 3, 0, 3, 24};
    const auto loads = allocateWaveNormalLoads(receivers, measured, {10, 0, 0}, 1);
    if (!loads || !near((*loads)[0], 17.0 / 6.0) || !near((*loads)[1], 1.0) ||
        !near((*loads)[2], 17.0 / 6.0) || !near((*loads)[3], 1.0) ||
        !near((*loads)[4], 7.0 / 3.0) || (*loads)[5] != 0.0) {
        return fail("minimum-change normal load must restore weak receivers and preserve the wrench");
    }
    const auto loaded = allocateWaveNormalLoads(receivers, *loads, {10, 0, 0}, 1);
    if (!loaded || !std::equal(loads->begin(), loads->end(), loaded->begin(),
            [](double a, double b) { return near(a, b); })) {
        return fail("a feasible load distribution must be a fixed point");
    }
    auto collinear = receivers;
    for (auto& foot : collinear) {
        if (foot) foot->y = 0;
    }
    if (allocateWaveNormalLoads(collinear, measured, {10, 0, 0}, 1) ||
        allocateWaveNormalLoads(receivers, measured, {4, 0, 0}, 1)) {
        return fail("allocation must decline singular geometry and infeasible load floors");
    }
    auto invalid = measured;
    invalid[2] = std::numeric_limits<double>::quiet_NaN();
    if (allocateWaveNormalLoads(receivers, invalid, {10, 0, 0}, 1)) {
        return fail("allocation must reject non-finite receiver load");
    }
    return EXIT_SUCCESS;
}

int testWaveStandbyLoadPreview() {
    // L3, R2, and L1 support with R3 as standby at the follow-on booking.
    const std::array<Vec3, 3> primary{{
        {.654322, 1.104887, .0}, {.345664, 1.366182, .0}, {.343522, .959310, .0},
    }};
    const Vec3 standby{.573598, 1.353955, .0};
    const std::array<double, 3> loads{4.508336, 2.861207, 3.579392};
    const auto preview = previewWaveStandbyLoad(primary, standby, loads, 1.0);
    if (!preview || std::abs(preview->additional_standby_load_n - 2.63) > .01 ||
        preview->primary_change_per_newton[2] <= 0.0) {
        return fail("standby gain must preserve load reserve and can increase another foot's load");
    }
    double force = 1.0;
    Vec3 moment_arm = standby;
    for (std::size_t i = 0; i < primary.size(); ++i) {
        force += preview->primary_change_per_newton[i];
        moment_arm = moment_arm + primary[i] * preview->primary_change_per_newton[i];
    }
    if (!near(force, 0.0) || !near(moment_arm.x, 0.0) || !near(moment_arm.y, 0.0)) {
        return fail("standby redistribution must preserve total vertical force and moment");
    }
    const std::array<Vec3, 3> reversed{primary[2], primary[1], primary[0]};
    const auto reordered = previewWaveStandbyLoad(reversed, standby, {loads[2], loads[1], loads[0]}, 1.0);
    if (!reordered || !near(reordered->additional_standby_load_n, preview->additional_standby_load_n) ||
        !near(reordered->primary_change_per_newton[0], preview->primary_change_per_newton[2])) {
        return fail("standby reserve must be independent of receiver order");
    }
    const std::array<Vec3, 3> degenerate{primary[0], primary[0], primary[2]};
    if (previewWaveStandbyLoad(degenerate, standby, loads, 1.0) ||
        previewWaveStandbyLoad(primary, standby, {loads[0], .9, loads[2]}, 1.0)) {
        return fail("a degenerate or underloaded primary cannot supply a certified load reserve");
    }
    return EXIT_SUCCESS;
}

} // namespace

int main() {
    auto geometry = defaultHexapodGeometry();
    if (const int status = testRebasedBodyPath(); status != EXIT_SUCCESS) return status;
    if (const int status = testWaveStandbyLoadPreview(); status != EXIT_SUCCESS) return status;
    if (const int status = testWaveNormalAllocation(); status != EXIT_SUCCESS) return status;
    if (const int status = testAlternateSupportPreparation(geometry); status != EXIT_SUCCESS) return status;
    if (const int status = testAlternateSupportHeightAllowance(geometry); status != EXIT_SUCCESS) return status;
    if (const int status = testWorldSwingPlantTiming(geometry); status != EXIT_SUCCESS) return status;
    if (const int status = testInheritedApproachReturn(geometry); status != EXIT_SUCCESS) return status;
    if (const int status = testWaveApproach(geometry); status != EXIT_SUCCESS) return status;
    if (const int status = testWorldDeparture(geometry); status != EXIT_SUCCESS) return status;
    if (const int status = testWaveStanceHandback(); status != EXIT_SUCCESS) return status;

    if (const int status = testGroundRecoveryDescent(geometry); status != EXIT_SUCCESS) return status;
    if (const int status = testPreparedSupportProjection(geometry); status != EXIT_SUCCESS) return status;
    if (const int status = testFixedFootTravel(geometry); status != EXIT_SUCCESS) return status;
    if (const int status = testLiveWaveFitterWithinCadenceBudget(geometry); status != EXIT_SUCCESS) {
        return status;
    }

    RobotState loaded_pose{};
    loaded_pose.body_twist_state.twist_pos_rad = EulerAnglesRad3{.004398, -.042379, .389863};
    SupportAssessment loaded_support{};
    loaded_support.observations_available = true;
    constexpr unsigned backup_mask = (1u << 2) | (1u << 3) | (1u << 5);
    constexpr std::array<int, 3> backup_legs{2, 3, 5};
    const std::array<Vec3, 3> measured_feet{{
        {.022598, .209243, -.118455},
        {-.000249, -.195266, -.115640},
        {-.141518, -.125350, -.109591},
    }};
    for (std::size_t i = 0; i < backup_legs.size(); ++i) {
        const int leg = backup_legs[i];
        const auto& toe = measured_feet[i];
        const auto q = LegIK::solveReachableFoot(FootTarget{toe}, geometry.legGeometry[leg]);
        if (!q) return fail("captured backup foot must be reachable");
        loaded_pose.leg_states[leg] = *q;
        loaded_support.foot_xy_body_m[leg] = {toe.x, toe.y};
        loaded_support.support_point_source[leg] = SupportPointSource::JointFk;
    }
    constexpr double required_margin_m = .0097;
    constexpr double inset_m = .002;
    if (waveLoadedTriangles(loaded_support, backup_mask, backup_mask, required_margin_m, inset_m)) {
        return fail("captured backup is outside its required margin in the tilted XY slice");
    }
    projectWaveSupportToGravityPlane(loaded_support, loaded_pose, geometry);
    if (waveLoadedTriangles(loaded_support, backup_mask, backup_mask, required_margin_m, inset_m) !=
        (std::uint64_t{1} << backup_mask)) {
        return fail("measured backup must qualify in the gravity-horizontal plane");
    }

    WaveRestartReleaseProof release_proof;
    WaveRestartReleaseProof::Triangles stance{};
    constexpr std::uint64_t backup_triangle = std::uint64_t{1} << backup_mask;
    constexpr std::uint64_t other_triangle = std::uint64_t{1} << 35u;
    stance[4] = backup_triangle;
    if (release_proof.observe(10, stance)[4] || release_proof.observe(10, stance)[4]) {
        return fail("one sample or its duplicate cannot authorize a restart departure");
    }
    stance[4] = other_triangle;
    if (release_proof.observe(11, stance)[4] || release_proof.observe(13, stance)[4] ||
        release_proof.observe(14, stance)[4] != other_triangle) {
        return fail("restart departure needs the same triangle on successive observations");
    }
    if (release_proof.observe(0, {})[4] || release_proof.observe(15, stance)[4] ||
        release_proof.observe(16, stance)[4] != other_triangle) {
        return fail("invalid proof must clear the restart departure's evidence");
    }

    SupportExchangeRequest request{};
    request.pose.origin_world = {0.2, -0.1, 0.15};
    request.duty = 0.8;
    request.swing_s = 0.2;
    request.control_dt_s = 0.005;
    LegFK fk;
    const std::array<double, kNumLegs> phase{0.75, 0.65, 0.91, 0.40, 0.43, 0.45};
    for (int leg = 0; leg < kNumLegs; ++leg) {
        auto& foot = request.feet[leg];
        foot.phase = phase[leg];
        foot.enabled = true;
        foot.contact = true;
        foot.planted_this_stance = true;
        foot.has_joint_state = true;
        foot.has_joint_velocity = true;
        const Vec3 toe = fk.footInBodyFrame(foot.issued, geometry.legGeometry[leg]).pos_body_m;
        foot.nominal_apex_body = toe;
        foot.nominal_landing_body = toe;
        foot.planted_world = request.pose.toWorld(toe, 0.0);
        foot.landing_world = foot.planted_world;
        for (auto& limits : geometry.legGeometry[leg].servoDynamics) {
            limits.positive_direction.vmax_radps = 4.0;
            limits.negative_direction.vmax_radps = 2.0;
        }
    }
    request.feet[2].planted_this_stance = false;
    request.feet[2].issued.joint_state[COXA].pos_rad.value = 0.08;
    request.feet[3].contact = false;
    request.feet[5].contact = false;
    request.feet[5].phase = 0.97;
    request.feet[5].planted_this_stance = false;

    const auto first = previewSupportExchanges(request, geometry);
    if (first[0].outgoing != 0 || first[1].outgoing != 1 ||
        !near(first[0].lead_s, 0.05) || !near(first[1].lead_s, 0.15)) {
        return fail("sort the two scheduled releases using the current cycle");
    }
    if (first[0].feet[2].role != ExchangeSupportRole::InSwing ||
        first[1].feet[2].role != ExchangeSupportRole::Receiving ||
        !near(first[1].feet[2].scheduled_contact_s, 0.09) ||
        !first[1].feet[2].issued_travel_s ||
        !near(*first[1].feet[2].issued_travel_s, 0.04)) {
        return fail("a scheduled future receiver has a directional command travel estimate");
    }
    if (first[0].feet[3].role != ExchangeSupportRole::Recovering ||
        first[0].feet[4].role != ExchangeSupportRole::Continuing ||
        first[0].feet[5].role != ExchangeSupportRole::Receiving) {
        return fail("distinguish a lost support from a receiver with no prior load");
    }
    if (first[0].feet[5].shared_landing_shift_m != std::optional<double>{0.0} ||
        first[1].feet[5].shared_landing_shift_m != first[0].feet[5].shared_landing_shift_m) {
        return fail("an unloaded receiver uses the same landing solution at both releases");
    }
    if (!first[0].outgoing_travel_s || !near(*first[0].outgoing_travel_s, 0.0)) {
        return fail("a fixed nominal waypoint requires zero travel");
    }

    auto overlapping_lift = request;
    overlapping_lift.feet[4].phase = 0.65;
    const auto overlap = previewSupportExchanges(overlapping_lift, geometry)[0];
    if (!first[0].feet[4].continuing_through_swing ||
        !overlap.feet[4].conditional_support || overlap.feet[4].continuing_through_swing ||
        first[0].feet[5].continuing_through_swing) {
        return fail("a continuing stance must outlast the swing and a receiver cannot replace it");
    }

    auto planted_hull = request;
    for (int leg = 1; leg < kNumLegs; ++leg) {
        auto& foot = planted_hull.feet[leg];
        foot.phase = 0.40;
        foot.contact = true;
        foot.planted_this_stance = true;
    }
    const auto persistent = previewSupportExchanges(planted_hull, geometry)[0];
    if (!persistent.continuing_swing_margin_m || *persistent.continuing_swing_margin_m <= 0.0 ||
        !near(*persistent.continuing_swing_margin_m, persistent.continuing_margin_m) ||
        overlap.continuing_swing_margin_m) {
        return fail("score the persistent hull only with enough observed supports");
    }

    if (!persistent.conditional_swing_margin_m ||
        !near(*persistent.conditional_swing_margin_m, persistent.continuing_margin_m) ||
        persistent.first_swing_support_shortfall_s) {
        return fail("the conditional swing hull preserves a fully planted support set");
    }

    auto replacement = planted_hull;
    replacement.feet[1].phase = 0.74;
    replacement.feet[3].phase = 0.87;
    replacement.feet[3].planted_this_stance = false;
    replacement.feet[3].contact = false;
    replacement.feet[5].enabled = false;
    const auto gap = previewSupportExchanges(replacement, geometry)[0];
    if (!gap.first_swing_support_shortfall_s ||
        !near(*gap.first_swing_support_shortfall_s, .06) || gap.conditional_swing_margin_m) {
        return fail("report the scheduled support loss before the replacement can arrive");
    }

    auto sliding = planted_hull;
    sliding.pose.velocity_world = {0.03, -0.04, 0.0};
    const auto untraced = previewSupportExchanges(sliding, geometry)[0].feet[4];
    sliding.audit_shared_landing_support = true;
    const auto observed = previewSupportExchanges(sliding, geometry)[0].feet[4];
    if (untraced.observed_planar_speed_mps || !observed.observed_planar_speed_mps ||
        !near(*observed.observed_planar_speed_mps, 0.05) ||
        observed.conditional_support != untraced.conditional_support ||
        observed.descent_eta_s != untraced.descent_eta_s) {
        return fail("trace world motion even when an observed contact is on the plane");
    }
    sliding.feet[4].has_joint_velocity = false;
    if (previewSupportExchanges(sliding, geometry)[0].feet[4].observed_planar_speed_mps) {
        return fail("do not infer world slip without measured joint rates");
    }

    auto stance_reach = planted_hull;
    auto& loaded = stance_reach.feet[4];
    const auto& leg4 = geometry.legGeometry[4];
    const Vec3 nominal_foot = stance_reach.pose.toBody(*loaded.planted_world, 0.0);
    const Vec3 radial = nominal_foot - leg4.bodyCoxaOffset;
    const Vec3 direction = Vec3{radial.x, radial.y, 0.0} * (1.0 / std::hypot(radial.x, radial.y));
    const double z = nominal_foot.z - leg4.bodyCoxaOffset.z;
    const double link_limit = leg4.femurLength.value + leg4.tibiaLength.value -
        foot_reachability::kPlanningInsetM;
    const double outer = leg4.coxaLength.value + std::sqrt(link_limit * link_limit - z * z);
    const Vec3 stance_edge = leg4.bodyCoxaOffset + direction * outer + Vec3{0.0, 0.0, z};
    stance_reach.pose.velocity_world = direction * -0.20;
    loaded.resolved_stance_world = stance_reach.pose.toWorld(stance_edge - direction * 0.004, 0.0);
    loaded.planted_world = stance_reach.pose.toWorld(stance_edge - direction * 0.020, 0.0);
    const auto stance_preview = previewSupportExchanges(stance_reach, geometry)[0];
    const auto& reach = stance_preview.feet[4];
    if (!reach.resolved_stance_inset_horizon_s ||
        std::abs(*reach.resolved_stance_inset_horizon_s - 0.020) > 0.0001 ||
        !reach.observed_stance_inset_horizon_s ||
        !near(*reach.observed_stance_inset_horizon_s, stance_preview.lead_s)) {
        return fail("trace resolved stance reach separately from measured support reach");
    }

    auto short_slot = request;
    LegState apex{};
    apex.joint_state[COXA].pos_rad.value = 0.4;
    short_slot.feet[0].nominal_apex_body = fk.footInBodyFrame(apex, geometry.legGeometry[0]).pos_body_m;
    const auto timing = previewSupportExchanges(short_slot, geometry)[0];
    if (first[0].cadence_scale_from_travel || !timing.outgoing_travel_s ||
        !near(*timing.outgoing_travel_s, 0.3) || !timing.cadence_scale_from_travel ||
        !near(*timing.cadence_scale_from_travel, 2.0 / 3.0)) {
        return fail("cadence estimate uses the sum of directional travel in an over-budget swing");
    }

    if (!timing.outgoing_smoothstep_slot_s || !timing.outgoing_trapezoid_slot_s ||
        !near(*timing.outgoing_smoothstep_slot_s, (0.3 + request.control_dt_s) / 0.65) ||
        !near(*timing.outgoing_trapezoid_slot_s, 0.3 / 0.82 + request.control_dt_s)) {
        return fail("the preview includes profile timing and arrival reserve");
    }
    short_slot.control_dt_s = 0.0;
    const auto no_tick = previewSupportExchanges(short_slot, geometry)[0];
    if (no_tick.outgoing_smoothstep_slot_s || no_tick.outgoing_trapezoid_slot_s ||
        no_tick.outgoing_travel_s != timing.outgoing_travel_s) {
        return fail("an unavailable control tick invalidates only the fitted slot estimates");
    }

    auto late_landing = request;
    late_landing.audit_shared_landing_support = true;
    auto& late = late_landing.feet[5];
    late.issued.joint_state[COXA].pos_rad.value = 0.08;
    late.measured.joint_state[COXA].pos_rad.value = 0.03;
    const auto late_preview = previewSupportExchanges(late_landing, geometry)[0].feet[5];
    if (!first[0].feet[5].conditional_support || !late_preview.reachable ||
        !late_preview.issued_travel_s || !near(*late_preview.issued_travel_s, 0.04) ||
        !late_preview.arrival_issued_travel_s || !near(*late_preview.arrival_issued_travel_s, 0.04) ||
        !late_preview.arrival_measured_travel_s || !near(*late_preview.arrival_measured_travel_s, 0.015) ||
        !near(late_preview.scheduled_contact_s, 0.03) || late_preview.shared_landing_world ||
        late_preview.conditional_support) {
        return fail("a late receiver must not enlarge the conditional hull");
    }

    late_landing.audit_shared_landing_support = false;
    late_landing.need_measured_arrival_travel = true;
    const auto control_preview = previewSupportExchanges(late_landing, geometry)[0].feet[5];
    if (control_preview.arrival_measured_travel_s != late_preview.arrival_measured_travel_s ||
        control_preview.conditional_support != late_preview.conditional_support ||
        control_preview.observed_planar_speed_mps || control_preview.shared_landing_coverage_delta_s) {
        return fail("the controller can compare arrival times with tracing disabled");
    }

    auto bounded = request;
    bounded.audit_shared_landing_support = true;
    bounded.feet[0].phase = 0.65;
    bounded.feet[1].phase = 0.55;
    bounded.feet[5].phase = 0.88;
    const auto& geo = geometry.legGeometry[5];
    const Vec3 neutral = bounded.pose.toBody(*bounded.feet[5].landing_world, 0.0);
    const Vec3 from_coxa = neutral - geo.bodyCoxaOffset;
    const Vec3 outward = Vec3{from_coxa.x, from_coxa.y, 0.0} *
        (1.0 / std::hypot(from_coxa.x, from_coxa.y));
    const double links = geo.femurLength.value + geo.tibiaLength.value;
    const double radius = geo.coxaLength.value + std::sqrt(links * links - from_coxa.z * from_coxa.z);
    const Vec3 edge = geo.bodyCoxaOffset + Vec3{0.0, 0.0, from_coxa.z} + outward * radius;
    const auto seed = LegIK::solveReachableFoot(FootTarget{edge - outward * 0.005}, geo);
    if (!seed) {
        return fail("reach-bound fixture setup");
    }
    bounded.feet[5].issued = *seed;
    bounded.feet[5].landing_world = bounded.pose.toWorld(edge + outward * 0.002, 0.0);
    const auto refined = previewSupportExchanges(bounded, geometry);
    const auto& first_landing = refined[0].feet[5];
    const auto& next_landing = refined[1].feet[5];
    if (first_landing.reachable || first_landing.shared_landing_shift_m != std::optional<double>{0.009} ||
        !first_landing.shared_landing_world || !next_landing.shared_landing_world ||
        vecNorm(*first_landing.shared_landing_world - *next_landing.shared_landing_world) > 1e-10 ||
        !near(first_landing.shared_landing_world->z, bounded.feet[5].landing_world->z)) {
        return fail("select one inward receiver correction and preserve its world height");
    }

    if (!first_landing.shared_landing_coverage_delta_s ||
        first_landing.shared_landing_coverage_delta_s != next_landing.shared_landing_coverage_delta_s) {
        return fail("one receiver alternative reports its effect on both exchanges");
    }
    auto with_alternate = bounded;
    with_alternate.audit_shared_landing_support = false;
    with_alternate.feet[5].landing_world = first_landing.shared_landing_world;
    const auto changed = previewSupportExchanges(with_alternate, geometry);
    for (std::size_t index = 0; index < changed.size(); ++index) {
        const double end_s = refined[index].lead_s + bounded.swing_s;
        const double expected = changed[index].first_swing_support_shortfall_s.value_or(end_s) -
            refined[index].first_swing_support_shortfall_s.value_or(end_s);
        if (!near((*first_landing.shared_landing_coverage_delta_s)[index], expected)) {
            return fail("recompute the support interval with the alternate landing substituted");
        }
    }

    auto sweep = request;
    // This contact stays inside the outer limit and its endpoints clear the
    // inner limit. The straight forecast crosses the inner annulus in between.
    const auto& sweep_leg = geometry.legGeometry[4];
    const Vec3 end_a = sweep_leg.bodyCoxaOffset + bodyFromLegFrame(sweep_leg) * Vec3{0.043, -0.082, 0.02};
    const Vec3 end_b = sweep_leg.bodyCoxaOffset + bodyFromLegFrame(sweep_leg) * Vec3{0.043, 0.082, 0.02};
    sweep.feet[4].planted_world = sweep.pose.toWorld(end_a, 0.0);
    sweep.pose.velocity_world = (end_a - end_b) * (1.0 / first[0].lead_s);
    const auto sweep_preview = previewSupportExchanges(sweep, geometry)[0].feet[4];
    sweep.feet[4].contact = false;
    const auto recovering = previewSupportExchanges(sweep, geometry)[0].feet[4];
    if (!sweep_preview.conditional_support || recovering.conditional_support) {
        return fail("keep an observed continuing support distinct from an infeasible recovery");
    }
    if (!sweep_preview.reach_margin_m || *sweep_preview.reach_margin_m <= 0.004 ||
        !sweep_preview.support_path_min_inset_margin_m || *sweep_preview.support_path_min_inset_margin_m >= 0.0) {
        return fail("report an inset violation along the stance even when its endpoint clears");
    }

    auto descending = request;
    descending.pose.velocity_world.z = -0.02;
    descending.feet[5].landing_world->z -= 0.01;
    const auto descent = previewSupportExchanges(descending, geometry)[0].feet[5];
    if (!descent.observed_ground_gap_m || !near(*descent.observed_ground_gap_m, 0.01) ||
        !descent.descent_eta_s || !near(*descent.descent_eta_s, 0.5)) {
        return fail("observed descent includes world-frame body motion");
    }

    const auto descent_preview = previewSupportExchanges(descending, geometry)[0];
    const auto selected = selectSupportExchangeCandidates(descent_preview);
    if (!selected.continuing_with_reach_reserve[4] || selected.continuing_with_reach_reserve[3] ||
        selected.continuing_with_reach_reserve[0] || !selected.receivers_needing_observation[5]) {
        return fail("report continuing reach reserve and a late unloaded receiver independently");
    }

    auto unavailable = descent_preview;
    unavailable.feet[4].support_path_min_inset_margin_m = 0.0;
    unavailable.feet[5].descent_eta_s = unavailable.lead_s;
    const auto on_time = selectSupportExchangeCandidates(unavailable);
    if (on_time.continuing_with_reach_reserve[4] || on_time.receivers_needing_observation[5]) {
        return fail("zero reach reserve and an on-time descent do not request intervention");
    }
    unavailable.feet[5].descent_eta_s.reset();
    if (!selectSupportExchangeCandidates(unavailable).receivers_needing_observation[5]) {
        return fail("a positive measured receiver gap with unknown descent needs observation");
    }
    unavailable.feet[5].observed_contact = true;
    if (selectSupportExchangeCandidates(unavailable).receivers_needing_observation[5]) {
        return fail("a current contact overrides a positive estimated height gap");
    }
    unavailable.feet[5].observed_contact = false;
    unavailable.feet[5].observed_ground_gap_m.reset();
    if (selectSupportExchangeCandidates(unavailable).receivers_needing_observation[5]) {
        return fail("a receiver with unknown height cannot be classified as airborne");
    }

    request.feet[1].phase = request.feet[0].phase;
    request.feet[3].planted_world = Vec3{10.0, 0.0, 0.0};
    request.feet[5].landing_world.reset();
    const auto tie = previewSupportExchanges(request, geometry);
    if (tie[0].feet[1].role != ExchangeSupportRole::InSwing ||
        tie[1].feet[0].role != ExchangeSupportRole::InSwing ||
        tie[0].feet[3].reachable || tie[0].feet[5].target_body) {
        return fail("simultaneous lifts do not support one another, and missing or unreachable goals stay explicit");
    }

    request.pose.orientation = {0.08, -0.11, 0.4};
    request.pose.velocity_world = {0.02, -0.08, 0.01};
    request.pose.angular_rate_body = {0.18, -0.04, 0.12};
    const Vec3 point{0.06, -0.19, -0.13};
    if (vecNorm(request.pose.toBody(request.pose.toWorld(point, 0.17), 0.17) - point) > 1e-10) {
        return fail("transport a fixed world reference through the forecast pose");
    }
    request.pose.velocity_world.z = std::numeric_limits<double>::quiet_NaN();
    if (previewSupportExchanges(request, geometry)[0].outgoing != -1) {
        return fail("invalid pose motion cannot produce a preview");
    }

    RobotState robot{};
    robot.valid = robot.bus_ok = robot.has_body_twist_state = true;
    robot.has_foot_contact_observation = robot.has_foot_normal_impulse = true;
    robot.body_twist_state.body_trans_m.z = .14;
    robot.foot_contacts.fill(true);
    robot.foot_normal_impulse_ns.fill(.020);
    GaitState next{};
    next.duty_factor = .80;
    next.swing_duration_s = .25;
    next.in_stance.fill(true);
    next.phase.fill(.40);
    next.phase[0] = .79;
    SafetyState enabled{};
    SupportAssessment support{};
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const auto& geo = geometry.legGeometry[leg];
        const Vec3 plant = geo.bodyCoxaOffset + bodyFromLegFrame(geo) * Vec3{.135, 0.0, -.125};
        const auto joints = LegIK::solveReachableFoot(FootTarget{plant}, geo);
        if (!joints) return fail("the shadow test requires a reachable plant");
        robot.leg_states[leg] = *joints;
        robot.joint_state_quality[leg].position_valid = true;
        robot.joint_state_quality[leg].source = JointStateSource::Simulated;
        support.support_point_source[leg] = SupportPointSource::JointFk;
        support.actual_foot_xy_body_m[leg] = {plant.x, plant.y};
        enabled.leg_enabled[leg] = true;
    }
    BodyTwist motion{};
    motion.linear_mps.x = .25;
    robot.body_twist_state.body_trans_mps.x = .25;
    const auto shadow = previewWaveMotion(robot, next, enabled, support, geometry, motion, .005);
    if (!shadow || shadow->donor != 0 || shadow->receivers[0] <= 0 || !near(shadow->lead_s, .0125) ||
        !near(shadow->measured_twist.duration_s, shadow->settling_to_request.duration_s) ||
        shadow->settling_to_half_planar_request.duration_s <= shadow->measured_twist.duration_s) {
        return fail("the motion preview must compare body paths on the same measured triangle");
    }
    const SupportExchangePose moving{{}, {}, {.25, 0.0, 0.0}, {}};
    std::array<Vec3, 3> anchors{};
    for (std::size_t i = 0; i < anchors.size(); ++i) {
        const int foot = shadow->receivers[i];
        anchors[i] = LegFK{}.footInBodyFrame(robot.leg_states[foot], geometry.legGeometry[foot]).pos_body_m;
    }
    const auto continuing = forecastWaveSupport(moving, geometry.legGeometry, shadow->receivers,
        anchors, {}, .580, .015, .008);
    const auto braking = forecastBrakedSupport(moving, geometry.legGeometry, shadow->receivers,
        anchors, {}, .580, .015, .008, .080);
    if (braking.duration_s <= continuing.duration_s) {
        return fail("braking must preserve the measured stance reach longer than continuing at the same speed");
    }
    FollowingWaveStepRequest following_case{};
    following_case.first_donor = shadow->receivers[0];
    following_case.second_donor = 0;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        following_case.anchors_world[leg] = LegFK{}.footInBodyFrame(robot.leg_states[leg],
            geometry.legGeometry[leg]).pos_body_m;
    }
    following_case.first_landing_body = *following_case.anchors_world[following_case.first_donor];
    following_case.first_ground_world_z = following_case.first_landing_body.z;
    const auto all_plants = following_case.anchors_world;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (leg != following_case.second_donor &&
            leg != shadow->receivers[1] && leg != shadow->receivers[2]) {
            following_case.anchors_world[leg].reset();
        }
    }
    following_case.second_landing_body = *following_case.anchors_world[following_case.second_donor];
    following_case.second_lift_body = following_case.second_landing_body + Vec3{0.0, 0.0, .018};
    following_case.first_arrival_s = .110;
    following_case.first_loaded_s = .160;
    following_case.second_release_s = .240;
    following_case.second_deadline_s = .590;
    following_case.landing_grace_s = .050;
    following_case.dt_s = .005;
    following_case.margin_m = .015;
    following_case.inset_m = .008;
    const auto fitted_pair = fitFollowingWaveStep(following_case, geometry);
    if (!fitted_pair || fitted_pair->supports[0] != following_case.first_donor ||
        fitted_pair->supports[1] == following_case.second_donor || fitted_pair->supports[2] == following_case.second_donor ||
        !near(fitted_pair->swing_s, .3)) {
        return fail("the pair must reserve a feasible follow-up excluding its donor and using the first landing");
    }
    auto unconfirmed = following_case;
    unconfirmed.second_release_s = .140;
    if (fitFollowingWaveStep(unconfirmed, geometry)) {
        return fail("the second foot cannot leave until the first has budgeted its loaded touchdown");
    }
    auto no_followup_travel = following_case;
    no_followup_travel.second_deadline_s = no_followup_travel.second_release_s + no_followup_travel.landing_grace_s;
    if (fitFollowingWaveStep(no_followup_travel, geometry)) {
        return fail("a valid support polygon alone cannot admit a second swing with no travel time");
    }
    auto faster_intent = following_case;
    faster_intent.issued_linear_body_mps = {1.0, 0.0, 0.0};
    if (fitFollowingWaveStep(faster_intent, geometry)) {
        return fail("the stance must cover the issued body motion as well as the present measured pose");
    }

    SupportExchangeRequest pair_screen{};
    pair_screen.duty = .8;
    pair_screen.swing_s = .300;
    pair_screen.rate_scale = 1.0;
    pair_screen.control_dt_s = .005;
    auto plants = all_plants;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        auto& foot = pair_screen.feet[leg];
        foot.phase = .79;
        foot.enabled = foot.contact = foot.has_joint_state = foot.has_joint_velocity = true;
        foot.issued = foot.measured = robot.leg_states[leg];
        foot.nominal_landing_body = *plants[leg];
        foot.nominal_apex_body = *plants[leg] + Vec3{0.0, 0.0, .018};
    }
    const auto serial = previewWavePair(pair_screen, geometry, plants,
        {following_case.first_donor, following_case.second_donor}, {}, {}, {});
    if (serial.outcome != WavePairPreview::Outcome::Complete || !serial.following ||
        !serial.first_current_slot_s || !(*serial.first_current_slot_s > 0.0) ||
        !(serial.first_swing_s > 0.0 && serial.following->swing_s > 0.0)) {
        return fail("the serial preview must provide two timed swings for a measured standing fixture");
    }
    plants[following_case.second_donor].reset();
    if (previewWavePair(pair_screen, geometry, plants, serial.donors, {}, {}, {}).outcome !=
        WavePairPreview::Outcome::MissingContact) {
        return fail("an unobserved plant cannot be scheduled as the second donor");
    }

    for (int leg : shadow->receivers) robot.foot_normal_impulse_ns[leg] = 0.0;
    const auto unloaded = previewWaveMotion(robot, next, enabled, support, geometry, motion, .005);
    if (!unloaded || unloaded->receivers[0] >= 0) {
        return fail("the upstream preview must exclude unloaded contacts");
    }
    robot.body_twist_state.body_trans_mps.z = std::numeric_limits<double>::quiet_NaN();
    if (previewWaveMotion(robot, next, enabled, support, geometry, motion, .005)) {
        return fail("nonfinite body rates must not generate a shadow preview");
    }
    // A force-ready release in which the calibrated command reference is
    // ahead of the actual swing joint state. Keep the WSL 4 rad/s cap.
    RateFeasibleSwingRequest sampled{};
    sampled.dt_s = .005;
    sampled.available_s = .165;
    sampled.world_up_body = {.007815412, -.013549185, .999877662};
    sampled.ground_projection_m = -.146248438;
    const std::array issued{-.390471795, .049116381, .958952369};
    const std::array measured{-.228771663, -.067239796, .775076897};
    const std::array rate{-1.412991898, .421887839, 1.777210233};
    auto sampled_geometry = geometry.legGeometry[0];
    for (int joint = 0; joint < kJointsPerLeg; ++joint) {
        sampled.issued.joint_state[joint].pos_rad.value = issued[joint];
        sampled.measured.joint_state[joint].pos_rad.value = measured[joint];
        sampled.measured.joint_state[joint].vel_radps.value = rate[joint];
        auto& limits = sampled_geometry.servoDynamics[joint];
        limits.positive_direction.vmax_radps = limits.negative_direction.vmax_radps = 4.0;
    }
    const EulerAnglesRad3 attitude{-.013550013, -.007815491, .300991903};
    const AngularVelocityRadPerSec3 angular{-.115469757, .186051847, .063464038};
    const auto sampled_fit = fitSampledWaveSwing(
        sampled, sampled_geometry, attitude, angular, -.006891005, .050);
    if (!sampled_fit || sampled_fit->commands.empty() ||
        sampled_fit->predicted_middle_clearance_m < .002 ||
        sampled_fit->predicted_arrival_s > sampled.available_s + .050) {
        return fail("a sampled launch must predict clearance and arrival in the booked support window");
    }
    LegState previous = sampled.issued;
    for (const auto& command : sampled_fit->commands) {
        const auto travel = swingJointTravelTime(previous, command, sampled_geometry, 1.0);
        if (!travel || *travel > sampled.dt_s + 1e-8) {
            return fail("a sampled swing must respect the configured rate from the preceding issued command");
        }
        previous = command;
    }
    auto too_short = sampled;
    too_short.available_s = .090;
    if (fitSampledWaveSwing(too_short, sampled_geometry, attitude, angular, -.006891005, .050) ||
        fitSampledWaveSwing(sampled, sampled_geometry, attitude, angular, .250, .050)) {
        return fail("a sampled swing must reject a spent window and motion that prevents arrival");
    }
    return EXIT_SUCCESS;
}
