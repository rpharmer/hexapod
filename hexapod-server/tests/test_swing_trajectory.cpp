#include "swing_trajectory.hpp"
#include "foot_planners.hpp"
#include "foot_reachability.hpp"
#include "body_controller.hpp"
#include "leg_ik.hpp"
#include "leg_fk.hpp"
#include "support_exchange_preview.hpp"
#include "wave_swing_execution.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

bool nearlyEq(double a, double b, double eps = 1e-7) {
    return std::abs(a - b) <= eps;
}

} // namespace

int main() {
    double px = 0.0;
    double py = 0.0;
    double dpx = 0.0;
    double dpy = 0.0;
    swing_trajectory::evalSwingPlanarBezier(0.0, 0.0, 1.0, 2.0, 4.0, 5.0, 0.0, 0.0, 0.0, 0.0, &px, &py, &dpx, &dpy);
    if (!nearlyEq(px, 1.0) || !nearlyEq(py, 2.0)) {
        std::cerr << "FAIL: Bezier start\n";
        return EXIT_FAILURE;
    }

    swing_trajectory::evalSwingPlanarBezier(1.0, 0.0, 1.0, 2.0, 4.0, 5.0, 0.0, 0.0, 0.0, 0.0, &px, &py, &dpx, &dpy);
    if (!nearlyEq(px, 4.0) || !nearlyEq(py, 5.0)) {
        std::cerr << "FAIL: Bezier end\n";
        return EXIT_FAILURE;
    }

    const double m0x = 0.3;
    const double m0y = 0.0;
    swing_trajectory::evalSwingPlanarBezier(0.0, 0.0, 0.0, 0.0, 1.0, 0.0, m0x, m0y, 0.0, 0.0, &px, &py, &dpx, &dpy);
    if (!nearlyEq(dpx, m0x) || !nearlyEq(dpy, m0y)) {
        std::cerr << "FAIL: tangent at u=0 should match m0 when ease=0\n";
        return EXIT_FAILURE;
    }

    const double w0 = swing_trajectory::timeWarp(0.25, 1.0);
    const double w1 = swing_trajectory::timeWarp(0.25, 0.0);
    if (!(std::abs(w0 - 0.25) > 0.02) || !nearlyEq(w1, 0.25)) {
        std::cerr << "FAIL: time warp ease should change interior mapping\n";
        return EXIT_FAILURE;
    }

    if (!nearlyEq(swing_trajectory::timeWarp(0.0, 1.0), 0.0) ||
        !nearlyEq(swing_trajectory::timeWarp(1.0, 1.0), 1.0) ||
        !nearlyEq(swing_trajectory::timeWarpDeriv(0.0, 1.0), 1.0) ||
        !nearlyEq(swing_trajectory::timeWarpDeriv(1.0, 1.0), 1.0)) {
        std::cerr << "FAIL: time warp should preserve endpoint positions and slopes\n";
        return EXIT_FAILURE;
    }

    const double m1x = -0.2;
    swing_trajectory::evalSwingPlanarBezier(
        0.0, 1.0, 0.0, 0.0, 1.0, 0.0, m0x, m0y, m1x, 0.0, &px, &py, &dpx, &dpy);
    if (!nearlyEq(dpx, m0x)) {
        std::cerr << "FAIL: eased Bezier should preserve the liftoff tangent\n";
        return EXIT_FAILURE;
    }
    swing_trajectory::evalSwingPlanarBezier(
        1.0, 1.0, 0.0, 0.0, 1.0, 0.0, m0x, m0y, m1x, 0.0, &px, &py, &dpx, &dpy);
    if (!nearlyEq(dpx, m1x)) {
        std::cerr << "FAIL: eased Bezier should preserve the touchdown tangent\n";
        return EXIT_FAILURE;
    }

    // Earlier vertical ascent preserves the planar path, apex and descent.
    SwingPlanCommit plan;
    plan.p3x = 0.06;
    plan.swing_height_m = 0.025;
    plan.swing_span = 0.18;
    for (const double tau : {0.0, 0.20, 0.5, 0.75, 1.0}) {
        Vec3 eased{}, eased_vel{}, earlier{}, earlier_vel{};
        evalSwingPlan(plan, tau, eased, eased_vel);
        evalSwingPlan(plan, tau, earlier, earlier_vel, false);
        if (!nearlyEq(eased.x, earlier.x) || !nearlyEq(eased_vel.x, earlier_vel.x) ||
            (tau == 0.20 ? earlier.z <= eased.z :
             (!nearlyEq(eased.z, earlier.z) || !nearlyEq(eased_vel.z, earlier_vel.z)))) {
            std::cerr << "FAIL: vertical ascent must advance lift without changing XY, apex or landing\n";
            return EXIT_FAILURE;
        }
    }

    plan.p0y = plan.p3y = plan.anchor_y = -0.20;
    plan.m0x = 0.018;
    const Vec3 planted{0.08, -0.12, -0.14};
    const double remaining = 0.6;
    const auto delayed = retimeSwingFromPlantedTarget(plan, planted, remaining);
    Vec3 released{}, release_velocity{}, landing{}, landing_velocity{};
    evalSwingPlan(delayed, 0.0, released, release_velocity);
    evalSwingPlan(delayed, 1.0, landing, landing_velocity);
    if (!nearlyEq(vecNorm(released - planted), 0.0) ||
        !nearlyEq(release_velocity.x, plan.m0x / plan.swing_span) ||
        !nearlyEq(std::hypot(landing.x - planted.x, landing.y - planted.y), remaining * plan.p3x) ||
        !nearlyEq(delayed.swing_span, remaining * plan.swing_span) ||
        !nearlyEq(delayed.swing_height_m, remaining * plan.swing_height_m)) {
        std::cerr << "FAIL: delayed swing must start at the planted target and fit the remaining slot\n";
        return EXIT_FAILURE;
    }

    using body_controller_detail::issuedSwingEntryWeight;
    if (!nearlyEq(issuedSwingEntryWeight(0.0), 1.0) ||
        !nearlyEq(issuedSwingEntryWeight(0.5), 0.5) ||
        !nearlyEq(issuedSwingEntryWeight(1.0), 0.0) ||
        !nearlyEq(issuedSwingEntryWeight(-0.01), 1.0) ||
        !nearlyEq(issuedSwingEntryWeight(1.01), 0.0) ||
        1.0 - issuedSwingEntryWeight(1e-4) > 4e-8 ||
        issuedSwingEntryWeight(1.0 - 1e-4) > 4e-8) {
        std::cerr << "FAIL: issued entry must preserve the release pose and fade smoothly before the apex\n";
        return EXIT_FAILURE;
    }

    using body_controller_detail::issuedSwingEntryCorrection;
    using body_controller_detail::issuedSwingEntrySlope;
    using body_controller_detail::issuedSwingLiftOffset;
    const Vec3 up = Mat3::rotY(0.2) * Vec3{0.0, 0.0, 1.0};
    const Vec3 lateral = Mat3::rotY(0.2) * Vec3{0.07, 0.0, 0.0};
    const Vec3 entry = lateral - up * 0.03;
    const Vec3 lift_offset = issuedSwingLiftOffset(entry, up);
    if (vecNorm(lift_offset + up * 0.03) > 1e-12 ||
        vecNorm(issuedSwingLiftOffset(lateral + up * 0.03, up)) > 1e-12 ||
        vecNorm(issuedSwingEntryCorrection(entry, lift_offset, 0.0) - entry) > 1e-12 ||
        vecNorm(issuedSwingEntryCorrection(entry, lift_offset, 0.5) - lateral * 0.5) > 1e-12 ||
        vecNorm(issuedSwingEntryCorrection(entry, lift_offset, 1.0)) > 1e-12 ||
        !nearlyEq(issuedSwingEntrySlope(0.0), 0.0) ||
        !nearlyEq(issuedSwingEntrySlope(1.0), 0.0)) {
        std::cerr << "FAIL: lift-first entry must preserve takeoff, remove preload early and preserve the apex\n";
        return EXIT_FAILURE;
    }

    const WaveSwingSlotClaim claim{1'000'000, 0.433106};
    const auto reserved = WaveSwingReservation::book(5, claim, 1'005'000, .005, true);
    if (!reserved || reserved->deadline_us != 1'433'106 ||
        !reserved->phase(1'190'000, .005, true) ||
        reserved->phase(1'190'000, .005, false) ||
        reserved->phase(1'433'106, .005, true) ||
        reserved->phase(999'999, .005, true) ||
        WaveSwingReservation::book(5, claim, 1'005'000, .005, false) ||
        WaveSwingReservation::book(5, claim, 1'010'000, .005, true) ||
        WaveSwingReservation::book(5, {1'000'000, .501}, 1'005'000, .005, true)) {
        std::cerr << "FAIL: WAVE booking must keep a fresh fitted deadline, capped and subject to live support\n";
        return EXIT_FAILURE;
    }

    if (waveSwingMayLift(true, true) ||
        waveSwingMayLift(false, false) ||
        !waveSwingMayLift(true, false) ||
        !waveSwingFootLoaded(true, 1.01, false) ||
        waveSwingFootLoaded(true, 1.0, true) ||
        waveSwingFootLoaded(true, 0.99, false) ||
        !waveSwingFootLoaded(false, 0.0, true) ||
        waveSwingFootLoaded(false, 4.0, false) ||
        waveSwingSupportCoversSlot(2, 0.01, 0.0, true, false) ||
        waveSwingSupportCoversSlot(3, -0.001, 0.0, true, false) ||
        waveSwingSupportCoversSlot(3, 0.01, 0.21, true, false) ||
        waveSwingSupportCoversSlot(3, 0.01, 0.0, false, false) ||
        waveSwingSupportCoversSlot(3, 0.01, 0.0, true, true) ||
        !waveSwingSupportCoversSlot(3, 0.0, 0.20, true, false)) {
        std::cerr << "FAIL: swing execution must wait for three supporting feet and a load at or under 1 N\n";
        return EXIT_FAILURE;
    }
    {
        SupportAssessment path{};
        // Wide triangle centered on the origin so the exchange margin still fits.
        path.foot_xy_body_m = {{{0.20, 0.20}, {0.20, -0.20}, {-0.25, 0.0},
                                {0.0, 0.25}, {0.0, -0.25}, {-0.20, 0.20}}};
        path.support_point_source.fill(SupportPointSource::JointFk);
        path.projected_com_xy_m = {0.0, 0.0};
        const std::array legs{0, 1, 2};
        if (!measuredHandoffBodyWithinPath(0.0, path, legs, 0.008, 0.002) ||
            measuredHandoffBodyWithinPath(0.21, path, legs, 0.008, 0.002)) {
            std::cerr << "FAIL: measured handoff path membership must accept level COM in-triangle and reject over-tilt\n";
            return EXIT_FAILURE;
        }
        path.projected_com_xy_m = {0.50, 0.50};
        if (measuredHandoffBodyWithinPath(0.0, path, legs, 0.008, 0.002)) {
            std::cerr << "FAIL: measured handoff path membership must reject COM outside the booked triangle\n";
            return EXIT_FAILURE;
        }
        path.projected_com_xy_m = {0.0, 0.0};
        path.support_point_source[1] = SupportPointSource::Nominal;
        if (measuredHandoffBodyWithinPath(0.0, path, legs, 0.008, 0.002)) {
            std::cerr << "FAIL: measured handoff path membership requires JointFk geometry on all booked feet\n";
            return EXIT_FAILURE;
        }
    }
    const double budget = waveSwingActuatorBudgetS();
    if (!(budget > 0.08 && budget < 0.12)) {
        std::cerr << "FAIL: actuator budget must include the 25 rad/s lag and the 0.20 rad trail\n";
        return EXIT_FAILURE;
    }
    const double spare_lead = std::min(0.20, budget / 1.0);
    if (!nearlyEq(limitSwingTauToActuator(0.4, 1.0, 0.2), 0.4 + spare_lead) ||
        !nearlyEq(limitSwingTauToActuator(0.4, 0.2, 1.0), 0.4) ||
        !nearlyEq(limitSwingTauToActuator(0.05, 0.2, 1.0), 0.05) ||
        !nearlyEq(limitSwingTauToActuator(0.8, 1.0, 0.2), 0.8 + spare_lead * 0.4) ||
        !nearlyEq(limitSwingTauToActuator(1.0, 1.0, 0.2), 1.0) ||
        !nearlyEq(limitSwingTauToActuator(0.4, 0.0, 1.0), 0.4)) {
        std::cerr << "FAIL: a swing that does not fit the slot must stay on the schedule, and spare time only leads the ascent\n";
        return EXIT_FAILURE;
    }

    const RateFeasibleSwing fitted{.lift_s = .18, .arrival_s = .425, .duration_s = .43};
    SupportAssessment support{};
    support.foot_xy_body_m = {{{0, 0}, {-1, -1}, {1, -1}, {1, 1}, {0, 1}, {-1, 0}}};
    support.effective_support = {{true, true, true, false, true, false}};
    const auto group = selectWaveReceivingGroup(support, 0, 4, .01, .01);
    if (!group || group->legs != std::array{1, 2, 4} ||
        std::abs(group->load_share[0] - .25) > 1e-12 ||
        std::abs(group->load_share[1] - .25) > 1e-12 ||
        std::abs(group->load_share[2] - .50) > 1e-12 ||
        selectWaveReceivingGroup(support, 4, -1, .01, .01) ||
        selectWaveReceivingGroup(support, 0, 3, .01, .01)) {
        std::cerr << "FAIL: WAVE support triangle must exclude the donor and carry the projected load\n";
        return EXIT_FAILURE;
    }
    support.effective_support[5] = true;
    const auto longer_group = selectWaveReceivingGroup(support, 0, 4, .01, .01,
        [](const WaveReceivingGroup& trial) {
            return std::find(trial.legs.begin(), trial.legs.end(), 5) != trial.legs.end() ? .48 : .18;
        });
    if (!longer_group || longer_group->legs != std::array{2, 4, 5}) {
        std::cerr << "FAIL: a feasible support triangle with more time must win over margin alone\n";
        return EXIT_FAILURE;
    }
    using Transfer = WaveLoadTransfer::Decision;
    WaveLoadTransfer transfer;
    if (transfer.update(true, false, 1, false) != Transfer::Inactive ||
        transfer.update(true, true, 2, false) != Transfer::Started ||
        transfer.update(true, false, 3, true) != Transfer::Holding ||
        transfer.update(true, false, 3, true) != Transfer::Holding ||
        transfer.update(true, false, 5, true) != Transfer::Holding ||
        transfer.update(true, false, 6, true) != Transfer::Released ||
        transfer.update(true, false, 7, false) != Transfer::Inactive ||
        transfer.update(true, true, 9, false) != Transfer::Started ||
        transfer.update(false, false, 10, true) != Transfer::Skipped ||
        transfer.pending()) {
        std::cerr << "FAIL: late WAVE release must wait for fresh support or skip the window\n";
        return EXIT_FAILURE;
    }

    using StepOutcome = WaveStepExecutor::Outcome;
    DeferredWaveSwing deferred;
    if (!deferred.start(1'000'000, 1, .02) ||
        deferred.observe(1'005'000, 2, true, true, 0, true) != StepOutcome::Running ||
        deferred.observe(1'010'000, 3, true, false, .004, false) != StepOutcome::Running ||
        deferred.observe(1'020'000, 5, true, false, .004, false) != StepOutcome::Running ||
        deferred.observe(1'025'000, 6, true, true, 0, true) != StepOutcome::Running ||
        deferred.observe(1'030'000, 7, true, true, 0, true) != StepOutcome::Running ||
        deferred.observe(1'035'000, 8, true, false, .004, false) != StepOutcome::Running ||
        deferred.observe(1'040'000, 9, true, false, .004, false) != StepOutcome::Running ||
        deferred.observe(1'300'000, 61, true, true, 0, true) != StepOutcome::Running ||
        deferred.observe(1'305'000, 62, true, true, 0, false) != StepOutcome::Running ||
        deferred.observe(1'310'000, 63, true, true, 0, true) != StepOutcome::Running ||
        deferred.observe(1'315'000, 64, true, true, 0, true) != StepOutcome::Landed ||
        deferred.active() || !deferred.started()) {
        std::cerr << "FAIL: deferred ordinary swing requires fresh clearance and loaded touchdown\n";
        return EXIT_FAILURE;
    }
    deferred = {};
    if (!deferred.start(2'000'000, 1, 0) ||
        deferred.observe(2'585'000, 118, true, true, 0, true) != StepOutcome::MissedLift) {
        std::cerr << "FAIL: a deferred swing that stays grounded must expire\n";
        return EXIT_FAILURE;
    }
    WaveStepExecutor step;
    if (step.commit(5, 1'000'000, 1, false, fitted, 0) ||
        !step.commit(5, 1'000'000, 1, true, fitted, 0) ||
        step.commit(2, 1'005'000, 2, true, fitted, 0) ||
        step.observe(1'190'000, 39, true, false, .003) != StepOutcome::Running ||
        step.observe(1'195'000, 40, true, false, .003) != StepOutcome::Running ||
        step.observe(1'425'000, 86, true, true, 0) != StepOutcome::Running ||
        step.observe(1'430'000, 87, true, true, 0) != StepOutcome::Landed ||
        step.active()) {
        std::cerr << "FAIL: WAVE executor must keep the granted clock and confirm flight before landing\n";
        return EXIT_FAILURE;
    }
    if (!step.commit(5, 2'000'000, 100, true, fitted, 0) ||
        step.observe(2'425'000, 185, true, true, 0) != StepOutcome::Running ||
        step.observe(2'430'000, 186, true, true, 0) != StepOutcome::MissedLift ||
        !step.commit(5, 3'000'000, 200, true, fitted, 0) ||
        step.observe(3'005'000, 200, true, false, .01) != StepOutcome::Interrupted ||
        !step.commit(5, 4'000'000, 300, true, fitted, 0) ||
        step.observe(4'515'000, 403, true, false, .01) != StepOutcome::LandingTimeout) {
        std::cerr << "FAIL: WAVE executor must distinguish grounded, stale, and uncompleted steps\n";
        return EXIT_FAILURE;
    }
    auto alternate = fitted;
    alternate.lift_s = .050;
    alternate.arrival_s = .135;
    alternate.duration_s = .165;
    const auto prepare_alternate_landing = [&] {
        step = {};
        return step.commit(5, 5'000'000, 400, true, alternate, 0.0, true, .025, .050,
                           std::nullopt, true) &&
            !step.needsAlternateLandingSample(5'135'000) &&
            step.observe(5'060'000, 412, true, false, .003) == StepOutcome::Running &&
            step.observe(5'065'000, 413, true, false, .003) == StepOutcome::Running &&
            !step.needsAlternateLandingSample(5'145'000) &&
            step.needsAlternateLandingSample(5'150'000);
    };
    if (!prepare_alternate_landing() ||
        step.observe(5'210'000, 442, true, true, 0, true) != StepOutcome::Running ||
        step.observe(5'215'000, 443, true, true, 0, true) != StepOutcome::Landed ||
        step.needsAlternateLandingSample(5'220'000) ||
        !prepare_alternate_landing() ||
        step.observe(5'210'000, 442, true, true, 0, true) != StepOutcome::Running ||
        step.observe(5'215'000, 443, true, true, 0, false) != StepOutcome::LandingTimeout ||
        !prepare_alternate_landing() ||
        step.observe(5'210'000, 442, true, true, 0, true) != StepOutcome::Running ||
        step.observe(5'220'000, 444, true, true, 0, true) != StepOutcome::LandingTimeout) {
        std::cerr << "FAIL: alternate touchdown needs two loaded samples after arrival and by the original deadline\n";
        return EXIT_FAILURE;
    }
    WaveStepExecutor::SupportReservation support_reservation;
    for (const int foot : {1, 2, 4}) support_reservation.stance_world[foot] = Vec3{};
    constexpr auto incoming = std::uint64_t{1} << ((1u << 1) | (1u << 2) | (1u << 5));
    constexpr auto different = std::uint64_t{1} << ((1u << 1) | (1u << 4) | (1u << 5));
    const auto guardedFlight = [&] {
        return step.commit(5, 1'000'000, 1, true, fitted, 0, false, 0.0, .05, support_reservation) &&
            step.observe(1'190'000, 39, true, false, .003, false, false,
                WaveStepExecutor::SupportSample{true, 0}) == StepOutcome::Running &&
            step.observe(1'195'000, 40, true, false, .003, false, false,
                WaveStepExecutor::SupportSample{true, 0}) == StepOutcome::Running;
    };
    const auto verifyLanding = [&](std::uint64_t now, std::uint64_t sample, bool old, std::uint64_t next) {
        return step.observe(now, sample, true, true, 0, true, false,
                            WaveStepExecutor::SupportSample{old, next});
    };
    if (!guardedFlight() || verifyLanding(1'425'000, 86, true, incoming) != StepOutcome::Running ||
        verifyLanding(1'430'000, 87, false, incoming) != StepOutcome::Landed || step.supportReservation() ||
        !guardedFlight() || verifyLanding(1'425'000, 86, false, incoming) != StepOutcome::SupportLost ||
        !guardedFlight() || verifyLanding(1'425'000, 86, true, incoming) != StepOutcome::Running ||
        verifyLanding(1'430'000, 87, false, different) != StepOutcome::SupportLost ||
        !guardedFlight() || verifyLanding(1'425'000, 86, true, incoming) != StepOutcome::Running ||
        verifyLanding(1'435'000, 88, false, incoming) != StepOutcome::SupportLost) {
        std::cerr << "FAIL: reserved WAVE swing requires the same fresh receiving triangle on two samples\n";
        return EXIT_FAILURE;
    }

    WaveStepExecutor::SupportReservation backup_reservation;
    backup_reservation.primary_mask = (1u << 1) | (1u << 2) | (1u << 4);
    backup_reservation.standby_mask = 1u << 0;
    constexpr unsigned backup_mask = (1u << 0) | (1u << 1) | (1u << 4);
    constexpr auto backup = std::uint64_t{1} << backup_mask;
    const auto prep = [&](std::uint64_t time, std::uint64_t sample, bool primary) {
        return step.observe(time, sample, true, false, .003, false, false,
                            WaveStepExecutor::SupportSample{primary, 0, backup});
    };
    if (!step.commit(5, 1'000'000, 1, true, fitted, 0, false, 0.0, .05, backup_reservation) ||
        prep(1'005'000, 2, true) != StepOutcome::Running ||
        prep(1'010'000, 3, false) != StepOutcome::Running ||
        step.currentSupportMask() != backup_mask ||
        step.observe(1'015'000, 3, false, false, 0) != StepOutcome::Interrupted ||
        !step.commit(5, 1'000'000, 1, true, fitted, 0, false, 0.0, .05, backup_reservation) ||
        prep(1'005'000, 2, false) != StepOutcome::SupportLost ||
        !step.commit(5, 1'000'000, 1, true, fitted, 0, false, 0.0, .05, backup_reservation) ||
        prep(1'005'000, 2, true) != StepOutcome::Running ||
        prep(1'015'000, 4, false) != StepOutcome::SupportLost) {
        std::cerr << "FAIL: a preconfirmed standby triangle must be fresh and loaded to take over\n";
        return EXIT_FAILURE;
    }

    // Issued anchors are commands, so owning them does not qualify an
    // alternate triangle without fresh measured support.
    auto issued_reservation = backup_reservation;
    issued_reservation.tracks_issued_stance = true;
    WaveStepExecutor issued_step;
    const auto commit_issued = [&] {
        return issued_step.commit(5, 1'000'000, 1, true, fitted, 0, false, 0.0, .05, issued_reservation);
    };
    if (commit_issued()) {
        std::cerr << "FAIL: issued reservation needs an anchor for every reserved foot\n";
        return EXIT_FAILURE;
    }
    for (int foot : {0, 1, 2, 4, 5}) issued_reservation.stance_world[foot] = Vec3{};
    if (commit_issued()) {
        std::cerr << "FAIL: issued reservation cannot anchor the departing foot\n";
        return EXIT_FAILURE;
    }
    issued_reservation.stance_world[5].reset();
    if (!commit_issued() ||
        issued_step.observe(1'005'000, 2, true, false, .003, false, false,
            WaveStepExecutor::SupportSample{false, 0, backup}) != StepOutcome::SupportLost) {
        std::cerr << "FAIL: issued stance ownership cannot replace measured support qualification\n";
        return EXIT_FAILURE;
    }

    backup_reservation.initial_triangles = backup;
    if (!step.commit(5, 1'000'000, 1, true, fitted, 0, false, 0.0, .05, backup_reservation) ||
        prep(1'005'000, 2, false) != StepOutcome::Running ||
        step.currentSupportMask() != backup_mask ||
        step.observe(1'010'000, 2, false, false, 0) != StepOutcome::Interrupted) {
        std::cerr << "FAIL: the launch sample must carry into immediate support reallocation\n";
        return EXIT_FAILURE;
    }
    backup_reservation.allow_prequalified_backups = true;
    const auto start_with_prequalified_backup = [&] {
        return step.commit(5, 1'000'000, 1, true, fitted, 0, false, 0.0, .05, backup_reservation) &&
            step.observe(1'005'000, 2, true, false, .003, false, false,
                         WaveStepExecutor::SupportSample{true, 0}) == StepOutcome::Running;
    };
    if (!start_with_prequalified_backup() ||
        prep(1'010'000, 3, false) != StepOutcome::Running ||
        step.currentSupportMask() != backup_mask ||
        step.observe(1'015'000, 4, true, false, .003, false, false,
                     WaveStepExecutor::SupportSample{false, 0}) != StepOutcome::SupportLost ||
        !start_with_prequalified_backup() ||
        prep(1'015'000, 4, false) != StepOutcome::SupportLost) {
        std::cerr << "FAIL: a reserved standby may reload after a dip, but needs fresh uninterrupted evidence\\n";
        return EXIT_FAILURE;
    }

    backup_reservation.allow_interval_continuation = true;
    const WaveStepExecutor::SupportSample grounded_backup{true, 0, backup};
    WaveStepExecutor::SupportSample interval_backup{false, 0};
    interval_backup.interval_triangles = backup;
    const auto start_with_grounded_backup = [&] {
        return step.commit(5, 1'000'000, 1, true, fitted, 0, false, 0.0, .05, backup_reservation) &&
            step.observe(1'005'000, 2, true, false, .003, false, false, grounded_backup) == StepOutcome::Running;
    };
    if (!start_with_grounded_backup() ||
        step.observe(1'010'000, 3, true, false, .003, false, false, interval_backup) != StepOutcome::Running ||
        !step.usedIntervalContinuation() || step.currentSupportMask() != backup_mask ||
        step.observe(1'015'000, 4, true, false, .003, false, false, interval_backup) != StepOutcome::SupportLost ||
        !start_with_grounded_backup()) {
        std::cerr << "FAIL: a grounded standby may bridge one measured load interval only\n";
        return EXIT_FAILURE;
    }
    interval_backup.toe_world_z[0] = .002;
    if (step.observe(1'010'000, 3, true, false, .003, false, false, interval_backup) != StepOutcome::SupportLost) {
        std::cerr << "FAIL: a raised standby must not bridge an endpoint gap\n";
        return EXIT_FAILURE;
    }

    backup_reservation.initial_triangles |= std::uint64_t{1} << backup_reservation.primary_mask;
    backup_reservation.initial_support_toe_z.emplace();
    interval_backup.toe_world_z[0] = 0.0;
    const auto commit_with_grounded_entry = [&] {
        return step.commit(5, 1'000'000, 1, true, fitted, 0, false, 0.0, .05, backup_reservation);
    };
    if (!commit_with_grounded_entry() ||
        step.observe(1'005'000, 2, true, false, .003, false, false, interval_backup) != StepOutcome::Running ||
        !step.usedIntervalContinuation() || step.currentSupportMask() != backup_mask ||
        step.observe(1'010'000, 3, true, false, .003, false, false, interval_backup) != StepOutcome::SupportLost ||
        !commit_with_grounded_entry() ||
        step.observe(1'010'000, 3, true, false, .003, false, false, interval_backup) != StepOutcome::SupportLost) {
        std::cerr << "FAIL: measured entry may bridge only the immediately following load interval\n";
        return EXIT_FAILURE;
    }
    backup_reservation.initial_support_toe_z.reset();
    backup_reservation.allow_prequalified_backups = false;
    backup_reservation.initial_triangles = 0;
    backup_reservation.allow_interval_continuation = true;
    const WaveStepExecutor::SupportSample planted_support{true, 0, 0, true, {}};
    if (!step.commit(5, 1'000'000, 1, true, fitted, 0, false, 0.0, .05, backup_reservation) ||
        step.observe(1'190'000, 39, true, false, .003, false, false, planted_support) != StepOutcome::Running ||
        step.observe(1'195'000, 40, true, false, .003, false, false, planted_support) != StepOutcome::Running ||
        verifyLanding(1'425'000, 86, true, 0) != StepOutcome::Running ||
        verifyLanding(1'430'000, 87, true, 0) != StepOutcome::Landed) {
        std::cerr << "FAIL: a loaded return can keep the currently valid support triangle\n";
        return EXIT_FAILURE;
    }
    const WaveStepExecutor::SupportSample interval_only{false, 0, 0, true, {}};
    if (!step.commit(5, 1'000'000, 1, true, fitted, 0, false, 0.0, .05, backup_reservation) ||
        step.observe(1'005'000, 2, true, false, .003, false, false, planted_support) != StepOutcome::Running ||
        step.observe(1'010'000, 3, true, false, .003, false, false, interval_only) != StepOutcome::Running ||
        !step.usedIntervalContinuation() ||
        step.observe(1'015'000, 4, true, false, .003, false, false, interval_only) != StepOutcome::SupportLost) {
        std::cerr << "FAIL: interval-only support must expire after one sample\n";
        return EXIT_FAILURE;
    }

    const WaveStepExecutor::SupportSample planted_with_backup{true, 0, backup, true, {}};
    const WaveStepExecutor::SupportSample interval_with_backup{false, 0, backup, true, {}};
    const auto reach_endpoint_gap = [&] {
        return step.commit(5, 1'000'000, 1, true, fitted, 0, false, 0.0, .05, backup_reservation) &&
            step.observe(1'005'000, 2, true, false, .003, false, false, planted_with_backup) == StepOutcome::Running &&
            step.observe(1'010'000, 3, true, false, .003, false, false, interval_with_backup) == StepOutcome::Running &&
            step.usedIntervalContinuation() && step.currentSupportMask() == backup_reservation.primary_mask;
    };
    if (!reach_endpoint_gap() ||
        step.observe(1'015'000, 4, true, false, .003, false, false, planted_support) != StepOutcome::Running ||
        step.currentSupportMask() != backup_reservation.primary_mask ||
        step.observe(1'020'000, 4, false, false, 0) != StepOutcome::Interrupted ||
        !reach_endpoint_gap() ||
        step.observe(1'015'000, 4, true, false, .003, false, false, interval_with_backup) != StepOutcome::Running ||
        step.usedIntervalContinuation() || step.currentSupportMask() != backup_mask ||
        step.observe(1'020'000, 4, false, false, 0) != StepOutcome::Interrupted) {
        std::cerr << "FAIL: an endpoint gap retains the current triangle for one tick or hands off on fresh proof\n";
        return EXIT_FAILURE;
    }

    // Start with a separately certified receiver triangle. Its live
    // endpoints take priority over an interval on the old triangle.
    backup_reservation.prefer_measured_backup = true;
    backup_reservation.allow_prequalified_backups = true;
    backup_reservation.initial_triangles = backup | (std::uint64_t{1} << backup_reservation.primary_mask);
    backup_reservation.initial_support_toe_z.emplace();
    if (!commit_with_grounded_entry() ||
        step.observe(1'005'000, 2, true, false, .003, false, false, planted_with_backup) != StepOutcome::Running ||
        step.observe(1'010'000, 3, true, false, .003, false, false, interval_with_backup) != StepOutcome::Running ||
        step.usedIntervalContinuation() || step.currentSupportMask() != backup_mask ||
        step.observe(1'015'000, 4, true, false, .003, false, false, interval_only) != StepOutcome::Running ||
        !step.usedIntervalContinuation() ||
        step.observe(1'020'000, 5, true, false, .003, false, false, interval_only) != StepOutcome::SupportLost) {
        std::cerr << "FAIL: a prepared live backup preserves the one-interval budget for the next sample\n";
        return EXIT_FAILURE;
    }
    backup_reservation.prefer_measured_backup = false;
    backup_reservation.allow_prequalified_backups = false;
    backup_reservation.initial_support_toe_z.reset();
    backup_reservation.initial_triangles = 0;

    auto late_vertical = fitted;
    late_vertical.lift_s = .05;
    late_vertical.descent_start_s = .10;
    late_vertical.arrival_s = .20;
    late_vertical.duration_s = .22;
    late_vertical.world_departure = WaveWorldDeparture{{}, {0, 0, .01}, {.01, 0, 0}};
    backup_reservation.allow_late_vertical_landing = true;
    if (!step.commit(5, 2'000'000, 1, true, late_vertical, 0, false, 0.0, .05, backup_reservation) ||
        step.observe(2'100'000, 21, true, false, .001, false, false, planted_support) != StepOutcome::Running ||
        step.observe(2'105'000, 22, true, false, .003, false, false, planted_support) != StepOutcome::Running ||
        step.observe(2'110'000, 23, true, false, .003, false, false, planted_support) != StepOutcome::Running ||
        !nearlyEq(step.worldTarget(2'195'000, 0.0)->x, 0.0) ||
        step.observe(2'135'000, 24, true, true, .003, true, false, planted_support) != StepOutcome::Running ||
        step.observe(2'140'000, 25, true, true, 0, true, false, planted_support) != StepOutcome::Running ||
        step.observe(2'145'000, 26, true, true, 0, false, false, planted_support) != StepOutcome::Running ||
        step.observe(2'150'000, 27, true, true, 0, true, false, planted_support) != StepOutcome::Running ||
        step.observe(2'155'000, 28, true, true, 0, true, false, planted_support) != StepOutcome::Landed) {
        std::cerr << "FAIL: a vertical return may close early on two loaded samples in its ground band\n";
        return EXIT_FAILURE;
    }
    const auto clear_before_cutoff = [&](const RateFeasibleSwing& plan) {
        return step.commit(5, 2'000'000, 1, true, plan, 0, false, 0.0, .05, backup_reservation) &&
            step.observe(2'095'000, 20, true, false, .003, false, false, planted_support) == StepOutcome::Running &&
            step.observe(2'100'000, 21, true, false, .003, false, false, planted_support) == StepOutcome::Running;
    };
    backup_reservation.accept_fixed_xy_touchdown = true;
    auto fixed_xy = late_vertical;
    fixed_xy.world_departure->landing_world.x = 0.0;
    if (!clear_before_cutoff(fixed_xy) ||
        step.observe(2'140'000, 29, true, true, 0, true, false, planted_support) != StepOutcome::Running ||
        step.observe(2'145'000, 30, true, true, 0, false, false, planted_support) != StepOutcome::Running ||
        step.observe(2'150'000, 31, true, true, 0, true, false, planted_support) != StepOutcome::Running ||
        step.observe(2'155'000, 32, true, true, 0, true, false, planted_support) != StepOutcome::Landed ||
        !clear_before_cutoff(late_vertical) ||
        step.observe(2'140'000, 29, true, true, 0, true, false, planted_support) != StepOutcome::Running ||
        step.observe(2'145'000, 30, true, true, 0, true, false, planted_support) != StepOutcome::Running ||
        step.observe(2'200'000, 41, true, true, 0, true, false, planted_support) != StepOutcome::Running ||
        step.observe(2'205'000, 42, true, true, 0, true, false, planted_support) != StepOutcome::Landed) {
        std::cerr << "FAIL: early fixed-XY touchdown needs fresh load and cannot end a horizontal stroke\n";
        return EXIT_FAILURE;
    }
    backup_reservation.accept_fixed_xy_touchdown = false;
    backup_reservation.allow_late_vertical_landing = false;

    auto probe_swing = fitted;
    probe_swing.lift_s = probe_swing.descent_start_s = .04;
    probe_swing.arrival_s = .13;
    probe_swing.duration_s = .28;
    backup_reservation.allow_apex_search = true;
    if (!step.commit(5, 1'000'000, 1, true, probe_swing, 0, false, .12, .05, backup_reservation) ||
        step.observe(1'045'000, 2, true, true, .001, true, false, planted_support) != StepOutcome::Running ||
        step.apexExtension(1'045'000, 0) != 0.0 ||
        step.observe(1'125'000, 3, true, false, .001, false, false, planted_support) != StepOutcome::Running ||
        std::abs(step.apexExtension(1'125'000, 0) - .004) > 1e-9 ||
        step.observe(1'130'000, 3, false, false, 0) != StepOutcome::Interrupted) {
        std::cerr << "FAIL: the apex extension must use only remaining unloaded ascent time\n";
        return EXIT_FAILURE;
    }

    if (!step.commit(5, 5'000'000, 500, true, fitted, 0) ||
        step.observe(5'100'000, 520, true, false, .004) != StepOutcome::Running ||
        step.observe(5'105'000, 521, true, false, .004) != StepOutcome::Running ||
        step.observe(5'430'000, 586, true, false, .001) != StepOutcome::Running ||
        step.descentExtension() != 0.0 ||
        step.observe(5'470'000, 594, true, false, .001) != StepOutcome::Running ||
        std::abs(step.descentExtension() - 0.007) > 1e-9 ||
        step.observe(5'475'000, 595, true, true, 0.0) != StepOutcome::Running ||
        std::abs(step.descentExtension() - 0.007) > 1e-9 ||
        step.observe(5'480'000, 596, true, true, 0.0) != StepOutcome::Landed) {
        std::cerr << "FAIL: only an observed flight may search below the endpoint, and contact stops extension\n";
        return EXIT_FAILURE;
    }
    const RateFeasibleSwing settling{.lift_s = .08, .arrival_s = .15, .duration_s = .20};
    if (!step.commit(5, 6'000'000, 600, true, settling, 0, true) ||
        step.observe(6'100'000, 620, true, false, .004) != StepOutcome::Running ||
        step.observe(6'105'000, 621, true, false, .004) != StepOutcome::Running ||
        step.observe(6'170'000, 634, true, false, .004) != StepOutcome::Running ||
        !nearlyEq(step.descentExtension(), .0035) ||
        step.observe(6'190'000, 638, true, true, 0.0) != StepOutcome::Running ||
        step.observe(6'195'000, 639, true, true, 0.0) != StepOutcome::Running ||
        step.observe(6'200'000, 640, true, true, 0.0) != StepOutcome::Landed) {
        std::cerr << "FAIL: an early landing search must preserve the step's booked slot and contact proof\n";
        return EXIT_FAILURE;
    }
    RateFeasibleSwing waiting{.lift_s = .08, .arrival_s = .15, .duration_s = .25};
    waiting.lift.joint_state[COXA].pos_rad = AngleRad{.12};
    const auto coxaAt = [&](std::uint64_t now, double lookahead = 0.0) {
        return step.sample(now, lookahead).joint_state[COXA].pos_rad.value;
    };
    if (step.commit(5, 7'000'000, 700, true, waiting, 0, true, .11) ||
        !step.commit(5, 7'000'000, 700, true, waiting, 0, true, .08) ||
        !nearlyEq(coxaAt(7'080'000, .005), .12) ||
        step.observe(7'105'000, 721, true, false, .004) != StepOutcome::Running ||
        !nearlyEq(coxaAt(7'105'000, .005), .12) ||
        step.observe(7'110'000, 722, true, false, .004) != StepOutcome::Running ||
        !nearlyEq(coxaAt(7'145'000), waiting.sample(.115).joint_state[COXA].pos_rad.value) ||
        step.observe(7'175'000, 735, true, false, .001) != StepOutcome::Running ||
        step.descentExtension() != 0 ||
        step.observe(7'190'000, 738, true, true, 0) != StepOutcome::Running ||
        step.observe(7'195'000, 739, true, true, 0) != StepOutcome::Running ||
        step.observe(7'245'000, 749, true, true, 0) != StepOutcome::Running ||
        step.observe(7'250'000, 750, true, true, 0) != StepOutcome::Landed) {
        std::cerr << "FAIL: an apex dwell must honor fresh clearance and retain the landing clock\n";
        return EXIT_FAILURE;
    }
    if (!step.commit(5, 8'000'000, 800, true, waiting, 0, true, .08) ||
        !nearlyEq(coxaAt(8'160'000), .12) ||
        !nearlyEq(coxaAt(8'165'000), waiting.sample(.085).joint_state[COXA].pos_rad.value) ||
        step.observe(8'245'000, 849, true, true, 0) != StepOutcome::Running ||
        step.observe(8'250'000, 850, true, true, 0) != StepOutcome::MissedLift) {
        std::cerr << "FAIL: apex dwell must end within its budget without authorizing a flight\n";
        return EXIT_FAILURE;
    }
    if (!step.commit(5, 9'000'000, 900, true, waiting, 0, true, .08) ||
        step.observe(9'105'000, 921, true, false, .004) != StepOutcome::Running ||
        step.observe(9'110'000, 922, true, false, .004) != StepOutcome::Running ||
        step.observe(9'175'000, 935, true, true, 0, true) != StepOutcome::Running ||
        step.observe(9'185'000, 937, true, true, 0, false) != StepOutcome::Running ||
        step.observe(9'190'000, 938, true, true, 0, true) != StepOutcome::Running ||
        step.observe(9'200'000, 940, true, true, 0, true) != StepOutcome::Running ||
        step.observe(9'205'000, 941, true, true, 0, true) != StepOutcome::Landed) {
        std::cerr << "FAIL: early handoff needs two fresh loaded samples after the delayed arrival\n";
        return EXIT_FAILURE;
    }

    // The reserved window requires actual load even when the toe has
    // repeatedly touched the surface and the position profile has finished.
    if (!step.commit(5, 10'000'000, 1000, true, settling, 0, true, 0.0, .05) ||
        step.observe(10'100'000, 1020, true, false, .004) != StepOutcome::Running ||
        step.observe(10'105'000, 1021, true, false, .004) != StepOutcome::Running ||
        step.observe(10'195'000, 1039, true, true, 0.0) != StepOutcome::Running ||
        step.observe(10'200'000, 1040, true, true, 0.0) != StepOutcome::Running ||
        step.observe(10'245'000, 1049, true, true, 0.0, true) != StepOutcome::Running ||
        step.observe(10'250'000, 1050, true, true, 0.0, true) != StepOutcome::Landed ||
        !step.commit(5, 11'000'000, 1100, true, settling, 0, true, 0.0, .05) ||
        step.observe(11'100'000, 1120, true, false, .004) != StepOutcome::Running ||
        step.observe(11'105'000, 1121, true, false, .004) != StepOutcome::Running ||
        step.observe(11'250'000, 1150, true, true, 0.0, true) != StepOutcome::LandingTimeout) {
        std::cerr << "FAIL: the reserved touchdown deadline must include two fresh loaded samples\n";
        return EXIT_FAILURE;
    }

    if (!step.commit(5, 12'000'000, 1200, true, settling, 0, true, 0.0, .05) ||
        step.observe(12'100'000, 1220, true, false, .004) != StepOutcome::Running ||
        step.observe(12'105'000, 1221, true, false, .004) != StepOutcome::Running ||
        step.observe(12'190'000, 1238, true, true, 0.0, false, true) != StepOutcome::Running ||
        !nearlyEq(step.descentExtension(), .007) ||
        step.observe(12'195'000, 1239, true, true, 0.0, true, true) != StepOutcome::Running ||
        !nearlyEq(step.descentExtension(), .007) ||
        step.observe(12'200'000, 1240, true, true, 0.0, true, true) != StepOutcome::Landed) {
        std::cerr << "FAIL: a load-seeking touchdown must continue through light contact and stop when loaded\n";
        return EXIT_FAILURE;
    }

    // Same-tick replan may reuse the current observed sample. Stale samples and
    // absolute budgets that cannot cover motion plus confirmation are refused.
    if (!step.commit(5, 13'000'000, 1300, true, fitted, 0.02) ||
        step.observe(13'005'000, 1301, true, false, .004) != StepOutcome::Running ||
        step.observe(13'010'000, 1302, true, false, .004) != StepOutcome::Running ||
        !step.replanBoundedReturn(13'015'000, 1302, fitted, 0.02, .05, .50) ||
        step.leg() != 5 || !step.active() || !step.followsGround() ||
        step.replanBoundedReturn(13'015'000, 1301, fitted, 0.02, .05, .50) ||
        step.replanBoundedReturn(13'020'000, 1303, fitted, 0.02, .05, .40) ||
        step.commit(2, 13'020'000, 1304, true, fitted, 0.02) ||
        step.observe(13'020'000, 1303, true, false, .004) != StepOutcome::Running ||
        step.observe(13'025'000, 1304, false, false, .004) != StepOutcome::Interrupted) {
        std::cerr << "FAIL: WAVE executor must accept a same-tick bounded return replan "
                     "inside an absolute deadline and keep the donor\n";
        return EXIT_FAILURE;
    }
    const auto ended = step.takeLastOutcome();
    if (!ended || *ended != StepOutcome::Interrupted || step.takeLastOutcome()) {
        std::cerr << "FAIL: WAVE executor must expose a single terminal outcome after ending\n";
        return EXIT_FAILURE;
    }

    const HexapodGeometry geometry = defaultHexapodGeometry();
    WaveOpeningTouchdowns opening;
    std::array<bool, kNumLegs> outgoing{};
    outgoing[1] = outgoing[5] = true;
    opening.begin(outgoing);
    RobotState touchdown_sample{};
    SafetyState allowed{};
    std::array<bool, kNumLegs> issued_stance{};
    touchdown_sample.foot_contacts.fill(true);
    touchdown_sample.foot_normal_impulse_ns.fill(.010);
    issued_stance[1] = true;
    touchdown_sample.sample_id = 20;
    opening.observe(touchdown_sample, .005, allowed, issued_stance);
    opening.discardEvidence();
    opening.observe(touchdown_sample, .005, allowed, issued_stance);
    touchdown_sample.sample_id = 21;
    opening.observe(touchdown_sample, .005, allowed, issued_stance);
    if (!opening.waitingFor(1) || !opening.waitingFor(5)) {
        std::cerr << "FAIL: loss of raw contact evidence must reset the consecutive touchdown proof\n";
        return EXIT_FAILURE;
    }
    touchdown_sample.sample_id = 22;
    issued_stance[5] = true;
    opening.observe(touchdown_sample, .005, allowed, issued_stance);
    if (opening.waitingFor(1) || !opening.waitingFor(5)) {
        std::cerr << "FAIL: contacts observed during flight do not count as loaded stance\n";
        return EXIT_FAILURE;
    }
    touchdown_sample.sample_id = 24;
    opening.observe(touchdown_sample, .005, allowed, issued_stance);
    if (opening.complete()) {
        std::cerr << "FAIL: a missing touchdown sample must break the load streak\n";
        return EXIT_FAILURE;
    }
    touchdown_sample.sample_id = 25;
    opening.observe(touchdown_sample, .005, allowed, issued_stance);
    if (!opening.complete()) {
        std::cerr << "FAIL: two fresh loaded stance samples must finish the remaining outgoing foot\n";
        return EXIT_FAILURE;
    }

    const auto fitted_booking = WaveExchangeWindow::book(1'000'000, .080, .115, .050, .255);
    if (!fitted_booking || !nearlyEq(fitted_booking->swingBudget(1'080'000), .125) ||
        !nearlyEq(fitted_booking->swingBudget(1'090'000), .115) ||
        fitted_booking->swingBudget(1'255'000) != 0.0) {
        std::cerr << "FAIL: a fitted WAVE exchange must reuse its booked landing grace at release\n";
        return EXIT_FAILURE;
    }

    const auto booked = WaveExchangeWindow::book(1'000'000, .10, .40, .08, .60);
    if (!booked || booked->release_us != 1'100'000 || booked->deadline_us != 1'600'000 ||
        WaveExchangeWindow::book(1'000'000, .10, .40, .08, .56) ||
        !nearlyEq(booked->swingBudget(1'200'000), .32) ||
        booked->swingBudget(1'600'000) != 0.0) {
        std::cerr << "FAIL: WAVE exchange must budget preparation, swing and landing grace without extending its deadline\n";
        return EXIT_FAILURE;
    }
    const std::array support_legs{0, 3, 4};
    std::array<Vec3, 3> support_anchors{};
    for (std::size_t index = 0; index < support_legs.size(); ++index) {
        const auto& geo = geometry.legGeometry[support_legs[index]];
        support_anchors[index] = geo.bodyCoxaOffset + bodyFromLegFrame(geo) * Vec3{.13, 0, -.11};
    }
    SupportExchangePose support_pose{};
    const auto support_duration = [&]() {
        return forecastWaveSupport(support_pose, geometry.legGeometry, support_legs, support_anchors,
                                   {}, .50, .008, .002).duration_s;
    };
    const double stationary_horizon_s = support_duration();
    support_pose.velocity_world = {0.5, 0, 0};
    const double moving_horizon_s = support_duration();
    if (stationary_horizon_s != .50 || !(moving_horizon_s > 0.0 && moving_horizon_s < stationary_horizon_s)) {
        std::cerr << "FAIL: planned support time must shrink when body travel loses reach or hull margin\n";
        return EXIT_FAILURE;
    }
    auto stretched = support_anchors;
    const auto& near_limit_leg = geometry.legGeometry[support_legs[0]];
    const double inset_edge = near_limit_leg.femurLength.value + near_limit_leg.tibiaLength.value -
        foot_reachability::kPlanningInsetM;
    const auto near_limit_anchor = [&](double distance_m) {
        return near_limit_leg.bodyCoxaOffset + bodyFromLegFrame(near_limit_leg) *
            Vec3{near_limit_leg.coxaLength.value + std::sqrt(distance_m * distance_m - .11 * .11), 0, -.11};
    };
    stretched[0] = near_limit_anchor(inset_edge - .001);
    const Vec3 shift = proposeWaveSupportBodyShift(
        {}, geometry.legGeometry, support_legs, stretched, {}, .008, .002, .006);
    auto no_reach = stretched;
    no_reach[0] = near_limit_anchor(inset_edge + .001);
    if (!(vecNorm(shift) > 0.0 && vecNorm(shift) <= .006 + 1e-12 &&
          foot_reachability::femurPlaneDistanceM(near_limit_leg, stretched[0] - shift) < inset_edge - .001) ||
        vecNorm(proposeWaveSupportBodyShift(
            {}, geometry.legGeometry, support_legs, no_reach, {}, .008, .002, .006)) != 0.0) {
        std::cerr << "FAIL: a support shift must respect its cap and start inside the reach inset\n";
        return EXIT_FAILURE;
    }
    std::array<std::optional<Vec3>, kNumLegs> following_anchors{};
    for (std::size_t index = 0; index < support_legs.size(); ++index)
        following_anchors[support_legs[index]] = support_anchors[index];
    if (forecastFollowingWaveSupport({}, geometry, following_anchors, 0, 1, {}, .18, .50, .008, .002) != .50 ||
        forecastFollowingWaveSupport({}, geometry, following_anchors, 0, 4, {}, .18, .50, .008, .002) != 0.0) {
        std::cerr << "FAIL: following support must include the new landing and exclude the next donor\n";
        return EXIT_FAILURE;
    }
    const LegGeometry& exchange_leg = geometry.legGeometry[4];
    const Vec3 exchange_plant = exchange_leg.bodyCoxaOffset +
        bodyFromLegFrame(exchange_leg) * Vec3{0.13, 0.0, -0.11};
    const auto exchange_start = LegIK::solveReachableFoot(FootTarget{exchange_plant}, exchange_leg);
    if (!exchange_start) {
        std::cerr << "FAIL: WAVE fitter regression needs a reachable plant\n";
        return EXIT_FAILURE;
    }
    const RateFeasibleSwingRequest exchange_request{
        *exchange_start, *exchange_start, exchange_plant + Vec3{0, 0, 1.0},
        exchange_plant, {0, 0, 1}, exchange_plant.z, .45, .005, 1.0};
    const auto exchange_fit = selectRateFeasibleSwing(exchange_request, exchange_leg, true);
    if (!exchange_fit.plan || exchange_fit.nominal_minimum_s ||
        selectRateFeasibleSwing(exchange_request, exchange_leg).plan) {
        std::cerr << "FAIL: an unreachable nominal apex must leave the exchange alternatives available\n";
        return EXIT_FAILURE;
    }
    auto lifted_start_request = exchange_request;
    const Vec3 raised_start = exchange_plant + Vec3{0, 0, .014};
    const auto raised_joints = LegIK::solveReachableFoot(FootTarget{raised_start}, exchange_leg);
    if (!raised_joints) return EXIT_FAILURE;
    const RateFeasibleSwing contact_plan{
        *exchange_start, *raised_joints, *exchange_start, .080, .160, .220};
    const auto contact_forecast = forecastSwingContact(contact_plan, *exchange_start,
        exchange_leg, {0, 0, 1}, exchange_plant.z, .005, .040, .050);
    if (!contact_forecast || !contact_forecast->clearance_s || !contact_forecast->return_to_plane_band_s ||
        *contact_forecast->clearance_s < .010 ||
        *contact_forecast->return_to_plane_band_s <= *contact_forecast->clearance_s ||
        *contact_forecast->return_to_plane_band_s > .270 ||
        contact_forecast->peak_clearance_m <= .002) {
        std::cerr << "FAIL: free-joint forecast must distinguish clearance and descent within the deadline\n";
        return EXIT_FAILURE;
    }

    const RateFeasibleSwing stays_planted{
        *exchange_start, *exchange_start, *exchange_start, .080, .160, .220};
    const auto grounded = forecastSwingContact(stays_planted, *exchange_start,
        exchange_leg, {0, 0, 1}, exchange_plant.z, .005, .040, .050);
    if (!grounded || grounded->clearance_s || grounded->return_to_plane_band_s ||
        forecastSwingContact(contact_plan, *exchange_start, exchange_leg, {0, 0, 0}, exchange_plant.z,
                             .005, .040, .050)) {
        std::cerr << "FAIL: a grounded or invalid forecast must not report flight and return\n";
        return EXIT_FAILURE;
    }

    lifted_start_request.issued = *raised_joints;
    lifted_start_request.nominal_lift = raised_start;
    lifted_start_request.minimum_issued_rise_m = .006;
    const auto rise_fit = selectRateFeasibleSwing(lifted_start_request, exchange_leg, true);
    if (!rise_fit.plan || LegFK{}.footInBodyFrame(rise_fit.plan->lift, exchange_leg).pos_body_m.z <
                         raised_start.z + lifted_start_request.minimum_issued_rise_m) {
        std::cerr << "FAIL: absolute height alone cannot authorize a fitted lift from the issued pose\n";
        return EXIT_FAILURE;
    }

    const auto ranked_fit = selectRateFeasibleSwing(exchange_request, exchange_leg, true,
        [&](const RateFeasibleSwing& candidate, const Vec3&) {
            const Vec3 foot = LegFK{}.footInBodyFrame(candidate.landing, exchange_leg).pos_body_m;
            const Vec3 radial = foot - exchange_leg.bodyCoxaOffset;
            return 1.0 - std::hypot(radial.x, radial.y);
        });
    if (!ranked_fit.plan || !ranked_fit.following_support_s || !ranked_fit.first_fit_following_support_s ||
        *ranked_fit.following_support_s <= *ranked_fit.first_fit_following_support_s ||
        ranked_fit.plan->duration_s > exchange_request.available_s || ranked_fit.predicted_clearance_m < .001) {
        std::cerr << "FAIL: rank following support only among feasible current swings\n";
        return EXIT_FAILURE;
    }
    const Vec3 coxa = geometry.legGeometry[4].bodyCoxaOffset;
    if (!(std::hypot(coxa.x, coxa.y) > 0.05)) {
        std::cerr << "FAIL: front-right coxa is not offset from the body origin\n";
        return EXIT_FAILURE;
    }
    const Vec3 untilted{coxa.x + 0.05, coxa.y, -0.14};
    const Mat3 level = Mat3::identity();
    for (const Mat3 body_rotation : {level, Mat3::rotY(-0.07).transpose(),
                                     (Mat3::rotY(-0.07) * Mat3::rotX(0.09)).transpose()}) {
        const Vec3 emitted = body_controller_detail::tiltStanceAboutCoxa(body_rotation, coxa, untilted);
        if (vecNorm(body_controller_detail::untiltStanceAboutCoxa(body_rotation, coxa, emitted) - untilted) > 1e-12) {
            std::cerr << "FAIL: the coxa inverse must recover the untilted plant\n";
            return EXIT_FAILURE;
        }
        const Vec3 seeded = body_controller_detail::delayedSwingStartFromEmitted(body_rotation, emitted);
        const auto tilted_delayed = retimeSwingFromPlantedTarget(plan, seeded, remaining);
        Vec3 swing_start{}, swing_velocity{};
        evalSwingPlan(tilted_delayed, 0.0, swing_start, swing_velocity);
        if (vecNorm(body_rotation * swing_start - emitted) > 1e-12) {
            std::cerr << "FAIL: delayed swing must preserve the emitted stance point after swing rotation\n";
            return EXIT_FAILURE;
        }
    }

    const Mat3 landing_rotation = Mat3::rotZ(0.45) * Mat3::rotY(-0.12) * Mat3::rotX(0.18);
    const Vec3 landing_origin{0.5, -0.2, 0.14};
    const Vec3 landing_anchor{0.38, -0.32, 0.018};
    const auto horizontal = body_controller_detail::horizontalTargetForWorldAnchor(
        landing_rotation, landing_origin, landing_anchor, planted);
    if (!horizontal) {
        std::cerr << "FAIL: a tilted landing must have a horizontal projection\n";
        return EXIT_FAILURE;
    }
    const Vec3 world_landing = landing_origin + landing_rotation * *horizontal;
    if (std::hypot(world_landing.x - landing_anchor.x, world_landing.y - landing_anchor.y) > 1e-12 ||
        horizontal->z != planted.z ||
        body_controller_detail::horizontalTargetForWorldAnchor(
            Mat3::rotY(0.5 * kPi), landing_origin, landing_anchor, planted)) {
        std::cerr << "FAIL: the landing anchor must preserve body height and reject a singular projection\n";
        return EXIT_FAILURE;
    }

    const Vec3 coxa0 = geometry.legGeometry[0].bodyCoxaOffset;
    SwingPlanCommit moving{};
    moving.valid = true;
    moving.p0x = coxa0.x + 0.10;
    moving.p0y = coxa0.y;
    moving.p3x = moving.p0x + 0.03;
    moving.p3y = coxa0.y;
    moving.anchor_y = coxa0.y;
    moving.anchor_z = -0.12;
    moving.swing_height_m = 0.02;
    moving.swing_span = 0.12;
    moving.f_hz = 2.0;
    moving.m0x = 0.01;
    SwingPlanCommit moving_delayed = retimeSwingFromPlantedTarget(
        moving, Vec3{moving.p0x, moving.p0y, moving.anchor_z}, 0.6);
    moving_delayed.valid = true;
    const std::array<double, kJointsPerLeg> zero_bias{};
    const auto rate = body_controller_detail::delayedSwingRateEstimate(
        moving_delayed, geometry, 0, level, 0.0, true, zero_bias);
    const std::array<double, kJointsPerLeg> constant_bias{0.2, -0.15, 0.4};
    const auto biased = body_controller_detail::delayedSwingRateEstimate(
        moving_delayed, geometry, 0, level, 0.0, true, constant_bias);
    if (!rate.finite || !biased.finite ||
        !nearlyEq(rate.available_s, moving_delayed.swing_span / moving_delayed.f_hz) ||
        !(rate.required_s > 0.0) ||
        !nearlyEq(rate.required_s, biased.required_s) ||
        !nearlyEq(rate.ratio, biased.ratio)) {
        std::cerr << "FAIL: retimed-swing rate ratio must be positive and invariant to a constant joint bias"
                  << " finite=" << rate.finite << " required_s=" << rate.required_s
                  << " ratio=" << rate.ratio << " biased_required_s=" << biased.required_s << "\n";
        return EXIT_FAILURE;
    }
    SwingPlanCommit stationary = moving_delayed;
    stationary.p3x = stationary.p0x;
    stationary.p3y = stationary.p0y;
    stationary.m0x = stationary.m0y = stationary.m1x = stationary.m1y = 0.0;
    stationary.swing_height_m = 0.0;
    const auto still = body_controller_detail::delayedSwingRateEstimate(
        stationary, geometry, 0, level, 0.0, true, zero_bias);
    if (!still.finite || still.required_s > 1e-9) {
        std::cerr << "FAIL: a stationary retimed swing requires no joint travel\n";
        return EXIT_FAILURE;
    }

    LegGeometry limited = geometry.legGeometry[0];
    for (auto& limits : limited.servoDynamics) {
        limits.positive_direction.vmax_radps = 4.0;
        limits.negative_direction.vmax_radps = 2.0;
    }
    LegState issued{}, lift{}, touchdown{};
    issued.joint_state[COXA].pos_rad = AngleRad{0.04};
    lift.joint_state[COXA].pos_rad = AngleRad{0.24};
    lift.joint_state[FEMUR].pos_rad = AngleRad{-0.12};
    touchdown.joint_state[COXA].pos_rad = AngleRad{0.16};
    const auto travel = swingJointTravelTime(issued, lift, limited, 1.0);
    constexpr double tick_s = 0.005;
    const auto feasible = fitRateFeasibleSwing(issued, lift, touchdown, limited, 0.25, tick_s, 1.0);
    if (!travel || !nearlyEq(*travel, 0.06) || !feasible ||
        fitRateFeasibleSwing(issued, lift, touchdown, limited, 0.12, tick_s, 1.0) ||
        fitRateFeasibleSwing(issued, lift, touchdown, limited, 0.25, tick_s, 0.4)) {
        std::cerr << "FAIL: the swing must account for issued angles, direction and the deadline\n";
        return EXIT_FAILURE;
    }
    LegState prior = feasible->sample(0.0);
    for (int tick = 1; tick <= 50; ++tick) {
        const LegState sample = feasible->sample(tick * tick_s);
        const auto step = swingJointTravelTime(prior, sample, limited, 1.0);
        if (!step || *step > tick_s + 1e-12) {
            std::cerr << "FAIL: the fitted swing exceeded a sampled directional command limit\n";
            return EXIT_FAILURE;
        }
        if (tick >= 49) {
            for (int joint = 0; joint < kJointsPerLeg; ++joint) {
                if (!nearlyEq(sample.joint_state[joint].pos_rad.value,
                              touchdown.joint_state[joint].pos_rad.value)) {
                    std::cerr << "FAIL: the swing must reach touchdown one control tick before the deadline\n";
                    return EXIT_FAILURE;
                }
            }
        }
        prior = sample;
    }

    const auto shorter_profile = fitRateFeasibleSwing(
        issued, lift, touchdown, limited, 0.15, tick_s, 1.0, SwingJointProfile::TrapezoidalVelocity);
    if (fitRateFeasibleSwing(issued, lift, touchdown, limited, 0.15, tick_s, 1.0) ||
        !shorter_profile || !(shorter_profile->lift_s < shorter_profile->descent_start_s) ||
        fitRateFeasibleSwing(issued, lift, touchdown, limited, 0.12, tick_s, 1.0,
                             SwingJointProfile::TrapezoidalVelocity)) {
        std::cerr << "FAIL: the fitted velocity profile must agree with its own timing budget\n";
        return EXIT_FAILURE;
    }
    for (const auto profile : {SwingJointProfile::Smoothstep, SwingJointProfile::TrapezoidalVelocity}) {
        const auto slot = minimumSwingSlot(issued, lift, touchdown, limited, tick_s, 1.0, profile);
        const double expected = profile == SwingJointProfile::Smoothstep
            ? 0.09 / 0.55 : 0.06 / (0.82 * 0.55);
        if (!slot || !nearlyEq(*slot, expected) ||
            fitRateFeasibleSwing(issued, lift, touchdown, limited, *slot - 1e-6, tick_s, 1.0, profile) ||
            !fitRateFeasibleSwing(issued, lift, touchdown, limited, *slot + 1e-6, tick_s, 1.0, profile)) {
            std::cerr << "FAIL: minimum swing slot and fitter disagree on the available time\n";
            return EXIT_FAILURE;
        }
        const auto earlier = fitRateFeasibleSwing(
            issued, lift, touchdown, limited, .25, tick_s, 1.0, profile, true);
        if (!earlier || !nearlyEq(earlier->duration_s, .25) ||
            !(earlier->arrival_s < earlier->duration_s - tick_s)) {
            std::cerr << "FAIL: the descent-first fit must leave settling time in the original slot\n";
            return EXIT_FAILURE;
        }
        auto previous = earlier->sample(0.0);
        for (int tick = 1; tick <= 50; ++tick) {
            const auto sample = earlier->sample(tick * tick_s);
            const auto step = swingJointTravelTime(previous, sample, limited, 1.0);
            if (!step || *step > tick_s + 1e-12) {
                std::cerr << "FAIL: earlier arrival exceeded a directional rate\n";
                return EXIT_FAILURE;
            }
            previous = sample;
        }
    }
    if (minimumSwingSlot(issued, lift, touchdown, limited, 0.0, 1.0) ||
        minimumSwingSlot(issued, lift, touchdown, limited, tick_s, 0.0)) {
        std::cerr << "FAIL: minimum swing slot requires a valid period and rate scale\n";
        return EXIT_FAILURE;
    }

    prior = shorter_profile->sample(0.0);
    constexpr double sample_period_s = 0.0005;
    for (int sample_index = 1; sample_index <= 300; ++sample_index) {
        const double elapsed_s = sample_index * sample_period_s;
        const LegState sample = shorter_profile->sample(elapsed_s);
        const auto step = swingJointTravelTime(prior, sample, limited, 1.0);
        if (!step || *step > sample_period_s + 1e-12) {
            std::cerr << "FAIL: trapezoidal velocity fit exceeded a directional rate\n";
            return EXIT_FAILURE;
        }
        const bool at_apex = elapsed_s >= shorter_profile->lift_s &&
                             elapsed_s < shorter_profile->descent_start_s;
        if (at_apex || elapsed_s >= shorter_profile->arrival_s) {
            const LegState& expected = at_apex ? lift : touchdown;
            for (int joint = 0; joint < kJointsPerLeg; ++joint) {
                if (!nearlyEq(sample.joint_state[joint].pos_rad.value,
                              expected.joint_state[joint].pos_rad.value)) {
                    std::cerr << "FAIL: trapezoidal velocity fit missed its apex hold or landing\n";
                    return EXIT_FAILURE;
                }
            }
        }
        prior = sample;
    }

    return EXIT_SUCCESS;
}
