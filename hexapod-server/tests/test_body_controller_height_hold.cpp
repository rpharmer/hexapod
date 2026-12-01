#include "body_controller.hpp"
#include "leg_fk.hpp"
#include "leg_ik.hpp"

#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

namespace {

bool expect(const bool condition, const char* message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        return false;
    }
    return true;
}

bool nearlyEqual(const double lhs, const double rhs, const double eps = 1e-9) {
    return std::abs(lhs - rhs) <= eps;
}

bool testReducedSagTriggersFastUnwind() {
    constexpr double kCommandedBodyHeightM = 0.14;
    constexpr double kSlowPhaseMeasuredBodyHeightM = 0.12;  // 20 mm sag
    constexpr double kFastPhaseMeasuredBodyHeightM = 0.139; // 1 mm sag

    double integral_m = 0.0;
    for (int i = 0; i < 60; ++i) {
        integral_m = body_controller_detail::updateBodyHeightHoldIntegralM(
            integral_m,
            kCommandedBodyHeightM,
            true,
            kSlowPhaseMeasuredBodyHeightM);
    }
    if (!expect(integral_m > 0.017 && integral_m < 0.0195,
                "slow sag phase should preload a meaningful retained-support term")) {
        return false;
    }

    const double preloaded_integral_m = integral_m;
    integral_m = body_controller_detail::updateBodyHeightHoldIntegralM(
        integral_m,
        kCommandedBodyHeightM,
        true,
        kFastPhaseMeasuredBodyHeightM);
    if (!expect(integral_m < preloaded_integral_m,
                "reduced sag should unwind the retained integral instead of increasing it")) {
        return false;
    }

    for (int i = 0; i < 14; ++i) {
        integral_m = body_controller_detail::updateBodyHeightHoldIntegralM(
            integral_m,
            kCommandedBodyHeightM,
            true,
            kFastPhaseMeasuredBodyHeightM);
    }

    return expect(integral_m < 0.0062,
                  "reduced-sag transition should collapse the stale integral within a few hundred milliseconds");
}

bool testActiveSagRetainsIntegral() {
    constexpr double kCommandedBodyHeightM = 0.14;
    constexpr double kMeasuredBodyHeightM = 0.132; // 8 mm sag still needs active support
    constexpr double kPreloadedIntegralM = 0.014;  // previously enough to trip the stale-hold branch

    const double updated_m = body_controller_detail::updateBodyHeightHoldIntegralM(
        kPreloadedIntegralM,
        kCommandedBodyHeightM,
        true,
        kMeasuredBodyHeightM);

    return expect(updated_m > kPreloadedIntegralM,
                  "active sag should keep accumulating retained support instead of draining it");
}

bool testOvershootStillUsesFastDecay() {
    constexpr double kCommandedBodyHeightM = 0.14;
    constexpr double kMeasuredAboveCommandM = 0.142;

    const double decayed_m = body_controller_detail::updateBodyHeightHoldIntegralM(
        0.020,
        kCommandedBodyHeightM,
        true,
        kMeasuredAboveCommandM);
    return expect(nearlyEqual(decayed_m, 0.020 * 0.93),
                  "body above command should continue using the fast overshoot decay branch");
}

bool testMissingMeasurementUsesSlowDecay() {
    const double decayed_m = body_controller_detail::updateBodyHeightHoldIntegralM(
        0.020,
        0.14,
        false,
        0.0);
    return expect(nearlyEqual(decayed_m, 0.020 * 0.99),
                  "missing body-height measurement should fall back to the slow decay path");
}

RobotState bodyAtHeight(const double height_m) {
    RobotState est{};
    est.has_body_twist_state = true;
    est.body_twist_state.body_trans_m.z = height_m;
    return est;
}

bool testWalkOvershootProducesNoHold() {
    const double offset = body_controller_detail::bodyHeightHoldOffsetM(bodyAtHeight(0.156), 0.14, false);
    return expect(nearlyEqual(offset, 0.0),
                  "a walking body 16 mm above the command must not pull the stance down");
}

bool testWalkSagMatchesTheError() {
    const double offset = body_controller_detail::bodyHeightHoldOffsetM(bodyAtHeight(0.124), 0.14, false);
    const double capped = body_controller_detail::bodyHeightHoldOffsetM(bodyAtHeight(0.0), 0.14, false);
    return expect(nearlyEqual(offset, 0.016), "a 16 mm walk sag should lengthen the legs by 16 mm") &&
           expect(nearlyEqual(capped, 0.120), "walk sag compensation caps at 120 mm");
}

bool testStandOvershootPullsDownWithinCap() {
    const double small = body_controller_detail::bodyHeightHoldOffsetM(bodyAtHeight(0.148), 0.14, true);
    const double large = body_controller_detail::bodyHeightHoldOffsetM(bodyAtHeight(0.180), 0.14, true);
    const double walk_like = body_controller_detail::bodyHeightHoldOffsetM(bodyAtHeight(0.156), 0.14, false);
    return expect(nearlyEqual(small, -0.008), "STAND should cancel an 8 mm overshoot") &&
           expect(nearlyEqual(large, -0.020), "STAND pull-down caps at 20 mm") &&
           expect(nearlyEqual(walk_like, 0.0), "the same overshoot stays at 0 when static correction is off");
}

bool testMissingHeightMeasurementReturnsZeroOffset() {
    RobotState est{};
    const double offset = body_controller_detail::bodyHeightHoldOffsetM(est, 0.14, true);
    return expect(nearlyEqual(offset, 0.0), "missing body twist should produce no height-hold offset");
}

bool testNoseUpBodyCommandsFurtherNoseDown() {
    // Measured +0.075 rad against a pose of -0.074 rad. Gain 0.24.
    const double correction = body_controller_detail::walkTiltCorrectionRad(0.075, -0.074, 1.0);
    const double expected = -0.24 * (0.075 - (-0.074));
    const double saturated = body_controller_detail::walkTiltCorrectionRad(2.0, 0.0, 1.0);
    const double scaled = body_controller_detail::walkTiltCorrectionRad(0.075, -0.074, 0.5);
    const double nose_down_body = body_controller_detail::walkTiltCorrectionRad(-0.05, 0.0, 1.0);
    return expect(nearlyEqual(correction, expected, 1e-12),
                  "a nose-up body against a nose-down pose should add more nose-down") &&
           expect(correction < 0.0, "the front-left-window pitch error should command nose-down") &&
           expect(nearlyEqual(saturated, -0.24), "tilt feedback saturates at 0.24 rad") &&
           expect(nearlyEqual(scaled, 0.5 * expected, 1e-12), "fusion trust should scale the tilt correction") &&
           expect(nose_down_body > 0.0, "a nose-down body should command a nose-up correction");
}

bool testNonFiniteTiltReturnsZero() {
    const double correction = body_controller_detail::walkTiltCorrectionRad(
        std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0);
    return expect(nearlyEqual(correction, 0.0), "a non-finite measured tilt should add no correction");
}

bool testReceiverSquatTracksTheSmallerGap() {
    constexpr double kDt = 0.005;
    double squat = 0.0;
    squat = body_controller_detail::updateWaveReceiverSquatM(squat, true, 0.016, 0.008, kDt);
    if (!expect(nearlyEqual(squat, 0.002), "the first tick should move 2 mm toward the 8 mm gap")) {
        return false;
    }
    for (int i = 0; i < 8; ++i) {
        squat = body_controller_detail::updateWaveReceiverSquatM(squat, true, 0.016, 0.008, kDt);
    }
    if (!expect(nearlyEqual(squat, 0.008), "the squat should stop at the receiver gap, not the full overshoot")) {
        return false;
    }
    squat = body_controller_detail::updateWaveReceiverSquatM(squat, true, 0.016, 0.0, kDt);
    if (!expect(nearlyEqual(squat, 0.006), "a planted receiver should fade the squat at 2 mm per tick")) {
        return false;
    }
    const double closed = body_controller_detail::updateWaveReceiverSquatM(squat, false, 0.016, 0.008, kDt);
    const double tiny = body_controller_detail::updateWaveReceiverSquatM(0.0, true, 0.001, 0.008, kDt);
    const double capped = body_controller_detail::updateWaveReceiverSquatM(0.019, true, 0.040, 0.040, kDt);
    return expect(nearlyEqual(closed, 0.0), "a closed window should clear the squat immediately") &&
           expect(nearlyEqual(tiny, 0.0), "overshoot of 1 mm should stay under the 2 mm floor") &&
           expect(nearlyEqual(capped, 0.020), "the squat should cap at 20 mm");
}

bool testBodyOvershootBleedIsSlowAndCapped() {
    const double disabled = body_controller_detail::updateBodyOvershootBleedM(-0.010, false, true, 0.016, 0.005);
    if (!expect(nearlyEqual(disabled, 0.0), "a disabled overshoot screen should clear the bleed")) {
        return false;
    }
    double idle = 0.0;
    for (int i = 0; i < 40; ++i) {
        idle = body_controller_detail::updateBodyOvershootBleedM(idle, true, true, 0.008, 0.005);
    }
    if (!expect(nearlyEqual(idle, 0.0), "overshoot under 10 mm should not lower the stance")) {
        return false;
    }
    double bleed = 0.0;
    for (int i = 0; i < 200; ++i) {
        bleed = body_controller_detail::updateBodyOvershootBleedM(bleed, true, true, 0.016, 0.005);
    }
    if (!expect(nearlyEqual(bleed, -0.005), "one second of 16 mm overshoot should lower the stance by 5 mm")) {
        return false;
    }
    for (int i = 0; i < 4000; ++i) {
        bleed = body_controller_detail::updateBodyOvershootBleedM(bleed, true, true, 0.040, 0.005);
    }
    if (!expect(nearlyEqual(bleed, -0.020), "the bleed should cap at 20 mm")) {
        return false;
    }
    for (int i = 0; i < 200; ++i) {
        bleed = body_controller_detail::updateBodyOvershootBleedM(bleed, true, false, 0.016, 0.005);
    }
    return expect(nearlyEqual(bleed, -0.015),
                  "leaving WAVE should release the bleed at 5 mm/s rather than in one tick");
}

bool testReceiverSquatShortensOnlyTheProp() {
    std::array<bool, kNumLegs> saturated{};
    saturated[4] = true;
    if (!expect(body_controller_detail::soleSaturatedReceiver(saturated) == 4,
                "one saturated front-right receiver should be selected")) {
        return false;
    }
    saturated[2] = true;
    if (!expect(body_controller_detail::soleSaturatedReceiver(saturated) == -1,
                "two saturated receivers should close the squat")) {
        return false;
    }
    saturated.fill(false);
    return expect(body_controller_detail::soleSaturatedReceiver(saturated) == -1,
                  "no saturated receiver should close the squat") &&
           expect(body_controller_detail::waveReceiverSquatAppliesToFoot(5, 4, true, true),
                  "the loaded front-left partner should take the squat") &&
           expect(!body_controller_detail::waveReceiverSquatAppliesToFoot(4, 4, true, true),
                  "the saturated receiver should keep its existing lower") &&
           expect(!body_controller_detail::waveReceiverSquatAppliesToFoot(3, 4, true, true),
                  "a different row should stay on its existing stance") &&
           expect(!body_controller_detail::waveReceiverSquatAppliesToFoot(5, 4, true, false),
                  "a partner commanded above its contact is not the prop") &&
           expect(!body_controller_detail::waveReceiverSquatAppliesToFoot(5, 4, false, true),
                  "an airborne partner should not be shortened") &&
           expect(!body_controller_detail::waveReceiverSquatAppliesToFoot(5, -1, true, true),
                  "no sole receiver should shorten any foot");
}

bool testTripodReturnUsesFreshLoadedStance() {
    const auto geometry = defaultHexapodGeometry();
    const auto planted = computeNominalStance(geometry, .130);
    RobotState measured{};
    measured.valid = measured.bus_ok = measured.has_body_twist_state = true;
    measured.probabilistic_control.native_simulation_bundle = true;
    measured.body_twist_state.body_trans_m.z = .130;
    measured.sample_id = 31;
    measured.has_foot_contact_observation = measured.has_foot_normal_impulse = true;
    measured.foot_contacts.fill(true);
    measured.foot_normal_impulse_ns.fill(.010);
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const auto joint_state = LegIK::solveReachableFoot(FootTarget{planted[leg]}, geometry.legGeometry[leg]);
        if (!expect(joint_state.has_value(), "The test needs a reachable measured stance")) return false;
        measured.leg_states[leg] = *joint_state;
        measured.joint_state_quality[leg].position_valid = true;
        measured.joint_state_quality[leg].source = JointStateSource::Simulated;
    }
    MotionIntent intent{};
    intent.timestamp_us = TimePointUs{150'000};
    intent.requested_mode = RobotMode::WALK;
    intent.gait = GaitType::TRIPOD;
    intent.twist.body_trans_m.z = .120;
    GaitState gait;
    gait.in_stance.fill(true);
    gait.phase.fill(.25);
    SafetyState safety;
    safety.inhibit_motion = false;
    const auto command = [&](TripodReturnPolicy policy, const RobotState& raw) {
        BodyController body;
        return body.update(measured, intent, gait, safety, {},
                           nullptr, nullptr, nullptr, .005, nullptr, nullptr, nullptr,
                           true, policy, &raw);
    };
    // The correction takes only valid raw contact evidence. The fused
    // observation remains identical for all three receiver queries.
    auto raw = measured;
    raw.foot_contacts[2] = false;
    raw.foot_normal_impulse_ns[2] = 0.0;
    raw.foot_normal_impulse_ns[3] = std::numeric_limits<double>::infinity();
    const auto ordinary = command(TripodReturnPolicy::Traction, raw);
    const auto corrected = command(TripodReturnPolicy::RetainReceivers, raw);
    --raw.sample_id;
    const auto stale = command(TripodReturnPolicy::RetainReceivers, raw);
    constexpr int leg = 0;
    const auto floor = LegFK{}.footInBodyFrame(measured.leg_states[leg], geometry.legGeometry[leg]).pos_body_m.z;
    const auto desired = corrected.feet[leg].pos_body_m;
    const auto baseline = ordinary.feet[leg].pos_body_m;
    return expect(baseline.z > floor + .005, "The fixture must command above the measured ground") &&
           expect(nearlyEqual(desired.x, baseline.x) && nearlyEqual(desired.y, baseline.y) &&
                  nearlyEqual(desired.z, floor, 1e-6), "Ground correction must leave horizontal stance unchanged") &&
           expect(nearlyEqual(stale.feet[leg].pos_body_m.z, baseline.z),
                  "A mismatched raw sample must leave stance on its normal path") &&
           expect(nearlyEqual(corrected.feet[2].pos_body_m.z, ordinary.feet[2].pos_body_m.z),
                  "An airborne foot must have no ground correction") &&
           expect(nearlyEqual(corrected.feet[3].pos_body_m.z, ordinary.feet[3].pos_body_m.z),
                  "A non-finite raw load must have no ground correction");
}

} // namespace

int main() {
    return testReducedSagTriggersFastUnwind() &&
                   testActiveSagRetainsIntegral() &&
                   testOvershootStillUsesFastDecay() &&
                   testMissingMeasurementUsesSlowDecay() &&
                   testWalkOvershootProducesNoHold() &&
                   testWalkSagMatchesTheError() &&
                   testStandOvershootPullsDownWithinCap() &&
                   testMissingHeightMeasurementReturnsZeroOffset() &&
                   testNoseUpBodyCommandsFurtherNoseDown() &&
                   testNonFiniteTiltReturnsZero() &&
                   testBodyOvershootBleedIsSlowAndCapped() &&
                   testReceiverSquatTracksTheSmallerGap() &&
                   testReceiverSquatShortensOnlyTheProp() &&
                   testTripodReturnUsesFreshLoadedStance()
               ? EXIT_SUCCESS
               : EXIT_FAILURE;
}
