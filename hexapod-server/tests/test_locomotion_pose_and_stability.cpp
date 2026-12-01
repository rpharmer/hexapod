#include "body_pose_controller.hpp"
#include "geometry_config.hpp"
#include "locomotion_stability.hpp"
#include "support_assessment.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

bool expect(bool condition, const char* message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        return false;
    }
    return true;
}

bool nearlyEqual(double lhs, double rhs, double eps = 1e-6) {
    return std::abs(lhs - rhs) <= eps;
}

MotionIntent walkIntent(double body_height_m, double body_x = 0.0, double body_y = 0.0) {
    MotionIntent intent{};
    intent.requested_mode = RobotMode::WALK;
    intent.twist.body_trans_m = PositionM3{body_x, body_y, body_height_m};
    intent.twist.twist_pos_rad = EulerAnglesRad3{0.1, 0.2, 0.3};
    return intent;
}

GaitState allStanceWalkGait(double phase_each, FrequencyHz stride_hz) {
    GaitState gait{};
    gait.duty_factor = 0.5;
    gait.stride_phase_rate_hz = stride_hz;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        gait.phase[static_cast<std::size_t>(leg)] = phase_each;
        gait.in_stance[leg] = true;
    }
    return gait;
}

bool testBodyPoseZeroMarginNoLean() {
    MotionIntent intent = walkIntent(0.12);
    PlanarMotionCommand cmd{0.2, 0.0, 0.5};
    const BodyPoseSetpoint pose =
        computeBodyPoseSetpoint(intent, cmd, 0.0, 1.0);
    return expect(nearlyEqual(pose.roll_rad, 0.1), "roll should match intent when margin is zero") &&
           expect(nearlyEqual(pose.pitch_rad, 0.2), "pitch should match intent when margin is zero") &&
           expect(nearlyEqual(pose.yaw_rad, 0.3), "yaw should match intent when margin is zero");
}

bool testBodyPoseFullMarginLeanForward() {
    MotionIntent intent = walkIntent(0.12);
    PlanarMotionCommand cmd{0.2, 0.0, 0.0};
    constexpr double kSoftMargin = 0.022;
    constexpr double kHardMargin = 0.004;
    constexpr double kLeanPitchPerVx = -0.22;
    constexpr double kLeanVxRefMps = 0.20;
    const BodyPoseSetpoint pose =
        computeBodyPoseSetpoint(intent, cmd, kSoftMargin, 1.0);
    const double margin_scale =
        std::clamp((kSoftMargin - kHardMargin) / std::max(kSoftMargin - kHardMargin, 1e-6), 0.0, 1.0);
    const double expected_pitch =
        0.2 - kLeanPitchPerVx * std::clamp(cmd.vx_mps / kLeanVxRefMps, -1.2, 1.2) * margin_scale;
    return expect(nearlyEqual(pose.pitch_rad, expected_pitch, 1e-9),
                  "full margin should apply counter-pitch for +vx load transfer");
}

bool testBodyPoseDefaultHeight() {
    MotionIntent intent = walkIntent(0.0);
    PlanarMotionCommand cmd{};
    const BodyPoseSetpoint pose = computeBodyPoseSetpoint(intent, cmd, 0.022, 1.0);
    return expect(nearlyEqual(pose.body_height_m, 0.14), "zero height setpoint should fall back to default");
}

bool testTranslationLeanPointsIntoMotion() {
    MotionIntent intent = walkIntent(0.14);
    intent.twist.twist_pos_rad = {};
    // Test the geometric invariant, not a copy of the controller coefficient.
    // In canonical Z-up coordinates R*ez must lean toward translation. Positive
    // pitch tilts ez toward +X; negative roll tilts it toward +Y.
    for (const PlanarMotionCommand cmd : {PlanarMotionCommand{.2, 0, 0},
                                          PlanarMotionCommand{-.2, 0, 0},
                                          PlanarMotionCommand{0, .2, 0},
                                          PlanarMotionCommand{0, -.2, 0}}) {
        const auto pose = computeBodyPoseSetpoint(intent, cmd, .022, 1.0);
        const Vec3 up = (Mat3::rotY(pose.pitch_rad) * Mat3::rotX(pose.roll_rad))
            * Vec3{0, 0, 1};
        if (!expect(up.x * cmd.vx_mps + up.y * cmd.vy_mps > 0,
                    "translation lean must point into, not away from, commanded motion")) {
            return false;
        }
    }
    return true;
}

bool testBodyPoseYawLeanRoll() {
    MotionIntent intent = walkIntent(0.12);
    PlanarMotionCommand cmd{0.0, 0.0, 0.45};
    constexpr double kSoftMargin = 0.022;
    const BodyPoseSetpoint pose =
        computeBodyPoseSetpoint(intent, cmd, kSoftMargin, 1.0);
    if (!expect(nearlyEqual(pose.roll_rad, intent.twist.twist_pos_rad.x),
                "turn in place must preserve explicit roll without a spurious bank")) return false;
    for (double vx : {-.2, .2}) for (double yaw : {-.45, .45}) {
        const auto curved = computeBodyPoseSetpoint(intent, {vx, 0, yaw}, kSoftMargin, 1.0);
        const double automatic_roll = curved.roll_rad - intent.twist.twist_pos_rad.x;
        if (!expect(automatic_roll * vx * yaw < 0,
                    "curved-travel bank must point toward centripetal acceleration")) return false;
    }
    return true;
}

bool testReversePitchLeanFlipNegatesBackwardOnly() {
    MotionIntent intent = walkIntent(0.14);
    intent.twist.twist_pos_rad = {};
    constexpr double kMargin = 0.022;
    const PlanarMotionCommand backward{-0.2, 0.0, 0.0};
    const PlanarMotionCommand forward{0.2, 0.0, 0.0};
    const BodyPoseSetpoint back = computeBodyPoseSetpoint(intent, backward, kMargin, 1.0);
    const BodyPoseSetpoint fore = computeBodyPoseSetpoint(intent, forward, kMargin, 1.0);
    const double flip = reversePitchLeanSignFlipRad(backward, kMargin, 1.0);
    const double forward_flip = reversePitchLeanSignFlipRad(forward, kMargin, 1.0);
    return expect(back.pitch_rad < 0.0, "default reverse lean pitches negative") &&
           expect(fore.pitch_rad > 0.0, "default forward lean pitches positive") &&
           expect(nearlyEqual(back.pitch_rad + flip, -back.pitch_rad),
                  "the flip should negate the reverse pitch lean") &&
           expect(nearlyEqual(forward_flip, 0.0), "forward lean should not be flipped");
}

bool testBodyPoseSlowStrideBoostsLean() {
    MotionIntent intent = walkIntent(0.12);
    PlanarMotionCommand cmd{0.2, 0.0, 0.0};
    const double margin = 0.013;
    const BodyPoseSetpoint fast = computeBodyPoseSetpoint(intent, cmd, margin, 1.0);
    const BodyPoseSetpoint slow = computeBodyPoseSetpoint(intent, cmd, margin, 0.5);
    const double fast_lean_mag = std::abs(fast.pitch_rad - 0.2);
    const double slow_lean_mag = std::abs(slow.pitch_rad - 0.2);
    return expect(slow_lean_mag > fast_lean_mag * 1.01,
                  "sub-threshold stride rate should increase commanded lean magnitude");
}

bool testStabilityStandClears() {
    LocomotionStability stability{};
    MotionIntent intent = walkIntent(0.12);
    intent.requested_mode = RobotMode::STAND;
    GaitState gait = allStanceWalkGait(0.48, FrequencyHz{1.0});
    gait.static_stability_margin_m = 0.05;
    gait.stability_hold_stance.fill(true);

    stability.apply(RobotState{}, intent, gait);

    if (!expect(gait.static_stability_margin_m == 0.0, "STAND should zero reported static margin")) {
        return false;
    }
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (!expect(!gait.stability_hold_stance[static_cast<std::size_t>(leg)],
                     "STAND should clear stability hold flags")) {
            return false;
        }
    }
    return true;
}

bool testStabilityWalkCenteredPositiveMargin() {
    LocomotionStability stability{};
    MotionIntent intent = walkIntent(0.12, 0.0, 0.0);
    GaitState gait = allStanceWalkGait(0.25, FrequencyHz{1.0});
    stability.apply(RobotState{}, intent, gait);
    return expect(gait.static_stability_margin_m > 0.002,
                  "centered COM with all feet in stance should yield positive static margin");
}

bool testStabilitySlowGaitIsNotMoreConservativeByDefault() {
    LocomotionStability stability{};
    MotionIntent intent = walkIntent(0.12, 0.0, 0.0);

    GaitState fast_gait = allStanceWalkGait(0.25, FrequencyHz{1.0});
    GaitState slow_gait = allStanceWalkGait(0.25, FrequencyHz{0.5});
    stability.apply(RobotState{}, intent, fast_gait);
    stability.apply(RobotState{}, intent, slow_gait);

    for (int leg = 0; leg < kNumLegs; ++leg) {
        const double fast_clearance = fast_gait.support_liftoff_clearance_m[static_cast<std::size_t>(leg)];
        const double slow_clearance = slow_gait.support_liftoff_clearance_m[static_cast<std::size_t>(leg)];
        if (!expect(slow_clearance > fast_clearance,
                    "slow gait should be at least as permissive as nominal gait by default")) {
            return false;
        }
    }
    return true;
}

bool testStabilityComOutsideHullNegativeMargin() {
    LocomotionStability stability{};
    MotionIntent intent = walkIntent(0.12, 5.0, 0.0);
    GaitState gait = allStanceWalkGait(0.25, FrequencyHz{1.0});
    stability.apply(RobotState{}, intent, gait);
    return expect(gait.static_stability_margin_m < 0.0,
                  "large body XY offset should push projected COM outside nominal support");
}

bool testStabilityHighTiltForcesHold() {
    LocomotionStability stability{};
    MotionIntent intent = walkIntent(0.12, 0.0, 0.0);
    RobotState est{};
    est.valid = true;
    est.has_body_twist_state = true;
    est.body_twist_state.twist_pos_rad = EulerAnglesRad3{0.4, 0.3, 0.0};

    GaitState gait = allStanceWalkGait(0.25, FrequencyHz{1.0});
    stability.apply(est, intent, gait);

    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (!expect(gait.stability_hold_stance[static_cast<std::size_t>(leg)],
                     "large measured tilt should force all legs to hold stance")) {
            return false;
        }
    }
    return true;
}

bool testStabilitySupportDiagnosticsExposeAsymmetry() {
    LocomotionStability stability{};
    MotionIntent intent = walkIntent(0.12, 0.05, 0.02);
    GaitState gait = allStanceWalkGait(0.25, FrequencyHz{1.0});
    stability.apply(RobotState{}, intent, gait);

    const auto [min_it, max_it] = std::minmax_element(gait.support_liftoff_clearance_m.begin(),
                                                      gait.support_liftoff_clearance_m.end());
    if (!expect(std::isfinite(*min_it) && std::isfinite(*max_it),
                "support diagnostics should remain finite")) {
        return false;
    }
    return expect((*max_it - *min_it) > 0.005,
                  "per-leg support diagnostics should show asymmetry when the body shifts");
}

bool testStabilityUsesConfirmedSupportWhenPhaseLags() {
    LocomotionStability stability{};
    MotionIntent intent = walkIntent(0.12, 0.0, 0.0);
    GaitState empty_support_gait{};
    empty_support_gait.duty_factor = 0.5;
    empty_support_gait.stride_phase_rate_hz = FrequencyHz{1.0};
    empty_support_gait.phase = {0.75, 0.25, 0.75, 0.25, 0.75, 0.25};
    empty_support_gait.in_stance = {false, false, false, false, false, false};

    GaitState gait = empty_support_gait;
    RobotState est{};
    est.valid = true;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        est.foot_contacts[static_cast<std::size_t>(leg)] = (leg % 2) == 0;
        est.foot_contact_fusion[static_cast<std::size_t>(leg)].phase =
            est.foot_contacts[static_cast<std::size_t>(leg)] ? ContactPhase::ConfirmedStance : ContactPhase::Search;
    }

    stability.apply(RobotState{}, intent, empty_support_gait);
    stability.apply(est, intent, gait);

    if (!expect(gait.static_stability_margin_m > empty_support_gait.static_stability_margin_m + 0.05,
                "confirmed support should materially improve the support margin when phase lags")) {
        return false;
    }
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if ((leg % 2) != 0) {
            continue;
        }
        if (!expect(!gait.stability_hold_stance[static_cast<std::size_t>(leg)],
                    "supported legs should not be re-held after the liftoff window")) {
            return false;
        }
    }
    return true;
}

bool testStabilityAllowsSafeContactBackedTripodLiftoff() {
    LocomotionStability stability{};
    MotionIntent intent = walkIntent(0.12, 0.0, 0.0);
    GaitState gait{};
    gait.duty_factor = 0.5;
    gait.stride_phase_rate_hz = FrequencyHz{1.0};
    gait.phase = {0.55, 0.05, 0.05, 0.55, 0.55, 0.05};
    gait.in_stance = {false, true, true, false, false, true};

    RobotState est{};
    est.valid = true;
    est.foot_contacts.fill(true);
    for (auto& contact : est.foot_contact_fusion) {
        contact.phase = ContactPhase::ConfirmedStance;
        contact.confidence = 1.0f;
    }

    stability.apply(est, intent, gait);

    constexpr std::array<int, 3> kSwingTripod{0, 3, 4};
    for (const int leg : kSwingTripod) {
        if (!expect(gait.support_liftoff_safe_to_lift[static_cast<std::size_t>(leg)],
                    "five remaining contacts should provide safe liftoff support") ||
            !expect(!gait.stability_hold_stance[static_cast<std::size_t>(leg)],
                    "safe contact-backed swing legs should receive liftoff commands")) {
            return false;
        }
    }
    return true;
}

bool testSupportAssessmentUsesConfirmedSupportWhenPhaseLags() {
    MotionIntent intent = walkIntent(0.12, 0.0, 0.0);
    GaitState gait{};
    gait.duty_factor = 0.5;
    gait.stride_phase_rate_hz = FrequencyHz{1.0};
    gait.phase = {0.75, 0.25, 0.75, 0.25, 0.75, 0.25};
    gait.in_stance = {false, false, false, false, false, false};

    RobotState est{};
    est.valid = true;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        est.foot_contacts[static_cast<std::size_t>(leg)] = (leg % 2) == 0;
        est.foot_contact_fusion[static_cast<std::size_t>(leg)].phase =
            est.foot_contacts[static_cast<std::size_t>(leg)] ? ContactPhase::ConfirmedStance : ContactPhase::Search;
    }

    const HexapodGeometry geometry = geometry_config::activeHexapodGeometry();
    const SupportAssessment no_observation = assessSupportState(RobotState{}, intent, gait, geometry);
    const SupportAssessment confirmed_support = assessSupportState(est, intent, gait, geometry);
    return expect(confirmed_support.support_count == 3,
                  "support assessment should count confirmed stance contacts") &&
           expect(confirmed_support.confirmed_support_count == 3,
                  "support assessment should mark confirmed stance support as confirmed") &&
           expect(confirmed_support.uncertain_support_count == 0,
                  "support assessment should not add uncertainty when all support is confirmed") &&
           expect(confirmed_support.search_leg_count == 3,
                  "support assessment should count the lagging search-phase legs") &&
           expect(confirmed_support.all_support_confirmed,
                  "support assessment should recognize when all effective support is confirmed") &&
           expect(confirmed_support.static_margin_m > no_observation.static_margin_m + 0.05,
                  "support assessment should improve support margin when confirmed support is present") &&
           expect(confirmed_support.degraded_support,
                  "alternating confirmed support with no planned stance should still be treated as degraded");
}

bool testExplicitClearContactsAndDisabledLegs() {
    const MotionIntent intent = walkIntent(0.06, 0.0, 0.0);
    GaitState gait{};
    gait.in_stance.fill(true);
    const auto geometry = geometry_config::activeHexapodGeometry();
    RobotState est{};
    est.has_foot_contact_observation = true;
    const auto clear = assessSupportState(est, intent, gait, geometry);
    est.foot_contacts[0] = true;
    est.foot_contacts[1] = true;
    SafetyState safety{};
    safety.leg_enabled[0] = false;
    const auto degraded = assessSupportState(est, intent, gait, geometry, safety);
    return expect(clear.observations_available && clear.support_count == 0,
                  "Six clear observations cannot create planned support") &&
           expect(degraded.support_count == 1 && degraded.effective_support[1] &&
                      !degraded.effective_support[0],
                  "A disabled contacting foot cannot support the remaining release group");
}

bool testStabilitySelectsJointlyFeasibleDepartures() {
    const MotionIntent intent = walkIntent(0.06, 0.0, 0.0);
    RobotState est{};
    est.has_foot_contact_observation = true;
    est.foot_contacts.fill(true);
    GaitState gait{};
    gait.duty_factor = .5;
    gait.phase = {.55, .25, .55, .25, .55, .25};
    gait.in_stance = {false, true, false, true, false, true};
    const auto geometry = geometry_config::activeHexapodGeometry();
    auto support = assessSupportState(est, intent, gait, geometry);
    for (int leg : {0, 2, 4}) {
        if (!expect(supportPolygonClearanceExcludingLeg(support, leg, .008, .002) > 0.0,
                    "Every same-side departure must be individually feasible in this fixture")) {
            return false;
        }
    }
    LocomotionStability stability{};
    stability.apply(est, intent, gait);
    int approved = 0;
    for (int leg : {0, 2, 4}) {
        if (gait.support_liftoff_safe_to_lift[leg]) {
            support.effective_support[leg] = false;
            ++approved;
        } else if (!expect(gait.stability_hold_stance[leg],
                           "A refused departure must retain its stance target")) {
            return false;
        }
    }
    if (!expect(approved > 0 && approved < 3 &&
                    supportPolygonClearanceExcludingLeg(support, -1, .008, .002) >= 0.0,
                "The accepted set must leave enough support when all its feet lift")) {
        return false;
    }

    // Even a caller selecting zero clearance cannot spend the third point.
    LocomotionFeasibility three_contacts{};
    three_contacts.support.observations_available = true;
    three_contacts.support.effective_support = {true, true, true, false, false, false};
    three_contacts.support.foot_xy_body_m[0] = {0.0, .1};
    three_contacts.support.foot_xy_body_m[1] = {-.1, 0.0};
    three_contacts.support.foot_xy_body_m[2] = {.1, 0.0};
    three_contacts.safe_to_lift[0] = true;
    stability.reset();
    gait.phase = {.55, .25, .25, .25, .25, .25};
    gait.in_stance = {false, true, true, true, true, true};
    stability.apply(est, intent, gait, &three_contacts);
    return expect(!gait.support_liftoff_safe_to_lift[0] && gait.stability_hold_stance[0],
                  "Two contact points are insufficient for a group release");
}

bool testSingleSupportHasNoPositiveMargin() {
    const MotionIntent intent = walkIntent(0.12, 0.0, 0.0);
    const GaitState gait{};
    RobotState est{};
    est.valid = true;
    est.foot_contacts[0] = true;
    est.foot_contact_fusion[0].phase = ContactPhase::ConfirmedStance;

    const auto support = assessSupportState(est, intent, gait, geometry_config::activeHexapodGeometry());
    const double distance = std::hypot(
        support.foot_xy_body_m[0].x - support.projected_com_xy_m.x,
        support.foot_xy_body_m[0].y - support.projected_com_xy_m.y);
    const double clearance = supportPolygonClearanceExcludingLeg(support, 1, 0.008, 0.002);
    return expect(support.support_count == 1 && distance > 0.0, "single-support fixture") &&
           expect(std::abs(support.static_margin_m + distance) < 1e-9,
                  "outside a single contact point the static margin must be negative") &&
           expect(std::abs(clearance + distance + 0.01) < 1e-9,
                  "single-contact clearance must include the negative distance and required margin");
}

bool testSupportAssessmentTracksUncertainSupportPhases() {
    MotionIntent intent = walkIntent(0.12, 0.0, 0.0);
    GaitState gait = allStanceWalkGait(0.25, FrequencyHz{1.0});

    RobotState est{};
    est.valid = true;
    est.foot_contacts = {true, true, true, true, false, false};
    est.foot_contact_fusion[0].phase = ContactPhase::ConfirmedStance;
    est.foot_contact_fusion[1].phase = ContactPhase::ExpectedTouchdown;
    est.foot_contact_fusion[2].phase = ContactPhase::LostCandidate;
    est.foot_contact_fusion[3].phase = ContactPhase::Search;
    est.foot_contact_fusion[4].phase = ContactPhase::Swing;
    est.foot_contact_fusion[5].phase = ContactPhase::Swing;

    const HexapodGeometry geometry = geometry_config::activeHexapodGeometry();
    const SupportAssessment support = assessSupportState(est, intent, gait, geometry);
    return expect(support.support_count == 4,
                  "support assessment should preserve effective support from contact-backed stance legs") &&
           expect(support.confirmed_support_count == 1,
                  "only confirmed-stance support should count as confirmed under uncertain phases") &&
           expect(support.uncertain_support_count == 3,
                  "support assessment should report uncertainty for search, touchdown, and lost-candidate support") &&
           expect(support.search_leg_count == 1,
                  "support assessment should report search-phase legs") &&
           expect(support.lost_candidate_count == 1,
                  "support assessment should report lost-candidate legs") &&
           expect(support.expected_touchdown_count == 1,
                  "support assessment should report expected-touchdown legs") &&
           expect(!support.all_support_confirmed,
                  "support assessment should refuse all-support-confirmed when any support leg is uncertain");
}

bool testStabilityFastBodyRateThrottlesStride() {
    LocomotionStability stability{};
    MotionIntent intent = walkIntent(0.12, 0.0, 0.0);
    intent.cmd_vx_mps = LinearRateMps{0.30};
    intent.speed_mps = LinearRateMps{0.30};

    RobotState calm{};
    calm.valid = true;
    calm.has_imu = true;
    calm.imu.valid = true;
    calm.imu.gyro_radps = AngularVelocityRadPerSec3{0.1, 0.1, 0.0};

    RobotState fast = calm;
    fast.imu.gyro_radps = AngularVelocityRadPerSec3{0.95, 0.95, 0.0};

    GaitState calm_gait = allStanceWalkGait(0.25, FrequencyHz{1.0});
    GaitState fast_gait = allStanceWalkGait(0.25, FrequencyHz{1.0});
    stability.apply(calm, intent, calm_gait);
    stability.apply(fast, intent, fast_gait);

    if (!expect(fast_gait.step_length_m < calm_gait.step_length_m,
                "high body rate should reduce commanded stride length")) {
        return false;
    }
    return expect(fast_gait.stride_phase_rate_hz.value <= calm_gait.stride_phase_rate_hz.value,
                  "high body rate should not increase stride cadence");
}

bool testStabilityRaisesSwingHeightOnBodySag() {
    LocomotionStability stability{};
    MotionIntent intent = walkIntent(0.14, 0.0, 0.0);
    intent.cmd_yaw_radps = AngularRateRadPerSec{0.45};
    intent.speed_mps = LinearRateMps{0.0};

    RobotState sagging{};
    sagging.valid = true;
    sagging.has_body_twist_state = true;
    sagging.body_twist_state.body_trans_m.z = 0.096;

    GaitState gait = allStanceWalkGait(0.25, FrequencyHz{0.9});
    gait.swing_height_m = 0.03;

    stability.apply(sagging, intent, gait);

    if (!expect(gait.swing_height_m > 0.05,
                "sagging turn should raise swing height above the nominal floor")) {
        return false;
    }
    return expect(gait.swing_height_m <= 0.06 + 1e-9,
                  "governed swing height should stay within the safe ceiling");
}

bool testStabilitySlowCommandDoesNotThrottleStride() {
    LocomotionStability stability{};
    MotionIntent intent = walkIntent(0.12, 0.0, 0.0);
    intent.cmd_vx_mps = LinearRateMps{0.06};
    intent.speed_mps = LinearRateMps{0.06};

    RobotState calm{};
    calm.valid = true;
    calm.has_imu = true;
    calm.imu.valid = true;
    calm.imu.gyro_radps = AngularVelocityRadPerSec3{0.1, 0.1, 0.0};

    RobotState fast = calm;
    fast.imu.gyro_radps = AngularVelocityRadPerSec3{0.95, 0.95, 0.0};

    GaitState calm_gait = allStanceWalkGait(0.25, FrequencyHz{1.0});
    GaitState fast_gait = allStanceWalkGait(0.25, FrequencyHz{1.0});
    stability.apply(calm, intent, calm_gait);
    stability.apply(fast, intent, fast_gait);

    if (!expect(nearlyEqual(fast_gait.step_length_m, calm_gait.step_length_m, 1e-9),
                "low-speed command should not get body-rate stride throttling")) {
        return false;
    }
    return expect(nearlyEqual(fast_gait.stride_phase_rate_hz.value, calm_gait.stride_phase_rate_hz.value, 1e-9),
                  "low-speed command should not change stride cadence under body-rate throttling");
}

bool testStabilityNegativeMarginRecoveryForcesAllStance() {
    LocomotionStability stability{};
    MotionIntent intent = walkIntent(0.12, 5.0, 0.0);
    intent.cmd_vx_mps = LinearRateMps{0.25};
    intent.speed_mps = LinearRateMps{0.25};

    GaitState gait{};
    gait.duty_factor = 0.5;
    gait.stride_phase_rate_hz = FrequencyHz{1.0};
    gait.phase = {0.25, 0.75, 0.25, 0.75, 0.25, 0.75};
    gait.in_stance = {true, false, true, false, true, false};

    stability.apply(RobotState{}, intent, gait);

    if (!expect(gait.static_stability_margin_m < 0.0,
                "recovery-stance test should produce a negative support margin")) {
        return false;
    }
    if (!expect(gait.step_length_m == 0.0,
                "negative-margin recovery should stop step progression")) {
        return false;
    }
    if (!expect(gait.stride_phase_rate_hz.value == 0.0,
                "negative-margin recovery should freeze gait cadence")) {
        return false;
    }
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (!expect(gait.in_stance[static_cast<std::size_t>(leg)],
                    "negative-margin recovery should force every leg into stance") ||
            !expect(gait.stability_hold_stance[static_cast<std::size_t>(leg)],
                    "negative-margin recovery should hold every leg in stance")) {
            return false;
        }
    }
    return true;
}

bool testStabilityStrictConfigLatchesNearLiftoff() {
    LocomotionStabilityConfig cfg{};
    cfg.min_margin_required_m = 50.0;
    cfg.support_inset_m = 0.0;
    cfg.liftoff_gate_phase_span = 0.07;
    LocomotionStability stability{cfg};

    MotionIntent intent = walkIntent(0.12, 0.0, 0.0);
    GaitState gait = allStanceWalkGait(0.48, FrequencyHz{1.0});
    stability.apply(RobotState{}, intent, gait);

    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (!expect(gait.stability_hold_stance[static_cast<std::size_t>(leg)],
                     "impossible support margin should latch hold in liftoff window")) {
            return false;
        }
        if (!expect(gait.support_liftoff_clearance_m[static_cast<std::size_t>(leg)] < 0.0,
                     "support clearance should report the blocked liftoff margin")) {
            return false;
        }
    }
    return true;
}

bool testStabilityOnlyHoldsNearLiftoff() {
    LocomotionStabilityConfig cfg{};
    cfg.min_margin_required_m = 50.0;
    cfg.support_inset_m = 0.0;
    cfg.liftoff_gate_phase_span = 0.07;
    LocomotionStability stability{cfg};

    MotionIntent intent = walkIntent(0.12, 0.0, 0.0);
    GaitState gait = allStanceWalkGait(0.48, FrequencyHz{1.0});
    stability.apply(RobotState{}, intent, gait);

    gait = allStanceWalkGait(0.20, FrequencyHz{1.0});
    stability.apply(RobotState{}, intent, gait);

    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (!expect(!gait.stability_hold_stance[static_cast<std::size_t>(leg)],
                     "an impossible liftoff margin should not pin legs far from liftoff")) {
            return false;
        }
    }
    return true;
}

bool testLayeredMembershipPendingReceiverDoesNotEnterHull() {
#ifdef _WIN32
    _putenv_s("HEXAPOD_WAVE_SUPPORT_MEMBERSHIP_SCREEN", "1");
#else
    setenv("HEXAPOD_WAVE_SUPPORT_MEMBERSHIP_SCREEN", "1", 1);
#endif
    MotionIntent intent = walkIntent(0.14, 0.0, 0.0);
    GaitState gait = allStanceWalkGait(0.10, FrequencyHz{1.0});
    gait.in_stance = {true, true, true, true, true, true};

    RobotState est{};
    est.valid = true;
    // Five confirmed plants. FL is LostCandidate + planned stance: legacy would keep it in
    // the hull, layered must exclude it (tighten Candidate / LostCandidate).
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const bool planted = leg != 5;
        est.foot_contacts[static_cast<std::size_t>(leg)] = planted;
        est.foot_contact_fusion[static_cast<std::size_t>(leg)].phase =
            planted ? ContactPhase::ConfirmedStance : ContactPhase::LostCandidate;
        est.joint_state_quality[static_cast<std::size_t>(leg)].position_valid = true;
        est.joint_state_quality[static_cast<std::size_t>(leg)].source = JointStateSource::Simulated;
    }

    const HexapodGeometry geometry = geometry_config::activeHexapodGeometry();
    const SupportAssessment layered = assessSupportState(est, intent, gait, geometry);
    const SupportAssessment legacy = [&] {
#ifdef _WIN32
        _putenv_s("HEXAPOD_WAVE_SUPPORT_MEMBERSHIP_SCREEN", "");
#else
        unsetenv("HEXAPOD_WAVE_SUPPORT_MEMBERSHIP_SCREEN");
#endif
        return assessSupportState(est, intent, gait, geometry);
    }();
    return expect(layered.layered_membership_active,
                  "membership screen should activate layered assessment") &&
           expect(legacy.effective_support[5],
                  "legacy assessment should still plant LostCandidate during planned stance") &&
           expect(layered.effective_support[5] == false,
                  "layered hull must exclude non-bearing LostCandidate") &&
           expect(layered.false_member_count >= 1,
                  "excluded legacy member should count as false-member") &&
           expect(layered.support_count == 5,
                  "hull should count only the five load-bearing legs") &&
           expect(contralateralSameRowPartner(4) == 5 && contralateralSameRowPartner(5) == 4,
                  "front row contralateral pair must be FR↔FL");
}

bool testLayeredMembershipGatesContralateralLift() {
#ifdef _WIN32
    _putenv_s("HEXAPOD_WAVE_SUPPORT_MEMBERSHIP_SCREEN", "1");
#else
    setenv("HEXAPOD_WAVE_SUPPORT_MEMBERSHIP_SCREEN", "1", 1);
#endif
    LocomotionStability stability{};
    MotionIntent intent = walkIntent(0.14, 0.0, 0.0);
    intent.cmd_vx_mps = LinearRateMps{0.05};
    intent.speed_mps = LinearRateMps{0.05};

    GaitState gait = allStanceWalkGait(0.50, FrequencyHz{1.0});
    gait.duty_factor = 0.5;
    // FR at liftoff gate; FL scheduled stance without contact (pending receiver).
    gait.phase = {0.25, 0.25, 0.25, 0.25, 0.50, 0.10};
    gait.in_stance = {true, true, true, true, true, true};

    RobotState est{};
    est.valid = true;
    for (int leg = 0; leg < 5; ++leg) {
        est.foot_contacts[static_cast<std::size_t>(leg)] = true;
        est.foot_contact_fusion[static_cast<std::size_t>(leg)].phase = ContactPhase::ConfirmedStance;
        est.joint_state_quality[static_cast<std::size_t>(leg)].position_valid = true;
        est.joint_state_quality[static_cast<std::size_t>(leg)].source = JointStateSource::Simulated;
    }
    est.foot_contacts[5] = false;
    est.foot_contact_fusion[5].phase = ContactPhase::LostCandidate;
    est.joint_state_quality[5].position_valid = true;
    est.joint_state_quality[5].source = JointStateSource::Simulated;

    stability.apply(est, intent, gait);
#ifdef _WIN32
    _putenv_s("HEXAPOD_WAVE_SUPPORT_MEMBERSHIP_SCREEN", "");
#else
    unsetenv("HEXAPOD_WAVE_SUPPORT_MEMBERSHIP_SCREEN");
#endif
    return expect(!gait.support_liftoff_safe_to_lift[4],
                  "FR lift must be gated while contralateral FL is a pending receiver") &&
           expect(gait.stability_hold_stance[4],
                  "FR should hold stance while its same-row receiver is pending");
}

} // namespace

int main() {
    if (!testBodyPoseZeroMarginNoLean() || !testBodyPoseFullMarginLeanForward() ||
        !testBodyPoseDefaultHeight() || !testTranslationLeanPointsIntoMotion() || !testBodyPoseYawLeanRoll() ||
        !testReversePitchLeanFlipNegatesBackwardOnly() ||
        !testBodyPoseSlowStrideBoostsLean() ||
        !testStabilityStandClears() || !testStabilityWalkCenteredPositiveMargin() ||
        !testStabilitySlowGaitIsNotMoreConservativeByDefault() ||
        !testStabilityComOutsideHullNegativeMargin() || !testStabilitySupportDiagnosticsExposeAsymmetry() ||
        !testStabilityUsesConfirmedSupportWhenPhaseLags() ||
        !testStabilityAllowsSafeContactBackedTripodLiftoff() ||
        !testSupportAssessmentUsesConfirmedSupportWhenPhaseLags() ||
        !testExplicitClearContactsAndDisabledLegs() ||
        !testStabilitySelectsJointlyFeasibleDepartures() ||
        !testSingleSupportHasNoPositiveMargin() ||
        !testSupportAssessmentTracksUncertainSupportPhases() ||
        !testStabilityFastBodyRateThrottlesStride() || !testStabilityRaisesSwingHeightOnBodySag() ||
        !testStabilitySlowCommandDoesNotThrottleStride() ||
        !testStabilityNegativeMarginRecoveryForcesAllStance() ||
        !testStabilityHighTiltForcesHold() ||
        !testStabilityStrictConfigLatchesNearLiftoff() ||
        !testStabilityOnlyHoldsNearLiftoff() ||
        !testLayeredMembershipPendingReceiverDoesNotEnterHull() ||
        !testLayeredMembershipGatesContralateralLift()) {
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
