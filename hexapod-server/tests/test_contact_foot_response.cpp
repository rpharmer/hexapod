#include "contact_foot_response.hpp"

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

} // namespace

int main() {
    RobotState untrusted{};
    untrusted.foot_contacts[0] = true;
    if (!expect(!contact_foot_response::sensorsTrustedForContactResponse(untrusted),
                 "default estimator state should not trust contact-driven swing edits")) {
        return EXIT_FAILURE;
    }

    RobotState trusted{};
    trusted.valid = true;
    if (!expect(contact_foot_response::sensorsTrustedForContactResponse(trusted),
                 "valid estimator should trust contact sensors")) {
        return EXIT_FAILURE;
    }

    RobotState flagged{};
    flagged.has_valid_flag = true;
    if (!expect(contact_foot_response::sensorsTrustedForContactResponse(flagged),
                 "has_valid_flag should also enable contact response")) {
        return EXIT_FAILURE;
    }

    RobotState low_trust = trusted;
    low_trust.has_fusion_diagnostics = true;
    low_trust.fusion.model_trust = 0.10;
    low_trust.fusion.hard_reset_requested = false;
    if (!expect(!contact_foot_response::sensorsTrustedForContactResponse(low_trust),
                 "low fusion trust should disable contact-driven swing edits")) {
        return EXIT_FAILURE;
    }

    double tau = 0.0;
    double extra = 0.0;
    contact_foot_response::adjustSwingTauAndVerticalExtension(
        true, true, trusted, 0.2, tau, extra);
    if (!expect(std::abs(tau - 1.0) < 1e-12 && extra == 0.0,
                 "early ground contact during swing should snap tau to touchdown")) {
        return EXIT_FAILURE;
    }

    tau = 0.0;
    extra = 0.0;
    contact_foot_response::adjustSwingTauAndVerticalExtension(
        true, true, trusted, 0.45, tau, extra, nullptr, true);
    if (!expect(std::abs(tau - 0.45) < 1e-12 && extra == 0.0,
                 "early-phase hold should keep an unconfirmed contact from collapsing swing tau")) {
        return EXIT_FAILURE;
    }

    FootContactFusion predicted_early{};
    predicted_early.phase = ContactPhase::ExpectedTouchdown;
    predicted_early.confidence = 0.6f;
    tau = 0.0;
    extra = 0.0;
    contact_foot_response::adjustSwingTauAndVerticalExtension(
        true, false, trusted, 0.45, tau, extra, &predicted_early);
    if (!expect(tau > 0.92 && extra == 0.0,
                 "an early ExpectedTouchdown should advance swing phase")) {
        return EXIT_FAILURE;
    }
    tau = 0.0;
    extra = 0.0;
    contact_foot_response::adjustSwingTauAndVerticalExtension(
        true, false, trusted, 0.45, tau, extra, &predicted_early, true);
    if (!expect(std::abs(tau - 0.45) < 1e-12 && extra == 0.0,
                 "early-phase hold should ignore ExpectedTouchdown before the late window")) {
        return EXIT_FAILURE;
    }

    FootContactFusion predicted{};
    predicted.phase = ContactPhase::ExpectedTouchdown;
    predicted.confidence = 0.6f;
    tau = 0.0;
    extra = 0.0;
    contact_foot_response::adjustSwingTauAndVerticalExtension(
        true, false, trusted, 0.95, tau, extra, &predicted);
    if (!expect(extra > 0.0 && tau < 1.0,
                 "predicted touchdown should extend downward without forcing touchdown")) {
        return EXIT_FAILURE;
    }

    FootContactFusion stale_confirmed{};
    stale_confirmed.phase = ContactPhase::ConfirmedStance;
    stale_confirmed.confidence = 0.9f;
    tau = 0.95;
    extra = 0.0;
    contact_foot_response::adjustSwingTauAndVerticalExtension(
        true, false, trusted, 0.95, tau, extra, &stale_confirmed);
    if (!expect(std::abs(tau - 0.95) < 1e-12 && extra == 0.0,
                 "stale confirmed stance fusion should not override a lifted swing leg")) {
        return EXIT_FAILURE;
    }

    tau = 0.0;
    extra = 0.0;
    contact_foot_response::adjustSwingTauAndVerticalExtension(
        true, false, trusted, 0.95, tau, extra);
    if (!expect(extra > 0.0 && std::abs(tau - 0.95) < 1e-12,
                 "late swing without touchdown evidence should allow a bounded downward reach")) {
        return EXIT_FAILURE;
    }

    tau = 0.0;
    extra = 0.0;
    contact_foot_response::adjustSwingTauAndVerticalExtension(
        true, false, untrusted, 0.99, tau, extra);
    if (!expect(extra == 0.0 && std::abs(tau - 0.99) < 1e-12,
                 "untrusted estimator should not apply late-swing extension")) {
        return EXIT_FAILURE;
    }

    using contact_foot_response::FlightTouchdownGate;
    using contact_foot_response::FlightTouchdownStage;
    FlightTouchdownGate flight;
    const auto observe = [&](std::uint64_t id, bool contact, double gap, double scheduled) {
        trusted.sample_id = id;
        contact_foot_response::applyFlightOwnedTouchdown(flight, contact, trusted, gap, scheduled, tau, extra);
    };
    observe(1, true, 0.0, 0.90);
    if (!expect(tau == 0.90 && extra == 0.0, "contact without flight must not end swing or push down")) {
        return EXIT_FAILURE;
    }
    observe(2, false, 0.0, 0.95);
    if (!expect(tau == 0.95 && extra > 0.0 && extra < contact_foot_response::kMaxTouchdownExtensionM,
                 "missing flight must retain bounded late ground search")) {
        return EXIT_FAILURE;
    }
    observe(3, false, .003, .15);
    observe(3, false, .003, .15);
    observe(5, false, .003, .18);
    if (!expect(flight.stage() == FlightTouchdownStage::Ascent,
                 "repeated samples and gaps must not qualify flight")) {
        return EXIT_FAILURE;
    }
    observe(6, false, .003, .2);
    observe(7, true, 0.0, .3);
    if (!expect(flight.stage() == FlightTouchdownStage::Airborne && tau == .3,
                 "early recontact after flight must not substitute for descent")) {
        return EXIT_FAILURE;
    }
    observe(8, true, 0.0, .61);
    observe(9, false, .003, .62);
    observe(10, true, 0.0, .7);
    if (!expect(tau == .7, "one descending contact sample must not qualify touchdown")) {
        return EXIT_FAILURE;
    }
    observe(11, true, 0.0, .71);
    observe(12, false, .003, .72);
    if (!expect(flight.stage() == FlightTouchdownStage::Landed && tau == 1.0 && extra == 0.0,
                 "confirmed touchdown must not rewind on a contact flicker")) {
        return EXIT_FAILURE;
    }

    MotionIntent intent{};
    intent.twist.twist_pos_rad = EulerAnglesRad3{0.0, 0.0, 0.0};
    RobotState tilted{};
    tilted.has_body_twist_state = true;
    tilted.body_twist_state.twist_pos_rad = EulerAnglesRad3{1.0, 1.0, 0.0};
    const double dz =
        contact_foot_response::stanceTiltLevelingDeltaZ(tilted, intent, 0.2, 0.2);
    if (!expect(std::abs(dz) > 1e-6 && std::abs(dz) <= 0.0140001,
                 "tilt error vs intent should produce bounded stance height tweak")) {
        return EXIT_FAILURE;
    }

    RobotState no_tilt{};
    no_tilt.has_body_twist_state = false;
    if (!expect(contact_foot_response::stanceTiltLevelingDeltaZ(no_tilt, intent, 0.1, 0.1) == 0.0,
                 "without body twist state, leveling delta should be zero")) {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
