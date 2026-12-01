#include "contact_foot_response.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace contact_foot_response {
namespace {

constexpr double kLateTouchdownTau = 0.86;
constexpr double kLevelGainMPerRad = 0.055;
constexpr double kMaxLevelDzM = 0.014;
constexpr double kTiltDeadzoneRad = 0.004;
constexpr double kMinContactResponseTrust = 0.35;
constexpr double kFlightClearanceM = 0.002;

} // namespace

void FlightTouchdownGate::observe(std::uint64_t sample_id, bool contact, double clearance_m, double tau) {
    if (sample_id == 0 || sample_id <= last_sample_id_ || stage_ == FlightTouchdownStage::Landed) return;
    if (sample_id - last_sample_id_ != 1) streak_ = 0;
    last_sample_id_ = sample_id;
    if (!std::isfinite(clearance_m) || !std::isfinite(tau)) {
        streak_ = 0;
        return;
    }
    const bool ascending = stage_ == FlightTouchdownStage::Ascent;
    const bool evidence = ascending ? (!contact && clearance_m >= kFlightClearanceM)
                                    : (contact && tau >= 0.5);
    streak_ = evidence ? streak_ + 1 : 0;
    if (streak_ >= 2) {
        stage_ = ascending ? FlightTouchdownStage::Airborne : FlightTouchdownStage::Landed;
        streak_ = 0;
    }
}

void applyFlightOwnedTouchdown(FlightTouchdownGate& gate, bool foot_contact,
                              const RobotState& est, double clearance_m, double tau,
                              double& tau_out, double& extra_down_z_m) {
    tau_out = std::clamp(tau, 0.0, 1.0);
    extra_down_z_m = 0.0;
    if (sensorsTrustedForContactResponse(est)) {
        gate.observe(est.sample_id, foot_contact, clearance_m, tau);
    } else {
        gate.observe(est.sample_id, false, std::numeric_limits<double>::quiet_NaN(), tau);
    }
    if (gate.stage() == FlightTouchdownStage::Landed) {
        tau_out = 1.0;
    } else if (!foot_contact) {
        adjustSwingTauAndVerticalExtension(true, false, est, tau, tau_out, extra_down_z_m);
    }
}

bool sensorsTrustedForContactResponse(const RobotState& est) {
    if (!(est.valid || est.has_valid_flag)) {
        return false;
    }
    if (!est.has_fusion_diagnostics) {
        return true;
    }
    if (est.fusion.hard_reset_requested) {
        return false;
    }
    return est.fusion.model_trust >= kMinContactResponseTrust;
}

void adjustSwingTauAndVerticalExtension(const bool in_swing,
                                        const bool foot_contact,
                                        const RobotState& est,
                                        const double tau01,
                                        double& tau_out,
                                        double& extra_down_z_m,
                                        const FootContactFusion* contact_fusion,
                                        const bool hold_early_phase) {
    tau_out = std::clamp(tau01, 0.0, 1.0);
    extra_down_z_m = 0.0;

    if (!in_swing || !sensorsTrustedForContactResponse(est)) {
        return;
    }
    // Unconfirmed contact must not collapse the ascent. Late-window touchdown
    // handling below is unchanged.
    if (hold_early_phase && tau01 < kLateTouchdownTau) {
        return;
    }

    const ContactPhase phase = contact_fusion != nullptr ? contact_fusion->phase : (foot_contact
                                                                                       ? ContactPhase::ConfirmedStance
                                                                                       : ContactPhase::Search);

    if (foot_contact) {
        // At swing start the foot begins at ground level and the servo needs
        // time (~servo_tau ~80 ms) to lift clear. While the fusion still
        // reflects the prior stance (ConfirmedStance) and we are in early
        // swing this is a normal liftoff artifact, not a premature touchdown.
        const bool liftoff_artifact =
            (contact_fusion != nullptr) &&
            (contact_fusion->phase == ContactPhase::ConfirmedStance) &&
            (tau01 < kLateTouchdownTau);
        if (!liftoff_artifact) {
            tau_out = 1.0;
        }
        return;
    }

    // Raw contact is the only authoritative touchdown signal. A stale confirmed-stance fusion
    // state can otherwise hold a lifted leg down and feed energy back into the gait loop.
    if (phase == ContactPhase::ConfirmedStance) {
        return;
    }

    if (phase == ContactPhase::ExpectedTouchdown || phase == ContactPhase::ContactCandidate) {
        const double confidence = contact_fusion != nullptr ? std::clamp(contact_fusion->confidence, 0.0f, 1.0f)
                                                            : 0.5;
        const double target_tau = std::clamp(0.92 + 0.06 * confidence, 0.0, 1.0);
        tau_out = std::max(tau_out, target_tau);
        if (tau01 >= kLateTouchdownTau) {
            const double span = std::max(1.0 - kLateTouchdownTau, 1e-6);
            const double s = std::clamp((tau01 - kLateTouchdownTau) / span, 0.0, 1.0);
            extra_down_z_m = kMaxTouchdownExtensionM * s * std::max(0.35, confidence);
        }
        return;
    }

    if (tau01 >= kLateTouchdownTau) {
        const double span = std::max(1.0 - kLateTouchdownTau, 1e-6);
        const double s = std::clamp((tau01 - kLateTouchdownTau) / span, 0.0, 1.0);
        extra_down_z_m = kMaxTouchdownExtensionM * s;
    }
}

double stanceTiltLevelingDeltaZ(const RobotState& est,
                               const MotionIntent& intent,
                               const double anchor_x,
                               const double anchor_y) {
    if (!est.has_body_twist_state) {
        return 0.0;
    }

    const double er = est.body_twist_state.twist_pos_rad.x - intent.twist.twist_pos_rad.x;
    const double ep = est.body_twist_state.twist_pos_rad.y - intent.twist.twist_pos_rad.y;
    if (std::abs(er) + std::abs(ep) < kTiltDeadzoneRad) {
        return 0.0;
    }

    const double dz =
        -kLevelGainMPerRad * (er * anchor_y + ep * anchor_x);
    return std::clamp(dz, -kMaxLevelDzM, kMaxLevelDzM);
}

} // namespace contact_foot_response
