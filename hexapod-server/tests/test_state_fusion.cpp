#include "state_fusion.hpp"

#include <chrono>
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

RobotState makeSample(uint64_t sample_id,
                      uint64_t timestamp_us,
                      bool contact,
                      double body_z_m,
                      double roll_rad = 0.0,
                      double pitch_rad = 0.0) {
    RobotState st{};
    st.sample_id = sample_id;
    st.timestamp_us = TimePointUs{timestamp_us};
    st.foot_contacts.fill(contact);
    st.has_body_twist_state = true;
    st.body_twist_state.body_trans_m = PositionM3{0.0, 0.0, body_z_m};
    st.body_twist_state.body_trans_mps = VelocityMps3{0.0, 0.0, 0.0};
    st.body_twist_state.twist_pos_rad = EulerAnglesRad3{roll_rad, pitch_rad, 0.0};
    st.body_twist_state.twist_vel_radps = AngularVelocityRadPerSec3{0.0, 0.0, 0.0};
    return st;
}

} // namespace

int main() {
    control_config::FusionConfig config{};
    config.contact_debounce_samples = 2;
    config.touchdown_window = std::chrono::milliseconds{40};
    config.contact_hold_window = std::chrono::milliseconds{80};
    config.soft_pose_resync_m = 0.03;
    config.hard_pose_resync_m = 0.12;

    // Returning contact must not remove the support grace which was still
    // available one sample earlier. It is not a newly arriving foot, but also
    // must not be confirmed before the usual debounce count.
    {
        state_fusion::StateFusion bounce{config};
        (void)bounce.update(makeSample(1, 1'000'000, true, .14), state_fusion::FusionSourceMode::Measured);
        (void)bounce.update(makeSample(2, 1'005'000, false, .14), state_fusion::FusionSourceMode::Measured);
        const auto lost = bounce.update(makeSample(3, 1'010'000, false, .14), state_fusion::FusionSourceMode::Measured);
        const auto returned = bounce.update(makeSample(4, 1'015'000, true, .14), state_fusion::FusionSourceMode::Measured);
        if (!expect(lost.foot_contact_fusion[0].phase == ContactPhase::LostCandidate, "fixture must enter loss grace")
            || !expect(returned.foot_contact_fusion[0].phase == ContactPhase::LostCandidate, "returning contact must preserve unexpired grace")
            || !expect(!returned.foot_contacts[0], "reacquisition must still debounce")
            || !expect(returned.foot_contact_fusion[0].touchdown_window_end_us.value == lost.foot_contact_fusion[0].touchdown_window_end_us.value,
                       "reacquisition must not extend the loss grace")) return EXIT_FAILURE;
        const auto confirmed = bounce.update(makeSample(5, 1'020'000, true, .14), state_fusion::FusionSourceMode::Measured);
        if (!expect(confirmed.foot_contacts[0], "second returning sample confirms contact")) return EXIT_FAILURE;

        state_fusion::StateFusion expired{config};
        (void)expired.update(makeSample(1, 1'000'000, true, .14), state_fusion::FusionSourceMode::Measured);
        (void)expired.update(makeSample(2, 1'005'000, false, .14), state_fusion::FusionSourceMode::Measured);
        (void)expired.update(makeSample(3, 1'010'000, false, .14), state_fusion::FusionSourceMode::Measured);
        const auto late = expired.update(makeSample(4, 1'060'000, true, .14), state_fusion::FusionSourceMode::Measured);
        if (!expect(late.foot_contact_fusion[0].phase == ContactPhase::ExpectedTouchdown && !late.foot_contacts[0],
                    "expired loss must restart touchdown validation")) return EXIT_FAILURE;
    }

    {
        state_fusion::StateFusion contacts{config};
        using state_fusion::FusionSourceMode;
        const auto unknown = contacts.update(makeSample(1, 1'000'000, false, .14), FusionSourceMode::Measured);
        const auto detected = contacts.update(makeSample(2, 1'005'000, true, .14), FusionSourceMode::Measured);
        const auto clear = contacts.update(makeSample(3, 1'100'000, false, .14), FusionSourceMode::Measured);
        contacts.reset();
        const auto reset = contacts.update(makeSample(4, 1'105'000, false, .14), FusionSourceMode::Measured);
        RobotState reported_clear = makeSample(5, 1'110'000, false, .14);
        reported_clear.has_foot_contact_observation = true;
        const auto explicit_clear = contacts.update(reported_clear, FusionSourceMode::Measured);
        if (!expect(!unknown.has_foot_contact_observation, "A legacy all-clear startup has unknown availability") ||
            !expect(detected.has_foot_contact_observation && clear.has_foot_contact_observation,
                    "Once observed, the switch sample remains available with all contacts clear") ||
            !expect(!reset.has_foot_contact_observation && explicit_clear.has_foot_contact_observation,
                    "Reset clears learned availability and accepts explicit observations")) return EXIT_FAILURE;
    }

    state_fusion::StateFusion fusion{config};

    RobotState first = makeSample(1, 1'000'000, true, 0.08);
    RobotState out1 = fusion.update(first, state_fusion::FusionSourceMode::Measured);
    if (!expect(out1.has_fusion_diagnostics, "fusion diagnostics should be attached") ||
        !expect(out1.foot_contacts[0], "confirmed contact should remain load-bearing") ||
        !expect(out1.foot_contact_fusion[0].phase == ContactPhase::ConfirmedStance,
                "first contact sample should confirm stance immediately") ||
        !expect(out1.fusion.model_trust > 0.6, "good contact confidence should produce healthy trust")) {
        return EXIT_FAILURE;
    }

    RobotState release = makeSample(2, 1'040'000, false, 0.08);
    RobotState out2 = fusion.update(release, state_fusion::FusionSourceMode::Measured);
    if (!expect(out2.foot_contacts[0], "hold window should keep stance briefly after contact loss") ||
        !expect(out2.foot_contact_fusion[0].phase == ContactPhase::ConfirmedStance,
                "contact hold should stay in confirmed stance during the debounce window")) {
        return EXIT_FAILURE;
    }

    RobotState release_again = makeSample(3, 1'080'000, false, 0.08);
    RobotState out3 = fusion.update(release_again, state_fusion::FusionSourceMode::Measured);
    if (!expect(!out3.foot_contacts[0], "second missing raw-contact sample should release fused contact") ||
        !expect(out3.foot_contact_fusion[0].phase == ContactPhase::LostCandidate,
                "second raw-contact miss should force lost-candidate even within the hold window")) {
        return EXIT_FAILURE;
    }

    RobotState reacquire = makeSample(4, 1'140'000, true, 0.08);
    RobotState out4 = fusion.update(reacquire, state_fusion::FusionSourceMode::Measured);
    if (!expect(out4.foot_contact_fusion[0].phase == ContactPhase::ExpectedTouchdown ||
                    out4.foot_contact_fusion[0].phase == ContactPhase::ContactCandidate ||
                    out4.foot_contact_fusion[0].phase == ContactPhase::ConfirmedStance,
                "reacquired contact should re-enter touchdown validation") ||
        !expect(out4.fusion.model_trust <= out1.fusion.model_trust,
                "reacquisition should be no more trusted than the stable initial stance")) {
        return EXIT_FAILURE;
    }

    RobotState confirmed = makeSample(5, 1'180'000, true, 0.08);
    RobotState out5 = fusion.update(confirmed, state_fusion::FusionSourceMode::Measured);
    if (!expect(out5.foot_contacts[0], "second contact sample should confirm stance again") ||
        !expect(out5.foot_contact_fusion[0].phase == ContactPhase::ConfirmedStance,
                "debounced contact should return to confirmed stance")) {
        return EXIT_FAILURE;
    }

    RobotState baseline = makeSample(6, 1'220'000, true, 0.08);
    (void)fusion.update(baseline, state_fusion::FusionSourceMode::Measured);

    RobotState divergent = makeSample(7, 1'260'000, true, 0.28, 0.85, 0.0);
    RobotState out6 = fusion.update(divergent, state_fusion::FusionSourceMode::Measured);
    if (!expect(out6.has_fusion_diagnostics, "divergent sample should still report diagnostics") ||
        !expect(out6.fusion.resync_requested, "large pose jumps should request a resync") ||
        !expect(out6.fusion.hard_reset_requested, "large pose jumps should request a hard reset") ||
        !expect(out6.fusion.model_trust < out5.fusion.model_trust,
                "large pose jumps should reduce model trust")) {
        return EXIT_FAILURE;
    }

    state_fusion::StateFusion contact_only_fusion{config};
    (void)contact_only_fusion.update(makeSample(8, 1'300'000, true, 0.28, 0.0, 0.0),
                                     state_fusion::FusionSourceMode::Measured);
    RobotState contact_churn = makeSample(9, 1'340'000, false, 0.28, 0.0, 0.0);
    RobotState out7 = contact_only_fusion.update(contact_churn, state_fusion::FusionSourceMode::Measured);
    if (!expect(out7.has_fusion_diagnostics, "contact churn should still report diagnostics") ||
        !expect(!out7.fusion.resync_requested, "contact churn alone should not request a resync") ||
        !expect(!out7.fusion.hard_reset_requested, "contact churn alone should not request a hard reset")) {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
