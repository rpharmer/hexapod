#include "foot_planners.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

namespace {

bool expect(bool condition, const char* message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        return false;
    }
    return true;
}

bool nearlyEqual(double lhs, double rhs, double eps = 1e-9) {
    return std::abs(lhs - rhs) <= eps;
}

} // namespace

int main(int argc,char** argv) {
    if(argc==2&&std::string{argv[1]}=="--native-error-screen"){
#ifdef _WIN32
        _putenv_s("HEXAPOD_NATIVE_VELOCITY_ERROR_SCREEN","1");
#else
        setenv("HEXAPOD_NATIVE_VELOCITY_ERROR_SCREEN","1",1);
#endif
        RobotState state{};state.valid=true;state.has_body_twist_state=true;state.timestamp_us.value=100000;
        state.estimation_evidence.simulated=true;state.body_twist_state.body_trans_mps=VelocityMps3{.03,.01,0};
        auto& evidence=state.probabilistic_control;evidence.enabled=true;evidence.applied=true;evidence.velocity=true;
        evidence.policy="native_atomic_completed_state_probe_v1";evidence.consistent_samples=3;evidence.expires_at_us=150000;
        const BodyTwist command{Vec3{.08,-.02,0},Vec3{0,0,.2}};
        const auto corrected=bodyVelocityForFootPlanning(state,command,0);
        if(!expect(nearlyEqual(corrected.linear_mps.x,.13)&&nearlyEqual(corrected.linear_mps.y,-.05)&&
                   nearlyEqual(corrected.angular_radps.z,.2),"native speed-error correction sign or angular isolation"))return EXIT_FAILURE;
        for(unsigned variant=0;variant<8;++variant){
            auto denied=state;
            if(variant==0)denied.estimation_evidence.simulated=false;
            if(variant==1)denied.probabilistic_control.applied=false;
            if(variant==2)denied.probabilistic_control.velocity=false;
            if(variant==3)denied.probabilistic_control.policy="simulation_statistical_mean_v1";
            if(variant==4)denied.probabilistic_control.expires_at_us=99999;
            if(variant==5)denied.probabilistic_control.consistent_samples=2;
            if(variant==6)denied.valid=false;
            if(variant==7)denied.probabilistic_control.enabled=false;
            const auto result=bodyVelocityForFootPlanning(denied,command,0);
            if(!expect(nearlyEqual(result.linear_mps.x,.08)&&nearlyEqual(result.linear_mps.y,-.02),
                       "unavailable, physical, point-profile or expired data enabled native speed screen"))return EXIT_FAILURE;
        }
        return EXIT_SUCCESS;
    }
    const BodyTwist cmd_twist{
        Vec3{0.08, 0.015, 0.01},
        Vec3{0.02, -0.03, 0.25},
    };

    RobotState est{};
    est.valid = true;
    est.has_body_twist_state = true;
    est.body_twist_state.body_trans_mps = VelocityMps3{0.08, 0.005, -0.02};
    est.body_twist_state.twist_vel_radps = AngularVelocityRadPerSec3{0.04, -0.01, 0.3};

    const BodyVelocityCommand blended = bodyVelocityForFootPlanning(est, cmd_twist, 0.35);
    const double expected_wz = cmd_twist.angular_radps.z * 0.65 + 0.3 * 0.35;
    if (!expect(nearlyEqual(blended.linear_mps.x, cmd_twist.linear_mps.x) &&
                    nearlyEqual(blended.linear_mps.y, cmd_twist.linear_mps.y) &&
                    nearlyEqual(blended.linear_mps.z, cmd_twist.linear_mps.z) &&
                    nearlyEqual(blended.angular_radps.z, expected_wz),
                "foot planning should keep default linear motion intent-driven while blending estimator yaw")) {
        return EXIT_FAILURE;
    }

    const BodyVelocityCommand estimator_only = bodyVelocityForFootPlanning(est, cmd_twist, 1.0);
    if (!expect(nearlyEqual(estimator_only.linear_mps.x, cmd_twist.linear_mps.x) &&
                    nearlyEqual(estimator_only.linear_mps.y, cmd_twist.linear_mps.y) &&
                    nearlyEqual(estimator_only.linear_mps.z, cmd_twist.linear_mps.z),
                "default full blend should not feed estimator linear velocity into the foot planner")) {
        return EXIT_FAILURE;
    }
    if (!expect(nearlyEqual(estimator_only.angular_radps.x, cmd_twist.angular_radps.x) &&
                    nearlyEqual(estimator_only.angular_radps.y, cmd_twist.angular_radps.y) &&
                    nearlyEqual(estimator_only.angular_radps.z, 0.3),
                "full blend should preserve commanded roll/pitch while blending estimator yaw")) {
        return EXIT_FAILURE;
    }

    RobotState low_trust_est = est;
    low_trust_est.has_fusion_diagnostics = true;
    low_trust_est.fusion.model_trust = 0.25;
    const BodyVelocityCommand low_trust = bodyVelocityForFootPlanning(low_trust_est, cmd_twist, 1.0);
    if (!expect(nearlyEqual(low_trust.linear_mps.x, cmd_twist.linear_mps.x) &&
                    nearlyEqual(low_trust.linear_mps.y, cmd_twist.linear_mps.y) &&
                    nearlyEqual(low_trust.angular_radps.z, est.body_twist_state.twist_vel_radps.z),
                "low fusion trust should suppress linear velocity blend while preserving yaw blend")) {
        return EXIT_FAILURE;
    }

    RobotState missing_twist = est;
    missing_twist.has_body_twist_state = false;
    const BodyVelocityCommand missing_result = bodyVelocityForFootPlanning(missing_twist, cmd_twist, 0.35);
    if (!expect(nearlyEqual(missing_result.linear_mps.x, cmd_twist.linear_mps.x) &&
                    nearlyEqual(missing_result.linear_mps.y, cmd_twist.linear_mps.y) &&
                    nearlyEqual(missing_result.linear_mps.z, cmd_twist.linear_mps.z) &&
                    nearlyEqual(missing_result.angular_radps.z, cmd_twist.angular_radps.z),
                "missing body twist state should fall back to intent-only command")) {
        return EXIT_FAILURE;
    }

    RobotState invalid_est = est;
    invalid_est.valid = false;
    const BodyVelocityCommand invalid_result = bodyVelocityForFootPlanning(invalid_est, cmd_twist, 1.0);
    if (!expect(nearlyEqual(invalid_result.linear_mps.x, cmd_twist.linear_mps.x) &&
                    nearlyEqual(invalid_result.angular_radps.x, cmd_twist.angular_radps.x),
                "invalid estimator state should also fall back to intent-only command")) {
        return EXIT_FAILURE;
    }

    SwingFootInputs medial{};
    medial.anchor = Vec3{0.0, 0.20, -0.14};
    medial.stance_end = Vec3{-0.04, 0.05, -0.14};
    medial.v_liftoff_body = Vec3{};
    medial.tau01 = 0.0;
    medial.swing_span = 0.5;
    medial.f_hz = 1.0;
    medial.step_length_m = 0.06;
    medial.swing_height_m = 0.03;
    medial.static_stability_margin_m = 1.0;
    Vec3 medial_pos{};
    Vec3 medial_vel{};
    planSwingFoot(RobotState{}, BodyTwist{}, medial, medial_pos, medial_vel);
    if (!expect(medial_pos.y + 1e-9 >= 0.16, "early-swing Y must not tuck more than 40 mm inside +Y anchor")) {
        return EXIT_FAILURE;
    }
    medial.anchor.y = -0.20;
    medial.stance_end.y = -0.05;
    planSwingFoot(RobotState{}, BodyTwist{}, medial, medial_pos, medial_vel);
    if (!expect(medial_pos.y - 1e-9 <= -0.16, "early-swing Y must not tuck more than 40 mm inside -Y anchor")) {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
