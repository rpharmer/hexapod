#include "estimator.hpp"
#include "physics_sim_estimator.hpp"
#include "safety_supervisor.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
int checks=0;
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
RobotState rawSample(uint64_t seq,uint64_t time){
    RobotState raw;raw.sample_id=seq;raw.timestamp_us={time};raw.valid=raw.has_valid_flag=true;
    raw.bus_ok=raw.has_power_state=true;raw.voltage=5.2;raw.current=.12;raw.foot_contacts.fill(true);
    return raw;
}
int main(){try{
    SimpleEstimator estimator;auto raw=rawSample(1,1000000);const auto first=estimator.update(raw);
    check(first.valid&&first.has_body_twist_state,"valid plane fixture");
    check(first.voltage==raw.voltage&&first.current==raw.current&&first.has_power_state,"power fields lost");
    check(first.estimation_evidence.command_echo_legs==6&&first.estimation_evidence.contact_plane_proxy,"kinematic proxy not reported");
    check(!first.estimation_evidence.planar_position_measured&&!first.estimation_evidence.planar_velocity_measured&&
          !first.estimation_evidence.heading_measured&&!first.estimation_evidence.independent_body_gyro,"proxy became measured authority");
    check(first.imu.source==ImuSourceKind::ContactPlaneSynthetic,"fallback gyro classification");
    SimpleEstimator quality_estimator;
    auto feedback=rawSample(1,3000000);
    for(auto& quality:feedback.joint_state_quality){
        quality.source=JointStateSource::Measured;quality.position_valid=true;
        quality.age_us=17000;quality.confidence=.7;
    }
    feedback.joint_state_quality[0].position_valid=false;
    const auto quality_result=quality_estimator.update(feedback);
    check(!quality_result.joint_state_quality[0].position_valid,"invalid feedback promoted to valid joints");
    check(quality_result.has_body_twist_state,"one invalid leg discarded remaining valid support evidence");
    check(quality_result.joint_state_quality[1].age_us==17000&&
          quality_result.joint_state_quality[1].confidence==.7,"feedback age/confidence refreshed by estimator");
    feedback.timestamp_us={3005000};feedback.sample_id++;
    const auto aged_result=quality_estimator.update(feedback);
    check(!aged_result.joint_state_quality[1].velocity_valid,"aged positions became fresh differentiated feedback");
    // Explicitly invalid legs must not leave old support-plane points behind.
    for(auto& quality:feedback.joint_state_quality)quality.position_valid=false;
    feedback.timestamp_us={3010000};feedback.sample_id++;
    const auto unavailable=quality_estimator.update(feedback);
    check(!unavailable.has_body_twist_state&&!unavailable.has_imu&&
          !unavailable.estimation_evidence.contact_plane_proxy,"invalid joints retained a plane/software IMU");
    SafetySupervisor supervisor;MotionIntent stand;stand.requested_mode=RobotMode::STAND;
    check(supervisor.evaluate(feedback,unavailable,stand).actuator_state_unobserved,
          "invalid feedback bypassed actuator-unobserved safety classification");
    for(auto& quality:feedback.joint_state_quality){quality.position_valid=true;quality.age_us=300000;}
    feedback.timestamp_us={3015000};feedback.sample_id++;
    const auto expired_feedback=quality_estimator.update(feedback);
    check(!expired_feedback.has_body_twist_state&&!expired_feedback.has_imu,
          "expired joint positions renewed contact-plane evidence");
    for(auto& quality:feedback.joint_state_quality)quality.age_us=0;
    feedback.timestamp_us={3020000};feedback.sample_id++;
    const auto fresh_feedback=quality_estimator.update(feedback);
    check(fresh_feedback.has_body_twist_state&&!fresh_feedback.joint_state_quality[1].velocity_valid,
          "first fresh sample differentiated through aged feedback");
    feedback.timestamp_us={3025000};feedback.sample_id++;
    const auto second_feedback=quality_estimator.update(feedback);
    check(second_feedback.joint_state_quality[1].velocity_valid,"fresh joint-rate history did not recover");
    auto invalid=rawSample(2,1005000);invalid.valid=false;const auto rejected=estimator.update(invalid);
    check(!rejected.valid&&rejected.has_valid_flag,"explicit invalid read promoted");
    auto bad=rawSample(3,1010000);bad.leg_states[0].joint_state[0].pos_rad=AngleRad{std::numeric_limits<double>::quiet_NaN()};
    check(!estimator.update(bad).valid,"NaN joint became valid estimate");
    auto lost=rawSample(4,1015000);lost.bus_ok=false;check(!estimator.update(lost).valid,"failed bus became valid");
    auto fresh=rawSample(5,1020000);const auto recovered=estimator.update(fresh);
    check(recovered.valid&&recovered.has_body_twist_state&&std::isfinite(recovered.body_twist_state.body_trans_m.z),"safe recovery");
    auto reversed=rawSample(6,1019000);check(!estimator.update(reversed).valid,"reversed sample time promoted");
    state_fusion::StateFusion fusion;
    auto pose=rawSample(1,2000000);pose.has_body_twist_state=true;pose.body_twist_state.body_trans_m.z=.14;
    auto initial=fusion.update(pose,state_fusion::FusionSourceMode::Measured);
    auto gap=pose;gap.sample_id=2;gap.timestamp_us={2005000};gap.foot_contacts.fill(false);
    const auto once=fusion.update(gap,state_fusion::FusionSourceMode::Measured);
    auto repeat=gap;repeat.sample_id=3;
    const auto held=fusion.update(repeat,state_fusion::FusionSourceMode::Measured);
    check(held.sample_id==once.sample_id&&held.timestamp_us.value==once.timestamp_us.value,"duplicate renewed sample");
    check(held.foot_contact_fusion[0].confidence==once.foot_contact_fusion[0].confidence&&
          held.foot_contact_fusion[0].phase==once.foot_contact_fusion[0].phase,"duplicate advanced debounce");
    auto nan=pose;nan.sample_id=4;nan.timestamp_us={2010000};
    nan.body_twist_state.body_trans_m.x=std::numeric_limits<double>::quiet_NaN();
    check(!fusion.update(nan,state_fusion::FusionSourceMode::Measured).valid,"nonfinite pose promoted");
    auto flagged=pose;flagged.sample_id=5;flagged.timestamp_us={2015000};flagged.valid=false;
    check(!fusion.update(flagged,state_fusion::FusionSourceMode::Measured).valid,"fusion lost invalid flag");
    PhysicsSimEstimator physics;auto simulation=pose;simulation.imu.source=ImuSourceKind::PhysicsSimulation;
    simulation.has_imu=simulation.imu.valid=true;const auto sim=physics.update(simulation);
    check(sim.estimation_evidence.simulated&&sim.estimation_evidence.planar_position_measured&&
          sim.estimation_evidence.planar_velocity_measured&&sim.estimation_evidence.heading_measured,"sim evidence missing");
    check(sim.estimation_evidence.independent_body_gyro&&!sim.estimation_evidence.contact_plane_proxy,"sim gyro proxy confusion");
    check(initial.valid,"valid initial pose");
    const EulerAnglesRad3 tilted{.4,-.3,.7};
    const AngularVelocityRadPerSec3 rate{0,.2,0};
    const double duration=.2;
    const auto integrated=integrateBodyAngularRate(tilted,rate,duration);
    const Mat3 expected=(Mat3::rotZ(tilted.z)*Mat3::rotY(tilted.y)*Mat3::rotX(tilted.x))*Mat3::rotY(.04);
    const Mat3 actual=Mat3::rotZ(integrated.z)*Mat3::rotY(integrated.y)*Mat3::rotX(integrated.x);
    double error=0;for(int i=0;i<3;++i)for(int j=0;j<3;++j)error=std::max(error,std::abs(actual.m[i][j]-expected.m[i][j]));
    check(error<1e-12,"body gyro integrated as Euler rates");
    check(std::abs(integrated.z-tilted.z)>1e-3,"tilted pitch-axis gyro failed coupled yaw kinematics");
    const auto body_rate=eulerRatesToBodyAngularRate(tilted,{0,.2,0});
    check(std::abs(body_rate.y-.2*std::cos(.4))<1e-12&&
          std::abs(body_rate.z+.2*std::sin(.4))<1e-12,"Euler derivative mislabeled body gyro");
    std::cout<<"fusion evidence/authority integrity checks: "<<checks<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
