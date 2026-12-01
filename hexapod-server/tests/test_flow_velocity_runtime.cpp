#include "robot_runtime.hpp"
#include "physics_sim_estimator.hpp"
#include "optical_flow_observer.hpp"
#include "body_imu_observer.hpp"
#include "sonar_observer.hpp"
#include <chrono>
#include <cmath>
#include <thread>
#include <iostream>
#include <stdexcept>
uint64_t mono(){return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
class BodyMock final:public IHardwareBridge {
public:
    bool fail{false};
    uint64_t sequence{};
    bool init()override{return true;}
    bool read(RobotState& s)override{
        if(fail)return false;
        s={};s.bus_ok=s.valid=s.has_valid_flag=s.has_body_twist_state=s.has_imu=s.has_power_state=true;
        s.sample_id=++sequence;s.timestamp_us={mono()};s.voltage=12;s.current=.12;
        s.body_twist_state.body_trans_m.z=.14;s.body_twist_state.body_trans_mps.x=.02;
        s.foot_contacts.fill(true);s.imu.valid=true;s.imu.timestamp_us=s.timestamp_us;s.imu.source=ImuSourceKind::PhysicsSimulation;
        s.imu.accel_mps2={0,0,9.80665};return true;
    }
    bool write(const JointTargets&)override{return true;} // Test double, never hardware.
};
class FlowMock final:public IOpticalFlowObservationSource {
public:
    bool physical{false};
    mutable uint64_t calls{};
    hexapod_bridge::flow::View snapshot()const override{
        namespace f=hexapod_bridge::flow;
        f::View v;v.simulated=!physical;v.health="fresh_unqualified";v.range_fresh=v.flow_fresh=true;
        v.range_age_upper_us=v.flow_age_upper_us=0;v.mount.configured=true;v.mount.position_m={0,0,.1};
        v.sample.stream[0]=7;v.sample.sequence=v.sample.range_sequence=v.sample.flow_sequence=++calls;
        v.sample.protocol=physical?f::Protocol::Micolink:f::Protocol::IdealSim;v.sample.status=f::Status::Receiving;
        v.sample.distance_m=.24;v.sample.raw_x=42;v.sample.raw_y=0;v.sample.quality=255;return v;
    }
};
class ImuMock final:public IBodyImuObservationSource {
public:
    mutable uint64_t calls{};
    hexapod_bridge::body_imu::View snapshot()const override{
        namespace i=hexapod_bridge::body_imu;i::View v;v.peer_authenticated=true;v.health="fresh_unqualified";
        v.sample.stream[0]=2;v.sample.status=i::Status::Receiving;v.sample.sequence=++calls*2;
        for(size_t c=0;c<2;++c){
            v.sample.channel_sequence[c]=v.sample.sequence-1+c;v.fresh[c]=true;v.age_upper_us[c]=0;
            auto& w=v.sample.wire[c];w[0]=0x7e;w[1]=0x23;w[2]=uint8_t(i::kLengths[c]);w[3]=i::kKinds[c];
            if(c==0)w[9]=8;
            else{const float q=1;uint32_t bits;std::memcpy(&bits,&q,4);for(size_t b=0;b<4;++b)w[4+b]=uint8_t(bits>>(8*b));}
            for(size_t b=0;b<i::kLengths[c]-1;++b)w[i::kLengths[c]-1]=uint8_t(w[i::kLengths[c]-1]+w[b]);
        }
        return v;
    }
};
class SonarMock final:public ISonarObservationSource {
public:
    mutable uint64_t calls{};
    hexapod_bridge::sonar::View snapshot()const override{
        namespace s=hexapod_bridge::sonar;s::View v;
        v.fresh=true;v.health="fresh_unqualified";v.age_upper_us=0;
        v.mount.configured=true;v.mount.position_m={0,0,.1};
        v.sample.stream[0]=3;v.sample.sequence=++calls;v.sample.status=s::Status::Plausible;
        v.sample.pulse_ns=static_cast<uint64_t>(std::llround(.26*2e9/v.sample.sound_speed_mps));
        v.sample.distance_m=v.sample.pulse_ns*v.sample.sound_speed_mps/2e9;
        return v;
    }
};
int main(){try{
    auto hardware=std::make_unique<BodyMock>();auto* body=hardware.get();auto source=std::make_shared<FlowMock>();
    control_config::ControlConfig config;config.flow_velocity_aid.enabled=config.flow_velocity_aid.apply_to_estimate=true;
    config.flow_velocity_aid.calibration_confirmed=config.flow_velocity_aid.ground_reference_set=config.flow_velocity_aid.rotation_model_confirmed=true;
    config.telemetry.optical_flow_observer=source;
    auto sonar=std::make_shared<SonarMock>();config.telemetry.sonar_observer=sonar;
    config.sonar_height_aid.enabled=config.sonar_height_aid.ground_reference_set=
        config.sonar_height_aid.ground_return_confirmed=true;
    PhysicsSimEstimator reference;reference.configure(config.fusion);RobotState baseline;
    RobotRuntime runtime(std::move(hardware),std::make_unique<PhysicsSimEstimator>(),nullptr,config);
    check(runtime.init(),"runtime init");
    uint64_t accepted=0;
    for(int i=0;i<60;++i){
        MotionIntent intent;intent.requested_mode=RobotMode::STAND;intent.timestamp_us={mono()};intent.sample_id=i+2;
        intent.twist.body_trans_m.z=.14;runtime.setMotionIntentForTest(intent);
        runtime.busStep();baseline=reference.update(runtime.rawSnapshot());
        runtime.estimatorStep();runtime.safetyStep();runtime.controlStep();
        accepted+=runtime.estimatedSnapshot().flow_velocity_aid.accepted;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    const auto before=runtime.estimatedSnapshot();
    check(before.sonar_height_aid.accepted&&before.sonar_height_aid.applied,"sonar recovery fixture never aided height");
    std::cerr<<server_flow::velocityAidJson(before.flow_velocity_aid)<<" mode="<<int(runtime.getStatus().active_mode)
             <<" fault="<<int(runtime.getStatus().active_fault)<<" calls="<<source->calls<<" accepted="<<accepted<<'\n';
    check(accepted>10&&before.body_twist_state.body_trans_mps.x>.09,"actual runtime did not apply velocity aid");
    check(before.body_twist_state.body_trans_m.x==baseline.body_twist_state.body_trans_m.x,
          "velocity aiding changed base pose/odometry");
    const auto calls=source->calls;body->fail=true;runtime.busStep();runtime.estimatorStep();
    const auto held=runtime.estimatedSnapshot();
    check(!held.flow_velocity_aid.accepted&&std::string(held.flow_velocity_aid.reason)=="bus_unavailable","bus failure accepted flow");
    check(held.timestamp_us.value==before.timestamp_us.value&&held.sample_id==before.sample_id,"flow renewed failed bus timestamp");
    check(source->calls==calls,"bus failure fetched fresh sensor to revive estimate");
    check(!held.estimation_evidence.planar_velocity_aided,"held sample retained fresh aiding authority");
    check(!held.sonar_height_aid.accepted&&!held.sonar_height_aid.applied&&
          held.sonar_height_aid.correction_m==0,"bus failure retained active sonar correction diagnostics");
    body->fail=false;std::this_thread::sleep_for(std::chrono::milliseconds(5));
    runtime.busStep();runtime.estimatorStep();
    const auto resumed=runtime.estimatedSnapshot();
    check(!resumed.sonar_height_aid.accepted&&!resumed.sonar_height_aid.applied&&
          resumed.sonar_height_aid.consistent_samples==0,"sonar history crossed failed bus epoch");
    for(int n=1;n<=3;++n){
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        runtime.busStep();runtime.estimatorStep();
        const auto rebuilding=runtime.estimatedSnapshot();
        check(rebuilding.sonar_height_aid.consistent_samples==static_cast<uint32_t>(n),
              "sonar failed to rebuild distinct-sample history after outage");
        check(rebuilding.sonar_height_aid.accepted==(n==3),"sonar recovery skipped three-sample warmup");
    }
    auto second_hardware=std::make_unique<BodyMock>();auto* second_body=second_hardware.get();
    auto physical_flow=std::make_shared<FlowMock>();physical_flow->physical=true;auto mapped_imu=std::make_shared<ImuMock>();
    config.flow_velocity_aid.apply_to_estimate=false;config.body_imu_shadow.enabled=config.body_imu_shadow.position_enabled=true;
    config.body_imu_shadow.mount_confirmed=config.body_imu_shadow.bias_set=config.body_imu_shadow.quaternion_model_confirmed=true;
    config.telemetry.optical_flow_observer=physical_flow;config.telemetry.body_imu_observer=mapped_imu;
    PhysicsSimEstimator second_reference;second_reference.configure(config.fusion);
    RobotRuntime shadow_runtime(std::move(second_hardware),std::make_unique<PhysicsSimEstimator>(),nullptr,config);
    check(shadow_runtime.init(),"shadow runtime init");
    accepted=0;
    for(int n=0;n<100;++n){
        MotionIntent intent;intent.requested_mode=RobotMode::STAND;intent.timestamp_us={mono()};intent.sample_id=n+2;
        intent.twist.body_trans_m.z=.14;shadow_runtime.setMotionIntentForTest(intent);
        shadow_runtime.busStep();baseline=second_reference.update(shadow_runtime.rawSnapshot());
        shadow_runtime.estimatorStep();shadow_runtime.safetyStep();shadow_runtime.controlStep();
        accepted+=shadow_runtime.estimatedSnapshot().flow_velocity_aid.accepted;std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    const auto shadow=shadow_runtime.estimatedSnapshot();
    check(accepted>10&&shadow.body_imu_shadow.accepted&&shadow.body_imu_shadow.position_available,"mapped gyro did not feed flow/position shadow");
    check(shadow.body_imu_shadow.relative_position_m.x>.01,"relative odometry did not accumulate");
    check(shadow.body_twist_state.body_trans_mps.x==baseline.body_twist_state.body_trans_mps.x&&
          shadow.body_twist_state.body_trans_m.x==baseline.body_twist_state.body_trans_m.x,"shadow changed live state");
    check(shadow.imu.source==ImuSourceKind::PhysicsSimulation&&shadow_runtime.rawSnapshot().imu.source==ImuSourceKind::PhysicsSimulation,
          "unqualified IMU escaped shadow copies");
    check(!shadow.flow_velocity_aid.applied&&!shadow.estimation_evidence.planar_velocity_aided,"shadow acquired control authority");
    const auto imu_calls=mapped_imu->calls;second_body->fail=true;shadow_runtime.busStep();shadow_runtime.estimatorStep();
    const auto stopped=shadow_runtime.estimatedSnapshot();
    check(!stopped.body_imu_shadow.accepted&&!stopped.body_imu_shadow.position_available&&mapped_imu->calls==imu_calls,"bus loss revived IMU shadow");
    check(stopped.timestamp_us.value==shadow.timestamp_us.value,"shadow renewed held sample timestamp");
    std::cout<<"runtime shared-source velocity aiding / physical-style mapped IMU shadow / failed bus hold checks passed\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
