#include "native_completed_control_aid.hpp"
#include "physics_sim_estimator.hpp"
#include "support/native_acquisition_noise_probe.hpp"
#include "support/native_interval_control_probe.hpp"
#include <atomic>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace po=probabilistic_observer;
namespace wo=probabilistic_observation;
static unsigned comparisons{},applied{},histories{};
static double max_error{};
static void need(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
static void same(double a,double b){
    need(std::isfinite(a)&&std::isfinite(b),"nonfinite mapped value");
    max_error=std::max(max_error,std::abs(a-b));++comparisons;
    need(std::abs(a-b)<=1e-12,"completed consumer differs from coherent probe");
}
static void compare(const RobotState& a,const RobotState& b){
    need(a.valid==b.valid&&a.probabilistic_control.applied==b.probabilistic_control.applied,"adapter acceptance differs");
    if(!a.probabilistic_control.applied)return;
    ++applied;
    need(a.timestamp_us.value==b.timestamp_us.value&&a.sample_id==b.sample_id&&a.foot_contacts==b.foot_contacts,
         "query-time base identity/contact mismatch");
    const auto& x=a.probabilistic_control;const auto& y=b.probabilistic_control;
    need(x.epoch==y.epoch&&x.estimate_us==y.estimate_us&&x.mapped_at_us==y.mapped_at_us&&x.expires_at_us==y.expires_at_us&&
         x.height==y.height&&x.velocity==y.velocity&&x.tilt==y.tilt&&x.completed_delayed_state==y.completed_delayed_state&&
         x.consistent_samples==y.consistent_samples,"diagnostic source/time/component mismatch");
    same(x.safety_roll_abs,y.safety_roll_abs);same(x.safety_pitch_abs,y.safety_pitch_abs);
    same(x.safety_planar_speed,y.safety_planar_speed);same(x.safety_height_m,y.safety_height_m);
    const auto& u=a.body_twist_state;const auto& v=b.body_twist_state;
    const std::array<Vec3,4> us{u.body_trans_m.raw(),u.body_trans_mps.raw(),u.twist_pos_rad.raw(),u.twist_vel_radps.raw()};
    const std::array<Vec3,4> vs{v.body_trans_m.raw(),v.body_trans_mps.raw(),v.twist_pos_rad.raw(),v.twist_vel_radps.raw()};
    for(unsigned k=0;k<4;++k){same(us[k].x,vs[k].x);same(us[k].y,vs[k].y);same(us[k].z,vs[k].z);}
    for(unsigned leg=0;leg<kNumLegs;++leg)for(unsigned joint=0;joint<kJointsPerLeg;++joint){
        same(a.leg_states[leg].joint_state[joint].pos_rad.value,b.leg_states[leg].joint_state[joint].pos_rad.value);
        same(a.leg_states[leg].joint_state[joint].vel_radps.value,b.leg_states[leg].joint_state[joint].vel_radps.value);
    }
    need(a.has_imu==b.has_imu&&a.imu.valid==b.imu.valid&&a.imu.source==b.imu.source&&
         a.estimation_evidence.planar_velocity_measured==b.estimation_evidence.planar_velocity_measured&&
         a.estimation_evidence.planar_velocity_aided==b.estimation_evidence.planar_velocity_aided,
         "independent IMU or velocity provenance changed");
    same(a.imu.gyro_radps.x,b.imu.gyro_radps.x);same(a.imu.gyro_radps.y,b.imu.gyro_radps.y);same(a.imu.gyro_radps.z,b.imu.gyro_radps.z);
}
static void history(NativeAcquisitionNoiseProbe::Regime regime,uint64_t seed){
    auto model=probabilistic_control::qualifiedSyntheticModel();model.gravity=9.81;
    auto source=std::make_shared<po::PhysicsIntervalInputSource>(model,7,true);
    need(source->beginEpoch(1),"equivalence source epoch");
    auto noisy=std::make_shared<NativeAcquisitionNoiseProbe>(source,regime,seed);
    auto settings=source->settings();settings.collect_interval_endpoints=false;
    std::atomic<uint64_t> now{1000000};po::Observer observer(settings,noisy,[&]{return now.load();});
    wo::Snapshot completed,previous;
    NativeIntervalControlProbe probe(source,[&]{return previous;},true,7,false,true,5000,true);
    PhysicsSimEstimator base;native_completed_state::SimulationAid consumer({true});
    control_config::FusionConfig fusion;probe.configure(fusion);base.configure(fusion);probe.reset();base.reset();
    const auto before=applied;
    for(uint64_t k=0;k<240;++k){
        now=1005000+k*5000;const double t=.005*k;
        po::NativeImuAcquisition a;a.native_sequence=k+1;a.clock_domain=7;a.start_us=now-5000;a.end_us=a.delivered_us=now;
        a.valid=true;a.source=ImuSourceKind::PhysicsSimulation;a.op=ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom;
        // Actual interval-mean acceleration, matching the declared native
        // acquisition operator; not an endpoint acceleration approximation.
        a.specific_force={.04*(std::sin(2*t)-std::sin(2*(t-.005)))/.005,0,9.81};a.world_gravity={0,0,-9.81};
        namespace acq=physics_sim::acquisition;acq::Reply r;r.session=7;r.step=uint32_t(k+1);r.status=acq::Status::Ok;
        r.boot[0]=1;r.generation=1;r.endpoint_us=k*5000;
        if(k%20==0){r.range=acq::Validity::Valid;r.distance_m=.155;}
        if(k&&k%4==0){r.flow=acq::Validity::Valid;r.flow_start_us=r.endpoint_us-20000;r.flow_end_us=r.endpoint_us;
            r.substeps=12;r.min_depth_m=r.max_depth_m=.18;
            r.image_motion_rad[0]=.02*(std::cos(2*(t-.02))-std::cos(2*t))/.18;}
        need(source->publishNativeAcquisition(a,r),"equivalence acquisition rejected");
        RobotState raw;raw.timestamp_us={now};raw.sample_id=k+1;
        raw.valid=raw.has_valid_flag=raw.has_body_twist_state=raw.bus_ok=raw.has_power_state=true;
        raw.estimation_evidence.simulated=true;raw.voltage=12;
        raw.body_twist_state.body_trans_m={.02*(1-std::cos(2*t)),.01*std::sin(t),.16};
        raw.body_twist_state.body_trans_mps={.04*std::sin(2*t),.01*std::cos(t),.003};
        raw.body_twist_state.twist_pos_rad={.01*std::sin(t),.02*std::cos(t),.03*std::sin(t)};
        raw.has_imu=raw.imu.valid=true;raw.imu.source=ImuSourceKind::PhysicsSimulation;
        raw.imu.gyro_radps={.01*std::cos(t),-.02*std::sin(t),.03*std::cos(t)};
        for(unsigned leg=0;leg<kNumLegs;++leg){
            raw.foot_contacts[leg]=(k/20+leg)%3!=0;
            auto& quality=raw.joint_state_quality[leg];quality.position_valid=quality.velocity_valid=true;quality.source=JointStateSource::Simulated;
            for(unsigned joint=0;joint<kJointsPerLeg;++joint){raw.leg_states[leg].joint_state[joint].pos_rad.value=.03*std::sin(t+leg+joint);
                raw.leg_states[leg].joint_state[joint].vel_radps.value=.03*std::cos(t+leg+joint);}
        }
        // Both adapters receive the SAME actually computed previous posterior.
        // No new result is retimestamped to impersonate an older endpoint.
        auto expected=probe.update(raw),actual=base.update(raw);
        consumer.apply(raw,actual,previous,source->stats(),7,{now});compare(expected,actual);
        if(k==239&&applied-before<=120)std::cerr<<"equivalence history applied="<<(applied-before)
            <<" probe="<<expected.probabilistic_control.reason<<" consumer="<<actual.probabilistic_control.reason
            <<" posterior="<<wo::name(previous.health)<<" h/v/t="<<previous.height_available<<previous.velocity_available<<previous.tilt_available<<'\n';
        const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(3);
        do{
            observer.step(true);completed=observer.snapshot(now);
            if(completed.query_us==now)break;
            need(std::chrono::steady_clock::now()<deadline,"equivalence worker synchronization timeout");
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }while(true);
        previous=completed;
    }
    need(applied-before>120,"equivalence history never exercised enough applied outputs");
    need(!noisy->supportsSimulationControl()&&!source->supportsSimulationControl(),"audit granted source admission");++histories;
}
int main(){try{
    need(NATIVE_INTERVAL_PROBE_PINNED,"changed reference-probe evidence");
    for(auto regime:{NativeAcquisitionNoiseProbe::Regime::Nominal,NativeAcquisitionNoiseProbe::Regime::TwiceVarianceRange,
                     NativeAcquisitionNoiseProbe::Regime::PersistentShared,NativeAcquisitionNoiseProbe::Regime::Combined})
        for(uint64_t seed:{1,73})history(regime,seed);
    std::cout<<"{\"kind\":\"native_adapter_equivalence_not_qualification\",\"histories\":"<<histories
        <<",\"applied_outputs\":"<<applied<<",\"mapped_value_comparisons\":"<<comparisons<<",\"max_absolute_error\":"<<max_error
        <<",\"host_scheduler_qualified\":false,\"physical_admission\":false}\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
