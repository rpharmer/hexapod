#include "observation/physics_interval_source.hpp"
#include "physics_sim_bridge.hpp"
#include "simulation_runtime_clock.hpp"
#include "physics_sim_test_utils.hpp"
#include "robot_runtime.hpp"
#include "physics_sim_estimator.hpp"
#include "probabilistic_control_settings.hpp"
#include "support/native_acquisition_noise_probe.hpp"
#include "support/native_acquisition_recording.hpp"
#include "support/native_interval_control_probe.hpp"
#include "runtime_freshness_gate.hpp"
#include "telemetry_json.hpp"
#include "locomotion_command.hpp"
#include "motion_intent_utils.hpp"
#include "native_motion_tracking_screen.hpp"
#include "native_foot_tracking_screen.hpp"
#include <nlohmann/json.hpp>
#include <chrono>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>
#include <csignal>
#include <map>
#include <fstream>
#include <deque>
#include <charconv>
#include <sys/wait.h>
#include <unistd.h>

namespace o=probabilistic_observer;
namespace w=probabilistic_observation;
static unsigned checks{};
static void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
template<class F>static void until(F f){const auto stop=std::chrono::steady_clock::now()+std::chrono::seconds(3);
    while(!f()){if(std::chrono::steady_clock::now()>stop)throw std::runtime_error("native source worker timeout");
        std::this_thread::sleep_for(std::chrono::microseconds(100));}}
static o::Model model(){o::Model m;m.gravity=9.81;return m;}
static o::NativeImuAcquisition acquisition(uint64_t k=0){
    o::NativeImuAcquisition a;a.native_sequence=k+17;a.clock_domain=7;
    a.start_us=1000000+k*5000;a.end_us=a.delivered_us=a.start_us+5000;a.valid=true;
    a.source=ImuSourceKind::PhysicsSimulation;a.op=ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom;
    a.rpy={.01,-.02,1.2};a.specific_force={0,0,9.81};a.world_gravity={0,0,-9.81};return a;
}
static void unit(){
    o::PhysicsIntervalInputSource source(model(),7);check(!source.supportsSimulationControl(),"native tap grants control");
    check(source.beginEpoch(1)&&source.publishNativeImu(acquisition()),"native seed failed");
    auto reset=source.tryTake(1005000),seed=source.tryTake(1005000);
    check(reset&&reset->type==o::Message::Type::Reset&&reset->start_us==1005000&&reset->clock_domain==7,"native reset time/domain");
    check(seed&&seed->event.sequence==1&&seed->event.start_us==1005000&&seed->event.end_us==1005000&&
          seed->event.values[0]==.01&&seed->event.values[1]==-.02&&seed->event.values[2]==0,"seed/gauge convention");
    check(source.publishNativeImu(acquisition())&&!source.tryTake(1005000)&&source.stats().duplicates==1,"duplicate renewed evidence");
    check(source.publishNativeImu(acquisition(1)),"native next interval");auto next=source.tryTake(1010000);
    check(next&&next->event.start_us==1005000&&next->event.end_us==1010000&&next->event.sequence==2,"native interval timestamps changed");
    for(unsigned variant=0;variant<10;++variant){o::PhysicsIntervalInputSource bad(model(),7);check(bad.beginEpoch(1),"guard epoch");auto a=acquisition();
        if(variant==0)a.source=ImuSourceKind::PhysicalUnqualified;
        if(variant==1)a.op=ImuAccelerationOperator::PhysicsMeanWithEndpointLeverApproximation;
        if(variant==2)a.clock_domain=8;
        if(variant==3)a.start_us+=1;
        if(variant==4)a.delivered_us=a.end_us+20001;
        if(variant==5)a.world_gravity[2]=-9.80665;
        if(variant==6)a.specific_force[0]=std::numeric_limits<double>::quiet_NaN();
        if(variant==7)a.valid=false;
        if(variant==8)a.native_sequence=0;
        if(variant==9)a.delivered_us=a.end_us-1;
        check(!bad.publishNativeImu(a),"bad source/operator/domain/time/model accepted");
        auto lost=bad.tryTake(a.end_us);check(lost&&lost->type==o::Message::Type::SourceLost&&!bad.tryTake(a.end_us),"loss not latched/reported");
        check(!bad.publishNativeImu(acquisition()),"loss auto-recovered");check(bad.beginEpoch(2)&&bad.publishNativeImu(acquisition()),"explicit epoch recovery failed");}
    o::PhysicsIntervalInputSource gap(model(),7);check(gap.beginEpoch(1)&&gap.publishNativeImu(acquisition()),"gap seed");
    check(!gap.publishNativeImu(acquisition(2)),"gap silently filled");
    o::PhysicsIntervalInputSource mutated(model(),7);check(mutated.beginEpoch(1)&&mutated.publishNativeImu(acquisition()),"identity seed");
    auto altered=acquisition();altered.rpy[0]+=.1;check(!mutated.publishNativeImu(altered),"mutated native identity accepted");
    o::PhysicsIntervalInputSource full(model(),7);check(full.beginEpoch(1),"pressure epoch");
    for(uint64_t k=0;k<63;++k)check(full.publishNativeImu(acquisition(k)),"source capacity too small");
    check(!full.publishNativeImu(acquisition(63)),"source overflow did not fence");
    auto loss=full.tryTake(2000000);check(loss&&loss->type==o::Message::Type::SourceLost,"overflow silently dropped input");
    check(!source.beginEpoch(1)&&!source.publishNativeImu(acquisition(2)),"reused epoch accepted");
    o::PhysicsIntervalInputSource timed(model(),7);auto late=acquisition();late.delivered_us+=20000;
    check(timed.beginEpoch(1)&&timed.publishNativeImu(late)&&!timed.tryTake(late.end_us-1),"future reset escaped");
    auto ready_reset=timed.tryTake(late.end_us);
    check(ready_reset&&ready_reset->type==o::Message::Type::Reset&&!timed.tryTake(late.end_us),"future native packet escaped");
    auto delivered=timed.tryTake(late.delivered_us);check(delivered&&delivered->type==o::Message::Type::Event,"bound-edge delivery lost");
}
static physics_sim::acquisition::Reply sensors(uint64_t k=0){
    namespace a=physics_sim::acquisition;a::Reply r;r.session=7;r.step=uint32_t(k+17);
    r.status=a::Status::Ok;r.boot[0]=19;r.generation=2;r.endpoint_us=k*5000;
    if(k%20==0){r.range=a::Validity::Valid;r.distance_m=.155;}
    if(k&&k%4==0){r.flow=a::Validity::Valid;r.flow_end_us=r.endpoint_us;r.flow_start_us=r.endpoint_us-20000;
        r.substeps=12;r.min_depth_m=r.max_depth_m=.18;r.image_motion_rad={.0004,-.0002};}
    return r;
}
static void sensor_source(){
    namespace a=physics_sim::acquisition;
    o::PhysicsIntervalInputSource source(model(),7,true);check(source.beginEpoch(1),"full source epoch");
    for(uint64_t k=0;k<=20;++k){
        check(source.publishNativeAcquisition(acquisition(k),sensors(k)),"full source bundle");
        unsigned imu=0,range=0,flow=0;
        while(auto message=source.tryTake(acquisition(k).delivered_us)){
            if(message->type!=o::Message::Type::Event)continue;
            const auto& e=message->event;check(e.end_us==acquisition(k).end_us,"sensor time relabelled");
            if(e.kind==o::Kind::Imu)++imu;
            if(e.kind==o::Kind::Range){++range;check(e.values[0]==.155&&e.sequence==k/20+1,"native range changed");}
            if(e.kind==o::Kind::Flow){++flow;check(e.start_us+20000==e.end_us&&e.sequence==k/4&&e.values[0]==.0004,"native exposure changed");}
        }
        check(imu==1&&range==unsigned(k%20==0)&&flow==unsigned(k&&k%4==0),"bundle cadence");
    }
    check(source.stats().ranges==2&&source.stats().exposures==5&&!source.supportsSimulationControl(),"sensor stats/authority");
    check(source.publishNativeAcquisition(acquisition(20),sensors(20))&&source.stats().duplicates==1,"bundle duplicate renewed");
    for(unsigned variant=0;variant<8;++variant){
        o::PhysicsIntervalInputSource bad(model(),7,true);check(bad.beginEpoch(1)&&
            bad.publishNativeAcquisition(acquisition(),sensors()),"sensor guard seed");
        auto r=sensors(1);
        if(variant==0)r.generation++;
        if(variant==1)r.boot[0]++;
        if(variant==2)r.step++;
        if(variant==3)r.endpoint_us+=5000;
        if(variant==4)r.status=a::Status::StaleStep;
        if(variant==5)r.session++;
        if(variant==6)r.range=a::Validity::NoEcho;
        if(variant==7)r.image_motion_rad[0]=NAN;
        check(!bad.publishNativeAcquisition(acquisition(1),r),"stale/mutated acquisition admitted");
    }
    o::PhysicsIntervalInputSource missing(model(),7,true);check(missing.beginEpoch(1)&&
        !missing.publishNativeImu(acquisition()),"full source silently downgraded to IMU only");
    o::PhysicsIntervalInputSource identity(model(),7,true);check(identity.beginEpoch(1)&&
        identity.publishNativeAcquisition(acquisition(),sensors()),"bundle identity seed");
    auto changed=sensors();changed.distance_m+=.001;
    check(!identity.publishNativeAcquisition(acquisition(),changed),"mutated sensor duplicate accepted");
}
static void noise_probe(){
    using Noise=NativeAcquisitionNoiseProbe;
    o::Message message;message.epoch=11;message.event.sequence=7;message.event.start_us=1010000;
    message.event.end_us=message.event.delivered_us=1015000;message.event.values[2]=.03;
    const auto a=Noise::perturb(message,Noise::Regime::Nominal,1),b=Noise::perturb(message,Noise::Regime::Nominal,1);
    check(a.event.values==b.event.values&&a.event.start_us==message.event.start_us&&a.event.end_us==message.event.end_us&&
        a.event.delivered_us==message.event.delivered_us&&a.event.sequence==message.event.sequence,"noise redraw/identity mutation");
    auto another=message;another.event.sequence++;
    check(Noise::perturb(another,Noise::Regime::Nominal,1).event.values!=a.event.values,"independent packet white noise reused");
    another=message;another.epoch++;
    check(Noise::perturb(another,Noise::Regime::Nominal,1).event.values!=a.event.values,"new epoch reused calibration draw");
    message.event.kind=o::Kind::Flow;
    check(Noise::perturb(message,Noise::Regime::Nominal,1).event.values==
        Noise::perturb(message,Noise::Regime::TwiceVarianceRange,1).event.values,"range noise changed flow draws");
    // Loading-matrix oracle, not a Monte Carlo covariance estimate. The three
    // KNOWN test noise laws fit the declared measurement covariance; this says
    // nothing about native integration discrepancy or nonlinear coverage.
    const auto assumed=probabilistic_control::qualifiedSyntheticModel();
    for(auto regime:{Noise::Regime::Nominal,Noise::Regime::TwiceVarianceRange,Noise::Regime::PersistentShared}){
        const double scale=regime==Noise::Regime::PersistentShared?1.7:1.;
        for(size_t i=0;i<9;++i){
            check(assumed.persistent_sd[i]+1e-15>=scale*Noise::persistent_sd[i],"test persistent noise exceeds model");
            for(size_t j=0;j<9;++j){
                const double generated=scale*scale*Noise::shared[i]*Noise::shared[j]+(i==j?Noise::independent[i]*Noise::independent[j]:0);
                const double remainder=(1.7*1.7-scale*scale)*Noise::shared[i]*Noise::shared[j];
                check(std::abs(assumed.white[i][j]-generated-remainder)<1e-18,"joint packet covariance loading mismatch");
            }
        }
        check(assumed.range_sd+1e-15>=.005*std::sqrt(regime==Noise::Regime::TwiceVarianceRange?2.:1.)&&
            assumed.range_bias_sd+1e-15>=.001*scale&&assumed.flow_sd==.000015,"range/flow noise model mismatch");
    }
}
static void completed_control_probe_unit(){
    auto m=probabilistic_control::qualifiedSyntheticModel();m.gravity=9.81;
    auto source=std::make_shared<o::PhysicsIntervalInputSource>(m,7,true);
    check(source->beginEpoch(1)&&source->publishNativeAcquisition(acquisition(),sensors()),"control probe native seed");
    RobotState raw;raw.timestamp_us={2000000};raw.sample_id=1;
    raw.valid=raw.has_valid_flag=raw.bus_ok=raw.has_body_twist_state=true;
    raw.estimation_evidence.simulated=true;raw.body_twist_state.body_trans_m.z=.16;raw.foot_contacts.fill(true);
    raw.has_imu=raw.imu.valid=true;raw.imu.source=ImuSourceKind::PhysicsSimulation;raw.imu.accel_mps2={0,0,9.81};
    w::Snapshot value;
    const auto set=[&]{value={};value.health=w::Health::Ready;value.epoch=1;value.clock_domain=7;
        value.estimate_us=value.query_us=value.imu_us=value.flow_us=value.range_us=raw.timestamp_us.value-20000;
        value.completed_us=value.sampled_us=value.data_ready_us=raw.timestamp_us.value;
        value.max_assimilated_end_us=value.query_us;value.collection_allowance_us=20000;
        value.completed_interval=value.completed_at_query=value.height_available=value.velocity_available=value.tilt_available=value.tilt99_enabled=true;
        value.mean={.14,.08,-.03};value.covariance={1e-6,0,0,0,1e-5,0,0,0,1e-5};
        value.tilt_rp={.02,-.03};value.tilt_covariance={1e-6,0,0,1e-6};};
    set();NativeIntervalControlProbe off(source,[&]{return value;});
    check(!off.update(raw).probabilistic_control.enabled,"completed control probe not default off");
    NativeIntervalControlProbe probe(source,[&]{return value;},true);
    for(unsigned k=0;k<4;++k)check(!probe.update(raw).probabilistic_control.applied,"duplicate endpoint armed delayed feedback");
    RobotState selected;
    for(unsigned k=0;k<3;++k){raw.timestamp_us.value+=5000;raw.sample_id++;set();selected=probe.update(raw);}
    check(selected.valid&&selected.probabilistic_control.applied&&selected.probabilistic_control.completed_delayed_state,"delayed feedback did not arm");
    check(selected.probabilistic_control.estimate_us+20000==selected.timestamp_us.value&&
        selected.probabilistic_control.expires_at_us==value.estimate_us+50000,"delayed estimate timestamp/expiry relabelled");
    check(selected.body_twist_state.body_trans_m.z==.14&&selected.body_twist_state.twist_pos_rad.x==.02,"selected completed means not mapped");
    check(selected.imu.gyro_radps.x==raw.imu.gyro_radps.x&&selected.imu.gyro_radps.y==raw.imu.gyro_radps.y&&
        selected.imu.gyro_radps.z==raw.imu.gyro_radps.z&&selected.foot_contacts==raw.foot_contacts&&
        selected.probabilistic_control.safety_height_m==.16,"raw safety fields overwritten");
    for(unsigned variant=0;variant<5;++variant){set();
        if(variant==0)value.clock_domain++;
        if(variant==1)value.completed_interval=false;
        if(variant==2)value.height_available=false;
        if(variant==3)value.covariance[0]=-1;
        if(variant==4)value.imu_us-=50001;
        const auto rejected=probe.update(raw);check(!rejected.valid&&!rejected.probabilistic_control.applied,"invalid completed feedback accepted");
    }
    NativeIntervalControlProbe tilt_only(source,[&]{return value;},true,4);
    for(unsigned k=0;k<3;++k){raw.timestamp_us.value+=5000;raw.sample_id++;set();value.height_available=value.velocity_available=false;
        selected=tilt_only.update(raw);}
    check(selected.valid&&selected.probabilistic_control.applied&&!selected.probabilistic_control.height&&
        !selected.probabilistic_control.velocity&&selected.probabilistic_control.tilt,"preselected tilt depends on unavailable height/velocity");
    check(std::abs(selected.body_twist_state.body_trans_m.z-.16)<1e-9,"tilt-only changed height");
    MotionIntent intent;intent.requested_mode=RobotMode::WALK;intent.twist.body_trans_m.z=.14;
    intent.timestamp_us=selected.timestamp_us;intent.sample_id=1;
    FreshnessPolicy policy;RuntimeFreshnessGate gate(policy);
    const auto expiry=selected.probabilistic_control.expires_at_us+1;
    selected.timestamp_us={expiry};intent.timestamp_us=selected.timestamp_us;
    check(!gate.evaluate(RuntimeFreshnessGate::EvaluationMode::SafetyLenient,{expiry},selected,intent).estimator.valid,
        "renewing bus timestamp renewed completed-state evidence");
    const auto clean=raw;
    for(unsigned variant=0;variant<4;++variant){
        raw=clean;raw.has_power_state=true;raw.voltage=12;raw.foot_contacts.fill(variant==0);
        if(variant==0)raw.body_twist_state.twist_pos_rad.x=.6;
        if(variant==1)raw.body_twist_state.body_trans_m.z=.03;
        if(variant==2){raw.body_twist_state.body_trans_mps.x=.20;raw.imu.gyro_radps.x=1;raw.foot_contacts.fill(false);}
        NativeIntervalControlProbe safety_probe(source,[&]{return value;},true);
        for(unsigned k=0;k<3;++k){raw.timestamp_us.value+=5000;raw.sample_id++;set();selected=safety_probe.update(raw);}
        check(selected.probabilistic_control.applied,"native safety test did not exercise selected means");
        if(variant==3)raw.voltage=0;
        control_config::SafetyConfig settings;settings.max_tilt_rad=AngleRad{.25};settings.rapid_body_rate_radps=.45;
        settings.body_height_collapse_min_safe_m=.06;SafetySupervisor supervisor(settings);intent.timestamp_us=raw.timestamp_us;
        const auto fault=supervisor.evaluate(raw,selected,intent,{},raw.timestamp_us);
        const auto expected=variant==1?FaultCode::BODY_COLLAPSE:variant==3?FaultCode::MOTOR_FAULT:FaultCode::TIP_OVER;
        if(fault.active_fault!=expected)std::cerr<<"native safety variant="<<variant<<" actual="<<int(fault.active_fault)<<" expected="<<int(expected)<<'\n';
        check(fault.active_fault==expected,"completed feedback masked raw safety");
    }
    telemetry::ControlStepTelemetry packet;packet.estimated_state=selected;packet.timestamp_us=selected.timestamp_us;
    const auto json=nlohmann::json::parse(telemetry_json::serializeControlStepPacket(packet));
    const auto diag=json.at("probabilistic_control_experiment");
    check(diag.at("policy")=="native_completed_delayed_state_probe_v1"&&diag.at("completed_delayed_state")==true&&
        diag.at("physical_control_authority")==false&&diag.at("software_qualified")==false,"native telemetry reused point certificate or promoted authority");
    auto atomic_source=std::make_shared<o::PhysicsIntervalInputSource>(m,7,true);
    check(atomic_source->beginEpoch(1)&&atomic_source->publishNativeAcquisition(acquisition(),sensors()),"atomic probe seed");
    NativeIntervalControlProbe atomic(atomic_source,[&]{return value;},true,7,true);
    for(uint64_t k=1;k<=3;++k){
        check(atomic_source->publishNativeAcquisition(acquisition(k),sensors(k)),"atomic source complete bundle");
        raw=clean;raw.timestamp_us={acquisition(k).end_us};raw.sample_id=k;set();
        value.query_us=value.estimate_us=value.imu_us=value.range_us=value.flow_us=raw.timestamp_us.value;
        value.collection_allowance_us=value.data_ready_us=value.max_assimilated_end_us=0;
        selected=atomic.update(raw);
    }
    check(selected.valid&&selected.probabilistic_control.applied&&!selected.probabilistic_control.completed_delayed_state&&
        selected.probabilistic_control.estimate_us==raw.timestamp_us.value,"atomic bundle state misdated as delayed/predicted");
    raw.timestamp_us.value++;value.query_us=value.estimate_us=value.imu_us=value.range_us=value.flow_us=raw.timestamp_us.value;
    value.completed_us=value.sampled_us=raw.timestamp_us.value;
    check(!atomic.update(raw).probabilistic_control.applied,"current feedback accepted missing native complete watermark");
    NativeIntervalControlProbe variable(atomic_source,[&]{return value;},true,7,false,true);
    for(uint64_t k=4;k<=6;++k){
        check(atomic_source->publishNativeAcquisition(acquisition(k),sensors(k)),"variable-lag source bundle");
        const auto at=acquisition(k).end_us;raw=clean;raw.timestamp_us={at+5000};raw.sample_id=k;
        set();value.query_us=value.estimate_us=value.imu_us=value.range_us=value.flow_us=at;
        value.completed_us=at;value.collection_allowance_us=value.data_ready_us=value.max_assimilated_end_us=0;
        selected=variable.update(raw);
    }
    check(selected.probabilistic_control.applied&&selected.probabilistic_control.completed_delayed_state&&
          selected.probabilistic_control.estimate_us+5000==selected.timestamp_us.value&&
          selected.probabilistic_control.expires_at_us==selected.probabilistic_control.estimate_us+10000,
          "variable lag relabelled or renewed the older completed state");
    const auto variable_expiry=selected.probabilistic_control.expires_at_us;
    selected.timestamp_us.value=variable_expiry+1;intent.timestamp_us=selected.timestamp_us;
    check(!gate.evaluate(RuntimeFreshnessGate::EvaluationMode::SafetyLenient,{variable_expiry+1},selected,intent).estimator.valid,
          "bus timestamp renewal bypassed tighter variable-lag expiry");
    raw.timestamp_us.value=value.estimate_us+10001;raw.sample_id++;
    const auto expired_variable=variable.update(raw);
    check(!expired_variable.valid&&std::string(expired_variable.probabilistic_control.reason)=="native_completed_lag_budget",
          "variable lag exceeded its unchanged-state 10 ms budget");
    NativeIntervalControlProbe bounded_variable(atomic_source,[&]{return value;},true,7,false,true,5000);
    for(uint64_t k=7;k<=9;++k){
        check(atomic_source->publishNativeAcquisition(acquisition(k),sensors(k)),"bounded variable-lag bundle");
        const auto at=acquisition(k).end_us;raw=clean;raw.timestamp_us={at+5000};raw.sample_id=k;
        set();value.query_us=value.estimate_us=value.imu_us=value.range_us=value.flow_us=at;
        value.completed_us=at;value.collection_allowance_us=value.data_ready_us=value.max_assimilated_end_us=0;
        selected=bounded_variable.update(raw);
    }
    check(selected.probabilistic_control.applied&&selected.probabilistic_control.expires_at_us==raw.timestamp_us.value,
          "one-bus-tick consumer did not enforce its tighter original-state expiry");
    raw.timestamp_us.value++;raw.sample_id++;
    check(std::string(bounded_variable.update(raw).probabilistic_control.reason)=="native_completed_lag_budget",
          "one-bus-tick consumer accepted an expired snapshot");
    NativeIntervalControlProbe conflicting(atomic_source,[&]{return value;},true,7,true,true);
    check(std::string(conflicting.update(raw).probabilistic_control.reason)=="conflicting_time_policies",
          "conflicting completion time policies were accepted");
    NativeIntervalControlProbe coherent(atomic_source,[&]{return value;},true,7,false,true,5000,true);
    PhysicsSimEstimator coherent_reference;RobotState completed_base;
    for(uint64_t k=10;k<=13;++k){
        check(atomic_source->publishNativeAcquisition(acquisition(k),sensors(k)),"coherent source bundle");
        const auto at=acquisition(k).end_us;raw=clean;raw.timestamp_us={at+5000};raw.sample_id=k;
        raw.leg_states[0].joint_state[0].pos_rad=AngleRad{double(k)*.001};
        raw.body_twist_state.twist_pos_rad.z=double(k)*.01;
        raw.imu.gyro_radps.x=double(k)*.02;
        raw.foot_contacts.fill(false);
        const auto reference_now=coherent_reference.update(raw);
        if(k==12)completed_base=reference_now;
        set();value.query_us=value.estimate_us=value.imu_us=value.range_us=value.flow_us=at;
        value.completed_us=at;value.collection_allowance_us=value.data_ready_us=value.max_assimilated_end_us=0;
        selected=coherent.update(raw);
        if(k==10)check(!selected.valid&&std::string(selected.probabilistic_control.reason)=="missing_completed_base_state",
                       "coherent adapter invented a historical kinematic state");
    }
    if(!(selected.valid&&selected.probabilistic_control.applied&&selected.timestamp_us.value==value.estimate_us&&
          selected.sample_id==12&&std::abs(selected.leg_states[0].joint_state[0].pos_rad.value-.012)<1e-9&&
          selected.body_twist_state.twist_pos_rad.z==completed_base.body_twist_state.twist_pos_rad.z))
        std::cerr<<"coherent unit valid="<<selected.valid<<" applied="<<selected.probabilistic_control.applied
                 <<" ts="<<selected.timestamp_us.value<<" q="<<value.estimate_us<<" sample="<<selected.sample_id
                 <<" joint="<<selected.leg_states[0].joint_state[0].pos_rad.value<<" yaw="<<selected.body_twist_state.twist_pos_rad.z
                 <<" reason="<<selected.probabilistic_control.reason<<'\n';
    check(selected.valid&&selected.probabilistic_control.applied&&selected.timestamp_us.value==value.estimate_us&&
          selected.sample_id==12&&std::abs(selected.leg_states[0].joint_state[0].pos_rad.value-.012)<1e-9&&
          selected.body_twist_state.twist_pos_rad.z==completed_base.body_twist_state.twist_pos_rad.z,
          "coherent completed-state adapter mixed current joints/heading with old height");
    check(selected.imu.gyro_radps.x==raw.imu.gyro_radps.x&&
          selected.probabilistic_control.mapped_at_us==raw.timestamp_us.value&&
          selected.probabilistic_control.expires_at_us==raw.timestamp_us.value,
          "coherent kinematics delayed raw gyro safety or renewed original expiry");
    check(selected.body_twist_state.body_trans_m.z==value.mean[0]&&
          selected.probabilistic_control.estimate_us==selected.timestamp_us.value,
          "coherent adapter retagged the completed mean");
    check(atomic_source->publishNativeAcquisition(acquisition(14),sensors(14)),"coherent safety bundle");
    raw.timestamp_us={acquisition(14).end_us+5000};raw.sample_id=14;
    raw.imu.gyro_radps.x=1;raw.body_twist_state.body_trans_mps.x=.20;raw.has_power_state=true;raw.voltage=12;
    set();value.query_us=value.estimate_us=value.imu_us=value.range_us=value.flow_us=acquisition(14).end_us;
    value.completed_us=value.estimate_us;value.collection_allowance_us=value.data_ready_us=value.max_assimilated_end_us=0;
    selected=coherent.update(raw);
    control_config::SafetyConfig coherent_safety;coherent_safety.max_tilt_rad=AngleRad{.25};coherent_safety.rapid_body_rate_radps=.45;
    SafetySupervisor coherent_supervisor(coherent_safety);intent.timestamp_us=raw.timestamp_us;
    const auto current_gyro_fault=coherent_supervisor.evaluate(raw,selected,intent,{true,true},raw.timestamp_us);
    check(selected.probabilistic_control.applied&&current_gyro_fault.active_fault==FaultCode::TIP_OVER,
          "coherent kinematic delay masked current raw gyro safety");
    coherent.reset();
    check(!coherent.update(raw).valid,"coherent reset reused an old base-history entry");
    set();source->sourceLost();check(!probe.update(raw).probabilistic_control.applied,"source loss retained feedback");
}
class NativeTestClock final:public ISimulationRuntimeClock {
public:std::atomic<uint64_t> value{1000000};TimePointUs now()const noexcept override{return {value.load()};}
};
static void observer(){
    auto clock=std::make_shared<NativeTestClock>();auto source=std::make_shared<o::PhysicsIntervalInputSource>(model(),7);
    check(source->beginEpoch(1),"observer source epoch");o::Observer observer(source->settings(),source,[&]{return clock->value.load();});
    bool tilt=false;
    for(uint64_t k=0;k<85;++k){auto a=acquisition(k);clock->value=a.delivered_us;
        check(source->publishNativeImu(a),"observer source publish");
        if(k<4){observer.step(true);continue;}
        w::Snapshot out;const auto q=a.end_us-20000;
        until([&]{observer.step(true);out=observer.snapshot(clock->value);return out.query_us==q;});
        check(out.completed_at_query&&out.estimate_us==q&&out.max_assimilated_end_us==q,"native observer endpoint mismatch");
        check(!out.height_available&&!out.velocity_available,"missing range/flow became height/velocity evidence");tilt=tilt||out.tilt_available;
    }
    check(tilt,"native IMU never provided tilt observation");
    source->sourceLost();observer.step(true);check(observer.snapshot(clock->value).health==w::Health::RestartRequired,"source loss retained sample");
    PhysicsSimBridge bridge("127.0.0.1",1,5000,24);
    check(!bridge.setIntervalObservationSource(source),"tap accepted receipt clock");
    bridge.setSimulationAcquisitionClock(clock);check(bridge.setIntervalObservationSource(source),"tap rejected registered acquisition clock");
    PhysicsSimBridge wrong_period("127.0.0.1",1,2000,24);wrong_period.setSimulationAcquisitionClock(clock);
    check(!wrong_period.setIntervalObservationSource(source),"unsupported cadence accepted");
    auto changed=std::make_shared<o::PhysicsIntervalInputSource>(model(),7);
    check(changed->beginEpoch(1)&&changed->publishNativeImu(acquisition()),"clock-change seed");
    {PhysicsSimBridge tap("127.0.0.1",1,5000,24);tap.setSimulationAcquisitionClock(clock);
        check(tap.setIntervalObservationSource(changed),"clock-change attach");
        tap.setSimulationAcquisitionClock(std::make_shared<NativeTestClock>());
        auto loss=changed->tryTake(2000000);check(loss&&loss->type==o::Message::Type::SourceLost,"clock replacement kept source alive");}
}
class Child {
public:
    Child(const char* executable,int port){pid=::fork();check(pid>=0,"fork physics simulator");
        if(!pid){physics_sim_test_utils::quietChildProcessStdIo();const auto value=std::to_string(port);
            ::execl(executable,executable,"--serve","--serve-port",value.c_str(),nullptr);_exit(127);}
        std::this_thread::sleep_for(std::chrono::milliseconds(400));}
    ~Child(){if(pid>0){
        // The opt-in simulator trace is buffered and flushed after 60 ms idle.
        if(const char* trace=std::getenv("HEXAPOD_SERVE_STEP_TIMING");trace&&std::strcmp(trace,"1")==0)
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
        ::kill(pid,SIGTERM);::waitpid(pid,nullptr,0);
    }}
private:pid_t pid{-1};
};
static void smoke(const char* simulator,bool full=false){
    const auto port=28000+(::getpid()%3000);Child child(simulator,port);
    auto clock=std::make_shared<NativeTestClock>();auto source=std::make_shared<o::PhysicsIntervalInputSource>(model(),7,full);
    check(source->beginEpoch(1),"smoke source epoch");
    PhysicsSimBridge bridge("127.0.0.1",port,5000,physics_sim_test_utils::productionProximalSolverSettings());
    bridge.setSimulationAcquisitionClock(clock);check(bridge.setIntervalObservationSource(source)&&bridge.init(),"native plant initialization");
    o::Observer observer(source->settings(),source,[&]{return clock->value.load();});size_t ready=0,height=0,velocity=0;
    for(uint64_t k=0;k<120;++k){clock->value+=5000;RobotState raw;check(bridge.read(raw)&&raw.has_imu,"native plant read");
        if(k<4){observer.step(true);continue;}
        const auto q=clock->value.load()-20000;w::Snapshot out;
        until([&]{observer.step(raw.bus_ok);out=observer.snapshot(clock->value);return out.query_us==q;});
        check(out.completed_at_query&&out.estimate_us==q,"native plant endpoint lost");
        if(!full)check(!out.height_available&&!out.velocity_available,"native plant invented absent range/flow");
        ready+=out.tilt_available;height+=out.height_available;velocity+=out.velocity_available;
    }
    check(ready>20&&source->stats().published==120&&!source->stats().losses,"native plant no useful IMU observation");
    check(!source->supportsSimulationControl(),"native plant promoted control");
    if(full)check(height>20&&velocity>20&&source->stats().ranges==6&&source->stats().exposures==29,"native range/flow never useful");
    std::cout<<"native plant smoke: steps=120 tilt_observations="<<ready<<" height_observations="<<height
        <<" velocity_observations="<<velocity<<" ranges="<<source->stats().ranges<<" exposures="<<source->stats().exposures
        <<" control=false\n";
    if(full){
        physics_sim::StateCorrection correction{};check(bridge.sendStateCorrection(correction),"source generation correction send");
        clock->value+=5000;RobotState raw;check(bridge.read(raw)&&raw.bus_ok,"observation generation loss changed base bus");
        observer.step(true);check(observer.snapshot(clock->value).health==w::Health::RestartRequired&&
            source->stats().losses==1&&source->stats().published==120,"world correction did not fence native source");
        clock->value+=5000;check(bridge.read(raw)&&raw.bus_ok&&source->stats().published==120,"source auto-recovered across correction");
        std::cout<<"native generation fence: correction invalidates observation; base bus stays healthy\n";
    }
}
// Development accuracy, not coverage/admission. References are retained only
// in this test harness; neither native ingress nor Observer can read them.
static void motion_smoke(const char* simulator,const std::string& scenario,bool integrated=false,const std::string& regime="none",const std::string& capture="",bool active=false,unsigned components=7,bool atomic_current=false,unsigned enforce_behavior=0,uint64_t noise_seed=1,unsigned coverage_index=0,unsigned completed_lag_steps=0,bool coherent_base=false,bool runtime_completed=false,bool runtime_phased=false,unsigned dispatch_margin_us=0,bool result_wake=false,native_completed_state::Timing timing=native_completed_state::Timing::RealtimeExact){
    using native_completed_state::Timing;
    const bool lockstep=timing==Timing::Lockstep,pipelined=timing==Timing::Pipelined;
    const bool bundled=lockstep||pipelined;
    check(!runtime_completed||(integrated&&!active&&regime=="none"&&capture.empty()),"native runtime screen must use its own live-source policy");
    const bool controlled_native=active||runtime_completed;
    const bool transition_case=scenario=="transitions"||scenario=="transitions_yaw_reverse";
    const bool fast_strafe_entry=scenario=="fast_strafe_entry";
    const bool wave_reverse=scenario=="wave_reverse";
    // Match the first 21 s of 05_long_walk_feasible_health.toml.
    constexpr unsigned fast_strafe_begin=2400,fast_strafe_end=4200;
    constexpr double fast_strafe_request_mps=.10;
    const bool lateral_step=scenario=="strafe"||scenario=="strafe_reverse"||scenario=="strafe_slow"||scenario=="strafe_reverse_slow";
    check(transition_case||fast_strafe_entry||wave_reverse||lateral_step||scenario=="turn"||scenario=="turn_reverse"||scenario=="curve"||scenario=="wave","unknown motion screen");
    const char* velocity_screen_value=std::getenv("HEXAPOD_NATIVE_VELOCITY_ERROR_SCREEN");
    const bool velocity_screen_selected=velocity_screen_value&&std::string{velocity_screen_value}=="1";
    const char* exact_endpoint_value=std::getenv("HEXAPOD_EXACT_STANCE_END_SCREEN");
    const bool exact_endpoint_selected=exact_endpoint_value&&std::string{exact_endpoint_value}=="1";
    // Diagnostic scorer output only; never passed to the acquisition source/filter.
    std::ofstream trace;
    if(const char* path=std::getenv("HEXAPOD_NATIVE_MOTION_TRACE")){
        check(*path&&!std::filesystem::exists(path),"motion trace requires a new file");
        trace.open(path);check(trace.good(),"cannot open motion trace");
    }
    Child child(simulator,28000+(::getpid()%3000));
    auto clock=std::make_shared<NativeTestClock>();auto declared=model();
    std::shared_ptr<o::IInputSource> input;
    if(regime!="none"||!capture.empty()||runtime_completed){
        if(regime!="none")
        check(regime=="nominal"||regime=="twice_variance_range"||regime=="persistent_shared_errors"||regime=="combined","unknown noise probe regime");
        // Explicit native model, NOT the 9.80665 frozen analytic certificate.
        declared=probabilistic_control::qualifiedSyntheticModel();declared.gravity=9.81;
    }
    auto source=std::make_shared<o::PhysicsIntervalInputSource>(declared,7,true);input=source;
    std::shared_ptr<NativeAcquisitionRecording> recording;
    nlohmann::json reference_rows=nlohmann::json::array(),observation_rows=nlohmann::json::array();
    if(!capture.empty()){
        check(regime=="none"&&std::filesystem::create_directory(capture),"capture requires a new directory and no noise");
        recording=std::make_shared<NativeAcquisitionRecording>(input);input=recording;
    }
    if(regime!="none"){
        const auto type=regime=="nominal"?NativeAcquisitionNoiseProbe::Regime::Nominal:regime=="twice_variance_range"?
            NativeAcquisitionNoiseProbe::Regime::TwiceVarianceRange:regime=="combined"?NativeAcquisitionNoiseProbe::Regime::Combined:
            NativeAcquisitionNoiseProbe::Regime::PersistentShared;
        input=std::make_shared<NativeAcquisitionNoiseProbe>(source,type,noise_seed);
    }
    check(source->beginEpoch(1),"motion source epoch");
    auto config=physics_sim_test_utils::loadHarnessSettings().control_cfg;
    config.simulation_clock=clock;config.telemetry.enabled=false;config.fusion.emit_physics_sim_corrections=false;
    config.loop_timing.bus_loop_period=config.loop_timing.estimator_loop_period=
        config.loop_timing.control_loop_period=config.loop_timing.safety_loop_period=std::chrono::microseconds(5000);
    if(integrated){config.probabilistic_observation=source->settings();config.probabilistic_input=input;}
    if(runtime_completed){config.native_completed_control={.enabled=true,.phased_timing=runtime_phased,.timing=timing};config.probabilistic_observation.collect_interval_endpoints=false;}
    auto hardware=std::make_unique<PhysicsSimBridge>("127.0.0.1",28000+(::getpid()%3000),5000,
        physics_sim_test_utils::productionProximalSolverSettings());auto* bridge=hardware.get();
    bridge->setSimulationAcquisitionClock(clock);check(bridge->setIntervalObservationSource(source),"motion tap attach");
    w::Snapshot active_observation;
    std::unique_ptr<IEstimator> estimator;
    NativeIntervalControlProbe* active_estimator=nullptr;
    if(active){
        check(!integrated&&regime=="combined","active probe requires explicit combined native acquisition");
        auto probe=std::make_unique<NativeIntervalControlProbe>(source,[&]{return active_observation;},true,components,atomic_current,completed_lag_steps>0,completed_lag_steps*5000,coherent_base);
        active_estimator=probe.get();estimator=std::move(probe);
    }else estimator=std::make_unique<PhysicsSimEstimator>();
    RobotRuntime runtime(std::move(hardware),std::move(estimator),{},config);
    check(runtime.init(),"motion runtime initialization");
    std::unique_ptr<o::Observer> observer;
    auto observation_settings=source->settings();if(atomic_current||completed_lag_steps)observation_settings.collect_interval_endpoints=false;
    if(!integrated)observer=std::make_unique<o::Observer>(observation_settings,input,[&]{return clock->value.load();});
    struct Reference {double height{};std::array<double,2> velocity{},tilt{};};
    std::map<uint64_t,Reference> references;
    double initial_yaw=0,height_square=0,velocity_square=0;std::vector<double> he,ve,te,observer_wait_us,control_wall_us;
    nlohmann::json coverage_sample=nullptr;
    unsigned available=0,walk=0,bus_failures=0,faults=0;double peak_speed=0,peak_yaw=0;
    std::optional<Vec3> previous_position,previous_velocity;
    double first_moment_peak=0,first_moment_square=0;unsigned first_moment_count=0;
    uint64_t last_scored_query=0;
    unsigned applied_frames=0;double min_body_height=1e9,max_tilt=0,command_distance=0,progress=0;
    unsigned native_pi_frames=0,native_pi_saturated_frames=0;
    std::optional<Vec3> motion_start;
    std::optional<double> previous_yaw;
    Vec3 motion_end{};
    double yaw_progress=0,commanded_yaw=0,commanded_yaw_progress=0;
    double fast_strafe_collected_m=0;
    std::array<double,3> segment_requested{},segment_progress{};
    std::array<unsigned,3> segment_frames{};
    int first_fault=0;std::string aid_reason;double final_observation_speed=0;
    std::deque<std::pair<unsigned,telemetry::LocomotionDebugSnapshot>> emitted_history;
    std::deque<w::Snapshot> completed_history;
    bool runtime_armed=false;uint64_t runtime_peak_age_us=0;
    std::vector<double> phase_handoff_us,phase_dispatch_us;
    std::vector<double> step_exchange_us,sensor_exchange_us,result_ready_us,phase_consume_us;
    unsigned wake_misses=0;
    const char* step_trace=std::getenv("HEXAPOD_SERVE_STEP_TIMING");
    const bool correlate_steps=runtime_phased&&step_trace&&std::strcmp(step_trace,"1")==0;
    std::vector<uint64_t> phase_sequences;
    std::vector<PhysicsSimSolverTelemetry> phase_solver;
    if(correlate_steps)phase_sequences.reserve(2401);
    if(correlate_steps)phase_solver.reserve(2401);
    const auto wall_start=std::chrono::steady_clock::now();
    const auto logical_start=clock->value.load();
    const unsigned total_steps=fast_strafe_entry?fast_strafe_end:wave_reverse?4600:(recording||controlled_native||trace.is_open())?2401:800;
    const double fast_strafe_requested_m=.005*fast_strafe_request_mps*(fast_strafe_end-fast_strafe_begin);
    for(unsigned index=0;index<total_steps;++index){
        // Engineering driver pacing ONLY. The server performs one nonblocking
        // estimator call per tick; no harness polling for a completed result.
        // This is not wall-clock scheduler/latency qualification.
        const auto scheduled=wall_start+std::chrono::microseconds(5000*index);
        auto dispatch_finished=scheduled;
        if(runtime_phased){
            if(!lockstep)std::this_thread::sleep_until(scheduled);
            clock->value=logical_start+5000*(index+1);
            const auto dispatch_started=std::chrono::steady_clock::now();
            if(!runtime.nativePhasedDispatch(pipelined?std::optional{scheduled}:std::nullopt)){
                check(pipelined,"phased physics dispatch rejected");
                ++faults;aid_reason="pipelined_release_miss";break;
            }
            dispatch_finished=std::chrono::steady_clock::now();
            phase_dispatch_us.push_back(std::chrono::duration<double,std::micro>(
                dispatch_finished-dispatch_started).count());
            const auto exchange=bridge->nativeExchangeTiming();
            step_exchange_us.push_back(exchange.step_us);
            sensor_exchange_us.push_back(exchange.sensor_us);
        }else{
            if(runtime_completed)std::this_thread::sleep_for(std::chrono::milliseconds(5));
            clock->value+=5000;runtime.busStep();
        }
        const auto raw=runtime.rawSnapshot();
        if(!raw.bus_ok){++bus_failures;break;}
        if(correlate_steps){
            phase_sequences.push_back(raw.sample_id);
            phase_solver.push_back(bridge->latestSolverTelemetry().value_or(PhysicsSimSolverTelemetry{}));
        }
        const auto angle=raw.body_twist_state.twist_pos_rad.raw();if(!index)initial_yaw=angle.z;
        const auto rotation=Mat3::rotZ(angle.z)*Mat3::rotY(angle.y)*Mat3::rotX(angle.x);
        const auto world=rotation*raw.body_twist_state.body_trans_mps.raw();
        const auto position=raw.body_twist_state.body_trans_m.raw();
        if(previous_position&&previous_velocity){
            const auto discrepancy=position-*previous_position-(*previous_velocity+world)*.0025;
            const double error=vecNorm(discrepancy);first_moment_peak=std::max(first_moment_peak,error);
            first_moment_square+=error*error;++first_moment_count;
        }
        previous_position=position;previous_velocity=world;
        const double c=std::cos(initial_yaw),s=std::sin(initial_yaw);
        references.emplace(clock->value,Reference{raw.body_twist_state.body_trans_m.z,{c*world.x+s*world.y,-s*world.x+c*world.y},{angle.x,angle.y}});
        if(recording)reference_rows.push_back({{"query_us",clock->value.load()},{"height_m",position.z},
            {"position_xy_m",{c*position.x+s*position.y,-s*position.x+c*position.y}},{"vertical_velocity_mps",world.z},
            {"velocity_mps",{c*world.x+s*world.y,-s*world.x+c*world.y}},{"tilt_rp_rad",{angle.x,angle.y}},
            {"scoring_window",index>=400}});
        peak_speed=std::max(peak_speed,std::hypot(world.x,world.y));peak_yaw=std::max(peak_yaw,std::abs(raw.imu.gyro_radps.raw().z));
        w::Snapshot observation;
        const auto observer_started=std::chrono::steady_clock::now();
        if(!integrated&&index<4)observer->step(true);
        else if(!integrated){
            const auto query=clock->value.load()-((atomic_current||completed_lag_steps)?0:20000);
            until([&]{observer->step(true);observation=observer->snapshot(clock->value);return observation.query_us==query;});
        }
        if(completed_lag_steps&&index>=4){
            // Apply an actually computed older snapshot, never rename a newer
            // value with an older timestamp. This simulates bounded asynchronous
            // delivery; it does not qualify wall-clock worker scheduling.
            completed_history.push_back(observation);
            if(completed_history.size()>completed_lag_steps){observation=completed_history.front();completed_history.pop_front();}
            else observation={};
        }
        active_observation=observation;
        if(!runtime_phased)runtime.estimatorStep();
        if(runtime_completed&&!runtime_phased)runtime_armed=runtime_armed||runtime.estimatedSnapshot().probabilistic_control.applied;
        if(runtime_completed&&!runtime_phased&&runtime.estimatedSnapshot().probabilistic_control.applied){
            const auto e=runtime.estimatedSnapshot();const auto& d=e.probabilistic_control;
            check(e.timestamp_us.value==d.estimate_us&&d.estimate_us+5000==clock->value.load()&&
                  d.expires_at_us==clock->value.load(),"native runtime lost exact query-time base or renewed expiry");
            runtime_peak_age_us=std::max(runtime_peak_age_us,clock->value.load()-d.estimate_us);
        }
        if(integrated)observation=runtime.probabilisticObservationSnapshot();
        if(completed_lag_steps&&runtime.estimatedSnapshot().probabilistic_control.applied){
            const auto applied=runtime.estimatedSnapshot().probabilistic_control;
            check(applied.completed_delayed_state&&applied.estimate_us==observation.estimate_us&&
                  applied.expires_at_us<=applied.estimate_us+completed_lag_steps*5000&&
                  applied.expires_at_us>=clock->value.load(),"lagged controller renewed or exceeded original state expiry");
        }
        if(index>=400)observer_wait_us.push_back(std::chrono::duration<double,std::micro>(
            std::chrono::steady_clock::now()-observer_started).count());
        // Scorer-only evidence. Never passed to the source, observer or controller.
        // The endpoint is selected before the trial, not after viewing errors.
        if(coverage_index&&index==coverage_index){
            const auto& truth=references.at(observation.estimate_us);
            coverage_sample={{"index",index},{"query_us",observation.query_us},{"expected_query_us",clock->value.load()},
                {"available",observation.height_available&&observation.velocity_available&&observation.tilt_available},
                {"finite",w::finite(observation)},{"mean",observation.mean},{"covariance",observation.covariance},
                {"truth_height_m",truth.height},{"truth_velocity_mps",truth.velocity},
                {"tilt_rp_rad",observation.tilt_rp},{"tilt_covariance",observation.tilt_covariance},
                {"truth_tilt_rp_rad",truth.tilt}};
            coverage_sample["expected_query_us"]=clock->value.load()-completed_lag_steps*5000;
        }
        if(index<3&&!runtime_phased)continue;
        if((active&&!active_estimator->armed())||(runtime_completed&&!runtime_phased&&!runtime_armed)){
            check(index<100&&std::abs(angle.x)<.25&&std::abs(angle.y)<.25&&position.z>.06,"active probe failed safe startup");
            continue; // No control request before bounded observation warmup.
        }
        std::optional<double> ready_wall_us;
        if(runtime_phased){
            auto phase=scheduled+std::chrono::microseconds(native_completed_state::PhasedCycle::PhaseUs);
            if(dispatch_margin_us)phase=std::max(phase,dispatch_finished+std::chrono::microseconds(dispatch_margin_us));
            if(!lockstep&&!pipelined)std::this_thread::sleep_until(phase);
            if(result_wake){
                ready_wall_us=runtime.nativePhasedAwaitReadyUs();
                if(ready_wall_us)result_ready_us.push_back(*ready_wall_us);
                else ++wake_misses;
            }
            if(!pipelined)clock->value+=native_completed_state::PhasedCycle::PhaseUs;
        }
        const bool stand_prefix=fast_strafe_entry||wave_reverse;
        const bool moving=index>=(stand_prefix?600:400);MotionIntent intent;intent.timestamp_us=clock->now();intent.sample_id=index+1;
        intent.requested_mode=moving?RobotMode::WALK:(stand_prefix&&index<200?RobotMode::SAFE_IDLE:RobotMode::STAND);
        intent.gait=(scenario=="wave"||(wave_reverse&&moving))?GaitType::WAVE:GaitType::TRIPOD;intent.twist.body_trans_m.z=.14;
        double vx=0,vy=0,yaw=0;
        if(moving){
            if(fast_strafe_entry){
                vx=index<fast_strafe_begin?.06:fast_strafe_request_mps*std::cos(1.57);
                vy=index<fast_strafe_begin?0.:fast_strafe_request_mps*std::sin(1.57);
            }
            else if(wave_reverse){vx=.05*std::cos(3.14);vy=.05*std::sin(3.14);}
            else if(scenario=="wave")vx=.04;
            else if(lateral_step)vy=(scenario.find("reverse")!=std::string::npos?-1.:1.)*
                (scenario.find("slow")!=std::string::npos?.03:.06);
            else if(scenario=="turn")yaw=.35;
            else if(scenario=="turn_reverse")yaw=-.35;
            else if(scenario=="curve"){vx=.04;yaw=.20;}
            else switch((index-400)/((recording||controlled_native||trace.is_open())?500:100)){case 0:vx=.08;break;case 1:vx=-.06;break;case 2:vy=.06;break;default:yaw=scenario=="transitions_yaw_reverse"?-.35:.35;}
        }
        intent.cmd_vx_mps=LinearRateMps{vx};intent.cmd_vy_mps=LinearRateMps{vy};
        intent.speed_mps=LinearRateMps{std::hypot(vx,vy)};intent.heading_rad=AngleRad{std::atan2(vy,vx)};
        intent.cmd_yaw_radps=AngularRateRadPerSec{yaw};
        // cmd_yaw is locomotion; twist yaw is a distinct additive overlay.
        // Setting both doubled the actual request while scoring only one.
        check(std::abs(rawLocomotionTwistFromIntent(intent,planarMotionCommand(intent)).angular_radps.z-yaw)<1e-12,
              "native motion request duplicated yaw");
        const auto control_started=std::chrono::steady_clock::now();
        runtime.setMotionIntentForTest(intent);
        if(runtime_phased){
            const auto consume_started=std::chrono::steady_clock::now();
            const bool accepted=runtime.nativePhasedConsume();
            phase_consume_us.push_back(std::chrono::duration<double,std::micro>(
                std::chrono::steady_clock::now()-consume_started).count());
            observation=runtime.probabilisticObservationSnapshot();
            if(accepted){
                const auto e=runtime.estimatedSnapshot();const auto& d=e.probabilistic_control;
                const auto expected=raw.timestamp_us.value-(pipelined?5000:0);
                check(e.timestamp_us.value==expected&&d.estimate_us==expected&&
                      d.expires_at_us==d.estimate_us+5000&&(lockstep||runtime.nativePhasedLastHandoffUs()<5000),
                      "phased runtime lost exact state or original deadline");
                phase_handoff_us.push_back(runtime.nativePhasedLastHandoffUs());
                runtime_peak_age_us=std::max(runtime_peak_age_us,clock->value.load()-d.estimate_us);
                runtime_armed=true;
            }
            if(!runtime_armed){
                check(index<100&&std::abs(angle.x)<.25&&std::abs(angle.y)<.25&&position.z>.06,"phased physics runtime failed safe startup");
                continue;
            }
        }else{runtime.safetyStep();runtime.controlStep();}
        if(moving)control_wall_us.push_back(std::chrono::duration<double,std::micro>(
            std::chrono::steady_clock::now()-control_started).count());
        const auto status=runtime.getStatus();
        if(trace.is_open()){
            const auto est=runtime.estimatedSnapshot();const auto debug=runtime.locomotionDebugSnapshot();
            const auto governor=runtime.commandGovernorSnapshot();
            const auto diagnostic_gait=runtime.gaitSnapshot();
            const auto solver=bridge->latestSolverTelemetry();
            const auto xy_clamp=runtime.workspaceXyHitSnapshot();
            const auto slew=runtime.slewClampHitSnapshot();
            // busStep reads (advances physics) BEFORE writing the latest command.
            // Thus response k used command k-2 in this single-thread harness.
            const bool aligned=emitted_history.size()==2&&emitted_history.front().first+2==index;
            const auto vec=[](const Vec3& p){return std::array<double,3>{p.x,p.y,p.z};};
            nlohmann::json feet=nlohmann::json::array();
            for(int leg=0;leg<kNumLegs;++leg)feet.push_back({
                {"planned_stance",debug.planned_stance[leg]},{"hold",debug.hold_stance[leg]},
                {"workspace_xy_clamped",xy_clamp[leg]},{"slew_clamped",slew[leg]},
                {"contact",debug.raw_contact[leg]},{"fused",debug.fused_support[leg]},
                {"contact_phase",int(est.foot_contact_fusion[leg].phase)},
                {"gait_phase",diagnostic_gait.phase[leg]},{"gait_duty",diagnostic_gait.duty_factor},
                {"planned",vec(debug.planned_leg_target_body_m[leg])},
                {"pre_slew",vec(debug.pre_slew_fk_body_m[leg])},
                {"commanded",vec(debug.commanded_foot_body_m[leg])},
                {"measured",vec(debug.measured_foot_body_m[leg])},
                {"applied_commanded",aligned?nlohmann::json(vec(emitted_history.front().second.commanded_foot_body_m[leg])):nlohmann::json(nullptr)},
                {"solver_contact_count",solver?nlohmann::json(solver->leg_contact_count[leg]):nlohmann::json(nullptr)},
                {"incoming_contact_tangent_speed_mps",solver?nlohmann::json(std::hypot(solver->leg_world_slip_tx[leg],solver->leg_world_slip_ty[leg])):nlohmann::json(nullptr)},
                {"sphere_world_xy_m",solver?nlohmann::json(std::array<double,2>{-solver->leg_foot_z[leg],solver->leg_foot_x[leg]}):nlohmann::json(nullptr)},
                {"sphere_incoming_velocity_xy_mps",solver?nlohmann::json(std::array<double,2>{-solver->leg_foot_vz[leg],solver->leg_foot_vx[leg]}):nlohmann::json(nullptr)},
                {"sphere_displacement_velocity_xy_mps",solver?nlohmann::json(std::array<double,2>{-solver->leg_foot_pos_vz[leg],solver->leg_foot_pos_vx[leg]}):nlohmann::json(nullptr)},
                {"joint_rate",{raw.leg_states[leg].joint_state[0].vel_radps.value,
                    raw.leg_states[leg].joint_state[1].vel_radps.value,raw.leg_states[leg].joint_state[2].vel_radps.value}},
                {"stiffness_valid",raw.joint_stiffness_valid[leg]},
                {"stiffness_nm_per_rad",raw.joint_stiffness_nm_per_rad[leg]},
                {"stroke",debug.latched_stroke_length_m[leg]},{"used",debug.latched_stroke_used_m[leg]},
                {"distortion",debug.post_clamp_distortion_m[leg]},
                {"tracking",debug.commanded_tracking_error_m[leg]}});
            trace<<nlohmann::json{{"index",index},{"time_us",clock->value.load()},
                {"applied_command_index",aligned?nlohmann::json(emitted_history.front().first):nlohmann::json(nullptr)},
                {"request",{vx,vy,yaw}},{"world_velocity",vec(world)},{"position",vec(position)},
                {"raw_body_velocity",vec(raw.body_twist_state.body_trans_mps.raw())},
                {"recovery_stage",int(governor.recovery_stage)},
                {"command_convention","single_planar_request_v2"},
                {"shaped_command_available",debug.has_shaped_command},
                {"shaped_linear_mps",vec(debug.shaped_linear_mps)},{"shaped_angular_radps",vec(debug.shaped_angular_radps)},
                {"applied_shaped_linear_mps",aligned&&emitted_history.front().second.has_shaped_command?nlohmann::json(vec(emitted_history.front().second.shaped_linear_mps)):nlohmann::json(nullptr)},
                {"applied_shaped_angular_radps",aligned&&emitted_history.front().second.has_shaped_command?nlohmann::json(vec(emitted_history.front().second.shaped_angular_radps)):nlohmann::json(nullptr)},
                {"native_velocity_error_screen_selected",velocity_screen_selected},
                {"native_pi_selected",nativeMotionPiSelected()},{"native_pi_active",debug.native_pi_active},
                {"native_pi_component_reset_selected",nativePiComponentResetSelected()},
                {"native_foot_tracking_selected",nativeFootTrackingSelected()},
                {"exact_stance_endpoint_selected",exact_endpoint_selected},
                {"native_pi_saturated",debug.native_pi_saturated},{"native_pi_integral",vec(debug.native_pi_integral)},
                {"native_pi_filtered_yaw_rate_radps",debug.native_pi_filtered_yaw_rate_radps},
                {"native_pi_desired_linear_mps",vec(debug.native_pi_desired_linear_mps)},
                {"native_pi_desired_angular_radps",vec(debug.native_pi_desired_angular_radps)},
                {"native_pi_output_linear_mps",vec(debug.native_pi_output_linear_mps)},
                {"native_pi_output_angular_radps",vec(debug.native_pi_output_angular_radps)},
                {"applied_native_pi_output_linear_mps",aligned&&emitted_history.front().second.native_pi_active
                    ? nlohmann::json(vec(emitted_history.front().second.native_pi_output_linear_mps)):nlohmann::json(nullptr)},
                {"applied_native_pi_output_angular_radps",aligned&&emitted_history.front().second.native_pi_active
                    ? nlohmann::json(vec(emitted_history.front().second.native_pi_output_angular_radps)):nlohmann::json(nullptr)},
                {"native_yaw_normalization_selected",nativeYawNormalizationSelected()},
                {"rpy",vec(angle)},{"estimate_height",est.body_twist_state.body_trans_m.z},
                {"raw_angular_rate_radps",vec(raw.body_twist_state.twist_vel_radps.raw())},
                {"estimated_angular_rate_radps",vec(est.body_twist_state.twist_vel_radps.raw())},
                {"raw_gyro_radps",vec(raw.imu.gyro_radps.raw())},
                {"stance_duration_s",std::clamp(diagnostic_gait.duty_factor,.06,.94)/std::max(diagnostic_gait.stride_phase_rate_hz.value,1e-6)},
                {"estimate_velocity",vec(est.body_twist_state.body_trans_mps.raw())},
                {"observer_mean",observation.mean},{"fault",int(status.active_fault)},
                {"observer_covariance",observation.covariance},
                {"observer_estimate_us",observation.estimate_us},
                {"governed_speed",governor.governed_planar_speed_mps},
                {"governed_yaw",governor.governed_yaw_rate_radps},
                {"governed_height",governor.governed_body_height_m},
                {"peak_servo_torque_utilization",solver?nlohmann::json(solver->peak_servo_torque_utilization):nlohmann::json(nullptr)},
                // Existing accepted bus-step aggregates only. The actuator work
                // uses pre-step velocity, not a closed discrete energy balance.
                {"physics_sequence_id",raw.sample_id},
                {"solver_mechanical_energy_delta_j",solver?nlohmann::json(solver->mechanical_energy_delta):nlohmann::json(nullptr)},
                {"solver_actuator_work_prevelocity_j",solver?nlohmann::json(solver->actuator_work):nlohmann::json(nullptr)},
                {"solver_peak_normal_impulse_ns",solver?nlohmann::json(solver->peak_normal_impulse):nlohmann::json(nullptr)},
                {"solver_peak_friction_impulse_ns",solver?nlohmann::json(solver->peak_friction_impulse):nlohmann::json(nullptr)},
                {"solver_contact_delta_velocity_server_xy_mps",solver?nlohmann::json::array({-solver->contact_delta_vz,solver->contact_delta_vx}):nlohmann::json(nullptr)},
                {"solver_friction_impulse_server_xy_ns",solver?nlohmann::json::array({-solver->sum_friction_impulse_world_z,solver->sum_friction_impulse_world_x}):nlohmann::json(nullptr)},
                {"solver_ncp_dual_residual",solver?nlohmann::json(solver->ncp_dual_residual):nlohmann::json(nullptr)},
                {"solver_ncp_complementarity_residual",solver?nlohmann::json(solver->ncp_complementarity_residual):nlohmann::json(nullptr)},
                {"max_contact_penetration_m",solver?nlohmann::json(solver->max_contact_penetration):nlohmann::json(nullptr)},
                {"max_link_angular_speed_radps",solver?nlohmann::json(solver->max_link_preintegration_angular_speed):nlohmann::json(nullptr)},
                {"reasons",static_cast<unsigned>(governor.reasons)},
                {"feet",feet}}.dump()<<'\n';
            emitted_history.emplace_back(index,debug);if(emitted_history.size()>2)emitted_history.pop_front();
        }
        if(status.active_fault!=FaultCode::NONE){++faults;first_fault=int(status.active_fault);
            if(runtime_phased)std::cerr<<"phase reject index="<<index<<" sequence="<<raw.sample_id<<" raw_query="<<raw.timestamp_us.value
                <<" observer_query="<<observation.query_us<<" dispatch_us="<<phase_dispatch_us.back()
                <<" step_exchange_us="<<step_exchange_us.back()<<" sensor_exchange_us="<<sensor_exchange_us.back()
                <<" ready_from_dispatch_start_us="<<ready_wall_us.value_or(-1)
                <<" consume_us="<<phase_consume_us.back()<<'\n';
            aid_reason=runtime.estimatedSnapshot().probabilistic_control.reason;
            final_observation_speed=std::hypot(observation.mean[1],observation.mean[2]);break;}
        if(!moving)continue;
        const auto tracking=runtime.locomotionDebugSnapshot();
        native_pi_frames+=tracking.native_pi_active;native_pi_saturated_frames+=tracking.native_pi_saturated;
        if(!motion_start)motion_start=position;
        motion_end=position;
        if(previous_yaw){
            const double increment=std::remainder(angle.z-*previous_yaw,2*3.141592653589793);
            yaw_progress+=increment;
            if(yaw!=0)commanded_yaw_progress+=increment;
        }
        previous_yaw=angle.z;commanded_yaw+=.005*yaw;
        min_body_height=std::min(min_body_height,position.z);max_tilt=std::max(max_tilt,std::hypot(angle.x,angle.y));
        applied_frames+=runtime.estimatedSnapshot().probabilistic_control.applied;
        if(std::hypot(vx,vy)>0){command_distance+=.005*std::hypot(vx,vy);
            const auto body_v=raw.body_twist_state.body_trans_mps.raw();
            const double collected=.005*(body_v.x*vx+body_v.y*vy)/std::hypot(vx,vy);
            progress+=collected;
            if(fast_strafe_entry&&index>=fast_strafe_begin)fast_strafe_collected_m+=collected;
            const unsigned segment=(index-400)/500;
            if(transition_case&&segment<3){
                segment_requested[segment]+=.005*std::hypot(vx,vy);
                segment_progress[segment]+=collected;++segment_frames[segment];
            }
        }
        walk+=status.active_mode==RobotMode::WALK;
        check(!source->supportsSimulationControl()&&w::finite(observation),"motion observer authority/finite contract");
        if(observation.height_available&&observation.velocity_available&&observation.query_us!=last_scored_query){
            last_scored_query=observation.query_us;
            const auto& truth=references.at(observation.estimate_us);
            const double h=std::abs(observation.mean[0]-truth.height);
            const double v=std::hypot(observation.mean[1]-truth.velocity[0],observation.mean[2]-truth.velocity[1]);
            if(observation.tilt_available)te.push_back(180/std::acos(-1.)*std::hypot(
                std::remainder(observation.tilt_rp[0]-truth.tilt[0],2*std::acos(-1.)),
                std::remainder(observation.tilt_rp[1]-truth.tilt[1],2*std::acos(-1.))));
            height_square+=h*h;velocity_square+=v*v;he.push_back(h);ve.push_back(v);++available;
            if(recording)observation_rows.push_back({{"query_us",observation.query_us},{"mean",observation.mean},
                {"covariance",observation.covariance},{"tilt_rp",observation.tilt_rp},{"tilt_covariance",observation.tilt_covariance}});
        }
        while(references.size()>12)references.erase(references.begin());
    }
    auto p95=[](std::vector<double> values){if(values.empty())return 1e9;std::sort(values.begin(),values.end());return values[size_t(std::ceil(.95*values.size()))-1];};
    auto p99=[](std::vector<double> values){if(values.empty())return 1e9;std::sort(values.begin(),values.end());return values[size_t(std::ceil(.99*values.size()))-1];};
    const double hr=available?std::sqrt(height_square/available):1e9,vr=available?std::sqrt(velocity_square/available):1e9;
    const double net_translation=motion_start?std::hypot(motion_end.x-motion_start->x,motion_end.y-motion_start->y):0;
    const bool turn_translation_pass=net_translation<=.050;
    const bool yaw_collection_pass=std::abs(commanded_yaw)<1e-9||yaw_progress/commanded_yaw>=.70;
    const bool yaw_segment_pass=std::abs(commanded_yaw)<1e-9||commanded_yaw_progress/commanded_yaw>=.70;
    std::array<double,3> segment_ratios{};
    bool translation_segments_pass=transition_case;
    for(unsigned i=0;i<3;++i){
        segment_ratios[i]=segment_requested[i]>0?segment_progress[i]/segment_requested[i]:0;
        translation_segments_pass&=segment_frames[i]==500&&segment_ratios[i]>=.7;
    }
    const unsigned minimum_queries=(recording||controlled_native)?1901:390;
    const bool pass=!bus_failures&&!faults&&available>=minimum_queries&&walk>=minimum_queries&&hr<=.010&&p95(he)<=.020&&vr<=.030&&p95(ve)<=.060&&(!controlled_native||applied_frames>=minimum_queries);
    if(correlate_steps)for(size_t i=0;i<phase_sequences.size();++i){
        std::cerr<<"client_step_timing "<<phase_sequences[i]<<' '<<step_exchange_us[i]<<' '<<sensor_exchange_us[i]
                 <<' '<<phase_dispatch_us[i]<<'\n';
        const auto& p=phase_solver[i];
        std::fprintf(stderr,"client_solver_timing %llu %.3f %.3f %.3f %.3f %.3f %.3f %.3f %u %llu\n",
            static_cast<unsigned long long>(phase_sequences[i]),1000.*p.total_step_time_ms,
            1000.*p.dynamics_time_ms,1000.*p.collision_time_ms,1000.*p.constraint_assembly_time_ms,
            1000.*p.delassus_time_ms,1000.*p.admm_time_ms,1000.*p.integration_time_ms,
            static_cast<unsigned>(p.status),static_cast<unsigned long long>(p.rollback_count));
    }
    if(recording){
        NativeAcquisitionRecording::save(std::filesystem::path(capture)/"inputs.json",recording->inputs(declared,scenario));
        NativeAcquisitionRecording::save(std::filesystem::path(capture)/"references.json",{{"schema","native-acquisition-references-v1"},{"rows",reference_rows}});
        NativeAcquisitionRecording::save(std::filesystem::path(capture)/"runtime-observations.json",observation_rows);
        NativeAcquisitionRecording::save(std::filesystem::path(capture)/"capture.json",{{"schema","native-acquisition-capture-v1"},
            {"case",scenario},{"native_packets",source->stats().published},{"clock_domain",7},{"dt_us",5000},
            {"command_convention","single_planar_request_v2"},
            {"native_boot",source->stats().native_boot},{"native_generation",source->stats().native_generation},
            {"corrections_enabled",false},{"actual_flow_exposures",true},{"sensor_inputs_ideal",true},
            {"source_losses",source->stats().losses},{"accuracy_screen_pass",pass},{"control_authority",false}});
    }
    std::cout<<nlohmann::json{{"schema_version",1},{"kind","native_acquisition_engineering_not_qualification"},
        {"case",scenario},{"steps",source->stats().published},{"available",available},{"walk_frames",walk},
        {"fast_strafe_collection_ratio",fast_strafe_entry?
            nlohmann::json(fast_strafe_collected_m/fast_strafe_requested_m):nlohmann::json(nullptr)},
        {"command_convention","single_planar_request_v2"},
        {"noise_regime",regime},{"noise_seed",regime=="none"?0:noise_seed},{"declared_gravity_mps2",declared.gravity},
        {"coverage_sample",coverage_sample},{"tilt_p95_deg",p95(te)},
        {"observer_wait_wall_p99_us",p99(observer_wait_us)},{"control_step_wall_p99_us",p99(control_wall_us)},
        {"server_owned_observer",integrated},{"first_moment_peak_m",first_moment_peak},
        {"server_native_completed_consumer",runtime_completed},{"host_scheduler_qualified",false},
        {"runtime_phased",runtime_phased},{"native_timing_policy",native_completed_state::timingName(timing)},
        {"phase_handoff_wall_p99_us",runtime_phased?p99(phase_handoff_us):0},
        {"post_dispatch_margin_us",dispatch_margin_us},
        {"result_wake",result_wake},{"result_wake_misses",wake_misses},
        {"step_exchange_p99_us",step_exchange_us.empty()?0:p99(step_exchange_us)},
        {"sensor_exchange_p99_us",sensor_exchange_us.empty()?0:p99(sensor_exchange_us)},
        {"result_ready_from_dispatch_start_p99_us",result_ready_us.empty()?0:p99(result_ready_us)},
        {"phase_consume_p99_us",phase_consume_us.empty()?0:p99(phase_consume_us)},
        {"phase_handoff_wall_max_us",phase_handoff_us.empty()?0:*std::max_element(phase_handoff_us.begin(),phase_handoff_us.end())},
        {"phase_dispatch_wall_p99_us",runtime_phased?p99(phase_dispatch_us):0},
        {"active_delayed_feedback_probe",active&&!atomic_current},{"active_completed_feedback_probe",active},
        {"applied_frames",applied_frames},{"min_body_height_m",min_body_height},
        {"selected_components_mask",controlled_native?components:0},
        {"coherent_base_selected",coherent_base||runtime_completed},
        {"native_runtime_peak_completed_age_us",runtime_peak_age_us},
        {"native_velocity_error_screen_selected",!bundled&&velocity_screen_selected},
        {"native_pi_selected",bundled||nativeMotionPiSelected()},{"native_pi_frames",native_pi_frames},
        {"native_pi_component_reset_selected",bundled||nativePiComponentResetSelected()},
        {"native_height_response_selected",bundled||nativeHeightResponseSelected()},
        {"native_height_reference_selected",bundled||nativeHeightReferenceSelected()},
        {"native_lateral_feedforward_selected",bundled||nativeLateralFeedforwardSelected()},
        {"native_lateral_integral_selected",bundled||nativeLateralIntegralSelected()},
        {"native_gait_demand_selected",bundled||nativeGaitDemandSelected()},
        {"native_yaw_normalization_selected",bundled||nativeYawNormalizationSelected()},
        {"native_foot_tracking_selected",bundled||nativeFootTrackingSelected()},
        {"translation_segment_collection_ratios",transition_case?nlohmann::json(segment_ratios):nlohmann::json(nullptr)},
        {"translation_segments_70_percent_gate",transition_case?nlohmann::json(translation_segments_pass):nlohmann::json(nullptr)},
        {"exact_stance_endpoint_selected",bundled||exact_endpoint_selected},
        {"native_pi_saturated_frames",native_pi_saturated_frames},
        {"feedback_time_policy",pipelined?"native_server_one_bus_tick_completed":runtime_completed?"native_server_exact_completed_max_5ms":completed_lag_steps?(completed_lag_steps==1?"one_bus_tick_completed":"two_bus_tick_completed"):
            atomic_current?"atomic_current_completed":"collected_delayed_completed"},
        {"completed_lag_steps",completed_lag_steps},
        {"max_control_lag_us",runtime_completed?5000:completed_lag_steps*5000},
        {"max_tilt_rad",max_tilt},{"commanded_distance_m",command_distance},{"collected_progress_m",progress},
        {"net_translation_m",net_translation},{"yaw_progress_rad",yaw_progress},{"commanded_yaw_rad",commanded_yaw},
        {"turn_translation_50mm_gate",turn_translation_pass},{"yaw_collection_70_percent_gate",yaw_collection_pass},
        {"commanded_yaw_progress_rad",commanded_yaw_progress},{"yaw_segment_70_percent_gate",yaw_segment_pass},
        {"collection_ratio",command_distance>0?progress/command_distance:0},{"collection_70_percent_gate",command_distance<=0||progress>=.7*command_distance},
        {"first_moment_rms_m",first_moment_count?std::sqrt(first_moment_square/first_moment_count):0},
        {"peak_trapezoid_right_gap_rad",source->stats().peak_trapezoid_right_gap_rad},
        {"bus_failures",bus_failures},{"runtime_faults",faults},{"source_losses",source->stats().losses},
        {"first_fault",first_fault},{"aid_reason_at_fault",aid_reason},{"observation_speed_at_fault_mps",final_observation_speed},
        {"height_rmse_m",hr},{"height_p95_m",p95(he)},{"velocity_rmse_mps",vr},{"velocity_p95_mps",p95(ve)},
        {"peak_planar_speed_mps",peak_speed},{"peak_body_yaw_rate_radps",peak_yaw},{"accuracy_screen_pass",pass},
        {"control_authority",controlled_native},{"physical_control_authority",false},{"uncertainty_qualified",false}}.dump()<<'\n';
    check(pass,"native motion engineering screen failed");
    if(fast_strafe_entry)check(source->stats().published==total_steps&&peak_speed<=.25&&
        fast_strafe_collected_m>=.70*fast_strafe_requested_m,"fast strafe entry speed/collection gate failed");
    if(enforce_behavior==1)check(turn_translation_pass&&yaw_collection_pass,"native feedback turn behaviour gate failed");
    if(enforce_behavior>=2)check(command_distance>0&&progress>=.7*command_distance,"native feedback translation behaviour gate failed");
    if(enforce_behavior==3)check(yaw_collection_pass,"native feedback curved-travel yaw gate failed");
    if(enforce_behavior==4)check(translation_segments_pass,"native feedback per-segment translation gate failed");
    if(enforce_behavior==5)check(translation_segments_pass&&yaw_collection_pass&&yaw_segment_pass,
                               "native feedback full transition behaviour gate failed");
}
int main(int argc,char** argv){try{
    if(argc==4&&(std::string(argv[1])=="--physics-lockstep-smoke"||std::string(argv[1])=="--physics-pipelined-smoke")){
        using native_completed_state::Timing;
        const bool lockstep=std::string(argv[1])=="--physics-lockstep-smoke";
        const std::string scenario=argv[3];
        check(scenario=="transitions"||scenario=="wave"||scenario=="turn"||
              (lockstep&&(scenario=="fast_strafe_entry"||scenario=="wave_reverse")),
              "unsupported coordinated native screen");
        motion_smoke(argv[2],scenario,true,"none","",false,7,false,scenario=="transitions"?5:scenario=="turn"?1:2,
                     1,0,0,false,true,true,0,lockstep,lockstep?Timing::Lockstep:Timing::Pipelined);
    }else if(argc==4&&(std::string(argv[1])=="--physics-completed-runtime-smoke"||std::string(argv[1])=="--physics-phased-runtime-smoke"||
                 std::string(argv[1])=="--physics-phased-margin-smoke"||std::string(argv[1])=="--physics-phased-ready-smoke")){
        check(nativeMotionPiSelected()&&nativeFootTrackingSelected()&&nativeYawNormalizationSelected()&&nativeGaitDemandSelected(),
              "native completed runtime screen requires explicit controller selection");
        const std::string scenario=argv[3];
        check(scenario=="transitions"||scenario=="wave"||scenario=="turn","unsupported native completed runtime screen");
        motion_smoke(argv[2],scenario,true,"none","",false,7,false,scenario=="transitions"?5:scenario=="wave"?2:1,1,0,0,false,true,
                     std::string(argv[1])!="--physics-completed-runtime-smoke",std::string(argv[1])=="--physics-phased-margin-smoke"?1000:0,
                     std::string(argv[1])=="--physics-phased-ready-smoke");
    }
    else if((argc==6&&std::string(argv[1])=="--physics-promotion-screen")||
       (argc==7&&(std::string(argv[1])=="--physics-promotion-lag-screen"||std::string(argv[1])=="--physics-coherent-lag-screen"||
                  std::string(argv[1])=="--physics-coherent-step-screen"))||
       (argc==8&&std::string(argv[1])=="--physics-feedback-components-screen")){
        if(!NATIVE_INTERVAL_PROBE_PINNED)return 77;
        const auto integer=[](const char* text){
            uint64_t value{};const auto end=text+std::strlen(text);const auto result=std::from_chars(text,end,value);
            check(result.ec==std::errc{}&&result.ptr==end&&value>0,"invalid promotion seed/index");return value;};
        const auto seed=integer(argv[4]),index=integer(argv[5]);
        const auto lag=argc>=7?integer(argv[6]):0;
        const auto components=argc==8?integer(argv[7]):7;
        check(lag<=2,"completed lag must be one or two bus ticks");
        // Causal diagnosis only: keep velocity feedback/PI eligible while
        // separately removing height or tilt replacement. Not qualification.
        check(components==2||components==3||components==6||components==7,"unsupported diagnostic component mask");
        check(index>=400&&index<=2400,"coverage index outside full motion window");
        check(nativeMotionPiSelected()&&nativeFootTrackingSelected()&&nativeYawNormalizationSelected(),
              "promotion screen requires explicit native PI/foot/yaw-units selection");
        const std::string scenario=argv[3];
        const bool step_screen=std::string(argv[1])=="--physics-coherent-step-screen";
        if(step_screen)check(scenario=="strafe"||scenario=="strafe_reverse"||scenario=="strafe_slow"||scenario=="strafe_reverse_slow",
                             "unknown lateral step diagnostic");
        const unsigned behavior=scenario=="turn"||scenario=="turn_reverse"?1:scenario=="curve"?3:
            scenario=="wave"||step_screen?2:scenario=="transitions"||scenario=="transitions_yaw_reverse"?5:0;
        check(behavior!=0,"unknown promotion scenario");
        motion_smoke(argv[2],scenario,false,"combined","",true,unsigned(components),lag==0,behavior,seed,unsigned(index),unsigned(lag),
                     step_screen||std::string(argv[1])=="--physics-coherent-lag-screen");
    }
    else if(argc==4&&std::string(argv[1])=="--physics-feedback-transition-screen"){
        if(!NATIVE_INTERVAL_PROBE_PINNED)return 77;
        check(nativeMotionPiSelected()&&nativeFootTrackingSelected()&&nativeYawNormalizationSelected()&&
              (std::string(argv[3])=="transitions"||std::string(argv[3])=="transitions_yaw_reverse"),
              "full transition screen requires explicit native PI/foot/yaw-units selection");
        motion_smoke(argv[2],argv[3],false,"combined","",true,7,true,5);
    }
    else if(argc==4&&std::string(argv[1])=="--physics-feedback-transition-translation-screen"){
        if(!NATIVE_INTERVAL_PROBE_PINNED)return 77;
        check(nativeMotionPiSelected()&&nativeFootTrackingSelected()&&
              (std::string(argv[3])=="transitions"||std::string(argv[3])=="transitions_yaw_reverse"),
              "transition translation screen requires explicit native PI/foot tracking and transitions");
        motion_smoke(argv[2],argv[3],false,"combined","",true,7,true,4);
    }
    else if(argc==4&&std::string(argv[1])=="--physics-feedback-pi-screen"){
        if(!NATIVE_INTERVAL_PROBE_PINNED)return 77;
        const std::string scenario=argv[3];
        check(nativeMotionPiSelected()&&(scenario=="wave"||scenario=="transitions"||scenario=="curve"),"PI screen requires explicit selection and a translation case");
        motion_smoke(argv[2],scenario,false,"combined","",true,7,true,scenario=="curve"?3:2);
    }
    else if(argc==4&&std::string(argv[1])=="--physics-feedback-translation-screen"){
        if(!NATIVE_INTERVAL_PROBE_PINNED)return 77;
        const char* selected=std::getenv("HEXAPOD_NATIVE_VELOCITY_ERROR_SCREEN");
        check(selected&&std::string{selected}=="1"&&std::string{argv[3]}=="wave","translation screen requires explicit velocity-error selection and WAVE");
        motion_smoke(argv[2],argv[3],false,"combined","",true,7,true,2);
    }
    else if(argc==4&&std::string(argv[1])=="--physics-feedback-turn-screen"){
        if(!NATIVE_INTERVAL_PROBE_PINNED)return 77;
        check(std::string(argv[3])=="turn"||std::string(argv[3])=="turn_reverse","turn screen requires a pure turn");
        motion_smoke(argv[2],argv[3],false,"combined","",true,7,true,true);
    }
    else if(argc==3&&std::string(argv[1])=="--physics-smoke")smoke(argv[2]);
    else if(argc==3&&std::string(argv[1])=="--physics-sensors-smoke")smoke(argv[2],true);
    else if(argc==4&&std::string(argv[1])=="--physics-motion-smoke")motion_smoke(argv[2],argv[3]);
    else if(argc==4&&std::string(argv[1])=="--physics-runtime-smoke")motion_smoke(argv[2],argv[3],true);
    else if(argc==5&&std::string(argv[1])=="--physics-noise-probe")motion_smoke(argv[2],argv[3],true,argv[4]);
    else if(argc==5&&std::string(argv[1])=="--capture-native")motion_smoke(argv[2],argv[3],true,"none",argv[4]);
    else if(argc==4&&std::string(argv[1])=="--physics-active-probe")motion_smoke(argv[2],argv[3],false,"combined","",true);
    else if(argc==5&&std::string(argv[1])=="--physics-active-probe"){
        const std::string component=argv[4];const unsigned mask=component=="height"?1:component=="velocity"?2:component=="tilt"?4:component=="all"?7:0;
        check(mask!=0,"unknown fixed active component selection");motion_smoke(argv[2],argv[3],false,"combined","",true,mask);
    }
    else if((argc==4||argc==5)&&std::string(argv[1])=="--physics-current-probe"){
        const std::string component=argc==5?argv[4]:"all";
        const unsigned mask=component=="height"?1:component=="velocity"?2:component=="tilt"?4:component=="all"?7:0;
        check(mask!=0,"unknown fixed current component selection");motion_smoke(argv[2],argv[3],false,"combined","",true,mask,true);
    }
    else if(argc==1){unit();sensor_source();noise_probe();completed_control_probe_unit();observer();}else throw std::runtime_error("unexpected source test arguments");
    std::cout<<"native source checks="<<checks<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
