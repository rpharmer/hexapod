#include "probabilistic_control_aid.hpp"
#include "runtime_freshness_gate.hpp"
#include "safety_supervisor.hpp"
#include "telemetry_json.hpp"
#include <nlohmann/json.hpp>
#include <iostream>
#include <stdexcept>

namespace pc=probabilistic_control;namespace po=probabilistic_observer;namespace w=probabilistic_observation;
unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
void close(double a,double b,const char* why){check(std::abs(a-b)<1e-12,why);}
po::Settings observer(){po::Settings s;s.enabled=true;s.profile=po::Profile::DeclaredSyntheticPointImuFlowRange;
    s.model=pc::qualifiedSyntheticModel();s.tilt99_observation=true;return s;}
pc::Settings settings(){pc::Settings s;s.enabled=s.height=s.velocity=s.tilt=true;s.velocity_frame=pc::VelocityFrame::Body;
    s.expected_model=observer().model;s.world_from_local_yaw_rad=0;s.ground_world_z_m=0;return s;}
RobotState raw(uint64_t t=1000000){RobotState s;s.timestamp_us={t};s.sample_id=t;
    s.valid=s.has_valid_flag=s.bus_ok=s.has_body_twist_state=s.has_power_state=true;
    s.estimation_evidence.simulated=true;s.body_twist_state.body_trans_m.z=.16;s.voltage=12;
    s.foot_contacts.fill(true);for(auto& q:s.joint_state_quality){q.position_valid=true;q.source=JointStateSource::Simulated;q.confidence=1;}
    return s;}
w::Snapshot observation(uint64_t t=1000000){w::Snapshot o;o.health=w::Health::Ready;o.epoch=1;
    o.estimate_us=o.completed_us=o.sampled_us=o.imu_us=o.range_us=o.flow_us=t;
    o.height_available=o.velocity_available=o.tilt99_enabled=o.tilt_available=true;
    o.mean={.14,.08,-.03};o.covariance={1e-6,0,0,0,1e-5,0,0,0,1e-5};
    o.tilt_rp={.02,-.03};o.tilt_covariance={1e-6,0,0,1e-6};return o;}
RobotState accept(pc::SimulationAid& aid,RobotState r=raw()){
    RobotState e;
    for(unsigned k=0;k<3;++k){r.timestamp_us.value+=5000;r.sample_id++;e=r;
        aid.apply(r,e,observation(r.timestamp_us.value),r.timestamp_us);}
    check(e.valid&&e.probabilistic_control.applied,"three fresh observations not accepted");return e;
}
void unit(){
    check(!pc::Settings{}.enabled,"consumer not default off");check(settings().valid(observer()),"valid declared settings rejected");
    for(unsigned variant=0;variant<12;++variant){auto s=settings();auto o=observer();
        switch(variant){case 0:s.expected_model.reset();break;case 1:s.velocity_frame=pc::VelocityFrame::Unknown;break;
        case 2:s.world_from_local_yaw_rad=NAN;break;case 3:s.recovery_samples=1;break;
        case 4:o.profile=po::Profile::Physical;break;case 5:o.tilt99_observation=false;break;
        case 6:o.model->flow_sd*=2;break;case 7:o.model->range_sd=-1;break;
        case 8:s.height=s.velocity=s.tilt=false;break;case 9:o.model->camera[0]=NAN;break;
        case 10:o.profile=po::Profile::DeclaredSyntheticCompletedInterval;break;
        case 11:o.collect_interval_endpoints=true;break;}
        check(!s.valid(o),"invalid model/profile/selection accepted");}
    auto r=raw(),e=r;pc::SimulationAid off;off.apply(r,e,observation(),r.timestamp_us);
    check(!e.probabilistic_control.enabled&&e.valid&&e.body_twist_state.body_trans_m.z==.16,"off changed base");
    for(unsigned mask=1;mask<8;++mask){auto s=settings();s.height=mask&1;s.velocity=mask&2;s.tilt=mask&4;
        s.world_from_local_yaw_rad=.7;s.ground_world_z_m=.1;
        r=raw();r.body_twist_state.twist_pos_rad={.05,.03,.4};r.body_twist_state.body_trans_mps={.01,.02,.03};
        pc::SimulationAid aid(s);e=accept(aid,r);
        close(e.body_twist_state.body_trans_m.z,s.height?.24:.16,"height selection/ground");
        close(e.body_twist_state.twist_pos_rad.x,s.tilt?.02:.05,"roll selection");
        close(e.body_twist_state.twist_pos_rad.z,.4,"yaw was overwritten");
        const auto R=Mat3::rotZ(.4)*Mat3::rotY(e.body_twist_state.twist_pos_rad.y)*Mat3::rotX(e.body_twist_state.twist_pos_rad.x);
        const auto v=R*e.body_twist_state.body_trans_mps.raw();
        const auto v0=(Mat3::rotZ(.4)*Mat3::rotY(.03)*Mat3::rotX(.05))*r.body_twist_state.body_trans_mps.raw();
        close(v.x,s.velocity?std::cos(.7)*.08+std::sin(.7)*.03:v0.x,"planar frame x");
        close(v.y,s.velocity?std::sin(.7)*.08-std::cos(.7)*.03:v0.y,"planar frame y");close(v.z,v0.z,"vertical world speed changed");
        check(e.timestamp_us.value==e.probabilistic_control.estimate_us&&e.estimation_evidence.simulated&&
            !e.estimation_evidence.planar_velocity_measured&&e.estimation_evidence.planar_velocity_aided==s.velocity&&
            !e.native_set_control.enabled,"authority/provenance changed");
        auto missing=observation(e.timestamp_us.value+5000);missing.height_available=false;
        r=e;r.timestamp_us.value+=5000;r.sample_id++;e=r;aid.apply(r,e,missing,r.timestamp_us);
        check(e.valid==(!s.height&&!s.velocity),"selected output dependency was bypassed");
    }
    {auto s=settings();s.velocity_frame=pc::VelocityFrame::World;pc::SimulationAid aid(s);e=accept(aid);
        close(e.body_twist_state.body_trans_mps.x,.08,"world velocity mapping");}
    for(unsigned variant=0;variant<14;++variant){pc::SimulationAid aid(settings());e=accept(aid);r=e;
        r.timestamp_us.value+=5000;r.sample_id++;e=r;auto o=observation(r.timestamp_us.value);
        const char* why="fault accepted";
        switch(variant){case 0:r.bus_ok=false;break;case 1:r.estimation_evidence.simulated=false;break;
        case 2:o.estimate_us=r.timestamp_us.value+1;break;case 3:o.imu_us-=50001;break;
        case 4:o.completed_us+=50001;break;case 5:o.covariance[4]=-1;break;
        case 6:o.mean[0]=NAN;break;case 7:o.tilt_covariance[0]=.1;break;
        case 8:o.epoch=0;break;case 9:o.estimate_us-=10000;break;
        case 10:r.valid=false;break;case 11:r.timestamp_us.value-=10000;break;
        case 12:o.health=w::Health::RestartRequired;break;
        case 13:o.completed_interval=o.completed_at_query=true;o.clock_domain=7;o.query_us=o.estimate_us;break;}
        aid.apply(r,e,o,r.timestamp_us);check(!e.valid&&!e.probabilistic_control.applied,why);
    }
    pc::SimulationAid aid(settings());r=raw();e=r;auto o=observation();
    for(unsigned k=0;k<8;++k){e=r;aid.apply(r,e,o,r.timestamp_us);check(!e.valid,"same query counted as recovery");}
    e=accept(aid);aid.busUnavailable(e);check(!e.valid&&!e.probabilistic_control.applied,"bus loss held active state");
    r=raw(1100000);o=observation(1100000);o.epoch=2;e=r;aid.apply(r,e,o,r.timestamp_us);
    check(!e.valid&&e.probabilistic_control.consistent_samples==1,"new epoch bypassed recovery");
    r=raw(1105000);o=observation(1105000);o.epoch=1;e=r;aid.apply(r,e,o,r.timestamp_us);check(!e.valid,"old epoch accepted");
}
void safety(){
    auto s=settings();pc::SimulationAid aid(s);auto e=accept(aid);auto r=raw(e.timestamp_us.value);
    MotionIntent intent;intent.timestamp_us=e.timestamp_us;intent.sample_id=1;intent.requested_mode=RobotMode::WALK;intent.twist.body_trans_m.z=.14;
    FreshnessPolicy policy;RuntimeFreshnessGate gate(policy);
    auto f=gate.evaluate(RuntimeFreshnessGate::EvaluationMode::SafetyLenient,e.timestamp_us,e,intent);
    check(f.estimator.valid,"fresh selected estimate rejected");
    const auto expired=e.probabilistic_control.expires_at_us+1;
    // Even if bus code renewed the RobotState timestamp, ORIGINAL evidence expires.
    e.timestamp_us={expired};intent.timestamp_us=e.timestamp_us;
    for(auto mode:{RuntimeFreshnessGate::EvaluationMode::StrictControl,RuntimeFreshnessGate::EvaluationMode::SafetyLenient}){
        const auto old=gate.evaluate(mode,{expired},e,intent);check(!old.estimator.valid,"stalled consumer kept authority");}
    for(unsigned variant=0;variant<4;++variant){pc::SimulationAid a(s);r=raw();
        if(variant==0)r.body_twist_state.twist_pos_rad.x=.6;
        if(variant==1)r.body_twist_state.body_trans_m.z=.03;
        if(variant==2){r.body_twist_state.body_trans_mps.x=.20;r.has_imu=r.imu.valid=true;r.imu.gyro_radps.x=1.;}
        e=accept(a,r);r=e;r.body_twist_state.body_trans_m.z=.16; // diagnostics retain original risk
        r.foot_contacts.fill(variant==0);e.foot_contacts=r.foot_contacts;
        if(variant==3)r.voltage=0;
        control_config::SafetyConfig cfg;cfg.max_tilt_rad=AngleRad{.25};cfg.rapid_body_rate_radps=.45;
        cfg.body_height_collapse_min_safe_m=.06;
        SafetySupervisor supervisor(cfg);intent.timestamp_us=e.timestamp_us;
        const auto state=supervisor.evaluate(r,e,intent,{},e.timestamp_us);
        const auto expected=variant==1?FaultCode::BODY_COLLAPSE:variant==3?FaultCode::MOTOR_FAULT:FaultCode::TIP_OVER;
        if(state.active_fault!=expected)std::cerr<<"safety variant="<<variant<<" actual="<<int(state.active_fault)<<" expected="<<int(expected)<<'\n';
        check(state.active_fault==expected,"fusion masked independent safety fault");
    }
    telemetry::ControlStepTelemetry packet;packet.estimated_state=e;packet.timestamp_us=e.timestamp_us;
    const auto j=nlohmann::json::parse(telemetry_json::serializeControlStepPacket(packet));
    const auto d=j.at("probabilistic_control_experiment");
    check(d.at("simulation_only")==true&&d.at("software_qualified")==false&&d.at("soak_deferred")==true&&
        d.at("joint_package_admission")==false,"telemetry grants admission");
}
int main(){try{unit();safety();std::cout<<"probabilistic simulation consumer checks="<<checks<<'\n';return 0;}
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
