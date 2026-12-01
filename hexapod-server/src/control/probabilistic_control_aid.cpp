#include "probabilistic_control_aid.hpp"
#include "../../tools/support/practical_probabilistic_filter.hpp"
#include <algorithm>
#include <cmath>

namespace probabilistic_control {
namespace {
bool sameModel(const probabilistic_observer::Model& a,const probabilistic_observer::Model& b){
    return a.gravity==b.gravity&&a.range_sd==b.range_sd&&a.range_bias_sd==b.range_bias_sd&&
        a.flow_sd==b.flow_sd&&a.accel_process_density==b.accel_process_density&&a.camera==b.camera&&
        a.sonar==b.sonar&&a.persistent_sd==b.persistent_sd&&a.white==b.white;
}
Mat3 rotation(const EulerAnglesRad3& a){return Mat3::rotZ(a.z)*Mat3::rotY(a.y)*Mat3::rotX(a.x);}
uint64_t expiry(uint64_t time,uint64_t age){
    return time>std::numeric_limits<uint64_t>::max()-age?std::numeric_limits<uint64_t>::max():time+age;
}
}
probabilistic_observer::Model qualifiedSyntheticModel(){
    probabilistic_observer::Model m;
    // Frozen values, not whatever defaults a future generic Model may acquire.
    m.gravity=9.80665;m.range_bias_sd=.0017;m.flow_sd=.000015;m.accel_process_density=.03;
    m.camera={.035,.01,.04};m.sonar={.02,-.01,.015};
    m.persistent_sd={.001,.001,.001,.0005,.0005,.0005,.010,.010,.010};
    const std::array<double,9> shared{.0004,-.0003,.0002,.0002,-.0001,.00015,.003,-.002,.001};
    const std::array<double,9> independent{.0007,.0007,.0007,.0008,.0008,.0008,.010,.010,.010};
    for(size_t i=0;i<9;++i){
        m.persistent_sd[i]*=1.7;
        for(size_t j=0;j<=i;++j){
            // Same arithmetic ordering as the frozen public-input adapter.
            double v=shared[i]*shared[j]+(i==j?independent[i]*independent[j]:0.);
            v+=(1.7*1.7-1)*shared[i]*shared[j];m.white[i][j]=m.white[j][i]=v;
        }
    }
    m.range_sd=std::sqrt(2.)*.005;return m;
}
bool Settings::valid(const probabilistic_observer::Settings& observer)const{
    if(!enabled)return true;
    if(!observer.model)return false;
    const auto& in=*observer.model;practical_probabilistic::Model m;
    m.gravity=in.gravity;m.range_sd=in.range_sd;m.range_bias_sd=in.range_bias_sd;m.flow_sd=in.flow_sd;
    m.accel_process_density=in.accel_process_density;m.camera=in.camera;m.sonar=in.sonar;
    m.persistent_sd=in.persistent_sd;m.white=in.white;
    try{practical_probabilistic::Filter validate(1,m);(void)validate;}catch(const std::exception&){return false;}
    return PROBABILISTIC_COMPONENTS_PINNED && (height||velocity||tilt)&&recovery_samples>=2&&recovery_samples<=100&&
        (velocity_frame==VelocityFrame::Body||velocity_frame==VelocityFrame::World)&&
        std::isfinite(world_from_local_yaw_rad)&&std::abs(world_from_local_yaw_rad)<=std::acos(-1.)&&
        std::isfinite(ground_world_z_m)&&expected_model&&observer.enabled&&observer.model&&
        observer.profile==probabilistic_observer::Profile::DeclaredSyntheticPointImuFlowRange&&
        !observer.collect_interval_endpoints&&
        (!tilt||observer.tilt99_observation)&&sameModel(*expected_model,*observer.model)&&
        sameModel(*observer.model,qualifiedSyntheticModel());
}
void SimulationAid::reset(){last_now_=last_raw_=epoch_=estimate_=0;consistent_=0;}
SimulationAid::SimulationAid(Settings settings):settings_(std::move(settings)){
    probabilistic_observer::Settings observer;observer.enabled=true;observer.tilt99_observation=true;
    observer.profile=probabilistic_observer::Profile::DeclaredSyntheticPointImuFlowRange;observer.model=settings_.expected_model;
    configured_=settings_.valid(observer);
}
void SimulationAid::reject(RobotState& est,const char* reason){
    consistent_=0;est.probabilistic_control={};est.probabilistic_control.enabled=true;
    est.probabilistic_control.reason=reason;est.valid=false;est.has_valid_flag=true;
    // Never mark statistical evidence as bounded or physically measured.
}
void SimulationAid::busUnavailable(RobotState& est){if(settings_.enabled)reject(est,"bus_unavailable");}
void SimulationAid::apply(const RobotState& raw,RobotState& est,probabilistic_observation::Snapshot o,TimePointUs now){
    if(!settings_.enabled)return;
    if(!configured_)return reject(est,"invalid_settings");
    if(o.completed_interval)return reject(est,"unsupported_interval_profile");
    if(!now.value||now.value<last_now_||raw.timestamp_us.value<last_raw_)return reject(est,"clock_reversal");
    last_now_=now.value;last_raw_=raw.timestamp_us.value;
    if(!raw.bus_ok)return reject(est,"bus_unavailable");
    if(!raw.estimation_evidence.simulated||!est.estimation_evidence.simulated)return reject(est,"not_simulated");
    if(!raw.valid||!est.valid||!est.has_body_twist_state||!raw.has_body_twist_state||!raw.sample_id||
       !raw.timestamp_us.value||raw.timestamp_us.value>now.value||raw.timestamp_us.value!=est.timestamp_us.value||
       raw.sample_id!=est.sample_id)return reject(est,"base_unavailable");
    probabilistic_observation::refresh(o,now.value);
    if(o.health!=probabilistic_observation::Health::Ready||!o.epoch||!probabilistic_observation::finite(o)||
       o.estimate_us>raw.timestamp_us.value||o.completed_us<o.estimate_us||o.completed_us-o.estimate_us>50000)
        return reject(est,"invalid_or_stale");
    if((settings_.height&&!o.height_available)||(settings_.velocity&&!o.velocity_available)||
       (settings_.tilt&&!o.tilt_available))return reject(est,"missing_selected_output");
    if(o.epoch<epoch_||(o.epoch==epoch_&&o.estimate_us<estimate_))return reject(est,"reordered_observation");
    if(o.epoch!=epoch_){epoch_=o.epoch;estimate_=0;consistent_=0;}
    if(o.estimate_us>estimate_){estimate_=o.estimate_us;if(consistent_<settings_.recovery_samples)++consistent_;}
    const auto base=est.body_twist_state;const auto raw_body=raw.body_twist_state;
    for(double v:{base.twist_pos_rad.x,base.twist_pos_rad.y,base.twist_pos_rad.z,
        base.body_trans_m.z,base.body_trans_mps.x,base.body_trans_mps.y,base.body_trans_mps.z,
        raw_body.twist_pos_rad.x,raw_body.twist_pos_rad.y,raw_body.body_trans_m.z,raw_body.body_trans_mps.x,raw_body.body_trans_mps.y})
        if(!std::isfinite(v))return reject(est,"nonfinite_base");
    auto& d=est.probabilistic_control;d={};d.enabled=true;d.epoch=o.epoch;d.estimate_us=o.estimate_us;
    d.mapped_at_us=now.value;d.expires_at_us=std::min(expiry(o.estimate_us,50000),expiry(o.imu_us,50000));
    if(settings_.height||settings_.velocity)d.expires_at_us=std::min(d.expires_at_us,expiry(o.range_us,150000));
    if(settings_.velocity)d.expires_at_us=std::min(d.expires_at_us,expiry(o.flow_us,50000));
    d.consistent_samples=consistent_;d.reason="recovering";
    d.safety_roll_abs=std::max(std::abs(base.twist_pos_rad.x),std::abs(raw_body.twist_pos_rad.x));
    d.safety_pitch_abs=std::max(std::abs(base.twist_pos_rad.y),std::abs(raw_body.twist_pos_rad.y));
    d.safety_planar_speed=std::max(std::hypot(base.body_trans_mps.x,base.body_trans_mps.y),
                                 std::hypot(raw_body.body_trans_mps.x,raw_body.body_trans_mps.y));
    d.safety_height_m=std::min(base.body_trans_m.z,raw_body.body_trans_m.z);
    if(consistent_<settings_.recovery_samples){est.valid=false;est.has_valid_flag=true;return;}
    auto& body=est.body_twist_state;
    auto world_velocity=settings_.velocity_frame==VelocityFrame::Body?
        rotation(base.twist_pos_rad)*base.body_trans_mps.raw():base.body_trans_mps.raw();
    if(settings_.height)body.body_trans_m.z=settings_.ground_world_z_m+o.mean[0];
    if(settings_.tilt){body.twist_pos_rad.x=o.tilt_rp[0];body.twist_pos_rad.y=o.tilt_rp[1];}
    if(settings_.velocity){const double c=std::cos(settings_.world_from_local_yaw_rad),s=std::sin(settings_.world_from_local_yaw_rad);
        world_velocity.x=c*o.mean[1]-s*o.mean[2];world_velocity.y=s*o.mean[1]+c*o.mean[2];}
    if(settings_.velocity||settings_.tilt){const auto mapped=settings_.velocity_frame==VelocityFrame::Body?
        rotation(body.twist_pos_rad).transpose()*world_velocity:world_velocity;
        body.body_trans_mps.x=mapped.x;body.body_trans_mps.y=mapped.y;body.body_trans_mps.z=mapped.z;}
    d.applied=true;d.height=settings_.height;d.velocity=settings_.velocity;d.tilt=settings_.tilt;
    d.reason="simulation_statistical_mean";
    if(settings_.velocity){est.estimation_evidence.planar_velocity_measured=false;
        est.estimation_evidence.planar_velocity_aided=true;}
    // Keep raw IMU/gyro, contacts, power, yaw, position XY, timestamps, sample IDs,
    // bounded-source flags and independent safety provenance unchanged. The
    // replacement velocity is explicitly aided, not a measured servo/body state.
}
} // namespace probabilistic_control
