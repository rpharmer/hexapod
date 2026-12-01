#include "native_completed_control_aid.hpp"
#include <algorithm>

namespace native_completed_state {
namespace {
constexpr const char* Policy="native_coherent_completed_state_v1";
uint64_t expires(uint64_t time,uint64_t age){
    return time>UINT64_MAX-age?UINT64_MAX:time+age;
}
Mat3 rotation(const EulerAnglesRad3& a){return Mat3::rotZ(a.z)*Mat3::rotY(a.y)*Mat3::rotX(a.x);}
}
bool Settings::valid(const probabilistic_observer::Settings& observer)const{
    if(!enabled)return true;
    if(!NATIVE_COMPLETED_COMPONENTS_PINNED||!observer.enabled||!observer.model||
       observer.profile!=probabilistic_observer::Profile::DeclaredSyntheticCompletedInterval||
       observer.collect_interval_endpoints||!observer.tilt99_observation)return false;
    auto expected=probabilistic_control::qualifiedSyntheticModel();expected.gravity=9.81;
    const auto& m=*observer.model;
    return m.gravity==expected.gravity&&m.range_sd==expected.range_sd&&m.range_bias_sd==expected.range_bias_sd&&
        m.flow_sd==expected.flow_sd&&m.accel_process_density==expected.accel_process_density&&
        m.camera==expected.camera&&m.sonar==expected.sonar&&m.persistent_sd==expected.persistent_sd&&m.white==expected.white;
}
void SimulationAid::reset(){cache_=BaseCache{};source_={};last_now_=last_query_=0;consistent_=0;}
void SimulationAid::reject(RobotState& est,const char* reason){
    consistent_=0;est.probabilistic_control={};auto& d=est.probabilistic_control;
    d.enabled=d.completed_delayed_state=true;d.policy=Policy;
    d.native_simulation_bundle=settings_.timing!=Timing::RealtimeExact;
    d.native_timing_policy=timingName(settings_.timing);
    d.component_evidence="native_gait_demand_200_20261106_marginals_integration_unqualified";
    d.reason=reason;est.valid=false;est.has_valid_flag=true;
}
void SimulationAid::busUnavailable(RobotState& est){
    if(!settings_.enabled)return;
    cache_.clear();reject(est,"bus_unavailable"); // No timestamp/sample renewal.
}
void SimulationAid::apply(const RobotState& raw,RobotState& est,probabilistic_observation::Snapshot o,
    const probabilistic_observer::PhysicsIntervalInputSource::Stats& stats,uint64_t domain,TimePointUs now){
    if(!settings_.enabled)return;
    if(!NATIVE_COMPLETED_COMPONENTS_PINNED)return reject(est,"changed_component_evidence");
    if(!now.value||now.value<last_now_){cache_.clear();return reject(est,"clock_reversal");}
    last_now_=now.value;
    const SourceIdentity identity{stats.epoch,domain,stats.native_generation,stats.native_boot};
    if(!stats.native_available||!identity.valid()||!std::isfinite(stats.initial_heading_rad)){
        cache_.clear();return reject(est,"native_source_unavailable");
    }
    if(identity!=source_){
        if(!cache_.begin(identity))return reject(est,"requires_new_source_epoch");
        source_=identity;last_query_=0;consistent_=0;
    }
    if(!raw.bus_ok||!raw.valid||!raw.estimation_evidence.simulated||!raw.has_body_twist_state||
       raw.sample_id!=est.sample_id||raw.timestamp_us.value!=est.timestamp_us.value||
       raw.timestamp_us.isZero()||raw.timestamp_us.value>now.value||now.value-raw.timestamp_us.value>BaseCache::MaximumAgeUs){
        cache_.clear();return reject(est,"base_or_bus_unavailable");
    }
    if(cache_.store(identity,est)==BaseCache::Store::Rejected)return reject(est,"invalid_completed_base");
    probabilistic_observation::refresh(o,now.value);
    if(!o.completed_interval||!o.completed_at_query||o.collection_allowance_us||o.data_ready_us||o.max_assimilated_end_us||
       o.clock_domain!=domain||o.epoch!=identity.epoch||!o.query_us||o.query_us!=o.estimate_us||
       o.query_us>raw.timestamp_us.value||o.completed_us<o.query_us||o.completed_us>now.value||
       o.query_us>stats.last_complete_us||stats.last_complete_us!=raw.timestamp_us.value||
       stats.last_delivered_us>now.value||!o.input_revision||
       o.health!=probabilistic_observation::Health::Ready||!probabilistic_observation::finite(o)||
       !o.height_available||!o.velocity_available||!o.tilt_available)
        return reject(est,"missing_or_invalid_completed_state");
    if(now.value-o.query_us>BaseCache::MaximumAgeUs)return reject(est,"completed_deadline_miss");
    if(o.query_us<last_query_)return reject(est,"reordered_completed_state");
    const auto cached=cache_.find(identity,o.query_us,now.value);
    if(!cached)return reject(est,"missing_completed_base_state");
    if(o.query_us>last_query_){last_query_=o.query_us;consistent_=std::min(3u,consistent_+1);}
    if(consistent_<3){
        const auto count=consistent_;reject(est,"completed_state_warmup");consistent_=count;
        est.probabilistic_control.consistent_samples=count;return;
    }
    const auto& current=raw.body_twist_state;
    for(double x:{current.twist_pos_rad.x,current.twist_pos_rad.y,current.body_trans_m.z,
                  current.body_trans_mps.x,current.body_trans_mps.y,current.body_trans_mps.z})
        if(!std::isfinite(x))return reject(est,"nonfinite_current_safety");
    const auto deadline=std::min({expires(o.query_us,BaseCache::MaximumAgeUs),expires(o.imu_us,50000),
                                expires(o.range_us,150000),expires(o.flow_us,50000)});
    // Restore ALL kinematic fields at the query; only the independent current
    // raw IMU is overlaid. No latest joints/XY/heading on a delayed posterior.
    est=*cached;est.imu=raw.imu;est.has_imu=raw.has_imu;
    auto& d=est.probabilistic_control;d={};d.enabled=d.completed_delayed_state=true;
    d.native_simulation_bundle=settings_.timing!=Timing::RealtimeExact;
    d.native_timing_policy=timingName(settings_.timing);
    d.policy=Policy;d.component_evidence="native_gait_demand_200_20261106_marginals_integration_unqualified";
    d.epoch=identity.epoch;d.estimate_us=o.query_us;d.mapped_at_us=now.value;d.expires_at_us=deadline;
    d.consistent_samples=consistent_;
    auto& body=est.body_twist_state;
    d.safety_roll_abs=std::max(std::abs(current.twist_pos_rad.x),std::abs(body.twist_pos_rad.x));
    d.safety_pitch_abs=std::max(std::abs(current.twist_pos_rad.y),std::abs(body.twist_pos_rad.y));
    d.safety_height_m=std::min(current.body_trans_m.z,body.body_trans_m.z);
    d.safety_planar_speed=std::max(std::hypot(current.body_trans_mps.x,current.body_trans_mps.y),
                                 std::hypot(body.body_trans_mps.x,body.body_trans_mps.y));
    auto world=rotation(body.twist_pos_rad)*body.body_trans_mps.raw();
    body.body_trans_m.z=o.mean[0];body.twist_pos_rad.x=o.tilt_rp[0];body.twist_pos_rad.y=o.tilt_rp[1];
    const double c=std::cos(stats.initial_heading_rad),s=std::sin(stats.initial_heading_rad);
    world.x=c*o.mean[1]-s*o.mean[2];world.y=s*o.mean[1]+c*o.mean[2];
    const auto mapped=rotation(body.twist_pos_rad).transpose()*world;
    body.body_trans_mps=VelocityMps3{mapped.x,mapped.y,mapped.z};
    est.estimation_evidence.planar_velocity_measured=false;est.estimation_evidence.planar_velocity_aided=true;
    d.height=d.velocity=d.tilt=d.applied=true;d.reason="experimental_native_completed_feedback";
}
} // namespace native_completed_state
