#include "body_imu_shadow.hpp"
#include <cmath>
#include <iomanip>
#include <sstream>
namespace server_imu {
namespace {
constexpr uint64_t kAcquisitionBudgetUs=30000,kGyroAgeUs=50000;
Vec3 vector(const std::array<double,3>& x){return {x[0],x[1],x[2]};}
bool finite(const Vec3& v){return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z);}
Mat3 mount(const ShadowSettings& s){
    const auto x=vector(s.x),y=vector(s.y),z=cross(x,y);Mat3 r;
    for(int i=0;i<3;++i){r.m[i][0]=s.x[i];r.m[i][1]=s.y[i];}
    r.m[0][2]=z.x;r.m[1][2]=z.y;r.m[2][2]=z.z;return r;
}
EulerAnglesRad3 mappedOrientation(const hexapod_bridge::body_imu::Channel& q,const Mat3& body_from_sensor){
    double norm=0;for(int i=0;i<4;++i)norm+=q.values[i]*q.values[i];norm=std::sqrt(norm);
    const double w=q.values[0]/norm,x=q.values[1]/norm,y=q.values[2]/norm,z=q.values[3]/norm;
    Mat3 sensor;
    sensor.m[0][0]=1-2*(y*y+z*z);sensor.m[0][1]=2*(x*y-z*w);sensor.m[0][2]=2*(x*z+y*w);
    sensor.m[1][0]=2*(x*y+z*w);sensor.m[1][1]=1-2*(x*x+z*z);sensor.m[1][2]=2*(y*z-x*w);
    sensor.m[2][0]=2*(x*z-y*w);sensor.m[2][1]=2*(y*z+x*w);sensor.m[2][2]=1-2*(x*x+y*y);
    const auto r=sensor*body_from_sensor.transpose();
    return {std::atan2(r.m[2][1],r.m[2][2]),std::asin(std::clamp(-r.m[2][0],-1.0,1.0)),0};
}
}
bool ShadowSettings::valid()const{
    if(!enabled)return !position_enabled;
    if(!mount_confirmed||!quaternion_model_confirmed||!bias_set||!std::isfinite(gyro_std_radps)||gyro_std_radps<.001||gyro_std_radps>.1)return false;
    double xx=0,yy=0,xy=0;
    for(size_t i=0;i<3;++i){
        if(!std::isfinite(x[i])||!std::isfinite(y[i])||!std::isfinite(gyro_bias_body_radps[i])||std::abs(gyro_bias_body_radps[i])>.1)return false;
        xx+=x[i]*x[i];yy+=y[i]*y[i];xy+=x[i]*y[i];
    }
    return std::abs(xx-1)<1e-6&&std::abs(yy-1)<1e-6&&std::abs(xy)<1e-6;
}
void BodyShadow::reset(){
    diagnostic_={};stream_={};raw_sequence_=gyro_time_=last_now_=0;initial_samples_=0;initialized_=position_active_=sample_ready_=false;
    orientation_={};initial_orientation_={};position_time_=0;segment_=0;position_=previous_velocity_={};
}
bool BodyShadow::prepare(const RobotState& raw,const RobotState& base,const hexapod_bridge::body_imu::View& view,
                         RobotMode mode,TimePointUs now,RobotState& copy,RobotState& estimate){
    namespace i=hexapod_bridge::body_imu;
    diagnostic_={};diagnostic_.enabled=settings_.enabled;diagnostic_.position_enabled=settings_.position_enabled;
    diagnostic_.gyro_std_radps=settings_.gyro_std_radps;diagnostic_.recorded=view.sample.recorded;
    sample_ready_=false;copy=raw;estimate=base;copy.has_imu=false;copy.imu={};
    auto reject=[&](const char* reason){
        diagnostic_.reason=reason;initialized_=false;initial_samples_=0;gyro_time_=0;position_active_=false;return false;
    };
    if(!settings_.enabled)return false;
    if(!settings_.valid())return reject("invalid_configuration");
    if(!raw.bus_ok||!base.bus_ok||!base.valid||(!raw.valid&&raw.has_valid_flag)||!base.has_body_twist_state||
       !raw.timestamp_us.value||now.value<raw.timestamp_us.value||now.value-raw.timestamp_us.value>100000||
       !finite(base.body_twist_state.body_trans_m.raw())||!finite(base.body_twist_state.body_trans_mps.raw()))return reject("invalid_robot_state");
    if(last_now_&&now.value<=last_now_){last_now_=now.value;return reject("time_reversed");}
    last_now_=now.value;
    if(mode!=RobotMode::STAND&&mode!=RobotMode::WALK)return reject("unsupported_mode");
    if(!view.peer_authenticated||!i::valid(view.sample)||view.health!="fresh_unqualified"||!view.fresh[0]||!view.age_upper_us[0])return reject("imu_unavailable");
    const uint64_t age=*view.age_upper_us[0]+kAcquisitionBudgetUs;
    diagnostic_.gyro_age_upper_us=age;diagnostic_.raw_sequence=view.sample.channel_sequence[0];
    if(age>kGyroAgeUs||now.value<age)return reject("imu_timing_unqualified");
    const auto channel=i::decode_channel(view.sample.wire[0],0);if(!channel.valid)return reject("invalid_raw_channel");
    const Mat3 r=mount(settings_);
    const Vec3 gyro=r*Vec3{channel.values[3],channel.values[4],channel.values[5]}-vector(settings_.gyro_bias_body_radps);
    const Vec3 force=r*Vec3{channel.values[0],channel.values[1],channel.values[2]};
    diagnostic_.gyro_body_radps=gyro;diagnostic_.specific_force_body_mps2=force;
    if(!finite(gyro)||!finite(force)||vecNorm(gyro)>.5)return reject("gyro_motion_limit");
    if(view.sample.stream!=stream_){
        stream_=view.sample.stream;raw_sequence_=gyro_time_=0;initial_samples_=0;initialized_=false;position_active_=false;
    }
    if(view.sample.channel_sequence[0]<raw_sequence_)return reject("identity_reversed");
    const auto time=now.value-age;
    if(view.sample.channel_sequence[0]>raw_sequence_){
        raw_sequence_=view.sample.channel_sequence[0];
        if(!initialized_){
            if(!view.fresh[1]||!view.age_upper_us[1]||*view.age_upper_us[1]+kAcquisitionBudgetUs>kGyroAgeUs||
               std::abs(double(*view.age_upper_us[1])-double(*view.age_upper_us[0]))>25000)return reject("initial_attitude_unavailable");
            const auto q=i::decode_channel(view.sample.wire[1],1);
            if(!q.valid)return reject("invalid_quaternion");
            int support=0;for(size_t j=0;j<raw.foot_contacts.size();++j)
                if(raw.foot_contacts[j]&&base.foot_contacts[j]&&base.foot_contact_fusion[j].phase==ContactPhase::ConfirmedStance&&base.foot_contact_fusion[j].confidence>=.8f)++support;
            if(mode!=RobotMode::STAND||support<3||vecNorm(gyro)>.05||std::abs(vecNorm(force)-9.80665)>1)
                return reject("initial_alignment_not_stable");
            const auto angles=mappedOrientation(q,r);
            if(std::abs(angles.x)>.35||std::abs(angles.y)>.35)return reject("initial_tilt_limit");
            const Mat3 attitude=Mat3::rotY(angles.y)*Mat3::rotX(angles.x);
            if(vecNorm(force-attitude.transpose()*Vec3{0,0,9.80665})>1)return reject("gravity_frame_disagreement");
            if(initial_samples_&&vecNorm(angles.raw()-initial_orientation_)>.03)initial_samples_=0;
            initial_orientation_=angles.raw();orientation_=angles;gyro_time_=time;
            initial_samples_=std::min<uint32_t>(3,initial_samples_+1);diagnostic_.initial_samples=initial_samples_;
            if(initial_samples_<3){diagnostic_.reason="warming_up";return false;}
            initialized_=true;
        }else{
            if(time<=gyro_time_||time-gyro_time_>50000)return reject("gyro_time_ambiguous");
            orientation_=integrateBodyAngularRate(orientation_,AngularVelocityRadPerSec3{gyro},(time-gyro_time_)*1e-6);
            gyro_time_=time;
        }
    }
    if(!initialized_){diagnostic_.reason="warming_up";return false;}
    // Duplicate receipts never reintegrate gyro or renew its sample timestamp.
    if(now.value<gyro_time_||now.value-gyro_time_>kGyroAgeUs)return reject("imu_timing_unqualified");
    copy.has_imu=copy.imu.valid=true;copy.imu.timestamp_us={gyro_time_};copy.imu.gyro_radps=AngularVelocityRadPerSec3{gyro};copy.imu.accel_mps2=force;
    copy.imu.source=view.sample.recorded?ImuSourceKind::Recorded:ImuSourceKind::PhysicalUnqualified;
    estimate.body_twist_state.twist_pos_rad=orientation_;estimate.body_twist_state.twist_vel_radps=AngularVelocityRadPerSec3{gyro};
    diagnostic_.accepted=diagnostic_.attitude_available=true;diagnostic_.relative_orientation_rad=orientation_.raw();
    diagnostic_.timestamp_us=gyro_time_;diagnostic_.initial_samples=initial_samples_;diagnostic_.reason="accepted_shadow_only";
    sample_ready_=true;return true;
}
void BodyShadow::finish(const RobotState& candidate,RobotState& publication){
    if(settings_.position_enabled&&sample_ready_&&candidate.flow_velocity_aid.enabled&&
       candidate.flow_velocity_aid.shadow&&!candidate.flow_velocity_aid.applied&&candidate.flow_velocity_aid.accepted){
        const Vec3 velocity=candidate.body_twist_state.body_trans_mps.raw()+candidate.flow_velocity_aid.correction_world_mps;
        const auto time=candidate.timestamp_us.value;
        if(finite(velocity)&&std::hypot(velocity.x,velocity.y)<=.5){
            if(position_active_&&time==position_time_){
                // Repeated robot state cannot integrate motion or start a segment.
                diagnostic_.position_available=true;diagnostic_.relative_position_m=position_;diagnostic_.velocity_world_mps=previous_velocity_;
                diagnostic_.segment=segment_;publication.body_imu_shadow=diagnostic_;return;
            }
            if(!position_active_||time<position_time_||time-position_time_>50000){
                ++segment_;position_={};position_active_=true;
            }else position_=position_+(velocity+previous_velocity_)*(.5*(time-position_time_)*1e-6);
            position_.z=0;previous_velocity_=velocity;position_time_=time;
            diagnostic_.position_available=true;diagnostic_.relative_position_m=position_;diagnostic_.velocity_world_mps=velocity;
        }else position_active_=false;
    }else position_active_=false;
    diagnostic_.segment=segment_;publication.body_imu_shadow=diagnostic_;
}
void BodyShadow::busUnavailable(RobotState& publication){
    const auto next_segment=segment_+1;
    reset();segment_=next_segment;publication.body_imu_shadow={};publication.body_imu_shadow.enabled=settings_.enabled;
    publication.body_imu_shadow.segment=segment_;
    publication.body_imu_shadow.position_enabled=settings_.position_enabled;publication.body_imu_shadow.reason="bus_unavailable";
}
std::string bodyShadowJson(const RobotState::BodyImuShadowDiagnostics& d){
    std::ostringstream o;o<<std::setprecision(12);
    o<<"{\"schema_version\":1,\"enabled\":"<<(d.enabled?"true":"false")<<",\"shadow_only\":true,\"qualified_for_control\":false,\"timing_qualified\":false"
        <<",\"absolute_heading_available\":false,\"navigation_authority\":false,\"full_state_covariance_available\":false"
        <<",\"timestamp_basis\":\"receipt_lower_bound_with_assumed_acquisition_budget\",\"assumed_acquisition_budget_us\":30000"
        <<",\"accepted\":"<<(d.accepted?"true":"false")<<",\"reason\":\""<<d.reason<<"\",\"recorded\":"<<(d.recorded?"true":"false")
        <<",\"raw_sequence\":"<<d.raw_sequence<<",\"gyro_age_upper_us\":"<<d.gyro_age_upper_us<<",\"sample_timestamp_us\":"<<d.timestamp_us
        <<",\"initial_samples\":"<<d.initial_samples<<",\"attitude_available\":"<<(d.attitude_available?"true":"false")
        <<",\"relative_position_enabled\":"<<(d.position_enabled?"true":"false")<<",\"relative_position_available\":"<<(d.position_available?"true":"false")
        <<",\"position_segment\":"<<d.segment<<",\"gyro_std_radps\":"<<d.gyro_std_radps;
    auto vector=[&](const char* name,const Vec3& v){o<<",\""<<name<<"\":["<<v.x<<','<<v.y<<','<<v.z<<']';};
    vector("gyro_body_radps",d.gyro_body_radps);vector("specific_force_body_mps2",d.specific_force_body_mps2);
    vector("relative_orientation_rad",d.relative_orientation_rad);vector("relative_position_m",d.relative_position_m);vector("velocity_world_mps",d.velocity_world_mps);
    o<<'}';return o.str();
}
}
