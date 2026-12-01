#include "flow_velocity_aid.hpp"
#include "sonar_height_aid.hpp"
#include "geometry_config.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
namespace server_flow {
namespace {
constexpr uint64_t kStateAge=100000,kFlowAge=100000,kGyroAge=50000,kHistoryUs=500000,kPhysicalBudget=30000;
constexpr double kMaxCorrection=.20,kCorrectionRate=1.0,kMaxVelocity=.5,kMaxGyro=.5,kMaxSpan=.04,kMaxInnovation=.30;
bool finite(const Vec3& v){return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z);}
double dot(const Vec3& a,const Vec3& b){return a.x*b.x+a.y*b.y+a.z*b.z;}
Vec3 vector(const std::array<double,3>& v){return {v[0],v[1],v[2]};}
Mat3 rotation(const Vec3& v){BodyPose p;p.roll=AngleRad{v.x};p.pitch=AngleRad{v.y};p.yaw=AngleRad{v.z};return p.rotationBodyToWorld();}
double planar(const Vec3& v){return std::hypot(v.x,v.y);}
}
bool VelocityAidSettings::valid()const{
    if(!enabled)return !apply_to_estimate;
    if(!calibration_confirmed||!ground_reference_set||!rotation_model_confirmed||
       !std::isfinite(ground_z_m)||std::abs(ground_z_m)>10||!std::isfinite(range_offset_m)||std::abs(range_offset_m)>.10||
       minimum_quality<1)return false;
    for(double value:scale)if(!std::isfinite(value)||std::abs(value)<.25||std::abs(value)>4)return false;
    return std::isfinite(flow_std_at_1m_mps)&&flow_std_at_1m_mps>=.001&&flow_std_at_1m_mps<=.2&&
        std::isfinite(height_std_m)&&height_std_m>=.001&&height_std_m<=.1&&
        std::isfinite(gyro_std_radps)&&gyro_std_radps>=.001&&gyro_std_radps<=.1&&
        std::isfinite(base_std_mps)&&base_std_mps>=.02&&base_std_mps<=.3;
}
void VelocityAid::reset(){
    history_.clear();last_now_={};last_raw_time_=last_flow_=last_sensor_time_=0;stream_={};
    consistent_=0;last_innovation_=error_=output_={};last_mode_=RobotMode::SAFE_IDLE;
    const double variance=std::isfinite(settings_.base_std_mps)?settings_.base_std_mps*settings_.base_std_mps:.01;
    covariance_={variance,0,variance};cached_good_=false;cached_={};accepted_updates_=rejected_updates_=0;
}
bool VelocityAid::measure(const hexapod_bridge::flow::View& v,uint64_t now,
                         Vec3& innovation,Cov& noise,RobotState::FlowVelocityAidDiagnostics& d){
    namespace f=hexapod_bridge::flow;
    const auto age=*v.flow_age_upper_us+(v.simulated?0:kPhysicalBudget);
    d.reason="motion_history_unavailable";
    if(now<age||history_.empty()||history_.front().time>now-age)return false;
    const auto beam=vector(f::beam(v.mount)),x=vector(v.mount.x),y=vector(v.mount.y),mount=vector(v.mount.position_m);
    const double normalized_x=v.sample.raw_x*settings_.scale[0]/100,normalized_y=v.sample.raw_y*settings_.scale[1]/100;
    Vec3 lo{1e10,1e10,0},hi{-1e10,-1e10,0};
    double rxx=0,rxy=0,ryy=0;
    for(size_t i=0;i<history_.size();++i){
        const auto& p=history_[i];
        if(i+1<history_.size()&&history_[i+1].time<now-age)continue;
        if(!p.safe){d.reason="motion_history_unsafe";return false;}
        if(p.support<3){d.reason="motion_history_unsupported";return false;}
        const auto r=rotation(p.orientation);
        const auto world_x=r*x,world_y=r*y,world_beam=r*beam;
        if(world_beam.z>-std::cos(.35)){d.reason="beam_not_downward";return false;}
        const double height=(p.position.z+(r*mount).z-settings_.ground_z_m)/(-world_beam.z);
        if(!std::isfinite(height)||height<.08||height>6){d.reason="height_unavailable";return false;}
        const double residual=v.sample.distance_m+settings_.range_offset_m-height;
        d.range_residual_m=residual;
        if(std::abs(residual)>std::max(.03,3*settings_.height_std_m)){d.reason="range_plane_disagreement";return false;}
        if(p.leg_return>=0&&p.leg_return<=height+.03){d.reason="predicted_leg_obstruction";return false;}
        // Same declared model as ideal simulator. Physical model/signs require
        // independent qualification; never subtract the synthetic contact gyro.
        const Vec3 image_rotation=cross(p.gyro,beam),lever=cross(p.gyro,mount);
        const double sx=height*(normalized_x-dot(image_rotation,x))-dot(lever,x);
        const double sy=height*(normalized_y-dot(image_rotation,y))-dot(lever,y);
        const double det=world_x.x*world_y.y-world_x.y*world_y.x;
        if(!std::isfinite(det)||std::abs(det)<.8){d.reason="projection_singular";return false;}
        const double a=world_y.y/det,b=-world_x.y/det,c=-world_y.x/det,e=world_x.x/det;
        const double ux=sx-world_x.z*p.velocity.z,uy=sy-world_y.z*p.velocity.z;
        const Vec3 measured{a*ux+b*uy,c*ux+e*uy,p.velocity.z};
        if(!finite(measured)||planar(measured)>kMaxVelocity){d.reason="velocity_limit";return false;}
        const Vec3 value=measured-p.velocity;
        lo.x=std::min(lo.x,value.x);lo.y=std::min(lo.y,value.y);
        hi.x=std::max(hi.x,value.x);hi.y=std::max(hi.y,value.y);
        const double common=height*height*(settings_.flow_std_at_1m_mps*settings_.flow_std_at_1m_mps+
            settings_.gyro_std_radps*settings_.gyro_std_radps)+std::pow(vecNorm(mount)*settings_.gyro_std_radps,2);
        const double vx=common+std::pow((normalized_x-dot(image_rotation,x))*settings_.height_std_m,2);
        const double vy=common+std::pow((normalized_y-dot(image_rotation,y))*settings_.height_std_m,2);
        rxx=std::max(rxx,a*a*vx+b*b*vy);ryy=std::max(ryy,c*c*vx+e*e*vy);
        // Keep conservative positive diagonal covariance; off-diagonal
        // projection correlation is included in the diagonal via its magnitude.
        rxy=std::max(rxy,std::abs(a*c*vx+b*e*vy));
        d.height_scale_m=height;
    }
    if(!finite(lo)||!finite(hi)||lo.x>hi.x||lo.y>hi.y)return false;
    const double tail=(now-history_.back().time)*1e-6;
    // Missing tail is not an invented gyro/flow acquisition timestamp.
    const double pad=2*tail;lo.x-=pad;lo.y-=pad;hi.x+=pad;hi.y+=pad;
    d.temporal_span_mps=std::hypot(hi.x-lo.x,hi.y-lo.y);
    if(d.temporal_span_mps>kMaxSpan){d.reason="motion_time_ambiguous";return false;}
    innovation={(lo.x+hi.x)*.5,(lo.y+hi.y)*.5,0};
    if(planar(innovation)>kMaxInnovation){d.reason="innovation_limit";return false;}
    noise={std::max(1e-6,rxx+rxy+std::pow(hi.x-lo.x,2)/12),0,
           std::max(1e-6,ryy+rxy+std::pow(hi.y-lo.y,2)/12)};
    d.innovation_world_mps=innovation;d.measurement_variance_mps2={noise.xx,noise.yy};
    return true;
}
bool VelocityAid::correct(const Vec3& z,const Cov& n,RobotState::FlowVelocityAidDiagnostics& d){
    const double sx=covariance_.xx+n.xx,sy=covariance_.yy+n.yy,sxy=covariance_.xy;
    const double det=sx*sy-sxy*sxy;
    if(!std::isfinite(det)||det<=1e-15){d.reason="covariance_invalid";return false;}
    const auto residual=z-error_;
    d.normalized_innovation_squared=(sy*residual.x*residual.x-2*sxy*residual.x*residual.y+sx*residual.y*residual.y)/det;
    if(!std::isfinite(d.normalized_innovation_squared)||d.normalized_innovation_squared>9.21){
        d.reason="innovation_outlier";return false;
    }
    const double k00=(covariance_.xx*sy-covariance_.xy*sxy)/det;
    const double k01=(-covariance_.xx*sxy+covariance_.xy*sx)/det;
    const double k10=(covariance_.xy*sy-covariance_.yy*sxy)/det;
    const double k11=(-covariance_.xy*sxy+covariance_.yy*sx)/det;
    error_.x+=k00*residual.x+k01*residual.y;error_.y+=k10*residual.x+k11*residual.y;
    const double length=planar(error_);if(length>kMaxCorrection)error_=error_*(kMaxCorrection/length);
    // Joseph update for this conditional two-state correction covariance.
    const double a=1-k00,b=-k01,c=-k10,e=1-k11;
    const auto p=covariance_;
    covariance_.xx=a*a*p.xx+2*a*b*p.xy+b*b*p.yy+k00*k00*n.xx+k01*k01*n.yy;
    covariance_.xy=a*c*p.xx+(a*e+b*c)*p.xy+b*e*p.yy+k00*k10*n.xx+k01*k11*n.yy;
    covariance_.yy=c*c*p.xx+2*c*e*p.xy+e*e*p.yy+k10*k10*n.xx+k11*k11*n.yy;
    if(!std::isfinite(covariance_.xx)||!std::isfinite(covariance_.xy)||!std::isfinite(covariance_.yy)||
       covariance_.xx<0||covariance_.yy<0||covariance_.xx*covariance_.yy-covariance_.xy*covariance_.xy< -1e-12){
        error_={};covariance_={.01,0,.01};d.reason="covariance_invalid";return false;
    }
    return true;
}
void VelocityAid::apply(const RobotState& raw,RobotState& est,const hexapod_bridge::flow::View& v,RobotMode mode,TimePointUs now){
    namespace f=hexapod_bridge::flow;
    auto& d=est.flow_velocity_aid;d={};d.enabled=settings_.enabled;d.shadow=!settings_.apply_to_estimate;
    if(!settings_.enabled)return;
    d.reason="invalid_configuration";
    if(!settings_.valid()){reset();return;}
    if(settings_.apply_to_estimate&&!v.simulated){
        reset();d.reason="physical_activation_deferred";return;
    }
    const bool continuous=last_now_.value&&now.value>last_now_.value&&now.value-last_now_.value<=100000;
    const double dt=continuous?(now.value-last_now_.value)*1e-6:0;
    if(!continuous)reset();
    last_now_=now;
    d.reason="invalid_state";
    if(!raw.bus_ok||!est.bus_ok||!est.valid||!est.has_body_twist_state||(!raw.valid&&raw.has_valid_flag)||
       !raw.timestamp_us.value||now.value<raw.timestamp_us.value||now.value-raw.timestamp_us.value>kStateAge||
       !finite(est.body_twist_state.body_trans_m.raw())||!finite(est.body_twist_state.body_trans_mps.raw())||
       !finite(est.body_twist_state.twist_pos_rad.raw())){
        reset();return;
    }
    bool eligible=continuous;
    if(!continuous)d.reason="timing_reset";
    if(mode!=last_mode_){consistent_=0;cached_good_=false;last_flow_=v.sample.flow_sequence;}
    last_mode_=mode;
    if(eligible&&mode!=RobotMode::STAND&&mode!=RobotMode::WALK){eligible=false;d.reason="unsupported_mode";}
    int support=0;
    for(size_t i=0;i<raw.foot_contacts.size();++i)
        if(raw.foot_contacts[i]&&est.foot_contacts[i]&&est.foot_contact_fusion[i].phase==ContactPhase::ConfirmedStance&&
           est.foot_contact_fusion[i].confidence>=.8f)++support;
    d.support_count=support;
    const bool independent=raw.has_imu&&raw.imu.valid&&
        (v.simulated?raw.imu.source==ImuSourceKind::PhysicsSimulation:
            (raw.imu.source==ImuSourceKind::PhysicalUnqualified||(!settings_.apply_to_estimate&&raw.imu.source==ImuSourceKind::Recorded)));
    const bool gyro_fresh=independent&&raw.imu.timestamp_us.value&&now.value>=raw.imu.timestamp_us.value&&
        now.value-raw.imu.timestamp_us.value<=kGyroAge&&finite(raw.imu.gyro_radps.raw());
    d.independent_gyro=gyro_fresh;d.gyro_source=raw.imu.source;
    const bool safe=gyro_fresh&&vecNorm(raw.imu.gyro_radps.raw())<=kMaxGyro&&
        planar(est.body_twist_state.body_trans_mps.raw())<=kMaxVelocity;
    if(eligible&&!gyro_fresh){eligible=false;d.reason="independent_body_gyro_unavailable";}
    if(eligible&&!safe){eligible=false;d.reason="motion_limit";}
    double leg=-1;
    if(v.mount.configured&&f::valid_mount(v.mount)){
        hexapod_bridge::sonar::Mount mount;mount.configured=true;mount.position_m=v.mount.position_m;mount.beam_axis=f::beam(v.mount);
        leg=server_sonar::predictedLegReturn(raw,mount,geometry_config::activeHexapodGeometry());
    }
    if(raw.timestamp_us.value<last_raw_time_){reset();d.reason="robot_time_reversed";return;}
    if(continuous&&raw.timestamp_us.value>last_raw_time_){
        covariance_.xx+=.0004*dt;covariance_.yy+=.0004*dt;
    }
    if(raw.timestamp_us.value==last_raw_time_&&eligible){eligible=false;d.reason="waiting_for_robot_state";}
    else {
        history_.push_back({raw.timestamp_us.value,est.body_twist_state.body_trans_m.raw(),est.body_twist_state.body_trans_mps.raw(),
            est.body_twist_state.twist_pos_rad.raw(),raw.imu.gyro_radps.raw(),support,safe,leg});
        last_raw_time_=raw.timestamp_us.value;
    }
    while(history_.size()>512||(history_.size()>1&&now.value-history_.front().time>kHistoryUs))history_.pop_front();
    d.history_samples=history_.size();
    if(eligible&&support<3){eligible=false;d.reason="insufficient_contact";}
    if(eligible&&(!v.mount.configured||!f::valid_mount(v.mount))){eligible=false;d.reason="invalid_mount";}
    if(eligible&&(!f::valid(v.sample)||v.health!="fresh_unqualified"||!v.flow_fresh||!v.range_fresh||
       !v.flow_age_upper_us||!v.range_age_upper_us||*v.flow_age_upper_us>kFlowAge||*v.range_age_upper_us>kFlowAge)){
        eligible=false;d.reason="stale_or_faulted";
    }
    if(eligible&&v.sample.protocol!=(v.simulated?f::Protocol::IdealSim:f::Protocol::Micolink)){
        eligible=false;d.reason="protocol_units_unverified";
    }
    if(eligible&&v.sample.quality<settings_.minimum_quality){eligible=false;d.reason="quality_rejected";}
    if(eligible&&(v.sample.distance_m<.02||v.sample.distance_m>6||v.sample.flow_status==255)){
        eligible=false;d.reason="range_or_surface_rejected";
    }
    const auto axis=rotation(est.body_twist_state.twist_pos_rad.raw())*vector(f::beam(v.mount));
    if(eligible&&axis.z>-std::cos(.35)){eligible=false;d.reason="beam_not_downward";}
    if(eligible&&leg>=0&&leg<=v.sample.distance_m+settings_.range_offset_m+.03){
        eligible=false;d.reason="predicted_leg_obstruction";
    }
    bool new_flow=false;
    if(eligible){
        if(v.sample.stream!=stream_){
            stream_=v.sample.stream;last_flow_=0;consistent_=0;cached_good_=false;last_sensor_time_=0;
            error_={};covariance_={settings_.base_std_mps*settings_.base_std_mps,0,settings_.base_std_mps*settings_.base_std_mps};
        }
        if(v.sample.flow_sequence<last_flow_){eligible=false;d.reason="flow_identity_reversed";}
        else new_flow=v.sample.flow_sequence>last_flow_;
    }
    if(eligible&&new_flow){
        last_flow_=v.sample.flow_sequence;
        if(v.sample.has_sensor_time&&last_sensor_time_&&v.sample.sensor_ms<=last_sensor_time_){
            eligible=false;d.reason="flow_time_reversed";
        }
        last_sensor_time_=v.sample.sensor_ms;
        Vec3 innovation;Cov noise;
        if(eligible)eligible=measure(v,now.value,innovation,noise,d);
        if(eligible){
            if(consistent_&&planar(innovation-last_innovation_)>.05)consistent_=0;
            last_innovation_=innovation;consistent_=std::min<uint32_t>(3,consistent_+1);
            if(consistent_<3){d.reason="warming_up";cached_good_=false;}
            else {
                eligible=correct(innovation,noise,d);
                if(eligible){++accepted_updates_;d.measurement_update=true;d.reason="accepted";cached_good_=true;cached_=d;}
            }
        }
        if(!eligible){++rejected_updates_;cached_good_=false;consistent_=0;}
    }else if(eligible&&cached_good_){
        const auto support_count=d.support_count,history_count=d.history_samples;
        d=cached_;d.measurement_update=false;d.support_count=support_count;d.history_samples=history_count;
    }else if(eligible)d.reason="warming_up";
    if(!eligible){
        cached_good_=false;consistent_=0;
        error_={};covariance_={settings_.base_std_mps*settings_.base_std_mps,0,settings_.base_std_mps*settings_.base_std_mps};
    }
    d.accepted=eligible&&cached_good_;
    const Vec3 desired=d.accepted?error_:Vec3{};
    Vec3 step=desired-output_;const double length=planar(step),maximum=kCorrectionRate*dt;
    if(length>maximum&&length>0)step=step*(maximum/length);
    output_=output_+step;output_.z=0;
    d.correction_world_mps=output_;d.covariance_diagonal_mps2={covariance_.xx,covariance_.yy};
    d.covariance_xy_mps2=covariance_.xy;
    d.flow_sequence=v.sample.flow_sequence;d.distinct_consistent_samples=consistent_;
    d.accepted_updates=accepted_updates_;d.rejected_updates=rejected_updates_;
    if(settings_.apply_to_estimate){
        est.body_twist_state.body_trans_mps.x+=output_.x;est.body_twist_state.body_trans_mps.y+=output_.y;
        d.applied=planar(output_)>1e-12;
        est.estimation_evidence.planar_velocity_aided=d.accepted;
    }
}
std::string velocityAidJson(const RobotState::FlowVelocityAidDiagnostics& d){
    std::ostringstream o;o<<std::setprecision(12);
    o<<"{\"schema_version\":1,\"enabled\":"<<(d.enabled?"true":"false")<<",\"experimental\":true,\"shadow\":"<<(d.shadow?"true":"false")
     <<",\"accepted\":"<<(d.accepted?"true":"false")<<",\"measurement_update\":"<<(d.measurement_update?"true":"false")
     <<",\"applied\":"<<(d.applied?"true":"false")<<",\"reason\":\""<<d.reason<<"\",\"scope\":\"world_planar_velocity_only\""
     <<",\"independent_gyro\":"<<(d.independent_gyro?"true":"false")<<",\"gyro_source\":\""<<imuSourceName(d.gyro_source)<<"\""
     <<",\"flow_sequence\":"<<d.flow_sequence<<",\"support_count\":"<<d.support_count<<",\"history_samples\":"<<d.history_samples
     <<",\"distinct_consistent_samples\":"<<d.distinct_consistent_samples<<",\"accepted_updates\":"<<d.accepted_updates
     <<",\"rejected_updates\":"<<d.rejected_updates<<",\"height_scale_m\":"<<d.height_scale_m<<",\"range_residual_m\":"<<d.range_residual_m
     <<",\"temporal_span_mps\":"<<d.temporal_span_mps<<",\"normalized_innovation_squared\":"<<d.normalized_innovation_squared
     <<",\"covariance_scope\":\"conditional_velocity_error_not_full_state\",\"uncertainty_qualified\":false"
     <<",\"correction_world_mps\":["<<d.correction_world_mps.x<<','<<d.correction_world_mps.y<<']'
     <<",\"innovation_world_mps\":["<<d.innovation_world_mps.x<<','<<d.innovation_world_mps.y<<']'
     <<",\"measurement_variance_mps2\":["<<d.measurement_variance_mps2[0]<<','<<d.measurement_variance_mps2[1]<<']'
     <<",\"covariance_diagonal_mps2\":["<<d.covariance_diagonal_mps2[0]<<','<<d.covariance_diagonal_mps2[1]<<']'
     <<",\"covariance_xy_mps2\":"<<d.covariance_xy_mps2<<'}';return o.str();
}
std::string estimationEvidenceJson(const RobotState::EstimationEvidence& e){
    std::ostringstream o;
    o<<"{\"schema_version\":1,\"contact_plane_proxy\":"<<(e.contact_plane_proxy?"true":"false")
     <<",\"simulated\":"<<(e.simulated?"true":"false")
     <<",\"planar_position_measured\":"<<(e.planar_position_measured?"true":"false")
     <<",\"planar_velocity_measured\":"<<(e.planar_velocity_measured?"true":"false")
     <<",\"heading_measured\":"<<(e.heading_measured?"true":"false")
     <<",\"planar_velocity_aided\":"<<(e.planar_velocity_aided?"true":"false")
     <<",\"independent_body_gyro\":"<<(e.independent_body_gyro?"true":"false")
     <<",\"command_echo_legs\":"<<e.command_echo_legs
     <<",\"full_state_covariance_available\":false}";return o.str();
}
}
