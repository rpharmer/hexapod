#pragma once
#include "practical_joint_joiner.hpp"
#include "body_imu_observation.hpp"
#include "native_observation_timing.hpp"

namespace practical_local::joint::native {
namespace timing=hexapod_bridge::timing;
using Matrix=std::array<Vector,3>;
struct Calibration {
    JoinCalibration join{};
    Vector sensor_x_body{1,0,0},sensor_y_body{0,1,0},gyro_bias_body{};
    bool quaternion_model_confirmed{},synthetic_world_alignment{};
    double synthetic_world_yaw_from_vendor{};
};
struct Decoded {
    Vector gyro_body{},specific_force_body{},vendor_reference_body_rpy{};
    double range_m{};
    EvidenceKey range{},attitude{},gyro{}; // acquisition time remains UNKNOWN
    std::array<uint64_t,3> packet_age_upper_us{}; // range, attitude, gyro
    bool range_valid{},attitude_valid{},gyro_valid{};
    bool control_authority{false},uncertainty_qualified{false};
};
inline Matrix bodyFromSensor(const Calibration& c){
    Matrix r{};const auto z=detail::cross(detail::constants(c.sensor_x_body),detail::constants(c.sensor_y_body));
    for(size_t i=0;i<3;++i){r[i][0]=c.sensor_x_body[i];r[i][1]=c.sensor_y_body[i];r[i][2]=z[i].value;}
    return r;
}
inline bool valid(const Calibration& c){
    double xy=0;
    for(size_t i=0;i<3;++i){
        if(!std::isfinite(c.gyro_bias_body[i])||std::abs(c.gyro_bias_body[i])>.1)return false;
        xy+=c.sensor_x_body[i]*c.sensor_y_body[i];
    }
    return c.join.revision&&detail::unit(c.sensor_x_body)&&detail::unit(c.sensor_y_body)&&
        std::abs(xy)<1e-10&&std::isfinite(c.synthetic_world_yaw_from_vendor);
}
inline Decoded decode(const hexapod_bridge::sonar::View& sonar,const hexapod_bridge::body_imu::View& imu,
                      const Calibration& calibration){
    Decoded out;if(!valid(calibration))return out;
    const auto& sm=calibration.join.sonar;
    if(sonar.fresh&&sonar.health=="fresh_unqualified"&&sonar.age_upper_us&&*sonar.age_upper_us<=50000&&
       hexapod_bridge::sonar::valid(sonar.sample)&&sonar.sample.status==hexapod_bridge::sonar::Status::Plausible&&
       sonar.mount.configured&&sm.configured&&hexapod_bridge::sonar::valid_mount(sm)&&
       sonar.mount.position_m==sm.position_m&&sonar.mount.beam_axis==sm.beam_axis){
        out.range_valid=true;out.range_m=sonar.sample.distance_m;
        out.range={sonar.sample.stream,sonar.sample.sequence,0};out.packet_age_upper_us[0]=*sonar.age_upper_us;
    }
    if(!hexapod_bridge::body_imu::valid(imu.sample)||imu.health!="fresh_unqualified")return out;
    const auto r=bodyFromSensor(calibration);
    if(imu.fresh[0]&&imu.age_upper_us[0]&&*imu.age_upper_us[0]<=50000){
        const auto raw=hexapod_bridge::body_imu::decode_channel(imu.sample.wire[0],0);
        if(raw.valid){
            for(size_t i=0;i<3;++i){
                for(size_t k=0;k<3;++k){out.specific_force_body[i]+=r[i][k]*raw.values[k];out.gyro_body[i]+=r[i][k]*raw.values[k+3];}
                out.gyro_body[i]-=calibration.gyro_bias_body[i];
            }
            out.gyro_valid=true;out.gyro={imu.sample.stream,imu.sample.channel_sequence[0],0};
            out.packet_age_upper_us[2]=*imu.age_upper_us[0];
        }
    }
    if(calibration.quaternion_model_confirmed&&imu.fresh[1]&&imu.age_upper_us[1]&&*imu.age_upper_us[1]<=50000){
        const auto q=hexapod_bridge::body_imu::decode_channel(imu.sample.wire[1],1);
        if(q.valid){
            double norm=0;for(size_t i=0;i<4;++i)norm+=q.values[i]*q.values[i];norm=std::sqrt(norm);
            const double w=q.values[0]/norm,x=q.values[1]/norm,y=q.values[2]/norm,z=q.values[3]/norm;
            const Matrix vendor_sensor{{{1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)},
                {2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)},
                {2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)}}};
            Matrix vendor_body{};
            for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)for(size_t k=0;k<3;++k)
                vendor_body[i][j]+=vendor_sensor[i][k]*r[j][k];
            out.vendor_reference_body_rpy={std::atan2(vendor_body[2][1],vendor_body[2][2]),
                std::asin(std::clamp(-vendor_body[2][0],-1.,1.)),std::atan2(vendor_body[1][0],vendor_body[0][0])};
            out.attitude_valid=true;out.attitude={imu.sample.stream,imu.sample.channel_sequence[1],0};
            out.packet_age_upper_us[1]=*imu.age_upper_us[1];
        }
    }
    return out;
}
struct ReplayTiming {
    timing::Id host_clock{};
    timing::Evidence range{},attitude{},gyro{},vertical_prior{};
    uint64_t begin_us{},end_us{},source_epoch{},calibration_revision{};
    double vertical_velocity_prior_mps{};
};
struct ContextResult { ExposureContext context{};bool joined{};const char* reason{"uninitialized"}; };
// Exactly timed synthetic native bytes only. The diagnostics above also decode
// unqualified physical bytes; doing so never manufactures an acquisition stamp.
inline ContextResult replayContext(const hexapod_bridge::sonar::View& sonar,const hexapod_bridge::body_imu::View& imu,
                                   const Calibration& c,const ReplayTiming& times,uint64_t now){
    const auto reject=[](const char* reason){ContextResult out;out.reason=reason;return out;};
    const auto decoded=decode(sonar,imu,c);
    if(!decoded.range_valid||!decoded.gyro_valid||!decoded.attitude_valid)return reject("native_channel_unavailable");
    if(!sonar.simulated||!imu.sample.recorded||!c.synthetic_world_alignment)return reject("native_profile_not_qualified");
    if(!times.source_epoch||times.calibration_revision!=c.join.revision||!times.begin_us||
       times.end_us<=times.begin_us||times.end_us>now||times.end_us-times.begin_us>40000||
       !std::isfinite(times.vertical_velocity_prior_mps))return reject("invalid_context_contract");
    if(!timing::exactReplay(times.range,timing::Role::Sonar,times.host_clock,decoded.range.stream,decoded.range.sequence,now)||
       !timing::exactReplay(times.attitude,timing::Role::ImuQuaternion,times.host_clock,decoded.attitude.stream,decoded.attitude.sequence,now)||
       !timing::exactReplay(times.gyro,timing::Role::ImuRaw,times.host_clock,decoded.gyro.stream,decoded.gyro.sequence,now)||
       !timing::exactReplay(times.vertical_prior,timing::Role::VerticalPrior,times.host_clock,
                           times.vertical_prior.stream,times.vertical_prior.sequence,now))return reject("missing_exact_synthetic_acquisition");
    const uint64_t midpoint=times.begin_us+(times.end_us-times.begin_us)/2;
    const std::array<timing::Evidence,4> stamps{times.range,times.attitude,times.gyro,times.vertical_prior};
    for(const auto& stamp:stamps)if(stamp.integration_us||stamp.latest_end_us!=midpoint)
        return reject("asynchronous_context_requires_prediction");
    ExposureContext context;
    context.begin_us=times.begin_us;context.end_us=times.end_us;
    context.source_epoch=times.source_epoch;context.calibration_revision=times.calibration_revision;
    context.oldest_input_us=times.begin_us;
    for(uint64_t age:decoded.packet_age_upper_us){if(age>now)return reject("invalid_packet_age");context.oldest_input_us=std::min(context.oldest_input_us,now-age);}
    if(now-context.oldest_input_us>50000)return reject("stale_context");
    context.mean[0]=decoded.range_m;
    for(size_t i=0;i<3;++i){context.mean[1+i]=decoded.vendor_reference_body_rpy[i];context.mean[4+i]=decoded.gyro_body[i];}
    context.mean[3]+=c.synthetic_world_yaw_from_vendor;
    context.mean[7]=times.vertical_velocity_prior_mps;
    const auto key=[](const timing::Evidence& e){return EvidenceKey{e.stream,e.sequence,e.latest_end_us};};
    context.range=key(times.range);context.attitude=key(times.attitude);context.gyro=key(times.gyro);context.vertical_prior=key(times.vertical_prior);
    ContextResult result;result.context=context;result.joined=true;result.reason="synthetic_native_context";return result;
}
} // namespace practical_local::joint::native
