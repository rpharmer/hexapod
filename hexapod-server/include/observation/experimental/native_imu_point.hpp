#pragma once
// Offline typed point-state experiment. Original body-origin profiles and
// proofs are retained, never relabelled by setting their lever arms to zero.
#include "native_flow_span_producer.hpp"

namespace practical_native::experimental {
enum class MotionPoint:uint8_t {BodyOrigin,ImuOrigin};
struct ImuPointAccelerationSpan {
    NativeAccelerationObservation body_premise{};
    std::array<NativeEnclosure,3> imu_acceleration_mps2{};
    PhysicalError error{PhysicalError::Prerequisite};bool available{};
    static constexpr MotionPoint point=MotionPoint::ImuOrigin;
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
struct ImuLeverSpan {
    NativeAccelerationObservation source{}; // original context, not the value of this derived velocity
    std::array<NativeEnclosure,3> local_velocity_mps{};
    PhysicalError error{PhysicalError::Prerequisite};bool available{};
};
struct ImuPointFlowSpan {
    SensorFlowSpan body_equation{};
    ImuLeverSpan lever{};
    // A second outer enclosure obtained by collecting the SAME gyro before
    // interval evaluation. It is not another sensor or independent error.
    std::optional<std::array<NativeEnclosure,2>> recentered_offset_radps{};
    bool available{};
    static constexpr MotionPoint point=MotionPoint::ImuOrigin;
};
struct ImuPointVelocity {
    std::array<NativeEnclosure,2> local_velocity_mps{};
    hexapod_bridge::timing::Evidence original_flow{};
    Hash geometry_sha256{},temporal_sha256{},inertial_sha256{};
    uint64_t at_us{},epoch{};TransportError error{TransportError::Invalid};bool available{};
    static constexpr MotionPoint point=MotionPoint::ImuOrigin;
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
namespace imu_point_detail {
inline bool validSource(const Descriptor& d,const NativeAccelerationObservation& p,const Hash& geometry,const Hash& temporal,const Hash& inertial,uint64_t now,bool allow_point=false){
    if(!p.available||p.error!=PhysicalError::None||p.epoch!=d.source_epoch||p.geometry_sha256!=geometry||p.temporal_sha256!=temporal||p.inertial_sha256!=inertial||
        !p.earliest_us||p.latest_us<p.earliest_us||(!allow_point&&p.latest_us==p.earliest_us)||p.latest_us>p.evaluated_us||p.evaluated_us>now)return false;
    for(size_t role=0;role<2;++role)if(!nativeStamp(d,p.evidence[role],role+1,p.epoch,now)||now-p.evidence[role].earliest_end_us>50000)return false;
    for(const auto x:p.acceleration_local_mps2)if(!geometry_detail::valid(x))return false;
    return true;
}
}
inline ImuPointAccelerationSpan projectImuPointAcceleration(const Descriptor& d,const HistorySample& raw,const HistorySample& attitude,
    uint64_t epoch,uint64_t now,uint64_t start,uint64_t end,const TemporalMotionBounds& t,const NativeGeometryProfile& g,const NativeInertialProfile& i){
    using namespace physical_detail;using namespace geometry_detail;ImuPointAccelerationSpan out;
    // Original validation and physical body constraint, with ALL lever/alpha
    // settings intact. This is also retained for the independent body solve.
    out.body_premise=projectNativeAcceleration(d,raw,attitude,epoch,now,start,end,t,g,i);
    if(!out.body_premise.available){out.error=out.body_premise.error;return out;}
    Quaternion q{};for(size_t k=0;k<4;++k)q[k]=attitude.values[k];
    const auto R=normalized(multiply(normalized(g.local_from_vendor),normalized(q)));
    Vector force{};for(size_t k=0;k<3;++k)force[k]=raw.values[k]-i.accelerometer_bias_sensor[k];
    const double angle=up(temporalRadius(t.attitude_rate_radps,separation(attitude.timing,start,end),t.attitude_base_error_rad)+g.reference_angle_error_rad);
    const double error=up(temporalRadius(t.force_rate_mps3,separation(raw.timing,start,end),t.force_base_error_mps2)+i.bias_norm_error_mps2);
    out.imu_acceleration_mps2=rotationEnclosure(rotate(R,force),angle,error);
    out.imu_acceleration_mps2[2]=out.imu_acceleration_mps2[2]-i.gravity_magnitude_mps2;
    for(const auto x:out.imu_acceleration_mps2)if(!valid(x)){out.error=PhysicalError::Unbounded;return out;}
    out.error=PhysicalError::None;out.available=true;return out;
}
struct ImuPointImpulseSpan {
    ImuPointAccelerationSpan original{};
    std::array<NativeEnclosure,3> delta_velocity_mps{};
    bool available{};
    static constexpr MotionPoint point=MotionPoint::ImuOrigin;
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
inline ImuPointImpulseSpan projectImuPointImpulse(const Descriptor& d,const HistorySample& raw,const HistorySample& attitude,
    uint64_t epoch,uint64_t now,uint64_t start,uint64_t end,const TemporalMotionBounds& t,const NativeGeometryProfile& g,const NativeInertialProfile& i){
    using namespace physical_detail;using namespace geometry_detail;using namespace exposure_detail;ImuPointImpulseSpan out;
    out.original=projectImuPointAcceleration(d,raw,attitude,epoch,now,start,end,t,g,i);if(!out.original.available)return out;
    Quaternion q{};for(size_t k=0;k<4;++k)q[k]=attitude.values[k];const auto R=normalized(multiply(normalized(g.local_from_vendor),normalized(q)));
    Vector force{};for(size_t k=0;k<3;++k)force[k]=raw.values[k]-i.accelerometer_bias_sensor[k];const auto mean=rotate(R,force);
    const auto dt=seconds(end-start);
    // max distance to the original acquisition interval is convex in time.
    // Its trapezoid is an UPPER integral bound (exact on a linear side).
    // Integrate that radius, not the maximum radius of the entire span. No
    // sampled derivative, noise averaging or new observation is introduced.
    const auto distance_area=dt*(seconds(separation(raw.timing,start,start))+seconds(separation(raw.timing,end,end)))/Interval{2,2};
    const double angle=up(temporalRadius(t.attitude_rate_radps,separation(attitude.timing,start,end),t.attitude_base_error_rad)+g.reference_angle_error_rad);
    const auto radius=Interval{t.force_rate_mps3,t.force_rate_mps3}*distance_area+
        Interval{up(t.force_base_error_mps2+i.bias_norm_error_mps2+up(norm(force)*chord(angle))),up(t.force_base_error_mps2+i.bias_norm_error_mps2+up(norm(force)*chord(angle)))}*dt;
    if(!valid(radius)||radius.upper<0)return out;
    for(size_t k=0;k<3;++k){auto value=Interval{mean[k],mean[k]}*dt+enclose(0,radius.upper);
        if(k==2)value=value-i.gravity_magnitude_mps2*dt;
        out.delta_velocity_mps[k]=intersect(value,out.original.imu_acceleration_mps2[k]*dt);if(!valid(out.delta_velocity_mps[k]))return out;}
    out.available=true;return out;
}
inline ImuLeverSpan projectImuLever(const Descriptor& d,const HistorySample& raw,const HistorySample& attitude,
    uint64_t epoch,uint64_t now,uint64_t start,uint64_t end,const TemporalMotionBounds& t,const NativeGeometryProfile& g,const NativeInertialProfile& i,bool attitude_constraint){
    using namespace physical_detail;using namespace geometry_detail;ImuLeverSpan out;
    out.source=projectNativeAcceleration(d,raw,attitude,epoch,now,start,end,t,g,i);
    if(!out.source.available){out.error=out.source.error;return out;}
    Vector w{};for(size_t k=0;k<3;++k)w[k]=raw.values[k+3];
    const double error=up(temporalRadius(t.gyro_rate_radps2,separation(raw.timing,start,end),t.gyro_base_error_radps)+up(norm(w)*chord(g.imu_mount_angle_error_rad)));
    auto gyro=enclosing(rotate(normalized(g.body_from_imu),w),error);
    if(attitude_constraint)for(auto& x:gyro){x=exposure_detail::intersect(x,{-t.attitude_rate_radps,t.attitude_rate_radps});
        if(!valid(x)){out.error=PhysicalError::GeometryDomain;return out;}}
    const auto local=cross(gyro,enclosing(i.imu_origin_body,i.imu_origin_error_m));const auto R=localBody(g,attitude);
    const double angle=up(up(temporalRadius(t.attitude_rate_radps,separation(attitude.timing,start,end),t.attitude_base_error_rad)+g.imu_mount_angle_error_rad)+g.reference_angle_error_rad);
    for(size_t k=0;k<3;++k){Vector axis{};axis[k]=1;const auto column=rotationEnclosure(rotate(R,axis),angle);
        for(size_t j=0;j<3;++j)out.local_velocity_mps[j]=out.local_velocity_mps[j]+column[j]*local[k];}
    for(const auto x:out.local_velocity_mps)if(!valid(x)){out.error=PhysicalError::Unbounded;return out;}
    out.available=true;out.error=PhysicalError::None;return out;
}
inline ImuPointFlowSpan makeImuPointFlowSpan(const SensorFlowSpan& body,const ImuLeverSpan& lever){
    ImuPointFlowSpan out;out.body_equation=body;out.lever=lever;out.available=body.available&&lever.available;return out;
}
inline ImuPointFlowSpan projectRecenteredImuPointFlowSpan(const Descriptor& d,const std::array<HistorySample,4>& samples,
    uint64_t epoch,uint64_t now,uint64_t start,uint64_t end,const TemporalMotionBounds& t,const NativeGeometryProfile& g,
    const NativeInertialProfile& i,const NativeVerticalMotion& velocity,const NativeExposureHeight& height){
    using namespace geometry_detail;using namespace physical_detail;
    const auto body=projectSensorFlowSpan(d,samples,epoch,now,start,end,t,g,velocity,height,true);
    const auto lever=projectImuLever(d,samples[1],samples[2],epoch,now,start,end,t,g,i,true);
    auto out=makeImuPointFlowSpan(body,lever);if(!out.available)return out;
    // Exact identity (before outer interval evaluation):
    // c_I = wx_z*v_Bz/depth + omega dot [cb x bx +
    //       ((r_C-r_I) x bx + wx_z*(r_I x R^T ez))/depth].
    // This collects spin/camera/IMU lever terms without assuming zero tilt,
    // coincident sensor origins, or independent copies of the same gyro.
    const auto R=localBody(g,samples[2]);
    const double angle=up(up(temporalRadius(t.attitude_rate_radps,separation(samples[2].timing,start,end),t.attitude_base_error_rad)+g.imu_mount_angle_error_rad)+g.reference_angle_error_rad);
    const auto camera=normalized(g.body_from_camera);const auto cb=rotate(camera,{0,0,1});
    const auto local_beam=enclosing(cb,chord(g.camera_mount_angle_error_rad));
    const auto beam=enclosing(rotate(R,cb),chord(up(angle+g.camera_mount_angle_error_rad)));
    const auto camera_world=enclosing(rotate(R,g.camera_origin_body),up(g.camera_origin_error_m+up(norm(g.camera_origin_body)*chord(angle))));
    const auto depth=(body.body_height_m+camera_world[2])/(-beam[2]);
    if(!valid(depth)||depth.lower<=0||beam[2].upper>=0){out.available=false;return out;}
    Vector w{};for(size_t k=0;k<3;++k)w[k]=samples[1].values[k+3];
    const double error=up(temporalRadius(t.gyro_rate_radps2,separation(samples[1].timing,start,end),t.gyro_base_error_radps)+up(norm(w)*chord(g.imu_mount_angle_error_rad)));
    auto gyro=enclosing(rotate(normalized(g.body_from_imu),w),error);
    for(auto& x:gyro){x=exposure_detail::intersect(x,{-t.attitude_rate_radps,t.attitude_rate_radps});
        if(!valid(x)){out.available=false;return out;}}
    const auto imu_origin=enclosing(i.imu_origin_body,i.imu_origin_error_m);
    const auto camera_origin=enclosing(g.camera_origin_body,g.camera_origin_error_m);
    std::array<Interval,3> relative{},world_vertical_body{};
    for(size_t k=0;k<3;++k){relative[k]=camera_origin[k]-imu_origin[k];Vector axis{};axis[k]=1;
        world_vertical_body[k]=rotationEnclosure(rotate(R,axis),angle)[2];}
    const auto vertical_lever_coefficient=cross(imu_origin,world_vertical_body);
    out.recentered_offset_radps.emplace();
    for(size_t row=0;row<2;++row){Vector axis{};axis[row]=1;const auto camera_axis=rotate(camera,axis);
        const auto local_axis=enclosing(camera_axis,chord(g.camera_mount_angle_error_rad));
        const auto world_axis=enclosing(rotate(R,camera_axis),chord(up(angle+g.camera_mount_angle_error_rad)));
        const auto spin_coefficient=cross(local_beam,local_axis),relative_coefficient=cross(relative,local_axis);
        std::array<Interval,3> coefficient{};
        for(size_t k=0;k<3;++k)coefficient[k]=spin_coefficient[k]+(relative_coefficient[k]+world_axis[2]*vertical_lever_coefficient[k])/depth;
        const auto c=dot(gyro,coefficient)+world_axis[2]*velocity.local_vertical_velocity_mps/depth+enclose(0,g.projection_error_radps);
        if(!valid(c)){out.available=false;return out;}(*out.recentered_offset_radps)[row]=c;
    }
    return out;
}
inline ImuPointVelocity solveImuPointFlow(const Descriptor& d,const ExposureMean& identity,const Hash& inertial,
    const std::array<NativeEnclosure,2>& integral,std::span<const ImuPointFlowSpan> geometry,std::span<const ImuPointAccelerationSpan> acceleration,uint64_t now,bool contract){
    using namespace geometry_detail;ImuPointVelocity out;out.original_flow=identity.flow;out.at_us=now;out.epoch=identity.epoch;
    out.geometry_sha256=identity.geometry_sha256;out.temporal_sha256=identity.temporal_sha256;out.inertial_sha256=inertial;
    if(geometry.empty()||geometry.size()>64||acceleration.empty()||acceleration.size()>64)return out;
    std::array<DeclaredFlowGeometrySpan,64> equation{};std::array<NativeAccelerationObservation,64> numerical{};
    for(size_t k=0;k<geometry.size();++k){const auto& p=geometry[k];const auto& b=p.body_equation;const auto& l=p.lever;
        if(!p.available||!b.available||b.error!=GeometryError::None||!b.evaluated_us||b.equation.end_us>b.evaluated_us||b.evaluated_us>now||!l.available||l.error!=PhysicalError::None||
            !imu_point_detail::validSource(d,l.source,identity.geometry_sha256,identity.temporal_sha256,inertial,now)||
            l.source.earliest_us!=b.equation.start_us||l.source.latest_us!=b.equation.end_us||
            !sameTiming(b.original_support[1],l.source.evidence[0])||!sameTiming(b.original_support[2],l.source.evidence[1]))return out;
        for(size_t role=0;role<4;++role)if(!nativeStamp(d,b.original_support[role],role,identity.epoch,now)||
            now-b.original_support[role].earliest_end_us>(role==0?150000:50000))return out;
        if(!sameTiming(b.original_support[3],identity.flow))return out;
        equation[k]=b.equation;
        for(size_t row=0;row<2;++row){for(const auto x:l.local_velocity_mps)if(!valid(x))return out;
            equation[k].offset_radps[row]=equation[k].offset_radps[row]-equation[k].matrix_rad_per_m[2*row]*l.local_velocity_mps[0]-equation[k].matrix_rad_per_m[2*row+1]*l.local_velocity_mps[1];
            if(p.recentered_offset_radps){const auto c=(*p.recentered_offset_radps)[row];if(!valid(c))return out;
                equation[k].offset_radps[row]=exposure_detail::intersect(equation[k].offset_radps[row],c);
                if(!valid(equation[k].offset_radps[row]))return out;}}
    }
    for(size_t k=0;k<acceleration.size();++k){const auto& p=acceleration[k];
        if(!p.available||p.error!=PhysicalError::None||!imu_point_detail::validSource(d,p.body_premise,identity.geometry_sha256,identity.temporal_sha256,inertial,now))return out;
        // Internal generic integration values only; this temporary is never
        // exported as a body-origin sensor proof or clamped by a body cap.
        numerical[k]=p.body_premise;for(const auto x:p.imu_acceleration_mps2)if(!valid(x))return out;
        numerical[k].acceleration_local_mps2=p.imu_acceleration_mps2;
    }
    const auto solved=solveIntegratedPointFlow(d,identity,inertial,integral,std::span<const DeclaredFlowGeometrySpan>{equation.data(),geometry.size()},
        std::span<const NativeAccelerationObservation>{numerical.data(),acceleration.size()},now,contract);
    out.available=solved.available;out.error=solved.error;out.local_velocity_mps=solved.local_velocity_mps;return out;
}
inline TransportedVelocity chassisVelocityFromImuPoint(const Descriptor& d,const ImuPointVelocity& point,const ImuLeverSpan& lever,
    const TransportedVelocity& independent_body_constraint,uint64_t now){
    TransportedVelocity out;out.original_flow=point.original_flow;out.at_us=now;out.error=TransportError::Invalid;
    if(!point.available||point.error!=TransportError::None||point.epoch!=d.source_epoch||point.at_us!=now||
        !nativeStamp(d,point.original_flow,3,point.epoch,now)||point.original_flow.earliest_end_us<=point.original_flow.integration_us||
        now-(point.original_flow.earliest_end_us-point.original_flow.integration_us)>50000||
        !lever.available||lever.error!=PhysicalError::None||lever.source.earliest_us!=now||lever.source.latest_us!=now||
        !imu_point_detail::validSource(d,lever.source,point.geometry_sha256,point.temporal_sha256,point.inertial_sha256,now,true)||
        !independent_body_constraint.available||independent_body_constraint.error!=TransportError::None||independent_body_constraint.at_us!=now||
        !sameTiming(independent_body_constraint.original_flow,point.original_flow))return out;
    for(size_t k=0;k<2;++k){if(!geometry_detail::valid(point.local_velocity_mps[k])||!geometry_detail::valid(lever.local_velocity_mps[k])||
            !geometry_detail::valid(independent_body_constraint.local_velocity_mps[k]))return out;
        out.local_velocity_mps[k]=exposure_detail::intersect(point.local_velocity_mps[k]-lever.local_velocity_mps[k],independent_body_constraint.local_velocity_mps[k]);
        if(!geometry_detail::valid(out.local_velocity_mps[k]))return out;}
    out.exposure_start_us=independent_body_constraint.exposure_start_us;out.error=TransportError::None;out.available=true;return out;
}
} // namespace practical_native::experimental
