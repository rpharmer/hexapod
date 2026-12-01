#pragma once
// Test-local body-origin camera equation. The offset is constrained over an
// ENTIRE exposure using original attitude endpoints, not replaced by a rate.
#include "native_flow_span_producer.hpp"
#include "native_gyro_integral.hpp"
#include "native_height_difference.hpp"

namespace practical_native::experimental {
struct SharedBodyFlowSpan {
    SensorFlowSpan body{};
    std::array<NativeEnclosure,6> gyro_coefficient{};
    std::array<NativeEnclosure,3> body_gyro_radps{};
    std::array<NativeEnclosure,2> nongyro_offset_radps{};
    std::array<NativeEnclosure,2> vertical_coefficient_per_m{};
    NativeEnclosure vertical_velocity_mps{},projection_error_radps{};
    bool available{};
};
inline SharedBodyFlowSpan projectSharedBodyFlowSpan(const Descriptor& d,const std::array<HistorySample,4>& samples,
    uint64_t epoch,uint64_t now,uint64_t start,uint64_t end,const TemporalMotionBounds& t,const NativeGeometryProfile& g,
    const NativeVerticalMotion& velocity,const NativeExposureHeight& height){
    using namespace geometry_detail;using namespace physical_detail;SharedBodyFlowSpan out;
    out.body=projectSensorFlowSpan(d,samples,epoch,now,start,end,t,g,velocity,height,true);if(!out.body.available)return out;
    out.vertical_velocity_mps=velocity.local_vertical_velocity_mps;out.projection_error_radps=enclose(0,g.projection_error_radps);
    const auto R=localBody(g,samples[2]),camera=normalized(g.body_from_camera);
    const double angle=up(up(temporalRadius(t.attitude_rate_radps,separation(samples[2].timing,start,end),t.attitude_base_error_rad)+g.imu_mount_angle_error_rad)+g.reference_angle_error_rad);
    const auto cb=rotate(camera,{0,0,1});const auto body_beam=enclosing(cb,chord(g.camera_mount_angle_error_rad));
    const auto world_beam=enclosing(rotate(R,cb),chord(up(angle+g.camera_mount_angle_error_rad)));
    const auto world_origin=enclosing(rotate(R,g.camera_origin_body),up(g.camera_origin_error_m+up(norm(g.camera_origin_body)*chord(angle))));
    const auto depth=(out.body.body_height_m+world_origin[2])/(-world_beam[2]);
    if(!valid(depth)||depth.lower<=0||world_beam[2].upper>=0)return out;
    Vector w{};for(size_t k=0;k<3;++k)w[k]=samples[1].values[k+3];
    const double error=up(temporalRadius(t.gyro_rate_radps2,separation(samples[1].timing,start,end),t.gyro_base_error_radps)+up(norm(w)*chord(g.imu_mount_angle_error_rad)));
    out.body_gyro_radps=enclosing(rotate(normalized(g.body_from_imu),w),error);
    for(auto& x:out.body_gyro_radps){x=exposure_detail::intersect(x,{-t.attitude_rate_radps,t.attitude_rate_radps});if(!valid(x))return out;}
    const auto origin=enclosing(g.camera_origin_body,g.camera_origin_error_m);
    for(size_t row=0;row<2;++row){Vector axis{};axis[row]=1;const auto camera_axis=rotate(camera,axis);
        const auto body_axis=enclosing(camera_axis,chord(g.camera_mount_angle_error_rad));
        const auto world_axis=enclosing(rotate(R,camera_axis),chord(up(angle+g.camera_mount_angle_error_rad)));
        const auto spin=cross(body_beam,body_axis),lever=cross(origin,body_axis);
        for(size_t k=0;k<3;++k){out.gyro_coefficient[3*row+k]=spin[k]+lever[k]/depth;if(!valid(out.gyro_coefficient[3*row+k]))return out;}
        out.vertical_coefficient_per_m[row]=world_axis[2]/depth;
        out.nongyro_offset_radps[row]=world_axis[2]*velocity.local_vertical_velocity_mps/depth+enclose(0,g.projection_error_radps);
        if(!valid(out.nongyro_offset_radps[row]))return out;
    }
    out.available=true;return out;
}
struct SharedBodyFlowIntegral {
    DeclaredBodyFlowOffsetIntegral equation{};
    AttitudeBodyGyroIntegral original_attitude_integral{};
    std::optional<NativeHeightDifference> original_height_difference{};
    std::array<SharedBodyFlowSpan,64> original_spans{};
    size_t count{};
    std::array<NativeEnclosure,3> exposure_gyro_integral_rad{};
    std::array<NativeEnclosure,2> direct_offset_integral_rad{};
    bool available{},requires_height_difference{};
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
inline bool validSharedBodyFlowSpan(const Descriptor& d,const SharedBodyFlowSpan& p,const ExposureMean& identity,uint64_t now){
    using namespace geometry_detail;const auto& b=p.body;
    if(!p.available||!b.available||b.error!=GeometryError::None||!b.evaluated_us||b.evaluated_us>now||b.equation.end_us>b.evaluated_us||
        b.equation.geometry_sha256!=identity.geometry_sha256||b.equation.temporal_sha256!=identity.temporal_sha256||
        !sameTiming(b.original_support[3],identity.flow))return false;
    for(size_t role=0;role<4;++role)if(!nativeStamp(d,b.original_support[role],role,identity.epoch,now)||now-b.original_support[role].earliest_end_us>(role==0?150000:50000))return false;
    for(const auto x:p.gyro_coefficient)if(!valid(x))return false;
    for(const auto x:p.body_gyro_radps)if(!valid(x))return false;
    for(const auto x:p.nongyro_offset_radps)if(!valid(x))return false;
    for(const auto x:p.vertical_coefficient_per_m)if(!valid(x))return false;
    if(!valid(p.vertical_velocity_mps)||!valid(p.projection_error_radps))return false;
    for(const auto x:b.equation.offset_radps)if(!valid(x))return false;
    return true;
}
inline SharedBodyFlowIntegral projectSharedBodyFlowIntegral(const Descriptor& d,const ExposureMean& identity,
    std::span<const SharedBodyFlowSpan> spans,const HistorySample& start_attitude,const HistorySample& end_attitude,
    uint64_t now,const TemporalMotionBounds& t,const NativeGeometryProfile& g,const NativeHeightDifference* height_difference=nullptr){
    using namespace geometry_detail;using namespace exposure_detail;SharedBodyFlowIntegral out;
    auto& equation=out.equation;equation.original_flow=identity.flow;equation.epoch=identity.epoch;equation.evaluated_us=now;
    equation.geometry_sha256=identity.geometry_sha256;equation.temporal_sha256=identity.temporal_sha256;
    if(!identity.available||!nativeStamp(d,identity.flow,3,identity.epoch,now)||!identity.flow.integration_us||
        identity.flow.earliest_end_us<=identity.flow.integration_us||spans.empty()||spans.size()>64||
        identity.geometry_sha256!=g.evidence.artifact_sha256||identity.temporal_sha256!=t.evidence.artifact_sha256)return out;
    const auto elo=identity.flow.earliest_end_us,ehi=identity.flow.latest_end_us,T=uint64_t(identity.flow.integration_us),slo=elo-T,shi=ehi-T;
    if(ehi>now||now-slo>50000)return out;
    if(height_difference){const auto& h=*height_difference;
        if(!h.available||h.error!=PhysicalError::None||!valid(h.difference_m)||h.epoch!=identity.epoch||h.geometry_sha256!=identity.geometry_sha256||h.temporal_sha256!=identity.temporal_sha256||
            h.start_us!=slo||h.end_us!=elo||h.shift_us!=ehi-elo||!h.evaluated_us||h.evaluated_us>now)return out;
        for(size_t k=0;k<3;++k)if(!nativeStamp(d,h.original_support[k],k==0?0:2,identity.epoch,now)||now-h.original_support[k].earliest_end_us>(k==0?150000:50000))return out;
        out.original_height_difference=h;out.requires_height_difference=true;}
    // Use the earliest complete exposure as reference. A shift delta adds one
    // terminal gyro integral and removes one initial integral, each norm <=
    // W*delta. This encloses EVERY permitted endpoint, not just two samples.
    out.original_attitude_integral=projectAttitudeBodyGyroIntegral(d,start_attitude,end_attitude,identity.epoch,now,slo,elo,t,g);
    if(!out.original_attitude_integral.available)return out;
    const double shift_radius=up(2*up(t.attitude_rate_radps*double(ehi-elo)*1e-6));
    const auto cap=seconds(T)*Interval{t.attitude_rate_radps,t.attitude_rate_radps};
    for(size_t k=0;k<3;++k)out.exposure_gyro_integral_rad[k]=intersect(out.original_attitude_integral.bound.integral_rad[k]+enclose(0,shift_radius),{-cap.upper,cap.upper});
    std::array<Interval,6> reference{};std::array<Interval,2> nongyro_reference{},remainder{},nongyro{},nongyro_centered{};
    std::array<Interval,2> vertical_reference{},vertical_remainder{};
    std::array<Interval,3> raw_integral{};
    for(size_t k=0;k<6;++k){if(!valid(spans[spans.size()/2].gyro_coefficient[k]))return out;const double c=center(spans[spans.size()/2].gyro_coefficient[k]);reference[k]={c,c};}
    for(size_t k=0;k<2;++k){if(!valid(spans.front().nongyro_offset_radps[k]))return out;const double c=center(spans.front().nongyro_offset_radps[k]);nongyro_reference[k]={c,c};nongyro_centered[k]=nongyro_reference[k]*seconds(T);}
    if(height_difference)for(size_t k=0;k<2;++k){if(!valid(spans[spans.size()/2].vertical_coefficient_per_m[k]))return out;const double c=center(spans[spans.size()/2].vertical_coefficient_per_m[k]);vertical_reference[k]={c,c};}
    uint64_t cursor=slo;
    for(const auto& p:spans){if(!validSharedBodyFlowSpan(d,p,identity,now))return out;const auto& b=p.body.equation;
        if(b.start_us!=cursor||b.end_us<=b.start_us||b.end_us>ehi)return out;
        const auto li=std::max(b.start_us,shi),ri=std::min(b.end_us,elo);
        const Interval length{ri>li?seconds(ri-li).lower:0,seconds(b.end_us-b.start_us).upper};
        for(size_t k=0;k<3;++k)raw_integral[k]=raw_integral[k]+p.body_gyro_radps[k]*length;
        for(size_t row=0;row<2;++row){for(size_t k=0;k<3;++k)remainder[row]=remainder[row]+(p.gyro_coefficient[3*row+k]-reference[3*row+k])*p.body_gyro_radps[k]*length;
            nongyro[row]=nongyro[row]+p.nongyro_offset_radps[row]*length;
            nongyro_centered[row]=nongyro_centered[row]+(p.nongyro_offset_radps[row]-nongyro_reference[row])*length;
            if(height_difference)vertical_remainder[row]=vertical_remainder[row]+((p.vertical_coefficient_per_m[row]-vertical_reference[row])*p.vertical_velocity_mps+p.projection_error_radps)*length;
            out.direct_offset_integral_rad[row]=out.direct_offset_integral_rad[row]+b.offset_radps[row]*length;}
        out.original_spans[out.count++]=p;cursor=b.end_us;
    }
    if(cursor!=ehi)return out;
    for(size_t k=0;k<3;++k){out.exposure_gyro_integral_rad[k]=intersect(out.exposure_gyro_integral_rad[k],raw_integral[k]);if(!valid(out.exposure_gyro_integral_rad[k]))return out;}
    for(size_t row=0;row<2;++row){auto vertical=intersect(nongyro[row],nongyro_centered[row]);
        if(height_difference)vertical=intersect(vertical,vertical_reference[row]*height_difference->difference_m+vertical_remainder[row]);
        if(!valid(vertical))return out;
        auto value=vertical+remainder[row];
        for(size_t k=0;k<3;++k)value=value+reference[3*row+k]*out.exposure_gyro_integral_rad[k];
        equation.angular_integral_rad[row]=intersect(value,out.direct_offset_integral_rad[row]);if(!valid(equation.angular_integral_rad[row]))return out;}
    equation.available=true;out.available=true;return out;
}
inline TransportedVelocity solveWithSharedBodyFlowIntegral(const Descriptor& d,const ExposureMean& identity,const Hash& inertial,
    const std::array<NativeEnclosure,2>& angle,const SharedBodyFlowIntegral& p,
    std::span<const NativeAccelerationObservation> acceleration,uint64_t now,const DeclaredBodyFlowMotionIntegral* body_motion=nullptr){
    TransportedVelocity invalid;invalid.at_us=now;invalid.original_flow=identity.flow;
    if(!p.available||p.requires_height_difference!=p.original_height_difference.has_value()||!p.equation.available||!p.original_attitude_integral.available||!p.original_attitude_integral.bound.available||p.original_attitude_integral.error!=PhysicalError::None||
        p.original_attitude_integral.epoch!=identity.epoch||p.original_attitude_integral.geometry_sha256!=identity.geometry_sha256||
        p.original_attitude_integral.temporal_sha256!=identity.temporal_sha256||p.original_attitude_integral.evaluated_us>now||
        p.original_attitude_integral.start_us!=identity.flow.earliest_end_us-identity.flow.integration_us||p.original_attitude_integral.end_us!=identity.flow.earliest_end_us||
        p.count==0||p.count>64)return invalid;
    for(const auto x:p.original_attitude_integral.bound.integral_rad)if(!geometry_detail::valid(x))return invalid;
    if(!physical_detail::nonnegative({p.original_attitude_integral.bound.noncommuting_remainder_rad,p.original_attitude_integral.bound.endpoint_error_rad}))return invalid;
    if(p.original_height_difference){const auto& h=*p.original_height_difference;
        if(!h.available||h.error!=PhysicalError::None||!geometry_detail::valid(h.difference_m)||h.epoch!=identity.epoch||h.geometry_sha256!=identity.geometry_sha256||h.temporal_sha256!=identity.temporal_sha256||
            h.start_us!=identity.flow.earliest_end_us-identity.flow.integration_us||h.end_us!=identity.flow.earliest_end_us||h.shift_us!=identity.flow.latest_end_us-identity.flow.earliest_end_us||!h.evaluated_us||h.evaluated_us>now)return invalid;
        for(size_t k=0;k<3;++k)if(!nativeStamp(d,h.original_support[k],k==0?0:2,identity.epoch,now)||now-h.original_support[k].earliest_end_us>(k==0?150000:50000))return invalid;}
    for(const auto& source:p.original_attitude_integral.original_attitude)if(!nativeStamp(d,source,2,identity.epoch,now)||now-source.earliest_end_us>50000)return invalid;
    std::array<DeclaredFlowGeometrySpan,64> geometry{};
    for(size_t k=0;k<p.count;++k){if(!validSharedBodyFlowSpan(d,p.original_spans[k],identity,now))return invalid;geometry[k]=p.original_spans[k].body.equation;}
    return solveIntegratedPointFlow(d,identity,inertial,angle,std::span<const DeclaredFlowGeometrySpan>{geometry.data(),p.count},acceleration,now,true,&p.equation,body_motion);
}
} // namespace practical_native::experimental
