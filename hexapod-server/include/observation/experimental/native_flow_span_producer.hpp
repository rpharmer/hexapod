#pragma once
// Experimental sensor-history -> whole-span camera equation. No point truth,
// commanded kinematics or inferred endpoint derivative is accepted as proof.
// Temporal/profile error bounds retain their original evidence obligation.
#include "native_exposure_transport.hpp"

namespace practical_native::experimental {
struct SensorFlowSpan {
    DeclaredFlowGeometrySpan equation{};
    std::array<hexapod_bridge::timing::Evidence,4> original_support{};
    NativeEnclosure body_height_m{};
    uint64_t evaluated_us{};
    GeometryError error{GeometryError::HistoryUnavailable};bool available{};
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
inline SensorFlowSpan projectSensorFlowSpan(const Descriptor& d,
    const std::array<HistorySample,4>& samples,uint64_t epoch,uint64_t now,uint64_t start,uint64_t end,
    const TemporalMotionBounds& bounds,const NativeGeometryProfile& model,
    const NativeVerticalMotion& velocity,const NativeExposureHeight& height,bool intersect_attitude_speed=false){
    using namespace geometry_detail;using namespace physical_detail;SensorFlowSpan out;out.evaluated_us=now;
    const auto reject=[&](GeometryError error){out.error=error;return out;};
    if(!assessNativeOutput(d,NativeOutput::PlanarVelocity).prerequisites_supported)return out;
    for(size_t role=0;role<4;++role){out.original_support[role]=samples[role].timing;
        if(!validSample(samples[role])||!nativeStamp(d,samples[role].timing,role,epoch,now))return reject(GeometryError::ProfileMismatch);
        if(now-samples[role].timing.earliest_end_us>(role==0?150000:50000))return out;}
    const auto& flow=samples[3].timing;const auto first=flow.earliest_end_us-flow.integration_us;
    if(now-first>50000||!start||end<=start||start<first||end>flow.latest_end_us)return out;
    if(!supported(model.evidence)||!supported(model.flat_horizontal_plane)||!supported(model.flow_calibration)||!supported(bounds.evidence)||
        model.range_geometry!=NativeRangeGeometry::RayOnHorizontalPlane||model.flow_geometry!=NativeFlowGeometry::NormalizedPointFlowAngularIntegral)
        return reject(GeometryError::MissingModel);
    if(!modelIdentity(d,model,NativeOutput::PlanarVelocity)||!modelIdentity(d,bounds,NativeOutput::PlanarVelocity))return reject(GeometryError::ProfileMismatch);
    if(!referenceValid(model)||!rotation(model.body_from_camera)||!rotation(model.body_from_sonar)||!finite(model.sonar_origin_body)||!finite(model.camera_origin_body)||
        !std::isfinite(model.range_bias_m)||!model.minimum_flow_quality||samples[3].quality<model.minimum_flow_quality||
        !nonnegative({model.sonar_mount_angle_error_rad,model.camera_mount_angle_error_rad,model.sonar_origin_error_m,model.camera_origin_error_m,
            model.plane_height_error_m,model.range_bias_error_m,model.flow_integral_error_rad[0],model.flow_integral_error_rad[1],model.projection_error_radps,
            bounds.range_rate_mps,bounds.range_base_error_m,bounds.gyro_rate_radps2,bounds.gyro_base_error_radps,
            bounds.attitude_rate_radps,bounds.attitude_base_error_rad}))return reject(GeometryError::InvalidModel);
    for(const auto& row:model.raw_to_angular_integral)for(double x:row)if(!std::isfinite(x))return reject(GeometryError::InvalidModel);
    const auto& K=model.raw_to_angular_integral;const double det=K[0][0]*K[1][1]-K[0][1]*K[1][0];
    if(!std::isfinite(det)||det==0)return reject(GeometryError::InvalidModel);
    if(!supported(velocity.evidence)||velocity.command_echo_as_measurement||!valid(velocity.local_vertical_velocity_mps)||
        !modelIdentity(d,velocity.profile_revision,velocity.source_epoch,velocity.clock_domain)||
        !velocity.earliest_start_us||velocity.earliest_start_us>start||velocity.latest_end_us<end)return reject(GeometryError::MissingVerticalMotion);
    if(!supported(height.evidence)||height.evidence.artifact_sha256!=velocity.evidence.artifact_sha256||height.geometry_sha256!=model.evidence.artifact_sha256||!valid(height.body_height_m)||
        !modelIdentity(d,height.profile_revision,height.source_epoch,height.clock_domain)||
        !height.earliest_start_us||height.earliest_start_us>start||height.latest_end_us<end)return reject(GeometryError::MissingModel);
    const auto R=localBody(model,samples[2]),body_imu=normalized(model.body_from_imu);
    const double angle=up(up(temporalRadius(bounds.attitude_rate_radps,separation(samples[2].timing,start,end),bounds.attitude_base_error_rad)+model.imu_mount_angle_error_rad)+model.reference_angle_error_rad);
    const double rchord=chord(angle);const auto sonar_axis=rotate(normalized(model.body_from_sonar),{0,0,-1});
    const auto sonar_world=enclosing(rotate(R,sonar_axis),chord(up(angle+model.sonar_mount_angle_error_rad)));
    const auto sonar_origin=enclosing(rotate(R,model.sonar_origin_body),up(model.sonar_origin_error_m+up(norm(model.sonar_origin_body)*rchord)));
    const auto distance=enclose(samples[0].values[0]-model.range_bias_m,up(temporalRadius(bounds.range_rate_mps,separation(samples[0].timing,start,end),bounds.range_base_error_m)+model.range_bias_error_m));
    if(!valid(distance)||distance.lower<=0||!valid(sonar_world[2])||sonar_world[2].upper>=0)return reject(GeometryError::GeometryDomain);
    auto h=-(sonar_origin[2]+distance*sonar_world[2])+enclose(0,model.plane_height_error_m);
    h={std::max(h.lower,height.body_height_m.lower),std::min(h.upper,height.body_height_m.upper)};
    const auto camera=normalized(model.body_from_camera);const auto cx=rotate(camera,{1,0,0}),cy=rotate(camera,{0,1,0}),cb=rotate(camera,{0,0,1});
    const double camera_chord=chord(up(angle+model.camera_mount_angle_error_rad));
    const auto wx=enclosing(rotate(R,cx),camera_chord),wy=enclosing(rotate(R,cy),camera_chord),beam=enclosing(rotate(R,cb),camera_chord);
    const auto origin_world=enclosing(rotate(R,model.camera_origin_body),up(model.camera_origin_error_m+up(norm(model.camera_origin_body)*rchord)));
    const auto depth=(h+origin_world[2])/(-beam[2]);
    if(!valid(h)||h.lower<=0||!valid(depth)||depth.lower<=0||beam[2].upper>=0)return reject(GeometryError::GeometryDomain);
    Vector w{};for(size_t k=0;k<3;++k)w[k]=samples[1].values[k+3];
    const double gyro_error=up(temporalRadius(bounds.gyro_rate_radps2,separation(samples[1].timing,start,end),bounds.gyro_base_error_radps)+up(norm(w)*chord(model.imu_mount_angle_error_rad)));
    auto gyro=enclosing(rotate(body_imu,w),gyro_error);
    if(intersect_attitude_speed)for(auto& x:gyro){x=exposure_detail::intersect(x,{-bounds.attitude_rate_radps,bounds.attitude_rate_radps});
        if(!valid(x))return reject(GeometryError::GeometryDomain);}
    const auto bx=enclosing(cx,chord(model.camera_mount_angle_error_rad)),by=enclosing(cy,chord(model.camera_mount_angle_error_rad));
    const auto local_beam=enclosing(cb,chord(model.camera_mount_angle_error_rad)),origin=enclosing(model.camera_origin_body,model.camera_origin_error_m);
    const auto spin=cross(gyro,local_beam),lever=cross(gyro,origin);
    out.equation.matrix_rad_per_m={wx[0]/depth,wx[1]/depth,wy[0]/depth,wy[1]/depth};
    out.equation.offset_radps={dot(spin,bx)+(dot(lever,bx)+wx[2]*velocity.local_vertical_velocity_mps)/depth+enclose(0,model.projection_error_radps),
        dot(spin,by)+(dot(lever,by)+wy[2]*velocity.local_vertical_velocity_mps)/depth+enclose(0,model.projection_error_radps)};
    for(const auto a:out.equation.matrix_rad_per_m)if(!valid(a))return reject(GeometryError::UnboundedArithmetic);
    for(const auto c:out.equation.offset_radps)if(!valid(c))return reject(GeometryError::UnboundedArithmetic);
    out.equation.start_us=start;out.equation.end_us=end;out.equation.geometry_sha256=model.evidence.artifact_sha256;out.equation.temporal_sha256=bounds.evidence.artifact_sha256;
    out.body_height_m=h;out.available=true;out.error=GeometryError::None;return out;
}
} // namespace practical_native::experimental
