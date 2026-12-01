#pragma once
// A derived motion enclosure, NOT a retimestamped sonar measurement. Uses the
// already-declared true range-rate bound and fixed-plane rigid-body kinematics.
#include "observation/native_physical_observations.hpp"

namespace practical_native::experimental {
struct RangeKinematicSpan {
    NativeEnclosure height_m{},vertical_velocity_mps{};
    std::array<hexapod_bridge::timing::Evidence,3> original_support{};
    Hash geometry_sha256{},temporal_sha256{};
    uint64_t epoch{},start_us{},end_us{},evaluated_us{};
    PhysicalError error{PhysicalError::Prerequisite};bool available{};
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
inline RangeKinematicSpan projectRangeKinematics(const Descriptor& d,const std::array<HistorySample,3>& samples,
    uint64_t epoch,uint64_t now,uint64_t start,uint64_t end,const TemporalMotionBounds& bounds,const NativeGeometryProfile& model,bool intersect_attitude_speed=false){
    using namespace physical_detail;using namespace geometry_detail;RangeKinematicSpan out;
    out.epoch=epoch;out.start_us=start;out.end_us=end;out.evaluated_us=now;
    const auto reject=[&](PhysicalError e){out.error=e;return out;};
    if(!assessNativeOutput(d,NativeOutput::VerticalState).prerequisites_supported)return out;
    if(!start||end<start||end>now)return reject(PhysicalError::InvalidInput);
    for(size_t role=0;role<3;++role){out.original_support[role]=samples[role].timing;
        if(!validSample(samples[role])||!nativeStamp(d,samples[role].timing,role,epoch,now))return reject(PhysicalError::Identity);
        if(now-samples[role].timing.earliest_end_us>(role==0?150000:50000))return reject(PhysicalError::Stale);}
    if(!supported(model.evidence)||!supported(model.flat_horizontal_plane)||!supported(bounds.evidence)||model.range_geometry!=NativeRangeGeometry::RayOnHorizontalPlane)return reject(PhysicalError::MissingModel);
    if(!modelIdentity(d,model,NativeOutput::VerticalState)||!modelIdentity(d,bounds,NativeOutput::VerticalState))return reject(PhysicalError::ModelMismatch);
    if(!referenceValid(model)||!rotation(model.body_from_sonar)||!finite(model.sonar_origin_body)||!std::isfinite(model.range_bias_m)||
        !nonnegative({bounds.range_rate_mps,bounds.range_base_error_m,bounds.gyro_rate_radps2,bounds.gyro_base_error_radps,
            bounds.attitude_rate_radps,bounds.attitude_base_error_rad,model.sonar_mount_angle_error_rad,model.sonar_origin_error_m,
            model.range_bias_error_m,model.plane_height_error_m}))return reject(PhysicalError::InvalidInput);
    const auto R=localBody(model,samples[2]);
    const double angle=up(up(temporalRadius(bounds.attitude_rate_radps,separation(samples[2].timing,start,end),bounds.attitude_base_error_rad)+model.imu_mount_angle_error_rad)+model.reference_angle_error_rad);
    const auto axis=rotate(normalized(model.body_from_sonar),{0,0,-1});
    const auto direction=rotationEnclosure(rotate(R,axis),up(angle+model.sonar_mount_angle_error_rad));
    const auto origin=rotationEnclosure(rotate(R,model.sonar_origin_body),angle,model.sonar_origin_error_m);
    const auto distance=enclose(samples[0].values[0]-model.range_bias_m,up(temporalRadius(bounds.range_rate_mps,separation(samples[0].timing,start,end),bounds.range_base_error_m)+model.range_bias_error_m));
    if(!valid(distance)||distance.lower<=0||!valid(direction[2])||direction[2].upper>=0)return reject(PhysicalError::GeometryDomain);
    Vector measured{};for(size_t k=0;k<3;++k)measured[k]=samples[1].values[k+3];
    const double error=up(temporalRadius(bounds.gyro_rate_radps2,separation(samples[1].timing,start,end),bounds.gyro_base_error_radps)+up(norm(measured)*chord(model.imu_mount_angle_error_rad)));
    auto gyro=enclosing(rotate(normalized(model.body_from_imu),measured),error);
    if(intersect_attitude_speed)for(auto& x:gyro){x={std::max(x.lower,-bounds.attitude_rate_radps),std::min(x.upper,bounds.attitude_rate_radps)};
        if(!valid(x))return reject(PhysicalError::GeometryDomain);}
    const auto lever=enclosing(model.sonar_origin_body,model.sonar_origin_error_m),beam=enclosing(axis,chord(model.sonar_mount_angle_error_rad));
    const auto spin=cross(gyro,beam),motion=cross(gyro,lever);
    const auto worldZ=[&](const IVector& v){Interval z{};for(size_t k=0;k<3;++k){Vector column{};column[k]=1;
            const auto rotated=rotationEnclosure(rotate(R,column),angle);z=z+rotated[2]*v[k];}return z;};
    // h = -r_s,z - d*n_s,z; its derivative uses the declared true d-dot
    // enclosure, not an observed finite difference or a no-slip assumption.
    out.height_m=-(origin[2]+distance*direction[2])+enclose(0,model.plane_height_error_m);
    out.vertical_velocity_mps=-worldZ(motion)-Interval{-bounds.range_rate_mps,bounds.range_rate_mps}*direction[2]-distance*worldZ(spin);
    if(!valid(out.height_m)||!valid(out.vertical_velocity_mps))return reject(PhysicalError::Unbounded);
    if(out.height_m.lower<=0)return reject(PhysicalError::GeometryDomain);
    out.geometry_sha256=model.evidence.artifact_sha256;out.temporal_sha256=bounds.evidence.artifact_sha256;
    out.available=true;out.error=PhysicalError::None;return out;
}
} // namespace practical_native::experimental
