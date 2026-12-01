#pragma once
#include "native_geometry.hpp"

namespace practical_native {
enum class PhysicalError:uint8_t {None,Prerequisite,Identity,InvalidInput,MissingModel,ModelMismatch,Stale,GeometryDomain,Unbounded};
enum class EvidenceUse:uint8_t {CurrentObservation,RetainedHistory};
struct NativeHeightObservation {
    NativeEnclosure height_m{};
    std::array<hexapod_bridge::timing::Evidence,2> evidence{}; // range, attitude
    Hash geometry_sha256{},temporal_sha256{};
    uint64_t epoch{},earliest_us{},latest_us{},evaluated_us{};
    PhysicalError error{PhysicalError::Prerequisite};bool available{};
    // A height enclosure over this measurement interval, not current state.
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
struct NativeInertialProfile {
    Evidence evidence{},gravity_evidence{};
    uint64_t profile_revision{},source_epoch{};
    hexapod_bridge::timing::Id clock_domain{};
    std::array<hexapod_bridge::timing::Id,2> streams{}; // raw, quaternion
    geometry_detail::Vector imu_origin_body{},accelerometer_bias_sensor{};
    double imu_origin_error_m{},bias_norm_error_mps2{},angular_acceleration_bound_radps2{};
    NativeEnclosure gravity_magnitude_mps2{};
};
struct NativeAccelerationObservation {
    std::array<NativeEnclosure,3> acceleration_local_mps2{};
    std::array<hexapod_bridge::timing::Evidence,2> evidence{}; // raw, attitude
    Hash inertial_sha256{},geometry_sha256{},temporal_sha256{};
    uint64_t epoch{},earliest_us{},latest_us{},evaluated_us{};
    PhysicalError error{PhysicalError::Prerequisite};bool available{};
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
namespace physical_detail {
using namespace geometry_detail;
inline bool modelIdentity(const Descriptor& d,uint64_t revision,uint64_t epoch,const hexapod_bridge::timing::Id& clock){
    return revision==d.profile_revision&&epoch==d.source_epoch&&clock==d.clock_domain;
}
inline bool modelIdentity(const Descriptor& d,const NativeGeometryProfile& m,NativeOutput output){
    if(!modelIdentity(d,m.profile_revision,m.source_epoch,m.clock_domain))return false;
    for(size_t r=0;r<4;++r)if((requiredRoles(output)&(1<<r))&&d.streams[r]!=m.streams[r])return false;
    return true;
}
inline bool modelIdentity(const Descriptor& d,const TemporalMotionBounds& m,NativeOutput output){
    if(!modelIdentity(d,m.profile_revision,m.source_epoch,m.clock_domain))return false;
    for(size_t r=0;r<4;++r)if((requiredRoles(output)&(1<<r))&&d.streams[r]!=m.streams[r])return false;
    return true;
}
inline bool nonnegative(std::initializer_list<double> values){for(double x:values)if(!std::isfinite(x)||x<0)return false;return true;}
inline uint64_t separation(const hexapod_bridge::timing::Evidence& e,uint64_t start,uint64_t end){
    return std::max(absoluteDifference(e.earliest_end_us,end),absoluteDifference(e.latest_end_us,start));
}
inline bool freshSupport(const HistorySample& sample,uint64_t start,uint64_t end,uint64_t now,EvidenceUse use){
    if(use==EvidenceUse::CurrentObservation)return now-sample.timing.earliest_end_us<=50000;
    return use==EvidenceUse::RetainedHistory&&separation(sample.timing,start,end)<=50000;
}
inline bool referenceValid(const NativeGeometryProfile& m){return rotation(m.body_from_imu)&&rotation(m.local_from_vendor)&&
    nonnegative({m.imu_mount_angle_error_rad,m.reference_angle_error_rad});}
inline Quaternion localBody(const NativeGeometryProfile& m,const HistorySample& attitude){
    Quaternion q{};for(size_t k=0;k<4;++k)q[k]=attitude.values[k];
    return normalized(multiply(multiply(normalized(m.local_from_vendor),normalized(q)),inverse(normalized(m.body_from_imu))));
}
} // namespace physical_detail
inline NativeHeightObservation projectNativeHeight(const Descriptor& d,const HistorySample& range,const HistorySample& attitude,
    uint64_t epoch,uint64_t now,const TemporalMotionBounds& bounds,const NativeGeometryProfile& model,
    EvidenceUse use=EvidenceUse::CurrentObservation){
    using namespace physical_detail;NativeHeightObservation out;
    out.evidence={range.timing,attitude.timing};out.epoch=epoch;out.evaluated_us=now;
    out.earliest_us=range.timing.earliest_end_us;out.latest_us=range.timing.latest_end_us;
    const auto reject=[&](PhysicalError error){out.error=error;return out;};
    if(!assessNativeOutput(d,NativeOutput::HeightObservation).prerequisites_supported)return out;
    if(!nativeStamp(d,range.timing,0,epoch,now)||!nativeStamp(d,attitude.timing,2,epoch,now))return reject(PhysicalError::Identity);
    if(!validSample(range)||!validSample(attitude))return reject(PhysicalError::InvalidInput);
    if(now-out.earliest_us>150000||!freshSupport(attitude,out.earliest_us,out.latest_us,now,use))return reject(PhysicalError::Stale);
    if(!supported(model.evidence)||!supported(model.flat_horizontal_plane)||!supported(bounds.evidence)||model.range_geometry!=NativeRangeGeometry::RayOnHorizontalPlane)
        return reject(PhysicalError::MissingModel);
    if(!modelIdentity(d,model,NativeOutput::HeightObservation)||!modelIdentity(d,bounds,NativeOutput::HeightObservation))return reject(PhysicalError::ModelMismatch);
    if(!referenceValid(model)||!rotation(model.body_from_sonar)||!finite(model.sonar_origin_body)||!std::isfinite(model.range_bias_m)||
       !nonnegative({model.sonar_mount_angle_error_rad,model.sonar_origin_error_m,model.plane_height_error_m,model.range_bias_error_m,
           bounds.range_rate_mps,bounds.range_base_error_m,bounds.attitude_rate_radps,bounds.attitude_base_error_rad}))return reject(PhysicalError::InvalidInput);
    const auto R=localBody(model,attitude);
    const double error=up(temporalRadius(bounds.attitude_rate_radps,separation(attitude.timing,out.earliest_us,out.latest_us),bounds.attitude_base_error_rad)+
        up(model.imu_mount_angle_error_rad+model.reference_angle_error_rad));
    const auto axis=rotate(normalized(model.body_from_sonar),{0,0,-1});
    const auto direction=rotationEnclosure(rotate(R,axis),up(error+model.sonar_mount_angle_error_rad));
    const auto origin=rotationEnclosure(rotate(R,model.sonar_origin_body),error,model.sonar_origin_error_m);
    const double range_error=up(temporalRadius(bounds.range_rate_mps,out.latest_us-out.earliest_us,bounds.range_base_error_m)+model.range_bias_error_m);
    const auto distance=enclose(range.values[0]-model.range_bias_m,range_error);
    const auto height=-(origin[2]+distance*direction[2])+enclose(0,model.plane_height_error_m);
    if(!valid(height)||!valid(distance)||!valid(direction[2]))return reject(PhysicalError::Unbounded);
    if(distance.lower<=0||direction[2].upper>=0||height.lower<=0)return reject(PhysicalError::GeometryDomain);
    out.height_m=height;out.geometry_sha256=model.evidence.artifact_sha256;out.temporal_sha256=bounds.evidence.artifact_sha256;
    out.available=true;out.error=PhysicalError::None;return out;
}
inline NativeAccelerationObservation projectNativeAcceleration(const Descriptor& d,const HistorySample& raw,const HistorySample& attitude,
    uint64_t epoch,uint64_t now,uint64_t start,uint64_t end,const TemporalMotionBounds& bounds,
    const NativeGeometryProfile& model,const NativeInertialProfile& inertial,EvidenceUse use=EvidenceUse::CurrentObservation){
    using namespace physical_detail;NativeAccelerationObservation out;out.evidence={raw.timing,attitude.timing};
    out.epoch=epoch;out.earliest_us=start;out.latest_us=end;out.evaluated_us=now;
    const auto reject=[&](PhysicalError error){out.error=error;return out;};
    if(!assessNativeOutput(d,NativeOutput::AccelerationObservation).prerequisites_supported)return out;
    if(!nativeStamp(d,raw.timing,1,epoch,now)||!nativeStamp(d,attitude.timing,2,epoch,now))return reject(PhysicalError::Identity);
    if(!start||end<start||end>now||!validSample(raw)||!validSample(attitude))return reject(PhysicalError::InvalidInput);
    if(!freshSupport(raw,start,end,now,use)||!freshSupport(attitude,start,end,now,use))return reject(PhysicalError::Stale);
    if(!supported(model.evidence)||!supported(bounds.evidence)||!supported(inertial.evidence)||!supported(inertial.gravity_evidence))return reject(PhysicalError::MissingModel);
    if(!modelIdentity(d,model,NativeOutput::AccelerationObservation)||!modelIdentity(d,bounds,NativeOutput::AccelerationObservation)||
       !modelIdentity(d,inertial.profile_revision,inertial.source_epoch,inertial.clock_domain)||
       inertial.streams!=std::array<hexapod_bridge::timing::Id,2>{d.streams[1],d.streams[2]})return reject(PhysicalError::ModelMismatch);
    if(!referenceValid(model)||!finite(inertial.imu_origin_body)||!finite(inertial.accelerometer_bias_sensor)||
       !valid(inertial.gravity_magnitude_mps2)||inertial.gravity_magnitude_mps2.lower<=0||
       !nonnegative({inertial.imu_origin_error_m,inertial.bias_norm_error_mps2,inertial.angular_acceleration_bound_radps2,
           bounds.force_rate_mps3,bounds.force_base_error_mps2,bounds.gyro_rate_radps2,bounds.gyro_base_error_radps,
           bounds.attitude_rate_radps,bounds.attitude_base_error_rad}))return reject(PhysicalError::InvalidInput);
    Quaternion q{};for(size_t k=0;k<4;++k)q[k]=attitude.values[k];
    const auto local_imu=normalized(multiply(normalized(model.local_from_vendor),normalized(q)));
    const auto local_body=localBody(model,attitude);const auto body_imu=normalized(model.body_from_imu);
    Vector f{},w{};for(size_t k=0;k<3;++k){f[k]=raw.values[k]-inertial.accelerometer_bias_sensor[k];w[k]=raw.values[k+3];}
    const uint64_t gap=separation(raw.timing,start,end);
    const double angle=up(temporalRadius(bounds.attitude_rate_radps,separation(attitude.timing,start,end),bounds.attitude_base_error_rad)+model.reference_angle_error_rad);
    const double ferror=up(temporalRadius(bounds.force_rate_mps3,gap,bounds.force_base_error_mps2)+inertial.bias_norm_error_mps2);
    const auto force=rotationEnclosure(rotate(local_imu,f),angle,ferror);
    const double werror=up(temporalRadius(bounds.gyro_rate_radps2,gap,bounds.gyro_base_error_radps)+up(norm(w)*chord(model.imu_mount_angle_error_rad)));
    const auto gyro=enclosing(rotate(body_imu,w),werror),lever=enclosing(inertial.imu_origin_body,inertial.imu_origin_error_m);
    const auto centripetal=cross(gyro,cross(gyro,lever));
    const double wn=up(norm(w)+werror),rn=up(norm(inertial.imu_origin_body)+inertial.imu_origin_error_m);
    const double correction_error=up(up(inertial.angular_acceleration_bound_radps2*rn)+up(up(up(wn*wn)*rn)*chord(up(angle+model.imu_mount_angle_error_rad))));
    IVector correction{};
    for(size_t k=0;k<3;++k){Vector axis{};axis[k]=1;const auto column=rotate(local_body,axis);
        for(size_t j=0;j<3;++j)correction[j]=correction[j]+Interval{column[j],column[j]}*centripetal[k];}
    for(size_t k=0;k<3;++k){auto value=force[k]-correction[k]+enclose(0,correction_error);
        if(k==2)value=value-inertial.gravity_magnitude_mps2;
        if(!valid(value))return reject(PhysicalError::Unbounded);
        out.acceleration_local_mps2[k]=value;}
    out.inertial_sha256=inertial.evidence.artifact_sha256;out.geometry_sha256=model.evidence.artifact_sha256;out.temporal_sha256=bounds.evidence.artifact_sha256;
    out.available=true;out.error=PhysicalError::None;return out;
}
} // namespace practical_native
