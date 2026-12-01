#pragma once
// Displacement constraint, NOT a velocity observation or renewed sonar reading.
// Same fixed-plane model: h=-R*r_s,z-d*(R*n_s),z + constant plane offset.
#include "native_exposure_transport.hpp"

namespace practical_native::experimental {
struct NativeHeightDifference {
    NativeEnclosure difference_m{};
    std::array<hexapod_bridge::timing::Evidence,3> original_support{};
    Hash geometry_sha256{},temporal_sha256{};
    uint64_t start_us{},end_us{},shift_us{},evaluated_us{},epoch{};
    PhysicalError error{PhysicalError::Prerequisite};bool available{};
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
inline NativeHeightDifference projectNativeHeightDifference(const Descriptor& d,const HistorySample& range,const HistorySample& first,const HistorySample& last,
    uint64_t epoch,uint64_t now,uint64_t start,uint64_t end,uint64_t shift,const TemporalMotionBounds& t,const NativeGeometryProfile& g){
    using namespace geometry_detail;using namespace physical_detail;NativeHeightDifference out;
    out.original_support={range.timing,first.timing,last.timing};out.epoch=epoch;out.evaluated_us=now;out.start_us=start;out.end_us=end;out.shift_us=shift;
    out.geometry_sha256=g.evidence.artifact_sha256;out.temporal_sha256=t.evidence.artifact_sha256;
    const auto reject=[&](PhysicalError error){out.error=error;return out;};
    if(!assessNativeOutput(d,NativeOutput::VerticalState).prerequisites_supported)return out;
    if(!nativeStamp(d,range.timing,0,epoch,now)||!nativeStamp(d,first.timing,2,epoch,now)||!nativeStamp(d,last.timing,2,epoch,now))return reject(PhysicalError::Identity);
    if(!validSample(range)||!validSample(first)||!validSample(last)||!start||end<=start||end>now||shift>now-end)return reject(PhysicalError::InvalidInput);
    if(now-start>50000||now-range.timing.earliest_end_us>150000||now-first.timing.earliest_end_us>50000||now-last.timing.earliest_end_us>50000)return reject(PhysicalError::Stale);
    if(!supported(g.evidence)||!supported(g.flat_horizontal_plane)||!supported(t.evidence)||g.range_geometry!=NativeRangeGeometry::RayOnHorizontalPlane)return reject(PhysicalError::MissingModel);
    if(!modelIdentity(d,g,NativeOutput::VerticalState)||!modelIdentity(d,t,NativeOutput::VerticalState))return reject(PhysicalError::ModelMismatch);
    if(!referenceValid(g)||!rotation(g.body_from_sonar)||!finite(g.sonar_origin_body)||!std::isfinite(g.range_bias_m)||
        !nonnegative({g.sonar_mount_angle_error_rad,g.sonar_origin_error_m,g.range_bias_error_m,t.range_rate_mps,t.range_base_error_m,t.attitude_rate_radps,t.attitude_base_error_rad}))return reject(PhysicalError::InvalidInput);
    const auto error=[&](const HistorySample& sample,uint64_t time){return up(temporalRadius(t.attitude_rate_radps,separation(sample.timing,time,time+shift),t.attitude_base_error_rad)+up(g.imu_mount_angle_error_rad+g.reference_angle_error_rad));};
    const auto R0=localBody(g,first),R1=localBody(g,last);const double a0=error(first,start),a1=error(last,end);
    std::array<Interval,3> row0{},row1{},difference{};
    for(size_t k=0;k<3;++k){Vector axis{};axis[k]=1;row0[k]=rotationEnclosure(rotate(R0,axis),a0)[2];row1[k]=rotationEnclosure(rotate(R1,axis),a1)[2];difference[k]=row1[k]-row0[k];}
    const auto origin=enclosing(g.sonar_origin_body,g.sonar_origin_error_m),beam=enclosing(rotate(normalized(g.body_from_sonar),{0,0,-1}),chord(g.sonar_mount_angle_error_rad));
    const auto distance=enclose(range.values[0]-g.range_bias_m,up(temporalRadius(t.range_rate_mps,separation(range.timing,start,start+shift),t.range_base_error_m)+g.range_bias_error_m));
    const auto n0=dot(row0,beam),n1=dot(row1,beam);
    if(!valid(distance)||distance.lower<=0||!valid(n0)||!valid(n1)||n0.upper>=0||n1.upper>=0)return reject(PhysicalError::GeometryDomain);
    // Shared origin, plane offset and range calibration are not subtracted as
    // two independent noisy heights. True d1-d0 uses the EXISTING Lipschitz
    // range-rate bound over fixed duration, not a sampled range difference.
    const auto cap=exposure_detail::seconds(end-start)*Interval{t.range_rate_mps,t.range_rate_mps};
    out.difference_m=-dot(difference,origin)-distance*dot(difference,beam)-Interval{-cap.upper,cap.upper}*n1;
    if(!valid(out.difference_m))return reject(PhysicalError::Unbounded);
    out.available=true;out.error=PhysicalError::None;return out;
}
} // namespace practical_native::experimental
