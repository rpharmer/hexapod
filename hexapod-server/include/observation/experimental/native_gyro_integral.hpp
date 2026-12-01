#pragma once
// Test-local algebra kernel and original-source proof factory. No history
// registration, flow-solver integration or runtime selection. Kernel inputs
// are DECLARED local-from-body endpoint rotations and a bound on the NORM of
// body angular velocity over the entire interval, not its components.
#include "native_exposure_transport.hpp"
#include <numbers>

namespace practical_native::experimental {
struct DeclaredBodyGyroIntegral {
    std::array<NativeEnclosure,3> integral_rad{};
    double noncommuting_remainder_rad{},endpoint_error_rad{};
    bool available{};
    static constexpr bool source_proof=false,control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
inline DeclaredBodyGyroIntegral encloseDeclaredBodyGyroIntegral(geometry_detail::Quaternion start,geometry_detail::Quaternion end,
    double start_angle_error,double end_angle_error,double omega_norm_bound,double duration_s){
    using namespace geometry_detail;DeclaredBodyGyroIntegral out;
    if(!rotation(start)||!rotation(end)||!physical_detail::nonnegative({start_angle_error,end_angle_error,omega_norm_bound})||
        !std::isfinite(duration_s)||duration_s<=0)return out;
    const double path_angle=up(omega_norm_bound*duration_s),endpoint_angles=up(start_angle_error+end_angle_error);
    // A unique short quaternion lift is required. Do not silently use a
    // principal logarithm on an interval that may contain a full/wrapped turn.
    if(!std::isfinite(path_angle)||up(path_angle+endpoint_angles)>=std::numbers::pi)return out;
    start=normalized(start);end=normalized(end);start={start[0],-start[1],-start[2],-start[3]};
    auto delta=normalized(multiply(start,end));if(delta[0]<0)for(auto& x:delta)x=-x;
    const double vector_norm=std::hypot(delta[1],delta[2],delta[3]);
    if(2*std::atan2(vector_norm,delta[0])>up(path_angle+endpoint_angles))return out;
    // q_rel'=q_rel*(0,omega)/2 and ||q_rel(t)-1|| <= W*t/2.
    // Integrating the residual gives
    // ||integral omega dt - 2*vec(q_rel(T))|| <= W^2*T^2/4.
    // This includes coning/noncommutativity; log(R0^T R1) is NOT substituted
    // for the body gyro integral. Endpoint quaternion chord errors add by
    // the product norm; shared errors are bounded, not independently averaged.
    out.noncommuting_remainder_rad=up(up(path_angle*path_angle)*.25);
    const double chord0=up(2*std::sin(start_angle_error*.25)),chord1=up(2*std::sin(end_angle_error*.25));
    out.endpoint_error_rad=up(2*up(chord0+chord1));
    const double radius=up(out.noncommuting_remainder_rad+out.endpoint_error_rad);
    for(size_t k=0;k<3;++k){out.integral_rad[k]=exposure_detail::intersect(enclose(2*delta[k+1],radius),{-path_angle,path_angle});
        if(!valid(out.integral_rad[k]))return out;}
    out.available=true;return out;
}
struct AttitudeBodyGyroIntegral {
    DeclaredBodyGyroIntegral bound{};
    std::array<hexapod_bridge::timing::Evidence,2> original_attitude{};
    Hash geometry_sha256{},temporal_sha256{};
    uint64_t start_us{},end_us{},evaluated_us{},epoch{};
    PhysicalError error{PhysicalError::Prerequisite};bool available{};
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
inline AttitudeBodyGyroIntegral projectAttitudeBodyGyroIntegral(const Descriptor& d,const HistorySample& start_attitude,const HistorySample& end_attitude,
    uint64_t epoch,uint64_t now,uint64_t start,uint64_t end,const TemporalMotionBounds& t,const NativeGeometryProfile& g){
    using namespace physical_detail;using namespace geometry_detail;AttitudeBodyGyroIntegral out;
    out.original_attitude={start_attitude.timing,end_attitude.timing};out.start_us=start;out.end_us=end;out.evaluated_us=now;out.epoch=epoch;
    out.geometry_sha256=g.evidence.artifact_sha256;out.temporal_sha256=t.evidence.artifact_sha256;
    const auto reject=[&](PhysicalError error){out.error=error;return out;};
    if(!assessNativeOutput(d,NativeOutput::PlanarVelocity).prerequisites_supported)return out;
    if(!nativeStamp(d,start_attitude.timing,2,epoch,now)||!nativeStamp(d,end_attitude.timing,2,epoch,now))return reject(PhysicalError::Identity);
    if(!validSample(start_attitude)||!validSample(end_attitude)||!start||end<=start||end>now)return reject(PhysicalError::InvalidInput);
    if(now-start>50000||now-start_attitude.timing.earliest_end_us>50000||now-end_attitude.timing.earliest_end_us>50000)return reject(PhysicalError::Stale);
    if(!supported(g.evidence)||!supported(t.evidence))return reject(PhysicalError::MissingModel);
    if(!modelIdentity(d,g,NativeOutput::PlanarVelocity)||!modelIdentity(d,t,NativeOutput::PlanarVelocity))return reject(PhysicalError::ModelMismatch);
    if(!referenceValid(g)||!nonnegative({t.attitude_rate_radps,t.attitude_base_error_rad}))return reject(PhysicalError::InvalidInput);
    const auto error=[&](const HistorySample& p,uint64_t at){return up(temporalRadius(t.attitude_rate_radps,separation(p.timing,at,at),t.attitude_base_error_rad)+
        up(g.imu_mount_angle_error_rad+g.reference_angle_error_rad));};
    out.bound=encloseDeclaredBodyGyroIntegral(localBody(g,start_attitude),localBody(g,end_attitude),error(start_attitude,start),error(end_attitude,end),
        t.attitude_rate_radps,double(end-start)*1e-6);
    if(!out.bound.available)return reject(PhysicalError::GeometryDomain);
    out.available=true;out.error=PhysicalError::None;return out;
}
} // namespace practical_native::experimental
