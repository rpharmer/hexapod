#pragma once
#include "native_evidence.hpp"
#include "body_imu_observation.hpp"
#include "optical_flow_observation.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace practical_native {
// Temporal input preparation only, deliberately NOT the synthetic block-v1
// estimator's Input type, a pose estimate, covariance, or runtime selector.
// Force/gyro remain sensor-local and the quaternion keeps its vendor reference.
struct IntervalPayload {
    double range_m{};
    std::array<double,3> specific_force_sensor_mps2{},gyro_sensor_radps{};
    std::array<double,4> quaternion_vendor{};
    std::array<double,2> flow_raw{};
    uint8_t flow_quality{};
};
struct NativeIntervalPacket {
    std::array<hexapod_bridge::timing::Evidence,4> timing{};
    uint64_t epoch{},now_us{};
    IntervalPayload payload{};
};
struct TemporalMotionBounds {
    // Evidence identifies a reviewed bound over the WHOLE possible time span,
    // not a derivative estimated from just two conveniently aligned samples.
    Evidence evidence{};
    uint64_t profile_revision{},source_epoch{};
    hexapod_bridge::timing::Id clock_domain{};
    std::array<hexapod_bridge::timing::Id,4> streams{};
    // Force/gyro derivative and base-error limits are Euclidean-norm bounds;
    // attitude is a rotation-angle bound, not independent Euler-axis errors.
    double range_rate_mps{},force_rate_mps3{},gyro_rate_radps2{},attitude_rate_radps{};
    double range_base_error_m{},force_base_error_mps2{},gyro_base_error_radps{},attitude_base_error_rad{};
};
enum class IntervalError:uint8_t { None,Prerequisite,MissingMotionBounds,InvalidPayload,InvalidBounds,ExposureTooOld,UnboundedArithmetic,
    SourceUnavailable,SourceIdentityMismatch,SyntheticProvenance,BoundsProfileMismatch };
inline const char* name(IntervalError error) {
    constexpr std::array<const char*,11> names{"none","native_prerequisite_missing","motion_bounds_missing",
        "invalid_native_payload","invalid_temporal_bounds","exposure_start_stale","unbounded_temporal_arithmetic",
        "native_source_unavailable","native_view_identity_mismatch","synthetic_view_is_not_native","motion_bound_profile_mismatch"};
    return uint8_t(error)<names.size()?names[uint8_t(error)]:"invalid_interval_error";
}
struct PreparedNativeIntervals {
    Assessment prerequisites{};IntervalError error{IntervalError::Prerequisite};
    std::array<hexapod_bridge::timing::Evidence,4> original_timing{};
    IntervalPayload original_payload{};
    // Union of ALL possible exposure starts/ends, not the midpoint of it.
    uint64_t exposure_earliest_start_us{},exposure_latest_end_us{};
    std::array<uint64_t,3> maximum_separation_us{}; // range, raw IMU, quaternion
    double range_radius_m{},force_norm_radius_mps2{},gyro_norm_radius_radps{},attitude_rotation_radius_rad{};
    bool prepared{};
    static constexpr bool native_qualified=false,uncertainty_qualified=false,control_authority=false;
};
inline uint64_t absoluteDifference(uint64_t a,uint64_t b){return a>b?a-b:b-a;}
inline double temporalRadius(double rate,uint64_t separation,double base) {
    // Outward-round each non-negative arithmetic operation. Separation is
    // bounded by the existing 50/150 ms age tests, exactly representable here.
    const double infinity=std::numeric_limits<double>::infinity();
    double product=rate&&separation?std::nextafter(rate*double(separation),infinity):0;
    const double variation=product?std::nextafter(product/1000000.,infinity):0;
    return base&&variation?std::nextafter(base+variation,infinity):base+variation;
}
inline PreparedNativeIntervals prepareNativeIntervals(const Descriptor& descriptor,const NativeIntervalPacket& packet,
                                                       const TemporalMotionBounds& bounds) {
    PreparedNativeIntervals out;out.original_timing=packet.timing;
    out.prerequisites=assessPacket(descriptor,Outputs::HeightAndPlanarVelocity,Session::Continuous,
        packet.timing,packet.epoch,packet.now_us);
    if(!out.prerequisites.prerequisites_supported)return out;
    if(bounds.evidence.state!=State::Supported||!nonzero(bounds.evidence.artifact_sha256)) {
        out.error=IntervalError::MissingMotionBounds;return out;
    }
    if(bounds.profile_revision!=descriptor.profile_revision||bounds.source_epoch!=descriptor.source_epoch||
       bounds.clock_domain!=descriptor.clock_domain||bounds.streams!=descriptor.streams) {
        out.error=IntervalError::BoundsProfileMismatch;return out;
    }
    const std::array<double,8> limits{bounds.range_rate_mps,bounds.force_rate_mps3,bounds.gyro_rate_radps2,bounds.attitude_rate_radps,
        bounds.range_base_error_m,bounds.force_base_error_mps2,bounds.gyro_base_error_radps,bounds.attitude_base_error_rad};
    for(double value:limits)if(!std::isfinite(value)||value<0){out.error=IntervalError::InvalidBounds;return out;}
    const auto& p=packet.payload;
    bool finite=std::isfinite(p.range_m)&&p.range_m>0;
    for(double value:p.specific_force_sensor_mps2)finite=finite&&std::isfinite(value);
    for(double value:p.gyro_sensor_radps)finite=finite&&std::isfinite(value);
    for(double value:p.flow_raw)finite=finite&&std::isfinite(value);
    double norm=0;for(double value:p.quaternion_vendor){finite=finite&&std::isfinite(value);norm=std::hypot(norm,value);}
    if(!finite||norm<.5||norm>1.5){out.error=IntervalError::InvalidPayload;return out;}
    const auto& flow=packet.timing[3];
    out.exposure_earliest_start_us=flow.earliest_end_us-flow.integration_us;
    out.exposure_latest_end_us=flow.latest_end_us;
    // assessPacket protects end times. Preserve the existing fast bound also
    // for the oldest possible exposure start; do not renew it to a midpoint.
    if(packet.now_us-out.exposure_earliest_start_us>50000){out.error=IntervalError::ExposureTooOld;return out;}
    for(size_t role=0;role<3;++role) {
        const auto& sample=packet.timing[role];
        out.maximum_separation_us[role]=std::max(absoluteDifference(sample.earliest_end_us,out.exposure_latest_end_us),
            absoluteDifference(sample.latest_end_us,out.exposure_earliest_start_us));
    }
    out.range_radius_m=temporalRadius(bounds.range_rate_mps,out.maximum_separation_us[0],bounds.range_base_error_m);
    out.force_norm_radius_mps2=temporalRadius(bounds.force_rate_mps3,out.maximum_separation_us[1],bounds.force_base_error_mps2);
    out.gyro_norm_radius_radps=temporalRadius(bounds.gyro_rate_radps2,out.maximum_separation_us[1],bounds.gyro_base_error_radps);
    out.attitude_rotation_radius_rad=temporalRadius(bounds.attitude_rate_radps,out.maximum_separation_us[2],bounds.attitude_base_error_rad);
    for(double radius:{out.range_radius_m,out.force_norm_radius_mps2,out.gyro_norm_radius_radps,out.attitude_rotation_radius_rad})
        if(!std::isfinite(radius)){out.error=IntervalError::UnboundedArithmetic;return out;}
    out.original_payload=p;out.prepared=true;out.error=IntervalError::None;return out;
}
// Structural decode/binding of existing read-only source views. The source
// owners remain responsible for authenticated transport; a View is not a new
// authentication certificate. This function never infers acquisition times
// from their receipt ages, maps beam range to chassis height, rotates frames,
// calibrates flow units, or constructs the synthetic estimator Input.
inline PreparedNativeIntervals prepareNativeViews(const Descriptor& descriptor,
    const hexapod_bridge::sonar::View& range,const hexapod_bridge::body_imu::View& imu,
    const hexapod_bridge::flow::View& flow,const std::array<hexapod_bridge::timing::Evidence,4>& timing,
    uint64_t epoch,uint64_t now,const TemporalMotionBounds& bounds) {
    namespace s=hexapod_bridge::sonar;namespace i=hexapod_bridge::body_imu;namespace f=hexapod_bridge::flow;
    auto reject=[&](IntervalError error){PreparedNativeIntervals out;out.error=error;out.original_timing=timing;return out;};
    if(range.simulated||imu.sample.recorded||flow.simulated||flow.sample.protocol==f::Protocol::IdealSim)
        return reject(IntervalError::SyntheticProvenance);
    if(!range.fresh||range.health!="fresh_unqualified"||!range.age_upper_us||*range.age_upper_us>150000||
       !s::valid(range.sample)||range.sample.status!=s::Status::Plausible||
       !imu.peer_authenticated||imu.health!="fresh_unqualified"||!i::valid(imu.sample)||imu.sample.status!=i::Status::Receiving||
       !imu.fresh[0]||!imu.fresh[1]||!imu.age_upper_us[0]||!imu.age_upper_us[1]||
       *imu.age_upper_us[0]>50000||*imu.age_upper_us[1]>50000||
       !flow.flow_fresh||flow.health!="fresh_unqualified"||!flow.flow_age_upper_us||*flow.flow_age_upper_us>50000||
       !f::valid(flow.sample)||flow.sample.status!=f::Status::Receiving)
        return reject(IntervalError::SourceUnavailable);
    if(timing[0].stream!=range.sample.stream||timing[0].sequence!=range.sample.sequence||
       timing[1].stream!=imu.sample.stream||timing[1].sequence!=imu.sample.channel_sequence[0]||
       timing[2].stream!=imu.sample.stream||timing[2].sequence!=imu.sample.channel_sequence[1]||
       timing[3].stream!=flow.sample.stream||timing[3].sequence!=flow.sample.flow_sequence)
        return reject(IntervalError::SourceIdentityMismatch);
    const auto raw=i::decode_channel(imu.sample.wire[0],0),quaternion=i::decode_channel(imu.sample.wire[1],1);
    if(!raw.valid||!quaternion.valid)return reject(IntervalError::InvalidPayload);
    NativeIntervalPacket packet;packet.timing=timing;packet.epoch=epoch;packet.now_us=now;
    packet.payload.range_m=range.sample.distance_m;
    for(size_t k=0;k<3;++k){packet.payload.specific_force_sensor_mps2[k]=raw.values[k];packet.payload.gyro_sensor_radps[k]=raw.values[k+3];}
    for(size_t k=0;k<4;++k)packet.payload.quaternion_vendor[k]=quaternion.values[k];
    packet.payload.flow_raw={double(flow.sample.raw_x),double(flow.sample.raw_y)};packet.payload.flow_quality=flow.sample.quality;
    return prepareNativeIntervals(descriptor,packet,bounds);
}
} // namespace practical_native
