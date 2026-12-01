#pragma once
#include "native_observation_timing.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace practical_native {
// Readiness/integrity metadata only. A supported checklist is NOT a statistical
// qualification, authenticated calibration certificate or estimator selector.
// Artifact hashes identify evidence for review; they do not verify its claims.
enum class State:uint8_t { Unknown,Declared,Supported,Contradicted };
enum class Premise:uint8_t { CaptureIntegrity,Mounting,AcquisitionTiming,ExposureRegistration,
    AttitudeErrorModel,GyroAccelErrorModel,TemporalErrorModel,RelativeHeadingRegistration,
    RangeDatumBias,FlowUnitsScale,MotionReference,ContinuousSessionModel,Count };
inline constexpr size_t kPremises=static_cast<size_t>(Premise::Count);
inline constexpr std::array<std::string_view,kPremises> kNames{
    "capture_integrity","mounting","acquisition_timing","exposure_registration",
    "attitude_error_model","gyro_accel_error_model","temporal_error_model","relative_heading_registration",
    "range_datum_bias","flow_units_scale","motion_reference","continuous_session_model"};
using Hash=std::array<uint8_t,32>;
struct Evidence {State state{State::Unknown};Hash artifact_sha256{};};
enum class Outputs:uint8_t { Height,HeightAndPlanarVelocity };
enum class Session:uint8_t { BoundedEpisode,Continuous };
struct Descriptor {
    uint32_t schema_version{1};uint64_t profile_revision{},source_epoch{};
    hexapod_bridge::timing::Id clock_domain{};
    // Stream order: sonar, raw IMU, quaternion IMU, optical flow. These are
    // source/channel identities, not a single receive-time identity.
    std::array<hexapod_bridge::timing::Id,4> streams{};
    std::array<Evidence,kPremises> evidence{};
};
enum class Error:uint8_t { None,InvalidDescriptor,UnknownSourceEpoch,UnknownClockDomain,
    UnknownStream,UnsupportedPremises,EpochChanged,InvalidTiming,ClockDomainMismatch,
    SourceIdentityMismatch,ReceiptIsNotAcquisition,FutureEvidence,StaleEvidence,MissingExposure };
inline std::string_view name(Error e){
    constexpr std::array<std::string_view,14> names{"none","invalid_descriptor","unknown_source_epoch","unknown_clock_domain",
        "unknown_stream","unsupported_premises","epoch_changed","invalid_timing","clock_domain_mismatch",
        "source_identity_mismatch","receipt_is_not_acquisition","future_evidence","stale_evidence","missing_exposure"};
    return uint8_t(e)<names.size()?names[uint8_t(e)]:"invalid_error";
}
struct Assessment {
    uint32_t unknown{},declared{},contradicted{},required{};
    Error error{Error::UnsupportedPremises};bool prerequisites_supported{};
    static constexpr bool native_qualified=false,uncertainty_qualified=false,control_authority=false;
};
inline bool nonzero(const Hash& hash){for(auto x:hash)if(x)return true;return false;}
inline bool required(Premise premise,Outputs outputs,Session session){
    if(premise==Premise::ContinuousSessionModel)return session==Session::Continuous;
    if(premise==Premise::ExposureRegistration||premise==Premise::RelativeHeadingRegistration||premise==Premise::FlowUnitsScale)
        return outputs==Outputs::HeightAndPlanarVelocity;
    return true;
}
inline Assessment assess(const Descriptor& d,Outputs outputs,Session session){
    Assessment result;
    if(d.schema_version!=1||!d.profile_revision||uint8_t(outputs)>1||uint8_t(session)>1){result.error=Error::InvalidDescriptor;return result;}
    for(size_t i=0;i<kPremises;++i){
        const auto& evidence=d.evidence[i];
        if(uint8_t(evidence.state)>3||((evidence.state==State::Supported||evidence.state==State::Contradicted)&&!nonzero(evidence.artifact_sha256))){
            result.error=Error::InvalidDescriptor;return result;
        }
        if(!required(static_cast<Premise>(i),outputs,session))continue;
        const uint32_t bit=uint32_t(1)<<i;result.required|=bit;
        if(evidence.state==State::Unknown)result.unknown|=bit;
        if(evidence.state==State::Declared)result.declared|=bit;
        if(evidence.state==State::Contradicted)result.contradicted|=bit;
    }
    if(!d.source_epoch){result.error=Error::UnknownSourceEpoch;return result;}
    if(!hexapod_bridge::timing::nonzero(d.clock_domain)){result.error=Error::UnknownClockDomain;return result;}
    const size_t count=outputs==Outputs::Height?3:4;
    for(size_t i=0;i<count;++i)if(!hexapod_bridge::timing::nonzero(d.streams[i])){result.error=Error::UnknownStream;return result;}
    result.prerequisites_supported=!(result.unknown|result.declared|result.contradicted);
    result.error=result.prerequisites_supported?Error::None:Error::UnsupportedPremises;return result;
}
// Checks acquisition metadata without inventing a point timestamp or choosing
// the midpoint of an uncertain interval. The actual interval-aware native
// projection/estimator admission is a separate, still-unqualified operation.
inline Assessment assessPacket(const Descriptor& d,Outputs outputs,Session session,
    const std::array<hexapod_bridge::timing::Evidence,4>& stamps,uint64_t epoch,uint64_t now){
    auto result=assess(d,outputs,session);
    const auto reject=[&](Error e){result.prerequisites_supported=false;result.error=e;return result;};
    if(result.error!=Error::None)return result;
    if(epoch!=d.source_epoch)return reject(Error::EpochChanged);
    using namespace hexapod_bridge::timing;
    constexpr std::array<Role,4> roles{Role::Sonar,Role::ImuRaw,Role::ImuQuaternion,Role::Flow};
    const size_t count=outputs==Outputs::Height?3:4;
    for(size_t i=0;i<count;++i){const auto& e=stamps[i];
        if(!valid(e)||e.role!=roles[i]||!now)return reject(Error::InvalidTiming);
        if(e.clock_domain!=d.clock_domain)return reject(Error::ClockDomainMismatch);
        if(e.stream!=d.streams[i])return reject(Error::SourceIdentityMismatch);
        // SyntheticExact may never be used to relabel a physical capture.
        if(e.basis!=Basis::AcquisitionBoundsUnqualified)return reject(Error::ReceiptIsNotAcquisition);
        if(e.latest_end_us>now)return reject(Error::FutureEvidence);
        if(now-e.earliest_end_us>(i==0?150000:50000))return reject(Error::StaleEvidence);
        if((i==3&&!e.integration_us)||(i!=3&&e.integration_us))return reject(Error::MissingExposure);
    }
    return result;
}
} // namespace practical_native
