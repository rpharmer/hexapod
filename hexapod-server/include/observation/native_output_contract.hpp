#pragma once
#include "native_evidence.hpp"

namespace practical_native {
// New output-specific contract. The original Outputs/assess/assessPacket API
// keeps its original combined semantics and historical acceptance rules.
enum class NativeOutput:uint8_t {HeightObservation,AccelerationObservation,VerticalState,PlanarVelocity};
inline uint8_t requiredRoles(NativeOutput output) {
    switch(output){case NativeOutput::HeightObservation:return 0b0101;case NativeOutput::AccelerationObservation:return 0b0110;
        case NativeOutput::VerticalState:return 0b0111;case NativeOutput::PlanarVelocity:return 0b1111;}return 0;
}
inline bool requiredNativePremise(Premise premise,NativeOutput output){
    if(output==NativeOutput::PlanarVelocity)return true;
    switch(premise){
        case Premise::ExposureRegistration:case Premise::RelativeHeadingRegistration:case Premise::FlowUnitsScale:return false;
        case Premise::RangeDatumBias:return output!=NativeOutput::AccelerationObservation;
        case Premise::GyroAccelErrorModel:return output!=NativeOutput::HeightObservation;
        case Premise::ContinuousSessionModel:return output==NativeOutput::VerticalState;
        default:return true;
    }
}
inline Assessment assessNativeOutput(const Descriptor& d,NativeOutput output){
    Assessment result;
    if(d.schema_version!=1||!d.profile_revision||!requiredRoles(output)){result.error=Error::InvalidDescriptor;return result;}
    for(size_t i=0;i<kPremises;++i){const auto& e=d.evidence[i];
        if(uint8_t(e.state)>3||((e.state==State::Supported||e.state==State::Contradicted)&&!nonzero(e.artifact_sha256))){result.error=Error::InvalidDescriptor;return result;}
        if(!requiredNativePremise(Premise(i),output))continue;
        const uint32_t bit=uint32_t(1)<<i;result.required|=bit;
        if(e.state==State::Unknown)result.unknown|=bit;
        if(e.state==State::Declared)result.declared|=bit;
        if(e.state==State::Contradicted)result.contradicted|=bit;
    }
    if(!d.source_epoch){result.error=Error::UnknownSourceEpoch;return result;}
    if(!hexapod_bridge::timing::nonzero(d.clock_domain)){result.error=Error::UnknownClockDomain;return result;}
    for(size_t r=0;r<4;++r)if((requiredRoles(output)&(1<<r))&&!hexapod_bridge::timing::nonzero(d.streams[r])){result.error=Error::UnknownStream;return result;}
    result.prerequisites_supported=!(result.unknown|result.declared|result.contradicted);
    result.error=result.prerequisites_supported?Error::None:Error::UnsupportedPremises;return result;
}
inline bool nativeStamp(const Descriptor& d,const hexapod_bridge::timing::Evidence& stamp,size_t role,uint64_t epoch,uint64_t received){
    using namespace hexapod_bridge::timing;
    constexpr std::array<Role,4> roles{Role::Sonar,Role::ImuRaw,Role::ImuQuaternion,Role::Flow};
    return role<4&&epoch==d.source_epoch&&received&&valid(stamp)&&stamp.role==roles[role]&&stamp.clock_domain==d.clock_domain&&
        stamp.stream==d.streams[role]&&stamp.basis==Basis::AcquisitionBoundsUnqualified&&stamp.latest_end_us<=received&&
        (role==3?stamp.integration_us>0:stamp.integration_us==0);
}
} // namespace practical_native
