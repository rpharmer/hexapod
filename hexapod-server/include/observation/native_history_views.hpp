#pragma once
#include "native_history.hpp"

namespace practical_native {
enum class DecodeError:uint8_t {None,Prerequisite,Unavailable,SyntheticProvenance,TimingIdentity,InvalidPayload,SourceFault};
struct DecodedNativeHistory {
    std::array<HistorySample,4> samples{};
    std::array<DecodeError,4> errors{};
    uint8_t present_mask{},source_fault_mask{};
};
// Adapter only: emits each independently fresh native channel, not a synthetic
// simultaneous four-channel packet. The source owners must authenticate their
// transports; these View structs do not themselves certify authentication.
// SourceFault must be forwarded as a worker SourceFault, not silently skipped.
inline DecodedNativeHistory decodeNativeHistoryViews(const Descriptor& descriptor,
    const hexapod_bridge::sonar::View& range,const hexapod_bridge::body_imu::View& imu,
    const hexapod_bridge::flow::View& flow,const std::array<hexapod_bridge::timing::Evidence,4>& timing) {
    namespace s=hexapod_bridge::sonar;namespace i=hexapod_bridge::body_imu;namespace f=hexapod_bridge::flow;
    DecodedNativeHistory out;
    if(!assess(descriptor,Outputs::HeightAndPlanarVelocity,Session::Continuous).prerequisites_supported){out.errors.fill(DecodeError::Prerequisite);return out;}
    for(size_t r=0;r<4;++r){
        auto& sample=out.samples[r];sample.timing=timing[r];auto& error=out.errors[r];
        const bool synthetic=r==0?range.simulated:r<3?imu.sample.recorded:flow.simulated||flow.sample.protocol==f::Protocol::IdealSim;
        if(synthetic){error=DecodeError::SyntheticProvenance;continue;}
        const bool fault=r==0?(range.sample.status==s::Status::SourceFault||range.sample.status==s::Status::Stopped):r<3?
            (!imu.peer_authenticated||imu.sample.status==i::Status::SourceFault||imu.sample.status==i::Status::TimeFault||imu.sample.status==i::Status::Stopped):
            (flow.sample.status==f::Status::SourceFault||flow.sample.status==f::Status::TimeFault||flow.sample.status==f::Status::Stopped);
        if(fault){error=DecodeError::SourceFault;out.source_fault_mask|=uint8_t(1<<r);continue;}
        const bool fresh=r==0?(range.fresh&&range.health=="fresh_unqualified"&&range.age_upper_us&&*range.age_upper_us<=150000&&
            s::valid(range.sample)&&range.sample.status==s::Status::Plausible):r<3?
            (imu.health=="fresh_unqualified"&&imu.fresh[r-1]&&imu.age_upper_us[r-1]&&*imu.age_upper_us[r-1]<=50000&&i::valid(imu.sample)&&imu.sample.status==i::Status::Receiving):
            (flow.flow_fresh&&flow.health=="fresh_unqualified"&&flow.flow_age_upper_us&&*flow.flow_age_upper_us<=50000&&f::valid(flow.sample)&&flow.sample.status==f::Status::Receiving);
        if(!fresh){error=DecodeError::Unavailable;continue;}
        const auto stream=r==0?range.sample.stream:r<3?imu.sample.stream:flow.sample.stream;
        const uint64_t sequence=r==0?range.sample.sequence:r<3?imu.sample.channel_sequence[r-1]:flow.sample.flow_sequence;
        if(timing[r].clock_domain!=descriptor.clock_domain||timing[r].stream!=descriptor.streams[r]||timing[r].stream!=stream||
           timing[r].sequence!=sequence||historyRole(timing[r].role)!=std::optional<size_t>(r)){
            error=DecodeError::TimingIdentity;continue;}
        if(r==0)sample.values[0]=range.sample.distance_m;
        else if(r<3){const auto decoded=i::decode_channel(imu.sample.wire[r-1],r-1);
            if(!decoded.valid){error=DecodeError::InvalidPayload;continue;}
            for(size_t k=0;k<(r==1?6:4);++k)sample.values[k]=decoded.values[k];}
        else{sample.values[0]=flow.sample.raw_x;sample.values[1]=flow.sample.raw_y;sample.quality=flow.sample.quality;}
        if(!validSample(sample)){error=DecodeError::InvalidPayload;continue;}
        out.present_mask|=uint8_t(1<<r);
    }
    return out;
}
} // namespace practical_native
