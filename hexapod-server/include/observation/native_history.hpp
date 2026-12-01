#pragma once
#include "native_interval_inputs.hpp"
#include "native_output_contract.hpp"
#include <optional>

namespace practical_native {
// Bounded evidence retention, NOT an acquisition-order estimator. Intersecting
// acquisition intervals remain intersecting; sorting by sequence is an identity
// index, never a choice of the true sample time within an interval.
struct HistorySample {
    hexapod_bridge::timing::Evidence timing{};
    std::array<double,6> values{}; // range; force/gyro; wxyz; raw flow, by role
    uint8_t quality{};
};
enum class HistoryError:uint8_t {
    None,NotConfigured,InvalidSample,IdentityMismatch,ClockReversed,
    ConflictingIdentity,SequenceTimeConflict,SourceFault,MissingFlow,MissingSupport,
    Evicted,IntervalUnavailable
};
inline const char* name(HistoryError error) {
    constexpr std::array<const char*,12> names{"none","history_not_configured","history_invalid_sample",
        "history_identity_mismatch","history_clock_reversed","history_conflicting_identity",
        "history_sequence_time_conflict","history_source_fault","history_flow_missing",
        "history_support_missing","history_evicted","history_interval_unavailable"};
    return size_t(error)<names.size()?names[size_t(error)]:"history_invalid_error";
}
inline std::optional<size_t> historyRole(hexapod_bridge::timing::Role role) {
    using R=hexapod_bridge::timing::Role;
    switch(role){case R::Sonar:return 0;case R::ImuRaw:return 1;case R::ImuQuaternion:return 2;case R::Flow:return 3;default:return {};}
}
inline bool sameTiming(const hexapod_bridge::timing::Evidence& a,const hexapod_bridge::timing::Evidence& b) {
    return a.version==b.version&&a.clock_domain==b.clock_domain&&a.stream==b.stream&&a.sequence==b.sequence&&
        a.earliest_end_us==b.earliest_end_us&&a.latest_end_us==b.latest_end_us&&a.integration_us==b.integration_us&&
        a.basis==b.basis&&a.role==b.role;
}
inline bool sameSample(const HistorySample& a,const HistorySample& b) {
    return sameTiming(a.timing,b.timing)&&a.values==b.values&&a.quality==b.quality;
}
inline bool validSample(const HistorySample& sample) {
    const auto role=historyRole(sample.timing.role);
    if(!role||!hexapod_bridge::timing::valid(sample.timing)||
       sample.timing.basis!=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified)return false;
    const size_t count=std::array<size_t,4>{1,6,4,2}[*role];
    for(size_t i=0;i<6;++i)if(!std::isfinite(sample.values[i])||(i>=count&&sample.values[i]!=0))return false;
    if(*role!=3&&(sample.quality||sample.timing.integration_us))return false;
    if(*role==3&&!sample.timing.integration_us)return false;
    if(*role==0&&!(sample.values[0]>0))return false;
    if(*role==2){double norm=0;for(size_t i=0;i<4;++i)norm=std::hypot(norm,sample.values[i]);if(norm<.5||norm>1.5)return false;}
    return true;
}
struct HistoryStatistics {
    uint64_t inserted{},duplicates{},reordered{},evictions{},discarded_old{},faults{};
    std::array<uint64_t,4> retained_sequence_gaps{};
    std::array<size_t,4> retained{};
};
struct HistoryView {
    PreparedNativeIntervals intervals{};
    Hash temporal_model_sha256{};
    HistoryStatistics statistics{};
    HistoryError error{HistoryError::NotConfigured};
    uint64_t epoch{},flow_sequence{},evaluated_us{};
    bool available{};
    static constexpr bool native_qualified=false,uncertainty_qualified=false,control_authority=false;
};
enum class HistoryAdmission:uint8_t {IdentityOnly};
template<size_t Capacity=32> class NativeHistory {
    static_assert(Capacity>=2&&Capacity<=256);
    struct Channel {std::array<HistorySample,Capacity> samples{};size_t count{};uint64_t evicted_through{},evicted_end_lower_us{};};
public:
    explicit NativeHistory(const Descriptor& descriptor):descriptor_(descriptor) {
        if(!assess(descriptor,Outputs::HeightAndPlanarVelocity,Session::Continuous).prerequisites_supported)
            terminal_=HistoryError::NotConfigured;
    }
    NativeHistory(const Descriptor& descriptor,NativeOutput output):descriptor_(descriptor){
        if(!assessNativeOutput(descriptor,output).prerequisites_supported)terminal_=HistoryError::NotConfigured;
    }
    NativeHistory(const Descriptor& descriptor,HistoryAdmission):descriptor_(descriptor){
        // Storage/integrity only, never model or estimator admission. Every
        // projector must still check its output-specific physical premises.
        if(descriptor.schema_version!=1||!descriptor.profile_revision||!descriptor.source_epoch||
           !hexapod_bridge::timing::nonzero(descriptor.clock_domain))terminal_=HistoryError::NotConfigured;
        for(const auto& e:descriptor.evidence)if(uint8_t(e.state)>3||
            ((e.state==State::Supported||e.state==State::Contradicted)&&!nonzero(e.artifact_sha256)))terminal_=HistoryError::NotConfigured;
    }
    std::optional<HistorySample> latest(size_t role)const{
        if(terminal_!=HistoryError::None||role>=4||!channels_[role].count)return {};
        return channels_[role].samples[channels_[role].count-1];
    }
    size_t count(size_t role)const{return terminal_==HistoryError::None&&role<4?channels_[role].count:0;}
    std::optional<HistorySample> at(size_t role,size_t index)const{
        if(index>=count(role))return {};
        return channels_[role].samples[index];
    }
    std::optional<HistorySample> closest(size_t role,uint64_t start,uint64_t end)const{
        if(!start||end<start)return {};
        std::optional<HistorySample> best;uint64_t separation=UINT64_MAX;
        for(size_t i=0;i<count(role);++i){const auto& value=channels_[role].samples[i];
            const uint64_t distance=std::max(absoluteDifference(value.timing.earliest_end_us,end),absoluteDifference(value.timing.latest_end_us,start));
            if(!best||distance<separation){best=value;separation=distance;}}
        return best;
    }
    // A new epoch/profile requires a new explicitly constructed history. There
    // is no implicit reconnect/reset capable of reviving old evidence.
    HistoryError insert(const HistorySample& sample,uint64_t epoch,uint64_t received_us) {
        if(terminal_!=HistoryError::None)return terminal_;
        if(!received_us||received_us<last_received_us_)return fail(HistoryError::ClockReversed);
        last_received_us_=received_us;
        if(!validSample(sample)||sample.timing.latest_end_us>received_us)return fail(HistoryError::InvalidSample);
        const size_t role=*historyRole(sample.timing.role);
        if(epoch!=descriptor_.source_epoch||sample.timing.clock_domain!=descriptor_.clock_domain||
           sample.timing.stream!=descriptor_.streams[role])return fail(HistoryError::IdentityMismatch);
        auto& channel=channels_[role];const auto& stamp=sample.timing;
        size_t position=0;while(position<channel.count&&channel.samples[position].timing.sequence<stamp.sequence)++position;
        if(position<channel.count&&channel.samples[position].timing.sequence==stamp.sequence){
            if(!sameSample(sample,channel.samples[position]))return fail(HistoryError::ConflictingIdentity);
            ++statistics_.duplicates;return HistoryError::None;
        }
        if(stamp.sequence<=channel.evicted_through||(channel.count==Capacity&&position==0)){
            ++statistics_.discarded_old;return HistoryError::Evicted;
        }
        // The sequence needs SOME nondecreasing end-time assignment. Neither
        // endpoint individually has to be monotone: nested uncertainty bounds
        // are legitimate. Check the entire retained chain (adjacent overlap
        // alone misses nonlocal contradictions), without narrowing its stamps.
        uint64_t feasible_end=channel.evicted_end_lower_us;
        for(size_t i=0;i<=channel.count;++i){
            const auto& e=i==position?stamp:channel.samples[i<position?i:i-1].timing;
            feasible_end=std::max(feasible_end,e.earliest_end_us);
            if(feasible_end>e.latest_end_us)return fail(HistoryError::SequenceTimeConflict);
        }
        if(position<channel.count)++statistics_.reordered;
        if(channel.count==Capacity){
            channel.evicted_through=channel.samples[0].timing.sequence;
            channel.evicted_end_lower_us=std::max(channel.evicted_end_lower_us,channel.samples[0].timing.earliest_end_us);
            for(size_t i=1;i<Capacity;++i)channel.samples[i-1]=channel.samples[i];
            --channel.count;--position;++statistics_.evictions;
        }
        for(size_t i=channel.count;i>position;--i)channel.samples[i]=channel.samples[i-1];
        channel.samples[position]=sample;++channel.count;++statistics_.inserted;return HistoryError::None;
    }
    void sourceFault(){if(terminal_==HistoryError::None)fail(HistoryError::SourceFault);}
    HistoryError terminal()const{return terminal_;}
    HistoryStatistics statistics()const {
        auto out=statistics_;
        for(size_t r=0;r<4;++r){const auto& c=channels_[r];out.retained[r]=c.count;
            if(c.count)out.retained_sequence_gaps[r]=c.samples[c.count-1].timing.sequence-c.samples[0].timing.sequence-uint64_t(c.count-1);}
        return out;
    }
    HistoryView query(uint64_t now,const TemporalMotionBounds& bounds,uint64_t flow_sequence=0)const {
        HistoryView out;out.statistics=statistics();out.epoch=descriptor_.source_epoch;out.evaluated_us=now;
        const auto reject=[&](HistoryError error){out.error=error;return out;};
        if(terminal_!=HistoryError::None)return reject(terminal_);
        if(!now||now<last_received_us_)return reject(HistoryError::ClockReversed);
        const auto& flow=channels_[3];
        if(!flow.count)return reject(HistoryError::MissingFlow);
        const HistorySample* selected_flow=nullptr;
        for(size_t i=0;i<flow.count;++i)if(!flow_sequence||flow.samples[i].timing.sequence==flow_sequence)selected_flow=&flow.samples[i];
        if(!selected_flow)return reject(flow_sequence<=flow.evicted_through?HistoryError::Evicted:HistoryError::MissingFlow);
        NativeIntervalPacket packet;packet.now_us=now;packet.epoch=descriptor_.source_epoch;
        packet.timing[3]=selected_flow->timing;out.flow_sequence=selected_flow->timing.sequence;
        packet.payload.flow_raw={selected_flow->values[0],selected_flow->values[1]};packet.payload.flow_quality=selected_flow->quality;
        const uint64_t start=selected_flow->timing.earliest_end_us-selected_flow->timing.integration_us,end=selected_flow->timing.latest_end_us;
        for(size_t r=0;r<3;++r){
            const auto& c=channels_[r];const HistorySample* best=nullptr;uint64_t best_separation=UINT64_MAX;
            for(size_t i=0;i<c.count;++i){const auto& s=c.samples[i];const auto& e=s.timing;
                if(e.latest_end_us>now||now-e.earliest_end_us>(r==0?150000:50000))continue;
                const uint64_t separation=std::max(absoluteDifference(e.earliest_end_us,end),absoluteDifference(e.latest_end_us,start));
                // Stable tie-break is source sequence, never arrival order.
                if(!best||separation<best_separation||(separation==best_separation&&e.sequence<best->timing.sequence)){
                    best=&s;best_separation=separation;}
            }
            if(!best)return reject(HistoryError::MissingSupport);
            packet.timing[r]=best->timing;
            if(r==0)packet.payload.range_m=best->values[0];
            if(r==1)for(size_t k=0;k<3;++k){packet.payload.specific_force_sensor_mps2[k]=best->values[k];packet.payload.gyro_sensor_radps[k]=best->values[k+3];}
            if(r==2)for(size_t k=0;k<4;++k)packet.payload.quaternion_vendor[k]=best->values[k];
        }
        out.intervals=prepareNativeIntervals(descriptor_,packet,bounds);
        out.temporal_model_sha256=bounds.evidence.artifact_sha256;
        out.available=out.intervals.prepared;out.error=out.available?HistoryError::None:HistoryError::IntervalUnavailable;return out;
    }
private:
    HistoryError fail(HistoryError error){terminal_=error;++statistics_.faults;return error;}
    Descriptor descriptor_;std::array<Channel,4> channels_{};
    HistoryStatistics statistics_{};HistoryError terminal_{HistoryError::None};uint64_t last_received_us_{};
};
} // namespace practical_native
