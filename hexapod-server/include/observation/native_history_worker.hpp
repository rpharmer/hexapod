#pragma once
#include "native_geometry.hpp"
#include "utils/observation_worker.hpp"

namespace practical_native::async {
enum class Kind:uint8_t {Evidence,Tick,SourceFault};
struct Input {HistorySample sample{};uint64_t epoch{};Kind kind{Kind::Evidence};};
struct Model {Descriptor descriptor{};TemporalMotionBounds temporal{};NativeGeometryProfile geometry{};NativeVerticalMotion vertical{};};
enum class Status:uint8_t {HistoryUnavailable,GeometryUnavailable,Ready,CompletionStale};
struct Payload {
    NativeGeometryObservation observation{};HistoryStatistics history{};
    HistoryError history_error{HistoryError::NotConfigured};GeometryError geometry_error{GeometryError::HistoryUnavailable};
    uint64_t evaluated_us{},queue_us{},compute_us{};
    Status status{Status::HistoryUnavailable};
    // Re-publication/reprojection is NOT another independent measurement.
    bool new_flow_evidence{},support_revised{};
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
using Worker=server_shadow::ObservationWorker<Input,Payload,16>;
static_assert(sizeof(Input)<=4096&&sizeof(Payload)<=2048);

class Processor final:public Worker::Processor {
public:
    explicit Processor(Model model,server_shadow::WorkerClock clock={}):model_(model),history_(model.descriptor),clock_(clock){}
    Worker::Processed process(const Input& input,uint64_t host,std::stop_token stop)override {
        Worker::Processed out;if(stop.stop_requested())return out;
        const uint64_t begin=clock_.now();
        if(!host||begin<host||host<last_host_||begin<last_completion_||uint8_t(input.kind)>2||input.epoch!=model_.descriptor.source_epoch){out.accepted=false;return out;}
        last_host_=host;
        if(input.kind==Kind::SourceFault){history_.sourceFault();out.accepted=false;return out;}
        if(input.kind==Kind::Evidence){const auto inserted=history_.insert(input.sample,input.epoch,host);
            // An unretainable old sample is diagnostic, never an implicit
            // rollback or a replacement of newer retained evidence.
            if(inserted!=HistoryError::None&&inserted!=HistoryError::Evicted&&inserted!=HistoryError::NotConfigured){out.accepted=false;return out;}}
        if(stop.stop_requested())return out;
        const auto h=history_.query(begin,model_.temporal);Payload value;value.history=h.statistics;value.history_error=h.error;
        value.evaluated_us=begin;value.queue_us=begin-host;
        if(h.available){
            value.observation=projectNativeGeometry(model_.descriptor,h,model_.geometry,model_.vertical);
            value.geometry_error=value.observation.error;
            value.status=value.observation.available?Status::Ready:Status::GeometryUnavailable;
            value.new_flow_evidence=!seen_||h.flow_sequence!=last_flow_sequence_;
            if(seen_)for(size_t r=0;r<4;++r)value.support_revised=value.support_revised||!sameTiming(last_support_[r],h.intervals.original_timing[r]);
            last_support_=h.intervals.original_timing;last_flow_sequence_=h.flow_sequence;seen_=true;
        }
        const uint64_t end=clock_.now();if(stop.stop_requested())return out;
        if(end<begin){out.accepted=false;return out;}
        value.compute_us=end-begin;last_completion_=end;
        if(value.observation.available&&(end-value.observation.oldest_fast_us>50000||end-value.observation.oldest_range_us>150000)){
            value.observation.available=false;value.observation.enclosure={};value.status=Status::CompletionStale;}
        out.value=value;out.computed=true;
        // A real observation always retains its oldest support age. Explicit
        // unavailability may publish a status, never an available freshened fit.
        out.last_evidence_us=value.observation.available?value.observation.oldest_fast_us:host;
        return out;
    }
private:
    const Model model_;NativeHistory<32> history_;server_shadow::WorkerClock clock_;
    std::array<hexapod_bridge::timing::Evidence,4> last_support_{};
    uint64_t last_host_{},last_completion_{},last_flow_sequence_{};bool seen_{};
};
struct View {Payload payload{};server_shadow::WorkerReason reason{server_shadow::WorkerReason::NoEstimate};uint64_t result_revision{};bool available{};};
inline View snapshot(Worker& worker) {
    View out;const auto cached=worker.trySnapshot();out.reason=cached.reason;out.result_revision=cached.result_sequence;
    if(!cached.computed||cached.reason!=server_shadow::WorkerReason::Ready)return out;
    out.payload=cached.value;const auto& value=out.payload.observation;
    // Independently expire slow evidence between publications, as in the
    // existing observation worker. Generic expiry protects oldest FAST support.
    if(!value.available||value.oldest_fast_us>UINT64_MAX-cached.age_us){out.payload.observation.available=false;out.payload.observation.enclosure={};return out;}
    const uint64_t now=value.oldest_fast_us+cached.age_us;
    out.available=value.oldest_range_us&&now>=value.oldest_range_us&&now-value.oldest_range_us<=150000;
    if(!out.available){out.payload.observation.available=false;out.payload.observation.enclosure={};}
    return out;
}
} // namespace practical_native::async
