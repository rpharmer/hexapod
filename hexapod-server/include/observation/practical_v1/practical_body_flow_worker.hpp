// Versioned observation-only copy of the frozen block-v1 processing kernel.
// Original files/qualification remain immutable. Only namespaces are relocated;
// historical test-local comments below describe the preserved synthetic scope.
#pragma once
#include "practical_body_flow.hpp"
#include "utils/observation_worker.hpp"
#include <cstdio>

namespace practical_observation_v1::body_flow::async {
enum class Kind:uint8_t { HeightEvidence,FlowExposure };
struct Sample {
    std::array<double,6> mean{};
    uint64_t oldest_input_us{};
    uint32_t duration_us{5000};
    bool operator==(const Sample&)const=default;
};
struct Flow {
    std::array<double,2> image{};
    std::array<Sample,16> segments{};
    uint64_t sequence{},epoch{},exposure_end_us{};
    uint32_t count{4};
    bool operator==(const Flow&)const=default;
};
struct Input {
    Kind kind{};multirate::Event height{};Flow flow{};
    bool synthetic{true},exact_timing{true};
};
struct Model {
    multirate::Settings height{};
    j::InputVector common_mean{};j::InputCovariance common_covariance{};
    std::array<std::array<double,6>,6> context_covariance{};
    j::Vector camera_x{1,0,0},camera_y{0,-1,0};
    Model(){
        common_mean[ScaleX]=common_mean[ScaleY]=1;
        common_mean[CameraX]=.04;common_mean[CameraY]=-.03;common_mean[CameraZ]=.08;
        common_covariance[FlowX][FlowX]=common_covariance[FlowY][FlowY]=.02*.02;
        common_covariance[ScaleX][ScaleX]=common_covariance[ScaleY][ScaleY]=.005*.005;
        for(size_t k=CameraX;k<=CameraZ;++k)common_covariance[k][k]=.001*.001;
        for(size_t k=0;k<6;++k){const double sd=k<2?.002:k==2?.003:.004;context_covariance[k][k]=sd*sd;}
    }
};
enum class Frame:uint8_t { GravityAlignedBodyHeadingAtExposureMidpoint };
struct Payload {
    j::Vector mean{};j::Covariance covariance{};
    uint64_t time_us{},exposure_start_us{},flow_sequence{},epoch{},oldest_fast_us{},oldest_range_us{};
    uint64_t queue_us{},compute_us{};
    uint32_t exposure_us{};
    Frame frame{Frame::GravityAlignedBodyHeadingAtExposureMidpoint};
    bool available{},control_authority{false},uncertainty_qualified{false};
    char reason[48]{};
};
using Worker=server_shadow::ObservationWorker<Input,Payload,16>;
static_assert(sizeof(Input)<=4096&&sizeof(Payload)<=2048);

// Single worker owns height history and flow projection. A height tick can
// invalidate a cached flow observation, but cannot renew its evidence times,
// change its reference frame, or pretend that it is a current velocity state.
class Processor final:public Worker::Processor {
public:
    explicit Processor(Model model={},server_shadow::WorkerClock clock={}):model_(model),height_(model.height),clock_(clock){}
    Worker::Processed process(const Input& input,uint64_t host,std::stop_token stop)override{
        Worker::Processed out;if(stop.stop_requested())return out;
        const auto begin=clock_.now();
        if(!input.synthetic||!input.exact_timing||!host||begin<host||host<last_host_||uint8_t(input.kind)>1){out.accepted=false;return out;}
        auto next=height_;auto value=cached_;auto next_flow=last_flow_;bool next_seen=seen_flow_;
        if(input.kind==Kind::HeightEvidence){
            const auto h=next.update(input.height,host);
            if(!h.available||h.epoch!=value.epoch)value={};
        }else{
            const auto& f=input.flow;
            const auto height_epoch=next.snapshot(host).epoch;
            if(height_epoch&&f.epoch!=height_epoch){out.accepted=false;return out;}
            uint64_t duration=0;
            if(!f.sequence||!f.epoch||!f.count||f.count>16){out.accepted=false;return out;}
            for(size_t k=0;k<f.count;++k){if(!f.segments[k].duration_us){out.accepted=false;return out;}duration+=f.segments[k].duration_us;}
            if(duration>40000||f.exposure_end_us<=duration||f.exposure_end_us>host||host-f.exposure_end_us>50000){out.accepted=false;return out;}
            for(double x:f.image)if(!std::isfinite(x)){out.accepted=false;return out;}
            uint64_t before=0;
            for(size_t k=0;k<f.count;++k){
                const uint64_t mid=f.exposure_end_us-duration+before+f.segments[k].duration_us/2;
                before+=f.segments[k].duration_us;
                if(!f.segments[k].oldest_input_us||f.segments[k].oldest_input_us>mid||mid-f.segments[k].oldest_input_us>50000){out.accepted=false;return out;}
                for(double x:f.segments[k].mean)if(!std::isfinite(x)){out.accepted=false;return out;}
            }
            const bool duplicate=next_seen&&f.epoch==next_flow.epoch&&f.sequence==next_flow.sequence;
            if(duplicate&&!(f==next_flow)){out.accepted=false;return out;}
            if(next_seen&&!duplicate&&(f.epoch<next_flow.epoch||
               (f.epoch==next_flow.epoch&&(f.sequence<=next_flow.sequence||f.exposure_end_us-duration<next_flow.exposure_end_us)))){out.accepted=false;return out;}
            if(!duplicate){
                value={};Bundle bundle;bundle.mean=model_.common_mean;bundle.covariance=model_.common_covariance;
                bundle.camera_x=model_.camera_x;bundle.camera_y=model_.camera_y;
                bundle.mean[FlowX]=f.image[0];bundle.mean[FlowY]=f.image[1];
                bundle.sequence=f.sequence;bundle.epoch=f.epoch;bundle.exposure_end_us=f.exposure_end_us;bundle.segment_count=f.count;
                for(size_t k=0;k<f.count;++k)bundle.segments[k].duration_us=f.segments[k].duration_us;
                bool joined=true;uint64_t elapsed=0,oldest_fast=UINT64_MAX,oldest_range=UINT64_MAX;
                for(size_t k=0;k<f.count;++k){
                    if(stop.stop_requested())return out;
                    const uint64_t mid=f.exposure_end_us-duration+elapsed+f.segments[k].duration_us/2;elapsed+=f.segments[k].duration_us;
                    const auto h=next.history(mid,host);
                    Context c;c.mean=f.segments[k].mean;c.covariance=model_.context_covariance;
                    c.time_us=mid;c.oldest_input_us=f.segments[k].oldest_input_us;c.epoch=f.epoch;c.synthetic_exact=true;
                    joined=setSegment(bundle,k,h,c)&&joined;
                    oldest_fast=std::min({oldest_fast,h.state.imu_time_us,c.oldest_input_us});
                    oldest_range=std::min(oldest_range,h.state.range_time_us);
                }
                if(joined){const auto projected=project(bundle);
                    if(!projected.value.valid){out.accepted=false;return out;}
                    value.mean=projected.value.mean;value.covariance=projected.value.covariance;value.available=projected.available;
                    value.time_us=projected.value.time_us;value.exposure_us=projected.value.exposure_us;
                    value.exposure_start_us=f.exposure_end_us-duration;value.flow_sequence=f.sequence;value.epoch=f.epoch;
                    value.oldest_fast_us=std::min(oldest_fast,value.exposure_start_us);value.oldest_range_us=oldest_range;
                    std::snprintf(value.reason,sizeof(value.reason),"%s",projected.value.reason);
                }
                next_flow=f;next_seen=true;
            }
        }
        const auto end=clock_.now();if(stop.stop_requested())return out;
        if(end<begin){out.accepted=false;return out;}
        const bool late=end-host>50000;
        if(late){height_.invalidate(end);cached_={};value={};}
        else {height_=next;last_flow_=next_flow;seen_flow_=next_seen;}
        const bool fresh=value.oldest_fast_us&&end>=value.oldest_fast_us&&end-value.oldest_fast_us<=50000&&
            value.oldest_range_us&&end>=value.oldest_range_us&&end-value.oldest_range_us<=multirate::Estimator::kRangeAgeUs;
        value.available=value.available&&fresh&&!late;
        value.compute_us=end-begin;value.queue_us=begin-host;
        if(late)std::snprintf(value.reason,sizeof(value.reason),"worker_deadline_miss");
        else if(value.available)std::snprintf(value.reason,sizeof(value.reason),"local_heading_flow_observation");
        else if(value.oldest_fast_us&&!fresh)std::snprintf(value.reason,sizeof(value.reason),"flow_evidence_stale");
        else if(!value.reason[0])std::snprintf(value.reason,sizeof(value.reason),"flow_history_unavailable");
        last_host_=host;cached_=value;out.value=value;
        // Publish explicit unavailability too. It fences a previous good flow
        // result on reset/fault without inventing new flow evidence.
        out.computed=true;out.last_evidence_us=value.oldest_fast_us?value.oldest_fast_us:host;
        return out;
    }
private:
    Model model_;multirate::Estimator height_;server_shadow::WorkerClock clock_;
    Payload cached_{};Flow last_flow_{};uint64_t last_host_{};bool seen_flow_{};
};
struct CachedView {Payload value{};uint64_t age_us{},result_sequence{};bool available{};};
inline CachedView snapshot(Worker& worker){
    CachedView out;const auto cached=worker.trySnapshot();
    if(!cached.computed||cached.reason!=server_shadow::WorkerReason::Ready)return out;
    out.value=cached.value;out.age_us=cached.age_us;out.result_sequence=cached.result_sequence;
    // The worker's generic expiry protects fast evidence. Slow correction age
    // can cross its separate bound between publications and must also expire.
    if(out.value.oldest_fast_us>UINT64_MAX-cached.age_us){out.value.available=false;return out;}
    const uint64_t effective_now=out.value.oldest_fast_us+cached.age_us;
    out.available=out.value.available&&out.value.oldest_range_us&&effective_now>=out.value.oldest_range_us&&
        effective_now-out.value.oldest_range_us<=multirate::Estimator::kRangeAgeUs;
    out.value.available=out.available;return out;
}
} // namespace practical_observation_v1::body_flow::async
