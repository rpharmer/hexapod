#pragma once
#include "native_estimator_pipeline.hpp"

namespace practical_native {
struct NativeDeliveryStatistics {
    uint64_t completed{},deadline_misses{},max_queue_us{},max_compute_us{},max_queue_compute_us{};
    // 1 ms upper-bound bins through 50 ms; bin 50 is >50 ms overflow.
    std::array<uint64_t,51> queue_compute_histogram{};
};
struct NativeDeliveryCounters {
    std::atomic<uint64_t> completed{},deadline_misses{},max_queue{},max_compute{},max_total{};
    std::array<std::atomic<uint64_t>,51> histogram{};
    static void maximum(std::atomic<uint64_t>& target,uint64_t value){auto old=target.load();while(old<value&&!target.compare_exchange_weak(old,value)){};}
    void record(uint64_t queue,uint64_t compute){const auto total=queue+compute;
        maximum(max_queue,queue);maximum(max_compute,compute);maximum(max_total,total);
        histogram[total>50000?50:std::min<uint64_t>(49,total?(total-1)/1000:0)].fetch_add(1);
        if(total>50000)deadline_misses.fetch_add(1);
        completed.fetch_add(1,std::memory_order_release);}
    NativeDeliveryStatistics snapshot()const{NativeDeliveryStatistics out;
        out.completed=completed.load(std::memory_order_acquire);out.deadline_misses=deadline_misses.load();out.max_queue_us=max_queue.load();out.max_compute_us=max_compute.load();out.max_queue_compute_us=max_total.load();
        for(size_t k=0;k<histogram.size();++k)out.queue_compute_histogram[k]=histogram[k].load();
        return out;}
};
struct NativeSessionPayload {NativeEstimatorView observations{};uint64_t original_host_us{},completion_us{};bool deadline_missed{};};
using NativeSessionWorker=server_shadow::ObservationWorker<async::Input,NativeSessionPayload,16>;
static_assert(sizeof(NativeSessionPayload)<=2048);
struct NativeSessionView {NativeEstimatorView observations{};server_shadow::WorkerReason reason{server_shadow::WorkerReason::NoEstimate};
    uint64_t result_revision{},completion_us{};bool deadline_missed{};};
// Explicit software-owned worker. No default selection, config/protocol fields
// or RobotState/control callback. Generic cache age is EVALUATION age; original
// per-output evidence times are independently enforced, never relabelled.
class NativeEstimatorSession {
    class Processor final:public NativeSessionWorker::Processor {
    public:
        Processor(NativeEstimatorModel model,server_shadow::WorkerClock clock,std::shared_ptr<NativeDeliveryCounters> counters):pipeline_(model),clock_(clock),counters_(std::move(counters)){}
        NativeSessionWorker::Processed process(const async::Input& input,uint64_t host,std::stop_token stop)override{
            NativeSessionWorker::Processed out;if(stop.stop_requested())return out;
            const auto begin=clock_.now();if(begin<host){out.accepted=false;return out;}
            NativeSessionPayload payload;payload.original_host_us=host;payload.observations=pipeline_.process(input,host,begin);
            const auto end=clock_.now();if(stop.stop_requested())return out;
            if(end<begin){out.accepted=false;return out;}
            counters_->record(begin-host,end-begin);
            payload.completion_us=end;payload.deadline_missed=end-host>50000;
            if(payload.deadline_missed)payload.observations={};
            if(!payload.deadline_missed&&!payload.observations.evaluated_us)return out;
            out.computed=true;out.last_evidence_us=host;out.value=payload;return out;
        }
    private:NativeEstimatorPipeline pipeline_;server_shadow::WorkerClock clock_;std::shared_ptr<NativeDeliveryCounters> counters_;
    };
public:
    explicit NativeEstimatorSession(NativeEstimatorModel model,server_shadow::WorkerSettings settings={})
        :descriptor_(model.descriptor),clock_(settings.clock),delivery_(std::make_shared<NativeDeliveryCounters>()),worker_(std::make_unique<Processor>(model,settings.clock,delivery_),checked(settings)){}
    server_shadow::Submission submit(const async::Input& input,uint64_t host){
        bool fault=input.kind==async::Kind::SourceFault||input.epoch!=descriptor_.source_epoch||uint8_t(input.kind)>2||!host;
        const auto role=historyRole(input.sample.timing.role);
        if(input.kind==async::Kind::Evidence){
            fault=fault||!role||!validSample(input.sample);
            if(role){fault=fault||!nativeStamp(descriptor_,input.sample.timing,*role,input.epoch,host);
                if(seen_[*role]&&last_[*role].timing.sequence==input.sample.timing.sequence&&!sameSample(last_[*role],input.sample))fault=true;}}
        if(fault){fenced_=true;worker_.requestStop();return server_shadow::Submission::Faulted;}
        if(fenced_)return server_shadow::Submission::Faulted;
        const auto submitted=worker_.submit(input,host);
        if(role&&input.kind==async::Kind::Evidence&&(submitted==server_shadow::Submission::Accepted||submitted==server_shadow::Submission::RetainedUnderPressure)){
            seen_[*role]=true;last_[*role]=input.sample;}
        return submitted;
    }
    NativeSessionView snapshot(){
        NativeSessionView out;if(fenced_){out.reason=server_shadow::WorkerReason::SourceFault;return out;}
        const auto cached=worker_.trySnapshot();out.reason=cached.reason;out.result_revision=cached.result_sequence;
        if(!cached.computed||cached.reason!=server_shadow::WorkerReason::Ready)return out;
        const auto now=clock_.now();const auto& value=cached.value;
        if(now<value.completion_us||now<value.original_host_us||now-value.original_host_us>50000){out.reason=server_shadow::WorkerReason::Stale;return out;}
        out.observations=value.observations;out.completion_us=value.completion_us;out.deadline_missed=value.deadline_missed;
        auto& h=out.observations.height;auto& v=out.observations.vertical;auto& f=out.observations.flow;
        if(h.available&&(h.earliest_us>now||now-h.earliest_us>150000)){h.available=false;h.height_m={};h.error=PhysicalError::Stale;}
        if(v.available&&(!v.latest_raw_us||!v.latest_attitude_us||!v.latest_range_us||v.latest_raw_us>now||v.latest_attitude_us>now||v.latest_range_us>now||
            now-v.latest_raw_us>50000||now-v.latest_attitude_us>50000||now-v.latest_range_us>150000)){
            v.available=false;v.state={};v.status=VerticalStatus::FastStale;}
        if(f.available&&(!f.oldest_fast_us||!f.oldest_range_us||f.oldest_fast_us>now||f.oldest_range_us>now||now-f.oldest_fast_us>50000||now-f.oldest_range_us>150000)){
            f.available=false;f.enclosure={};}
        if(fenced_){out={};out.reason=server_shadow::WorkerReason::SourceFault;}return out;
    }
    NativeSessionWorker::Statistics statistics()const{return worker_.statistics();}
    NativeDeliveryStatistics deliveryStatistics()const{return delivery_->snapshot();}
    void requestStop(){worker_.requestStop();}
    void join(){worker_.join();}
private:
    static server_shadow::WorkerSettings checked(server_shadow::WorkerSettings settings){
        if(settings.maximum_result_age_us!=50000)throw std::invalid_argument("native session requires unchanged 50 ms evaluation deadline");
        return settings;
    }
    const Descriptor descriptor_;server_shadow::WorkerClock clock_;std::shared_ptr<NativeDeliveryCounters> delivery_;NativeSessionWorker worker_;std::atomic<bool> fenced_{};
    std::array<HistorySample,4> last_{};std::array<bool,4> seen_{};
};
} // namespace practical_native
