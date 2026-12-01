#pragma once
#include "practical_multirate_height.hpp"
#include "utils/observation_worker.hpp"
#include <cstdio>

namespace practical_local::multirate {
struct Input { Event observation{};bool synthetic{true},exact_timing{true}; };
struct Payload {
    State state{};
    uint64_t epoch{},sequence{},compute_us{},queue_us{};
    uint32_t retained{},replayed{};
    bool available{},control_authority{false},uncertainty_qualified{false};
    char reason[48]{};
};
using Worker=server_shadow::ObservationWorker<Input,Payload,16>;
static_assert(sizeof(Input)<=4096&&sizeof(Payload)<=2048);
class Processor final:public Worker::Processor {
public:
    explicit Processor(Settings settings={},server_shadow::WorkerClock clock={}):estimator_(settings),clock_(clock){}
    Worker::Processed process(const Input& input,uint64_t host,std::stop_token stop)override{
        Worker::Processed out;if(stop.stop_requested())return out;
        const auto begin=clock_.now();
        if(!input.synthetic||!input.exact_timing||begin<host){out.accepted=false;return out;}
        auto next=estimator_;next.update(input.observation,host);
        const auto end=clock_.now();
        if(stop.stop_requested())return out;
        if(end<begin){out.accepted=false;return out;}
        const bool late=end-host>50000;
        auto result=late?estimator_.invalidate(end):next.snapshot(end);
        if(!late)estimator_=next;
        auto& value=out.value;value.state=result.state;value.epoch=result.epoch;
        value.sequence=input.observation.sequence;value.compute_us=end-begin;value.queue_us=begin-host;
        value.retained=uint32_t(result.retained);value.replayed=uint32_t(result.replayed);
        value.available=result.available&&!late;
        std::snprintf(value.reason,sizeof(value.reason),"%s",late?"worker_deadline_miss":result.reason);
        // Fast prediction evidence is explicit. Slow range age remains in the
        // payload and is checked again by readers, never stamped as new range.
        out.last_evidence_us=value.state.imu_time_us;
        out.computed=out.last_evidence_us&&out.last_evidence_us<=host;
        return out;
    }
private:
    Estimator estimator_;server_shadow::WorkerClock clock_;
};
struct CachedView { Payload value{};uint64_t imu_age_us{},range_age_us{},result_sequence{};bool available{}; };
// This test-local observation reader performs only a fixed 5x5 prediction on
// a COPY. It does not implement the telemetry sink interface, change active
// RobotState, perform filtering, replay a history, or renew either sensor time.
inline CachedView snapshot(Worker& worker,server_shadow::WorkerClock clock={}){
    CachedView out;const auto cached=worker.trySnapshot();
    if(!cached.computed||cached.reason!=server_shadow::WorkerReason::Ready)return out;
    out.value=cached.value;out.value.available=false;out.result_sequence=cached.result_sequence;
    const auto now=clock.now();auto& state=out.value.state;
    if(!state.imu_time_us||!state.range_time_us||now<state.imu_time_us||now<state.range_time_us||
       !Estimator::predict(state,now))return out;
    out.imu_age_us=now-state.imu_time_us;out.range_age_us=now-state.range_time_us;
    out.available=cached.value.available&&out.imu_age_us<=Estimator::kImuFreshUs&&
        out.range_age_us<=Estimator::kRangeAgeUs&&state.covariance[0][0]<=.02*.02&&
        state.mean[0]>=.05&&state.mean[0]<=.35;
    out.value.available=out.available;
    return out;
}
} // namespace practical_local::multirate
