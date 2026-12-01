#pragma once
#include "practical_joint_estimator.hpp"
#include "utils/observation_worker.hpp"
#include <cstdio>
#include <string_view>

namespace practical_local::joint {
struct Context {
    std::array<double,8> offset{};
    uint32_t duration_us{10000};
};
// Compact native-observation event: the worker owns covariance/calibration
// settings rather than copying large covariance matrices into every queue item.
struct Event {
    InputVector mean{};
    std::array<Context,16> contexts{};
    uint64_t sequence{},epoch{},exposure_end_us{},oldest_input_us{};
    uint8_t context_count{1},quality{30},fresh{1},simulated{1};
};
struct Payload {
    Vector mean{};
    Covariance covariance{};
    uint64_t sequence{},epoch{},estimate_time_us{},evidence_time_us{},compute_us{},queue_delay_us{};
    uint64_t cadence_resets{};
    uint32_t retained{},replays{},exposure_us{};
    uint8_t available{},control_authority{},uncertainty_qualified{};
    char reason[48]{};
};
struct WorkerModel {
    InputCovariance common_covariance{};
    std::array<std::array<double,8>,8> context_covariance{};
    Vector sonar_axis{0,0,-1},camera_x{1,0,0},camera_y{0,-1,0};
    Vector process_density{.0036,.01,.01};
    bool independent_context_errors{false};
    // Sufficient continuous-freshness budget for the admitted source profile.
    // These are software-model bounds, not measured Wi-Fi or Pi guarantees.
    // Worker bound covers queue waiting PLUS computation, not each separately.
    uint32_t source_period_us{20000},delivery_bound_us{5000},worker_bound_us{5000};
};
static_assert(std::is_trivially_copyable_v<Event> && sizeof(Event)<=4096);
static_assert(std::is_trivially_copyable_v<Payload> && sizeof(Payload)<=2048);
using Worker = server_shadow::ObservationWorker<Event,Payload,16>;

// Explicit simulated/replay comparator only. No RobotState, hardware handles,
// target setters or control callbacks are accepted here.
class Processor final : public Worker::Processor {
public:
    Processor(WorkerModel model,server_shadow::WorkerClock clock={})
        : model_(model),clock_(clock),estimator_(model.process_density) {}
    Worker::Processed process(const Event& event,uint64_t host_us,std::stop_token stop) override {
        Worker::Processed out;
        if(stop.stop_requested())return out;
        if(!event.exposure_end_us||event.exposure_end_us>host_us||!event.oldest_input_us||event.oldest_input_us>event.exposure_end_us) {
            out.accepted=false;return out;
        }
        const uint64_t begin=clock_.now();
        uint64_t exposure=0;
        if(event.context_count<=16)for(size_t i=0;i<event.context_count;++i)exposure+=event.contexts[i].duration_us;
        const bool profile=model_.source_period_us>0&&model_.source_period_us<=50000&&
            model_.delivery_bound_us<=50000&&model_.worker_bound_us<=50000&&exposure<=40000&&
            exposure+model_.source_period_us+model_.delivery_bound_us+model_.worker_bound_us<=50000;
        auto next=estimator_;
        const bool cadence_gap=seen_source_&&event.epoch==last_epoch_&&event.exposure_end_us>last_end_us_&&
            event.exposure_end_us-last_end_us_>model_.source_period_us;
        if(cadence_gap)next.invalidate(host_us,"source_cadence_gap");
        Estimate result;
        if(!profile)result=next.invalidate(host_us,"source_profile_not_qualified");
        else if(host_us-event.exposure_end_us>model_.delivery_bound_us)
            result=next.invalidate(host_us,"delivery_budget_exceeded");
        else if(begin>=host_us&&begin-host_us>model_.worker_bound_us)
            result=next.invalidate(host_us,"queue_budget_exceeded");
        else if(!event.simulated||!event.fresh||event.quality<20) {
            result=next.invalidate(host_us,!event.simulated?"physical_input_not_qualified":"source_unavailable");
        } else {
            Bundle bundle;
            bundle.mean=event.mean;bundle.covariance=model_.common_covariance;
            bundle.sonar_axis=model_.sonar_axis;bundle.camera_x=model_.camera_x;bundle.camera_y=model_.camera_y;
            bundle.independent_segment_errors=model_.independent_context_errors;
            bundle.sequence=event.sequence;bundle.epoch=event.epoch;bundle.exposure_end_us=event.exposure_end_us;
            bundle.segment_count=event.context_count;
            if(bundle.segment_count<=16)for(size_t i=0;i<bundle.segment_count;++i) {
                bundle.segments[i].offset=event.contexts[i].offset;
                bundle.segments[i].duration_us=event.contexts[i].duration_us;
                bundle.segments[i].covariance=model_.context_covariance;
            }
            result=next.update(bundle,host_us,event.oldest_input_us);
        }
        const uint64_t end=clock_.now();
        if(stop.stop_requested())return out;
        if(end<begin||begin<host_us) {out.accepted=false;return out;}
        const bool deadline_miss=end-begin>50000;
        const bool worker_budget_miss=end-host_us>model_.worker_bound_us;
        // Late work cannot arm recovery or commit a new estimate. Retain the
        // previous posterior only as unavailable and require three fresh inputs.
        if(deadline_miss||worker_budget_miss)
            result=estimator_.invalidate(end,deadline_miss?"worker_deadline_miss":"worker_budget_exceeded");
        else estimator_=next;
        if(cadence_gap)++cadence_resets_;
        if(!seen_source_||event.epoch>last_epoch_){seen_source_=true;last_epoch_=event.epoch;last_end_us_=event.exposure_end_us;}
        else if(event.epoch==last_epoch_)last_end_us_=std::max(last_end_us_,event.exposure_end_us);
        auto& value=out.value;
        value.mean=result.mean;value.covariance=result.covariance;
        // Telemetry reads a cached payload between updates, without running
        // inference. Bound the random-walk prediction covariance over ALL of
        // its remaining freshness window, not just at the processing instant.
        // The mean is constant under this model. This is not bias detection or
        // a stronger nonlinear/process-model guarantee.
        if(result.evidence_time_us&&result.estimate_time_us>=result.evidence_time_us&&
           result.estimate_time_us-result.evidence_time_us<Estimator::kFreshUs){
            const double horizon_s=double(Estimator::kFreshUs-(result.estimate_time_us-result.evidence_time_us))*1e-6;
            for(size_t i=0;i<3;++i)if(std::isfinite(model_.process_density[i])&&model_.process_density[i]>=0)
                value.covariance[i][i]+=model_.process_density[i]*horizon_s;
        }
        value.sequence=result.sequence;value.epoch=result.epoch;
        value.estimate_time_us=result.estimate_time_us;value.evidence_time_us=result.evidence_time_us;
        value.compute_us=end-begin;value.queue_delay_us=begin>=host_us?begin-host_us:0;
        value.retained=static_cast<uint32_t>(result.retained);value.replays=static_cast<uint32_t>(result.replay_count);
        value.cadence_resets=cadence_resets_;
        value.exposure_us=exposure<=40000?static_cast<uint32_t>(exposure):0;
        value.available=result.available&&!deadline_miss&&!worker_budget_miss;
        const bool cached_uncertainty=value.covariance[0][0]<=.02*.02&&
            value.covariance[1][1]<=.06*.06&&value.covariance[2][2]<=.06*.06;
        if(!cached_uncertainty)value.available=0;
        value.control_authority=0;value.uncertainty_qualified=0;
        const char* reason=result.available&&!cached_uncertainty?"cached_uncertainty_envelope":
            cadence_gap&&std::string_view(result.reason)=="startup"?"cadence_gap_recovery":result.reason;
        std::snprintf(value.reason,sizeof(value.reason),"%s",reason);
        out.last_evidence_us=result.evidence_time_us;
        out.computed=result.evidence_time_us!=0;
        return out;
    }
private:
    WorkerModel model_;
    server_shadow::WorkerClock clock_;
    Estimator estimator_;
    uint64_t last_end_us_{},last_epoch_{},cadence_resets_{};
    bool seen_source_{};
};
} // namespace practical_local::joint
