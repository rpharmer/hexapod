#pragma once
#include "practical_body_flow_worker.hpp"
#include "control/bounded_practical_observation_source.hpp"

namespace practical_observation_v1 {
struct UnqualifiedContinuousSettings {
    bool enabled{false};
    telemetry::PracticalSourceProvenance provenance{telemetry::PracticalSourceProvenance::Unknown};
    server_shadow::WorkerClock clock{};
};
// A SEPARATE, explicitly unqualified software-observation producer. This never
// starts after a bounded/calibrated source expires, attaches block quantiles or
// creates native acquisition timestamps. Normal launch selects neither source.
class UnqualifiedContinuousObservationSession final:public telemetry::IPracticalLocalObservationSource {
    using Worker=body_flow::async::Worker;
public:
    struct Diagnostics {uint64_t events{},deadline_misses{},max_queue_us{},max_compute_us{},max_combined_us{};};
    explicit UnqualifiedContinuousObservationSession(UnqualifiedContinuousSettings settings={},body_flow::async::Model model={}){
        if(!settings.clock.read)throw std::invalid_argument("continuous source needs a clock");
        if(settings.enabled&&settings.provenance==telemetry::PracticalSourceProvenance::DeclaredSyntheticContract){
            server_shadow::WorkerSettings worker_settings;worker_settings.clock=settings.clock;
            auto processor=std::make_unique<MeasuredProcessor>(model,settings.clock);metrics_=processor.get();
            worker_=std::make_unique<Worker>(std::move(processor),worker_settings);
        }
    }
    ~UnqualifiedContinuousObservationSession(){stop();join();}
    UnqualifiedContinuousObservationSession(const UnqualifiedContinuousObservationSession&)=delete;
    UnqualifiedContinuousObservationSession& operator=(const UnqualifiedContinuousObservationSession&)=delete;
    server_shadow::Submission submit(const body_flow::async::Input& input,uint64_t original_host_us){
        return worker_?worker_->submit(input,original_host_us):server_shadow::Submission::Stopped;
    }
    bool retryPending(){return worker_&&worker_->retryPending();}
    void stop()noexcept{if(worker_)worker_->requestStop();}
    void join(){if(worker_)worker_->join();}
    bool workerCreated()const noexcept{return bool(worker_);}
    typename Worker::Statistics statistics()const{return worker_?worker_->statistics():typename Worker::Statistics{};}
    Diagnostics diagnostics()const noexcept{return metrics_?metrics_->snapshot():Diagnostics{};}
    std::optional<telemetry::PracticalLocalObservation> trySnapshotObservation()noexcept override{
        try{
            if(!worker_)return std::nullopt;
            const auto view=body_flow::async::snapshot(*worker_);const auto& value=view.value;
            if(!view.result_sequence||!value.flow_sequence||!value.oldest_fast_us||!value.oldest_range_us||
               value.control_authority||value.uncertainty_qualified||
               value.frame!=body_flow::async::Frame::GravityAlignedBodyHeadingAtExposureMidpoint)return std::nullopt;
            telemetry::PracticalLocalObservation out;out.local_heading_exposure=true;
            out.height_m=value.mean[0];out.variance_m2=value.covariance[0][0];
            out.body_heading_velocity_mps={value.mean[1],value.mean[2]};
            for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)out.joint_covariance[3*i+j]=value.covariance[i][j];
            out.sequence=value.flow_sequence;out.epoch=value.epoch;out.age_us=view.age_us;out.exposure_us=value.exposure_us;
            out.estimate_time_us=value.time_us;out.oldest_fast_time_us=value.oldest_fast_us;out.oldest_range_time_us=value.oldest_range_us;
            if(value.oldest_fast_us>UINT64_MAX-view.age_us)return std::nullopt;
            const uint64_t now=value.oldest_fast_us+view.age_us;
            if(now<value.oldest_range_us)return std::nullopt;out.range_age_us=now-value.oldest_range_us;
            const hexapod::practical_observation::HeadingTiming timing{out.estimate_time_us,out.oldest_fast_time_us,out.oldest_range_time_us,
                out.age_us,out.range_age_us,out.sequence,out.epoch,out.exposure_us};
            out.available=view.available&&hexapod::practical_observation::fresh(timing)&&
                value.queue_us<=50000&&value.compute_us<=50000-value.queue_us;
            joint::Covariance inverse{};
            bool finite=true;for(double x:value.mean)finite=finite&&std::isfinite(x);
            out.available=out.available&&finite&&value.mean[0]>=.05&&value.mean[0]<=.35&&
                std::hypot(value.mean[1],value.mean[2])<=.25&&value.covariance[0][0]<=.02*.02&&
                value.covariance[1][1]<=.06*.06&&value.covariance[2][2]<=.06*.06&&joint::inverse(value.covariance,inverse);
            out.reason=out.available?"unqualified_continuous":"continuous_evidence_unavailable";
            // Deliberately no block_regions, prepared calibration, 95% interval
            // or qualification flag. Covariance remains model-conditional.
            return out;
        }catch(...){return std::nullopt;}
    }
private:
    // Measurements only; the frozen processing kernel and its accept/reject,
    // recovery and uncertainty equations are not altered by this wrapper.
    class MeasuredProcessor final:public Worker::Processor {
        body_flow::async::Processor processor_;
        std::atomic<uint64_t> events_{},misses_{},queue_{},compute_{},combined_{};
        static void peak(std::atomic<uint64_t>& target,uint64_t value){auto old=target.load();while(old<value&&!target.compare_exchange_weak(old,value)){};}
    public:
        MeasuredProcessor(body_flow::async::Model model,server_shadow::WorkerClock clock):processor_(model,clock){}
        typename Worker::Processed process(const body_flow::async::Input& input,uint64_t host,std::stop_token stop)override{
            auto result=processor_.process(input,host,stop);const auto& value=result.value;
            const auto total=value.queue_us>UINT64_MAX-value.compute_us?UINT64_MAX:value.queue_us+value.compute_us;
            ++events_;peak(queue_,value.queue_us);peak(compute_,value.compute_us);peak(combined_,total);
            if(total>50000)++misses_;return result;
        }
        Diagnostics snapshot()const noexcept{return {events_.load(),misses_.load(),queue_.load(),compute_.load(),combined_.load()};}
    };
    MeasuredProcessor* metrics_{}; // immutable, owned by worker until destruction
    std::unique_ptr<Worker> worker_;
};
std::shared_ptr<UnqualifiedContinuousObservationSession> makeUnqualifiedContinuousObservationSession(
    UnqualifiedContinuousSettings settings={},body_flow::async::Model model={});
} // namespace practical_observation_v1
