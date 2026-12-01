#pragma once
#include "practical_body_flow_worker.hpp"
#include "control/bounded_practical_observation_source.hpp"

namespace practical_observation_v1 {
// Versioned software-contract producer. This header has NO dependency on test
// fixtures, truth generators, density fitting, held-out data or research code.
// Deliberately not a native sensor adapter or RobotRuntime estimator selector.
class SyntheticBlockObservationSession final:public telemetry::IPracticalLocalObservationSource {
    using Worker=body_flow::async::Worker;
public:
    explicit SyntheticBlockObservationSession(telemetry::BoundedPracticalSourceSettings settings={},body_flow::async::Model model={})
        :settings_(settings),cache_(settings){
        // Default-off and native/unknown provenance allocate no worker/thread.
        if(settings_.enabled&&settings_.provenance==telemetry::PracticalSourceProvenance::DeclaredSyntheticContract){
            server_shadow::WorkerSettings worker_settings;worker_settings.clock=settings_.clock;
            worker_=std::make_unique<Worker>(std::make_unique<body_flow::async::Processor>(model,settings_.clock),worker_settings);
        }
    }
    ~SyntheticBlockObservationSession(){stop();join();}
    SyntheticBlockObservationSession(const SyntheticBlockObservationSession&)=delete;
    SyntheticBlockObservationSession& operator=(const SyntheticBlockObservationSession&)=delete;
    server_shadow::Submission submit(const body_flow::async::Input& input,uint64_t original_host_us){
        if(!worker_)return server_shadow::Submission::Stopped;
        return worker_->submit(input,original_host_us);
    }
    bool retryPending(){return worker_&&worker_->retryPending();}
    void stop()noexcept{cache_.stop();if(worker_)worker_->requestStop();}
    // Lifecycle owner only, never called by the telemetry/read path.
    void join(){if(worker_)worker_->join();}
    bool workerCreated()const noexcept{return bool(worker_);}
    typename Worker::Statistics statistics()const{return worker_?worker_->statistics():typename Worker::Statistics{};}
    std::optional<telemetry::PracticalLocalObservation> trySnapshotObservation()noexcept override{
        try{
            std::unique_lock lock(mutex_,std::try_to_lock);
            if(!lock.owns_lock()||!worker_)return std::nullopt;
            const auto view=body_flow::async::snapshot(*worker_);const auto now=settings_.clock.now();const auto& value=view.value;
            if(!view.available||value.control_authority||value.uncertainty_qualified||
               value.frame!=body_flow::async::Frame::GravityAlignedBodyHeadingAtExposureMidpoint||
               !value.exposure_start_us||value.exposure_start_us>UINT64_MAX-value.exposure_us||
               value.time_us!=value.exposure_start_us+value.exposure_us/2||value.exposure_start_us+value.exposure_us>now){
                cache_.invalidate();return cache_.trySnapshotObservation();
            }
            if(value.flow_sequence!=last_flow_){
                telemetry::PracticalLocalObservation out;out.local_heading_exposure=true;out.available=true;
                out.reason="block_exposure_observation";out.height_m=value.mean[0];out.variance_m2=value.covariance[0][0];
                out.body_heading_velocity_mps={value.mean[1],value.mean[2]};
                for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)out.joint_covariance[3*i+j]=value.covariance[i][j];
                out.estimate_time_us=value.time_us;out.oldest_fast_time_us=value.oldest_fast_us;out.oldest_range_time_us=value.oldest_range_us;
                if(now<value.oldest_fast_us||now<value.oldest_range_us){cache_.invalidate();return std::nullopt;}
                out.age_us=now-value.oldest_fast_us;out.range_age_us=now-value.oldest_range_us;
                out.sequence=value.flow_sequence;out.epoch=value.epoch;out.exposure_us=value.exposure_us;
                hexapod::practical_observation::BlockRegions b;
                b.model_signature=hexapod::practical_observation::kBlockSignature;b.samples=2048;b.rank=1947;b.groups=3;
                b.thresholds=hexapod::practical_observation::kBlockThresholds;b.episode_start_us=settings_.episode_start_us;
                b.declared_synthetic_contract=true;b.queue_us=value.queue_us;b.compute_us=value.compute_us;
                for(size_t i=0;i<6;++i)b.half_width[i]=b.thresholds[i<3?(i==0?0:1):2]*std::sqrt(out.joint_covariance[(i%3)*4]);
                out.block_regions=b;
                if(cache_.publish(out)==telemetry::PracticalPublication::Accepted)last_flow_=value.flow_sequence;
            }
            return cache_.trySnapshotObservation();
        }catch(...){cache_.invalidate();return std::nullopt;}
    }
private:
    const telemetry::BoundedPracticalSourceSettings settings_;telemetry::BoundedPracticalObservationSource cache_;
    std::unique_ptr<Worker> worker_;std::mutex mutex_;uint64_t last_flow_{};
};
std::shared_ptr<SyntheticBlockObservationSession> makeSyntheticBlockObservationSession(
    telemetry::BoundedPracticalSourceSettings settings={},body_flow::async::Model model={});
} // namespace practical_observation_v1
