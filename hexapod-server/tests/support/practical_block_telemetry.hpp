#pragma once
#include "practical_calibrated_output_adapter.hpp"
#include "control/bounded_practical_observation_source.hpp"

namespace practical_local::tail {
// Test/replay wiring around the frozen processor. Prepared data are provided by
// the caller ONCE, never fitted or profile-selected on a telemetry read. Native
// sensor ingress is deliberately absent. The production cache itself is built
// in the normal server; this qualified-model producer remains test/replay only.
class BlockTelemetrySource final:public telemetry::IPracticalLocalObservationSource {
public:
    BlockTelemetrySource(std::shared_ptr<body_flow::async::Worker> worker,
                         std::shared_ptr<const Density> shape,OutputRegions regions,CalibrationContext context,
                         telemetry::BoundedPracticalSourceSettings settings)
        :worker_(std::move(worker)),shape_(std::move(shape)),regions_(std::move(regions)),context_(context),
         settings_(settings),cache_(settings){}
    std::optional<telemetry::PracticalLocalObservation> trySnapshotObservation()noexcept override{
        try{
            std::unique_lock lock(mutex_,std::try_to_lock);
            if(!lock.owns_lock())return std::nullopt;
            if(!settings_.enabled)return std::nullopt;
            if(!worker_||!shape_){cache_.invalidate();return std::nullopt;}
            const auto view=body_flow::async::snapshot(*worker_);const auto now=settings_.clock.now();
            const auto described=describeRegions(view.value,regions_,*shape_,context_,now);
            if(!view.available||!described.available){cache_.invalidate();return cache_.trySnapshotObservation();}
            if(view.value.flow_sequence!=last_flow_){
                const auto& value=view.value;telemetry::PracticalLocalObservation out;
                out.local_heading_exposure=true;out.available=true;out.reason="block_exposure_observation";
                out.height_m=value.mean[0];out.variance_m2=value.covariance[0][0];
                out.body_heading_velocity_mps={value.mean[1],value.mean[2]};
                for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)out.joint_covariance[3*i+j]=value.covariance[i][j];
                out.estimate_time_us=value.time_us;out.oldest_fast_time_us=value.oldest_fast_us;out.oldest_range_time_us=value.oldest_range_us;
                out.age_us=now-value.oldest_fast_us;out.range_age_us=now-value.oldest_range_us;
                out.sequence=value.flow_sequence;out.epoch=value.epoch;out.exposure_us=value.exposure_us;
                hexapod::practical_observation::BlockRegions b;
                b.model_signature=described.density_signature;b.samples=described.calibration_samples;b.rank=described.calibration_rank;
                b.groups=described.calibration_groups;b.thresholds=described.thresholds;b.half_width=described.extent.half_width;
                b.declared_synthetic_contract=context_.synthetic_exchangeable;b.episode_start_us=settings_.episode_start_us;
                b.queue_us=value.queue_us;b.compute_us=value.compute_us;out.block_regions=b;
                if(cache_.publish(out)==telemetry::PracticalPublication::Accepted)last_flow_=value.flow_sequence;
            }
            return cache_.trySnapshotObservation();
        }catch(...){cache_.invalidate();return std::nullopt;}
    }
    void stop()noexcept{cache_.stop();if(worker_)worker_->requestStop();}
private:
    const std::shared_ptr<body_flow::async::Worker> worker_;const std::shared_ptr<const Density> shape_;
    const OutputRegions regions_;const CalibrationContext context_;const telemetry::BoundedPracticalSourceSettings settings_;
    telemetry::BoundedPracticalObservationSource cache_;std::mutex mutex_;uint64_t last_flow_{};
};
} // namespace practical_local::tail
