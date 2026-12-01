#pragma once
#include "practical_body_flow_worker.hpp"
#include "telemetry_publisher.hpp"

namespace practical_local::body_flow::async {
// Test-local dependency injection into the existing production telemetry
// publisher. Cached reads only: no filtering, prediction, replay or device I/O.
// Normal server launch never constructs this adapter/worker.
class CachedTelemetrySource final:public telemetry::IPracticalLocalObservationSource {
public:
    explicit CachedTelemetrySource(std::shared_ptr<Worker> worker):worker_(std::move(worker)){}
    std::optional<telemetry::PracticalLocalObservation> trySnapshotObservation() noexcept override {
        try{
            if(!worker_)return std::nullopt;
            const auto view=snapshot(*worker_);
            if(!view.result_sequence)return std::nullopt;
            const auto& value=view.value;
            if(!value.flow_sequence||!value.oldest_fast_us||!value.oldest_range_us)return std::nullopt;
            telemetry::PracticalLocalObservation out;
            out.local_heading_exposure=true;
            out.height_m=value.mean[0];out.variance_m2=value.covariance[0][0];
            out.body_heading_velocity_mps={value.mean[1],value.mean[2]};
            for(size_t i=0;i<3;++i)for(size_t k=0;k<3;++k)out.joint_covariance[3*i+k]=value.covariance[i][k];
            out.sequence=value.flow_sequence;out.epoch=value.epoch;out.age_us=view.age_us;
            out.exposure_us=value.exposure_us;out.estimate_time_us=value.time_us;
            out.oldest_fast_time_us=value.oldest_fast_us;out.oldest_range_time_us=value.oldest_range_us;
            if(value.oldest_fast_us>UINT64_MAX-view.age_us)return std::nullopt;
            const uint64_t effective_now=value.oldest_fast_us+view.age_us;
            if(effective_now<value.oldest_range_us)return std::nullopt;
            out.range_age_us=effective_now-value.oldest_range_us;
            out.available=view.available;out.reason=value.reason;
            return out;
        }catch(...){return std::nullopt;}
    }
private:
    std::shared_ptr<Worker> worker_;
};
} // namespace practical_local::body_flow::async
