#pragma once
#include "practical_joint_worker.hpp"
#include "telemetry_publisher.hpp"

namespace practical_local::joint {
// Adapter to the production telemetry sink ONLY; no estimator/control interface.
class CachedTelemetrySource final : public telemetry::IPracticalLocalObservationSource {
public:
    explicit CachedTelemetrySource(std::shared_ptr<Worker> worker) : worker_(std::move(worker)) {}
    std::optional<telemetry::PracticalLocalObservation> trySnapshotObservation() noexcept override {
        try {
            if(!worker_)return std::nullopt;
            const auto view=worker_->trySnapshot();
            if(!view.computed)return std::nullopt;
            const auto& value=view.value;
            telemetry::PracticalLocalObservation out;
            out.height_m=value.mean[0];out.variance_m2=value.covariance[0][0];
            out.world_velocity_mps={value.mean[1],value.mean[2]};
            for(size_t i=0;i<3;++i)for(size_t k=0;k<3;++k)out.joint_covariance[3*i+k]=value.covariance[i][k];
            out.age_us=view.age_us;out.sequence=value.sequence;out.epoch=value.epoch;
            out.exposure_us=value.exposure_us;
            out.available=view.reason==server_shadow::WorkerReason::Ready&&value.available;
            out.reason=out.available?value.reason:"worker_unavailable";
            out.joint_ci=true;
            return out;
        }catch(...){return std::nullopt;}
    }
private:
    std::shared_ptr<Worker> worker_;
};
}
