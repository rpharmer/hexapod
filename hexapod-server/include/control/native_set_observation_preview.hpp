#pragma once
#include "observation/native_estimator_session.hpp"
#include "native_set_observation_source.hpp"
#include <memory>

namespace telemetry {
namespace native_transport=hexapod::native_set_observation;
namespace native_model=practical_native;
struct NativeSetPreviewSettings {
    bool enabled{};
    native_transport::Provenance provenance{native_transport::Provenance::Unknown};
    std::optional<practical_native::NativeEstimatorModel> model{};
    server_shadow::WorkerSettings worker{};
};
// Unregistered observation-only delivery preparation. No application factory,
// configuration, hardware reader, RobotState/control callback or qualification
// flag. Off/unknown/native profiles create NO worker. The private owned session
// binds outputs to its immutable model; callers cannot inject another view and
// attach this model's hashes to it. Original evidence/times remain unchanged.
// One input producer; snapshot readers may be concurrent (worker contract).
class NativeSetObservationPreview final:public INativeSetObservationSource {
    using R=native_transport::Reason;
    using Snapshot=native_transport::Snapshot;
    static native_transport::Interval interval(native_model::NativeEnclosure v){return {v.lower,v.upper};}
    static R workerReason(server_shadow::WorkerReason reason){
        using W=server_shadow::WorkerReason;
        switch(reason){
        case W::NoEstimate:case W::SnapshotBusy:return R::MissingInput;
        case W::Stale:return R::Stale;
        case W::Pressure:case W::InputLost:case W::ProducerContention:return R::QueueLoss;
        case W::SourceFault:return R::SourceFault;
        case W::Stopped:return R::Disabled;
        default:return R::Invalid;
        }
    }
    static R heightReason(native_model::PhysicalError reason){
        using E=native_model::PhysicalError;
        switch(reason){case E::None:return R::MissingInput;
        case E::Prerequisite:case E::MissingModel:return R::MissingModel;
        case E::Stale:return R::Stale;default:return R::Invalid;}
    }
    static R verticalReason(native_model::VerticalStatus reason){
        using V=native_model::VerticalStatus;
        switch(reason){case V::Ready:case V::MissingAcceleration:return R::MissingInput;
        case V::NoProfile:case V::InitialUnavailable:return R::MissingModel;
        case V::RangeStale:case V::FastStale:case V::TooLate:return R::Stale;
        case V::SourceFault:return R::SourceFault;default:return R::Invalid;}
    }
    static R flowReason(native_model::GeometryError reason){
        using G=native_model::GeometryError;
        switch(reason){case G::None:case G::HistoryUnavailable:case G::MissingVerticalMotion:return R::MissingInput;
        case G::MissingModel:return R::MissingModel;default:return R::Invalid;}
    }
public:
    explicit NativeSetObservationPreview(NativeSetPreviewSettings settings={})
        :model_(std::move(settings.model)),clock_(settings.worker.clock),inactive_(settings.enabled?R::MissingModel:R::Disabled){
        if(!clock_.read)throw std::invalid_argument("preview requires a same-domain clock");
        if(!settings.enabled||settings.provenance!=native_transport::Provenance::DeclaredSyntheticModel||!model_)return;
        const auto& m=*model_;const auto& d=m.descriptor;const auto& v=m.vertical;
        if(!native_model::assessNativeOutput(d,native_model::NativeOutput::HeightObservation).prerequisites_supported||
           !native_model::physical_detail::supported(m.geometry.evidence)||!native_model::physical_detail::supported(m.temporal.evidence)||
           !native_model::physical_detail::supported(m.geometry.flat_horizontal_plane)||m.geometry.range_geometry!=native_model::NativeRangeGeometry::RayOnHorizontalPlane||
           !native_model::physical_detail::modelIdentity(d,m.geometry,native_model::NativeOutput::HeightObservation)||
           !native_model::physical_detail::modelIdentity(d,m.temporal,native_model::NativeOutput::HeightObservation)||
           d.profile_revision!=v.descriptor.profile_revision||d.source_epoch!=v.descriptor.source_epoch||d.clock_domain!=v.descriptor.clock_domain||d.streams!=v.descriptor.streams||
           v.geometry_sha256!=m.geometry.evidence.artifact_sha256||v.temporal_sha256!=m.temporal.evidence.artifact_sha256||v.inertial_sha256!=m.inertial.evidence.artifact_sha256)return;
        context_.profile_revision=d.profile_revision;context_.source_epoch=d.source_epoch;context_.clock_domain=d.clock_domain;context_.streams=d.streams;
        context_.model_sha256={m.geometry.evidence.artifact_sha256,m.temporal.evidence.artifact_sha256,m.inertial.evidence.artifact_sha256,v.provider_evidence.artifact_sha256};
        context_.initial_prior_sha256=v.initial.evidence.artifact_sha256;context_.frame=native_transport::Frame::ReviewedLocalGravityAligned;
        context_.provenance=settings.provenance;
        session_=std::make_unique<native_model::NativeEstimatorSession>(m,settings.worker);
    }
    bool hasWorker()const noexcept{return bool(session_);}
    server_shadow::Submission submit(const native_model::async::Input& input,uint64_t original_host_us){
        if(!session_||stopped_.load())return server_shadow::Submission::Stopped;
        return session_->submit(input,original_host_us);
    }
    std::optional<Snapshot> snapshot()noexcept override{
        // An optional observer must not unwind into a telemetry/control caller.
        // Unexpected cache errors remain counted and publish no observation.
        try{return snapshotChecked();}catch(...){snapshot_failures_.fetch_add(1);return {};}
    }
private:
    std::optional<Snapshot> snapshotChecked(){
        Snapshot out;out.context=context_;out.sampled_us=clock_.now();out.reasons.fill(inactive_);
        if(!out.sampled_us)return {};
        if(!session_)return out;
        if(stopped_.load()){out.reasons.fill(R::Disabled);return out;}
        const auto view=session_->snapshot();out.sampled_us=clock_.now();if(!out.sampled_us)return {};
        const auto finish=[&]()->std::optional<Snapshot>{
            if(stopped_.load()){out.height.reset();out.vertical.reset();out.planar.reset();out.reasons.fill(R::Disabled);}
            return native_transport::validAt(out,out.sampled_us)?std::optional<Snapshot>{out}:std::nullopt;
        };
        if(view.reason!=server_shadow::WorkerReason::Ready){out.reasons.fill(workerReason(view.reason));return finish();}
        if(view.deadline_missed){out.reasons.fill(R::DeadlineMiss);return finish();}
        const auto& observed=view.observations;
        if(observed.vertical.status==native_model::VerticalStatus::SourceFault){out.reasons.fill(R::SourceFault);return finish();}
        if(!observed.evaluated_us||observed.evaluated_us>view.completion_us||view.completion_us>out.sampled_us){out.reasons.fill(R::Invalid);return finish();}
        out.evaluated_us=observed.evaluated_us;out.completed_us=view.completion_us;
        if(!native_transport::fresh(out.evaluated_us,out.sampled_us,50000)){out.reasons.fill(R::Stale);return finish();}
        const auto& m=*model_;
        const auto accept=[&](auto member,auto value,size_t index){
            auto probe=out;probe.height.reset();probe.vertical.reset();probe.planar.reset();probe.reasons.fill(R::MissingInput);
            probe.*member=value;probe.reasons[index]=R::Ready;
            if(native_transport::validAt(probe,out.sampled_us)){out.*member=std::move(value);out.reasons[index]=R::Ready;}
            else out.reasons[index]=R::Invalid;
        };
        const auto& h=observed.height;out.reasons[0]=heightReason(h.error);
        if(h.available){out.reasons[0]=R::Invalid;
            if(h.epoch==context_.source_epoch&&h.evaluated_us==out.evaluated_us&&h.geometry_sha256==context_.model_sha256[0]&&h.temporal_sha256==context_.model_sha256[1])
                accept(&Snapshot::height,native_transport::HeightObservation{interval(h.height_m),h.evidence},0);}
        const auto& v=observed.vertical;out.reasons[1]=verticalReason(v.status);
        if(v.available){out.reasons[1]=R::Invalid;
            if(v.epoch==context_.source_epoch&&v.feasible&&v.status==native_model::VerticalStatus::Ready)
                accept(&Snapshot::vertical,native_transport::VerticalState{interval(v.state[0]),interval(v.state[1]),v.time_us,v.revision,
                    v.latest_raw_us,v.latest_attitude_us,v.latest_range_us},1);}
        const auto& f=observed.flow;out.reasons[2]=flowReason(f.error);
        if(!f.available&&f.oldest_fast_us&&!native_transport::fresh(f.oldest_fast_us,out.sampled_us,50000))out.reasons[2]=R::Stale;
        if(f.available){out.reasons[2]=R::Invalid;
            if(f.epoch==context_.source_epoch&&f.flow_sequence==observed.flow_sequence&&f.flow_sequence==f.evidence[3].sequence&&
               f.geometry_model_sha256==context_.model_sha256[0]&&f.temporal_model_sha256==context_.model_sha256[1]&&f.vertical_model_sha256==m.vertical.provider_evidence.artifact_sha256)
                accept(&Snapshot::planar,native_transport::PlanarExposure{{interval(f.enclosure[1]),interval(f.enclosure[2])},f.evidence,
                    f.exposure_earliest_start_us,f.exposure_latest_end_us,f.oldest_fast_us,f.oldest_range_us},2);}
        return finish();
    }
public:
    native_model::NativeDeliveryStatistics deliveryStatistics()const{return session_?session_->deliveryStatistics():native_model::NativeDeliveryStatistics{};}
    native_model::NativeSessionWorker::Statistics statistics()const{return session_?session_->statistics():native_model::NativeSessionWorker::Statistics{};}
    uint64_t snapshotFailures()const noexcept{return snapshot_failures_.load();}
    void requestStop(){stopped_.store(true);if(session_)session_->requestStop();}
    void join(){if(session_)session_->join();}
private:
    const std::optional<native_model::NativeEstimatorModel> model_;
    server_shadow::WorkerClock clock_;R inactive_;native_transport::Context context_{};
    std::unique_ptr<native_model::NativeEstimatorSession> session_{};std::atomic<bool> stopped_{};std::atomic<uint64_t> snapshot_failures_{};
};
} // namespace telemetry
