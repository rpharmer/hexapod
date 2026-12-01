#pragma once
#include "relative_navigation_shadow_worker.hpp"
#include "relative_navigation_shape_preserving_host.hpp"
#include <cstdio>

namespace test_local::relative_navigation::conditional_likelihood {
// Observation-only shadow-worker host for the Stage-3 cost-qualified
// sobol2048_shape_preserving method. Chronological plan/predict/observe
// admission; on a completed short prefix, runs the shape-preserving kernel
// and publishes ShadowPayload with authority flags forced off. Not
// production, not RobotRuntime, not resampling-as-fusion.
template<size_t Capacity=16>
class ShadowShapePreservingProcessor final
    : public server_shadow::ReplayableObservationProcessor<ShadowEvent,ShadowPayload,Capacity> {
    ShapeSobolGrid grid_;
    std::vector<LatentTrajectory> originals_;std::vector<double> priors_;
    uint64_t calibration_revision_{},stream_{},last_evidence_sequence_{};
    uint64_t last_planned_end_{};size_t declared_slots_{};
    bool faulted_{};
    ShapePreservingHostResult last_{};
    bool hosted_{};
    size_t host_invocations_{};
public:
    explicit ShadowShapePreservingProcessor(ShapeSobolGrid grid,
            ExposureKnot initial=shared_coverage::nominal(0),
            ContinuousInputSettings settings=matchedCandidateSettings(false),
            const std::vector<SharedInputScenario>& prior=shared_coverage::prior())
        :grid_(std::move(grid)),calibration_revision_(initial.calibration_revision){
        if(!grid_.valid)throw std::invalid_argument("shadow shape-preserving host requires valid sobol2048 grid");
        for(const auto& scenario:prior)for(const auto& node:scenario.conditional_prior){
            originals_.emplace_back(settings,scenario,node,initial);priors_.push_back(scenario.weight*node.weight);
            if(!originals_.back().valid())throw std::invalid_argument("invalid original shadow prior");
        }
        if(originals_.size()!=6)throw std::invalid_argument("shape host requires declared six-node prior");
    }
    bool methodHostedInShadowWorker()const{return hosted_;}
    size_t hostInvocations()const{return host_invocations_;}
    const ShapePreservingHostResult& lastHostResult()const{return last_;}
    std::unique_ptr<server_shadow::ReplayableObservationProcessor<ShadowEvent,ShadowPayload,Capacity>>
        cloneCheckpoint()const override{return std::make_unique<ShadowShapePreservingProcessor>(*this);}

    typename ShadowWorker<Capacity>::Processed process(const ShadowEvent& e,uint64_t host_us,std::stop_token stop)override{
        typename ShadowWorker<Capacity>::Processed out;if(stop.stop_requested())return out;
        const auto reject=[&](){faulted_=true;out.accepted=false;return out;};
        if(faulted_)return reject();
        switch(e.kind){
        case ShadowEvent::Kind::Plan:
            if(!e.slot_count||e.slot_count>e.slots.size()||e.epoch!=1||!e.stream||
               e.calibration_revision!=calibration_revision_||(stream_&&stream_!=e.stream)||
               declared_slots_+e.slot_count>8||!originals_.front().complete())return reject();
            {CapturePlan plan;plan.epoch=e.epoch;plan.stream=e.stream;plan.calibration_revision=e.calibration_revision;
            plan.slots.assign(e.slots.begin(),e.slots.begin()+e.slot_count);
            for(auto& original:originals_)if(!original.declare(plan))return reject();}
            stream_=e.stream;declared_slots_+=e.slot_count;last_planned_end_=e.slots[e.slot_count-1].end_us;
            out.accepted=true;break;
        case ShadowEvent::Kind::Prediction:
            if(!stream_||originals_.front().complete()||e.knot.acquisition_us>last_planned_end_)return reject();
            for(auto& original:originals_)if(!original.predict(e.knot))return reject();
            out.accepted=true;break;
        case ShadowEvent::Kind::Observation:{
            const auto& r=e.observation;const auto& p=r.packet;
            if(!stream_||p.arrival_us<p.end_us||
               (r.evidence==Evidence::ExogenousMissing&&(!r.exogenous_missing_qualified||r.guard_rejected)))return reject();
            const size_t before=originals_.front().records().size();
            for(auto& original:originals_)if(!original.update(r,host_us))return reject();
            out.accepted=true;
            const size_t count=originals_.front().records().size();
            if(count==before)return out; // exact duplicate, never score twice
            if(r.evidence==Evidence::RawRetained)last_evidence_sequence_=std::max(last_evidence_sequence_,p.sequence);
            // Host sobol2048 on completed short prefixes (Stage-3 frame-4 cohort).
            if(originals_.front().complete()&&(count==4||count==8)){
                last_=evaluateSobol2048OriginalModels(originals_,priors_,grid_,stop);
                ++host_invocations_;
                hosted_=last_.valid&&last_.method_id==kSobol2048ShapePreservingMethod;
                if(stop.stop_requested())return out;
                if(!hosted_)return reject();
                auto& value=out.value;
                value.approximate_uncertified=true;
                value.confidence_qualified=false;
                value.control_qualified=false;
                value.event_error_certificate_available=false;
                value.epoch=1;value.stream=stream_?stream_:p.stream;value.calibration_revision=calibration_revision_;
                value.pose_time_us=originals_.front().grid().back().acquisition_us;value.flow_sequence=last_evidence_sequence_;
                value.gyro_sequence=originals_.front().grid().back().sequence;
                value.components=last_.component_groups;value.knots=originals_.front().grid().size();
                value.gain_probability=last_.node_probability;
                // Publish first six original-state axes (px..flow_bias_y).
                for(size_t i=0;i<6;++i)value.mean[i]=last_.mean[i];
                for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)value.covariance[i][j]=last_.covariance[i][j];
                for(double x:value.mean)if(!std::isfinite(x)){out.accepted=false;return out;}
                if(!detail::covariancePsd(value.covariance,6)){out.accepted=false;return out;}
                std::snprintf(value.model_reason.data(),value.model_reason.size(),"%s",
                    kSobol2048ShapePreservingMethod);
                out.computed=true;
                for(const auto& record:originals_.front().records())if(record.evidence==Evidence::RawRetained)
                    out.last_evidence_us=std::max(out.last_evidence_us,record.packet.end_us);
            }
            break;}
        default:out.accepted=false;break;
        }
        return out;
    }
};
}
