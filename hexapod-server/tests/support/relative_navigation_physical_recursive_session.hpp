#pragma once
#include "relative_navigation_physical_gaussian_sum.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// TEST ONLY. Persistent counterpart of the frozen-prefix comparator. Neither
// numerical validity nor timeliness grants control authority. A rejected window
// is atomic across all six nodes; a late result may advance the numerical bank
// but is never marked publishable. No input/record history grows with runtime.
class PhysicalRecursiveSession {
    ContinuousInputSettings settings_;
    BoundaryIdentity identity_;
    std::vector<PhysicalNodeResult> nodes_;
    bool started_{},second_order_{},block_algebra_{},split_height_{},publication_fenced_{true};
    uint64_t last_host_{},last_raw_{},highest_observed_host_{};
    std::chrono::steady_clock::time_point last_admission_start_{};
    size_t committed_windows_{};
    static bool advanceNode(PhysicalNodeResult& node,const ContinuousInputSettings& settings,
            const std::vector<ExposureKnot>& knots,const std::vector<TrajectoryRecord>& records,bool second_order,bool block_algebra,bool split_height){
        for(const auto& knot:knots){
            for(auto& part:node.parts){PhysicalBoundary predicted;
                if(!advancePhysicalBoundary(part.state,knot,settings,predicted,block_algebra))return false;
                part.state=std::move(predicted);node.maximum_dimension=std::max(node.maximum_dimension,part.state.mean.size());}
            ++node.predictions;}
        for(const auto& record:records){const auto& packet=record.packet;
            if(record.evidence==Evidence::ExogenousMissing){
                if(!record.exogenous_missing_qualified||record.guard_rejected)return false;
                for(auto& part:node.parts){if(packet.sequence<=part.state.last_folded_sequence)return false;
                    part.state.last_folded_sequence=packet.sequence;}++node.missing_updates;continue;}
            if(record.evidence!=Evidence::RawRetained||record.guard_rejected)return false;
            std::map<std::pair<unsigned,unsigned>,std::vector<PhysicalGaussianPart>> groups;
            for(const auto& part:node.parts){AffineBoundaryExposure factor;
                if(!linearizePhysicalExposure(part.state,node.node,packet,settings.faults,factor,second_order))return false;
                const auto update=conditionPhysicalExposure(part.state,factor);if(!update.valid)return false;
                for(const auto& branch:update.branches){const auto mask=((part.recent_mask<<1)|unsigned(branch.fault))&15U;
                    groups[{part.nuisance_cell,mask}].push_back({branch.state,mask,part.log_weight+branch.log_mass,part.nuisance_cell});}}
            std::vector<PhysicalGaussianPart> next;double normalizer=-INFINITY;
            for(const auto& [mask,parts]:groups){(void)mask;PhysicalGaussianPart merged;
                if(!mergePhysicalParts(parts,merged))return false;
                node.merges+=parts.size()-1;normalizer=LatentTrajectory::logAdd(normalizer,merged.log_weight);next.push_back(std::move(merged));}
            if(next.empty()||next.size()>PhysicalGaussianSumContract::node_components*(split_height?3:1)||!std::isfinite(normalizer))return false;
            for(auto& part:next)part.log_weight-=normalizer;
            node.log_evidence+=normalizer;node.parts=std::move(next);++node.raw_updates;
            node.maximum_components=std::max(node.maximum_components,node.parts.size());}
        return true;
    }
public:
    struct Admission {
        bool committed{},eligible_at_commit{};std::string reason;
        double processing_seconds{},publication_age_seconds{NAN};
        size_t committed_windows{},retained_components{},maximum_state_dimension{};
        bool confidence_qualified{},control_qualified{};
    };
    struct Publication {
        bool publishable{};std::string reason;double acquisition_age_seconds{NAN};
        double raw_age_at_admission_seconds{NAN},admission_to_publication_seconds{};
        SharedTrajectoryPosterior posterior;
        bool confidence_qualified{},control_qualified{};
    };
    bool start(const std::vector<SharedInputScenario>& prior,const ExposureKnot& initial,
            const BoundaryIdentity& identity,bool second_order=false,bool block_algebra=false,bool split_height=false){
        if(started_||!identity.epoch||!identity.stream||!identity.calibration_revision||
           identity.calibration_revision!=initial.calibration_revision)return false;
        settings_=matchedCandidateSettings(false);std::vector<PhysicalNodeResult> nodes;double prior_mass=0;
        for(const auto& scenario:prior)for(const auto& node:scenario.conditional_prior){
            if(!(scenario.weight>0)||!(node.weight>0)||!std::isfinite(scenario.weight*node.weight))return false;
            LatentTrajectory model(settings_,scenario,node,initial);if(!model.valid())return false;
            std::vector<double> zero(model.dimension());BatchEvaluation quadratic;
            quadratic.gradient=zero;quadratic.curvature=TrajectorySquare(zero.size());
            for(size_t j=0;j<zero.size();++j)quadratic.curvature[j][j]=1;
            quadratic.cost=.5*zero.size()*std::log(2*shared_coverage::pi);
            auto boundary=projectPhysicalBoundary(model,zero,quadratic,identity);if(!boundary.valid)return false;
            PhysicalNodeResult result;result.valid=true;result.node=node;result.log_prior=std::log(scenario.weight*node.weight);
            result.reason="persistent_approximate_physical_recursion";result.parts.push_back({std::move(boundary),0,0});
            if(split_height&&!splitPhysicalHeight(result.parts.front(),result.parts))return false;
            prior_mass+=scenario.weight*node.weight;nodes.push_back(std::move(result));}
        if(nodes.size()!=6||std::abs(prior_mass-1)>1e-12)return false;
        identity_=identity;nodes_=std::move(nodes);second_order_=second_order;block_algebra_=block_algebra;split_height_=split_height;started_=true;return true;
    }
    Admission admit(const CapturePlan& plan,const std::vector<ExposureKnot>& knots,
            const std::vector<TrajectoryRecord>& records,uint64_t admission_host_us){
        const auto start=std::chrono::steady_clock::now();Admission out;out.committed_windows=committed_windows_;
        publication_fenced_=true;
        const bool host_regressed=admission_host_us<highest_observed_host_;
        highest_observed_host_=std::max(highest_observed_host_,admission_host_us);
        auto reject=[&](const char* why){out.reason=why;out.processing_seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();return out;};
        if(!started_||plan.epoch!=identity_.epoch||plan.stream!=identity_.stream||plan.calibration_revision!=identity_.calibration_revision||
           host_regressed||knots.size()!=2||records.size()!=2||plan.slots.size()!=2)return reject("invalid_identity_window_or_host_order");
        const auto& old=nodes_.front().parts.front().state;uint64_t sequence=old.last_folded_sequence;
        if(knots.front().acquisition_us<=old.acquisition_stamps.back()||knots.back().acquisition_us>admission_host_us)
            return reject("invalid_acquisition_window");
        uint64_t raw=last_raw_;
        for(size_t i=0;i<records.size();++i){const auto& record=records[i];const auto& packet=record.packet;const auto& slot=plan.slots[i];
            if(packet.sequence!=sequence+1||packet.sequence!=slot.sequence||packet.start_us!=slot.start_us||packet.end_us!=slot.end_us||
               packet.end_us!=knots[i].acquisition_us||packet.stream!=identity_.stream||packet.calibration_revision!=identity_.calibration_revision||
               packet.start_us<old.acquisition_stamps.front()||packet.start_us>=packet.end_us||packet.arrival_us>admission_host_us||packet.end_us>admission_host_us||
               admission_host_us-packet.end_us>BoundedHistoryContract::admitted_freshness_us||
               !packet.interval_qualified||!packet.independent_camera_noise||!positiveNoise(packet.camera_noise))
                return reject("invalid_duplicate_missing_or_stale_capture");
            for(double value:packet.mean_rate)if(!std::isfinite(value))return reject("nonfinite_capture");
            sequence=packet.sequence;if(record.evidence==Evidence::RawRetained)raw=std::max(raw,packet.end_us);}
        std::vector<std::future<std::pair<bool,PhysicalNodeResult>>> jobs;
        for(const auto& node:nodes_)jobs.push_back(std::async(std::launch::async,[&,next=node]() mutable {
            const bool valid=advanceNode(next,settings_,knots,records,second_order_,block_algebra_,split_height_);return std::make_pair(valid,std::move(next));}));
        std::vector<PhysicalNodeResult> next;bool valid=true;
        for(auto& job:jobs){auto result=job.get();valid=valid&&result.first;next.push_back(std::move(result.second));}
        if(!valid)return reject("node_update_failed_no_partial_commit");
        nodes_=std::move(next);last_host_=admission_host_us;last_raw_=raw;last_admission_start_=start;publication_fenced_=false;++committed_windows_;
        out.committed=true;out.committed_windows=committed_windows_;
        for(const auto& node:nodes_){out.retained_components+=node.parts.size();
            for(const auto& part:node.parts)out.maximum_state_dimension=std::max(out.maximum_state_dimension,part.state.mean.size());}
        out.processing_seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
        if(raw)out.publication_age_seconds=(admission_host_us-raw)*1e-6+out.processing_seconds;
        out.eligible_at_commit=raw&&std::isfinite(out.publication_age_seconds)&&out.publication_age_seconds<=.05;
        out.reason=out.eligible_at_commit?"test_only_timely_approximate_bank":"withheld_publication_age_or_no_raw_evidence";return out;
    }
    Publication publication()const{
        Publication out;
        if(!started_||!committed_windows_||!last_raw_||publication_fenced_){out.reason="no_committed_raw_evidence_or_failed_admission";return out;}
        double normalizer=-INFINITY;
        for(const auto& node:nodes_)normalizer=LatentTrajectory::logAdd(normalizer,node.log_prior+node.log_evidence);
        constexpr std::array<size_t,13> axes{0,1,2,3,11,12,4,5,6,7,8,9,10};
        auto& posterior=out.posterior;
        for(const auto& node:nodes_)for(const auto& part:node.parts){SharedTrajectoryPart output;const size_t last=part.state.mean.size()-13;
            output.weight=std::exp(node.log_prior+node.log_evidence+part.log_weight-normalizer);
            for(size_t i=0;i<13;++i){output.mean[i]=part.state.mean[last+axes[i]];
                for(size_t j=0;j<13;++j)output.covariance[i][j]=part.state.covariance[last+axes[i]][last+axes[j]];}
            output.mean[13]=node.node.gain[0];output.mean[14]=node.node.gain[1];posterior.parts.push_back(std::move(output));}
        for(const auto& part:posterior.parts)for(size_t i=0;i<15;++i)posterior.mean[i]+=part.weight*part.mean[i];
        for(const auto& part:posterior.parts)for(size_t i=0;i<15;++i)for(size_t j=0;j<15;++j)
            posterior.covariance[i][j]+=part.weight*(part.covariance[i][j]+(part.mean[i]-posterior.mean[i])*(part.mean[j]-posterior.mean[j]));
        posterior.computed=detail::covariancePsd(posterior.covariance,15);posterior.approximate_uncertified=true;
        posterior.reason="persistent_physical_Gaussian_sum_approximation";posterior.conditional_components=posterior.parts.size();
        out.raw_age_at_admission_seconds=(last_host_-last_raw_)*1e-6;
        out.admission_to_publication_seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-last_admission_start_).count();
        out.acquisition_age_seconds=out.raw_age_at_admission_seconds+out.admission_to_publication_seconds;
        out.publishable=posterior.computed&&out.acquisition_age_seconds<=.05;
        out.reason=out.publishable?"test_only_timely_approximate_posterior":"withheld_publication_age_or_invalid_posterior";
        if(!out.publishable)posterior={}; // Never expose a stale posterior as usable output.
        return out;
    }
    const std::vector<PhysicalNodeResult>& nodes()const{return nodes_;}
    size_t committedWindows()const{return committed_windows_;}
};
} // namespace test_local::relative_navigation::conditional_likelihood
