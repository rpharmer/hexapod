#pragma once
#include "relative_navigation_joint_proposal_integral.hpp"
#include "relative_navigation_fault_block_tree.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// Balance-heuristic density of the JOINT source proposal. Input and label
// mixtures must not be marginalized separately: their source is shared.
inline double jointNodeMixtureLog(const std::vector<double>& input,const std::vector<double>& complement,
        const std::vector<unsigned>& count){
    if(input.size()!=complement.size()||input.size()!=count.size()||input.empty())return NAN;
    const size_t total=std::accumulate(count.begin(),count.end(),size_t(0));if(!total)return NAN;
    double sum=-INFINITY;
    for(size_t s=0;s<input.size();++s)if(count[s]){
        if(std::isnan(input[s])||std::isnan(complement[s])||input[s]==INFINITY||complement[s]==INFINITY)return NAN;
        sum=LatentTrajectory::logAdd(sum,std::log(double(count[s])/total)+input[s]+complement[s]);}
    return sum;
}
inline FaultLabelProposal originalNodeFaultProposal(const FaultModel& law,size_t count){
    FaultLabelProposal out;
    if(!law.declared||count>64||!std::isfinite(law.probability)||law.probability<0||law.probability>1||!positiveNoise(law.covariance))return out;
    out.probability=law.probability;out.log_probability.resize(count);out.valid=true;return out;
}
inline std::vector<uint64_t> nodeBlockMasks(uint64_t sampled,size_t count){
    // One frozen canonical block for ALL source/component strata. Rotating a
    // block with the stratum index would require block-conditional allocations.
    const size_t width=std::min<size_t>(4,count);const uint64_t bits=(uint64_t(1)<<width)-1;
    std::vector<uint64_t> out;for(uint64_t i=0;i<=bits;++i)out.push_back((sampled&~bits)|i);return out;
}
// OFFLINE ONLY. Prepare six proposals, draw from each source, and evaluate
// EVERY target node at the same original standard-normal input. A source's
// physical-domain zero does not erase another target node's valid mass.
template<class Random>JointProposalIntegral integrateJointNodes(const std::vector<LatentTrajectory>& originals,
        const std::vector<double>& prior,unsigned draws,std::vector<Random>& random,std::stop_token stop={},bool fast_labels=false,bool shared_tree=false){
    const auto started=std::chrono::steady_clock::now();
    JointProposalIntegral out;auto& p=out.posterior;out.stratified=out.antithetic=out.node_marginalized=true;p.log_evidence_se=NAN;
    if constexpr(requires{Random::correlated_net;})if(Random::correlated_net){p.reason="node_integral_net_not_supported";return out;}
    const size_t nodes=originals.size();
    if(!normalizedLatentWeights(prior,nodes)||nodes!=6||random.size()!=nodes||draws<4||draws%2){
        p.reason="invalid_node_integral_contract";return out;}
    std::vector<CollapsedMotionModel> models;JointProposalHistoryBank pooled;
    for(const auto& original:originals){
        if(stop.stop_requested()){p.reason="joint_proposal_cancelled";return out;}
        models.emplace_back(original);const auto& model=models.back();
        const auto zero=model.point(std::vector<double>(model.inputDimension()),false,true);
        const auto mode=zero.valid?fitFaultLabelProposal(zero,original.faultModel()):FaultLabelProposal{};
        std::vector<uint64_t> ids;for(const auto& packet:zero.packets)ids.push_back(packet.sequence);
        if(!mode.valid||!pooled.add(ids,mode.mode)||model.inputDimension()!=models.front().inputDimension()||
                model.motionDimension()!=models.front().motionDimension()){
            p.reason="node_integral_identity_or_dimension_mismatch";return out;}}
    const size_t children=nodes*(size_t(1)<<std::min<size_t>(4,pooled.ids.size()));
    if(size_t(draws)>300000/(nodes*children)){p.reason="joint_proposal_conditional_state_budget";return out;}
    out.reserved_conditional_states=size_t(draws)*nodes*children;
    p.input_dimension=models.front().inputDimension();p.motion_dimension=models.front().motionDimension();
    std::vector<JointInputMixture> mixtures;std::vector<FaultLabelProposal> laws,frozen;
    for(size_t s=0;s<nodes;++s){
        if(stop.stop_requested()){p.reason="joint_proposal_cancelled";return out;}
        mixtures.push_back(prepareJointInputMixture(models[s],stop,&pooled));out.fits.push_back(mixtures.back().fits);
        if(!mixtures.back().valid){p.reason="joint_proposal_preparation_failed";return out;}
        auto allocation=jointProposalAllocation(2*mixtures.back().components.size(),draws/2);
        if(allocation.empty()){p.reason="joint_proposal_stratum_capacity";return out;}
        for(auto& n:allocation)n*=2;
        out.allocations.push_back(allocation);
        laws.push_back(originalNodeFaultProposal(originals[s].faultModel(),pooled.ids.size()));
        if(!laws.back().valid){p.reason="invalid_original_fault_law";return out;}
        if(fast_labels){frozen.push_back(fitFaultLabelProposal(models[s].point(std::vector<double>(p.input_dimension),false,true),originals[s].faultModel()));
            if(!frozen.back().valid){p.reason="frozen_fault_proposal_failed";return out;}}}
    out.domain_zeros.resize(nodes);std::vector<CollapsedGaussian> samples;
    const auto prepared=std::chrono::steady_clock::now();
    out.preparation_seconds=std::chrono::duration<double>(prepared-started).count();
    const std::vector<unsigned> source_count(nodes,draws);
    for(size_t s=0;s<nodes;++s){std::vector<double> pair_input;
        for(unsigned i=0;i<draws;++i){
            if(stop.stop_requested()){p.reason="joint_proposal_cancelled";return out;}
            size_t selected=(i/2)%out.allocations[s].size();
            auto u=i%2?reflectJointProposalInput(mixtures[s].components[selected/2],pair_input):mixtures[s].sample(random[s],&selected,selected);
            if(i%2==0)pair_input=u;
            ++p.attempted;
            std::vector<OriginalMotionEvaluation> points;std::vector<std::optional<StructuredFaultProposal>> faults;
            std::vector<double> input_log,complement_log;
            for(size_t n=0;n<nodes;++n){
                points.push_back(originalJointMotionPoint(models[n],u));const auto& e=points.back();
                if(!e.valid){p.reason=e.reason;return out;}
                if(e.domain_zero){++out.domain_zeros[n];faults.emplace_back();}
                else {std::vector<uint64_t> ids;for(const auto& packet:e.point.packets)ids.push_back(packet.sequence);
                    if(ids!=pooled.ids){p.reason="node_integral_stale_packet_identity";return out;}
                    if(fast_labels)faults.emplace_back();
                    else {faults.emplace_back(std::in_place,e.point,originals[n].faultModel(),mixtures[n].masks,&mixtures[n].ids);
                        if(!faults.back()->valid){p.reason="node_integral_fault_proposal_failed";return out;}}}
                input_log.push_back(mixtures[n].logDensity(u,&out.allocations[n]));
                if(!std::isfinite(input_log.back())){p.reason="joint_proposal_invalid_input_density";return out;}}
            uint64_t sampled=0;
            if(fast_labels)sampled=frozen[s].sample(random[s]);
            else if(points[s].domain_zero){
                for(size_t at=0;at<pooled.ids.size();++at)if(random[s].uniform()<laws[s].probability)sampled|=uint64_t(1)<<at;
            }else {const auto path=faults[s]->sample(points[s].point,originals[s].faultModel(),random[s]);
                if(!path.valid){p.reason=path.reason;return out;}sampled=path.component.fault_mask;}
            const auto masks=nodeBlockMasks(sampled,pooled.ids.size());
            for(size_t n=0;n<nodes;++n){double log=-INFINITY;
                if(fast_labels)log=frozenFaultComplementLog(frozen[n],sampled);
                else for(uint64_t mask:masks){const double value=points[n].domain_zero?laws[n].priorLog(mask):
                        faults[n]->logDensity(points[n].point,originals[n].faultModel(),mask);
                    if(std::isnan(value)||value==INFINITY){p.reason="invalid_full_fault_proposal_density";return out;}
                    log=LatentTrajectory::logAdd(log,value);}
                complement_log.push_back(log);}
            const double denominator=jointNodeMixtureLog(input_log,complement_log,source_count);
            if(!std::isfinite(denominator)){p.reason="node_integral_invalid_joint_density";return out;}
            long double norm=0;for(double x:u)norm+=static_cast<long double>(x)*x;
            const double phi=-.5*(u.size()*std::log(2*shared_coverage::pi)+double(norm));
            const size_t group=s*(draws/2)+i/2,first=samples.size();
            for(size_t n=0;n<nodes;++n)if(!points[n].domain_zero){const auto& point=points[n].point;
                if(fast_labels||shared_tree){auto tree=conditionFaultBlockTree(point,originals[n].faultModel(),sampled);
                    if(!tree.valid){p.reason=tree.reason;return out;}
                    for(auto& c:tree.components){const double label_prior=laws[n].priorLog(c.fault_mask);if(label_prior==-INFINITY)continue;
                        c.log_weight+=std::log(prior[n])+phi+label_prior-denominator;c.node=n;c.group=group;
                        if(!std::isfinite(c.log_weight)){p.reason="fast_node_integral_nonfinite_weight";return out;}
                        samples.push_back(std::move(c));++out.conditional_states;}
                    continue;}
                for(uint64_t mask:masks){
                    if(stop.stop_requested()){p.reason="joint_proposal_cancelled";return out;}
                    const double label_prior=laws[n].priorLog(mask);if(label_prior==-INFINITY)continue;
                    MotionBranch state{point.joint_mean,point.joint_covariance,0,mask};
                    for(size_t at=0;at<point.packets.size();++at){MotionBranch next;
                        if(!conditionMotionPacket(point,state,at,(mask>>at)&1?originals[n].faultModel().covariance:point.packets[at].camera,next)){
                            p.reason="node_integral_original_conditioning_failed";return out;}state=std::move(next);}
                    state.log_weight+=std::log(prior[n])+phi+label_prior-denominator;CollapsedGaussian c;
                    if(!extractMotionGaussian(point,state,c)||!std::isfinite(c.log_weight)){
                        p.reason="node_integral_invalid_motion_weight";return out;}
                    c.node=n;c.group=group;samples.push_back(std::move(c));++out.conditional_states;}}
            if(samples.size()==first){CollapsedGaussian zero;zero.node=0;zero.group=group;zero.log_weight=-INFINITY;samples.push_back(zero);}
            if(i%2)out.groups.back().count+=samples.size()-first;
            else out.groups.push_back({s,selected,first,samples.size()-first,sampled});
        }}
    const auto integrated=std::chrono::steady_clock::now();
    out.integration_seconds=std::chrono::duration<double>(integrated-prepared).count();
    finishJointProposal(out,std::move(samples),p.attempted);
    out.summary_seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-integrated).count();return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood
