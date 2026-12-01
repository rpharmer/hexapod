#pragma once
#include "relative_navigation_chronological_recursion.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE Stage-1 chronology skeleton only. Nonlinear inputs and discrete
// fault labels are sampled (or exhaustively enumerated on short prefixes);
// analytic motion stays on ChronologicalMotionRecursion / original orthogonal
// coordinates. Not an accuracy cohort, cost screen, worker promotion,
// resampling sweep or production link.
struct ChronologicalRbpfParticle {
    std::vector<double> input;
    ChronologicalMotionRecursion motion;
    uint64_t mask{};
    // Importance weight under the independent label prior proposal: motion
    // evidence only (label prior cancels). Exhaustive banks instead store the
    // full target weight via finish()'s log_weight.
    double log_weight{};
    bool domain_zero{};
    size_t ancestor{};
};
struct ChronologicalRbpfSample {
    bool valid{};
    std::string reason{"not_sampled"};
    ChronologicalRbpfParticle particle;
    CollapsedGaussian component;
    double log_label_proposal{};
};
// Short-prefix exhaustive RBPF bank: branch both labels at each packet with
// incremental chronological observe(). One particle per label history.
inline ExactMotionMixture exhaustiveChronologicalRbpf(const CollapsedMotionPoint& point,const FaultModel& faults,
        unsigned maximum_raw=4){
    ExactMotionMixture out;
    if(!validMotionPoint(point)||!faults.declared||!std::isfinite(faults.probability)||faults.probability<0||
       faults.probability>1||!positiveNoise(faults.covariance)||maximum_raw>12||point.packets.size()>maximum_raw){
        out.reason="invalid_or_exhausted_chronological_rbpf_contract";return out;}
    std::vector<ChronologicalMotionRecursion> bank;
    ChronologicalMotionRecursion root;if(!root.start(point.output_rows[0].size())){out.reason="chronological_rbpf_prior_failed";return out;}
    bank.push_back(std::move(root));
    for(size_t at=0;at<point.packets.size();++at){std::vector<ChronologicalMotionRecursion> next;
        for(const auto& old:bank)for(unsigned fault=0;fault<2;++fault){
            const double prior=fault?faults.probability:1-faults.probability;if(prior==0)continue;
            ChronologicalMotionRecursion branch=old;
            if(!branch.observe(point,faults,at,fault!=0)){out.reason="chronological_rbpf_observe_failed";return out;}
            next.push_back(std::move(branch));}
        if(next.empty()){out.reason="chronological_rbpf_empty_bank";return out;}
        bank=std::move(next);}
    double evidence=-INFINITY;
    for(const auto& filter:bank){CollapsedGaussian component;
        if(!filter.finish(point,component)){out.reason="chronological_rbpf_finish_failed";return out;}
        evidence=LatentTrajectory::logAdd(evidence,component.log_weight);out.components.push_back(std::move(component));}
    out.valid=std::isfinite(evidence);out.log_evidence=evidence;
    out.reason="short_prefix_exhaustive_chronological_rbpf";return out;
}
// Independent-prior proposal: input ~ N(0,I), labels ~ Bernoulli(p), weight =
// chronological motion likelihood. Algebraic identity only when the drawn
// mask is compared to the dense/recursive oracle for that same path.
template<class Random>
ChronologicalRbpfSample sampleChronologicalRbpf(const CollapsedMotionModel& model,Random& random,bool transport=false){
    ChronologicalRbpfSample out;
    if(!model.valid()){out.reason="invalid_chronological_rbpf_model";return out;}
    const auto& faults=model.model().faultModel();
    if(!faults.declared||!std::isfinite(faults.probability)||faults.probability<0||faults.probability>1||
       !positiveNoise(faults.covariance)){out.reason="invalid_chronological_rbpf_fault_law";return out;}
    ChronologicalRbpfParticle particle;particle.ancestor=0;particle.input.resize(model.inputDimension());
    for(double& x:particle.input)x=random.normal();
    auto point=model.point(particle.input,transport,true);
    if(!point.valid){particle.domain_zero=true;out.particle=std::move(particle);out.reason=point.reason;return out;}
    if(!validMotionPoint(point)||point.packets.size()>64){out.reason="invalid_chronological_rbpf_point";return out;}
    if(!particle.motion.start(point.output_rows[0].size())){out.reason="chronological_rbpf_sample_prior_failed";return out;}
    for(size_t at=0;at<point.packets.size();++at){
        const bool fault=random.uniform()<faults.probability;
        const double prior=fault?faults.probability:1-faults.probability;
        if(prior<=0){out.reason="impossible_chronological_rbpf_label";return out;}
        out.log_label_proposal+=std::log(prior);
        if(!particle.motion.observe(point,faults,at,fault)){out.reason="chronological_rbpf_sample_observe_failed";return out;}
    }
    if(!particle.motion.finish(point,out.component)){out.reason="chronological_rbpf_sample_finish_failed";return out;}
    // Target weight includes label prior + motion evidence; proposal includes
    // label prior, so the importance weight is motion evidence alone.
    particle.mask=particle.motion.mask;particle.log_weight=particle.motion.log_motion_evidence;
    particle.domain_zero=false;out.particle=std::move(particle);out.valid=true;
    out.reason="chronological_rbpf_prior_label_proposal_analytic_motion";return out;
}
// Deliberately omit label priors from the exhaustive bank. Must disagree with
// the original-law mixture when p∉{0,0.5,1} and there is more than one packet.
inline ExactMotionMixture exhaustiveChronologicalRbpfWithoutLabelPrior(const CollapsedMotionPoint& point,
        const FaultModel& faults,unsigned maximum_raw=4){
    auto bank=exhaustiveChronologicalRbpf(point,faults,maximum_raw);
    if(!bank.valid)return bank;
    double evidence=-INFINITY;
    for(auto& component:bank.components){
        double log_prior=0;for(size_t at=0;at<point.packets.size();++at){
            const bool fault=(component.fault_mask>>at)&1;
            const double prior=fault?faults.probability:1-faults.probability;
            if(prior<=0){bank.valid=false;bank.reason="impossible_label_in_prior_omission_control";return bank;}
            log_prior+=std::log(prior);}
        component.log_weight-=log_prior;
        evidence=LatentTrajectory::logAdd(evidence,component.log_weight);}
    bank.log_evidence=evidence;bank.reason="label_prior_omitted_chronological_rbpf_negative";return bank;
}
// Packet indices must be applied in increasing order; skipping or reordering
// is rejected by ChronologicalMotionRecursion::observe.
inline bool disorderedChronologicalRbpfObserveRejected(const CollapsedMotionPoint& point,const FaultModel& faults){
    if(!validMotionPoint(point)||point.packets.size()<2||!faults.declared)return false;
    ChronologicalMotionRecursion filter;if(!filter.start(point.output_rows[0].size()))return false;
    if(!filter.observe(point,faults,0,false))return false;
    // Attempt packet 0 again, then skip ahead past packet 1.
    if(filter.observe(point,faults,0,false))return false;
    ChronologicalMotionRecursion skip;if(!skip.start(point.output_rows[0].size()))return false;
    return !skip.observe(point,faults,1,false);
}
// Exact same-history label rejuvenation on a FIXED nonlinear input: draw from
// the exhaustive chronological RBPF posterior. Early faults are revised against
// the full short prefix (no frozen genealogy). Single-path conditional
// predictives are path-dependent once the KF state couples labels, so the
// short-prefix algebra uses the exhaustive bank as the exact discrete smoother.
// Not a production, accuracy, cost or resampling claim.
struct ChronologicalLabelRejuvenation {
    bool valid{};
    std::string reason{"not_rejuvenated"};
    uint64_t mask{};
    double log_weight{};
    CollapsedGaussian component;
};
template<class Random>
ChronologicalLabelRejuvenation sampleChronologicalLabelsExact(const CollapsedMotionPoint& point,const FaultModel& faults,
        Random& random,unsigned maximum_raw=4){
    ChronologicalLabelRejuvenation out;
    const auto bank=exhaustiveChronologicalRbpf(point,faults,maximum_raw);
    if(!bank.valid||bank.components.empty()){out.reason=bank.reason;return out;}
    double maximum=-INFINITY;for(const auto& component:bank.components)maximum=std::max(maximum,component.log_weight);
    if(!std::isfinite(maximum)){out.reason="exact_label_rejuvenation_zero_mass";return out;}
    std::vector<long double> weights;long double sum=0;
    for(const auto& component:bank.components){const long double w=std::exp(static_cast<long double>(component.log_weight-maximum));
        weights.push_back(w);sum+=w;}
    if(!(sum>0)){out.reason="exact_label_rejuvenation_invalid_weights";return out;}
    long double target=static_cast<long double>(random.uniform())*sum,cumulative=0;size_t choose=bank.components.size()-1;
    for(size_t i=0;i<bank.components.size();++i){cumulative+=weights[i];if(cumulative>=target){choose=i;break;}}
    out.component=bank.components[choose];out.mask=out.component.fault_mask;out.log_weight=bank.log_evidence;
    out.valid=true;out.reason="exact_chronological_label_rejuvenation_same_prefix_history";return out;
}
// Negative genealogy control: freeze the first `frozen` label bits from
// `seed_mask`, then draw the suffix from the conditional exhaustive posterior
// given that prefix. Early faults cannot be revised against later evidence.
template<class Random>
ChronologicalLabelRejuvenation sampleChronologicalLabelsFrozenPrefix(const CollapsedMotionPoint& point,const FaultModel& faults,
        uint64_t seed_mask,size_t frozen,Random& random,unsigned maximum_raw=4){
    ChronologicalLabelRejuvenation out;
    if(!validMotionPoint(point)||frozen==0||frozen>point.packets.size()||point.packets.size()>maximum_raw||
       !faults.declared){out.reason="invalid_frozen_prefix_contract";return out;}
    const auto bank=exhaustiveChronologicalRbpf(point,faults,maximum_raw);
    if(!bank.valid){out.reason=bank.reason;return out;}
    const uint64_t freeze_bits=(frozen>=64)?~0ULL:((1ULL<<frozen)-1);const uint64_t required=seed_mask&freeze_bits;
    double maximum=-INFINITY;std::vector<size_t> allowed;
    for(size_t i=0;i<bank.components.size();++i)if((bank.components[i].fault_mask&freeze_bits)==required){
        allowed.push_back(i);maximum=std::max(maximum,bank.components[i].log_weight);}
    if(allowed.empty()||!std::isfinite(maximum)){out.reason="frozen_prefix_has_no_posterior_mass";return out;}
    std::vector<long double> weights;long double sum=0;double evidence=-INFINITY;
    for(size_t i:allowed){const long double w=std::exp(static_cast<long double>(bank.components[i].log_weight-maximum));
        weights.push_back(w);sum+=w;evidence=LatentTrajectory::logAdd(evidence,bank.components[i].log_weight);}
    if(!(sum>0)){out.reason="frozen_prefix_invalid_weights";return out;}
    long double target=static_cast<long double>(random.uniform())*sum,cumulative=0;size_t choose=allowed.back();
    for(size_t k=0;k<allowed.size();++k){cumulative+=weights[k];if(cumulative>=target){choose=allowed[k];break;}}
    out.component=bank.components[choose];out.mask=out.component.fault_mask;out.log_weight=evidence;
    out.valid=true;out.reason="frozen_early_fault_genealogy_negative";return out;
}
}
