#pragma once
#include "relative_navigation_joint_context_annealing.hpp"
#include <memory>
#include <set>

namespace test_local::relative_navigation::conditional_likelihood {
// Authorized TEST-ONLY change of numerical representation. No prior node or
// model label is removed. Resampling reallocates computational samples; their
// genealogy and independent-repetition disagreement must remain observable.
inline std::vector<size_t> systematicJointParents(const std::vector<long double>& weights,double offset) {
    if(weights.empty()||!std::isfinite(offset)||offset<0||offset>=1)return {};
    long double total=0;for(auto w:weights){if(!std::isfinite(w)||w<0)return {};total+=w;}
    if(!(total>0)||!std::isfinite(total))return {};
    std::vector<size_t> parents;size_t at=0;long double cumulative=weights[0];
    for(size_t i=0;i<weights.size();++i){const long double target=(static_cast<long double>(i)+offset)*total/weights.size();
        while(at+1<weights.size()&&cumulative<=target)cumulative+=weights[++at];
        if(weights[at]<=0)return {};
        parents.push_back(at);}
    return parents;
}
struct JointSMCParticle {
    std::vector<double> input;std::shared_ptr<const CollapsedMotionPoint> point;MotionPrecision precision;
    size_t ancestor{};bool domain_zero{};
};
struct JointSMCStage {double beta{},pre_resampling_ESS{},maximum_weight{};size_t selected_parents{},initial_ancestors{};bool resampled{};};
struct JointSMCResult {
    bool valid{};std::string reason;double log_evidence{};size_t initial_domain_zero{};
    std::vector<CollapsedGaussian> particles;std::vector<JointSMCStage> stages;JointAnnealingAudit audit;
};
template<class Random>JointSMCResult jointMotionSMC(const CollapsedMotionModel& model,Random& random,unsigned count=32,unsigned temperatures=32,double step=.25,bool context=false,bool ess_half=false) {
    JointSMCResult out;if(!model.valid()||!count||count>256||!temperatures||temperatures>64||!std::isfinite(step)||step<=0||step>1){out.reason="invalid_joint_SMC_contract";return out;}
    const auto& faults=model.model().faultModel();if(!faults.declared||faults.probability<0||faults.probability>1||!std::isfinite(faults.probability)||!positiveNoise(faults.covariance)){out.reason="invalid_SMC_fault_law";return out;}
    std::vector<JointSMCParticle> population;population.reserve(count);
    for(unsigned i=0;i<count;++i){JointSMCParticle particle;particle.ancestor=i;particle.input.resize(model.inputDimension());for(double& x:particle.input)x=random.normal();
        auto value=originalJointMotionPoint(model,particle.input);++out.audit.model_points;
        if(!value.valid){out.reason=value.reason;return out;}
        // Sample labels from the unchanged prior even for a zero-domain draw.
        // The original model records (including missing) do not add labels.
        const size_t raw=std::count_if(model.model().records().begin(),model.model().records().end(),[](const auto& r){return r.evidence==Evidence::RawRetained;});
        uint64_t labels=0;for(size_t at=0;at<raw;++at)if(random.uniform()<faults.probability)labels|=uint64_t(1)<<at;
        particle.domain_zero=value.domain_zero;
        if(value.domain_zero)++out.initial_domain_zero;
        else {particle.point=std::make_shared<const CollapsedMotionPoint>(std::move(value.point));if(!particle.precision.rebuild(*particle.point,faults,labels)){out.reason="initial_SMC_precision_failed";return out;}}
        population.push_back(std::move(particle));}
    const double retain=std::sqrt(1-step*step);double previous=0;std::vector<double> carried_log_weight(count,0);
    for(unsigned stage=1;stage<=temperatures;++stage){const double beta=jointAnnealingBeta(stage,temperatures);double maximum=-INFINITY;std::vector<double> logs;
        for(size_t i=0;i<population.size();++i){const auto& p=population[i];const double log=p.domain_zero?-INFINITY:carried_log_weight[i]+jointAnnealingIncrement(p.precision.log_likelihood,previous,beta);if(std::isnan(log)||log==INFINITY){out.reason="invalid_SMC_weight";return out;}logs.push_back(log);maximum=std::max(maximum,log);}
        if(!std::isfinite(maximum)){out.reason="SMC_zero_mass_node_not_redrawn_or_dropped";return out;}
        std::vector<long double> weights;long double sum=0,squares=0;for(double log:logs){const long double w=std::exp(static_cast<long double>(log)-maximum);weights.push_back(w);sum+=w;squares+=w*w;}
        if(!(sum>0)||!std::isfinite(sum)){out.reason="invalid_SMC_normalization";return out;}
        const double increment=maximum+double(std::log(sum/count));out.log_evidence+=increment;
        const double offset=random.uniform(); // reserve one draw even when skipped
        const bool resample=!ess_half||sum*sum/squares<count*.5L||std::any_of(population.begin(),population.end(),[](const auto& p){return p.domain_zero;});
        std::vector<size_t> parents;if(resample)parents=systematicJointParents(weights,offset);else for(size_t i=0;i<count;++i)parents.push_back(i);
        if(parents.size()!=count){out.reason="SMC_resampling_failed";return out;}
        std::set<size_t> distinct(parents.begin(),parents.end()),ancestors;std::vector<JointSMCParticle> next;next.reserve(count);
        for(size_t parent:parents){if(population[parent].domain_zero){out.reason="SMC_selected_zero_mass_parent";return out;}next.push_back(population[parent]);ancestors.insert(population[parent].ancestor);}
        out.stages.push_back({beta,double(sum*sum/squares),double(*std::max_element(weights.begin(),weights.end())/sum),distinct.size(),ancestors.size(),resample});population=std::move(next);
        // Weights have mean one. An invariant move does NOT make unequal
        // weights uniform; keep them through every skipped resampling event.
        for(size_t i=0;i<count;++i)carried_log_weight[i]=resample?0:logs[i]-increment;
        for(auto& particle:population){
            if(context){auto point=*particle.point;if(!jointContextSlice(model,point,particle.precision,particle.input,beta,stage,random,out.audit,out.reason))return out;
                particle.point=std::make_shared<const CollapsedMotionPoint>(std::move(point));}
            else {auto trial=particle.input;for(size_t j=0;j<trial.size();++j)trial[j]=retain*particle.input[j]+step*random.normal();
            auto candidate=originalJointMotionPoint(model,trial);++out.audit.model_points;++out.audit.input_proposals;
            const double log_u=std::log(std::ldexp(double(random.bits()>>12)+.5,-52));
            if(!candidate.valid){out.reason=candidate.reason;return out;}
            if(candidate.domain_zero)++out.audit.domain_rejections;
            else {MotionPrecision precision;if(!precision.rebuild(candidate.point,faults,particle.precision.mask)){out.reason="SMC_candidate_precision_failed";return out;}
                if(log_u<beta*(precision.log_likelihood-particle.precision.log_likelihood)){particle.input=std::move(trial);particle.point=std::make_shared<const CollapsedMotionPoint>(std::move(candidate.point));particle.precision=std::move(precision);++out.audit.input_accepts;}}}
            const auto& point=*particle.point;const auto blocks=canonicalFaultBlocks(point,1,stage-1);
            if(blocks.size()!=point.packets.size()){out.reason="SMC_packet_identity_failed";return out;}
            for(const auto& block:blocks){const size_t at=block[0];const double uniform=std::log(std::ldexp(double(random.bits()>>12)+.5,-52));++out.audit.label_updates;
                if(faults.probability==0||faults.probability==1)continue;
                const auto flip=particle.precision.inspect(point,faults,at);if(!flip.valid){out.reason="SMC_label_conditional_failed";return out;}
                const bool old=(particle.precision.mask>>at)&1;const double odds=(old?-1:1)*(std::log(faults.probability)-std::log1p(-faults.probability))+beta*flip.log_likelihood_ratio;
                if(uniform<-LatentTrajectory::logAdd(0,-odds)){if(!particle.precision.flip(flip,at)){out.reason="SMC_label_flip_failed";return out;}++out.audit.label_flips;}}
            if(!particle.precision.rebuild(point,faults,particle.precision.mask)){out.reason="SMC_stage_rebuild_failed";return out;}}
        previous=beta;
    }
    for(size_t i=0;i<population.size();++i){const auto& p=population[i];const auto& point=*p.point;MotionBranch state{point.joint_mean,point.joint_covariance,0,p.precision.mask};
        for(size_t at=0;at<point.packets.size();++at){MotionBranch next;if(!conditionMotionPacket(point,state,at,(p.precision.mask>>at)&1?faults.covariance:point.packets[at].camera,next)){out.reason="SMC_final_conditional_failed";return out;}state=std::move(next);}
        state.log_weight=out.log_evidence+carried_log_weight[i];CollapsedGaussian c;if(!extractMotionGaussian(point,state,c)){out.reason="SMC_final_state_invalid";return out;}out.particles.push_back(std::move(c));}
    out.valid=std::isfinite(out.log_evidence)&&out.particles.size()==count;out.reason="original_joint_SMC_independent_prior_node_island";return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood
