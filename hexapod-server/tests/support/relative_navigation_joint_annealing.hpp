#pragma once
#include "relative_navigation_fault_paths.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE independent AIS paths, not particle resampling. Endpoint density is
// phi(original inputs) p(original labels) L(collapsed motion) 1_D. Temperatures
// change only a numerical bridge; no camera noise/prior/domain is changed.
struct JointAnnealingRandom : FaultPathRandom {
    double normal(){const double radius=std::sqrt(-2*std::log1p(-uniform()));return radius*std::cos(2*shared_coverage::pi*uniform());}
};
inline double jointAnnealingBeta(unsigned stage,unsigned count) {
    if(!count||stage>count)return NAN;
    if(!stage)return 0;
    return stage==count?1:std::exp2(-12*(1-double(stage)/count));
}
inline double jointAnnealingIncrement(double log_likelihood,double old_beta,double beta) {
    if(!(beta>old_beta)||old_beta<0||beta>1||std::isnan(log_likelihood)||log_likelihood==INFINITY)return NAN;
    return (beta-old_beta)*log_likelihood;
}
struct JointAnnealingAudit {
    size_t model_points{},input_proposals{},input_accepts{},domain_rejections{},label_updates{},label_flips{};
};
struct OriginalMotionEvaluation {bool valid{},domain_zero{};CollapsedMotionPoint point;std::string reason;};
inline OriginalMotionEvaluation originalJointMotionPoint(const CollapsedMotionModel& model,const std::vector<double>& input) {
    OriginalMotionEvaluation out;out.point=model.point(input,false,true);
    if(out.point.valid){out.valid=true;return out;}
    std::vector<double> full;LatentTrajectory::Evaluation value;LatentTrajectory::Failure failure;
    if(!model.expand(input,full)||model.model().evaluate(full,value,false,&failure)){out.reason="unclassified_joint_input_failure";return out;}
    out.reason=failure.reason;out.domain_zero=out.reason=="initial_input_out_of_domain"||out.reason=="predicted_input_out_of_domain"||out.reason=="exposure_projection_out_of_domain";
    out.valid=out.domain_zero;return out;
}
struct JointAnnealedPath {bool valid{},zero_weight{};std::string reason;CollapsedGaussian component;double log_weight{-INFINITY};};
template<class Random>JointAnnealedPath jointAnnealedMotionPath(const CollapsedMotionModel& model,Random& random,unsigned temperatures,double input_step,JointAnnealingAudit& audit) {
    JointAnnealedPath out;
    if(!model.valid()||!temperatures||temperatures>64||!std::isfinite(input_step)||input_step<=0||input_step>1){out.reason="invalid_joint_annealing_contract";return out;}
    const auto& faults=model.model().faultModel();
    if(!faults.declared||faults.probability<0||faults.probability>1||!std::isfinite(faults.probability)||!positiveNoise(faults.covariance)){out.reason="invalid_original_fault_law";return out;}
    std::vector<double> input(model.inputDimension());for(double& x:input)x=random.normal();
    auto evaluated=originalJointMotionPoint(model,input);++audit.model_points;
    if(!evaluated.valid){out.reason=evaluated.reason;return out;}
    // A zero initial domain contribution is retained as a zero-weight path.
    // Never redraw until valid: that would condition the original prior.
    if(evaluated.domain_zero){out.valid=out.zero_weight=true;out.reason="original_prior_domain_zero_path_not_redrawn";return out;}
    auto point=std::move(evaluated.point);uint64_t labels=0;
    for(size_t at=0;at<point.packets.size();++at)if(random.uniform()<faults.probability)labels|=uint64_t(1)<<at;
    MotionPrecision precision;if(!precision.rebuild(point,faults,labels)){out.reason="initial_joint_precision_failed";return out;}
    const double retain=std::sqrt(1-input_step*input_step);double weight=0,previous=0;
    for(unsigned stage=1;stage<=temperatures;++stage) {
        const double beta=jointAnnealingBeta(stage,temperatures),increment=jointAnnealingIncrement(precision.log_likelihood,previous,beta);
        if(!std::isfinite(increment)){out.reason="nonfinite_joint_annealing_increment";return out;}weight+=increment;
        // Weight the PRE-transition state, then use a beta-invariant pCN move.
        // Gaussian prior/proposal factors cancel; physical-domain failures reject.
        auto trial=input;for(size_t j=0;j<trial.size();++j)trial[j]=retain*input[j]+input_step*random.normal();
        auto candidate=originalJointMotionPoint(model,trial);++audit.model_points;++audit.input_proposals;
        const double log_uniform=std::log(std::ldexp(double(random.bits()>>12)+.5,-52));
        if(!candidate.valid){out.reason=candidate.reason;return out;}
        if(candidate.domain_zero)++audit.domain_rejections;
        else {MotionPrecision next;if(!next.rebuild(candidate.point,faults,precision.mask)){out.reason="joint_proposal_precision_failed";return out;}
            if(log_uniform<beta*(next.log_likelihood-precision.log_likelihood)){input=std::move(trial);point=std::move(candidate.point);precision=std::move(next);++audit.input_accepts;}}
        // All-observation, motion-marginalized Gibbs scan at this SAME beta.
        const auto blocks=canonicalFaultBlocks(point,1,stage-1);
        if(blocks.size()!=point.packets.size()){out.reason="joint_packet_identity_failed";return out;}
        for(const auto& block:blocks){const size_t at=block[0];const double log_u=std::log(std::ldexp(double(random.bits()>>12)+.5,-52));++audit.label_updates;
            if(faults.probability==0||faults.probability==1)continue;
            const auto flip=precision.inspect(point,faults,at);if(!flip.valid){out.reason="joint_label_conditional_failed";return out;}
            const bool old=(precision.mask>>at)&1;
            const double odds=(old?-1:1)*(std::log(faults.probability)-std::log1p(-faults.probability))+beta*flip.log_likelihood_ratio;
            if(log_u<-LatentTrajectory::logAdd(0,-odds)){if(!precision.flip(flip,at)){out.reason="joint_label_flip_failed";return out;}++audit.label_flips;}}
        // Bound accumulated inverse-update roundoff without covariance jitter.
        if(!precision.rebuild(point,faults,precision.mask)){out.reason="joint_stage_precision_rebuild_failed";return out;}
        previous=beta;
    }
    MotionBranch final{point.joint_mean,point.joint_covariance,0,precision.mask};
    for(size_t at=0;at<point.packets.size();++at){MotionBranch next;
        if(!conditionMotionPacket(point,final,at,(precision.mask>>at)&1?faults.covariance:point.packets[at].camera,next)){out.reason="joint_final_conditional_failed";return out;}
        final=std::move(next);}
    final.log_weight=weight;
    if(!std::isfinite(weight)||!extractMotionGaussian(point,final,out.component)){out.reason="joint_final_state_invalid";return out;}
    out.valid=true;out.log_weight=weight;out.reason="original_prior_joint_input_fault_AIS_no_resampling";return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood
