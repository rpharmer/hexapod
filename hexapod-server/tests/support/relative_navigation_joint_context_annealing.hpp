#pragma once
#include "relative_navigation_joint_annealing.hpp"
#include "relative_navigation_conditional_blocks.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// A beta-invariant partially collapsed move: marginalize a canonical block of
// four labels during the input ellipse, then ALWAYS redraw that block BEFORE
// the remaining label scan. This is not fixed-label input slicing followed by
// a stale-label refresh, nor a change to the original endpoint distribution.
template<class Random>bool jointContextSlice(const CollapsedMotionModel& model,CollapsedMotionPoint& point,
        MotionPrecision& precision,std::vector<double>& input,double beta,unsigned stage,Random& random,JointAnnealingAudit& audit,std::string& reason) {
    const auto& faults=model.model().faultModel();const auto blocks=canonicalFaultBlocks(point,4,4*(stage-1));
    if(blocks.empty()){reason="empty_joint_context_block";return false;}
    const auto& indices=blocks.front();
    const auto conditional=[&](const auto& p,const auto& state,FaultBlockConditional& block,std::vector<double>& weights,double& relative){
        block=inspectFaultBlock(state,p,faults,indices);return faultBlockMasses(block,faults,beta,weights,&relative);};
    FaultBlockConditional selected;std::vector<double> selected_weights;double relative=0;
    if(!conditional(point,precision,selected,selected_weights,relative)){reason="invalid_joint_context_current";return false;}
    const auto original=input;auto auxiliary=input;for(double& x:auxiliary)x=random.normal();
    const double threshold=std::log(std::ldexp(double(random.bits()>>12)+.5,-52));
    double angle=2*shared_coverage::pi*std::ldexp(double(random.bits()>>12)+.5,-52),lo=angle-2*shared_coverage::pi,hi=angle;bool accepted=false;
    for(unsigned trial=0;trial<32;++trial){auto u=original;for(size_t j=0;j<u.size();++j)u[j]=original[j]*std::cos(angle)+auxiliary[j]*std::sin(angle);
        auto candidate=originalJointMotionPoint(model,u);++audit.model_points;++audit.input_proposals;
        if(!candidate.valid){reason=candidate.reason;return false;}
        if(candidate.domain_zero)++audit.domain_rejections;
        else {MotionPrecision next;if(!next.rebuild(candidate.point,faults,precision.mask)){reason="invalid_joint_context_precision";return false;}
            FaultBlockConditional block;std::vector<double> weights;double next_relative=0;
            if(!conditional(candidate.point,next,block,weights,next_relative)){reason="invalid_joint_context_marginal";return false;}
            const double ratio=beta*(next.log_likelihood-precision.log_likelihood)+next_relative-relative;
            if(!std::isfinite(ratio)){reason="nonfinite_joint_context_ratio";return false;}
            if(ratio>threshold){input=std::move(u);point=std::move(candidate.point);precision=std::move(next);selected=std::move(block);selected_weights=std::move(weights);++audit.input_accepts;accepted=true;break;}}
        if(angle<0)lo=angle;else hi=angle;
        if(!(lo<hi)){reason="invalid_joint_context_bracket";return false;}
        if(trial+1<32)angle=lo+(hi-lo)*std::ldexp(double(random.bits()>>12)+.5,-52);
    }
    if(!accepted){reason="joint_context_slice_budget_exhausted";return false;}
    double cumulative=0;const double draw=std::ldexp(double(random.bits()>>12)+.5,-52);uint64_t label=precision.mask;
    for(size_t i=0;i<selected_weights.size();++i)if(selected_weights[i]>0){label=selected.masks[i];cumulative+=selected_weights[i];if(draw<cumulative)break;}
    audit.label_updates+=indices.size();audit.label_flips+=std::popcount(label^precision.mask);
    if(!precision.rebuild(point,faults,label)){reason="invalid_joint_context_refresh";return false;}
    return true;
}
template<class Random>JointAnnealedPath jointContextAnnealedMotionPath(const CollapsedMotionModel& model,Random& random,unsigned temperatures,JointAnnealingAudit& audit) {
    JointAnnealedPath out;
    if(!model.valid()||!temperatures||temperatures>64){out.reason="invalid_context_AIS_contract";return out;}
    const auto& faults=model.model().faultModel();std::vector<double> input(model.inputDimension());for(double& x:input)x=random.normal();
    auto evaluated=originalJointMotionPoint(model,input);++audit.model_points;if(!evaluated.valid){out.reason=evaluated.reason;return out;}
    if(evaluated.domain_zero){out.valid=out.zero_weight=true;out.reason="original_prior_domain_zero_path_not_redrawn";return out;}
    auto point=std::move(evaluated.point);uint64_t labels=0;
    for(size_t at=0;at<point.packets.size();++at)if(random.uniform()<faults.probability)labels|=uint64_t(1)<<at;
    MotionPrecision precision;if(!precision.rebuild(point,faults,labels)){out.reason="initial_context_AIS_precision_failed";return out;}
    double weight=0,previous=0;
    for(unsigned stage=1;stage<=temperatures;++stage){const double beta=jointAnnealingBeta(stage,temperatures);
        const double increment=jointAnnealingIncrement(precision.log_likelihood,previous,beta);
        if(!std::isfinite(increment)){out.reason="nonfinite_context_AIS_increment";return out;}weight+=increment;
        if(!jointContextSlice(model,point,precision,input,beta,stage,random,audit,out.reason))return out;
        const auto blocks=canonicalFaultBlocks(point,1,stage-1);
        if(blocks.size()!=point.packets.size()){out.reason="context_AIS_packet_identity_failed";return out;}
        for(const auto& block:blocks){const size_t at=block[0];const double log_u=std::log(std::ldexp(double(random.bits()>>12)+.5,-52));++audit.label_updates;
            if(faults.probability==0||faults.probability==1)continue;
            const auto flip=precision.inspect(point,faults,at);if(!flip.valid){out.reason="context_AIS_label_conditional_failed";return out;}
            const bool old=(precision.mask>>at)&1;const double odds=(old?-1:1)*(std::log(faults.probability)-std::log1p(-faults.probability))+beta*flip.log_likelihood_ratio;
            if(log_u<-LatentTrajectory::logAdd(0,-odds)){if(!precision.flip(flip,at)){out.reason="context_AIS_label_flip_failed";return out;}++audit.label_flips;}}
        if(!precision.rebuild(point,faults,precision.mask)){out.reason="context_AIS_stage_rebuild_failed";return out;}previous=beta;
    }
    MotionBranch final{point.joint_mean,point.joint_covariance,0,precision.mask};
    for(size_t at=0;at<point.packets.size();++at){MotionBranch next;
        if(!conditionMotionPacket(point,final,at,(precision.mask>>at)&1?faults.covariance:point.packets[at].camera,next)){out.reason="context_AIS_final_conditional_failed";return out;}final=std::move(next);}
    final.log_weight=weight;if(!std::isfinite(weight)||!extractMotionGaussian(point,final,out.component)){out.reason="context_AIS_final_state_invalid";return out;}
    out.valid=true;out.log_weight=weight;out.reason="joint_original_prior_marginal_context_AIS_no_resampling";return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood
