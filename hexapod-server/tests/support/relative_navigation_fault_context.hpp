#pragma once
#include "relative_navigation_conditional_blocks.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE deterministic diagnostic. Integrate Gaussian motion, condition on
// node, original input AND all other labels. This is not a marginal posterior,
// an augmented-motion responsibility, or a sampler update. No RNG/state edits.
inline bool collapsedFaultProbabilities(const CollapsedMotionPoint& point,
    const FaultModel& faults, uint64_t mask, double beta, std::vector<double>& result) {
    if(!validMotionPoint(point)||!faults.declared||!positiveNoise(faults.covariance)||
       !std::isfinite(faults.probability)||faults.probability<0||faults.probability>1||
       !std::isfinite(beta)||beta<0||beta>1||
       !std::isfinite(blockLabelPrior(mask,point.packets.size(),faults)))return false;
    for(size_t i=0;i<point.packets.size();++i)
        if(!point.packets[i].sequence||(i&&point.packets[i-1].sequence>=point.packets[i].sequence))return false;
    MotionPrecision precision;if(!precision.rebuild(point,faults,mask,true))return false;
    std::vector<double> probabilities(point.packets.size(),faults.probability);
    if(faults.probability>0&&faults.probability<1&&beta>0)for(size_t at=0;at<point.packets.size();++at) {
        const auto flip=precision.inspect(point,faults,at);if(!flip.valid)return false;
        const double odds=std::log(faults.probability)-std::log1p(-faults.probability)+
            beta*(((mask>>at)&1)?-1:1)*flip.log_likelihood_ratio;
        const double p=std::exp(-LatentTrajectory::logAdd(0,-odds));
        if(!std::isfinite(p)||p<0||p>1)return false;
        probabilities[at]=p;
    }
    result=std::move(probabilities);return true;
}
inline bool collapsedFaultBlockProbabilities(const CollapsedMotionPoint& point,
    const FaultModel& faults,uint64_t mask,double beta,unsigned width,unsigned stage,
    std::vector<double>& result,std::string* reason=nullptr,double* legacy_normalization_excess=nullptr) {
    const auto fail=[&](const std::string& why){if(reason)*reason=why;return false;};
    if(width<1||width>4||!std::isfinite(beta)||beta<0||beta>1||
       !faults.declared||!positiveNoise(faults.covariance)||!std::isfinite(faults.probability)||
       faults.probability<0||faults.probability>1||!validMotionPoint(point)||
       !std::isfinite(blockLabelPrior(mask,point.packets.size(),faults)))return fail("invalid_block_probability_contract");
    for(size_t i=0;i<point.packets.size();++i)if(!point.packets[i].sequence||
        (i&&point.packets[i-1].sequence>=point.packets[i].sequence))return fail("invalid_block_probability_IDs");
    MotionPrecision precision;if(!precision.rebuild(point,faults,mask,true))return fail("block_probability_precision_failed");
    std::vector<double> probabilities(point.packets.size()),legacy(point.packets.size());
    for(const auto& indices:canonicalFaultBlocks(point,width,stage)) {
        const auto block=inspectFaultBlock(precision,point,faults,indices);if(!block.valid)return fail("block_probability_factorization_failed_at_"+std::to_string(indices.front()));
        std::vector<double> weights;if(!faultBlockMasses(block,faults,beta,weights))return fail("block_probability_normalization_failed");
        for(size_t i=0;i<weights.size();++i)for(size_t at:indices)if((block.masks[i]>>at)&1)probabilities[at]+=weights[i];
        if(legacy_normalization_excess) {
            // Explicit rejected numerical control, never used by a sampler:
            // cancellation of a large common unchanged-label prior in log space.
            std::vector<double> logs(block.masks.size());double total=-INFINITY;
            for(size_t i=0;i<logs.size();++i){logs[i]=blockLabelPrior(block.masks[i],point.packets.size(),faults)+beta*block.likelihood_ratio[i];total=LatentTrajectory::logAdd(total,logs[i]);}
            for(size_t i=0;i<logs.size();++i)for(size_t at:indices)if((block.masks[i]>>at)&1)legacy[at]+=std::exp(logs[i]-total);
        }
    }
    for(double p:probabilities)if(!std::isfinite(p)||p<0||p>1+32*std::numeric_limits<double>::epsilon())return fail("block_probability_out_of_range");
    if(legacy_normalization_excess){*legacy_normalization_excess=0;for(double p:legacy)*legacy_normalization_excess=std::max(*legacy_normalization_excess,p-1);}
    result=std::move(probabilities);return true;
}
}
