#pragma once
#include "relative_navigation_joint_proposal_integral.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// Marginal of the NORMALIZED defensive frozen label proposal, not a new fault
// prior. Both product components sum the first four labels to one exactly.
inline double frozenFaultComplementLog(const FaultLabelProposal& proposal,uint64_t mask){
    if(!proposal.valid||proposal.log_probability.size()>64)return NAN;
    double original=0,fitted=0;
    for(size_t i=4;i<proposal.log_probability.size();++i){
        const bool bad=(mask>>i)&1;const double probability=bad?proposal.probability:1-proposal.probability;
        original+=std::log(probability);fitted+=proposal.log_probability[i][bad];}
    return LatentTrajectory::logAdd(original,fitted)-std::log(2.);
}
// Exact same conditional Gaussian law as conditioning every complete mask.
// Condition the common complement once, then share the 2^4 binary tree. The
// small block carries output/complement cross-covariance after conditioning.
inline JointFaultBundle conditionFaultBlockTree(const CollapsedMotionPoint& point,const FaultModel& law,
        uint64_t complement_mask){
    JointFaultBundle out;if(!validMotionPoint(point)||!law.declared||!std::isfinite(law.probability)||law.probability<0||law.probability>1||!positiveNoise(law.covariance)){
        out.reason="invalid_fault_block_tree";return out;}
    const size_t width=std::min<size_t>(4,point.packets.size());
    const uint64_t bits=(uint64_t(1)<<width)-1;complement_mask&=~bits;
    if(point.packets.size()<64&&(complement_mask>>point.packets.size())){out.reason="fault_block_tree_mask_out_of_range";return out;}
    MotionBranch common{point.joint_mean,point.joint_covariance,0,complement_mask};
    for(size_t at=width;at<point.packets.size();++at){MotionBranch next;
        if(!conditionMotionPacket(point,common,at,(complement_mask>>at)&1?law.covariance:point.packets[at].camera,next)){
            out.reason="fault_block_tree_complement_failed";return out;}common=std::move(next);}
    auto block=point;block.packets.resize(width);block.joint_mean.resize(6+2*width);block.joint_covariance=TrajectorySquare(6+2*width);
    MotionBranch base;base.mean.assign(common.mean.begin(),common.mean.begin()+6+2*width);
    base.covariance=TrajectorySquare(6+2*width);base.log_weight=common.log_weight;base.fault_mask=complement_mask;
    for(size_t i=0;i<base.mean.size();++i)for(size_t j=0;j<base.mean.size();++j)base.covariance[i][j]=common.covariance[i][j];
    std::vector<MotionBranch> bank{std::move(base)};
    for(size_t at=0;at<width;++at){std::vector<MotionBranch> next;
        for(const auto& old:bank)for(unsigned bad=0;bad<2;++bad){MotionBranch branch;
            if(!conditionMotionPacket(block,old,at,bad?law.covariance:block.packets[at].camera,branch)){
                out.reason="fault_block_tree_condition_failed";return out;}
            if(bad)branch.fault_mask|=uint64_t(1)<<at;
            next.push_back(std::move(branch));}bank=std::move(next);}
    for(const auto& branch:bank){CollapsedGaussian c;if(!extractMotionGaussian(block,branch,c)){
            out.reason="fault_block_tree_output_failed";return out;}out.components.push_back(std::move(c));}
    std::sort(out.components.begin(),out.components.end(),[](const auto& a,const auto& b){return a.fault_mask<b.fault_mask;});
    out.valid=true;out.reason="exact_shared_complement_and_block_tree";return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood
