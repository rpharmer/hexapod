#pragma once
#include "relative_navigation_collapsed_motion.hpp"
#include "relative_navigation_conditional_likelihood.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE algebra only. Exact chronological conditioning on the ORIGINAL
// orthogonal motion coordinates at a fixed input path and fault history.
// Shared process roots and every exposure-endpoint row remain; the filter does
// not reduce to exported physical moments or assume a Markov rank from the
// observed 2+2*frames count. No particle filter, resampling or production link.
struct ChronologicalMotionRecursion {
    bool valid{};std::string reason{"not_started"};
    std::vector<double> mean;TrajectorySquare covariance;
    double log_motion_evidence{};double log_label_prior{};uint64_t mask{};size_t packets_applied{};
    bool start(size_t rank){
        valid=false;reason="invalid_motion_rank";mean.clear();log_motion_evidence=0;log_label_prior=0;mask=0;packets_applied=0;
        if(rank==0||rank>512)return false;
        mean.assign(rank,0);covariance=TrajectorySquare(rank);
        for(size_t i=0;i<rank;++i)covariance[i][i]=1;
        valid=true;reason="original_motion_prior";return true;
    }
    bool observe(const CollapsedMotionPoint& point,const FaultModel& faults,size_t at,bool fault){
        if(!valid||!validMotionPoint(point)||at!=packets_applied||at>=point.packets.size()||
           !faults.declared||!std::isfinite(faults.probability)||faults.probability<0||faults.probability>1||
           !positiveNoise(faults.covariance)||mean.size()!=point.output_rows[0].size()||
           covariance.n!=mean.size()){valid=false;reason="invalid_chronological_observe";return false;}
        const double prior=fault?faults.probability:1-faults.probability;if(prior<=0){valid=false;reason="impossible_fault_label";return false;}
        const auto& packet=point.packets[at];const size_t n=mean.size();
        std::array<std::vector<double>,2> h=packet.h;Pair residual{};
        for(size_t a=0;a<2;++a){residual[a]=packet.observed[a]-packet.offset[a];for(size_t j=0;j<n;++j)residual[a]-=h[a][j]*mean[j];}
        std::vector<Pair> cross(n),gain(n);for(size_t i=0;i<n;++i)for(size_t a=0;a<2;++a)for(size_t j=0;j<n;++j)cross[i][a]+=covariance[i][j]*h[a][j];
        std::vector<double> next_mean(n);TrajectorySquare next(n);
        const auto update=conditionGaussianPrepared(mean,covariance,h,residual,fault?faults.covariance:packet.camera,n,cross,gain,next_mean,next,true);
        if(!update.valid){valid=false;reason="chronological_motion_update_failed";return false;}
        mean=std::move(next_mean);covariance=std::move(next);log_motion_evidence+=update.log_likelihood;log_label_prior+=std::log(prior);
        if(fault)mask|=uint64_t(1)<<at;
        ++packets_applied;reason="chronological_packet_conditioned";return true;
    }
    bool finish(const CollapsedMotionPoint& point,CollapsedGaussian& out)const{
        if(!valid||!validMotionPoint(point)||packets_applied!=point.packets.size()||mean.size()!=point.output_rows[0].size())return false;
        if(!detail::covariancePsd(covariance,mean.size()))return false;
        CollapsedGaussian next;next.mean=point.baseline;next.fault_mask=mask;next.log_weight=log_label_prior+log_motion_evidence;
        const size_t rank=mean.size();
        for(size_t i=0;i<6;++i){next.mean[i]=point.baseline[i];for(size_t k=0;k<rank;++k)next.mean[i]+=point.output_rows[i][k]*mean[k];
            for(size_t j=0;j<6;++j){double value=0;for(size_t a=0;a<rank;++a){double row=0;for(size_t b=0;b<rank;++b)row+=covariance[a][b]*point.output_rows[j][b];value+=point.output_rows[i][a]*row;}
                next.covariance[i][j]=value;}}
        for(double value:next.mean)if(!std::isfinite(value))return false;
        for(size_t i=0;i<6;++i)if(!std::isfinite(next.covariance[i][i])||next.covariance[i][i]<0)return false;
        if(!detail::covariancePsd(next.covariance,6)||!std::isfinite(next.log_weight))return false;
        out=std::move(next);return true;
    }
};
// Prefix of a fixed-input collapsed point: retain only the first `packets`
// raw factors and their joint blocks. Used as the dense oracle for a
// chronological prefix, not as a replacement physical state.
inline CollapsedMotionPoint chronologicalPrefixPoint(CollapsedMotionPoint full,size_t packets){
    if(packets>full.packets.size()){full.valid=false;full.reason="prefix_exceeds_packets";return full;}
    full.packets.resize(packets);const size_t n=6+2*packets;full.joint_mean.resize(n);TrajectorySquare covariance(n);
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)covariance[i][j]=full.joint_covariance[i][j];
    full.joint_covariance=std::move(covariance);return full;
}
inline bool chronologicalRecursion(const CollapsedMotionPoint& point,const FaultModel& faults,uint64_t mask,CollapsedGaussian& out,std::vector<double>* prefix_evidence=nullptr){
    ChronologicalMotionRecursion filter;if(!filter.start(point.output_rows[0].size()))return false;
    if(prefix_evidence)prefix_evidence->clear();
    for(size_t at=0;at<point.packets.size();++at){
        if(!filter.observe(point,faults,at,(mask>>at)&1))return false;
        if(prefix_evidence)prefix_evidence->push_back(filter.log_label_prior+filter.log_motion_evidence);
    }
    return filter.finish(point,out);
}
// Local domain factorization on the original process law. `inputInnovationBlocks`
// index GaussianSplit::inputs coordinates; expand through CollapsedMotionModel
// before evaluate. Future input roots may not alter past path/domain decisions.
inline bool pastDomainIndependentOfFuture(const CollapsedMotionModel& model,const std::vector<double>& base_input,size_t cut_frame,const std::vector<double>& future_input_delta,
        LatentTrajectory::Failure* base_failure=nullptr,LatentTrajectory::Failure* perturbed_failure=nullptr){
    if(!model.valid()||base_input.size()!=model.inputDimension()||future_input_delta.size()!=model.inputDimension()||cut_frame>=model.model().grid().size())return false;
    const auto blocks=model.model().inputInnovationBlocks();if(blocks.size()!=model.model().grid().size())return false;
    for(const auto& block:blocks)if(block.frame<=cut_frame)for(size_t j=block.begin;j<block.end;++j)if(future_input_delta[j]!=0)return false;
    std::vector<double> base_full,perturbed_full;if(!model.expand(base_input,base_full))return false;
    auto perturbed_input=base_input;for(size_t j=0;j<base_input.size();++j)perturbed_input[j]+=future_input_delta[j];
    if(!model.expand(perturbed_input,perturbed_full))return false;
    LatentTrajectory::Evaluation a,b;LatentTrajectory::Failure fa,fb;
    const bool ok_a=model.model().evaluate(base_full,a,false,&fa);
    const bool ok_b=model.model().evaluate(perturbed_full,b,false,&fb);
    if(base_failure)*base_failure=fa;
    if(perturbed_failure)*perturbed_failure=fb;
    if(!ok_a&&fa.frame<=cut_frame)return !ok_b&&fb.frame==fa.frame&&std::string(fb.reason)==fa.reason;
    if(!ok_b&&fb.frame<=cut_frame)return !ok_a&&fa.frame==fb.frame&&std::string(fa.reason)==fb.reason;
    // Future-only domain refusals may differ; they do not refute past factorization.
    if(!ok_a||!ok_b)return true;
    if(a.path.size()<=cut_frame||b.path.size()<=cut_frame)return false;
    for(size_t i=0;i<=cut_frame;++i)if(a.path[i]!=b.path[i])return false;
    return true;
}
}
