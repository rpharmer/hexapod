#pragma once
#include "relative_navigation_collapsed_motion.hpp"
#include "relative_navigation_retrospective_faults.hpp"
#include <map>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE ONLY. This density is evaluated on a specified complete history,
// independently of drawing it. It audits the existing predictive sampler's
// target/proposal correction; it is NOT a posterior history probability.
inline double predictiveFaultLogDensity(const CollapsedMotionPoint& point,const FaultModel& faults,uint64_t mask) {
    if(!validMotionPoint(point)||!faults.declared||!positiveNoise(faults.covariance)||
       !std::isfinite(faults.probability)||faults.probability<0||faults.probability>1||
       (point.packets.size()<64&&(mask>>point.packets.size())))return NAN;
    MotionBranch state{point.joint_mean,point.joint_covariance,0,0};double density=0;
    for(size_t at=0;at<point.packets.size();++at) {
        const size_t a=6+2*at,b=a+1;std::array<double,2> logs{-INFINITY,-INFINITY};
        for(unsigned label=0;label<2;++label) {
            const double prior=label?faults.probability:1-faults.probability;if(!prior)continue;
            Noise noise=label?faults.covariance:point.packets[at].camera;
            noise[0][0]+=state.covariance[a][a];noise[0][1]+=state.covariance[a][b];
            noise[1][0]+=state.covariance[b][a];noise[1][1]+=state.covariance[b][b];
            if(!positiveNoise(noise))return NAN;
            logs[label]=std::log(prior)+LatentTrajectory::gaussianLog(
                Pair{point.packets[at].observed[0]-state.mean[a],point.packets[at].observed[1]-state.mean[b]},noise);
        }
        const unsigned label=unsigned((mask>>at)&1);if(!std::isfinite(logs[label]))return -INFINITY;
        density+=logs[label]-LatentTrajectory::logAdd(logs[0],logs[1]);
        MotionBranch next;if(!conditionMotionPacket(point,state,at,label?faults.covariance:point.packets[at].camera,next))return NAN;
        state=std::move(next);
    }
    return density;
}
struct FaultPathRandom {
    uint64_t state{},draws{},maximum{};
    uint64_t bits() {
        if(draws>=maximum)throw std::runtime_error("declared fault stream draw budget exhausted");
        ++draws;uint64_t z=(state+=0x9e3779b97f4a7c15ULL);
        z=(z^(z>>30))*0xbf58476d1ce4e5b9ULL;z=(z^(z>>27))*0x94d049bb133111ebULL;return z^(z>>31);
    }
    double uniform(){return double(bits()>>11)*0x1.0p-53;}
};
// Same normalized all-observation defensive proposal as the independently
// tested retrospective kernel. Freeze both fitted completions BEFORE drawing.
// Memoize full-mixture density and analytic motion for repeated masks; this
// does not adapt the proposal, merge histories, truncate support or reuse a
// density from a different original-input point.
class AllObservationFaultPaths {
    const CollapsedMotionPoint& point_;const FaultModel& faults_;
    std::map<uint64_t,SampledMotionPath> cache_;
public:
    StructuredFaultProposal proposal;size_t cache_hits{},density_evaluations{};
    AllObservationFaultPaths(const CollapsedMotionPoint& point,const FaultModel& faults):point_(point),faults_(faults),proposal(point,faults){}
    template<class Random>SampledMotionPath sample(Random& random) {
        SampledMotionPath out;if(!proposal.valid){out.reason="invalid_all_observation_fault_proposal";return out;}
        const unsigned prior_component=unsigned(2*proposal.modes.size());
        const unsigned component=std::min(prior_component,unsigned(random.uniform()*(1+prior_component)));uint64_t mask=0;
        if(component==prior_component||faults_.probability==0||faults_.probability==1) {
            for(size_t i=0;i<point_.packets.size();++i)if(random.uniform()<faults_.probability)mask|=uint64_t(1)<<i;
        }else {
            const auto draw=proposal.sweep(point_,faults_,component,random);
            if(!draw.valid){out.reason="all_observation_sweep_failed";return out;}mask=draw.mask;
        }
        const auto known=cache_.find(mask);if(known!=cache_.end()){++cache_hits;return known->second;}
        ++density_evaluations;out.log_proposal_probability=proposal.logDensity(point_,faults_,mask);
        if(!std::isfinite(out.log_proposal_probability)){out.reason="invalid_all_observation_mixture_density";return out;}
        MotionBranch posterior{point_.joint_mean,point_.joint_covariance,0,mask};
        for(size_t at=0;at<point_.packets.size();++at){MotionBranch next;
            if(!conditionMotionPacket(point_,posterior,at,(mask>>at)&1?faults_.covariance:point_.packets[at].camera,next)){
                out.reason="all_observation_motion_condition_failed";return out;}posterior=std::move(next);}
        posterior.log_weight+=proposal.prior.priorLog(mask)-out.log_proposal_probability;
        if(!extractMotionGaussian(point_,posterior,out.component)){out.reason="all_observation_covariance_invalid";return out;}
        out.valid=true;out.reason="all_observation_full_mixture_density_corrected_with_point_local_memoization";
        cache_.emplace(mask,out);return out;
    }
};
// A separately randomized digital shift per original-input point and label.
// Every path's word has the SAME 52-bit midpoint-uniform marginal consumed by
// the existing predictive kernel. Paths within the net are dependent; do not
// report them as independent Monte Carlo repetitions. The XOR preserves the
// complete machine-grid support and requires no likelihood/proposal change.
struct ShiftedFaultNetBits {
    const std::vector<uint32_t>& row;const std::vector<uint64_t>& shifts;size_t at{};
    uint64_t bits() {
        if(at>=shifts.size()||at>=row.size()||row[at]>=(uint64_t(1)<<30)||shifts[at]>=(uint64_t(1)<<52))
            throw std::runtime_error("fault net word/dimension budget exhausted");
        const uint64_t value=(uint64_t(row[at])<<22)^shifts[at];++at;return value<<12;
    }
};
struct FaultWeightAudit {
    long double scale{-INFINITY},sum{},squares{};size_t count{};
    bool add(double log_weight) {
        if(!std::isfinite(log_weight))return false;
        if(log_weight>scale){const long double f=std::isfinite(scale)?std::exp(scale-log_weight):0;sum*=f;squares*=f*f;scale=log_weight;}
        const long double w=std::exp(log_weight-scale);sum+=w;squares+=w*w;++count;return true;
    }
    double ess()const{return squares>0?double(sum*sum/squares):0;}
};
} // namespace test_local::relative_navigation::conditional_likelihood
