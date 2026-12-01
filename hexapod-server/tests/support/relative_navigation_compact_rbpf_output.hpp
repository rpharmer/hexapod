#pragma once
#include "relative_navigation_bounded_nonlinear_rbpf.hpp"
#include "relative_navigation_node_pool.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// TEST ONLY. Conditional on one nonlinear particle, ONLY the six motion/bias
// coordinates have a Gaussian covariance. Sampled nuisance/gain uncertainty
// remains in the mixture, not erased or replaced by zero aggregate variance.
struct CompactRbpfPart {
    double weight{};std::array<double,15> mean{};
    std::array<std::array<double,6>,6> covariance{};
    double variance(size_t coordinate)const{return coordinate<6?covariance[coordinate][coordinate]:0.;}
};
struct CompactRbpfPosterior {
    bool computed{},confidence_qualified{},control_qualified{},approximate_uncertified{true};
    std::string reason;std::array<double,15> mean{};
    std::array<std::array<double,15>,15> covariance{};
    size_t conditional_components{};std::vector<CompactRbpfPart> parts;
    double cdf(size_t coordinate,double value,bool inclusive=true)const{
        if(!computed||parts.empty()||coordinate>=15||std::isnan(value))return NAN;
        double result=0,mass=0;
        for(const auto& part:parts){const double variance=part.variance(coordinate);
            const double f=variance>0?.5*std::erfc((part.mean[coordinate]-value)/std::sqrt(2*variance)):
                (value>part.mean[coordinate]||(inclusive&&value==part.mean[coordinate])?1.:0.);
            result+=part.weight*f;mass+=part.weight;}
        return mass>0?result/mass:NAN;
    }
    double quantile(size_t coordinate,double probability)const{
        if(!computed||parts.empty()||coordinate>=15||!std::isfinite(probability)||probability<=0||probability>=1)return NAN;
        double lo=INFINITY,hi=-INFINITY;
        for(const auto& part:parts){const double radius=12*std::sqrt(part.variance(coordinate));
            lo=std::min(lo,part.mean[coordinate]-radius);hi=std::max(hi,part.mean[coordinate]+radius);}
        if(cdf(coordinate,lo)>=probability&&cdf(coordinate,lo,false)<=probability)return lo;
        if(cdf(coordinate,lo)>probability||cdf(coordinate,hi)<probability)return NAN;
        for(unsigned i=0;i<64;++i){const double mid=lo+.5*(hi-lo);if(cdf(coordinate,mid)<probability)lo=mid;else hi=mid;}
        return hi;
    }
};
inline bool summarizeBoundedNonlinearNodes(const std::vector<BoundedNonlinearNode>& nodes,CompactRbpfPosterior& result,bool parallel_output=false,RbpfNodePool* pool=nullptr){
    // Twelve is the worker-pool population cap. Forty-eight is only the
    // declared eight-replica evidence diagnostic, which does not use that pool.
    if(nodes.empty()||nodes.size()>48)return false;
    CompactRbpfPosterior posterior;double normalizer=-INFINITY;std::vector<size_t> offsets{0};
    for(const auto& node:nodes){normalizer=LatentTrajectory::logAdd(normalizer,node.logPrior()+node.logEvidence());size_t count=0;
        if(node.particles().size()>256)return false;
        for(const auto& particle:node.particles())if(std::isfinite(particle.log_weight)){
            if(particle.fault_bank.size()>4)return false;
            count+=particle.fault_bank.empty()?1:particle.fault_bank.size();}
        offsets.push_back(offsets.back()+count);}
    if(!std::isfinite(normalizer)||!offsets.back()||offsets.back()>49152)return false;
    posterior.parts.resize(offsets.back());
    const auto fill=[&](size_t index){const auto& node=nodes[index];size_t at=offsets[index];
        for(const auto& particle:node.particles()){if(!std::isfinite(particle.log_weight))continue;
            const auto append=[&](const ConditionalMotionSeparator& state,double branch_weight){
                if(at>=offsets[index+1])return false;
                auto& part=posterior.parts[at++];if(!conditionalMotionOutput(state,node.node(),part))return false;
                part.weight=std::exp(node.logPrior()+node.logEvidence()+particle.log_weight+branch_weight-normalizer);return true;};
            if(particle.fault_bank.empty()){if(!append(particle.state(),0))return false;}
            else for(const auto& branch:particle.fault_bank)if(!append(branch.motion,branch.log_weight))return false;}
        return at==offsets[index+1];};
    if(parallel_output&&pool){if(!pool->run(nodes.size(),fill))return false;}
    else if(parallel_output){const size_t workers=std::min(size_t(6),nodes.size());std::vector<std::future<bool>> jobs;
        for(size_t worker=0;worker<workers;++worker)jobs.push_back(std::async(std::launch::async,[&,worker]{
            for(size_t index=worker;index<nodes.size();index+=workers)if(!fill(index))return false;
            return true;}));
        bool valid=true;for(auto& job:jobs)valid=job.get()&&valid;
        if(!valid)return false;
    }else for(size_t index=0;index<nodes.size();++index)if(!fill(index))return false;
    // Identical component order and expression/reduction order to the full
    // 15x15 oracle. Only storage of known conditional zeros has been removed.
    for(const auto& part:posterior.parts)for(size_t i=0;i<15;++i)posterior.mean[i]+=part.weight*part.mean[i];
    for(const auto& part:posterior.parts)for(size_t i=0;i<15;++i)for(size_t j=0;j<=i;++j){
        const double within=i<6&&j<6?part.covariance[i][j]:0.;
        posterior.covariance[i][j]+=part.weight*(within+(part.mean[i]-posterior.mean[i])*(part.mean[j]-posterior.mean[j]));}
    for(size_t i=0;i<15;++i)for(size_t j=0;j<i;++j)posterior.covariance[j][i]=posterior.covariance[i][j];
    for(double value:posterior.mean)if(!std::isfinite(value))return false;
    if(!detail::covariancePsd(posterior.covariance,15))return false;
    posterior.computed=true;posterior.conditional_components=posterior.parts.size();
    posterior.reason="sampled_nonlinear_inputs_exact_conditional_motion_compact_storage";
    result=std::move(posterior);return true;
}
} // namespace test_local::relative_navigation::conditional_likelihood
