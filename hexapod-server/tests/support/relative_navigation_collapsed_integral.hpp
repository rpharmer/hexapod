#pragma once
#include "relative_navigation_collapsed_motion.hpp"
#include "relative_navigation_retrospective_faults.hpp"
#include <map>
#include <optional>

namespace test_local::relative_navigation::conditional_likelihood {
// A MARGINAL of the fixed full-path Gaussian proposal. It is not a new prior
// and its normalizer is never used as nonlinear evidence.
struct CollapsedInputProposal {
    bool valid{};std::vector<double> mean;TrajectorySquare lower;double logdet{};
    double gaussianLog(const std::vector<double>& x)const{auto d=x;double quadratic=0;for(size_t i=0;i<x.size();++i){d[i]-=mean[i];for(size_t j=0;j<i;++j)d[i]-=lower[i][j]*d[j];d[i]/=lower[i][i];quadratic+=d[i]*d[i];}return -.5*(x.size()*std::log(2*shared_coverage::pi)+logdet+quadratic);}
    double quadratic(const std::vector<double>& x)const{auto d=x;double q=0;for(size_t i=0;i<x.size();++i){d[i]-=mean[i];for(size_t j=0;j<i;++j)d[i]-=lower[i][j]*d[j];d[i]/=lower[i][i];q+=d[i]*d[i];}return q;}
    template<class Random>std::vector<double> sample(Random& random,bool prior)const{std::vector<double> z(mean.size()),x(mean.size());for(double& a:z)a=random.normal();if(prior)return z;for(size_t i=0;i<x.size();++i){x[i]=mean[i];for(size_t j=0;j<=i;++j)x[i]+=lower[i][j]*z[j];}return x;}
};
inline CollapsedInputProposal fitCollapsedInputProposal(const CollapsedMotionModel& model,bool fitted,const uint64_t* fixed_mask=nullptr){
    CollapsedInputProposal result;const auto& basis=model.split().inputs;const size_t r=basis.size(),n=model.model().dimension();result.mean.resize(r);result.lower=TrajectorySquare(r);
    if(!fitted){for(size_t i=0;i<r;++i)result.lower[i][i]=1;result.valid=true;return result;}
    const auto full=fitLatentProposal(model.model(),12,true,fixed_mask);if(!full.valid)return result;
    std::vector<std::vector<std::pair<size_t,double>>> sparse(r);for(size_t i=0;i<r;++i)for(size_t j=0;j<n;++j)if(basis[i][j]!=0){sparse[i].push_back({j,basis[i][j]});result.mean[i]+=basis[i][j]*(full.mean[j]+full.shift[j]);}
    for(size_t i=0;i<r;++i)for(size_t j=0;j<=i;++j){double value=0;for(const auto& a:sparse[i])for(const auto& b:sparse[j])value+=a.second*b.second*full.covariance[a.first][b.first];for(size_t k=0;k<j;++k)value-=result.lower[i][k]*result.lower[j][k];
        if(i==j){if(!std::isfinite(value)||value<=0)return result;result.lower[i][j]=std::sqrt(value);result.logdet+=std::log(value);}else result.lower[i][j]=value/result.lower[j][j];}
    result.valid=true;return result;
}
struct CollapsedPosterior {
    bool computed{},confidence_qualified{},control_qualified{},deadline_qualified{};std::string reason{"not_integrated"};
    std::array<double,15> mean{};std::array<std::array<double,15>,15> covariance{};
    struct Weighted {CollapsedGaussian component;double weight{};std::array<double,6> deviation{};};std::vector<Weighted> components;
    std::array<std::vector<std::pair<double,double>>,15> distributions;mutable std::array<std::map<double,double>,6> quantile_cache;
    std::array<double,6> within_motion_variance{};std::vector<double> node_probability,node_ess;double ess{},maximum_weight{},log_evidence{},log_evidence_se{};size_t attempted{},input_dimension{},motion_dimension{};
    RetrospectiveFaultAudit retrospective_audit;
    std::array<double,15> mean_se_diagnostic{};std::array<std::array<double,15>,15> covariance_se_diagnostic{};
    size_t proposal_pilot_paths_not_posterior_draws{};std::vector<size_t> proposal_completion_counts;
    std::vector<size_t> input_proposal_gaussian_counts;
    double cdf(size_t axis,double value,bool inclusive=true)const{
        if(!computed||axis>=15||std::isnan(value))return NAN;
        if(value==-INFINITY)return 0;
        if(value==INFINITY)return 1;
        if(axis>=6){const auto& d=distributions[axis];const auto at=inclusive?std::upper_bound(d.begin(),d.end(),value,[](double x,const auto& y){return x<y.first;}):std::lower_bound(d.begin(),d.end(),value,[](const auto& x,double y){return x.first<y;});return at==d.begin()?0:std::prev(at)->second;}
        double mass=0;for(const auto& c:components){const double m=c.component.mean[axis],sd=c.deviation[axis];mass+=c.weight*(sd>0?.5*std::erfc((m-value)/(std::sqrt(2.)*sd)):double(inclusive?value>=m:value>m));}return mass;
    }
    double quantile(size_t axis,double probability)const{
        if(!computed||axis>=15||!std::isfinite(probability)||probability<=0||probability>=1)return NAN;
        if(axis>=6){const auto& d=distributions[axis];const auto at=std::lower_bound(d.begin(),d.end(),probability,[](const auto& x,double p){return x.second<p;});return at==d.end()?NAN:at->first;}
        auto& cache=quantile_cache[axis];if(const auto at=cache.find(probability);at!=cache.end())return at->second;
        double lo=INFINITY,hi=-INFINITY;bool continuous=false;for(const auto& c:components){lo=std::min(lo,c.component.mean[axis]-8*c.deviation[axis]);hi=std::max(hi,c.component.mean[axis]+8*c.deviation[axis]);continuous=continuous||c.deviation[axis]>0;}
        if(!continuous){const auto& d=distributions[axis];const auto at=std::lower_bound(d.begin(),d.end(),probability,[](const auto& x,double p){return x.second<p;});return at==d.end()?NAN:at->first;}
        double span=hi-lo;for(unsigned expand=0;expand<32&&(cdf(axis,lo)>=probability||cdf(axis,hi)<probability);++expand){lo-=span;hi+=span;span*=2;}
        if(cdf(axis,lo)>=probability||cdf(axis,hi)<probability)return NAN;
        for(unsigned i=0;i<80&&hi-lo>1e-12*(1+std::max(std::abs(lo),std::abs(hi)));++i){const double mid=.5*(lo+hi);if(cdf(axis,mid)<probability)lo=mid;else hi=mid;}cache[probability]=hi;return hi;
    }
};
// Self-normalized importance delta-method errors, conditional on preparation.
// Center influence values WITHIN each independently stratified prior node.
// These diagnostics do not certify missed modes, physical covariance or bounds.
inline bool collapsedMomentErrors(CollapsedPosterior& out,size_t nodes,unsigned draws){
    if(!nodes||draws<2||out.components.size()!=nodes*draws)return false;
    out.mean_se_diagnostic={};out.covariance_se_diagnostic={};
    using Vector=std::array<double,15>;using Matrix=std::array<Vector,15>;
    std::vector<Vector> mean_influence(nodes);std::vector<Matrix> covariance_influence(nodes);std::vector<unsigned> count(nodes);
    const auto influence=[&](const auto& c,size_t i,size_t j){return c.weight*((i<6&&j<6?c.component.covariance[i][j]:0)+(c.component.mean[i]-out.mean[i])*(c.component.mean[j]-out.mean[j])-out.covariance[i][j]);};
    for(const auto& c:out.components){if(c.component.node>=nodes)return false;++count[c.component.node];for(size_t i=0;i<15;++i){mean_influence[c.component.node][i]+=c.weight*(c.component.mean[i]-out.mean[i])/draws;for(size_t j=0;j<15;++j)covariance_influence[c.component.node][i][j]+=influence(c,i,j)/draws;}}
    for(unsigned n:count)if(n!=draws)return false;
    const double correction=double(draws)/(draws-1);
    for(const auto& c:out.components)for(size_t i=0;i<15;++i){out.mean_se_diagnostic[i]+=correction*std::pow(c.weight*(c.component.mean[i]-out.mean[i])-mean_influence[c.component.node][i],2);for(size_t j=0;j<15;++j)out.covariance_se_diagnostic[i][j]+=correction*std::pow(influence(c,i,j)-covariance_influence[c.component.node][i][j],2);}
    for(size_t i=0;i<15;++i){out.mean_se_diagnostic[i]=std::sqrt(out.mean_se_diagnostic[i]);if(!std::isfinite(out.mean_se_diagnostic[i]))return false;for(size_t j=0;j<15;++j){out.covariance_se_diagnostic[i][j]=std::sqrt(out.covariance_se_diagnostic[i][j]);if(!std::isfinite(out.covariance_se_diagnostic[i][j]))return false;}}return true;
}
struct CollapsedFaultBank {bool valid{};size_t pilot_paths{};std::vector<uint64_t> modes,sequences;};
inline CollapsedFaultBank prepareCollapsedFaultBank(const CollapsedMotionModel& model,const CollapsedInputProposal& input,uint64_t seed){
    CollapsedFaultBank result;if(!model.valid()||!input.valid)return result;
    // Freeze on BOTH predeclared anchor paths before integration RNG draws.
    // Nothing learned here changes the original prior or the input proposal.
    for(unsigned anchor=0;anchor<2;++anchor){const auto point=model.point(anchor?input.mean:std::vector<double>(model.inputDimension()));if(!point.valid)return result;
        if(anchor==0)for(const auto& packet:point.packets)result.sequences.push_back(packet.sequence);
        if(point.packets.size()!=result.sequences.size())return result;
        for(size_t i=0;i<result.sequences.size();++i)if(point.packets[i].sequence!=result.sequences[i])return result;
        const StructuredFaultProposal proposal(point,model.model().faultModel(),true,seed+0x8dca617bULL*anchor);if(!proposal.valid)return result;result.pilot_paths+=proposal.pilot_paths;
        for(uint64_t mode:proposal.modes)if(std::find(result.modes.begin(),result.modes.end(),mode)==result.modes.end())result.modes.push_back(mode);}
    result.valid=!result.modes.empty();return result;
}
inline CollapsedPosterior integrateCollapsedMotion(const std::vector<LatentTrajectory>& models,const std::vector<double>& prior_weights,unsigned draws,uint64_t seed,bool fitted_proposal=true,bool retrospective=false,unsigned temperatures=16,bool learned=false,uint64_t preparation_seed=744139,bool conditional_inputs=false){
    CollapsedPosterior out;if(!draws||!normalizedLatentWeights(prior_weights,models.size())||(retrospective&&learned)||(conditional_inputs&&(!learned||!fitted_proposal))){out.reason="invalid_collapsed_integration_contract";return out;}
    std::vector<CollapsedGaussian> samples;double peak=-INFINITY;
    for(size_t node=0;node<models.size();++node){const CollapsedMotionModel model(models[node]);if(!model.valid()){out.reason="invalid_conditional_motion_model";return out;}
        out.input_dimension=model.inputDimension();out.motion_dimension=model.motionDimension();const auto proposal=fitCollapsedInputProposal(model,fitted_proposal);if(!proposal.valid){out.reason="conditional_input_proposal_fit_failed";return out;}
        CollapsedFaultBank bank;if(learned){bank=prepareCollapsedFaultBank(model,proposal,preparation_seed+0x9e3779b97f4a7c15ULL*node);if(!bank.valid){out.reason="conditional_fault_bank_preparation_failed";return out;}out.proposal_pilot_paths_not_posterior_draws+=bank.pilot_paths;out.proposal_completion_counts.push_back(bank.modes.size());}
        std::vector<CollapsedInputProposal> input_components{proposal};
        if(conditional_inputs)for(uint64_t mask:bank.modes){auto input=fitCollapsedInputProposal(model,true,&mask);if(!input.valid){out.reason="fault_conditional_input_proposal_failed";return out;}input_components.push_back(std::move(input));}
        out.input_proposal_gaussian_counts.push_back(1+input_components.size());
        shared_coverage::Random random{seed+0x9e3779b97f4a7c15ULL*node};double node_peak=-INFINITY,node_sum=0,node_sum2=0;
        for(unsigned draw=0;draw<draws;++draw){const size_t count=input_components.size()+1,component=std::min(2*count-1,size_t(random.uniform()*(2*count))),at=component%count;const bool prior=at==0;const auto& selected=input_components[prior?0:at-1];auto raw=selected.sample(random,prior);
            if(component>=count){const double scale=1/std::sqrt(-std::log(std::ldexp(double(random.bits()>>12)+.5,-52)));for(size_t j=0;j<raw.size();++j){const double center=prior?0:selected.mean[j];raw[j]=center+scale*(raw[j]-center);}}
            const auto point=model.point(raw);if(!point.valid){out.reason=point.reason;return out;}std::optional<StructuredFaultProposal> conditional;if(learned){conditional.emplace(point,model.model().faultModel(),bank.modes,&bank.sequences);if(!conditional->valid){out.reason="input_specific_fault_proposal_failed";return out;}}
            auto path=learned?conditional->sample(point,model.model().faultModel(),random):retrospective?annealMotionFaultPath(point,model.model().faultModel(),random,temperatures,out.retrospective_audit):sampleMotionFaultPath(point,model.model().faultModel(),random);if(!path.valid){out.reason=path.reason;return out;}
            double norm=0;for(double x:raw)norm+=x*x;const double prior_log=-.5*(raw.size()*std::log(2*shared_coverage::pi)+norm);
            double mixture=LatentTrajectory::logAdd(LatentTrajectory::logAdd(prior_log,proposal.gaussianLog(raw)),LatentTrajectory::logAdd(LatentProposal::studentLog(raw.size(),norm,0),LatentProposal::studentLog(raw.size(),proposal.quadratic(raw),proposal.logdet)))-std::log(4.);
            if(conditional_inputs){mixture=LatentTrajectory::logAdd(prior_log,LatentProposal::studentLog(raw.size(),norm,0));for(const auto& input:input_components)mixture=LatentTrajectory::logAdd(mixture,LatentTrajectory::logAdd(input.gaussianLog(raw),LatentProposal::studentLog(raw.size(),input.quadratic(raw),input.logdet)));mixture-=std::log(2*count);}
            path.component.log_weight+=point.log_input_density_correction+prior_log-mixture;const double weight=path.component.log_weight;
            if(weight>node_peak){const double scale=std::exp(node_peak-weight);node_sum*=scale;node_sum2*=scale*scale;node_peak=weight;}const double w=std::exp(weight-node_peak);node_sum+=w;node_sum2+=w*w;
            path.component.log_weight+=std::log(prior_weights[node]);path.component.node=node;path.component.group=node*draws+draw;peak=std::max(peak,path.component.log_weight);samples.push_back(std::move(path.component));++out.attempted;
        }out.node_ess.push_back(node_sum*node_sum/node_sum2);
    }
    double sum=0,sum2=0;std::vector<double> node_sums(models.size());out.node_probability.resize(models.size());
    for(auto& sample:samples){CollapsedPosterior::Weighted item;item.weight=std::exp(sample.log_weight-peak);if(!std::isfinite(item.weight)){out.reason="invalid_conditional_importance_weight";return out;}sum+=item.weight;sum2+=item.weight*item.weight;node_sums[sample.node]+=item.weight;out.maximum_weight=std::max(out.maximum_weight,item.weight);item.component=std::move(sample);out.components.push_back(std::move(item));}
    if(!std::isfinite(sum)||sum<=0){out.reason="invalid_conditional_importance_mass";return out;}
    for(auto& c:out.components){c.weight/=sum;for(size_t i=0;i<15;++i)out.mean[i]+=c.weight*c.component.mean[i];for(size_t i=0;i<6;++i){c.deviation[i]=std::sqrt(c.component.covariance[i][i]);out.within_motion_variance[i]+=c.weight*c.component.covariance[i][i];}}
    for(const auto& c:out.components){for(size_t i=0;i<15;++i){out.distributions[i].push_back({c.component.mean[i],c.weight});for(size_t j=i;j<15;++j)out.covariance[i][j]+=c.weight*((i<6&&j<6?c.component.covariance[i][j]:0)+(c.component.mean[i]-out.mean[i])*(c.component.mean[j]-out.mean[j]));}}
    for(size_t i=0;i<15;++i){for(size_t j=i;j<15;++j)out.covariance[j][i]=out.covariance[i][j];auto& d=out.distributions[i];std::sort(d.begin(),d.end());double mass=0;for(auto& x:d){mass+=x.second;x.second=mass;}for(auto& x:d)x.second/=mass;}
    double variance=0;for(const auto& c:out.components)variance+=std::pow(c.weight-node_sums[c.component.node]/(sum*draws),2);out.log_evidence_se=draws>1?std::sqrt(variance*draws/(draws-1)):NAN;
    for(size_t i=0;i<models.size();++i)out.node_probability[i]=node_sums[i]/sum;
    out.ess=sum*sum/sum2;out.maximum_weight/=sum;out.log_evidence=peak+std::log(sum/draws);
    if(draws>=2&&!collapsedMomentErrors(out,models.size(),draws)){out.reason="invalid_collapsed_moment_error_diagnostics";return out;}
    if(!detail::covariancePsd(out.covariance,15)){out.reason="invalid_collapsed_total_covariance";return out;}out.computed=true;out.reason="original_density_conditional_motion_analytic_fault_path_importance_not_qualified";return out;
}
}
