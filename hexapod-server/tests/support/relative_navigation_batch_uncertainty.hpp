#pragma once
#include "relative_navigation_local_mixture_batch.hpp"
#include "relative_navigation_shared_coverage.hpp"
#include "relative_navigation_latent_slice.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE ONLY. Curvatures define normalized PROPOSALS, not posterior
// covariance or node evidence. Every component remains in the denominator;
// a defensive original-prior component preserves support for undiscovered
// alternatives. No Laplace weights or optimization damping enter the target.
struct BatchGaussianProposal {
    std::vector<double> mean;
    TrajectorySquare lower{0}; // H = L L', covariance H^-1
    double log_precision_determinant{};
    bool valid{};
    static BatchGaussianProposal make(const std::vector<double>& center,const TrajectorySquare& precision) {
        BatchGaussianProposal out;const size_t n=center.size();
        if(!n||n>512||precision.n!=n||precision.values.size()!=n*n)return out;
        for(double x:center)if(!std::isfinite(x))return out;
        for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)
            if(!std::isfinite(precision[i][j])||std::abs(precision[i][j]-precision[j][i])>64*std::numeric_limits<double>::epsilon()*std::max({1.,std::abs(precision[i][j]),std::abs(precision[j][i])}))return out;
        out.lower=TrajectorySquare(n);
        for(size_t i=0;i<n;++i)for(size_t j=0;j<=i;++j) {
            double v=precision[i][j];for(size_t k=0;k<j;++k)v-=out.lower[i][k]*out.lower[j][k];
            if(i==j){if(!std::isfinite(v)||v<=0)return out;out.lower[i][j]=std::sqrt(v);out.log_precision_determinant+=std::log(v);}
            else out.lower[i][j]=v/out.lower[j][j];
        }
        out.mean=center;out.valid=true;return out;
    }
    double logDensity(const std::vector<double>& z)const {
        if(!valid||z.size()!=mean.size())return NAN;
        double norm=0;
        for(size_t j=0;j<z.size();++j){double v=0;for(size_t i=j;i<z.size();++i)v+=lower[i][j]*(z[i]-mean[i]);norm+=v*v;}
        return .5*(log_precision_determinant-z.size()*std::log(2*std::acos(-1.))-norm);
    }
    std::vector<double> sample(shared_coverage::Random& random)const {
        if(!valid)return {};
        std::vector<double> x(mean.size());for(double& v:x)v=random.normal();
        for(size_t i=x.size();i-->0;){for(size_t j=i+1;j<x.size();++j)x[i]-=lower[j][i]*x[j];x[i]/=lower[i][i];}
        for(size_t i=0;i<x.size();++i)x[i]+=mean[i];
        return x;
    }
};
struct BatchProposalMixture {
    size_t dimension{};
    double prior_probability{.1};
    std::vector<BatchGaussianProposal> components;
    bool valid()const {
        if(!dimension||dimension>512||components.empty()||!std::isfinite(prior_probability)||prior_probability<=0||prior_probability>=1)return false;
        for(const auto& c:components)if(!c.valid||c.mean.size()!=dimension)return false;
        return true;
    }
    double logDensity(const std::vector<double>& z)const {
        if(!valid()||z.size()!=dimension)return NAN;
        double norm=0;for(double v:z){if(!std::isfinite(v))return NAN;norm+=v*v;}
        double logq=std::log(prior_probability)-.5*(dimension*std::log(2*std::acos(-1.))+norm);
        const double coefficient=std::log1p(-prior_probability)-std::log(double(components.size()));
        for(const auto& c:components)logq=LatentTrajectory::logAdd(logq,coefficient+c.logDensity(z));
        return logq;
    }
    std::vector<double> sample(shared_coverage::Random& random)const {
        if(!valid())return {};
        const double u=random.uniform();
        if(u<prior_probability){std::vector<double> z(dimension);for(double& x:z)x=random.normal();return z;}
        const size_t selected=std::min(components.size()-1,size_t((u-prior_probability)/(1-prior_probability)*components.size()));
        return components[selected].sample(random);
    }
};
struct BatchWeightedSample {
    size_t node{};double log_weight{-INFINITY};std::vector<double> state;
    bool outside_domain{};
};
struct BatchPosterior {
    bool computed{};const char* reason{"not_started"};
    std::vector<double> mean,mean_se,node_probability,node_ess;
    TrajectorySquare covariance,covariance_se;
    std::vector<std::vector<std::pair<double,double>>> distributions;
    size_t attempted{},outside_domain{};
    double ess{},maximum_weight{},log_evidence{},log_evidence_se{};
    double cdf(size_t axis,double value,bool inclusive=true)const {
        if(!computed||axis>=distributions.size()||std::isnan(value))return NAN;
        const auto& d=distributions[axis];
        const auto at=inclusive?std::upper_bound(d.begin(),d.end(),value,[](double x,const auto& y){return x<y.first;}):std::lower_bound(d.begin(),d.end(),value,[](const auto& x,double y){return x.first<y;});
        return at==d.begin()?0:std::prev(at)->second;
    }
    double quantile(size_t axis,double probability)const {
        if(!computed||axis>=distributions.size()||!std::isfinite(probability)||probability<=0||probability>=1)return NAN;
        const auto& d=distributions[axis];const auto at=std::lower_bound(d.begin(),d.end(),probability,[](const auto& x,double y){return x.second<y;});
        return at==d.end()?NAN:at->first;
    }
};
inline BatchPosterior finishBatchSamples(std::vector<BatchWeightedSample> samples,size_t nodes,size_t draws,size_t output) {
    BatchPosterior out;
    if(!nodes||draws<2||!output||output>16||samples.size()!=nodes*draws){out.reason="invalid_sample_contract";return out;}
    std::vector<size_t> counts(nodes);double peak=-INFINITY;
    for(const auto& s:samples) {
        if(s.node>=nodes){out.reason="invalid_sample_node";return out;}++counts[s.node];
        if(s.outside_domain){if(s.log_weight!=-INFINITY||!s.state.empty()){out.reason="invalid_domain_zero_sample";return out;}++out.outside_domain;continue;}
        if(!std::isfinite(s.log_weight)||s.state.size()!=output){out.reason="invalid_positive_sample";return out;}
        for(double x:s.state)if(!std::isfinite(x)){out.reason="nonfinite_sample_state";return out;}
        peak=std::max(peak,s.log_weight);
    }
    for(size_t n:counts)if(n!=draws){out.reason="unbalanced_sample_counts";return out;}
    out.attempted=samples.size();if(!std::isfinite(peak)){out.reason="zero_sampled_target_mass";return out;}
    out.mean.resize(output);out.mean_se.resize(output);out.node_probability.resize(nodes);out.node_ess.resize(nodes);
    out.covariance=TrajectorySquare(output);out.covariance_se=TrajectorySquare(output);out.distributions.resize(output);
    std::vector<double> node_sum(nodes),node_square(nodes);double sum=0,square=0;
    for(auto& s:samples) {
        s.log_weight=s.outside_domain?0:std::exp(s.log_weight-peak);const double w=s.log_weight;
        sum+=w;square+=w*w;node_sum[s.node]+=w;node_square[s.node]+=w*w;out.maximum_weight=std::max(out.maximum_weight,w);
        if(w==0)continue;
        for(size_t i=0;i<output;++i)out.mean[i]+=w*s.state[i];
    }
    for(double& x:out.mean)x/=sum;
    for(const auto& s:samples) {
        const double w=s.log_weight;if(w==0)continue;
        for(size_t i=0;i<output;++i) {
            out.distributions[i].push_back({s.state[i],w});
            for(size_t j=0;j<=i;++j)out.covariance[i][j]+=w*(s.state[i]-out.mean[i])*(s.state[j]-out.mean[j])/sum;
        }
    }
    for(size_t i=0;i<output;++i) {
        for(size_t j=0;j<=i;++j)out.covariance[j][i]=out.covariance[i][j];
        auto& d=out.distributions[i];std::sort(d.begin(),d.end());double mass=0;for(auto& v:d){mass+=v.second/sum;v.second=mass;}for(auto& v:d)v.second/=mass;
    }
    // Stratified self-normalized influence errors, including EVERY zero-target
    // draw in its stratum's n. Conditional diagnostics, not missed-mode bounds.
    const auto error=[&](const auto& influence) {
        std::vector<double> a(nodes),b(nodes);
        for(const auto& s:samples){const double x=s.log_weight==0?0:s.log_weight*influence(s);a[s.node]+=x;b[s.node]+=x*x;}
        double v=0;for(size_t i=0;i<nodes;++i)v+=std::max(0.,b[i]-a[i]*a[i]/draws)*double(draws)/(draws-1);
        return std::sqrt(v)/sum;
    };
    out.log_evidence_se=error([](const auto&){return 1.;});
    for(size_t i=0;i<output;++i) {
        out.mean_se[i]=error([&](const auto& s){return s.state[i]-out.mean[i];});
        for(size_t j=0;j<=i;++j)out.covariance_se[j][i]=out.covariance_se[i][j]=error([&](const auto& s){return (s.state[i]-out.mean[i])*(s.state[j]-out.mean[j])-out.covariance[i][j];});
    }
    for(size_t i=0;i<nodes;++i){out.node_probability[i]=node_sum[i]/sum;out.node_ess[i]=node_square[i]?node_sum[i]*node_sum[i]/node_square[i]:0;}
    out.ess=sum*sum/square;out.maximum_weight/=sum;out.log_evidence=peak+std::log(sum/draws);
    if(!detail::covariancePsd(out.covariance,output)){out.reason="invalid_integrated_covariance";return out;}
    out.computed=true;out.reason="importance_integral_not_confidence_qualified";return out;
}
using BatchDecode=std::function<bool(const std::vector<double>&,std::vector<double>&)>;
struct BatchIntegralNode {BatchProblem problem;BatchProposalMixture proposal;BatchDecode decode;double prior_probability{};};
// DIAGNOSTIC SURROGATE ONLY. This deliberately changes the observation model
// to isolate nonlinear geometry from uncertain packet labels. Preserve the
// original domain, priors, IDs and data; NEVER promote a control to aiding.
inline BatchProblem batchControl(const BatchProblem& original,const std::vector<double>& anchor,bool affine,bool fixed_labels) {
    BatchProblem out=original;BatchEvaluation at;
    if(!evaluateBatch(original,anchor,at))return {};
    if(fixed_labels)for(size_t k=0;k<out.factors.size();++k)if(out.factors[k].active)
        out.factors[k].fault_probability=at.packets[k].good_probability>=.5?0:1;
    if(affine) {
        std::vector<std::vector<Pair>> rows(anchor.size(),std::vector<Pair>(out.factors.size()));
        for(size_t j=0;j<anchor.size();++j) {
            const double h=std::cbrt(std::numeric_limits<double>::epsilon())*(1+std::abs(anchor[j]));
            auto lo=anchor,hi=anchor;lo[j]-=h;hi[j]+=h;std::vector<Pair> a,b;
            if(!original.predict(lo,a)||!original.predict(hi,b)||a.size()!=out.factors.size()||b.size()!=a.size())return {};
            for(size_t k=0;k<a.size();++k)for(size_t axis=0;axis<2;++axis)rows[j][k][axis]=(b[k][axis]-a[k][axis])/(2*h);
        }
        out.predict=[original,anchor,offset=at.predicted,rows=std::move(rows)](const auto& z,auto& y) {
            std::vector<Pair> domain;
            if(!original.predict(z,domain))return false;
            for(const auto& pair:domain)for(double x:pair)if(!std::isfinite(x)){y=domain;return true;}
            y=offset;
            for(size_t j=0;j<z.size();++j)for(size_t k=0;k<y.size();++k)for(size_t axis=0;axis<2;++axis)y[k][axis]+=rows[j][k][axis]*(z[j]-anchor[j]);
            return true;
        };
    }
    return out;
}
struct BatchAnnealingAudit {uint64_t target_evaluations{},transitions{};};
inline BatchPosterior integrateBatch(const std::vector<BatchIntegralNode>& nodes,size_t draws,size_t output,uint64_t seed,unsigned temperatures=0,BatchAnnealingAudit* audit=nullptr) {
    BatchPosterior out;double mass=0;
    if(nodes.empty()||draws<2||!output||output>16){out.reason="invalid_integration_contract";return out;}
    for(const auto& n:nodes) {
        if(!n.problem.valid()||!n.proposal.valid()||n.problem.dimension!=n.proposal.dimension||!n.decode||!std::isfinite(n.prior_probability)||n.prior_probability<=0){out.reason="invalid_node_contract";return out;}
        mass+=n.prior_probability;
    }
    if(std::abs(mass-1)>64*std::numeric_limits<double>::epsilon()*nodes.size()){out.reason="unnormalized_node_prior";return out;}
    std::vector<BatchWeightedSample> samples;samples.reserve(nodes.size()*draws);
    for(size_t node=0;node<nodes.size();++node) {
        const auto& n=nodes[node];shared_coverage::Random random{seed+0x9e3779b97f4a7c15ULL*(node+1)};
        for(size_t i=0;i<draws;++i) {
            auto z=n.proposal.sample(random);const double q=n.proposal.logDensity(z);
            if(!std::isfinite(q)){out.reason="invalid_proposal_sample_or_density";return out;}
            BatchEvaluation target;BatchTargetStatus status;
            if(!evaluateBatch(n.problem,z,target,&status)) {
                if(status!=BatchTargetStatus::OutsideDomain){out.reason="invalid_target_arithmetic_or_contract";return out;}
                // The target is explicitly p(z)L(y|z)1_D. This draw remains
                // in n with zero weight; no redraw, renormalized proposal or
                // truncation Jacobian. Unmodelled outside-D physics is open.
                samples.push_back({node,-INFINITY,{},true});continue;
            }
            double importance=-target.cost-q;
            if(temperatures) {
                bool invalid=false;uint64_t evaluations=0,target_calls=0;
                const auto density=[&](const auto& x)->double {
                    ++target_calls;
                    BatchEvaluation value;BatchTargetStatus s;
                    if(evaluateBatch(n.problem,x,value,&s))return -value.cost;
                    if(s!=BatchTargetStatus::OutsideDomain)invalid=true;
                    return -INFINITY;
                };
                const auto base=[&](const auto& x){return n.proposal.logDensity(x);};
                const auto move=[&](auto& current,const auto& tempered,unsigned stage) {
                    // Every Gaussian-reference kernel separately preserves the
                    // SAME tempered target. References alternate independently
                    // of current state; their mixture is not a hard mode label.
                    const size_t reference=(stage-1)%(n.proposal.components.size()+1);
                    const bool prior=reference==n.proposal.components.size();
                    const auto center=prior?std::vector<double>(n.problem.dimension):n.proposal.components[reference].mean;
                    const auto reference_density=[&](const auto& x) {
                        if(!prior)return n.proposal.components[reference].logDensity(x);
                        double norm=0;for(double v:x)norm+=v*v;
                        return -.5*(x.size()*std::log(2*std::acos(-1.))+norm);
                    };
                    const auto draw_reference=[&]() {
                        if(!prior)return n.proposal.components[reference].sample(random);
                        std::vector<double> x(n.problem.dimension);for(double& v:x)v=random.normal();return x;
                    };
                    const bool ok=ellipticalTransition(current,center,tempered,draw_reference,reference_density,random,evaluations);
                    if(audit)++audit->transitions;
                    return ok&&!invalid;
                };
                if(!annealedPath(z,importance,temperatures,density,base,move)||invalid){out.reason="annealed_transition_or_target_failed";return out;}
                if(audit)audit->target_evaluations+=target_calls+2; // initial and endpoint
                if(!evaluateBatch(n.problem,z,target,&status)){out.reason="invalid_annealed_endpoint";return out;}
            }
            std::vector<double> state;if(!n.decode(z,state)||state.size()!=output){out.reason="invalid_state_decode";return out;}
            const double w=std::log(n.prior_probability)+importance;
            if(!std::isfinite(w)){out.reason="nonfinite_target_weight";return out;}
            samples.push_back({node,w,std::move(state),false});
        }
    }
    return finishBatchSamples(std::move(samples),nodes.size(),draws,output);
}
} // namespace test_local::relative_navigation::conditional_likelihood
