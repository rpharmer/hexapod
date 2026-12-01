#pragma once
#include "relative_navigation_latent_trajectory.hpp"
#include "relative_navigation_shared_coverage.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
inline bool normalizedLatentWeights(const std::vector<double>& weights,size_t nodes){
    if(!nodes||weights.size()!=nodes)return false;
    double mass=0;for(double x:weights){if(!std::isfinite(x)||x<=0)return false;mass+=x;}return std::abs(mass-1)<=1e-12;
}
// A normalized affine-Gaussian PROPOSAL over the original latent prior. Its
// noise choices/linearization may use y; they NEVER become target evidence.
// q(z)/p0(z)=product(linear Gaussian factors)/Z_linear exactly, including when
// those fixed factors were fitted using the observations.
struct LatentProposal {
    struct Factor {std::array<std::vector<double>,2> h;Pair offset{},observed{};Noise noise{};std::vector<Pair> gain;};
    std::vector<Factor> factors;std::vector<double> mean;TrajectorySquare covariance{};double log_normalizer{};bool valid{};std::vector<double> shift;double log_covariance_determinant{};
    double precisionNorm(const std::vector<double>& z)const{auto d=z;double result=0;for(size_t j=0;j<d.size();++j){d[j]-=mean[j]+(shift.empty()?0:shift[j]);result+=d[j]*d[j];}
        for(const auto& f:factors){Pair h{};for(size_t a=0;a<2;++a)for(size_t j=0;j<d.size();++j)h[a]+=f.h[a][j]*d[j];result+=posteriorQuadratic(h,f.noise);}return result;}
    static double studentLog(size_t dimension,double quadratic,double logdet){const double n=double(dimension);return std::lgamma((n+2)/2)-.5*logdet-.5*n*std::log(2*std::acos(-1.))-.5*(n+2)*std::log1p(quadratic/2);}
    double logRatio(const std::vector<double>& z)const{double result=-log_normalizer;auto unshifted=z;if(!shift.empty())for(size_t j=0;j<z.size();++j){unshifted[j]-=shift[j];result+=z[j]*shift[j]-.5*shift[j]*shift[j];}
        for(const auto& f:factors){Pair e=f.observed;for(size_t a=0;a<2;++a){e[a]-=f.offset[a];for(size_t j=0;j<z.size();++j)e[a]-=f.h[a][j]*unshifted[j];}result+=LatentTrajectory::gaussianLog(e,f.noise);}return result;}
    template<class Random>std::vector<double> sample(Random& random,bool prior)const{
        std::vector<double> z(mean.size());for(double& x:z)x=random.normal();if(prior)return z;
        // Sequential Matheron conditioning: no dense posterior square root
        // per draw, and no approximate covariance used as target density.
        for(const auto& f:factors){const double a=std::sqrt(f.noise[0][0]),b=f.noise[1][0]/a,c=std::sqrt(f.noise[1][1]-b*b),u=random.normal(),v=random.normal();
            Pair e{f.observed[0]-f.offset[0]-a*u,f.observed[1]-f.offset[1]-b*u-c*v};
            for(size_t axis=0;axis<2;++axis)for(size_t j=0;j<z.size();++j)e[axis]-=f.h[axis][j]*z[j];
            for(size_t j=0;j<z.size();++j)z[j]+=f.gain[j][0]*e[0]+f.gain[j][1]*e[1];}
        if(!shift.empty())for(size_t j=0;j<z.size();++j)z[j]+=shift[j];
        return z;
    }
};
inline LatentProposal fitLatentProposal(const LatentTrajectory& model,unsigned passes=12,bool domain_transport=true,const uint64_t* fixed_fault_mask=nullptr){
    LatentProposal result;const size_t n=model.dimension();std::vector<double> center(n);
    size_t raw_count=0;for(const auto& record:model.records())if(record.evidence==Evidence::RawRetained)++raw_count;
    if(fixed_fault_mask&&(raw_count>64||(raw_count<64&&(*fixed_fault_mask>>raw_count))))return {};
    const std::vector<double> origin(n);
    const auto evaluate=[&](const auto& raw,LatentTrajectory::Evaluation& value,double* energy=nullptr){auto z=raw;double logdet=0;if(domain_transport&&!model.transport(origin,raw,z,logdet))return false;
        if(!model.evaluate(z,value,!fixed_fault_mask))return false;
        if(energy){double likelihood=value.log_likelihood;if(fixed_fault_mask){likelihood=0;size_t at=0;for(size_t i=0;i<model.records().size();++i)if(model.records()[i].evidence==Evidence::RawRetained){const auto& record=model.records()[i];const Pair error{record.packet.mean_rate[0]-value.predicted[i][0],record.packet.mean_rate[1]-value.predicted[i][1]};likelihood+=LatentTrajectory::gaussianLog(error,(*fixed_fault_mask>>at)&1?model.faultModel().covariance:record.packet.camera_noise);++at;}}
            *energy=-likelihood-logdet;for(double x:z)*energy+=.5*x*x;}return true;};
    for(unsigned pass=0;pass<passes;++pass){LatentTrajectory::Evaluation at;double before=0;if(!evaluate(center,at,&before))return {};
        std::vector<LatentProposal::Factor> factors;for(size_t i=0;i<model.records().size();++i)if(model.records()[i].evidence==Evidence::RawRetained){LatentProposal::Factor f;
            f.h={std::vector<double>(n),std::vector<double>(n)};f.offset=at.predicted[i];f.observed=model.records()[i].packet.mean_rate;f.noise=model.records()[i].packet.camera_noise;factors.push_back(std::move(f));}
        if(fixed_fault_mask)for(size_t i=0;i<factors.size();++i)if((*fixed_fault_mask>>i)&1)factors[i].noise=model.faultModel().covariance;
        for(size_t j=0;j<n;++j){auto lo=center,hi=center;lo[j]-=1e-5;hi[j]+=1e-5;LatentTrajectory::Evaluation a,b;if(!evaluate(lo,a)||!evaluate(hi,b))return {};
            size_t f=0;for(size_t i=0;i<model.records().size();++i)if(model.records()[i].evidence==Evidence::RawRetained){for(size_t axis=0;axis<2;++axis)factors[f].h[axis][j]=(b.predicted[i][axis]-a.predicted[i][axis])/2e-5;++f;}}
        if(pass&&!fixed_fault_mask){size_t f=0;for(size_t i=0;i<model.records().size();++i)if(model.records()[i].evidence==Evidence::RawRetained){auto& factor=factors[f++];const auto& record=model.records()[i];const auto& camera=record.packet.camera_noise;const auto& fault=model.faultModel().covariance;const double probability=model.faultModel().probability;
                const Pair error{record.packet.mean_rate[0]-at.predicted[i][0],record.packet.mean_rate[1]-at.predicted[i][1]};const double in=probability<1?std::log1p(-probability)+LatentTrajectory::gaussianLog(error,camera):-INFINITY,out=probability>0?std::log(probability)+LatentTrajectory::gaussianLog(error,fault):-INFINITY;
                const double responsibility=std::exp(in-LatentTrajectory::logAdd(in,out));const auto inverse=[](const Noise& r){const double d=r[0][0]*r[1][1]-r[0][1]*r[1][0];return Noise{{{r[1][1]/d,-r[0][1]/d},{-r[1][0]/d,r[0][0]/d}}};};
                const auto a=inverse(camera),b=inverse(fault);Noise precision{};for(size_t j=0;j<2;++j)for(size_t k=0;k<2;++k)precision[j][k]=responsibility*a[j][k]+(1-responsibility)*b[j][k];factor.noise=inverse(precision);
            }}
        for(auto& f:factors)for(size_t a=0;a<2;++a)for(size_t j=0;j<n;++j)f.offset[a]-=f.h[a][j]*center[j];
        std::vector<double> mean(n);TrajectorySquare covariance(n);for(size_t i=0;i<n;++i)covariance[i][i]=1;double normalizer=0,logdet=0;
        for(auto& f:factors){std::vector<Pair> ph(n);for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)for(size_t a=0;a<2;++a)ph[i][a]+=covariance[i][j]*f.h[a][j];
            Pair residual=f.observed;for(size_t a=0;a<2;++a){residual[a]-=f.offset[a];for(size_t j=0;j<n;++j)residual[a]-=f.h[a][j]*mean[j];}
            Noise inlier=f.noise,outlier=model.faultModel().covariance;
            for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<n;++i){inlier[a][b]+=f.h[a][i]*ph[i][b];outlier[a][b]+=f.h[a][i]*ph[i][b];}
            const double p=model.faultModel().probability;
            const double a=p<1?std::log1p(-p)+LatentTrajectory::gaussianLog(residual,inlier):-INFINITY,b=p>0?std::log(p)+LatentTrajectory::gaussianLog(residual,outlier):-INFINITY;
            if(!pass&&!fixed_fault_mask&&b>a)f.noise=model.faultModel().covariance; // Proposal initialization only; target always sums BOTH regimes.
            Noise innovation=f.noise;for(size_t a0=0;a0<2;++a0)for(size_t b0=0;b0<2;++b0)for(size_t i=0;i<n;++i)innovation[a0][b0]+=f.h[a0][i]*ph[i][b0];
            logdet+=std::log(f.noise[0][0]*f.noise[1][1]-f.noise[0][1]*f.noise[1][0])-std::log(innovation[0][0]*innovation[1][1]-innovation[0][1]*innovation[1][0]);
            std::vector<double> next_mean(n);TrajectorySquare next(n);f.gain.resize(n);const auto update=conditionGaussianPrepared(mean,covariance,f.h,residual,f.noise,n,ph,f.gain,next_mean,next,true);
            if(!update.valid)return {};
            normalizer+=update.log_likelihood;mean=std::move(next_mean);covariance=std::move(next);
        }
        if(!detail::covariancePsd(covariance,n))return {};
        // Only the proposal's linearization center is damped. The original
        // likelihood/prior are untouched, and q's mean/covariance/normalizer
        // always remain those of its EXACT stored affine factors.
        double center_change=0;for(unsigned backtrack=0;backtrack<24;++backtrack){const double alpha=std::ldexp(1.,-int(backtrack));auto trial=center;for(size_t j=0;j<n;++j)trial[j]+=alpha*(mean[j]-center[j]);LatentTrajectory::Evaluation point;
            double cost=0;if(!evaluate(trial,point,&cost))continue;
            if(cost<=before){for(size_t j=0;j<n;++j)center_change=std::max(center_change,std::abs(trial[j]-center[j]));center=std::move(trial);break;}}
        result.factors=std::move(factors);result.mean=std::move(mean);result.covariance=std::move(covariance);result.log_normalizer=normalizer;result.valid=true;result.log_covariance_determinant=logdet;
        result.shift.resize(n);for(size_t j=0;j<n;++j)result.shift[j]=center[j]-result.mean[j];
        if(pass&&center_change<1e-7)break; // Numerical proposal stop, not a posterior certificate.
    }return result;
}
struct LatentEmpiricalPosterior {
    struct Sample {std::array<double,15> state{};double log_weight{};size_t node{};};
    bool computed{},confidence_qualified{},control_qualified{},deadline_qualified{};std::string reason{"not_integrated"};
    std::array<double,15> mean{};std::array<std::array<double,15>,15> covariance{};
    std::array<std::vector<std::pair<double,double>>,15> distributions;
    std::vector<double> node_probability,node_ess;double log_evidence{},ess{},maximum_weight{},log_evidence_se{};
    size_t attempted{},unsupported{},bad_node{},bad_draw{};bool failed_draw_from_prior{};LatentTrajectory::Failure failure;
    double cdf(size_t axis,double value,bool inclusive=true)const{if(!computed||axis>=15||std::isnan(value))return NAN;const auto& d=distributions[axis];
        const auto at=inclusive?std::upper_bound(d.begin(),d.end(),value,[](double x,const auto& y){return x<y.first;}):std::lower_bound(d.begin(),d.end(),value,[](const auto& x,double y){return x.first<y;});return at==d.begin()?0:std::prev(at)->second;}
    double quantile(size_t axis,double probability)const{if(!computed||axis>=15||probability<=0||probability>=1||!std::isfinite(probability))return NAN;const auto& d=distributions[axis];
        const auto at=std::lower_bound(d.begin(),d.end(),probability,[](const auto& x,double y){return x.second<y;});return at==d.end()?NAN:at->first;}
};
inline LatentEmpiricalPosterior finishLatentSamples(std::vector<LatentEmpiricalPosterior::Sample> samples,size_t nodes,unsigned draws,LatentEmpiricalPosterior out){
    if(!nodes||!draws||samples.size()!=nodes*draws){out.reason="invalid_sample_counts";return out;}
    std::vector<size_t> counts(nodes);for(const auto& sample:samples){if(sample.node>=nodes||!std::isfinite(sample.log_weight)){out.reason="invalid_sample_weight_or_node";return out;}++counts[sample.node];for(double x:sample.state)if(!std::isfinite(x)){out.reason="nonfinite_sample_state";return out;}}
    for(size_t count:counts)if(count!=draws){out.reason="unbalanced_sample_counts";return out;}
    double peak=-INFINITY;for(const auto& s:samples)peak=std::max(peak,s.log_weight);
    out.node_probability.resize(nodes);double sum=0,sum2=0;std::vector<double> node_sums(nodes);
    for(auto& s:samples){s.log_weight=std::exp(s.log_weight-peak);const double w=s.log_weight;sum+=w;sum2+=w*w;node_sums[s.node]+=w;out.maximum_weight=std::max(out.maximum_weight,w);for(size_t i=0;i<15;++i)out.mean[i]+=w*s.state[i];}
    for(double& x:out.mean)x/=sum;
    for(const auto& s:samples)for(size_t i=0;i<15;++i){out.distributions[i].push_back({s.state[i],s.log_weight});for(size_t j=i;j<15;++j)out.covariance[i][j]+=s.log_weight*(s.state[i]-out.mean[i])*(s.state[j]-out.mean[j])/sum;}
    for(size_t i=0;i<15;++i){for(size_t j=i;j<15;++j)out.covariance[j][i]=out.covariance[i][j];auto& d=out.distributions[i];std::sort(d.begin(),d.end());double mass=0;for(auto& x:d){mass+=x.second/sum;x.second=mass;}for(auto& x:d)x.second/=mass;}
    double variance=0;for(size_t i=0;i<nodes;++i)out.node_probability[i]=node_sums[i]/sum;
    for(const auto& sample:samples)variance+=std::pow(sample.log_weight-node_sums[sample.node]/draws,2);
    out.log_evidence=peak+std::log(sum/draws);out.ess=sum*sum/sum2;out.maximum_weight/=sum;out.log_evidence_se=std::sqrt(variance)/sum;
    if(!detail::covariancePsd(out.covariance,15)){out.reason="invalid_integrated_covariance";return out;}
    out.computed=true;out.reason="original_full_history_likelihood_integral_not_confidence_qualified";return out;
}
inline LatentEmpiricalPosterior integrateLatentTrajectories(const std::vector<LatentTrajectory>& models,const std::vector<double>& prior_weights,unsigned draws,uint64_t seed,bool domain_transport=true){
    LatentEmpiricalPosterior out;if(models.empty()||models.size()!=prior_weights.size()||!draws){out.reason="invalid_integration_contract";return out;}
    if(!normalizedLatentWeights(prior_weights,models.size())){out.reason="invalid_or_unnormalized_prior_weights";return out;}
    std::vector<LatentEmpiricalPosterior::Sample> samples;samples.reserve(models.size()*draws);double peak=-INFINITY;
    for(size_t node=0;node<models.size();++node){const auto& model=models[node];if(!model.complete()||prior_weights[node]<=0||!std::isfinite(prior_weights[node])){out.reason="incomplete_original_law";return out;}
        const auto proposal=fitLatentProposal(model,12,domain_transport);if(!proposal.valid){out.reason="proposal_fit_failed";out.bad_node=node;return out;}
        shared_coverage::Random random{seed+0x9e3779b97f4a7c15ULL*node};
        double node_peak=-INFINITY,node_sum=0,node_sum2=0;
        auto center=proposal.mean;if(!proposal.shift.empty())for(size_t j=0;j<center.size();++j)center[j]+=proposal.shift[j];
        const std::vector<double> domain_origin(model.dimension()); // Immutable prior origin, not a boundary-seeking fitted mode.
        for(unsigned draw=0;draw<draws;++draw){++out.attempted;const unsigned component=unsigned(random.uniform()*4);const bool prior_draw=(component%2)==0;auto raw=proposal.sample(random,prior_draw);
            // Equal Gaussian / Student-t(2) proposal components. Polynomial
            // tails avoid the vanishing boundary density of a Gaussian-only
            // ray transport. This changes NO target noise or prior.
            if(component>=2){const double open_uniform=std::ldexp(double(random.bits()>>12)+.5,-52),scale=1/std::sqrt(-std::log(open_uniform));for(size_t j=0;j<raw.size();++j){const double origin=prior_draw?0:center[j];raw[j]=origin+scale*(raw[j]-origin);}}
            auto z=raw;double log_determinant=0,prior_density_ratio=0;LatentTrajectory::Evaluation evaluation;
            if(domain_transport){if(!model.transport(domain_origin,raw,z,log_determinant)){out.reason="invalid_domain_transport";return out;}for(size_t j=0;j<z.size();++j)prior_density_ratio+=.5*(raw[j]*raw[j]-z[j]*z[j]);}
            if(!model.evaluate(z,evaluation,true,&out.failure)){out.reason="unsupported_original_law_draw";out.unsupported=1;out.bad_node=node;out.bad_draw=draw;out.failed_draw_from_prior=prior_draw;return out;}
            double norm=0;for(double x:raw)norm+=x*x;const double gaussian_prior=-.5*(raw.size()*std::log(2*std::acos(-1.))+norm),gaussian_proposal=gaussian_prior+proposal.logRatio(raw);
            const double mixture=LatentTrajectory::logAdd(LatentTrajectory::logAdd(gaussian_prior,gaussian_proposal),LatentTrajectory::logAdd(LatentProposal::studentLog(raw.size(),norm,0),LatentProposal::studentLog(raw.size(),proposal.precisionNorm(raw),proposal.log_covariance_determinant)))-std::log(4.);
            const double denominator=mixture-gaussian_prior;
            const double weight=evaluation.log_likelihood+prior_density_ratio+log_determinant-denominator;if(!std::isfinite(weight)){out.reason="nonfinite_original_likelihood_weight";return out;}
            if(weight>node_peak){const double scale=std::exp(node_peak-weight);node_sum*=scale;node_sum2*=scale*scale;node_peak=weight;}
            const double w=std::exp(weight-node_peak);node_sum+=w;node_sum2+=w*w;
            LatentEmpiricalPosterior::Sample sample;const auto& x=evaluation.path.back();for(size_t i=0;i<4;++i)sample.state[i]=x[i];sample.state[4]=x[11];sample.state[5]=x[12];sample.state[6]=x[4];for(size_t i=0;i<6;++i)sample.state[7+i]=x[5+i];sample.state[13]=model.node().gain[0];sample.state[14]=model.node().gain[1];
            sample.log_weight=std::log(prior_weights[node])+weight;sample.node=node;peak=std::max(peak,sample.log_weight);samples.push_back(sample);
        }out.node_ess.push_back(node_sum*node_sum/node_sum2);
    }
    return finishLatentSamples(std::move(samples),models.size(),draws,std::move(out));
}
}
