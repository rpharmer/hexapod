#pragma once
#include "relative_navigation_latent_integral.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// Offline reference only. Gaussian-reference elliptical slice transitions target
// the ORIGINAL density divided by that reference, not a surrogate likelihood.
// Rejected bracket proposals are not integration draws. Every retained chain
// state remains in the moment/CDF estimate; no thinning/resampling/pruning.
inline double openUniform(shared_coverage::Random& random){return std::ldexp(double(random.bits()>>12)+.5,-52);}
template<class Target,class Draw,class LogReference>
bool ellipticalTransition(std::vector<double>& current,const std::vector<double>& center,Target target,Draw draw,LogReference reference,shared_coverage::Random& random,uint64_t& evaluations){
    const double old=target(current)-reference(current);++evaluations;if(!std::isfinite(old))return false;
    auto direction=draw();if(direction.size()!=current.size())return false;for(size_t i=0;i<direction.size();++i)direction[i]-=center[i];
    const double threshold=old+std::log(openUniform(random));double angle=2*shared_coverage::pi*random.uniform(),lo=angle-2*shared_coverage::pi,hi=angle;
    for(unsigned bracket=0;bracket<256;++bracket){auto proposal=center;for(size_t j=0;j<current.size();++j)proposal[j]+=(current[j]-center[j])*std::cos(angle)+direction[j]*std::sin(angle);
        const double value=target(proposal)-reference(proposal);++evaluations;
        if(std::isfinite(value)&&value>=threshold){current=std::move(proposal);return true;}
        if(angle>0)hi=angle;else lo=angle;angle=lo+random.uniform()*(hi-lo);
    }return false; // Explicit numerical failure, never a silently dropped state.
}
struct BridgeResult {bool valid{};double log_evidence{},overlap{};unsigned iterations{};};
inline BridgeResult bridgeNormalizer(const std::vector<double>& proposal_ratios,const std::vector<double>& posterior_ratios){
    BridgeResult out;if(proposal_ratios.empty()||posterior_ratios.empty())return out;
    const double n=double(posterior_ratios.size()),m=double(proposal_ratios.size()),a=std::log(n/(n+m)),b=std::log(m/(n+m));
    double current=*std::max_element(proposal_ratios.begin(),proposal_ratios.end());
    if(!std::isfinite(current))return out;
    for(unsigned iteration=0;iteration<256;++iteration){double numerator=-INFINITY,denominator=-INFINITY;
        for(double l:proposal_ratios)numerator=LatentTrajectory::logAdd(numerator,l-LatentTrajectory::logAdd(a+l,b+current));
        for(double l:posterior_ratios)denominator=LatentTrajectory::logAdd(denominator,-LatentTrajectory::logAdd(a+l,b+current));
        const double next=numerator-std::log(m)-denominator+std::log(n);out.iterations=iteration+1;
        if(!std::isfinite(next))return out;
        if(std::abs(next-current)<1e-8){out.valid=true;out.log_evidence=next;double overlap=0;for(double l:proposal_ratios)overlap+=std::exp(a+l-LatentTrajectory::logAdd(a+l,b+next));out.overlap=overlap/m;return out;}current=next;
    }return out;
}
struct SliceAudit {std::vector<double> log_evidence,overlap,max_split_rhat;uint64_t target_evaluations{};bool chain_convergence_qualified{};};
inline LatentEmpiricalPosterior sliceLatentTrajectories(const std::vector<LatentTrajectory>& models,const std::vector<double>& weights,unsigned draws,unsigned warmup,uint64_t seed,SliceAudit& audit){
    LatentEmpiricalPosterior out;if(!normalizedLatentWeights(weights,models.size())||draws<32||draws%2){out.reason="invalid_slice_contract";return out;}
    constexpr unsigned chains=2;std::vector<LatentEmpiricalPosterior::Sample> samples;
    for(size_t node=0;node<models.size();++node){const auto& model=models[node];const size_t n=model.dimension();const auto gaussian=fitLatentProposal(model);if(!model.complete()||!gaussian.valid){out.reason="slice_proposal_fit_failed";return out;}
        auto center=gaussian.mean;for(size_t i=0;i<n;++i)center[i]+=gaussian.shift[i];const std::vector<double> origin(n);
        const auto log_prior=[&](const auto& x){double p=-.5*n*std::log(2*shared_coverage::pi);for(double v:x)p-=.5*v*v;return p;};
        const auto target=[&](const auto& raw,LatentTrajectory::Evaluation* output=nullptr)->double{std::vector<double> physical;double determinant=0;if(!model.transport(origin,raw,physical,determinant))return -INFINITY;
            LatentTrajectory::Evaluation value;if(!model.evaluate(physical,value))return -INFINITY;const double density=value.log_likelihood+log_prior(physical)+determinant;if(output)*output=std::move(value);return density;};
        const auto reference=[&](const auto& x){return log_prior(x)+gaussian.logRatio(x);};
        std::vector<double> posterior_ratios,proposal_ratios;std::array<std::vector<std::array<double,15>>,chains> states;
        const size_t start=samples.size();
        for(unsigned chain=0;chain<chains;++chain){shared_coverage::Random random{seed+0x9e3779b97f4a7c15ULL*node+0x123af871ULL*chain};auto current=chain?origin:center;
            for(unsigned iteration=0;iteration<warmup+draws;++iteration){const bool prior_reference=iteration%2==0;const auto ref=[&](const auto& x){return prior_reference?log_prior(x):reference(x);};
                const auto draw=[&](){return gaussian.sample(random,prior_reference);};const auto density=[&](const auto& x){return target(x);};
                if(!ellipticalTransition(current,prior_reference?origin:center,density,draw,ref,random,audit.target_evaluations)){out.reason="slice_bracket_exhausted";out.bad_node=node;return out;}
                if(iteration<warmup)continue;
                LatentTrajectory::Evaluation value;const double log_density=target(current,&value);if(!std::isfinite(log_density)){out.reason="invalid_retained_chain_state";return out;}posterior_ratios.push_back(log_density-reference(current));
                LatentEmpiricalPosterior::Sample sample;const auto& x=value.path.back();for(size_t i=0;i<4;++i)sample.state[i]=x[i];sample.state[4]=x[11];sample.state[5]=x[12];sample.state[6]=x[4];for(size_t i=0;i<6;++i)sample.state[7+i]=x[5+i];sample.state[13]=model.node().gain[0];sample.state[14]=model.node().gain[1];sample.node=node;
                states[chain].push_back(sample.state);samples.push_back(sample);
                const auto independent=gaussian.sample(random,false);const double independent_density=target(independent);if(!std::isfinite(independent_density)){out.reason="unsupported_bridge_draw";return out;}proposal_ratios.push_back(independent_density-reference(independent));
            }
        }
        const auto bridge=bridgeNormalizer(proposal_ratios,posterior_ratios);if(!bridge.valid){out.reason="bridge_normalizer_failed";out.bad_node=node;return out;}
        audit.log_evidence.push_back(bridge.log_evidence);audit.overlap.push_back(bridge.overlap);
        for(size_t i=start;i<samples.size();++i)samples[i].log_weight=std::log(weights[node])+bridge.log_evidence;
        double worst=1;const unsigned length=draws/2;
        for(size_t axis=0;axis<13;++axis){std::array<double,4> means{},variances{};double mean=0,within=0,between=0;
            for(unsigned c=0;c<4;++c){for(unsigned i=0;i<length;++i)means[c]+=states[c/2][(c%2)*length+i][axis]/length;mean+=means[c]/4;
                for(unsigned i=0;i<length;++i)variances[c]+=std::pow(states[c/2][(c%2)*length+i][axis]-means[c],2)/(length-1);
                within+=variances[c]/4;}
            for(double m:means)between+=length*std::pow(m-mean,2)/3;
            const double r=within>0?std::sqrt(((length-1)*within+between)/(length*within)):(between==0?1:INFINITY);worst=std::max(worst,r);}
        audit.max_split_rhat.push_back(worst);
    }
    out=finishLatentSamples(std::move(samples),models.size(),draws*chains,std::move(out));out.ess=NAN;out.log_evidence_se=NAN;
    out.reason="correlated_slice_bridge_reference_not_convergence_or_confidence_qualified";return out;
}
struct AnnealedAudit {uint64_t target_evaluations{},paths{};unsigned temperatures{};bool resampling{},hypothesis_pruning{};};
template<class Target,class LogBase,class Move>
bool annealedPath(std::vector<double>& state,double& log_weight,unsigned temperatures,Target target,LogBase base,Move move){
    log_weight=0;double previous=0;
    for(unsigned stage=1;stage<=temperatures;++stage){const double beta=std::pow(double(stage)/temperatures,2),ratio=target(state)-base(state);if(!std::isfinite(ratio))return false;
        log_weight+=(beta-previous)*ratio;const auto density=[&](const auto& x){return (1-beta)*base(x)+beta*target(x);};if(!move(state,density,stage))return false;previous=beta;}
    return std::isfinite(log_weight);
}
// Independent annealing paths, with no resampling or mode/history pruning.
// Temperatures are integration intermediates only. The endpoint is the full
// ORIGINAL likelihood, and path weights correct every intermediate transition.
inline LatentEmpiricalPosterior annealedLatentTrajectories(const std::vector<LatentTrajectory>& models,const std::vector<double>& weights,unsigned draws,unsigned temperatures,uint64_t seed,AnnealedAudit& audit){
    LatentEmpiricalPosterior out;if(!normalizedLatentWeights(weights,models.size())||!draws||!temperatures){out.reason="invalid_annealed_contract";return out;}
    audit.temperatures=temperatures;std::vector<LatentEmpiricalPosterior::Sample> samples;
    for(size_t node=0;node<models.size();++node){const auto& model=models[node];const size_t n=model.dimension();if(!model.complete()){out.reason="incomplete_annealed_capture";return out;}const auto gaussian=fitLatentProposal(model);if(!gaussian.valid){out.reason="annealed_proposal_fit_failed";return out;}
        shared_coverage::Random random{seed+0x9e3779b97f4a7c15ULL*node};auto center=gaussian.mean;for(size_t j=0;j<n;++j)center[j]+=gaussian.shift[j];const std::vector<double> origin(n);
        const auto normal=[&](const auto& x){double norm=0;for(double v:x)norm+=v*v;return -.5*(n*std::log(2*shared_coverage::pi)+norm);};
        const auto reference=[&](const auto& x){return normal(x)+gaussian.logRatio(x);};
        const auto base=[&](const auto& x){double norm=0;for(double v:x)norm+=v*v;return LatentTrajectory::logAdd(LatentTrajectory::logAdd(normal(x),reference(x)),LatentTrajectory::logAdd(LatentProposal::studentLog(n,norm,0),LatentProposal::studentLog(n,gaussian.precisionNorm(x),gaussian.log_covariance_determinant)))-std::log(4.);};
        const auto target=[&](const auto& raw,LatentTrajectory::Evaluation* output=nullptr)->double{std::vector<double> z;double determinant=0;if(!model.transport(origin,raw,z,determinant))return -INFINITY;
            LatentTrajectory::Evaluation value;if(!model.evaluate(z,value))return -INFINITY;const double density=normal(z)+determinant+value.log_likelihood;if(output)*output=std::move(value);return density;};
        double peak=-INFINITY,sum=0,sum2=0;
        for(unsigned draw=0;draw<draws;++draw){const unsigned component=unsigned(random.uniform()*4);const bool prior=component%2==0;auto current=gaussian.sample(random,prior);if(component>=2){const double scale=1/std::sqrt(-std::log(openUniform(random)));for(size_t j=0;j<n;++j){const double m=prior?0:center[j];current[j]=m+scale*(current[j]-m);}}
            const auto density=[&](const auto& x){return target(x);};
            const auto move=[&](auto& state,const auto& tempered,unsigned stage){const bool prior=stage%2==0;const auto draw_reference=[&](){return gaussian.sample(random,prior);};const auto ref=[&](const auto& x){return prior?normal(x):reference(x);};
                return ellipticalTransition(state,prior?origin:center,tempered,draw_reference,ref,random,audit.target_evaluations);};
            double weight=0;if(!annealedPath(current,weight,temperatures,density,base,move)){out.reason="annealed_path_failed";out.bad_node=node;out.bad_draw=draw;return out;}
            LatentTrajectory::Evaluation value;if(!std::isfinite(target(current,&value))){out.reason="invalid_annealed_endpoint";return out;}
            if(weight>peak){const double scale=std::exp(peak-weight);sum*=scale;sum2*=scale*scale;peak=weight;}const double w=std::exp(weight-peak);sum+=w;sum2+=w*w;
            LatentEmpiricalPosterior::Sample sample;const auto& x=value.path.back();for(size_t i=0;i<4;++i)sample.state[i]=x[i];sample.state[4]=x[11];sample.state[5]=x[12];sample.state[6]=x[4];for(size_t i=0;i<6;++i)sample.state[7+i]=x[5+i];sample.state[13]=model.node().gain[0];sample.state[14]=model.node().gain[1];sample.node=node;sample.log_weight=std::log(weights[node])+weight;samples.push_back(sample);++audit.paths;
        }out.node_ess.push_back(sum*sum/sum2);
    }out.attempted=audit.paths;out=finishLatentSamples(std::move(samples),models.size(),draws,std::move(out));out.reason="annealed_original_likelihood_reference_not_confidence_qualified";return out;
}
}
