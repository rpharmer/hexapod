#pragma once
#include "relative_navigation_chronological_rbpf.hpp"
#include <algorithm>
#include <cstdint>
#include <set>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE Stage-1 chronology only. Conditional SMC + ancestor sampling for
// discrete fault labels on a FIXED nonlinear input, with analytic motion via
// ChronologicalMotionRecursion. Targets prefixes beyond exhaustive 2^P banks.
// Same full observation history; no fixed-lag deletion, frozen early-fault
// kernel, hidden domain skip, accuracy/cost/worker claim or production link.
inline std::vector<size_t> chronologicalCsmcParents(const std::vector<long double>& weights,double offset){
    if(weights.empty()||!std::isfinite(offset)||offset<0||offset>=1)return {};
    long double total=0;for(auto w:weights){if(!std::isfinite(w)||w<0)return {};total+=w;}
    if(!(total>0)||!std::isfinite(total))return {};
    std::vector<size_t> parents;size_t at=0;long double cumulative=weights[0];
    for(size_t i=0;i<weights.size();++i){const long double target=(static_cast<long double>(i)+offset)*total/weights.size();
        while(at+1<weights.size()&&cumulative<=target)cumulative+=weights[++at];
        if(weights[at]<=0)return {};
        parents.push_back(at);}
    return parents;
}
struct ChronologicalCsmcResult {
    bool valid{};
    std::string reason{"not_run"};
    uint64_t mask{};
    uint64_t reference_mask{};
    CollapsedGaussian component;
    double log_evidence_estimate{};
    size_t particles{},packets{};
    size_t distinct_final_ancestors{};
    bool revised_early_reference{};
    bool used_full_history{true};
    // A conditional particle-Gibbs run is NOT an unbiased evidence estimator.
    bool evidence_is_conditional_diagnostic{true};
};
enum class ChronologicalCsmcMode {
    ConditionalAncestor, // proper CSMC: full history, may revise early bits
    FrozenEarlyReference, // negative: force early reference bits after tracing
    FixedLagLikelihood, // negative: weight only the last `lag` packets
};
struct ChronologicalCsmcOptions {
    ChronologicalCsmcMode mode{ChronologicalCsmcMode::ConditionalAncestor};
    unsigned particles{32};
    size_t frozen_early{0}; // used by FrozenEarlyReference
    size_t lag{0}; // used by FixedLagLikelihood; 0 means invalid
    bool resample{true};
};
// Keep helpers out of nested `detail` — that name is reserved for
// relative_navigation::detail::covariancePsd used by sibling headers.
inline bool chronologicalLabelBit(uint64_t mask,size_t at){return ((mask>>at)&1ULL)!=0;}
inline double chronologicalCsmcMeanLogWeights(const std::vector<double>& logs){
    double maximum=-INFINITY;for(double log:logs)maximum=std::max(maximum,log);
    if(!std::isfinite(maximum))return -INFINITY;
    long double sum=0;for(double log:logs)sum+=std::exp(static_cast<long double>(log-maximum));
    if(!(sum>0))return -INFINITY;
    return maximum+double(std::log(sum/logs.size()));
}
template<class Random>
size_t chronologicalCsmcCategorical(const std::vector<double>& logs,Random& random){
    const double u=random.uniform();
    if(logs.empty()||!std::isfinite(u)||u<0||u>=1)return logs.size();
    double peak=-INFINITY;for(double x:logs){if(std::isnan(x)||x==INFINITY)return logs.size();peak=std::max(peak,x);}
    if(!std::isfinite(peak))return logs.size();
    long double sum=0;for(double x:logs)sum+=std::exp(static_cast<long double>(x-peak));
    const long double target=u*sum;long double cumulative=0;
    for(size_t i=0;i<logs.size();++i){cumulative+=std::exp(static_cast<long double>(logs[i]-peak));if(target<cumulative)return i;}
    return logs.size()-1;
}
template<class Random>
ChronologicalCsmcResult chronologicalConditionalSmc(const CollapsedMotionPoint& point,const FaultModel& faults,
        uint64_t reference_mask,Random& random,ChronologicalCsmcOptions options={}){
    ChronologicalCsmcResult out;out.reference_mask=reference_mask;
    out.particles=options.particles;out.packets=point.packets.size();
    if(!validMotionPoint(point)||!faults.declared||!std::isfinite(faults.probability)||faults.probability<0||
       faults.probability>1||!positiveNoise(faults.covariance)||point.packets.empty()||point.packets.size()>64||
       options.particles<2||options.particles>256){out.reason="invalid_chronological_csmc_contract";return out;}
    if(options.mode==ChronologicalCsmcMode::FixedLagLikelihood&&
       (options.lag==0||options.lag>point.packets.size())){out.reason="invalid_fixed_lag_csmc_contract";return out;}
    if(options.mode==ChronologicalCsmcMode::FrozenEarlyReference&&
       (options.frozen_early==0||options.frozen_early>point.packets.size())){
        out.reason="invalid_frozen_early_csmc_contract";return out;}
    out.used_full_history=options.mode!=ChronologicalCsmcMode::FixedLagLikelihood;
    const size_t n=options.particles,T=point.packets.size(),rank=point.output_rows[0].size();
    if(T<64&&(reference_mask>>T)){out.reason="csmc_reference_mask_outside_history";return out;}
    std::vector<ChronologicalMotionRecursion> state(n);
    for(size_t i=0;i<n;++i)if(!state[i].start(rank)){out.reason="csmc_motion_prior_failed";return out;}
    std::vector<size_t> roots(n);for(size_t i=0;i<n;++i)roots[i]=i;
    std::vector<double> log_w(n,0);
    double log_evidence=0;
    for(size_t at=0;at<T;++at){
        if(at&&options.resample){
            // Multinomial conditional resampling. Overwriting a slot of an
            // unconditional systematic draw is NOT conditional resampling.
            std::vector<size_t> ancestors(n);
            for(size_t i=1;i<n;++i)ancestors[i]=chronologicalCsmcCategorical(log_w,random);
            // Marginalizing motion makes the label chain non-Markovian.
            // Reference ancestor weights need the ENTIRE remaining suffix,
            // not just its next label or an arbitrary forced parent 0.
            std::vector<double> ancestor_logs(n,-INFINITY);
            for(size_t i=0;i<n;++i){
                auto suffix=state[i];double continuation=0;
                for(size_t j=at;j<T;++j){
                    const double previous=suffix.log_motion_evidence;
                    if(!suffix.observe(point,faults,j,chronologicalLabelBit(reference_mask,j))){out.reason="csmc_reference_suffix_failed";return out;}
                    if(options.mode!=ChronologicalCsmcMode::FixedLagLikelihood||j+options.lag>=T)
                        continuation+=suffix.log_motion_evidence-previous;
                }
                // Bernoulli suffix prior is identical for every ancestor.
                ancestor_logs[i]=log_w[i]+continuation;
            }
            ancestors[0]=chronologicalCsmcCategorical(ancestor_logs,random);
            std::vector<ChronologicalMotionRecursion> next(n);std::vector<size_t> next_roots(n);
            for(size_t i=0;i<n;++i){
                if(ancestors[i]>=n){out.reason="csmc_resampling_failed";return out;}
                next[i]=state[ancestors[i]];next_roots[i]=roots[ancestors[i]];
            }
            state=std::move(next);roots=std::move(next_roots);
            std::fill(log_w.begin(),log_w.end(),0);
        }
        std::vector<ChronologicalMotionRecursion> proposed(n);
        const double previous_normalizer=chronologicalCsmcMeanLogWeights(log_w);
        const bool score=options.mode!=ChronologicalCsmcMode::FixedLagLikelihood||at+options.lag>=T;
        for(size_t i=0;i<n;++i){
            const bool fault=i==0?chronologicalLabelBit(reference_mask,at):random.uniform()<faults.probability;
            const double prior=fault?faults.probability:1-faults.probability;
            if(prior<=0){out.reason="impossible_csmc_label";return out;}
            proposed[i]=state[i];
            if(!proposed[i].observe(point,faults,at,fault)){out.reason="csmc_observe_failed_domain_audited";return out;}
            // Prior proposal: incremental importance weight is motion likelihood.
            // Fixed-lag negative drops early packet scores on purpose.
            const double increment=proposed[i].log_motion_evidence-state[i].log_motion_evidence;
            log_w[i]+=score?increment:0;
        }
        const double step=chronologicalCsmcMeanLogWeights(log_w);
        if(!std::isfinite(step)){out.reason="csmc_zero_mass_step";return out;}
        log_evidence+=step-previous_normalizer;
        state=std::move(proposed);
    }
    // No terminal resampling: select with the FINAL IMPORTANCE weights once.
    // Priors already cancel the label proposal; full-target reweighting here
    // would apply both the likelihood and the label prior a second time.
    const size_t choose=chronologicalCsmcCategorical(log_w,random);
    if(choose>=n){out.reason="csmc_terminal_zero_mass";return out;}
    uint64_t traced=state[choose].mask;
    out.distinct_final_ancestors=std::set<size_t>(roots.begin(),roots.end()).size();
    if(options.mode==ChronologicalCsmcMode::FrozenEarlyReference){
        const uint64_t freeze=(options.frozen_early>=64)?~0ULL:((1ULL<<options.frozen_early)-1);
        traced=(traced&~freeze)|(reference_mask&freeze);
    }
    CollapsedGaussian rebuilt;
    if(!chronologicalRecursion(point,faults,traced,rebuilt)){out.reason="csmc_full_history_rebuild_failed";return out;}
    out.mask=traced;out.component=std::move(rebuilt);out.log_evidence_estimate=log_evidence;
    out.revised_early_reference=T>0&&((out.mask^reference_mask)&1ULL)!=0;
    out.valid=true;out.reason=options.mode==ChronologicalCsmcMode::ConditionalAncestor?
        "chronological_conditional_smc_ancestor_rejuvenation_full_history":
        options.mode==ChronologicalCsmcMode::FrozenEarlyReference?
            "frozen_early_csmc_genealogy_negative":"fixed_lag_csmc_likelihood_negative";
    return out;
}
// Short-prefix bridge: CSMC ancestor draw rebuilt on the full short history must
// land in the exhaustive bank (same components / masks). This is ONLY path
// self-consistency; a separate stationarity test must check probabilities.
inline bool chronologicalCsmcMaskInExhaustiveBank(const ExactMotionMixture& bank,uint64_t mask,
        const CollapsedGaussian& component,double weight_tol=1e-8){
    if(!bank.valid)return false;
    for(const auto& entry:bank.components)if(entry.fault_mask==mask){
        const double tol=weight_tol+1e-11*std::max(std::abs(entry.log_weight),std::abs(component.log_weight));
        if(std::abs(entry.log_weight-component.log_weight)>=tol)return false;
        for(size_t i=0;i<15;++i)if(std::abs(entry.mean[i]-component.mean[i])>=1e-9)return false;
        for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)if(std::abs(entry.covariance[i][j]-component.covariance[i][j])>=1e-10)return false;
        return true;}
    return false;
}
// Hidden-domain negative: skipping a packet (observe index != packets_applied)
// is refused by ChronologicalMotionRecursion. CSMC inherits that refusal and
// must not silently condition on a reduced domain.
inline bool chronologicalCsmcRejectsHiddenDomainSkip(const CollapsedMotionPoint& point,const FaultModel& faults){
    if(!validMotionPoint(point)||point.packets.size()<2||!faults.declared)return false;
    ChronologicalMotionRecursion skip;if(!skip.start(point.output_rows[0].size()))return false;
    return !skip.observe(point,faults,1,false);
}
}
