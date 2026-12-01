#pragma once
#include "relative_navigation_wide_history_pg.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
enum class FixedNodeDensityStatus {Valid,PriorZero,OutsideDomain,Invalid};
struct FixedNodeDensity {
    FixedNodeDensityStatus status{FixedNodeDensityStatus::Invalid};
    double log_kernel{},log_label_prior{},log_likelihood{};
    WideHistoryPgRecord conditional;
};
struct FixedNodeHistoryPgAudit {
    // This nested audit describes the reused joint kernel's AUXILIARY terminal
    // draw, not a node transition in the conditional target reported here.
    WideHistoryPgAudit underlying;
    size_t conditioned_model{},unused_terminal_model{},cross_density_replays{};
    std::array<FixedNodeDensity,6> density;
};
// TEST ONLY. Target is pi_m(u,b), NOT the original mixture. Its path transition
// is exactly the proved within-model conditional-SMC/bridge part of the old
// kernel. The terminal model draw is explicitly ancillary and discarded:
// sum_n p(n|u',b') = 1, so it cannot change that path transition. Its uniform
// RNG draw is retained; do not rewind/condition on it or use its Gaussian state.
// All six original cross-density outputs are rebuilt under their OWN providers.
inline bool scanFixedNodeHistoryPg(const WideHistoryPgFamily& family,size_t count,const WideHistoryPgState& before,
        shared_coverage::Random& random,WideHistoryPgState& after,FixedNodeHistoryPgAudit& audit,
        bool ancestor_sampling=true,bool mh_ancestor=true,bool memo_full_path=false,
        bool innovation_bridge=false,bool bridge_sweep=false,bool audit_replay=false){
    auto rng=random;WideHistoryPgState auxiliary;FixedNodeHistoryPgAudit next;
    if(!scanWideHistoryPg(family,count,before,rng,auxiliary,next.underlying,
            ancestor_sampling,mh_ancestor,audit_replay&&mh_ancestor,innovation_bridge,
            audit_replay&&innovation_bridge,bridge_sweep,false,memo_full_path))return false;
    next.conditioned_model=before.model;next.unused_terminal_model=auxiliary.model;
    for(size_t n=0;n<6;++n){auto& point=next.density[n];double label_prior=0;
        if(!auxiliary.labels.logPrior(family.faults(n).probability,label_prior))return false;
        if(label_prior==-INFINITY){point.status=FixedNodeDensityStatus::PriorZero;continue;}
        if(!std::isfinite(label_prior))return false;
        const auto& provider=*family.model(n).replay;WidePrefixSnapshot snapshot;
        const auto status=provider.restart(family.frames(),auxiliary.input,auxiliary.labels,snapshot);++next.cross_density_replays;
        if(status==BlockPointStatus::OutsideDomain){point.status=FixedNodeDensityStatus::OutsideDomain;continue;}
        if(status!=BlockPointStatus::Valid)return false;
        const auto output=provider.output(snapshot);
        if(output.status!=BlockPointStatus::Valid||!std::isfinite(output.log_likelihood))return false;
        point.status=FixedNodeDensityStatus::Valid;point.log_label_prior=label_prior;point.log_likelihood=output.log_likelihood;
        point.log_kernel=label_prior+output.log_likelihood;
        if(!std::isfinite(point.log_kernel))return false;
        point.conditional={output.mean,output.covariance,n,auxiliary.labels};
    }
    if(next.density[before.model].status!=FixedNodeDensityStatus::Valid)return false;
    WideHistoryPgState result{before.model,std::move(auxiliary.input),std::move(auxiliary.labels),next.density[before.model].log_likelihood};
    after=std::move(result);audit=std::move(next);random=rng;return true;
}
} // namespace test_local::relative_navigation::conditional_likelihood
