#pragma once
#include "relative_navigation_full_history_pg.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
struct AncestorMhAudit {
    size_t proposals{},accepted{},full_future_evaluations{},zero_weight_proposals{},outside_domain_proposals{};
    double reference_log_target{-INFINITY},proposal_log_target{-INFINITY},log_acceptance{-INFINITY};
};
// TEST ONLY. One symmetric uniformly forced ancestor-index proposal. evaluate
// returns the COMPLETE future log-density ratio, never a truncated lookahead.
// No zero-weight/domain proposal is redrawn; invalidity rolls state/RNG back.
template<class Evaluate>
bool ancestorUniformForcedMh(const std::vector<double>& weights,size_t reference,shared_coverage::Random& random,
        Evaluate evaluate,size_t& selected,AncestorMhAudit& audit){
    if(weights.size()<2||weights.size()>256||reference>=weights.size()||!std::isfinite(weights[reference]))return false;
    for(double w:weights)if(!std::isfinite(w)&&w!=-INFINITY)return false;
    auto rng=random;AncestorMhAudit out;double future=0;
    ++out.full_future_evaluations;
    if(evaluate(reference,future)!=BlockPointStatus::Valid||!std::isfinite(future))return false;
    out.reference_log_target=weights[reference]+future;if(!std::isfinite(out.reference_log_target))return false;
    std::vector<double> proposal(weights.size(),0);proposal[reference]=-INFINITY;size_t candidate=0;
    if(!historyPgCategorical(proposal,rng,candidate)||candidate==reference)return false;
    ++out.proposals;
    if(weights[candidate]==-INFINITY)++out.zero_weight_proposals;
    else {
        ++out.full_future_evaluations;const auto status=evaluate(candidate,future);
        if(status==BlockPointStatus::OutsideDomain)++out.outside_domain_proposals;
        else {
            if(status!=BlockPointStatus::Valid||!std::isfinite(future))return false;
            out.proposal_log_target=weights[candidate]+future;
            if(!std::isfinite(out.proposal_log_target))return false;
            const double difference=out.proposal_log_target-out.reference_log_target;
            if(!std::isfinite(difference))return false;
            out.log_acceptance=std::min(0.,difference);
        }
    }
    const bool accept=std::log(blockOpenUniform(rng))<out.log_acceptance;
    out.accepted=accept;selected=accept?candidate:reference;audit=out;random=rng;return true;
}
} // namespace test_local::relative_navigation::conditional_likelihood
