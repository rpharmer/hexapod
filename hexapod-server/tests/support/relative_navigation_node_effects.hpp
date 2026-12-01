#pragma once
#include "relative_navigation_matched_candidate.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
inline nlohmann::json matchedNodeEffects(const BlockPosterior& reference,const SharedTrajectoryPosterior& candidate,const std::vector<Pair>& gains) {
    using json=nlohmann::json;
    contextRequire(reference.computed&&candidate.computed&&!gains.empty()&&gains.size()<=9&&gains.size()==reference.node_probability.size(),"node decomposition unavailable or dimension mismatch");
    const size_t nodes=gains.size();
    std::vector<size_t> counts(nodes),parts(nodes);std::vector<double> probability(nodes);
    std::vector<std::array<double,15>> ref_mean(nodes),fast_mean(nodes);
    for(double x:candidate.mean)contextRequire(std::isfinite(x),"candidate global mean nonfinite");
    for(size_t i=0;i<nodes;++i)for(size_t j=0;j<i;++j)contextRequire(gains[i]!=gains[j],"node gain atoms not unique");
    size_t total=0;
    for(const auto& chain:reference.chains)for(const auto& r:chain){contextRequire(r.node<nodes&&r.mean[13]==gains[r.node][0]&&r.mean[14]==gains[r.node][1],"reference node/gain mapping differs");++counts[r.node];++total;}
    contextRequire(total>0,"no original reference records");
    for(const auto& chain:reference.chains)for(const auto& r:chain)for(size_t a=0;a<15;++a)ref_mean[r.node][a]+=r.mean[a]/counts[r.node];
    for(const auto& part:candidate.parts) {
        for(double x:part.mean)contextRequire(std::isfinite(x),"candidate component mean nonfinite");
        const Pair gain{part.mean[13],part.mean[14]};const auto at=std::find(gains.begin(),gains.end(),gain);
        contextRequire(at!=gains.end()&&std::isfinite(part.weight)&&part.weight>=0,"candidate gain atom or weight invalid");
        const size_t node=size_t(at-gains.begin());++parts[node];probability[node]+=part.weight;
        for(size_t a=0;a<15;++a)fast_mean[node][a]+=part.weight*part.mean[a];
    }
    contextRequire(std::abs(std::accumulate(probability.begin(),probability.end(),0.)-1)<1e-10,"candidate node probabilities not normalized");
    bool complete=true;double unassessed=0;json rows=json::array();
    for(size_t node=0;node<nodes;++node) {
        const double p=double(counts[node])/total;
        contextRequire(std::abs(p-reference.node_probability[node])<1e-14,"reference node probability disagrees with original count");
        if(probability[node]>0)for(double& value:fast_mean[node])value/=probability[node];
        if(!counts[node]||probability[node]==0){complete=false;if(!counts[node])unassessed+=probability[node];}
        json metrics=json::array();
        if(counts[node])for(size_t a=0;a<15;++a) {
            // Ratio-estimator influence: I(node)*(x-E[x|node])/P(node).
            // It retains occupancy correlation; the batch SE is not a bound.
            std::vector<std::vector<double>> influence(reference.chains.size());
            for(size_t c=0;c<reference.chains.size();++c)for(const auto& r:reference.chains[c])
                influence[c].push_back(r.node==node?(r.mean[a]-ref_mean[node][a])/p:0);
            metrics.push_back(contextMetric(blockMetric(influence)));
        }
        rows.push_back({{"node",node},{"gain",gains[node]},{"reference_records",counts[node]},
            {"reference_probability",p},{"reference_probability_metric",contextMetric(reference.node_diagnostics[node])},
            {"candidate_probability",probability[node]},{"candidate_components",parts[node]},
            {"reference_conditional_mean",counts[node]?json(ref_mean[node]):json(nullptr)},
            {"candidate_conditional_mean",probability[node]>0?json(fast_mean[node]):json(nullptr)},
            {"reference_conditional_mean_influence_metrics",counts[node]?metrics:json(nullptr)}});
    }
    json axes=nullptr;double closure=0;
    if(complete){axes=json::array();for(size_t a=0;a<15;++a) {
        double within=0,weight=0;
        for(size_t node=0;node<nodes;++node){within+=probability[node]*(fast_mean[node][a]-ref_mean[node][a]);
            weight+=(probability[node]-reference.node_probability[node])*ref_mean[node][a];}
        const double delta=candidate.mean[a]-reference.mean[a];closure=std::max(closure,std::abs(delta-within-weight));
        const double sd=std::sqrt(reference.covariance[a][a]);
        const auto scaled=[&](double value){return sd>0?json(value/sd):(value==0?json(0):json(nullptr));};
        axes.push_back({{"name",shared_coverage::names[a]},{"total_mean_difference",delta},{"within_node_contribution",within},
            {"node_weight_contribution",weight},{"total_over_reference_SD",scaled(delta)},
            {"within_over_reference_SD",scaled(within)},{"node_weight_over_reference_SD",scaled(weight)}});
    }contextRequire(closure<1e-11,"node mean decomposition does not close");}
    return {{"schema_version",1},{"computed",complete},{"nodes",rows},{"axes",axes},{"maximum_closure_error",closure},
        {"candidate_mass_on_unvisited_reference_nodes",unassessed},{"original_records",total},
        {"conditional_MC_metrics_are_not_bounds",true},{"causal_intervention",false},{"hypothesis_pruning",false},
        {"confidence_qualified",false},{"control_qualified",false}};
}
} // namespace test_local::relative_navigation::conditional_likelihood
