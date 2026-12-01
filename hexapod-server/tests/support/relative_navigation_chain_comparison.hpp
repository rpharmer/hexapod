#pragma once
#include "relative_navigation_fault_context_replay.hpp"
#include "relative_navigation_coverage_diagnostic.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// Deterministic OFFLINE comparison. Never sample, select a successful chain,
// thin, truncate, reweight, or pool only the favorable half of a repeat.
struct CollapsedRunRecords {
    BlockPosterior posterior;std::array<double,15> truth{};
};
inline CollapsedRunRecords validatedCollapsedRecords(const nlohmann::json& raw) {
    contextRequire(raw.at("schema_version")==1&&raw.at("case")=="original_collapsed_evidence_temperature_bridge"&&
        raw.at("computed")==true&&raw.at("failures").is_array()&&raw.at("failures").empty(),"complete original collapsed source required");
    contextRequire(raw.at("temperature_target")=="pi(node)*phi(original_inputs)*p(labels|node)*Z_labels^beta*original_input_domain_indicator"&&raw.at("cold_only_posterior_samples")==true,"unchanged cold target required");
    for(const char* flag:{"mixing_qualified","confidence_qualified","control_qualified","deadline_qualified","importance_weights","hypothesis_pruning"})contextRequire(raw.at(flag)==false,"unexpected source authority or reweighting");
    const size_t chains=contextUnsigned(raw.at("chains")),draws=contextUnsigned(raw.at("draws_per_chain")),warmup=contextUnsigned(raw.at("warmup_per_chain"));
    contextRequire(chains>=2&&chains<=4&&draws>=64&&draws<=8192&&warmup<=8192,"comparison source dimensions out of contract");
    const auto& ids=raw.at("packet_ids");contextRequire(ids.is_array()&&ids.size()<=64,"comparison packet dimension invalid");
    for(size_t i=0;i<ids.size();++i)contextRequire(contextUnsigned(ids[i])>0&&(!i||contextUnsigned(ids[i-1])<contextUnsigned(ids[i])),"comparison packet IDs invalid");
    const auto& probabilities=raw.at("node_probability");contextRequire(probabilities.is_array()&&!probabilities.empty()&&probabilities.size()<=64,"comparison node dimension invalid");
    const auto& coverage=raw.at("coverage_diagnostic");contextRequire(coverage.at("computed")==true&&coverage.at("axes").size()==15,"comparison requires all truth CDF coordinates");
    CollapsedRunRecords out;for(size_t i=0;i<15;++i){out.truth[i]=coverage.at("axes")[i].at("truth").get<double>();contextRequire(std::isfinite(out.truth[i]),"comparison truth nonfinite");}
    const auto& traces=raw.at("temperature_traces");contextRequire(traces.is_array()&&traces.size()==chains,"comparison chain count mismatch");
    std::vector<std::vector<BlockRecord>> records(chains);
    for(size_t c=0;c<chains;++c){const auto& trace=traces[c];contextRequire(contextUnsigned(trace.at("chain"))==c&&trace.at("rows").size()==warmup+draws,"comparison incomplete/reordered chain");
        for(size_t i=0;i<warmup+draws;++i){const auto& row=trace.at("rows")[i];contextRequire(contextUnsigned(row.at("iteration"))==i&&row.at("retained").is_boolean()&&row.at("retained").get<bool>()==(i>=warmup),"comparison invalid retention schedule");if(i<warmup)continue;
            BlockRecord r;const auto mean=row.at("cold_state").get<std::vector<double>>();contextRequire(mean.size()==15,"comparison mean dimension invalid");std::copy(mean.begin(),mean.end(),r.mean.begin());
            const auto covariance=row.at("cold_motion_covariance").get<std::vector<std::vector<double>>>();contextRequire(covariance.size()==6,"comparison covariance dimension invalid");for(size_t a=0;a<6;++a){contextRequire(covariance[a].size()==6,"comparison covariance row dimension invalid");std::copy(covariance[a].begin(),covariance[a].end(),r.covariance[a].begin());}
            r.node=contextUnsigned(row.at("cold_node"));r.labels=contextMask(row.at("cold_labels"));records[c].push_back(r);
        }
    }
    out.posterior=summarizeBlocks(std::move(records),probabilities.size(),ids.size());contextRequire(out.posterior.computed,"comparison posterior records invalid");
    const auto& p=out.posterior;
    contextRequire(raw.at("mean").size()==15&&raw.at("covariance").size()==15&&raw.at("cdf_at_truth").size()==15&&raw.at("cdf_left_at_truth").size()==15,"comparison summary dimensions invalid");
    for(size_t i=0;i<15;++i){contextRequire(raw.at("mean")[i].get<double>()==p.mean[i],"comparison source mean disagrees with complete records");contextRequire(raw.at("covariance")[i].size()==15,"comparison source covariance row dimension invalid");for(size_t j=0;j<15;++j)contextRequire(raw.at("covariance")[i][j].get<double>()==p.covariance[i][j],"comparison source covariance disagrees with complete records");contextRequire(raw.at("cdf_at_truth")[i].get<double>()==p.cdf(i,out.truth[i])&&raw.at("cdf_left_at_truth")[i].get<double>()==p.cdf(i,out.truth[i],false),"comparison source CDF disagrees with complete records");}
    contextRequire(raw.at("label_probability")==nlohmann::json(p.label_probability)&&raw.at("node_probability")==nlohmann::json(p.node_probability),"comparison label/node summary mismatch");
    return out;
}
inline nlohmann::json reconstructedCoverage(const CollapsedRunRecords& source,const nlohmann::json& names,uint64_t seed) {
    using json=nlohmann::json;const auto d=blockCoverageDiagnostic(source.posterior,source.truth,seed);
    contextRequire(d.computed&&names.is_array()&&names.size()==15,"coverage reconstruction unavailable");json axes=json::array();
    for(size_t i=0;i<15;++i){const auto& a=d.axes[i];axes.push_back({{"name",names[i]},{"truth",a.truth},{"lower_025",a.lower},{"upper_975",a.upper},{"covered",a.covered},
        {"cdf_left",a.left},{"cdf_right",a.right},{"pit_uniform",a.randomizer},{"randomized_pit",a.pit},{"left_metric",contextMetric(a.left_metric)},{"right_metric",contextMetric(a.right_metric)},
        {"pit_metric",contextMetric(a.pit_metric)},{"tail_screen_diagnostic",a.tail_screen}});}
    return {{"schema_version",1},{"computed",true},{"reason",d.reason},{"axes",axes},{"joint_bonferroni_covered",d.joint_bonferroni_covered},
        {"joint_axes",{0,1,2,3,6}},{"joint_marginal_tail_probability",.005},{"pit_rng_seed",std::to_string(seed^0x733A02F99C1421ULL)},
        {"batch_SE_multiplier_diagnostic_not_bound",3},{"MC_error_or_coverage_qualified",false}};
}
inline nlohmann::json auditCollapsedRun(const nlohmann::json& raw) {
    const auto source=validatedCollapsedRecords(raw);
    const auto expected=nlohmann::json::parse(reconstructedCoverage(source,raw.at("state_names"),contextUnsigned(raw.at("seed"))).dump());
    contextRequire(raw.at("coverage_diagnostic")==expected,"coverage/quantile/PIT report disagrees with all retained records");
    return {{"schema_version",1},{"case","complete_collapsed_uncertainty_audit"},{"computed",true},{"chains",source.posterior.chains.size()},
        {"retained_states",source.posterior.chains.size()*source.posterior.chains[0].size()},{"audited_axes",15},{"summary_covariance_cdf_quantile_PIT_events_reconstructed",true},
        {"new_sampling_draws",0},{"PIT_randomizer_reconstructed_not_redrawn",true},{"mixing_qualified",false},{"confidence_qualified",false},{"control_qualified",false},{"deadline_qualified",false}};
}
inline nlohmann::json compareCollapsedRuns(const nlohmann::json& a,const nlohmann::json& b) {
    using json=nlohmann::json;
    for(const char* key:{"steps","seed","profile","stimulus_fnv1a64","packet_ids","temperature_target","chains","draws_per_chain","warmup_per_chain","temperature_ladder","state_names"})contextRequire(a.at(key)==b.at(key),"comparison source models/cohorts/budgets differ");
    contextRequire(contextMask(a.at("chain_seed_override"))!=contextMask(b.at("chain_seed_override")),"same sampling root is not an independent-stream repeat");
    contextRequire(a.at("state_names").is_array()&&a.at("state_names").size()==15&&a.at("node_probability").size()==b.at("node_probability").size(),"comparison state/node model dimensions differ");
    const auto x=validatedCollapsedRecords(a),y=validatedCollapsedRecords(b);contextRequire(x.truth==y.truth,"comparison truth values differ");
    auto records=x.posterior.chains;records.insert(records.end(),y.posterior.chains.begin(),y.posterior.chains.end());const auto p=summarizeBlocks(std::move(records),x.posterior.node_probability.size(),x.posterior.label_probability.size());contextRequire(p.computed,"complete combined comparison failed");
    const auto standardized=[](double delta,double first,double second){const double se=std::hypot(first,second);return se>0?json(delta/se):(delta==0?json(0):json(nullptr));};
    json axes=json::array(),covariance=json::array(),labels=json::array(),nodes=json::array();
    for(size_t i=0;i<15;++i){axes.push_back({{"axis",i},{"name",a.at("state_names")[i]},{"first_mean",x.posterior.mean[i]},{"second_mean",y.posterior.mean[i]},{"mean_difference_over_combined_batch_SE",standardized(y.posterior.mean[i]-x.posterior.mean[i],x.posterior.mean_diagnostics[i].batch_mc_se,y.posterior.mean_diagnostics[i].batch_mc_se)},
        {"pooled_mean",p.mean[i]},{"pooled_mean_metric",contextMetric(p.mean_diagnostics[i])},{"pooled_cdf_at_truth",p.cdf(i,x.truth[i])},{"pooled_cdf_metric",contextMetric(p.cdfDiagnostic(i,x.truth[i]))},
        {"cdf_at_truth_difference",y.posterior.cdf(i,x.truth[i])-x.posterior.cdf(i,x.truth[i])},{"cdf_difference_over_combined_batch_SE",standardized(y.posterior.cdf(i,x.truth[i])-x.posterior.cdf(i,x.truth[i]),x.posterior.cdfDiagnostic(i,x.truth[i]).batch_mc_se,y.posterior.cdfDiagnostic(i,x.truth[i]).batch_mc_se)}});
        for(size_t j=0;j<=i;++j)covariance.push_back({{"axes",{i,j}},{"pooled_covariance",p.covariance[i][j]},{"pooled_metric",contextMetric(p.covariance_diagnostics[i][j])},{"difference_over_combined_batch_SE",standardized(y.posterior.covariance[i][j]-x.posterior.covariance[i][j],x.posterior.covariance_diagnostics[i][j].batch_mc_se,y.posterior.covariance_diagnostics[i][j].batch_mc_se)}});
    }
    for(size_t i=0;i<p.label_probability.size();++i)labels.push_back({{"packet_id",a.at("packet_ids")[i]},{"pooled_probability",p.label_probability[i]},{"pooled_metric",contextMetric(p.label_diagnostics[i])},{"difference_over_combined_batch_SE",standardized(y.posterior.label_probability[i]-x.posterior.label_probability[i],x.posterior.label_diagnostics[i].batch_mc_se,y.posterior.label_diagnostics[i].batch_mc_se)}});
    for(size_t i=0;i<p.node_probability.size();++i)nodes.push_back({{"node",i},{"pooled_probability",p.node_probability[i]},{"pooled_metric",contextMetric(p.node_diagnostics[i])},{"difference_over_combined_batch_SE",standardized(y.posterior.node_probability[i]-x.posterior.node_probability[i],x.posterior.node_diagnostics[i].batch_mc_se,y.posterior.node_diagnostics[i].batch_mc_se)}});
    return {{"schema_version",1},{"case","complete_collapsed_chain_comparison"},{"computed",true},{"source_roots",{a.at("chain_seed_override"),b.at("chain_seed_override")}},{"combined_chains",p.chains.size()},{"draws_per_chain",p.chains[0].size()},
        {"retained_states",p.chains.size()*p.chains[0].size()},{"axes",axes},{"covariance",covariance},{"labels",labels},{"nodes",nodes},{"new_random_draws",0},{"new_truth_histories",0},
        {"interpretation","All complete chains, equal weights. Distinct roots alone do not certify stream separation; audit expanded RNG roles separately. Rhat and batch SE are descriptive, not exact equivalence, convergence or calibrated uncertainty certificates."},
        {"mixing_qualified",false},{"confidence_qualified",false},{"physical_qualified",false},{"control_qualified",false},{"deadline_qualified",false}};
}
}
