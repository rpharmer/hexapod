#pragma once
#include "relative_navigation_fault_context.hpp"
#include "relative_navigation_block_summary.hpp"
#include <nlohmann/json.hpp>
#include <charconv>
#include <stdexcept>

namespace test_local::relative_navigation::conditional_likelihood {
inline void contextRequire(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
inline uint64_t contextUnsigned(const nlohmann::json& value) {
    contextRequire(value.is_number_unsigned(),"context replay requires unsigned integer fields");return value.get<uint64_t>();
}
inline uint64_t contextMask(const nlohmann::json& value) {
    contextRequire(value.is_string(),"context replay requires decimal string masks/fingerprints");const auto text=value.get<std::string>();uint64_t mask=0;
    const auto parsed=std::from_chars(text.data(),text.data()+text.size(),mask);
    contextRequire(!text.empty()&&parsed.ec==std::errc{}&&parsed.ptr==text.data()+text.size(),"invalid context replay mask/fingerprint");return mask;
}
inline nlohmann::json contextMetric(const BlockMetric& m) {
    return {{"classical_split_rhat",m.split_rhat},{"split_rhat_finite",std::isfinite(m.split_rhat)},
        {"batch_mean_mc_se_diagnostic",m.batch_mc_se},{"batch_mean_ess_diagnostic",m.batch_ess},
        {"lag_one_correlation",m.lag_one},{"constant_estimator",m.constant}};
}
// Rebuild EVERY retained original-input state, never draw or update a chain.
// Any malformed/incomplete source invalidates the complete replay.
inline nlohmann::json replayFaultContext(const nlohmann::json& raw,
    const std::vector<BlockNode>& nodes,const std::vector<uint64_t>& ids,uint64_t fingerprint,bool joint_blocks=false) {
    using json=nlohmann::json;
    contextRequire(raw.at("schema_version")==1&&raw.at("case")=="original_collapsed_evidence_temperature_bridge"&&raw.at("computed")==true,"complete collapsed bridge source required");
    contextRequire(raw.at("temperature_target")=="pi(node)*phi(original_inputs)*p(labels|node)*Z_labels^beta*original_input_domain_indicator"&&raw.at("cold_only_posterior_samples")==true,"original collapsed target/cold phase required");
    contextRequire(raw.at("failures").is_array()&&raw.at("failures").empty(),"failed source cannot be replayed as complete");
    contextRequire(contextMask(raw.at("stimulus_fnv1a64"))==fingerprint,"context source stimulus mismatch");
    const auto chains=contextUnsigned(raw.at("chains")),draws=contextUnsigned(raw.at("draws_per_chain")),warmup=contextUnsigned(raw.at("warmup_per_chain"));
    contextRequire(chains>=2&&chains<=8&&draws>=64&&draws<=8192&&warmup<=8192&&!nodes.empty(),"context source dimensions out of contract");
    contextRequire(raw.at("packet_ids").is_array()&&raw.at("packet_ids").size()==ids.size(),"context packet dimension mismatch");
    for(size_t i=0;i<ids.size();++i)contextRequire(contextUnsigned(raw.at("packet_ids")[i])==ids[i],"context packet identity mismatch");
    const auto beta=raw.at("temperature_ladder").get<std::vector<double>>();
    contextRequire(beta.size()>=2&&beta.size()<=32&&beta.front()==1&&beta.back()==0,"context source ladder invalid");
    for(size_t i=0;i<beta.size();++i)contextRequire(std::isfinite(beta[i])&&(i==0||beta[i]<beta[i-1]),"context source ladder nonfinite/nonmonotone");
    contextRequire(raw.at("temperature_traces").is_array()&&raw.at("temperature_traces").size()==chains,"context chain count mismatch");
    using Series=std::vector<std::vector<double>>;
    std::vector<Series> probabilities(ids.size(),Series(chains)),indicators=probabilities,differences=probabilities;
    auto joint0=probabilities,joint2=probabilities;
    json traces=json::array(),summaries=json::array();double max_log_error=0,max_legacy_excess=0;uint64_t count=0;
    for(size_t c=0;c<chains;++c) {
        const auto& trace=raw.at("temperature_traces")[c];contextRequire(contextUnsigned(trace.at("chain"))==c,"context duplicate/reordered chain IDs");
        contextRequire(trace.at("rows").is_array()&&trace.at("rows").size()==warmup+draws,"context incomplete source trace");
        json rows=json::array();std::vector<std::vector<double>> by_node(nodes.size(),std::vector<double>(ids.size()));std::vector<uint64_t> node_count(nodes.size());
        for(size_t at=0;at<warmup+draws;++at) {
            const auto& row=trace.at("rows")[at];contextRequire(contextUnsigned(row.at("iteration"))==at&&row.at("retained").is_boolean()&&row.at("retained").get<bool>()==(at>=warmup),"context trace scan/retention mismatch");
            if(at<warmup)continue;
            const auto n=contextUnsigned(row.at("cold_node")),mask=contextMask(row.at("cold_labels"));contextRequire(n<nodes.size(),"context node out of range");
            const auto input=row.at("cold_input_innovations").get<std::vector<double>>();contextRequire(input.size()==nodes[n].input_dimension,"context innovation dimension mismatch");
            auto p=nodes[n].build(input);contextRequire(p.status==BlockPointStatus::Valid&&canonicalBlockPoint(p.point,ids),"context original point reconstruction failed");
            const auto state=row.at("cold_state").get<std::vector<double>>();contextRequire(state.size()==15,"context state dimension mismatch");
            for(size_t axis=0;axis<15;++axis){contextRequire(std::isfinite(state[axis]),"nonfinite context source state");if(axis>=6)contextRequire(state[axis]==p.point.baseline[axis],"context source input output mismatch");}
            MotionPrecision precision;contextRequire(precision.rebuild(p.point,nodes[n].faults,mask,true),"context evidence reconstruction failed");
            const auto logs=row.at("untempered_log_evidence_by_replica").get<std::vector<double>>();contextRequire(logs.size()==beta.size()&&std::isfinite(logs[0]),"context source log evidence invalid");
            const double error=std::abs(precision.log_likelihood-logs[0]);contextRequire(error<=1e-8*(1+std::abs(precision.log_likelihood)),"context source evidence mismatch");max_log_error=std::max(max_log_error,error);
            std::vector<double> prob;contextRequire(collapsedFaultProbabilities(p.point,nodes[n].faults,mask,1,prob),"context conditional probability failed");
            std::vector<double> block0,block2;
            if(joint_blocks){std::string why;double excess0=0,excess2=0;if(!collapsedFaultBlockProbabilities(p.point,nodes[n].faults,mask,1,4,0,block0,&why,&excess0)||!collapsedFaultBlockProbabilities(p.point,nodes[n].faults,mask,1,4,2,block2,&why,&excess2))throw std::runtime_error(why+" chain="+std::to_string(c)+" scan="+std::to_string(at));max_legacy_excess=std::max({max_legacy_excess,excess0,excess2});for(size_t bit=0;bit<ids.size();++bit){joint0[bit][c].push_back(block0[bit]);joint2[bit][c].push_back(block2[bit]);}}
            ++node_count[n];for(size_t bit=0;bit<ids.size();++bit){const double label=(mask>>bit)&1;probabilities[bit][c].push_back(prob[bit]);indicators[bit][c].push_back(label);differences[bit][c].push_back(label-prob[bit]);by_node[n][bit]+=prob[bit];}
            rows.push_back({{"iteration",at},{"node",n},{"labels",std::to_string(mask)},{"conditional_fault_probability",prob},{"conditional_motion_mean_and_input_context",state}});++count;
            if(joint_blocks){rows.back()["block4_stage0_fault_probability"]=block0;rows.back()["block4_stage2_fault_probability"]=block2;}
        }
        json chain=json::array();
        for(size_t bit=0;bit<ids.size();++bit) {
            auto ordered=probabilities[bit][c];std::sort(ordered.begin(),ordered.end());double mean=0,label=0;
            for(size_t at=0;at<draws;++at){mean+=probabilities[bit][c][at]/draws;label+=indicators[bit][c][at]/draws;}
            json groups=json::array();for(size_t n=0;n<nodes.size();++n)groups.push_back({{"node",n},{"count",node_count[n]},{"mean_probability",node_count[n]?json(by_node[n][bit]/node_count[n]):json(nullptr)}});
            chain.push_back({{"packet_id",ids[bit]},{"mean_conditional_probability",mean},{"sampled_occupancy",label},{"label_minus_probability_mean",label-mean},
                {"minimum",ordered.front()},{"q25",ordered[(draws-1)/4]},{"median",ordered[(draws-1)/2]},{"q75",ordered[3*(draws-1)/4]},{"maximum",ordered.back()},{"by_node",groups}});
        }
        traces.push_back({{"chain",c},{"rows",rows}});summaries.push_back({{"chain",c},{"packets",chain}});
    }
    json metrics=json::array();for(size_t bit=0;bit<ids.size();++bit){metrics.push_back({{"packet_id",ids[bit]},{"conditional_probability",contextMetric(blockMetric(probabilities[bit]))},{"sampled_indicator",contextMetric(blockMetric(indicators[bit]))},{"label_minus_probability",contextMetric(blockMetric(differences[bit]))}});if(joint_blocks){metrics.back()["block4_stage0_probability"]=contextMetric(blockMetric(joint0[bit]));metrics.back()["block4_stage2_probability"]=contextMetric(blockMetric(joint2[bit]));}}
    return {{"schema_version",1},{"case","collapsed_fault_context_replay"},{"source_stimulus_fnv1a64",std::to_string(fingerprint)},
        {"chains",chains},{"draws_per_chain",draws},{"replayed_states",count},{"packet_ids",ids},
        {"maximum_source_log_evidence_difference",max_log_error},{"summaries",summaries},{"packet_diagnostics",metrics},{"traces",traces},
        {"maximum_rejected_common_log_normalization_probability_excess",max_legacy_excess},
        {"conditioning","node_original_input_and_every_other_label; Gaussian_motion_integrated"},{"new_random_draws",0},{"new_truth_histories",0},
        {"joint_block_diagnostics",joint_blocks},{"computed",true},{"mixing_qualified",false},{"physical_qualified",false},{"control_qualified",false},{"deadline_qualified",false}};
}
}
