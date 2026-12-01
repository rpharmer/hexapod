#pragma once
#include "relative_navigation_prediction_update_identity.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE Phase-R research harness. Mines the FROZEN shape-candidate report
// (Stages 2–4 digest) for horizon/capacity/cost evidence. Does NOT retune
// Stage-2/3 gates. Does NOT claim Phase-L pass. Not production.
inline constexpr const char* kPhaseRShapeCandidateReportSha256=kShapeCandidateReportSha256;
inline constexpr uint64_t kPhaseRConditionalOutputStateBudget=300000;

struct PhaseRSlotSummary {
    std::string id;
    std::string history;
    int frame{};
    std::string rule;
    std::string status;
    std::string reason;
    unsigned raw_count{};
    uint64_t planned_states{};
    bool cdf_probes_valid{};
    double max_mean_reference_sd{NAN};
    double max_cdf_difference{NAN};
    double abs_log_evidence_nat{NAN};
    double total_seconds{NAN};
};

struct PhaseRHorizonRuleTally {
    std::string rule;
    int frame{};
    size_t slots{};
    size_t completed{};
    size_t capacity_refused{};
    size_t other{};
};

struct PhaseRResearchResult {
    bool harness_valid{};
    std::string reason{"not_run"};
    std::string shape_sha256{kPhaseRShapeCandidateReportSha256};
    // R1/R2: sobol2048 scaling under locked capacity budget.
    size_t sobol2048_frame4_completed{};
    size_t sobol2048_frame8_capacity_refused{};
    size_t sobol2048_frame16_capacity_refused{};
    bool sobol2048_scales_to_frame8{false};
    bool sobol2048_scales_to_frame16{false};
    // R3: whole-prefix cost profile from frozen frame-4 completions.
    double sobol2048_frame4_max_total_s{NAN};
    double sobol2048_frame4_min_total_s{NAN};
    // Informational cheaper-rule frame-8 completions (not Phase-L scoring).
    size_t sobol128_frame8_completed{};
    size_t sobol128_frame8_mean_cdf_gate_clear{}; // Stage-2-style numbers only
    size_t frame16_all_rules_capacity_refused{};
    std::vector<PhaseRHorizonRuleTally> tallies;
    std::vector<PhaseRSlotSummary> sobol2048_slots;
};

inline uint64_t phaseRPlannedStates(unsigned points_per_node,unsigned raw_retained){
    return 6ULL*uint64_t(points_per_node)*(1ULL<<raw_retained);
}
inline bool phaseRCapacityRefused(unsigned points_per_node,unsigned raw_retained){
    return raw_retained>8||phaseRPlannedStates(points_per_node,raw_retained)>kPhaseRConditionalOutputStateBudget;
}
inline std::string phaseRJsonString(const nlohmann::json& j,const char* key){
    if(!j.contains(key)||j[key].is_null())return {};
    if(j[key].is_string())return j[key].get<std::string>();
    return {};
}

// Score frozen shape-candidate report for Phase-R decisions. Report digest
// must match Stages 2–4 pin; gates/budgets are not raised.
inline PhaseRResearchResult scorePhaseRShapeHorizonResearch(const std::string& shape_report_path){
    PhaseRResearchResult out;
    out.shape_sha256=kPhaseRShapeCandidateReportSha256;
    if(!sha256FileMatches(shape_report_path,kPhaseRShapeCandidateReportSha256)){
        out.reason="shape_candidate_report_digest_mismatch";return out;}
    std::ifstream in(shape_report_path);if(!in){out.reason="shape_candidate_report_unreadable";return out;}
    nlohmann::json report;in>>report;
    if(!report.contains("requests")||!report["requests"].is_array()){
        out.reason="shape_candidate_report_missing_requests";return out;}

    const std::array<const char*,4> histories{
        "h0-drift","h1-drift","h2-missing","h3-missing"};
    auto matches_history=[&](const std::string& hist,const char* stem){
        return hist.rfind(stem,0)==0;
    };

    double max_total=-INFINITY,min_total=INFINITY;
    size_t frame16_refused=0,frame16_slots=0;
    for(const auto& r:report["requests"]){
        const int frame=r.value("frame",0);
        const std::string rule=phaseRJsonString(r,"rule");
        const std::string status=phaseRJsonString(r,"status");
        const std::string reason=phaseRJsonString(r,"reason");
        const unsigned raw=r.value("raw_count",0U);
        const uint64_t states=r.value("planned_conditional_output_states",0ULL);
        if(frame==16){
            ++frame16_slots;
            if(status=="capacity_refused")++frame16_refused;
        }
        if(rule=="sobol2048"&&(frame==4||frame==8||frame==16)){
            PhaseRSlotSummary s;
            s.id=phaseRJsonString(r,"id");s.history=phaseRJsonString(r,"history");
            s.frame=frame;s.rule=rule;s.status=status;s.reason=reason;
            s.raw_count=raw;s.planned_states=states;
            s.cdf_probes_valid=r.value("CDF_probes_valid",false);
            if(r.contains("versus_reference")&&r["versus_reference"].is_object())
                s.max_mean_reference_sd=r["versus_reference"].value(
                    "maximum_abs_mean_over_reference_SD",NAN);
            if(r.contains("maximum_CDF_difference")&&!r["maximum_CDF_difference"].is_null())
                s.max_cdf_difference=r["maximum_CDF_difference"].get<double>();
            if(r.contains("log_evidence_difference_from_oracle")&&
               !r["log_evidence_difference_from_oracle"].is_null())
                s.abs_log_evidence_nat=std::abs(
                    r["log_evidence_difference_from_oracle"].get<double>());
            if(r.contains("total_seconds")&&!r["total_seconds"].is_null())
                s.total_seconds=r["total_seconds"].get<double>();
            out.sobol2048_slots.push_back(s);
            if(frame==4&&status=="completed"){
                ++out.sobol2048_frame4_completed;
                if(std::isfinite(s.total_seconds)){
                    max_total=std::max(max_total,s.total_seconds);
                    min_total=std::min(min_total,s.total_seconds);
                }
            }
            if(frame==8&&status=="capacity_refused")++out.sobol2048_frame8_capacity_refused;
            if(frame==16&&status=="capacity_refused")++out.sobol2048_frame16_capacity_refused;
        }
        if(rule=="sobol128"&&frame==8&&status=="completed"){
            ++out.sobol128_frame8_completed;
            double mean=NAN,cdf=NAN;
            if(r.contains("versus_reference")&&r["versus_reference"].is_object())
                mean=r["versus_reference"].value("maximum_abs_mean_over_reference_SD",NAN);
            if(r.contains("maximum_CDF_difference")&&!r["maximum_CDF_difference"].is_null())
                cdf=r["maximum_CDF_difference"].get<double>();
            // Informational only — Stage-2-style numbers; not a Phase-L lock.
            if(std::isfinite(mean)&&std::isfinite(cdf)&&mean<=0.25&&cdf<=0.05)
                ++out.sobol128_frame8_mean_cdf_gate_clear;
        }
    }
    out.sobol2048_frame4_max_total_s=std::isfinite(max_total)?max_total:NAN;
    out.sobol2048_frame4_min_total_s=std::isfinite(min_total)?min_total:NAN;
    out.frame16_all_rules_capacity_refused=
        frame16_slots>0&&frame16_refused==frame16_slots?frame16_refused:0;
    // Four histories × sobol2048 at each longer horizon.
    out.sobol2048_scales_to_frame8=
        out.sobol2048_frame8_capacity_refused==0&&out.sobol2048_frame4_completed==4;
    out.sobol2048_scales_to_frame16=
        out.sobol2048_frame16_capacity_refused==0&&out.sobol2048_frame4_completed==4;

    // Compact tallies for sobol family at 4/8/16.
    for(int frame:{4,8,16})for(const char* rule:{"sobol128","sobol512","sobol2048"}){
        PhaseRHorizonRuleTally t;t.rule=rule;t.frame=frame;
        for(const auto& r:report["requests"]){
            if(r.value("frame",0)!=frame||phaseRJsonString(r,"rule")!=rule)continue;
            ++t.slots;
            const std::string st=r.value("status","");
            if(st=="completed")++t.completed;
            else if(st=="capacity_refused")++t.capacity_refused;
            else ++t.other;
        }
        if(t.slots)out.tallies.push_back(t);
    }

    // Require the four frozen history stems present for sobol2048 frame-4/8/16.
    size_t expected=0;
    for(int frame:{4,8,16})for(const char* stem:histories){
        bool found=false;
        for(const auto& s:out.sobol2048_slots)
            if(s.frame==frame&&matches_history(s.history,stem)){found=true;break;}
        if(found)++expected;
    }
    out.harness_valid=expected==12&&out.sobol2048_frame4_completed==4&&
        out.sobol2048_frame8_capacity_refused==4&&
        out.sobol2048_frame16_capacity_refused==4&&
        out.frame16_all_rules_capacity_refused>0;
    out.reason=out.harness_valid?
        "phase_r_horizon_capacity_cost_scored_from_frozen_shape_report":
        "phase_r_shape_report_incomplete_or_unexpected";
    return out;
}
}
