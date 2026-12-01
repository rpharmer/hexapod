#pragma once
#include "relative_navigation_prediction_update_identity.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE Stage-3 cost harness only. Scores the fixed Stage-2-passing
// original-innovation / shape-preserving family under PREDECLARED gates.
// Gates must not be retuned after reading timings. Cost without Stage-2
// retention is fail. Not Stage 4, not production.
struct Stage3CostGates {
    // Predeclared 2026-10-19 with Stage-3 opening — do not edit after first scored run.
    double max_whole_request_wall_s{600.0};
    double max_mean_reference_sd{0.25};      // Stage-2 retention (unchanged)
    double max_truth_cdf_difference{0.05};   // Stage-2 retention (unchanged)
    double max_log_evidence_nat{0.1};        // Stage-2 retention (unchanged)
};

struct Stage3HistoryCost {
    std::string id;
    // Coupled Stage-2 path (mixture L5 means + sobol2048 CDF/evidence).
    double coupled_mixture_level5_wall_s{};
    double coupled_sobol_total_s{};
    double coupled_whole_request_s{}; // max(mixture L5, sobol total); both must finish
    bool coupled_wall_pass{};
    double coupled_mean_reference_sd{};
    double coupled_cdf_difference{};
    double coupled_evidence_abs_nat{};
    bool coupled_stage2_retention{};
    // Declared bounded substitute: sobol2048 alone (means from versus_reference).
    double sobol_integration_s{};
    double sobol_total_s{};
    bool sobol_wall_pass{};
    double sobol_mean_reference_sd{};
    double sobol_cdf_difference{};
    double sobol_evidence_abs_nat{};
    bool sobol_cdf_probes_valid{};
    bool sobol_stage2_retention{};
};

struct Stage3CostResult {
    bool harness_valid{};
    bool stage3_passed{};
    std::string reason{"not_run"};
    std::string mixture_sha256;
    std::string shape_sha256;
    Stage3CostGates gates{};
    std::vector<Stage3HistoryCost> histories;
    // Coupled path (Stage-2-wired method) under 600 s + Stage-2 retention.
    bool coupled_wall_all_pass{};
    bool coupled_stage2_retention_all{};
    bool coupled_stage3_eligible{};
    double coupled_max_whole_request_s{};
    // Bounded sobol2048 substitute (addresses residual oracle cost).
    bool sobol_wall_all_pass{};
    bool sobol_stage2_retention_all{};
    bool sobol_stage3_eligible{};
    double sobol_max_whole_request_s{};
    // Method selected for Stage-3 pass (must be fixed + Stage-2 retaining).
    std::string cost_qualified_method{"none"};
};

// Score frozen same-binary frame-4 whole-request timings + Stage-2 retention
// for (1) the coupled Stage-2 path and (2) the declared sobol2048 substitute.
inline Stage3CostResult scoreStage3OriginalInnovationCost(
        const std::string& mixture_report_path,const std::string& shape_report_path,
        const Stage3CostGates& gates=Stage3CostGates{}){
    Stage3CostResult out;out.gates=gates;
    out.mixture_sha256=kMixtureMomentReportSha256;out.shape_sha256=kShapeCandidateReportSha256;
    if(!sha256FileMatches(mixture_report_path,kMixtureMomentReportSha256)){
        out.reason="mixture_moment_report_digest_mismatch";return out;}
    if(!sha256FileMatches(shape_report_path,kShapeCandidateReportSha256)){
        out.reason="shape_candidate_report_digest_mismatch";return out;}
    std::ifstream min(mixture_report_path),sin(shape_report_path);
    if(!min||!sin){out.reason="stage3_reports_unreadable";return out;}
    nlohmann::json mixture,shape;min>>mixture;sin>>shape;

    struct MixRow {double mean_sd{};double level5_wall_s{};};
    std::map<std::string,MixRow> mix_by_stem;
    for(const auto& h:mixture.at("histories")){
        MixRow row;
        row.mean_sd=std::abs(h.at("original_vs_reference_mean_over_reference_SD").at("maximum").get<double>());
        bool found_l5=false;
        for(const auto& lv:h.at("levels")){
            if(lv.at("level").get<int>()==5){
                row.level5_wall_s=lv.at("wall_seconds").get<double>();found_l5=true;break;}
        }
        if(!found_l5){out.reason="mixture_missing_level5_wall";return out;}
        mix_by_stem[h.at("id").get<std::string>()]=row;
    }

    const std::array<std::pair<const char*,const char*>,4> map{{
        {"h0-drift-f4","h0-drift"},{"h1-drift-f4","h1-drift"},
        {"h2-missing-f4","h2-missing"},{"h3-missing-f4","h3-missing"}}};
    std::map<std::string,nlohmann::json> sobol;
    for(const auto& r:shape.at("requests")){
        if(r.value("frame",0)==4&&r.value("rule","")=="sobol2048"&&r.value("status","")=="completed")
            sobol[r.at("id").get<std::string>()]=r;
    }

    out.coupled_wall_all_pass=true;out.coupled_stage2_retention_all=true;
    out.sobol_wall_all_pass=true;out.sobol_stage2_retention_all=true;
    out.coupled_max_whole_request_s=0;out.sobol_max_whole_request_s=0;

    for(const auto& [f4_id,stem]:map){
        if(!mix_by_stem.count(stem)||!sobol.count(std::string(f4_id)+"-sobol2048")){
            out.reason=std::string("missing_stage3_artifact_")+f4_id;return out;}
        const auto& mix=mix_by_stem[stem];
        const auto& slot=sobol[std::string(f4_id)+"-sobol2048"];
        Stage3HistoryCost row;row.id=f4_id;

        row.coupled_mixture_level5_wall_s=mix.level5_wall_s;
        row.coupled_sobol_total_s=slot.at("total_seconds").get<double>();
        // Same-binary whole-request wall applies to each scored request; the
        // coupled Stage-2 path needs both requests. Gate the slower of the two
        // (mixture L5 dominates); both must also individually be ≤ wall.
        row.coupled_whole_request_s=std::max(row.coupled_mixture_level5_wall_s,row.coupled_sobol_total_s);
        row.coupled_wall_pass=std::isfinite(row.coupled_mixture_level5_wall_s)&&
            std::isfinite(row.coupled_sobol_total_s)&&
            row.coupled_mixture_level5_wall_s<=gates.max_whole_request_wall_s&&
            row.coupled_sobol_total_s<=gates.max_whole_request_wall_s;
        row.coupled_mean_reference_sd=mix.mean_sd;
        row.coupled_cdf_difference=std::abs(slot.at("maximum_CDF_difference").get<double>());
        row.coupled_evidence_abs_nat=std::abs(slot.at("log_evidence_difference_from_oracle").get<double>());
        const bool coupled_cdf_ok=slot.at("CDF_probes_valid").get<bool>()&&
            row.coupled_cdf_difference<=gates.max_truth_cdf_difference;
        row.coupled_stage2_retention=row.coupled_mean_reference_sd<=gates.max_mean_reference_sd&&
            coupled_cdf_ok&&row.coupled_evidence_abs_nat<=gates.max_log_evidence_nat;

        row.sobol_integration_s=slot.at("integration_seconds").get<double>();
        row.sobol_total_s=slot.at("total_seconds").get<double>();
        row.sobol_wall_pass=std::isfinite(row.sobol_total_s)&&row.sobol_total_s<=gates.max_whole_request_wall_s;
        row.sobol_mean_reference_sd=std::abs(
            slot.at("versus_reference").at("maximum_abs_mean_over_reference_SD").get<double>());
        row.sobol_cdf_difference=row.coupled_cdf_difference;
        row.sobol_evidence_abs_nat=row.coupled_evidence_abs_nat;
        row.sobol_cdf_probes_valid=slot.at("CDF_probes_valid").get<bool>();
        row.sobol_stage2_retention=row.sobol_mean_reference_sd<=gates.max_mean_reference_sd&&
            row.sobol_cdf_probes_valid&&row.sobol_cdf_difference<=gates.max_truth_cdf_difference&&
            row.sobol_evidence_abs_nat<=gates.max_log_evidence_nat;

        if(!row.coupled_wall_pass)out.coupled_wall_all_pass=false;
        if(!row.coupled_stage2_retention)out.coupled_stage2_retention_all=false;
        if(!row.sobol_wall_pass)out.sobol_wall_all_pass=false;
        if(!row.sobol_stage2_retention)out.sobol_stage2_retention_all=false;
        out.coupled_max_whole_request_s=std::max(out.coupled_max_whole_request_s,row.coupled_whole_request_s);
        out.sobol_max_whole_request_s=std::max(out.sobol_max_whole_request_s,row.sobol_total_s);
        out.histories.push_back(std::move(row));
    }

    out.harness_valid=out.histories.size()==4;
    out.coupled_stage3_eligible=out.harness_valid&&out.coupled_wall_all_pass&&out.coupled_stage2_retention_all;
    out.sobol_stage3_eligible=out.harness_valid&&out.sobol_wall_all_pass&&out.sobol_stage2_retention_all;
    // Prefer the declared bounded substitute when it retains Stage 2 — that
    // addresses the mixture-oracle residual without retuning Stage-2 gates.
    if(out.sobol_stage3_eligible){
        out.stage3_passed=true;out.cost_qualified_method="sobol2048_shape_preserving";
        out.reason="stage3_passed_sobol2048_retains_stage2_under_600s_wall";
    }else if(out.coupled_stage3_eligible){
        out.stage3_passed=true;out.cost_qualified_method="coupled_mixture_l5_plus_sobol2048";
        out.reason="stage3_passed_coupled_path_under_600s_wall_residual_oracle_cost_remains";
    }else{
        out.stage3_passed=false;out.cost_qualified_method="none";
        out.reason="stage3_failed_wall_or_stage2_retention";
    }
    return out;
}
}
