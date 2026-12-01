#pragma once
#include "relative_navigation_prediction_update_identity.hpp"
#include <cmath>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace test_local::relative_navigation::conditional_likelihood {
// Phase-L long-horizon qualification — PREDECLARED gates locked at Phase-R
// exit (2026-10-19) BEFORE the Phase-L scored cohort was frozen/scored.
// Do not retune after seeing L results. Do not rewrite Stage-2 frame-4
// digests/gates. Do not raise the 300000 capacity budget. Not production.
//
// Opening condition (from Phase R):
//   sobol2048_shape_preserving is capacity_refused at all four frame-8 and
//   all four frame-16 fault-history slots under the locked 300000-state
//   budget. Phase L therefore opens with a documented method change.
struct PhaseLHorizonGates {
    double max_mean_reference_sd{0.25};
    double max_truth_cdf_difference{0.05};
    double max_log_evidence_nat{0.1};
    bool require_evidence_when_oracle_available{true};
    bool count_capacity_refusals_in_denominator{true};
    uint64_t locked_conditional_output_state_budget{300000};
    bool forbid_budget_raise_to_host_sobol2048{true};
};

struct PhaseLMethodPlan {
    const char* offline_shape_shortlist{"sobol128_then_sobol512_where_capacity_allows"};
    // L' successor after ConditionalTrajectory approximate_fixed_lag missed
    // locked mean/CDF gates (dropped scenario continuous-input errors).
    // Knot retention equals the scored prefix (8 or 16); sobol budget unchanged.
    const char* primary_online_method{"continuous_input_chronological_prefix_horizon"};
    const char* rejected_online_predecessor{"approximate_conditional_trajectory_fixed_lag"};
    const char* sobol2048_role{"offline_or_infrequent_frame4_class_shadow_oracle"};
    const char* product_surface{"shadow_telemetry_authority_off"};
};

// Frozen Phase-L' cohort report (2026-10-19-02): L' online method
// continuous_input_chronological_prefix_horizon. Digest pinned before
// pass/fail assertions. Predecessor report 2026-10-19-01 retained for audit.
inline constexpr const char* kPhaseLHorizonReportSha256=
    "cf65ab4cb7f20d84b2d9b0dc0d978d1097b408585798b8c51de13226e763057a";
inline constexpr const char* kPhaseLHorizonReportRel=
    "docs/testing-baselines/hardware/fusion-phase-l-horizon-report-2026-10-19-02.json";
inline constexpr const char* kPhaseLHorizonReportSha256Predecessor=
    "67ece5eb78a86c39d6f0e6f852593d60642f62824bed4337eb121cf38b584058";

struct PhaseLSlotScore {
    std::string id;
    std::string track;
    int frame{};
    std::string rule;
    std::string status;
    bool in_denominator{true};
    bool accuracy_applicable{};
    bool mean_pass{};
    bool cdf_pass{};
    bool evidence_pass{true};
    bool slot_pass{};
    double max_mean_reference_sd{NAN};
    double max_cdf_difference{NAN};
};

struct PhaseLHorizonResult {
    bool harness_valid{};
    bool phase_l_scored{};
    bool offline_frame8_pass{};
    bool approximate_frame8_pass{};
    bool offline_frame16_pass{};
    bool approximate_frame16_pass{};
    bool frame16_method_change_documented{};
    bool phase_l_passed{};
    std::string reason{"not_run"};
    std::string report_sha256{kPhaseLHorizonReportSha256};
    PhaseLHorizonGates gates{};
    size_t denominator{};
    size_t capacity_refused{};
    size_t completed{};
    size_t accuracy_failures{};
    std::vector<PhaseLSlotScore> slots;
};

inline PhaseLHorizonGates phaseLPredeclaredGates(){return PhaseLHorizonGates{};}
inline PhaseLMethodPlan phaseLMethodPlan(){return PhaseLMethodPlan{};}

inline std::string phaseLJsonString(const nlohmann::json& j,const char* key){
    if(!j.contains(key)||j[key].is_null())return {};
    if(j[key].is_string())return j[key].get<std::string>();
    return {};
}

// Score the frozen Phase-L report under predeclared gates. Capacity refusals
// remain in the denominator. Evidence is required only when an oracle was
// declared available on the slot.
inline PhaseLHorizonResult scorePhaseLHorizonReport(const std::string& report_path,
        const PhaseLHorizonGates& gates=PhaseLHorizonGates{}){
    PhaseLHorizonResult out;out.gates=gates;out.report_sha256=kPhaseLHorizonReportSha256;
    out.phase_l_scored=true;
    if(!sha256FileMatches(report_path,kPhaseLHorizonReportSha256)){
        out.reason="phase_l_horizon_report_digest_mismatch";return out;}
    std::ifstream in(report_path);if(!in){out.reason="phase_l_horizon_report_unreadable";return out;}
    nlohmann::json report;in>>report;
    if(report.value("case","")!="phase_l_horizon_hybrid_c_cohort"||
       !report.contains("requests")||!report["requests"].is_array()){
        out.reason="phase_l_horizon_report_schema_invalid";return out;}
    if(report.value("budget_raised",true)||report.value("capacity_budget_locked",0ULL)!=
       gates.locked_conditional_output_state_budget){
        out.reason="phase_l_capacity_budget_tampered";return out;}
    if(report.value("confidence_qualified",true)||report.value("control_qualified",true)){
        out.reason="phase_l_authority_leak_in_report";return out;}

    out.denominator=report.value("denominator",0);
    size_t offline_f8_denom=0,offline_f8_pass=0;
    size_t approx_f8_denom=0,approx_f8_pass=0;
    size_t offline_f16_denom=0,offline_f16_pass=0;
    size_t approx_f16_denom=0,approx_f16_pass=0;
    bool budget_ok=true;

    for(const auto& r:report["requests"]){
        PhaseLSlotScore s;
        s.id=phaseLJsonString(r,"id");
        s.track=phaseLJsonString(r,"track");
        s.frame=r.value("frame",0);
        s.rule=phaseLJsonString(r,"rule");
        s.status=phaseLJsonString(r,"status");
        s.in_denominator=gates.count_capacity_refusals_in_denominator;
        if(s.status=="capacity_refused"){
            ++out.capacity_refused;
            const unsigned raw=r.value("raw_count",0U);
            const uint64_t states=r.value("planned_conditional_output_states",0ULL);
            const bool justified=raw>8||states>gates.locked_conditional_output_state_budget;
            s.slot_pass=justified;
            if(!justified)budget_ok=false;
        }else if(s.status=="completed"){
            ++out.completed;
            s.accuracy_applicable=true;
            if(r.contains("maximum_abs_mean_over_reference_SD")&&
               !r["maximum_abs_mean_over_reference_SD"].is_null())
                s.max_mean_reference_sd=r["maximum_abs_mean_over_reference_SD"].get<double>();
            if(r.contains("maximum_CDF_difference")&&!r["maximum_CDF_difference"].is_null())
                s.max_cdf_difference=r["maximum_CDF_difference"].get<double>();
            s.mean_pass=std::isfinite(s.max_mean_reference_sd)&&
                s.max_mean_reference_sd<=gates.max_mean_reference_sd;
            s.cdf_pass=std::isfinite(s.max_cdf_difference)&&
                s.max_cdf_difference<=gates.max_truth_cdf_difference;
            const bool oracle=r.value("evidence_oracle_available",false);
            if(gates.require_evidence_when_oracle_available&&oracle){
                double ev=NAN;
                if(r.contains("log_evidence_difference_from_oracle")&&
                   !r["log_evidence_difference_from_oracle"].is_null())
                    ev=std::abs(r["log_evidence_difference_from_oracle"].get<double>());
                s.evidence_pass=std::isfinite(ev)&&ev<=gates.max_log_evidence_nat;
            }
            s.slot_pass=s.mean_pass&&s.cdf_pass&&s.evidence_pass;
            if(!s.slot_pass)++out.accuracy_failures;
            // Offline shape completions must keep CDF probes valid.
            if(s.track=="offline_shape_shortlist"&&!r.value("CDF_probes_valid",false)){
                s.slot_pass=false;++out.accuracy_failures;
            }
        }else{
            s.slot_pass=false;++out.accuracy_failures;
        }

        if(s.frame==8&&s.track=="offline_shape_shortlist"){
            ++offline_f8_denom;if(s.slot_pass)++offline_f8_pass;
        }else if(s.frame==8&&s.track=="approximate_online_shortlist"){
            ++approx_f8_denom;if(s.slot_pass)++approx_f8_pass;
        }else if(s.frame==16&&s.track=="offline_shape_shortlist"){
            ++offline_f16_denom;if(s.slot_pass)++offline_f16_pass;
        }else if(s.frame==16&&s.track=="approximate_online_shortlist"){
            ++approx_f16_denom;if(s.slot_pass)++approx_f16_pass;
        }
        out.slots.push_back(std::move(s));
    }

    out.offline_frame8_pass=offline_f8_denom==8&&offline_f8_pass==8;
    out.approximate_frame8_pass=approx_f8_denom==4&&approx_f8_pass==4;
    // Frame-16 offline shortlist is expected capacity_refused under locked budget.
    const bool offline_f16_all_refused=offline_f16_denom==8&&out.capacity_refused>=8;
    out.offline_frame16_pass=false; // not an accuracy pass when refused
    out.approximate_frame16_pass=approx_f16_denom==4&&approx_f16_pass==4;
    out.frame16_method_change_documented=offline_f16_all_refused; // successor = approximate track

    out.harness_valid=budget_ok&&out.denominator==24&&out.slots.size()==24&&
        offline_f8_denom==8&&approx_f8_denom==4&&offline_f16_denom==8&&approx_f16_denom==4;
    // Full Phase-L exit: frame-8 offline AND approximate pass; frame-16 either
    // approximate pass or (documented offline refusal AND approximate pass).
    out.phase_l_passed=out.harness_valid&&out.offline_frame8_pass&&
        out.approximate_frame8_pass&&
        (out.approximate_frame16_pass||
         (out.frame16_method_change_documented&&out.approximate_frame16_pass));
    if(!out.harness_valid)out.reason="phase_l_harness_invalid_or_budget_tamper";
    else if(out.phase_l_passed)out.reason="phase_l_passed_hybrid_c_long_horizon";
    else if(out.offline_frame8_pass&&!out.approximate_frame8_pass)
        out.reason="phase_l_failed_approximate_frame8_accuracy";
    else if(!out.offline_frame8_pass)
        out.reason="phase_l_failed_offline_frame8_shortlist";
    else if(!out.approximate_frame16_pass)
        out.reason="phase_l_failed_approximate_frame16_accuracy";
    else out.reason="phase_l_failed";
    return out;
}
}
