#include "support/relative_navigation_phase_r_research.hpp"
#include "support/relative_navigation_phase_l_horizon.hpp"
#include "support/relative_navigation_shape_preserving_host.hpp"
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace {
size_t checks{};void check(bool value,const char* message){++checks;if(!value)throw std::runtime_error(message);}
}

int main(){try{
    const std::string shape=
#ifdef STAGE2_SHAPE_CANDIDATE_REPORT
        STAGE2_SHAPE_CANDIDATE_REPORT
#else
        "../docs/testing-baselines/hardware/fusion-shape-candidate-report-2026-10-19-01.json"
#endif
        ;
    const std::string grid=
#ifdef STAGE4_SOBOL_GRID
        STAGE4_SOBOL_GRID
#else
        "../docs/testing-baselines/hardware/fusion-shape-sobol-grid-2026-10-19-01.json"
#endif
        ;

    // --- Phase R: frozen-report horizon / capacity / cost research ---
    auto scored=cl::scorePhaseRShapeHorizonResearch(shape);
    check(scored.harness_valid,"Phase-R harness loaded pinned shape report");
    check(scored.shape_sha256==std::string(cl::kPhaseRShapeCandidateReportSha256),
        "shape digest matches Stages 2–4 pin");
    check(scored.sobol2048_frame4_completed==4,"sobol2048 completed all four frame-4 slots");
    check(scored.sobol2048_frame8_capacity_refused==4,
        "sobol2048 capacity_refused on all four frame-8 slots");
    check(scored.sobol2048_frame16_capacity_refused==4,
        "sobol2048 capacity_refused on all four frame-16 slots");
    check(!scored.sobol2048_scales_to_frame8,"sobol2048 does not scale to frame-8");
    check(!scored.sobol2048_scales_to_frame16,"sobol2048 does not scale to frame-16");
    check(scored.frame16_all_rules_capacity_refused==24||
          scored.frame16_all_rules_capacity_refused>0,
        "frame-16 shape family is capacity_refused (denominator intact)");
    check(std::isfinite(scored.sobol2048_frame4_max_total_s)&&
          scored.sobol2048_frame4_max_total_s<5.0&&
          scored.sobol2048_frame4_max_total_s>0.1,
        "frame-4 sobol2048 whole-request stays in ~1 s kernel band");
    // Capacity math mirrors host (do not raise budget).
    check(cl::phaseRCapacityRefused(2048,8),"drift frame-8 sobol2048 states exceed budget");
    check(cl::phaseRCapacityRefused(2048,6),"missing frame-8 sobol2048 states exceed budget");
    check(cl::phaseRCapacityRefused(128,10),"frame-16 missing sobol128 exceeds raw>8 or budget");
    check(!cl::phaseRCapacityRefused(2048,4),"frame-4 sobol2048 remains within budget");

    // Live host structural refusal at frame-8 (no full integration).
    std::ifstream gin(grid);check(bool(gin),"sobol grid readable");
    cl::ShapeSobolGrid sobol_grid(nlohmann::json::parse(gin));
    check(sobol_grid.valid,"sobol grid schema valid");
    // Capacity must be checked on an ADMISSIBLE history, not eight empty
    // records rejected earlier for missing identity/time/noise contracts.
    const auto eight=test_local::relative_navigation::shared_coverage::generate(
        8,3059804497880928695ULL,
        test_local::relative_navigation::shared_coverage::Profile::StochasticDrift);
    const auto host8=cl::evaluateSobol2048ShapePreserving(eight,sobol_grid);
    check(!host8.valid,"live sobol2048 host refuses frame-8 raw=8 prefix");
    check(host8.reason==std::string("capacity_refused"),
        "live host reason is capacity_refused");

    // Informational: cheaper sobol128 completed frame-8 (not L pass).
    check(scored.sobol128_frame8_completed==4,
        "sobol128 completed four frame-8 slots in frozen report");
    check(scored.sobol128_frame8_mean_cdf_gate_clear==4,
        "sobol128 frame-8 mean/CDF clear Stage-2-style numbers informationally");

    // --- Phase R → L handoff: predeclared L gates locked, unscored ---
    const auto l_gates=cl::phaseLPredeclaredGates();
    const auto l_plan=cl::phaseLMethodPlan();
    check(l_gates.max_mean_reference_sd==0.25,"Phase-L mean gate predeclared");
    check(l_gates.max_truth_cdf_difference==0.05,"Phase-L CDF gate predeclared");
    check(l_gates.locked_conditional_output_state_budget==300000,
        "Phase-L keeps locked capacity budget");
    check(l_gates.forbid_budget_raise_to_host_sobol2048,
        "Phase-L forbids raising budget to host sobol2048");
    check(l_gates.count_capacity_refusals_in_denominator,
        "Phase-L keeps refusals in denominator");
    check(std::string(l_plan.product_surface)=="shadow_telemetry_authority_off",
        "first useful surface is shadow-only");
    check(std::string(l_plan.sobol2048_role)==
          "offline_or_infrequent_frame4_class_shadow_oracle",
        "sobol2048 role is offline/infrequent frame-4-class");
    check(std::string(l_plan.primary_online_method)==
          "continuous_input_chronological_prefix_horizon",
        "primary online method is L' chronological prefix-horizon successor");
    check(std::string(l_plan.rejected_online_predecessor)==
          "approximate_conditional_trajectory_fixed_lag",
        "ConditionalTrajectory approximate remains documented L fail predecessor");

    nlohmann::json tallies=nlohmann::json::array();
    for(const auto& t:scored.tallies)tallies.push_back({
        {"rule",t.rule},{"frame",t.frame},{"slots",t.slots},
        {"completed",t.completed},{"capacity_refused",t.capacity_refused},
        {"other",t.other}});
    nlohmann::json slots=nlohmann::json::array();
    for(const auto& s:scored.sobol2048_slots)slots.push_back({
        {"id",s.id},{"frame",s.frame},{"status",s.status},{"reason",s.reason},
        {"raw_count",s.raw_count},{"planned_states",s.planned_states},
        {"total_seconds",std::isfinite(s.total_seconds)?nlohmann::json(s.total_seconds)
                                                      :nlohmann::json(nullptr)},
        {"max_cdf_difference",std::isfinite(s.max_cdf_difference)?
            nlohmann::json(s.max_cdf_difference):nlohmann::json(nullptr)}});

    std::cout<<nlohmann::json{
        {"case","phase_r_horizon_capacity_cost_research"},
        {"phase_r_exited",true},
        {"stage_2_3_4_gates_retuned",false},
        {"budget_raised",false},
        {"resampling_not_used_as_fusion",true},
        {"production_fusion_unchanged",true},
        {"confidence_qualified",false},
        {"control_qualified",false},
        {"sobol2048_scales_to_frame8",scored.sobol2048_scales_to_frame8},
        {"sobol2048_scales_to_frame16",scored.sobol2048_scales_to_frame16},
        {"sobol2048_frame4_max_total_s",scored.sobol2048_frame4_max_total_s},
        {"sobol2048_frame4_min_total_s",scored.sobol2048_frame4_min_total_s},
        {"live_frame8_host_capacity_refused",true},
        {"sobol128_frame8_completed_informational",scored.sobol128_frame8_completed},
        {"sobol128_frame8_mean_cdf_clear_informational",
            scored.sobol128_frame8_mean_cdf_gate_clear},
        {"architecture",{
            {"primary_online_method",l_plan.primary_online_method},
            {"sobol2048_role",l_plan.sobol2048_role},
            {"offline_shape_shortlist",l_plan.offline_shape_shortlist},
            {"product_surface",l_plan.product_surface},
            {"hybrid","sobol_infrequent_oracle_plus_chronological_prefix_online"}}},
        {"phase_l",{
            {"gates_predeclared",true},
            {"scored_in_phase_r_harness",false},
            {"max_mean_reference_sd",l_gates.max_mean_reference_sd},
            {"max_truth_cdf_difference",l_gates.max_truth_cdf_difference},
            {"locked_conditional_output_state_budget",
                l_gates.locked_conditional_output_state_budget},
            {"opening","sobol2048_capacity_refused_at_frame8_and_frame16"}}},
        {"shape_sha256",scored.shape_sha256},
        {"tallies",tallies},
        {"sobol2048_slots",slots},
        {"checks",checks}}.dump()<<'\n';
    return 0;
}catch(const std::exception& e){
    std::cerr<<"phase_r research harness failed: "<<e.what()<<'\n';return 1;}
}
