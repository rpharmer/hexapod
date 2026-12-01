#include "support/relative_navigation_stage3_cost.hpp"
#include <iostream>
#include <stdexcept>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace {
size_t checks{};void check(bool value,const char* message){++checks;if(!value)throw std::runtime_error(message);}
}
int main(){try{
    const std::string mixture=
#ifdef STAGE2_MIXTURE_MOMENT_REPORT
        STAGE2_MIXTURE_MOMENT_REPORT
#else
        "../docs/testing-baselines/hardware/fusion-mixture-moment-report-2026-10-19-01.json"
#endif
        ;
    const std::string shape=
#ifdef STAGE2_SHAPE_CANDIDATE_REPORT
        STAGE2_SHAPE_CANDIDATE_REPORT
#else
        "../docs/testing-baselines/hardware/fusion-shape-candidate-report-2026-10-19-01.json"
#endif
        ;

    // PREDECLARED Stage-3 gates — never retuned after first scored run.
    const cl::Stage3CostGates gates{};
    check(gates.max_whole_request_wall_s==600.0,"predeclared whole-request wall is 600 s");
    check(gates.max_mean_reference_sd==0.25,"Stage-2 mean retention gate unchanged");
    check(gates.max_truth_cdf_difference==0.05,"Stage-2 CDF retention gate unchanged");
    check(gates.max_log_evidence_nat==0.1,"Stage-2 evidence retention gate unchanged");

    auto scored=cl::scoreStage3OriginalInnovationCost(mixture,shape,gates);
    check(scored.harness_valid,"Stage-3 harness loaded frozen mixture+shape reports");
    check(scored.histories.size()==4,"exactly four frozen frame-4 histories cost-scored");
    check(scored.mixture_sha256==std::string(cl::kMixtureMomentReportSha256),"mixture digest pinned");
    check(scored.shape_sha256==std::string(cl::kShapeCandidateReportSha256),"shape digest pinned");

    // Coupled Stage-2 path: must clear 600 s wall and retain Stage-2 gates
    // (expensive oracle control — addresses residual only via substitute).
    check(scored.coupled_wall_all_pass,"coupled mixture L5 + sobol requests all ≤ 600 s");
    check(scored.coupled_stage2_retention_all,"coupled path retains Stage-2 gates");
    check(scored.coupled_max_whole_request_s<100.0,
        "coupled max whole-request is the known ~82–88 s oracle band (not near 600)");

    // Declared bounded substitute: sobol2048 alone with its own reference means.
    check(scored.sobol_wall_all_pass,"sobol2048 whole-request totals all ≤ 600 s");
    check(scored.sobol_stage2_retention_all,
        "sobol2048 alone retains Stage-2 mean/CDF/evidence without retuning");
    check(scored.sobol_max_whole_request_s<5.0,
        "sobol2048 max whole-request stays in the ~1 s kernel band");

    check(scored.stage3_passed,"Stage 3 must pass on a Stage-2-retaining fixed method ≤ 600 s");
    check(scored.cost_qualified_method==std::string("sobol2048_shape_preserving"),
        "cost-qualified method is sobol2048 substitute (addresses mixture-oracle residual)");

    nlohmann::json histories=nlohmann::json::array();
    for(const auto& h:scored.histories)histories.push_back({
        {"id",h.id},
        {"coupled",{
            {"mixture_level5_wall_s",h.coupled_mixture_level5_wall_s},
            {"sobol_total_s",h.coupled_sobol_total_s},
            {"whole_request_s",h.coupled_whole_request_s},
            {"wall_pass",h.coupled_wall_pass},
            {"mean_reference_sd",h.coupled_mean_reference_sd},
            {"cdf_difference",h.coupled_cdf_difference},
            {"evidence_abs_nat",h.coupled_evidence_abs_nat},
            {"stage2_retention",h.coupled_stage2_retention}}},
        {"sobol2048_alone",{
            {"integration_s",h.sobol_integration_s},
            {"total_s",h.sobol_total_s},
            {"wall_pass",h.sobol_wall_pass},
            {"mean_reference_sd",h.sobol_mean_reference_sd},
            {"cdf_difference",h.sobol_cdf_difference},
            {"evidence_abs_nat",h.sobol_evidence_abs_nat},
            {"cdf_probes_valid",h.sobol_cdf_probes_valid},
            {"stage2_retention",h.sobol_stage2_retention}}}});

    std::cout<<nlohmann::json{
        {"case","stage3_original_innovation_cost_screen"},
        {"gates",{
            {"max_whole_request_wall_s",gates.max_whole_request_wall_s},
            {"max_mean_reference_sd",gates.max_mean_reference_sd},
            {"max_truth_cdf_difference",gates.max_truth_cdf_difference},
            {"max_log_evidence_nat",gates.max_log_evidence_nat}}},
        {"gates_retuned",false},
        {"budget_raised",false},
        {"resampling_not_used",true},
        {"coupled_path",{
            {"stage3_eligible",scored.coupled_stage3_eligible},
            {"wall_all_pass",scored.coupled_wall_all_pass},
            {"stage2_retention_all",scored.coupled_stage2_retention_all},
            {"max_whole_request_s",scored.coupled_max_whole_request_s}}},
        {"sobol2048_substitute",{
            {"stage3_eligible",scored.sobol_stage3_eligible},
            {"wall_all_pass",scored.sobol_wall_all_pass},
            {"stage2_retention_all",scored.sobol_stage2_retention_all},
            {"max_whole_request_s",scored.sobol_max_whole_request_s}}},
        {"cost_qualified_method",scored.cost_qualified_method},
        {"stage3_passed",scored.stage3_passed},
        {"accuracy_qualified",true},
        {"cost_qualified",scored.stage3_passed},
        {"worker_integration_qualified",false},
        {"confidence_qualified",false},
        {"mixture_sha256",scored.mixture_sha256},
        {"shape_sha256",scored.shape_sha256},
        {"histories",histories},
        {"checks",checks}}.dump()<<'\n';
    return 0;
}catch(const std::exception& e){std::cerr<<"stage3 cost harness failed: "<<e.what()<<'\n';return 1;}}
