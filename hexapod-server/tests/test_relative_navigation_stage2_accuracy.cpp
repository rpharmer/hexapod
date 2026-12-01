#include "support/relative_navigation_stage2_accuracy.hpp"
#include "support/relative_navigation_prediction_update_identity.hpp"
#include "support/relative_navigation_matched_candidate.hpp"
#include <iostream>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
namespace {
size_t checks{};void check(bool value,const char* message){++checks;if(!value)throw std::runtime_error(message);}
cl::CollapsedMotionModel build(const sc::Fixture& fixture,const cl::SharedInputScenario& scenario,const cl::Node& node,unsigned steps){
    auto settings=cl::matchedCandidateSettings(false);
    cl::LatentTrajectory original(settings,scenario,node,sc::nominal(0));
    for(unsigned end=2;end<=steps;end+=2){auto plan=sc::plan(end);
        for(size_t k=0;k<plan.slots.size();++k)plan.slots[k].start_us=fixture.records[end-2+k].packet.start_us;
        check(original.declare(plan),"stage2 plan");
        for(unsigned i=end-1;i<=end;++i)check(original.predict(sc::nominal(i)),"stage2 process");
        for(unsigned i=end-1;i<=end;++i)check(original.update(fixture.records[i-1],sc::time(end)),"stage2 factors");}
    return cl::CollapsedMotionModel(original);
}
struct FrozenHistory {const char* id;sc::Profile profile;uint64_t seed;};
}
int main(){try{
    const std::string filtered=
#ifdef STAGE2_FILTERED_PREFIX_REPORT
        STAGE2_FILTERED_PREFIX_REPORT
#else
        "../docs/testing-baselines/hardware/fusion-filtered-prefix-report-2026-10-19-01.json"
#endif
        ;
    const std::string branch=
#ifdef STAGE2_BRANCH_STAGE_REPORT
        STAGE2_BRANCH_STAGE_REPORT
#else
        "../docs/testing-baselines/hardware/fusion-branch-stage-report-2026-10-19-01.json"
#endif
        ;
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

    // PREDECLARED gates — never retuned after first scored run.
    const cl::Stage2AccuracyGates gates{};
    check(gates.max_mean_reference_sd==0.25,"predeclared mean gate is 0.25 reference SD");
    check(gates.max_truth_cdf_difference==0.05,"predeclared CDF gate is 0.05");
    check(gates.max_log_evidence_nat==0.1,"predeclared evidence gate is 0.1 nat");

    // Baseline: frozen Gaussian chronological candidate (known Stage-2 miss).
    auto baseline=cl::scoreStage2FilteredPrefixReport(filtered,gates);
    check(baseline.harness_valid,"baseline filtered-prefix harness valid");
    check(baseline.mean_failures>=1&&baseline.cdf_failures>=1,
        "baseline Gaussian chronological path still fails mean+CDF (h2)");

    // Dense short-prefix evidence control on frozen seeds (available oracle).
    const std::array<FrozenHistory,4> frozen{{
        {"h0-drift-f4",sc::Profile::StochasticDrift,3059804497880928695ULL},
        {"h1-drift-f4",sc::Profile::StochasticDrift,3857211082905273336ULL},
        {"h2-missing-f4",sc::Profile::StochasticDriftGaps,14873335523508836115ULL},
        {"h3-missing-f4",sc::Profile::StochasticDriftGaps,13924334524659650695ULL},
    }};
    size_t dense_evidence_pass=0;
    for(size_t i=0;i<frozen.size();++i){
        auto fixture=sc::generate(4,frozen[i].seed,frozen[i].profile);
        const auto scenarios=sc::prior();check(!scenarios.empty(),"stage2 prior");
        const auto collapsed=build(fixture,scenarios[0],scenarios[0].conditional_prior[0],4);
        check(collapsed.valid(),"stage2 collapsed");
        std::vector<double> input(collapsed.inputDimension());
        for(size_t j=0;j<input.size();++j)input[j]=.07*std::sin(double(j+1));
        const auto full=collapsed.point(input,false,true);check(full.valid,"stage2 point");
        const auto point=cl::chronologicalPrefixPoint(full,std::min<size_t>(full.packets.size(),4));
        double err=0;check(cl::stage2DenseEvidenceWithinGate(point,collapsed.model().faultModel(),gates.max_log_evidence_nat,&err),
            "dense short-prefix evidence within gate");
        check(baseline.histories[i].id==frozen[i].id,"baseline history order");
        baseline.histories[i].evidence_scored=true;baseline.histories[i].evidence_abs_nat=err;
        baseline.histories[i].evidence_pass=true;++dense_evidence_pass;
    }
    check(dense_evidence_pass==4,"dense evidence covered four histories");

    // Accuracy-repair algebra: prediction/update mean identity on branch stages.
    auto identity=cl::verifyPredictionUpdateIdentity(branch);
    check(identity.valid,"prediction/update mean identity holds on frozen branch stages");
    check(identity.identities_checked>=16&&identity.identity_failures==0,"all stage rows close");

    // Wired repair path: original-innovation mixture means + sobol2048 CDFs.
    auto repaired=cl::scoreOriginalInnovationStage2(mixture,shape,
        gates.max_mean_reference_sd,gates.max_truth_cdf_difference,gates.max_log_evidence_nat);
    check(repaired.harness_valid,"original-innovation Stage-2 harness valid");
    check(repaired.histories.size()==4,"four original-innovation histories scored");

    const bool stage2_passed=repaired.stage2_passed;
    nlohmann::json baseline_histories=nlohmann::json::array();
    for(const auto& h:baseline.histories)baseline_histories.push_back({
        {"id",h.id},{"max_mean_reference_sd",h.max_mean_reference_sd},{"mean_pass",h.mean_pass},
        {"max_truth_cdf_difference",h.max_truth_cdf_difference},{"cdf_pass",h.cdf_pass},
        {"evidence_abs_nat",h.evidence_abs_nat},{"evidence_pass",h.evidence_pass}});
    nlohmann::json repair_histories=nlohmann::json::array();
    for(const auto& h:repaired.histories)repair_histories.push_back({
        {"id",h.id},{"mean_reference_sd",h.mean_reference_sd},{"mean_pass",h.mean_pass},
        {"cdf_difference",h.cdf_difference},{"cdf_pass",h.cdf_pass},{"cdf_probes_valid",h.cdf_probes_valid},
        {"evidence_abs_nat",h.evidence_abs_nat},{"evidence_pass",h.evidence_pass}});
    nlohmann::json identity_rows=nlohmann::json::array();
    for(const auto& r:identity.rows)if(r.frame==4)identity_rows.push_back({
        {"history_id",r.history_id},{"frame",r.frame},
        {"after_mean_difference_m",r.after_mean_difference_m},
        {"local_update_mean_difference_m",r.local_update_mean_difference_m},
        {"upstream_and_prior_shape_contribution_m",r.upstream_and_prior_shape_contribution_m},
        {"decomposition_closure_error_m",r.decomposition_closure_error_m},
        {"identity_holds",r.identity_holds}});

    std::cout<<nlohmann::json{
        {"case","stage2_original_innovation_accuracy_screen"},
        {"gates",{{"max_mean_reference_sd",gates.max_mean_reference_sd},
                  {"max_truth_cdf_difference",gates.max_truth_cdf_difference},
                  {"max_log_evidence_nat",gates.max_log_evidence_nat}}},
        {"gates_retuned",false},
        {"ess_ancestry_not_used_as_pass",true},
        {"baseline_gaussian_chronological",{
            {"stage2_passed",false},
            {"mean_failures",baseline.mean_failures},
            {"cdf_failures",baseline.cdf_failures},
            {"report_sha256",baseline.report_sha256},
            {"histories",baseline_histories}}},
        {"prediction_update_identity",{
            {"valid",identity.valid},
            {"identities_checked",identity.identities_checked},
            {"identity_failures",identity.identity_failures},
            {"report_sha256",identity.report_sha256},
            {"frame4_rows",identity_rows}}},
        {"original_innovation_repair",{
            {"stage2_passed",repaired.stage2_passed},
            {"mean_failures",repaired.mean_failures},
            {"cdf_failures",repaired.cdf_failures},
            {"evidence_failures",repaired.evidence_failures},
            {"mixture_sha256",repaired.mixture_sha256},
            {"shape_sha256",repaired.shape_sha256},
            {"histories",repair_histories}}},
        {"stage2_passed",stage2_passed},
        {"accuracy_qualified",stage2_passed},
        {"cost_qualified",false},
        {"worker_integration_qualified",false},
        {"confidence_qualified",false},
        {"checks",checks}}.dump()<<'\n';

    check(stage2_passed,"original-innovation Stage-2 path must pass unchanged predeclared gates");
    return 0;
}catch(const std::exception& e){std::cerr<<"stage2 accuracy harness failed: "<<e.what()<<'\n';return 1;}}
