#include "support/relative_navigation_phase_l_horizon.hpp"
#include <iostream>
#include <stdexcept>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace {
size_t checks{};void check(bool value,const char* message){++checks;if(!value)throw std::runtime_error(message);}
}

int main(){try{
    const std::string report=
#ifdef PHASE_L_HORIZON_REPORT
        PHASE_L_HORIZON_REPORT
#else
        "../docs/testing-baselines/hardware/fusion-phase-l-horizon-report-2026-10-19-02.json"
#endif
        ;

    // Gates locked at Phase-R exit — do not retune after reading L results.
    const auto gates=cl::phaseLPredeclaredGates();
    const auto plan=cl::phaseLMethodPlan();
    check(gates.max_mean_reference_sd==0.25,"Phase-L mean gate locked");
    check(gates.max_truth_cdf_difference==0.05,"Phase-L CDF gate locked");
    check(gates.locked_conditional_output_state_budget==300000,"capacity budget locked");
    check(gates.forbid_budget_raise_to_host_sobol2048,"budget raise forbidden");
    check(gates.count_capacity_refusals_in_denominator,"refusals stay in denominator");
    check(std::string(plan.primary_online_method)==
          "continuous_input_chronological_prefix_horizon",
        "L' online method is chronological prefix-horizon");

    auto scored=cl::scorePhaseLHorizonReport(report,gates);
    check(scored.harness_valid,"Phase-L harness loaded pinned cohort report");
    check(scored.phase_l_scored,"Phase L scored");
    check(scored.report_sha256==std::string(cl::kPhaseLHorizonReportSha256),
        "Phase-L report digest pinned");
    check(scored.denominator==24,"hybrid-C cohort denominator is 24");
    check(scored.gates.max_mean_reference_sd==0.25,"scored gates not retuned");

    // L' expectations: online f8 clears; f16 drift still fails under locked gates.
    check(scored.offline_frame8_pass,
        "offline sobol128/512 frame-8 shortlist clears predeclared gates where capacity allows");
    check(scored.frame16_method_change_documented,
        "frame-16 offline shortlist capacity-refused under locked budget (method change)");
    check(scored.approximate_frame8_pass,
        "L' chronological prefix-horizon clears frame-8 mean/CDF gates");
    check(!scored.approximate_frame16_pass,
        "L' chronological prefix-horizon still fails frame-16 mean/CDF on drift");
    check(!scored.phase_l_passed,"Phase L must not pass while frame-16 online fails");
    check(scored.reason==std::string("phase_l_failed_approximate_frame16_accuracy"),
        "failure reason names online frame-16 accuracy");

    nlohmann::json slots=nlohmann::json::array();
    for(const auto& s:scored.slots)slots.push_back({
        {"id",s.id},{"track",s.track},{"frame",s.frame},{"rule",s.rule},
        {"status",s.status},{"slot_pass",s.slot_pass},
        {"mean_pass",s.mean_pass},{"cdf_pass",s.cdf_pass},
        {"max_mean_reference_sd",std::isfinite(s.max_mean_reference_sd)?
            nlohmann::json(s.max_mean_reference_sd):nlohmann::json(nullptr)},
        {"max_cdf_difference",std::isfinite(s.max_cdf_difference)?
            nlohmann::json(s.max_cdf_difference):nlohmann::json(nullptr)}});

    std::cout<<nlohmann::json{
        {"case","phase_l_horizon_hybrid_c_screen"},
        {"phase_l_scored",true},
        {"phase_l_passed",scored.phase_l_passed},
        {"reason",scored.reason},
        {"gates_retuned",false},
        {"budget_raised",false},
        {"resampling_not_used_as_fusion",true},
        {"production_fusion_unchanged",true},
        {"confidence_qualified",false},
        {"control_qualified",false},
        {"offline_frame8_pass",scored.offline_frame8_pass},
        {"approximate_frame8_pass",scored.approximate_frame8_pass},
        {"offline_frame16_pass",scored.offline_frame16_pass},
        {"approximate_frame16_pass",scored.approximate_frame16_pass},
        {"frame16_method_change_documented",scored.frame16_method_change_documented},
        {"denominator",scored.denominator},
        {"completed",scored.completed},
        {"capacity_refused",scored.capacity_refused},
        {"accuracy_failures",scored.accuracy_failures},
        {"report_sha256",scored.report_sha256},
        {"gates",{
            {"max_mean_reference_sd",gates.max_mean_reference_sd},
            {"max_truth_cdf_difference",gates.max_truth_cdf_difference},
            {"locked_conditional_output_state_budget",
                gates.locked_conditional_output_state_budget}}},
        {"slots",slots},
        {"checks",checks}}.dump()<<'\n';
    return 0;
}catch(const std::exception& e){
    std::cerr<<"phase_l horizon harness failed: "<<e.what()<<'\n';return 1;}
}
