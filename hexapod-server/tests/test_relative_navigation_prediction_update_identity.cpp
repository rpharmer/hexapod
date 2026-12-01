#include "support/relative_navigation_prediction_update_identity.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace {
size_t checks{};void check(bool value,const char* message){++checks;if(!value)throw std::runtime_error(message);}
}
int main(){try{
    const std::string branch=
#ifdef STAGE2_BRANCH_STAGE_REPORT
        STAGE2_BRANCH_STAGE_REPORT
#else
        "../docs/testing-baselines/hardware/fusion-branch-stage-report-2026-10-19-01.json"
#endif
        ;
    auto identity=cl::verifyPredictionUpdateIdentity(branch);
    check(identity.valid,"prediction/update mean identity holds");
    check(identity.identities_checked==16,"four histories × four frames");
    check(identity.identity_failures==0,"zero identity failures");
    check(identity.report_sha256==std::string(cl::kBranchStageReportSha256),"branch-stage digest pinned");

    // Algebra: after = local + upstream (within closure_tol already checked).
    size_t frame4=0;
    for(const auto& row:identity.rows){
        check(row.identity_holds,"each stage row identity holds");
        check(std::abs(row.decomposition_closure_error_m)<=1e-15,"published closure term is zero");
        if(row.frame==4)++frame4;
    }
    check(frame4==4,"four frame-4 identity rows present");

    std::cout<<nlohmann::json{
        {"case","prediction_update_mean_identity"},
        {"valid",identity.valid},
        {"identities_checked",identity.identities_checked},
        {"identity_failures",identity.identity_failures},
        {"report_sha256",identity.report_sha256},
        {"algebra","candidate_minus_original = local_update + upstream_and_prior_shape"},
        {"checks",checks}}.dump()<<'\n';
    return 0;
}catch(const std::exception& e){
    std::cerr<<"prediction/update identity contracts failed: "<<e.what()<<'\n';return 1;}}
