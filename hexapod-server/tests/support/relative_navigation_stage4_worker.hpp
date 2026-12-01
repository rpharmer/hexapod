#pragma once
#include "relative_navigation_shadow_shape_preserving.hpp"
#include "relative_navigation_stage3_cost.hpp"
#include <algorithm>
#include <array>
#include <fstream>
#include <string>
#include <tuple>

namespace test_local::relative_navigation::conditional_likelihood {
// Stage-4 worker-integration contracts. Opens only after Stage 3 cost pass.
// Pass requires: authority isolation, cost-qualified method hosted in the
// observation-only shadow-worker processor, Stage-2/3 retention, no production
// promotion. Numerical hosting ≠ production trust.
struct Stage4WorkerGates {
    bool require_approximate_uncertified{true};
    bool require_confidence_unqualified{true};
    bool require_control_unqualified{true};
    bool forbid_production_promotion{true};
    bool require_cost_method_hosted_in_shadow_worker{true};
    double max_whole_request_wall_s{600.0}; // Stage-3 retention
    double max_mean_reference_sd{0.25};     // Stage-2 retention
    double max_truth_cdf_difference{0.05};
    double max_log_evidence_nat{0.1};
};

struct Stage4HostedHistory {
    std::string id;
    bool hosted{};
    bool authority_ok{};
    bool wall_pass{};
    double host_total_seconds{};
    std::string model_reason;
};

struct Stage4WorkerResult {
    bool harness_valid{};
    bool stage4_passed{};
    bool hostability_blocker{};
    bool authority_isolation_ok{};
    bool stage2_retention_ok{};
    bool stage3_retention_ok{};
    bool method_hosted_in_shadow_worker{};
    bool production_promotion{false};
    std::string reason{"not_run"};
    std::string cost_qualified_method;
    std::vector<Stage4HostedHistory> hosted_histories;
    double max_host_wall_s{};
    size_t host_invocations{};
};

inline ShapeSobolGrid loadShapeSobolGrid(const std::string& path){
    std::ifstream in(path);if(!in)return ShapeSobolGrid(nlohmann::json::object());
    nlohmann::json raw;in>>raw;return ShapeSobolGrid(raw);
}

// Host sobol2048_shape_preserving inside ShadowShapePreservingProcessor for the
// four frozen Stage-2 frame-4 seeds; re-check Stage-2/3 gates unchanged.
inline Stage4WorkerResult scoreStage4WorkerIntegration(
        const std::string& sobol_grid_path,
        const std::string& mixture_report_path,
        const std::string& shape_report_path,
        const Stage4WorkerGates& gates=Stage4WorkerGates{}){
    Stage4WorkerResult out;
    out.cost_qualified_method=kSobol2048ShapePreservingMethod;
    out.production_promotion=false;

    if(!sha256FileMatches(sobol_grid_path,kShapeSobolGridSha256)){
        out.reason="sobol_grid_digest_mismatch";return out;}
    auto grid=loadShapeSobolGrid(sobol_grid_path);
    if(!grid.valid){out.reason="sobol_grid_invalid";return out;}

    // Stage-2/3 retention: same frozen sobol2048 substitute under unchanged gates.
    const Stage3CostGates cost_gates{};
    auto cost=scoreStage3OriginalInnovationCost(mixture_report_path,shape_report_path,cost_gates);
    out.stage2_retention_ok=cost.sobol_stage2_retention_all;
    out.stage3_retention_ok=cost.sobol_wall_all_pass&&
        cost.sobol_max_whole_request_s<=gates.max_whole_request_wall_s&&
        cost.cost_qualified_method==kSobol2048ShapePreservingMethod;

    const std::array<std::tuple<const char*,shared_coverage::Profile,uint64_t>,4> frozen{{
        {"h0-drift-f4",shared_coverage::Profile::StochasticDrift,3059804497880928695ULL},
        {"h1-drift-f4",shared_coverage::Profile::StochasticDrift,3857211082905273336ULL},
        {"h2-missing-f4",shared_coverage::Profile::StochasticDriftGaps,14873335523508836115ULL},
        {"h3-missing-f4",shared_coverage::Profile::StochasticDriftGaps,13924334524659650695ULL},
    }};

    bool all_hosted=true;bool all_authority=true;bool all_wall=true;out.max_host_wall_s=0;
    for(const auto& [id,profile,seed]:frozen){
        auto fixture=shared_coverage::generate(4,seed,profile);
        ShadowShapePreservingProcessor<> processor(grid);
        ShadowWorker<>::Processed last;
        // Chronological shadow-worker admission: plan → predict → observe.
        // Host clock must cover delayed arrival_us on missing-profile histories.
        for(unsigned i=1;i<=4;++i){
            const uint64_t host=std::max(shared_coverage::time(i),fixture.records[i-1].packet.arrival_us);
            if(i%2==1){
                const auto plan=shared_coverage::plan(i+1<=4?i+1:i);
                last=processor.process(shadowPlan(plan),host,{});
                if(!last.accepted){all_hosted=false;break;}
            }
            last=processor.process(shadowPrediction(shared_coverage::nominal(i)),host,{});
            if(!last.accepted){all_hosted=false;break;}
            last=processor.process(shadowObservation(fixture.records[i-1]),host,{});
            if(!last.accepted){all_hosted=false;break;}
        }
        Stage4HostedHistory row;row.id=id;
        row.hosted=processor.methodHostedInShadowWorker()&&last.computed&&
            std::string(last.value.model_reason.data())==kSobol2048ShapePreservingMethod;
        row.authority_ok=last.value.approximate_uncertified&&!last.value.confidence_qualified&&
            !last.value.control_qualified&&!last.value.event_error_certificate_available;
        row.host_total_seconds=processor.lastHostResult().total_seconds;
        row.wall_pass=std::isfinite(row.host_total_seconds)&&row.host_total_seconds<=gates.max_whole_request_wall_s;
        row.model_reason=last.value.model_reason.data();
        if(!row.hosted)all_hosted=false;
        if(!row.authority_ok)all_authority=false;
        if(!row.wall_pass)all_wall=false;
        out.max_host_wall_s=std::max(out.max_host_wall_s,row.host_total_seconds);
        out.host_invocations+=processor.hostInvocations();
        out.hosted_histories.push_back(std::move(row));
    }

    out.method_hosted_in_shadow_worker=all_hosted&&out.host_invocations>=4;
    out.authority_isolation_ok=all_authority&&gates.require_approximate_uncertified&&
        gates.require_confidence_unqualified&&gates.require_control_unqualified&&
        gates.forbid_production_promotion&&!out.production_promotion;
    out.hostability_blocker=gates.require_cost_method_hosted_in_shadow_worker&&!out.method_hosted_in_shadow_worker;
    out.harness_valid=out.hosted_histories.size()==4&&cost.harness_valid;

    if(!out.harness_valid){out.stage4_passed=false;out.reason="stage4_harness_invalid";return out;}
    if(out.hostability_blocker){out.stage4_passed=false;
        out.reason="stage4_blocked_cost_qualified_method_not_hosted_in_shadow_worker";return out;}
    if(!out.authority_isolation_ok){out.stage4_passed=false;out.reason="stage4_authority_isolation_failed";return out;}
    if(!out.stage2_retention_ok){out.stage4_passed=false;out.reason="stage4_stage2_retention_failed";return out;}
    if(!out.stage3_retention_ok||!all_wall){out.stage4_passed=false;out.reason="stage4_stage3_wall_retention_failed";return out;}
    out.stage4_passed=true;
    out.reason="stage4_passed_sobol2048_hosted_in_shadow_worker_without_authority_leak";
    return out;
}
}
