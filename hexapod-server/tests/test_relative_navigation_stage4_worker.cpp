#include "support/relative_navigation_stage4_worker.hpp"
#include <iostream>
#include <stdexcept>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace {
size_t checks{};void check(bool value,const char* message){++checks;if(!value)throw std::runtime_error(message);}
void admissionContracts(const cl::ShapeSobolGrid& grid){
    namespace sc=test_local::relative_navigation::shared_coverage;
    const auto fixture=sc::generate(4,3059804497880928695ULL,sc::Profile::StochasticDrift);
    const auto run=[&](bool changed,bool reordered){
        cl::ShadowShapePreservingProcessor<> processor(grid);cl::ShadowWorker<>::Processed last;
        for(unsigned end=2;end<=4;end+=2){
            check(processor.process(cl::shadowPlan(sc::plan(end)),sc::time(end),{}).accepted,"declared worker capture");
            for(unsigned i=end-1;i<=end;++i){auto knot=sc::nominal(i);if(changed)knot.body_gyro.z+=.02;
                check(processor.process(cl::shadowPrediction(knot),sc::time(end),{}).accepted,"actual worker sensor prediction admitted");}
            for(unsigned i=0;i<2;++i){const unsigned at=reordered?end-1-i:end-2+i;
                last=processor.process(cl::shadowObservation(fixture.records[at]),sc::time(end),{});
                check(last.accepted,"out-of-order receipt canonicalized on capture times");
                const size_t invocations=processor.hostInvocations();
                const auto duplicate=processor.process(cl::shadowObservation(fixture.records[at]),sc::time(end),{});
                check(duplicate.accepted&&!duplicate.computed&&processor.hostInvocations()==invocations,"duplicate never repeats a host integration");
            }
        }
        check(last.computed&&processor.hostInvocations()==1,"complete short prefix hosted exactly once");
        return processor.lastHostResult();
    };
    const auto baseline=run(false,false),reordered=run(false,true),changed=run(true,false);
    check(baseline.mean==reordered.mean&&baseline.covariance==reordered.covariance&&baseline.log_evidence==reordered.log_evidence,
        "chronological result independent of receipt ordering and duplicates");
    check(std::abs(baseline.mean[0]-changed.mean[0])>1e-7,"prediction values affect result; nominal fixture substitution rejected");
    cl::ShadowShapePreservingProcessor<> invalid(grid);
    check(!invalid.process(cl::shadowPrediction(sc::nominal(1)),sc::time(1),{}).accepted,"unplanned predictions rejected");
    cl::ShadowShapePreservingProcessor<> incomplete(grid);
    check(incomplete.process(cl::shadowPlan(sc::plan(2)),sc::time(2),{}).accepted,"first plan admitted");
    check(!incomplete.process(cl::shadowPlan(sc::plan(4)),sc::time(4),{}).accepted,"incomplete planned prefix cannot be replaced");
    std::stop_source cancelled;cancelled.request_stop();
    cl::ShadowShapePreservingProcessor<> stopped(grid);
    check(!stopped.process(cl::shadowPlan(sc::plan(2)),sc::time(2),cancelled.get_token()).computed,"cancelled processing publishes no state");

    // Real queue/thread/publication boundary with a controlled monotonic clock.
    // This proves lifecycle/accounting, NOT real-time freshness under wall time.
    uint64_t now=sc::time(4);server_shadow::WorkerSettings settings;
    settings.clock={&now,[](void* p)noexcept{return *static_cast<uint64_t*>(p);}};
    cl::ShadowWorker<> worker(std::make_unique<cl::ShadowShapePreservingProcessor<>>(grid),settings);
    size_t submitted=0;
    const auto submit=[&](const auto& event,uint64_t host){
        check(worker.submit(event,host)==server_shadow::Submission::Accepted,"actual queue admits full event");++submitted;};
    for(unsigned end=2;end<=4;end+=2){
        submit(cl::shadowPlan(sc::plan(end)),sc::time(end));
        for(unsigned i=end-1;i<=end;++i)submit(cl::shadowPrediction(sc::nominal(i)),sc::time(end));
        for(unsigned i=end-1;i<=end;++i)submit(cl::shadowObservation(fixture.records[i-1]),sc::time(end));
    }
    cl::ShadowWorker<>::View view;
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(30);
    do{view=worker.trySnapshot();if(view.computed)break;std::this_thread::sleep_for(std::chrono::milliseconds(1));}
    while(std::chrono::steady_clock::now()<deadline);
    check(view.computed&&view.value.mean==std::array<double,6>{baseline.mean[0],baseline.mean[1],baseline.mean[2],baseline.mean[3],baseline.mean[4],baseline.mean[5]},"threaded host equals direct original-model host");
    check(!view.confidence_qualified&&!view.control_qualified&&!view.value.confidence_qualified&&!view.value.control_qualified,"thread publication retains authority fences");
    double node_mass=0;for(double p:view.value.gain_probability)node_mass+=p;
    check(std::abs(node_mass-1)<1e-10&&view.value.components>1&&view.value.gyro_sequence==sc::nominal(4).sequence,
        "worker metadata retains node mass, branch groups and actual gyro identity");
    const auto stats=worker.statistics();check(stats.processed==submitted&&stats.lost==0&&stats.exceptions==0,"real worker accounts for every event");
    worker.join();
}
}
int main(){try{
    const std::string grid=
#ifdef STAGE4_SOBOL_GRID
        STAGE4_SOBOL_GRID
#else
        "../docs/testing-baselines/hardware/fusion-shape-sobol-grid-2026-10-19-01.json"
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

    const cl::Stage4WorkerGates gates{};
    admissionContracts(cl::loadShapeSobolGrid(grid));
    check(gates.max_whole_request_wall_s==600.0,"Stage-3 wall retention is 600 s");
    check(gates.max_mean_reference_sd==0.25,"Stage-2 mean retention unchanged");
    check(gates.require_cost_method_hosted_in_shadow_worker,"hostability required");
    check(gates.forbid_production_promotion,"production promotion forbidden");

    auto scored=cl::scoreStage4WorkerIntegration(grid,mixture,shape,gates);
    check(scored.harness_valid,"Stage-4 harness valid");
    check(scored.method_hosted_in_shadow_worker,"sobol2048 hosted in shadow-worker processor");
    check(!scored.hostability_blocker,"hostability blocker cleared");
    check(scored.authority_isolation_ok,"authority isolation holds on hosted payloads");
    check(scored.stage2_retention_ok,"Stage-2 gates retained for sobol2048 method");
    check(scored.stage3_retention_ok,"Stage-3 ≤600 s retention holds");
    check(scored.max_host_wall_s<=gates.max_whole_request_wall_s,"live host wall ≤ 600 s");
    check(scored.host_invocations==4,"one host invocation per frozen history");
    check(!scored.production_promotion,"no production promotion");
    check(scored.stage4_passed,"Stage 4 must pass with hosted sobol2048");
    check(scored.cost_qualified_method==std::string(cl::kSobol2048ShapePreservingMethod),
        "cost-qualified method name matches Stage 3");

    nlohmann::json histories=nlohmann::json::array();
    for(const auto& h:scored.hosted_histories)histories.push_back({
        {"id",h.id},{"hosted",h.hosted},{"authority_ok",h.authority_ok},
        {"wall_pass",h.wall_pass},{"host_total_seconds",h.host_total_seconds},
        {"model_reason",h.model_reason}});

    std::cout<<nlohmann::json{
        {"case","stage4_worker_integration_screen"},
        {"gates",{
            {"require_approximate_uncertified",gates.require_approximate_uncertified},
            {"require_confidence_unqualified",gates.require_confidence_unqualified},
            {"require_control_unqualified",gates.require_control_unqualified},
            {"forbid_production_promotion",gates.forbid_production_promotion},
            {"require_cost_method_hosted_in_shadow_worker",gates.require_cost_method_hosted_in_shadow_worker},
            {"max_whole_request_wall_s",gates.max_whole_request_wall_s}}},
        {"gates_retuned",false},
        {"cost_qualified_method",scored.cost_qualified_method},
        {"method_hosted_in_shadow_worker",scored.method_hosted_in_shadow_worker},
        {"hostability_blocker",scored.hostability_blocker},
        {"authority_isolation_ok",scored.authority_isolation_ok},
        {"stage2_retention_ok",scored.stage2_retention_ok},
        {"stage3_retention_ok",scored.stage3_retention_ok},
        {"max_host_wall_s",scored.max_host_wall_s},
        {"host_invocations",scored.host_invocations},
        {"production_promotion",scored.production_promotion},
        {"stage4_passed",scored.stage4_passed},
        {"reason",scored.reason},
        {"accuracy_qualified",true},
        {"cost_qualified",true},
        {"worker_integration_qualified",scored.stage4_passed},
        {"confidence_qualified",false},
        {"control_qualified",false},
        {"campaign_stages_1_to_4_complete",scored.stage4_passed},
        {"production_fusion_unchanged",true},
        {"histories",histories},
        {"checks",checks}}.dump()<<'\n';
    return 0;
}catch(const std::exception& e){std::cerr<<"stage4 worker harness failed: "<<e.what()<<'\n';return 1;}}
