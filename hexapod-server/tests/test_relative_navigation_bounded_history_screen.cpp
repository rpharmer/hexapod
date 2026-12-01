#include "support/relative_navigation_bounded_history.hpp"
#include "support/relative_navigation_chain_comparison.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
size_t checks{};
void check(bool pass,const std::string& what){++checks;if(!pass)throw std::runtime_error(what);}
void gateFreezeContracts(){
    check(std::string(cl::BoundedKnotSummaryScreen::name)=="bounded_knot_summary_ieks_fault_v1","frozen estimator name");
    check(std::string(cl::BoundedKnotSummaryScreen::predecessor)=="bounded_knot_summary","predecessor recorded");
    check(cl::BoundedKnotSummaryScreen::mean_over_reference_SD==.25,"mean gate frozen at 0.25");
    check(cl::BoundedKnotSummaryScreen::truth_CDF==.05,"CDF gate frozen at 0.05");
    check(cl::BoundedKnotSummaryScreen::deadline_seconds==.05,"deadline frozen at 50 ms");
    check(cl::BoundedKnotSummaryScreen::max_newton_steps==4,"newton budget frozen");
    check(cl::BoundedKnotSummaryScreen::refine_supports==false,"causal supports frozen for cost");
}
json scoreSource(const json& raw){
    const auto fixture=cl::matchedCandidateFixture(raw);
    const auto reference=cl::validatedCollapsedRecords(raw);
    auto scored=cl::scoreBoundedKnotSummary(fixture,reference.posterior,reference.truth);
    json axes=json::array();
    if(scored.computed&&scored.posterior.computed){
        for(size_t a=0;a<15;++a){
            const double delta=scored.posterior.mean[a]-reference.posterior.mean[a];
            const double variance=reference.posterior.covariance[a][a];
            const double scaled=variance>0?std::abs(delta)/std::sqrt(variance):(delta==0?0:INFINITY);
            axes.push_back({{"axis",sc::names[a]},
                {"mean_difference_over_reference_SD",scaled},
                {"candidate_cdf_left_at_truth",scored.posterior.cdf(a,reference.truth[a],false)},
                {"candidate_cdf_at_truth",scored.posterior.cdf(a,reference.truth[a])},
                {"reference_cdf_left_at_truth",reference.posterior.cdf(a,reference.truth[a],false)},
                {"reference_cdf_at_truth",reference.posterior.cdf(a,reference.truth[a])}});
        }
    }
    return {{"schema_version",1},{"case","bounded_knot_summary_ieks_fault_v1_development_screen"},
        {"estimator",cl::BoundedKnotSummaryScreen::name},{"predecessor",cl::BoundedKnotSummaryScreen::predecessor},
        {"computed",scored.computed},{"reason",scored.reason},
        {"steps",fixture.records.size()},{"seed",raw.at("seed")},{"profile",raw.at("profile")},
        {"nodes",scored.nodes},{"kept",scored.kept},{"retired",scored.retired},
        {"newton_steps",scored.newton_steps},{"fault_components",scored.fault_components},
        {"maximum_mean_difference_over_reference_SD",scored.computed?json(scored.maximum_mean_difference_over_reference_SD):json(nullptr)},
        {"maximum_truth_CDF_difference",scored.computed?json(scored.maximum_truth_CDF_difference):json(nullptr)},
        {"unchanged_mean_CDF_screen_pass",scored.unchanged_mean_CDF_screen_pass},
        {"seconds",scored.seconds},{"deadline_wall_clock_achieved",scored.deadline_wall_clock_achieved},
        {"gates",{{"mean_over_reference_SD",cl::BoundedKnotSummaryScreen::mean_over_reference_SD},
            {"truth_CDF",cl::BoundedKnotSummaryScreen::truth_CDF},
            {"deadline_seconds",cl::BoundedKnotSummaryScreen::deadline_seconds}}},
        {"method_freeze",{{"max_newton_steps",cl::BoundedKnotSummaryScreen::max_newton_steps},
            {"newton_step_tol",cl::BoundedKnotSummaryScreen::newton_step_tol},
            {"refine_supports",cl::BoundedKnotSummaryScreen::refine_supports},
            {"label_components",json::array({"good","fault"})}}},
        {"axes",axes},{"exact_mixture",scored.exact_mixture},{"approximate_uncertified",true},
        {"MAP_exported_as_posterior",true},{"confidence_qualified",false},{"control_qualified",false},
        {"held_out_opened",false},{"development_screen_passed",scored.unchanged_mean_CDF_screen_pass}};
}
json runManifest(const json& manifest,const std::string& output_dir){
    check(manifest.at("schema_version")==1&&manifest.at("request_count")==24,"locked 24-request screen");
    check(manifest.at("gates").at("mean_over_reference_SD")==.25&&manifest.at("gates").at("truth_CDF")==.05,"manifest gates unchanged");
    json outcomes=json::array();size_t completed=0,passes=0,deadline_hits=0;
    double worst_mean=0,worst_cdf=0,worst_seconds=0;
    for(const auto& request:manifest.at("requests")){
        const std::string key=request.at("key");
        std::ifstream source(request.at("source").get<std::string>());
        check(bool(source),"source readable: "+key);
        json raw;source>>raw;
        json score;
        try{score=scoreSource(raw);}catch(const std::exception& e){score={{"computed",false},{"reason",e.what()},{"unchanged_mean_CDF_screen_pass",false},{"deadline_wall_clock_achieved",false},{"seconds",nullptr}};}
        const bool ok=score.value("computed",false);completed+=ok;
        const bool pass=score.value("unchanged_mean_CDF_screen_pass",false);passes+=pass;
        const bool deadline=score.value("deadline_wall_clock_achieved",false);deadline_hits+=deadline;
        if(ok&&!score["maximum_mean_difference_over_reference_SD"].is_null())
            worst_mean=std::max(worst_mean,score["maximum_mean_difference_over_reference_SD"].get<double>());
        if(ok&&!score["maximum_truth_CDF_difference"].is_null())
            worst_cdf=std::max(worst_cdf,score["maximum_truth_CDF_difference"].get<double>());
        if(ok&&!score["seconds"].is_null())worst_seconds=std::max(worst_seconds,score["seconds"].get<double>());
        json outcome{{"key",key},{"status",ok?"completed":"failed"},{"passed",pass},{"deadline_wall_clock_achieved",deadline},{"score",score}};
        outcomes.push_back(outcome);
        if(!output_dir.empty()){
            std::ofstream file(output_dir+"/"+key+".outcome.json");
            check(bool(file),"write outcome "+key);
            file<<outcome.dump(2)<<'\n';
        }
        auto or_null=[&](const char* field)->json{
            return score.contains(field)&&!score.at(field).is_null()?score.at(field):json(nullptr);};
        std::cout<<json{{"key",key},{"passed",pass},{"deadline_wall_clock_achieved",deadline},
            {"maximum_mean_difference_over_reference_SD",or_null("maximum_mean_difference_over_reference_SD")},
            {"maximum_truth_CDF_difference",or_null("maximum_truth_CDF_difference")},
            {"seconds",or_null("seconds")}}.dump()<<'\n';
    }
    return {{"schema_version",1},{"experiment","bounded_knot_summary_ieks_fault_v1-development-screen-01"},
        {"estimator",cl::BoundedKnotSummaryScreen::name},{"predecessor",cl::BoundedKnotSummaryScreen::predecessor},
        {"requests",24},{"completed",completed},{"passes",passes},
        {"deadline_wall_clock_hits",deadline_hits},{"worst_mean_over_reference_SD",worst_mean},
        {"worst_truth_CDF_difference",worst_cdf},{"worst_seconds",worst_seconds},
        {"gates",manifest.at("gates")},{"deadline_seconds",cl::BoundedKnotSummaryScreen::deadline_seconds},
        {"development_screen_passed",passes==24&&completed==24},
        {"deadline_wall_clock_achieved",deadline_hits==24&&completed==24},
        {"held_out_opened",false},{"confidence_qualified",false},{"control_qualified",false},
        {"outcomes",outcomes}};
}
}
int main(int argc,char** argv){try{
    if(argc==1){
        gateFreezeContracts();
        // Smoke: one synthetic fixture scores without claiming a screen pass.
        const auto fixture=sc::generate(4,991701,sc::Profile::StochasticDrift);
        const auto est=cl::estimateBoundedKnotSummary(fixture);
        check(est.computed&&est.nodes==6,"six-node bounded summary builds");
        check(!est.exact_mixture&&est.approximate_uncertified,"approximation labels retained");
        std::cout<<json{{"case","bounded_knot_summary_screen_contracts"},{"checks",checks},{"passed",true},
            {"estimator",cl::BoundedKnotSummaryScreen::name},{"smoke_seconds",est.seconds},
            {"smoke_deadline_wall_clock_achieved",est.deadline_wall_clock_achieved},
            {"development_screen_passed",false},{"held_out_opened",false}}.dump()<<'\n';
        return 0;
    }
    check(argc==5&&std::string(argv[1])=="--manifest"&&std::string(argv[3])=="--output",
        "usage: --manifest exact-nodes-manifest.json --output /var/tmp/dir");
    std::ifstream manifest_file(argv[2]);check(bool(manifest_file),"manifest unreadable");
    json manifest;manifest_file>>manifest;
    const std::string output=argv[4];
    check(!output.empty(),"output required");
    {
        std::error_code ec;std::filesystem::create_directories(output,ec);
        check(!ec,"create output directory");
    }
    const auto report=runManifest(manifest,output);
    std::ofstream file(output+"/report.json");check(bool(file),"write report");file<<report.dump(2)<<'\n';
    std::cout<<json{{"case","bounded_knot_summary_development_screen_report"},
        {"passes",report.at("passes")},{"completed",report.at("completed")},
        {"worst_mean_over_reference_SD",report.at("worst_mean_over_reference_SD")},
        {"worst_truth_CDF_difference",report.at("worst_truth_CDF_difference")},
        {"worst_seconds",report.at("worst_seconds")},
        {"deadline_wall_clock_hits",report.at("deadline_wall_clock_hits")},
        {"development_screen_passed",report.at("development_screen_passed")},
        {"deadline_wall_clock_achieved",report.at("deadline_wall_clock_achieved")},
        {"held_out_opened",false},{"output",output}}.dump()<<'\n';
    return report.at("completed")==24?0:1;
}catch(const std::exception& e){std::cerr<<"bounded history screen: "<<e.what()<<" after "<<checks<<" checks\n";return 1;}}
