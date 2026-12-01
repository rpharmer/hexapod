#include "support/relative_navigation_matched_candidate.hpp"
#include "support/relative_navigation_chain_comparison.hpp"
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;

namespace {
// Research online candidates for Phase L''. Default outer=0 / ipls=0 keeps the
// scored L' method string. Sobol capacity budget unchanged.
inline constexpr const char* kPhaseLOnlineMethodIeks=
    "continuous_input_ieks_prefix_horizon";
inline constexpr const char* kPhaseLOnlineMethodIpls=
    "continuous_input_ipls_prefix_horizon";
inline constexpr const char* kPhaseLOnlineMethodRts=
    "continuous_input_rts_prefix_horizon";
inline constexpr unsigned kIeksOuterIterations=0;
inline constexpr double kIeksMeasurementLambda=0;
inline constexpr double kIeksPathBlend=1;

std::vector<double> mixtureJointMean(const cl::ContinuousInputTrajectory& bank){
    const auto& comps=bank.audit().components;
    if(comps.empty())return {};
    const size_t n=comps.front().mean.size();
    double peak=-std::numeric_limits<double>::infinity();
    for(const auto& c:comps)peak=std::max(peak,c.log_weight);
    std::vector<double> mean(n);double mass=0;
    for(const auto& c:comps){
        if(c.mean.size()!=n)return {};
        const double w=std::exp(c.log_weight-peak);mass+=w;
        for(size_t i=0;i<n;++i)mean[i]+=w*c.mean[i];
    }
    if(!(mass>0))return {};
    for(double& v:mean)v/=mass;
    return mean;
}

std::vector<double> dominantJointMean(const cl::ContinuousInputTrajectory& bank){
    const auto& comps=bank.audit().components;
    if(comps.empty())return {};
    const auto* best=&comps.front();
    for(const auto& c:comps)if(c.log_weight>best->log_weight)best=&c;
    return best->mean;
}

struct RunConfig {
    unsigned ieks_outer{0};
    double ieks_lambda{0};
    double path_blend{1};
    bool joint_cubature{};
    bool process_relin{true};
    bool dominant_path{};
    unsigned ipls_sweeps{0};
    unsigned ipls_inner{2};
    bool ipls_height_local{};
    bool ipls_update_cov{};
    double ipls_nonheight_gain{0};
    double ipls_step_scale{1};
    bool rts{};
    bool rts_component_wise{true};
};

cl::SharedTrajectoryPosterior runPrefix(const sc::Fixture& fixture,unsigned steps,const RunConfig& cfg){
    const unsigned maximum_knots=steps+1;
    std::vector<double> path;
    cl::SharedTrajectoryPosterior posterior;
    // RTS final-time marginal = filter; force one IEKS re-filter about the
    // smoothed knot path when RTS is requested without an explicit outer count.
    const unsigned passes=cfg.rts&&cfg.ieks_outer==0?1u:cfg.ieks_outer;
    for(unsigned iter=0;iter<=passes;++iter){
        auto settings=cl::matchedCandidateSettings(false);
        settings.maximum_knots=maximum_knots;
        if(cfg.joint_cubature){
            settings.domain_safe_nonlinear_update=true;
            settings.bounded_input_chart=true;
            settings.cubature_measurement=true;
            settings.joint_input_chart=true;
        }
        if(iter>0||cfg.ieks_lambda>0)settings.ieks_measurement_lambda=cfg.ieks_lambda;
        cl::ContinuousInputTrajectory bank(settings);
        if(cfg.rts&&iter==0)bank.enableRtsRecording(true);
        bool ok=bank.start(sc::nominal(0),sc::prior(),true);
        if(ok&&!path.empty())ok=bank.setIeksPath(path,cfg.process_relin,cfg.path_blend);
        for(unsigned end=2;end<=steps&&ok;end+=2){
            ok=ok&&bank.beginWindow(sc::plan(end));
            for(unsigned i=end-1;i<=end&&ok;++i)ok=bank.predict(sc::nominal(i));
            for(unsigned i:{end,end-1})if(ok)ok=bank.update(fixture.records[i-1],sc::time(end));
        }
        if(ok&&cfg.rts&&iter==0){
            ok=bank.smoothPrefixRts(cfg.rts_component_wise);
            if(ok){
                path=bank.rtsSmoothedJointPath();
                if(path.empty()){posterior={};posterior.reason="rts_empty_smoothed_joint_path";return posterior;}
            }
        }
        // IPLS only on the scored (final) pass so it refines the IEKS/RTS result.
        if(ok&&cfg.ipls_sweeps&&iter==passes)
            ok=bank.refinePrefixIpls(cfg.ipls_sweeps,cfg.ipls_inner,cfg.ipls_height_local,
                cfg.ipls_update_cov,cfg.ipls_nonheight_gain,cfg.ipls_step_scale);
        if(!ok){
            posterior={};posterior.reason=bank.posterior(sc::time(steps)).reason;
            if(posterior.reason.empty())posterior.reason="prefix_numerically_unresolved";
            return posterior;
        }
        if(passes>0&&iter<passes&&!(cfg.rts&&iter==0)){
            // Further IEKS outer iterations after the RTS-seeded re-filter.
            path=cfg.dominant_path?dominantJointMean(bank):mixtureJointMean(bank);
            if(path.empty()){posterior={};posterior.reason="ieks_prefix_empty_mixture_path";return posterior;}
        }
        posterior=bank.posterior(sc::time(steps));
        if(!posterior.computed)return posterior;
    }
    return posterior;
}
}

// OFFLINE Phase-L online-track probe.
// Usage: test_relative_navigation_phase_l_approximate --source reference.json
// Research: --ieks-outer N --ieks-lambda L --path-blend B --joint-cubature
//           --meas-only --dominant-path
//           --ipls-sweeps N --ipls-inner K --ipls-height-local
//           --ipls-update-cov --ipls-nonheight-gain G
int main(int argc,char** argv){try{
    std::string source;
    RunConfig cfg;
    cfg.ieks_outer=kIeksOuterIterations;
    cfg.ieks_lambda=kIeksMeasurementLambda;
    cfg.path_blend=kIeksPathBlend;
    for(int i=1;i<argc;++i){
        const std::string a=argv[i];
        if(a=="--source"&&i+1<argc)source=argv[++i];
        else if(a=="--ieks-outer"&&i+1<argc)cfg.ieks_outer=unsigned(std::stoul(argv[++i]));
        else if(a=="--ieks-lambda"&&i+1<argc)cfg.ieks_lambda=std::stod(argv[++i]);
        else if(a=="--path-blend"&&i+1<argc)cfg.path_blend=std::stod(argv[++i]);
        else if(a=="--joint-cubature")cfg.joint_cubature=true;
        else if(a=="--meas-only")cfg.process_relin=false;
        else if(a=="--dominant-path")cfg.dominant_path=true;
        else if(a=="--ipls-sweeps"&&i+1<argc)cfg.ipls_sweeps=unsigned(std::stoul(argv[++i]));
        else if(a=="--ipls-inner"&&i+1<argc)cfg.ipls_inner=unsigned(std::stoul(argv[++i]));
        else if(a=="--ipls-height-local")cfg.ipls_height_local=true;
        else if(a=="--ipls-update-cov")cfg.ipls_update_cov=true;
        else if(a=="--ipls-nonheight-gain"&&i+1<argc)cfg.ipls_nonheight_gain=std::stod(argv[++i]);
        else if(a=="--ipls-step-scale"&&i+1<argc)cfg.ipls_step_scale=std::stod(argv[++i]);
        else if(a=="--rts")cfg.rts=true;
        else if(a=="--rts-mixture"){cfg.rts=true;cfg.rts_component_wise=false;}
        else if(a=="--rts-component-wise"){cfg.rts=true;cfg.rts_component_wise=true;}
        else{
            std::cerr<<"usage: test_relative_navigation_phase_l_approximate --source reference.json"
                       " [--ieks-outer N] [--ieks-lambda L] [--path-blend B]"
                       " [--joint-cubature] [--meas-only] [--dominant-path]"
                       " [--ipls-sweeps N] [--ipls-inner K] [--ipls-height-local]"
                       " [--ipls-update-cov] [--ipls-nonheight-gain G] [--ipls-step-scale S]"
                       " [--rts|--rts-component-wise|--rts-mixture]\n";
            return 2;
        }
    }
    if(source.empty()){
        std::cerr<<"usage: test_relative_navigation_phase_l_approximate --source reference.json ...\n";
        return 2;
    }
    std::ifstream in(source);if(!in)throw std::runtime_error("source unreadable");
    const json raw=json::parse(in);
    const auto wall0=std::chrono::steady_clock::now();
    const auto fixture=cl::matchedCandidateFixture(raw);
    const auto reference=cl::validatedCollapsedRecords(raw);
    const unsigned steps=unsigned(fixture.records.size());
    if(!(steps==8||steps==16))throw std::runtime_error("phase_l online probe supports frame-8/16 only");

    const auto posterior=runPrefix(fixture,steps,cfg);
    const double total_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-wall0).count();
    const bool research=cfg.ieks_outer>0||cfg.ipls_sweeps>0||cfg.joint_cubature||cfg.rts;
    const char* method=
        cfg.rts?kPhaseLOnlineMethodRts:
        (cfg.ipls_sweeps>0?kPhaseLOnlineMethodIpls:
         (cfg.ieks_outer>0?kPhaseLOnlineMethodIeks:
          "continuous_input_chronological_prefix_horizon"));
    json out={
        {"schema_version",1},
        {"case","phase_l_online_approximate_probe"},
        {"steps",steps},
        {"seed",raw.at("seed")},
        {"profile",raw.at("profile")},
        {"stimulus_fnv1a64",raw.at("stimulus_fnv1a64")},
        {"method",method},
        {"predecessor_method_rejected_for_L",
            research?"continuous_input_chronological_prefix_horizon":
                     "approximate_conditional_trajectory_fixed_lag"},
        {"ieks_outer_iterations",cfg.ieks_outer},
        {"ieks_measurement_lambda",cfg.ieks_lambda},
        {"ieks_path_blend",cfg.path_blend},
        {"ieks_joint_cubature_base",cfg.joint_cubature},
        {"ieks_process_relin",cfg.process_relin},
        {"ieks_dominant_path",cfg.dominant_path},
        {"ipls_sweeps",cfg.ipls_sweeps},
        {"ipls_inner",cfg.ipls_inner},
        {"ipls_height_local",cfg.ipls_height_local},
        {"ipls_update_cov",cfg.ipls_update_cov},
        {"ipls_nonheight_gain",cfg.ipls_nonheight_gain},
        {"ipls_step_scale",cfg.ipls_step_scale},
        {"rts",cfg.rts},
        {"rts_component_wise",cfg.rts_component_wise},
        {"rts_refilter_about_smoothed_path",cfg.rts},
        {"rts_citations",json::array({
            "Rauch Tung Striebel 1965",
            "Sarkka Bayesian Filtering and Smoothing RTS chapter",
            "Bell IEKS / LM-IEKS about RTS-smoothed path (re-filter)"})},
        {"ipls_citations",json::array({
            "Garcia-Fernandez Svensson Sarkka Iterated Posterior Linearization Smoother",
            "Garcia-Fernandez et al Posterior Linearization Filter"})},
        {"truncation","continuous_input_maximum_knots_prefix_plus_origin"},
        {"maximum_knots",steps+1},
        {"status",posterior.computed?"completed":"numerically_unresolved"},
        {"computed",posterior.computed},
        {"approximate_uncertified",true},
        {"confidence_qualified",false},
        {"control_qualified",false},
        {"total_seconds",total_s},
        {"scored_axes",15},
        {"CDF_probes_use_mixture_posterior_not_single_gaussian",true},
    };
    if(!posterior.computed){
        out["reason"]=posterior.reason;
        std::cout<<out.dump()<<'\n';return 0;
    }
    if(posterior.confidence_qualified||posterior.control_qualified){
        out["status"]="authority_leak";out["computed"]=false;
        std::cout<<out.dump()<<'\n';return 0;
    }

    double max_mean_sd=0,max_cdf=0;
    json axes=json::array();
    for(size_t i=0;i<15;++i){
        const double ref_mean=reference.posterior.mean[i];
        const double ref_var=reference.posterior.covariance[i][i];
        const double delta=posterior.mean[i]-ref_mean;
        const double mean_sd=ref_var>0?std::abs(delta)/std::sqrt(ref_var):(delta==0?0:INFINITY);
        const double truth=reference.truth[i];
        const double cand_cdf=posterior.cdf(i,truth,true);
        const double ref_cdf=reference.posterior.cdf(i,truth,true);
        const double cdf_diff=std::abs(cand_cdf-ref_cdf);
        if(!std::isfinite(mean_sd)||!std::isfinite(cdf_diff)||!std::isfinite(ref_cdf)||
           cand_cdf<0||cand_cdf>1||ref_cdf<0||ref_cdf>1)
            throw std::runtime_error("nonfinite_or_invalid_axis_score_cannot_be_omitted_from_maximum");
        if(std::isfinite(mean_sd))max_mean_sd=std::max(max_mean_sd,mean_sd);
        if(std::isfinite(cdf_diff))max_cdf=std::max(max_cdf,cdf_diff);
        axes.push_back({
            {"name",sc::names[i]},
            {"mean_difference_over_reference_SD",std::isfinite(mean_sd)?json(mean_sd):json(nullptr)},
            {"candidate_cdf_at_truth",std::isfinite(cand_cdf)?json(cand_cdf):json(nullptr)},
            {"reference_cdf_at_truth",ref_cdf},
            {"cdf_difference",std::isfinite(cdf_diff)?json(cdf_diff):json(nullptr)}});
    }
    out["versus_reference"]={
        {"axes",axes},
        {"maximum_abs_mean_over_reference_SD",max_mean_sd},
        {"maximum_truth_CDF_difference",max_cdf}};
    out["model_reason"]=posterior.reason;
    out["mean"]=std::vector<double>(posterior.mean.begin(),posterior.mean.end());
    out["approximate_uncertified"]=true;
    std::cout<<out.dump()<<'\n';
    return 0;
}catch(const std::exception& e){
    std::cerr<<"phase_l online probe failed: "<<e.what()<<'\n';return 1;}
}
