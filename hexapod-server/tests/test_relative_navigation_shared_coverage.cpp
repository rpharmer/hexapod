// Offline statistical experiment. No runtime/hardware library linkage.
#include "support/relative_navigation_shared_coverage.hpp"
#include "support/relative_navigation_continuous_inputs.hpp"
#include <nlohmann/json.hpp>
#include <charconv>
#include <iostream>
#include <set>

namespace sc=test_local::relative_navigation::shared_coverage;
namespace cl=test_local::relative_navigation::conditional_likelihood;
using json=nlohmann::json;
namespace {
unsigned checks{};
constexpr double family_alpha=.01,per_check_alpha=family_alpha/(31*3*2);
cl::ContinuousInputSettings continuousSettings(const std::string& mode){cl::ContinuousInputSettings s;s.declared=true;s.faults=sc::settings().faults;
    const auto initial=sc::continuousLoading(),walk=sc::driftLoading();
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<2;++k){
        if(mode!="continuous-zero")s.initial_covariance[i][j]+=initial[i][k]*initial[j][k];
        if(mode=="continuous-drift")s.walk_density_covariance[i][j]+=walk[i][k]*walk[j][k];}
    return s;}
bool matched(const std::string& mode,sc::Profile p){
    if(mode=="finite"||mode=="continuous-zero")return p==sc::Profile::Matched||p==sc::Profile::GapsDelayed;
    if(mode=="continuous-persistent")return p==sc::Profile::ContinuousPrior||p==sc::Profile::ContinuousGaps;
    return p==sc::Profile::StochasticDrift||p==sc::Profile::StochasticDriftGaps;
}
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
uint64_t number(const std::string& s){uint64_t value=0;const auto [end,error]=std::from_chars(s.data(),s.data()+s.size(),value);
    check(error==std::errc{}&&end==s.data()+s.size(),"unsigned numeric option required");return value;}
json metric(const sc::Score& score){json axes=json::object();double worst=0;
    for(size_t i=0;i<15;++i){const double d=sc::ks(score.pit[i]);if(std::isfinite(d))worst=std::max(worst,d);
        axes[sc::names[i]]={{"covered_all_runs",score.covered[i]},{"coverage_all_runs",score.attempted?json(double(score.covered[i])/score.attempted):json(nullptr)},
            {"coverage_wilson95",sc::wilson(score.covered[i],score.attempted)},{"pit_samples",score.pit[i].size()},
            {"coverage_exact_binomial_lower_p",sc::binomialLower(score.covered[i],score.attempted)},
            {"pit_ks_available_only",std::isfinite(d)?json(d):json(nullptr)},
            {"rmse_available_only",score.available?json(std::sqrt(score.squared[i]/score.available)):json(nullptr)},
            {"mean_error_available_only",score.available?json(score.error_sum[i]/score.available):json(nullptr)},
            {"mean_variance_available_only",score.available?json(score.variance[i]/score.available):json(nullptr)},
            {"standardized_squared_error_available",score.standardized_available[i]},
            {"mean_standardized_squared_error_available_only",score.standardized_available[i]?json(score.standardized_squared[i]/score.standardized_available[i]):json(nullptr)},
            {"mean_95_band_width_available_only",score.available?json(score.width[i]/score.available):json(nullptr)}};
    }
    return {{"attempted",score.attempted},{"available",score.available},{"unavailable",score.attempted-score.available},{"unavailable_seeds",score.unavailable_seeds},{"unavailable_reasons",score.unavailable_reasons},
        {"joint_pv_yaw_bonferroni_covered_all_runs",score.joint_covered},{"joint_coverage_all_runs",double(score.joint_covered)/score.attempted},
        {"joint_coverage_wilson95",sc::wilson(score.joint_covered,score.attempted)},
        {"joint_coverage_exact_binomial_lower_p",sc::binomialLower(score.joint_covered,score.attempted)},
        {"worst_pit_ks_available_only",score.available?json(worst):json(nullptr)},
        {"moment_ellipsoid_available",score.moment_available},{"moment_ellipsoid_95_covered_all_runs",score.moment_covered},
        {"moment_ellipsoid_is_not_a_gaussian_confidence_claim",true},{"axes",axes}};
}
bool calibrated(const sc::Score& s,double bound){if(s.available!=s.attempted||!s.available)return false;
    for(size_t i=0;i<15;++i)if(sc::ks(s.pit[i])>bound||sc::binomialLower(s.covered[i],s.attempted)<=per_check_alpha)return false;
    return sc::binomialLower(s.joint_covered,s.attempted)>per_check_alpha;
}
void contracts(){cl::SharedTrajectoryPosterior p;check(std::isnan(p.cdf(0,0))&&std::isnan(p.quantile(0,.5)),"uncomputed distribution cannot claim bands");
    p.computed=true;cl::SharedTrajectoryPart a,b;a.weight=b.weight=.5;a.mean[0]=-2;b.mean[0]=2;a.covariance[0][0]=b.covariance[0][0]=.25;
    a.mean[6]=1;b.mean[6]=2;p.parts={a,b};
    check(std::abs(p.cdf(0,0)-.5)<1e-14&&std::abs(p.quantile(0,.5))<1e-6,"non-Gaussian two-mode mixture CDF and quantile");
    for(double tail:{.005,.025,.5,.975,.995}){const double q=p.quantile(0,tail);check(std::isfinite(q)&&std::abs(p.cdf(0,q)-tail)<1e-12,"Gaussian mixture quantile inversion");}
    check(p.cdf(6,1,false)==0&&p.cdf(6,1)==.5&&p.cdf(6,2,false)==.5&&p.cdf(6,2)==1,"discrete left/inclusive CDF supports randomized PIT");
    check(p.quantile(6,.025)==1&&p.quantile(6,.5)==1&&p.quantile(6,.975)==2,"discrete credible intervals preserve mass atoms");
    check(std::isnan(p.quantile(15,.5))&&std::isnan(p.quantile(0,0))&&std::isnan(p.cdf(15,1))&&std::isnan(p.cdf(0,NAN)),"invalid requests unavailable");
    check(std::abs(sc::ellipsoidThreshold()-11.07049769351635)<1e-11,"independent chi-square-five quantile calculation");
    check(sc::wilson(95,100)[0]<.95&&sc::wilson(95,100)[1]>.95&&sc::ks({.125,.375,.625,.875})==.125,"statistical metric contracts");
    check(std::abs(sc::binomialLower(0,2,.5)-.25)<1e-14&&std::abs(sc::binomialLower(1,2,.5)-.75)<1e-14&&sc::binomialLower(2,2,.5)==1,"binomial tail independent fair-coin oracle");
    check(sc::binomialLower(900,1024)<sc::binomialLower(970,1024)&&sc::binomialLower(970,1024)>0&&std::isnan(sc::binomialLower(1,0)),"binomial tails remain finite/order-correct at campaign bounds");
    const auto x=sc::generate(24,970901,sc::Profile::Matched),y=sc::generate(24,970901,sc::Profile::Matched);
    check(x.truth==y.truth&&x.records.size()==y.records.size(),"truth generator deterministic");
    for(size_t i=0;i<x.records.size();++i)check(x.records[i].packet.mean_rate==y.records[i].packet.mean_rate,"raw replay deterministic");
    // Exact flat projection is an independent renderer limit, not an estimate
    // fitted to a noisy packet or generated from posterior means.
    const sc::Triple v{.1,-.03,0};check(sc::dot(v,sc::rotate({1,0,0},0,0,0))==.1&&sc::dot(v,sc::rotate({0,-1,0},0,0,0))==.03,"renderer flat-frame sign contract");
    // Height/gain equivalence: more packets cannot identify an unobservable
    // persistent scale when both prior hypotheses produce the SAME raw image.
    auto s=sc::settings();s.acceleration_density=0;s.faults.probability=0;std::vector<cl::SharedInputScenario> prior;
    for(int sign:{-1,1}){cl::SharedInputScenario node;node.id=uint64_t(sign+2);node.weight=.5;node.error[3]=sign*.01;
        cl::Node n;n.weight=1;n.mean[0]=.1;n.gain={1-(.18-node.error[3])/.18,1-(.18-node.error[3])/.18};node.conditional_prior={n};prior.push_back(node);}
    auto flat=[](unsigned i){auto k=sc::nominal(i);k.roll=k.pitch=0;k.height_m=.17;k.body_gyro={};k.known_world_acceleration={};return k;};
    cl::SharedTrajectoryBank bank(s);check(bank.start(flat(0),prior,true),"unobservable scale prior");
    for(unsigned i=1;i<=12;++i){if(i%2)check(bank.beginWindow(sc::plan(i+1)),"unobservable fixed capture plan");
        cl::TrajectoryRecord r;r.packet=x.records[i-1].packet;r.packet.mean_rate={.1/.18,0};
        check(bank.predict(flat(i))&&bank.update(r,sc::time(i)),"unobservable scale raw exposure");
        if(i%2==0){const auto q=bank.posterior(sc::time(i));check(q.computed&&std::abs(q.scenario_probability[0]-.5)<1e-12&&std::abs(q.covariance[10][10]-.0001)<1e-14,"height/gain ambiguity must not disappear with repeated readings");}}
}
template<class Factory>json campaign(sc::Profile profile,unsigned runs,unsigned steps,uint64_t base_seed,double bound,const std::string& mode,const std::string& update,bool timeline,unsigned fault_slots,Factory factory){
    const std::array<unsigned,3> endpoints{4,12,steps};std::array<sc::Score,3> scores,ignored;
    std::vector<sc::Score> chronological(steps/2);
    unsigned failed=0,withheld=0,recovered=0,stale_rejected=0,duplicate_checks=0,pending_copy_checks=0;uint64_t stimulus_hash=14695981039346656037ULL;
    json failures=json::array();
    uint64_t nonlinear_solves=0,nonlinear_iterations=0,nonlinear_backtracks=0;
    const bool negative_control=mode=="finite"&&profile==sc::Profile::Matched;
    for(unsigned run=0;run<runs;++run){const uint64_t seed=base_seed+run;const auto f=sc::generate(steps,seed,profile);sc::hashFixture(stimulus_hash,f);auto bank=factory();
        bool ok=bank.start(sc::nominal(0),sc::prior(),true);std::string reason=ok?"":"initialization_rejected";unsigned last=0;
        auto negative_settings=sc::settings();negative_settings.maximum_components=96;cl::SharedTrajectoryBank negative(negative_settings);
        if(negative_control){cl::SharedInputScenario n;n.id=1;n.weight=1;
            for(const auto& shared:sc::prior())for(auto g:shared.conditional_prior){g.weight*=shared.weight;n.conditional_prior.push_back(g);}
            check(negative.start(sc::nominal(0),{n},true),"negative control retains the same gain/bias/motion marginal, but ignores shared input uncertainty");}
        for(unsigned end=2;end<=steps&&ok;end+=2){ok=bank.beginWindow(sc::plan(end));if(negative_control)ok=negative.beginWindow(sc::plan(end))&&ok;
            if(sc::delayed(profile)){
                // Copy with a pending declared capture, BEFORE consuming raw
                // evidence; checkpoint copying must not reset the joint prior.
                auto copy=bank;
                for(unsigned i=end-1;i<=end&&ok;++i)ok=bank.predict(sc::nominal(i))&&copy.predict(sc::nominal(i));
                for(unsigned i:{end,end-1})if(ok)ok=bank.update(f.records[i-1],sc::time(end))&&copy.update(f.records[i-1],sc::time(end));
                if(ok){const auto a=bank.posterior(sc::time(end)),b=copy.posterior(sc::time(end));
                    check(a.computed==b.computed&&a.mean==b.mean&&a.covariance==b.covariance&&a.scenario_probability==b.scenario_probability&&a.parts==b.parts,"pending shared-model copy/reordered replay equality");++pending_copy_checks;}
            }else for(unsigned i=end-1;i<=end&&ok;++i){ok=bank.predict(sc::nominal(i))&&bank.update(f.records[i-1],sc::time(i));
                if(negative_control)ok=negative.predict(sc::nominal(i))&&negative.update(f.records[i-1],sc::time(i))&&ok;}
            last=end;
            if(ok){const auto p=bank.posterior(sc::time(end));check(!p.confidence_qualified&&!p.control_qualified,"coverage does not grant authority");
                if(timeline)chronological[end/2-1].add(p,f.truth[end],seed);
                if(sc::delayed(profile)){withheld+=end>=10&&end<=12&&!p.computed;recovered+=end==14&&p.computed;}
                for(size_t at=0;at<endpoints.size();++at)if(end==endpoints[at]){scores[at].add(p,f.truth[end],seed);
                    if(negative_control)ignored[at].add(negative.posterior(sc::time(end)),f.truth[end],seed);}
            }else reason=bank.posterior(sc::time(end)).reason;
        }
        if constexpr(requires{bank.audit().nonlinear_solves;}){const auto& a=bank.audit();nonlinear_solves+=a.nonlinear_solves;nonlinear_iterations+=a.nonlinear_iterations;nonlinear_backtracks+=a.nonlinear_backtracks;}
        if(!ok){++failed;json failure={{"seed",seed},{"step",last},{"reason",reason}};
            if constexpr(requires{bank.audit().last_nonlinear;}){const auto& a=bank.audit().last_nonlinear;if(bank.audit().nonlinear_solves)failure["nonlinear_update"]={
                {"iterations",a.iterations},{"backtracks",a.backtracks},{"initial_objective",a.initial_objective},{"final_objective",a.final_objective},{"decrement",a.decrement},{"likelihood_fraction",a.likelihood_fraction},{"reason",a.reason}};}
            if constexpr(requires{bank.predictionFailure();}){const auto& p=bank.predictionFailure();if(p.recorded)failure["rejected_component_mean"]={
                {"prior_gain_node",p.node},{"recent_fault_mask",p.recent},{"acquisition_us",p.acquisition_us},{"log_weight",p.log_weight},
                {"height_m",p.height_m},{"roll_rad",p.roll},{"pitch_rad",p.pitch},{"gyro_norm_rad_s",p.gyro_norm}};}
            failures.push_back(failure);
            if(timeline)for(unsigned frame=last;frame<=steps;frame+=2){cl::SharedTrajectoryPosterior unavailable;unavailable.reason=reason;chronological[frame/2-1].add(unavailable,f.truth[frame],seed);}
            for(size_t at=0;at<endpoints.size();++at)if(endpoints[at]>=last){cl::SharedTrajectoryPosterior unavailable;unavailable.reason=reason;scores[at].add(unavailable,f.truth[endpoints[at]],seed);}}
        else{const auto before=bank.posterior(sc::time(steps));
            check(bank.update(f.records.back(),sc::time(steps)),"duplicate replay accepted without a new observation");const auto after=bank.posterior(sc::time(steps));
            check(before.mean==after.mean&&before.covariance==after.covariance&&before.scenario_probability==after.scenario_probability&&before.parts==after.parts,"duplicate cannot tighten posterior");++duplicate_checks;
            stale_rejected+=!bank.posterior(sc::time(steps)+50001).computed;}
    }
    json result={{"case","shared_input_uncertainty_coverage"},{"profile",sc::name(profile)},{"model",mode},{"runs",runs},{"steps",steps},{"seed",base_seed},
        {"generator_version",1},{"stimulus_fnv1a64",stimulus_hash},{"fingerprint_is_authentication",false},{"sampling_unit","one independently generated full history; endpoints not pooled"},{"independent_camera_noise",true},
        {"persistent_shared_latents_per_history",true},{"joint_prior_scenarios",3},{"conditional_gain_nodes",2},{"maximum_components_per_scenario",mode=="finite"?32:2*(1u<<fault_slots)},
        {"family_dkw_alpha",family_alpha},{"family_dkw_allowance",bound},{"coverage_binomial_per_check_alpha",per_check_alpha},{"randomized_pit_for_discrete_atoms",true},
        {"failed_runs",failed},{"failures",failures},{"duplicate_checks",duplicate_checks},{"stale_rejected",stale_rejected},
        {"outage_endpoints_withheld",withheld},{"raw_recovery_checks",recovered},{"pending_copy_checks",pending_copy_checks},
        {"confidence_qualified",false},{"control_qualified",false},{"deadline_qualified",false},{"qualified",false},{"endpoints",json::array()}};
    for(size_t i=0;i<3;++i){auto m=metric(scores[i]);m["frame"]=endpoints[i];result["endpoints"].push_back(m);}
    result["recent_fault_slots"]=fault_slots;
    if(timeline){result["timeline_diagnostic_only_not_additional_independent_trials"]=true;result["timeline"]=json::array();
        for(size_t i=0;i<chronological.size();++i){auto m=metric(chronological[i]);m["frame"]=2*(i+1);result["timeline"].push_back(std::move(m));}}
    const bool model_matched=matched(mode,profile);
    result["within_declared_input_model"]=model_matched;result["final_nominal_calibration_screen_passed"]=calibrated(scores.back(),bound);
    bool eligible_screens=true;for(size_t i=0;i<endpoints.size();++i)
        if(!sc::delayed(profile)||endpoints[i]!=12)eligible_screens=calibrated(scores[i],bound)&&eligible_screens;
    result["eligible_endpoints_calibration_screen_passed"]=eligible_screens;
    result["screen_only_not_confidence_qualification"]=true;
    if(negative_control){result["ignored_shared_input_control_final"]=metric(ignored.back());
        double worst=0;for(const auto& values:ignored.back().pit)worst=std::max(worst,sc::ks(values));result["ignored_shared_input_control_detected"]=worst>bound;
        result["ignored_control_screen_required"]=runs>=128;}
    const bool functional=!failed&&duplicate_checks==runs&&stale_rejected==runs&&
        (!sc::delayed(profile)||(withheld==2*runs&&recovered==runs&&pending_copy_checks==runs*steps/2));
    result["functional_contract_passed"]=functional;result["statistical_screen_required"]=model_matched&&runs>=128;
    result["experiment_contract_passed"]=functional&&(!model_matched||runs<128||eligible_screens)&&
        (!negative_control||runs<128||result["ignored_shared_input_control_detected"].get<bool>());
    if(mode!="finite"){const auto declared=continuousSettings(mode);result["initial_input_covariance"]=declared.initial_covariance;
        result["walk_input_density_covariance"]=declared.walk_density_covariance;result["approximation"]=update=="domain-safe"?"bounded_tangent_coordinate_gaussian_first_order_evidence":update!="single-linearization"?"progressive_likelihood_gaussian_sum_recent_fault_moment_projection":"first_order_nonlinear_gaussian_sum_recent_fault_moment_projection";
        if(update=="domain-safe"||update.starts_with("chart-"))result["local_prior_approximation"]="tangent Gaussian with identity anchor derivative; nonlinear physical push-forward is not the original additive Gaussian";
        if(update.starts_with("chart-"))result["approximation"]="spherical_radial_gaussian_moment_ablation_not_exact_bayes";}
    if(update=="physical-measurement"){result["approximation"]="physical_gaussian_measurement_cubature_bounded_correction_not_exact_bayes";
        result["integration_domain_policy"]="any unsupported cubature point rejects the whole update; no point deletion, clipping or fallback";}
    if(update=="joint-chart"){result["approximation"]="joint_ray_retraction_measurement_cubature_first_order_summary_not_exact_bayes";
        result["local_prior_approximation"]="full-state radial tangent push-forward preserves affine support, but is not the original additive Gaussian";}
    result["update"]=update;result["nonlinear_solves"]=nonlinear_solves;result["nonlinear_iterations"]=nonlinear_iterations;result["nonlinear_backtracks"]=nonlinear_backtracks;
    if(update!="single-linearization")result["maximum_likelihood_fraction"]=update=="progressive-eighths"?.125:1.;
    std::cout<<result.dump()<<std::endl;
    return result;
}
}
int main(int argc,char** argv){try{
    if(argc==2&&std::string(argv[1])=="--contracts-only"){contracts();std::cout<<json{{"case","shared_coverage_contracts"},{"checks",checks},{"qualified",false}}.dump()<<'\n';return 0;}
    unsigned runs=128,steps=24,fault_slots=4;bool timeline=false;uint64_t seed=971901;std::string selected="all",mode="finite",update="single-linearization";std::set<std::string> seen;
    for(int i=1;i<argc;++i){const std::string option=argv[i];check(i+1<argc&&seen.insert(option).second,"missing/duplicate option");const std::string value=argv[++i];
        if(option=="--runs"){const auto n=number(value);check(n>=16&&n<=1024,"runs bound 16..1024");runs=unsigned(n);}
        else if(option=="--steps"){const auto n=number(value);check(n>=16&&n<=64&&n%2==0,"even steps bound 16..64");steps=unsigned(n);}
        else if(option=="--fault-slots"){const auto n=number(value);check(n>=4&&n<=6,"offline fault slots 4..6");fault_slots=unsigned(n);}
        else if(option=="--timeline"){check(value=="on"||value=="off","timeline on/off required");timeline=value=="on";}
        else if(option=="--seed")seed=number(value);else if(option=="--case")selected=value;else if(option=="--model")mode=value;else if(option=="--update")update=value;else throw std::runtime_error("unsupported offline coverage option");}
    check(mode=="finite"||mode=="continuous-zero"||mode=="continuous-persistent"||mode=="continuous-drift","unknown test-local model");
    check((update=="single-linearization"||update=="domain-safe"||update=="adaptive-fractions"||update=="progressive-eighths"||update=="chart-summary"||update=="chart-measurement"||update=="chart-both"||update=="physical-measurement"||update=="joint-chart")&&(mode!="finite"||(update=="single-linearization"&&fault_slots==4)),"unknown or unsupported test-local update");
    check(seed<=UINT64_MAX-runs,"seed range overflow");
    // Predeclared union bound: 15 PITs + 15 marginal tails + joint event,
    // three fixed endpoints, two matched profiles. Repeated frames are NOT N.
    const double bound=std::sqrt(std::log(2*31*3*2/family_alpha)/(2*runs));bool found=false,passed=true;
    for(auto p:{sc::Profile::Matched,sc::Profile::GapsDelayed,sc::Profile::ContinuousPrior,sc::Profile::VaryingInputs,sc::Profile::WrongHeight,sc::Profile::NonlinearExposure,sc::Profile::ContinuousGaps,sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps})
        if((selected=="all"&&p<=sc::Profile::NonlinearExposure)||selected=="expanded"||selected==sc::name(p)){
            found=true;json result;
            if(mode=="finite")result=campaign(p,runs,steps,seed,bound,mode,update,timeline,fault_slots,[]{return cl::SharedTrajectoryBank(sc::settings());});
            else result=campaign(p,runs,steps,seed,bound,mode,update,timeline,fault_slots,[&]{auto s=continuousSettings(mode);s.domain_safe_nonlinear_update=update!="single-linearization";s.bounded_input_chart=update=="domain-safe"||update.starts_with("chart-")||update=="physical-measurement"||update=="joint-chart";s.cubature_summary=update=="chart-summary"||update=="chart-both";s.cubature_measurement=update=="chart-measurement"||update=="chart-both"||update=="physical-measurement"||update=="joint-chart";s.additive_measurement=update=="physical-measurement";s.joint_input_chart=update=="joint-chart";s.recent_fault_slots=fault_slots;s.maximum_likelihood_fraction=update=="progressive-eighths"?.125:1.;return cl::ContinuousInputTrajectory(s);});
            passed=result["experiment_contract_passed"].get<bool>()&&passed;}
    check(found,"unknown coverage case");std::cout<<json{{"case","shared_coverage_complete"},{"checks",checks},{"experiment_contract_passed",passed},{"qualified",false}}.dump()<<'\n';
    check(passed,"all planned profiles completed, but one or more experiment contracts failed; inspect metrics");
}catch(const std::exception& e){std::cerr<<"shared coverage failed: "<<e.what()<<'\n';return 1;}}
