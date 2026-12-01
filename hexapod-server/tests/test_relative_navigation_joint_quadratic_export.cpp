#include "support/relative_navigation_joint_quadratic_export.hpp"
#include "support/relative_navigation_chain_comparison.hpp"
#include "support/relative_navigation_physical_gaussian_sum.hpp"
#include <fstream>
#include <iostream>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
size_t checks{};void check(bool pass,const char* reason){++checks;if(!pass)throw std::runtime_error(reason);}
void contracts(){
    const size_t n=3;const double y=1.7,noise=.3;const std::vector<double> h{1,-2,.5},anchor{.2,-.1,.3};
    const std::vector<std::vector<double>> jac{{1,1,1},{0,1,0}};
    double predicted=0,norm=0,s=noise;for(size_t j=0;j<n;++j){predicted+=h[j]*anchor[j];norm+=anchor[j]*anchor[j];s+=h[j]*h[j];}
    const double likelihood=-.5*(std::log(2*sc::pi*noise)+(predicted-y)*(predicted-y)/noise);
    const double cost=.5*(n*std::log(2*sc::pi)+norm)-likelihood;
    cl::TrajectorySquare precision(n);std::vector<double> gradient(n),output(2);
    for(size_t i=0;i<n;++i){gradient[i]=anchor[i]+h[i]*(predicted-y)/noise;
        for(size_t j=0;j<n;++j)precision[i][j]=double(i==j)+h[i]*h[j]/noise;}
    for(size_t a=0;a<2;++a)for(size_t j=0;j<n;++j)output[a]+=jac[a][j]*anchor[j];
    const auto result=cl::exportJointQuadratic(anchor,gradient,precision,cost,output,jac);
    check(result.valid,"complete quadratic projects");
    for(size_t a=0;a<2;++a){double mean=0;for(size_t j=0;j<n;++j)mean+=jac[a][j]*h[j]*y/s;
        check(std::abs(result.mean[a]-mean)<1e-12,"exact linear-Gaussian output mean");
        for(size_t b=0;b<2;++b){double covariance=0;for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)
                covariance+=jac[a][i]*(double(i==j)-h[i]*h[j]/s)*jac[b][j];
            check(std::abs(result.covariance[a][b]-covariance)<1e-12,"full output cross-covariance retains retired innovation");}}
    const double evidence=-.5*(std::log(2*sc::pi*s)+y*y/s);
    check(std::abs(result.log_normalizer-evidence)<1e-12,"quadratic evidence includes prior norm and volume");
    const auto boundary=cl::marginalizeQuadratic(anchor,gradient,precision,{0,2},true);
    check(boundary.valid,"innovation marginal itself is correct");
    double truncated=0;for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)truncated+=boundary.covariance[i][j];
    check(std::abs(truncated-result.covariance[0][0])>.1,"kept-innovation-only physical pushforward is detected as wrong");
    check(std::abs(likelihood-result.log_normalizer)>.1,"likelihood at the anchor is not node evidence");
    auto missing=jac;missing[0].pop_back();check(!cl::exportJointQuadratic(anchor,gradient,precision,cost,output,missing).valid,"Jacobian dimension mismatch rejects");
    auto indefinite=precision;indefinite[0][0]=-1;check(!cl::exportJointQuadratic(anchor,gradient,indefinite,cost,output,jac).valid,"indefinite information cannot become physical covariance");
    auto invalid=gradient;invalid[0]=NAN;check(!cl::exportJointQuadratic(anchor,invalid,precision,cost,output,jac).valid,"nonfinite gradient rejects");
    // Same peak likelihood and prior density; only integrated volume differs.
    const double peak=-.5*std::log(2*sc::pi);std::array<double,2> logmass{};
    for(size_t i=0;i<2;++i){cl::TrajectorySquare hessian(1);hessian[0][0]=1+double((i+1)*(i+1));
        const auto q=cl::exportJointQuadratic({0},{0},hessian,.5*std::log(2*sc::pi)-peak,{0},{{1}});
        check(q.valid,"equal-peak normalizer control valid");logmass[i]=q.log_normalizer;}
    check(std::abs((logmass[0]-logmass[1])-.5*std::log(5./2))<1e-12,"equal peak does not imply equal node probability");
    std::cout<<json{{"case","joint_quadratic_export_contracts"},{"checks",checks},{"passed",true},
        {"retired_innovation_covariance_gap",std::abs(truncated-result.covariance[0][0])},{"confidence_qualified",false}}.dump()<<'\n';
}
json score(const json& raw,bool good_seed,bool physical_sum,bool second_order){
    const auto fixture=cl::matchedCandidateFixture(raw);const auto reference=cl::validatedCollapsedRecords(raw);
    check(fixture.records.size()==4||fixture.records.size()==8||fixture.records.size()==16,"development horizons only");
    cl::JointLaplaceResult result;json physical_audit=json::array();
    if(physical_sum){const auto physical=cl::estimatePhysicalGaussianSum(fixture,second_order);result.computed=physical.computed;result.reason=physical.reason;
        result.seconds=physical.seconds;result.posterior=physical.posterior;
        for(size_t i=0;i<physical.nodes.size();++i){const auto& n=physical.nodes[i];physical_audit.push_back({{"node",i},{"valid",n.valid},{"reason",n.reason},
            {"predictions",n.predictions},{"raw_updates",n.raw_updates},{"missing_updates",n.missing_updates},{"merges",n.merges},
            {"maximum_components",n.maximum_components},{"maximum_dimension",n.maximum_dimension},{"log_prior",n.log_prior},{"log_evidence",n.log_evidence}});}}
    else result=cl::estimateJointLaplace(fixture,good_seed);
    json axes=json::array(),nodes=json::array();double mean=0,cdf=0;bool finite=result.computed;
    for(size_t i=0;i<result.nodes.size();++i){const auto& node=result.nodes[i];nodes.push_back({{"node",i},{"valid",node.valid},{"converged",node.converged},
        {"reason",node.reason},{"gradient_inf",node.gradient},{"iterations",node.iterations},{"evaluations",node.evaluations},{"log_weight",node.log_weight},
        {"logdet_precision",node.logdet_precision},{"weight",node.valid?json(node.part.weight):json(nullptr)}});}
    for(size_t i=0;i<result.nodes.size();++i)nodes[i]["initialization_evaluations"]=result.nodes[i].initialization_evaluations;
    for(size_t a=0;a<15&&result.computed;++a){const double delta=result.posterior.mean[a]-reference.posterior.mean[a],variance=reference.posterior.covariance[a][a];
        const double scaled=variance>0?std::abs(delta)/std::sqrt(variance):(delta==0?0:INFINITY),truth=reference.truth[a];
        const double left=result.posterior.cdf(a,truth,false),right=result.posterior.cdf(a,truth);
        const double error=std::max(std::abs(left-reference.posterior.cdf(a,truth,false)),std::abs(right-reference.posterior.cdf(a,truth)));
        finite=finite&&std::isfinite(scaled)&&std::isfinite(error);mean=std::max(mean,scaled);cdf=std::max(cdf,error);
        axes.push_back({{"axis",sc::names[a]},{"mean_difference_over_reference_SD",scaled},{"CDF_difference",error},
            {"candidate_mean",result.posterior.mean[a]},{"reference_mean",reference.posterior.mean[a]},
            {"candidate_variance",result.posterior.covariance[a][a]},{"reference_variance",variance},
            {"candidate_cdf_left_at_truth",left},{"candidate_cdf_at_truth",right},
            {"reference_cdf_left_at_truth",reference.posterior.cdf(a,truth,false)},{"reference_cdf_at_truth",reference.posterior.cdf(a,truth)}});}
    return {{"schema_version",1},{"case",physical_sum?(second_order?cl::PhysicalGaussianSumContract::second_order_name:cl::PhysicalGaussianSumContract::name):(good_seed?cl::JointLaplaceContract::seeded_name:cl::JointLaplaceContract::name)},{"computed",result.computed},{"reason",result.reason},
        {"second_order_predictive_measurement",second_order},{"camera_R_and_fault_B_unchanged",true},
        {"physical_node_audit",physical_audit},
        {"initialization",physical_sum?"original_joint_physical_Gaussian_prior":(good_seed?"fixed_good_branch_MAP_then_full_mixture_optimization":"prior_zero")},
        {"steps",fixture.records.size()},{"seed",raw.at("seed")},{"profile",raw.at("profile")},{"axes",axes},{"nodes",nodes},
        {"mean",result.computed?json(result.posterior.mean):json(nullptr)},
        {"maximum_mean_difference_over_reference_SD",finite?json(mean):json(nullptr)},
        {"maximum_truth_CDF_difference",finite?json(cdf):json(nullptr)},{"unchanged_mean_CDF_screen_pass",finite&&mean<=.25&&cdf<=.05},
        {"seconds",result.seconds},{"deadline_wall_clock_achieved",result.seconds<=.05},
        {"full_joint_output_pushforward",true},{"fault_law",physical_sum?"both_local_packet_label_branches":"exact_local_sum_at_mode"},
        {"curvature",physical_sum?(second_order?"second_order_measurement_first_order_process":"physical_transition_and_exposure_tangents"):"mixture_aware_Gauss_Newton"},
        {"node_evidence",physical_sum?"recursive_statistical_predictive_normalizers":"approximate_quadratic_normalizer"},{"bounded_history_implemented",physical_sum},{"exact_mixture",false},
        {"held_out_opened",false},{"confidence_qualified",false},{"control_qualified",false}};
}
}
int main(int argc,char** argv){try{
    if(argc==1){contracts();return 0;}
    check((argc==3||argc==4)&&std::string(argv[1])=="--source","usage: --source frozen-reference.json [--good-seed|--physical-sum|--second-order]");
    const bool seeded=argc==4&&std::string(argv[3])=="--good-seed",second_order=argc==4&&std::string(argv[3])=="--second-order";
    const bool physical=second_order||(argc==4&&std::string(argv[3])=="--physical-sum");
    check(argc==3||seeded||physical,"unknown method flag");
    std::ifstream file(argv[2]);check(bool(file),"source readable");std::cout<<score(json::parse(file),seeded,physical,second_order).dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<"joint quadratic export: "<<e.what()<<'\n';return 1;}}
