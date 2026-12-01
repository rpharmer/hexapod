#include "support/relative_navigation_matched_candidate.hpp"
#include "support/relative_navigation_collapsed_motion.hpp"
#include "support/relative_navigation_sparse_normal.hpp"
#include <chrono>
#include <fstream>
#include <iostream>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
unsigned checks{};
void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
struct IntegratedBranch {size_t node{};unsigned mask{};double node_probability{};cl::SignedMomentResult moments;};
cl::SharedTrajectoryPosterior combine(const std::vector<IntegratedBranch>& branches) {
    cl::SharedTrajectoryPosterior out;double normalizer=-INFINITY;
    for(const auto& b:branches){if(!b.moments.valid||!std::isfinite(b.node_probability)||b.node_probability<=0)return out;
        normalizer=cl::LatentTrajectory::logAdd(normalizer,std::log(b.node_probability)+b.moments.log_evidence);}
    if(!std::isfinite(normalizer))return out;
    for(const auto& b:branches){cl::SharedTrajectoryPart p;p.weight=std::exp(std::log(b.node_probability)+b.moments.log_evidence-normalizer);p.mean=b.moments.mean;p.covariance=b.moments.covariance;
        for(size_t i=0;i<15;++i)out.mean[i]+=p.weight*p.mean[i];
        out.parts.push_back(std::move(p));}
    for(const auto& p:out.parts)for(size_t i=0;i<15;++i)for(size_t j=0;j<15;++j)out.covariance[i][j]+=p.weight*(p.covariance[i][j]+(p.mean[i]-out.mean[i])*(p.mean[j]-out.mean[j]));
    out.computed=test_local::relative_navigation::detail::covariancePsd(out.covariance,15);out.reason="offline_integrated_moments_not_Gaussian_branch_distributions";return out;
}
struct FullIntegral {cl::SharedTrajectoryPosterior posterior;std::vector<IntegratedBranch> branches;json nodes=json::array();bool valid{};};
FullIntegral integrate(const sc::Fixture& fixture,unsigned level) {
    FullIntegral out;size_t index=0;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior) {
        const size_t node_index=index++;cl::LatentTrajectory original(cl::matchedCandidateSettings(false),scenario,node,sc::nominal(0));
        for(unsigned end:{2U,4U}){check(original.declare(sc::plan(end)),"original full-mixture capture plan");
            for(unsigned frame=end-1;frame<=end;++frame)check(original.predict(sc::nominal(frame)),"original full-mixture innovation prediction");
            for(unsigned frame=end-1;frame<=end;++frame)check(original.update(fixture.records[frame-1],sc::time(end)),"original full-mixture raw factor");}
        const cl::CollapsedMotionModel model(original);check(model.valid(),"original full-mixture orthogonal split");
        const auto center=model.point(std::vector<double>(model.inputDimension()),false,true);check(center.valid,"original node zero-innovation point");
        std::vector<cl::SignedMoments> moments(16,cl::SignedMoments(center.baseline));size_t domain_zero=0;long double zero_mass=0,zero_absolute=0;
        const auto rule=cl::sparseNormal(unsigned(model.inputDimension()),level,[&](const auto& input,long double weight){
            const auto point=model.point(input,false,true);
            if(!point.valid){std::vector<double> full;cl::LatentTrajectory::Evaluation value;cl::LatentTrajectory::Failure failure;
                if(!model.expand(input,full)||original.evaluate(full,value,false,&failure))return false;
                const std::string reason=failure.reason;
                if(reason!="initial_input_out_of_domain"&&reason!="predicted_input_out_of_domain"&&reason!="exposure_projection_out_of_domain")return false;
                ++domain_zero;zero_mass+=weight;zero_absolute+=std::abs(weight);return true;}
            const auto result=cl::enumerateMotionFaults(point,original.faultModel(),4);
            if(!result.valid||result.components.size()!=16)return false;
            std::array<bool,16> seen{};
            for(const auto& c:result.components){if(c.fault_mask>=16||seen[c.fault_mask])return false;seen[c.fault_mask]=true;
                if(!moments[c.fault_mask].add(weight,c.log_weight,c.mean,c.covariance))return false;}
            return true;
        });
        out.nodes.push_back({{"node",node_index},{"input_dimension",model.inputDimension()},{"motion_dimension",model.motionDimension()},
            {"node_prior_probability",scenario.weight*node.weight},{"rule_computed",rule.valid},{"reason",rule.reason},
            {"points",rule.points},{"planned_points",rule.planned_points},{"signed_prior_mass",double(rule.mass)},{"absolute_prior_mass",double(rule.absolute_mass)},
            {"domain_zero_points",domain_zero},{"signed_domain_zero_mass",double(zero_mass)},{"absolute_domain_zero_mass",double(zero_absolute)}});
        for(unsigned mask=0;mask<16;++mask){auto value=moments[mask].finish();value.valid=value.valid&&rule.valid;
            out.branches.push_back({node_index,mask,scenario.weight*node.weight,value});}
    }
    check(index==6&&out.branches.size()==96,"six prior nodes and all original sixteen fault histories retained");
    out.posterior=combine(out.branches);out.valid=out.posterior.computed;return out;
}
json experiment(const json& raw,unsigned level) {
    const auto start=std::chrono::steady_clock::now();const auto fixture=cl::matchedCandidateFixture(raw);
    check(fixture.records.size()==4,"full-mixture diagnostic is only for frozen frame-four prefixes");
    for(const auto& r:fixture.records)check(r.evidence==cl::Evidence::RawRetained,"full-mixture diagnostic requires every original four raw factors");
    const auto result=integrate(fixture,level);const auto fast=cl::runMatchedCandidate(fixture,false).posterior;
    check(fast.computed&&fast.parts.size()==96,"same original Gaussian-sum candidate available");
    json branches=json::array();double log_evidence=-INFINITY;
    for(const auto& b:result.branches)if(b.moments.valid)log_evidence=cl::LatentTrajectory::logAdd(log_evidence,std::log(b.node_probability)+b.moments.log_evidence);
    for(const auto& b:result.branches){
        branches.push_back({{"node",b.node},{"original_raw_fault_mask",b.mask},{"computed",b.moments.valid},
            {"log_evidence_including_fault_prior",b.moments.valid?json(b.moments.log_evidence):json(nullptr)},
            {"node_prior_probability",b.node_probability},{"absolute_over_signed_evidence",b.moments.cancellation_ratio},
            {"mean",b.moments.valid?json(b.moments.mean):json(nullptr)},{"covariance",b.moments.valid?json(b.moments.covariance):json(nullptr)},
            {"posterior_probability",result.valid?json(result.posterior.parts[branches.size()].weight):json(nullptr)}});}
    return {{"schema_version",1},{"case","original_four_frame_full_mixture_moments"},{"computed",result.valid},
        {"seed",raw.at("seed")},{"profile",raw.at("profile")},{"stimulus_fnv1a64",raw.at("stimulus_fnv1a64")},
        {"steps",4},{"level",level},{"raw_ids",{1,2,3,4}},{"nodes",result.nodes},{"branches",branches},
        {"mean",result.valid?json(result.posterior.mean):json(nullptr)},{"covariance",result.valid?json(result.posterior.covariance):json(nullptr)},
        {"log_evidence",result.valid?json(log_evidence):json(nullptr)},{"candidate_mean",fast.mean},{"candidate_covariance",fast.covariance},
        {"reference_mean",raw.at("mean")},{"reference_covariance",raw.at("covariance")},
        {"reference_mean_diagnostics",raw.at("mean_diagnostics")},
        {"fault_prior_included",true},{"node_prior_included",true},{"hypotheses_pruned",0},{"all_innovation_directions_retained",true},
        {"moments_only_not_Gaussianized_branch_CDFs",true},{"quantiles_or_coverage_qualified",false},
        {"quadrature_order_agreement_is_not_certificate",true},{"new_sampling_draws",0},{"new_truth_histories",0},
        {"confidence_qualified",false},{"control_qualified",false},
        {"wall_seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()}};
}
void contracts() {
    cl::SignedMomentResult a,b;a.valid=b.valid=true;a.log_evidence=std::log(.25);b.log_evidence=std::log(.75);
    a.mean[0]=-1;b.mean[0]=1;a.covariance[0][0]=b.covariance[0][0]=2;
    std::vector<IntegratedBranch> branches{{0,0,1,a},{0,1,1,b}};const auto p=combine(branches);
    check(p.computed&&p.parts.size()==2,"all branch normalizers combined");check(std::abs(p.mean[0]-.5)<1e-14&&std::abs(p.covariance[0][0]-2.75)<1e-14,"independent total expectation and covariance identities");
    branches[1].moments.valid=false;check(!combine(branches).computed,"invalid rare branch withholds full mixture instead of renormalizing subset");
    const auto full=integrate(sc::generate(4,990902,sc::Profile::StochasticDrift),0);
    check(full.valid&&full.branches.size()==96&&full.nodes.size()==6,"full original six-by-sixteen fixture enumeration");
    double total=0;std::array<bool,96> seen{};for(size_t i=0;i<96;++i){const auto& branch=full.branches[i];check(branch.node<6&&branch.mask<16&&!seen[16*branch.node+branch.mask],"explicit original branch identity");seen[16*branch.node+branch.mask]=true;total+=full.posterior.parts[i].weight;}
    check(std::abs(total-1)<1e-12,"complete branch probability normalization");
    std::cout<<json{{"case","original_full_mixture_moment_contracts"},{"checks",checks},{"passed",true},{"qualified",false}}.dump()<<'\n';
}
}
int main(int argc,char** argv) {
    try {
        if(argc==1){contracts();return 0;}
        check(argc==5&&std::string(argv[1])=="--source"&&std::string(argv[3])=="--level","usage: test_relative_navigation_mixture_moments --source reference.json --level 3|4|5");
        const std::string level=argv[4];check(level=="3"||level=="4"||level=="5","level must be 3, 4 or 5");
        std::ifstream file(argv[2]);check(bool(file),"source unavailable");std::cout<<experiment(json::parse(file),unsigned(level[0]-'0')).dump()<<'\n';return 0;
    }catch(const std::exception& e){std::cerr<<"full mixture moment audit failed: "<<e.what()<<'\n';return 1;}
}
