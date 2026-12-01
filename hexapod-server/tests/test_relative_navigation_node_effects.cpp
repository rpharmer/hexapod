#include "support/relative_navigation_node_effects.hpp"
#include <fstream>
#include <iostream>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
unsigned checks{};
void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
cl::BlockPosterior fixture(unsigned nodes=2) {
    std::vector<std::vector<cl::BlockRecord>> chains(2);
    for(size_t c=0;c<2;++c)for(unsigned i=0;i<64;++i){cl::BlockRecord r;r.node=c;r.mean[0]=c?1:-1;r.mean[13]=c?.1:-.1;r.covariance[0][0]=.25;chains[c].push_back(r);}
    return cl::summarizeBlocks(std::move(chains),nodes,0);
}
cl::SharedTrajectoryPosterior candidate(double upper,double shift) {
    cl::SharedTrajectoryPosterior out;out.computed=true;
    for(unsigned node=0;node<2;++node){cl::SharedTrajectoryPart p;p.weight=node?upper:1-upper;p.mean[0]=(node?1:-1)+shift;p.mean[13]=node?.1:-.1;
        for(size_t i=0;i<15;++i)out.mean[i]+=p.weight*p.mean[i];
        out.parts.push_back(p);}
    return out;
}
unsigned originalMask(unsigned recent) {
    check(recent<16,"four-bit recent fault identity required");unsigned out=0;
    for(unsigned bit=0;bit<4;++bit)out|=((recent>>bit)&1)<<(3-bit);
    return out;
}
json earlyGroups(const sc::Fixture& f,const cl::SharedTrajectoryPosterior& expected) {
    check(f.records.size()==4,"joint fault census requires the pre-retirement four-frame prefix");
    cl::ContinuousInputTrajectory bank(cl::matchedCandidateSettings(false));
    check(bank.start(sc::nominal(0),sc::prior(),true),"tagged early bank initialization");
    for(unsigned end:{2U,4U}) {
        check(bank.beginWindow(sc::plan(end)),"tagged early capture plan");
        for(unsigned i=end-1;i<=end;++i)check(bank.predict(sc::nominal(i)),"tagged original prediction");
        for(unsigned i:{end,end-1})check(bank.update(f.records[i-1],sc::time(end)),"tagged original update");
    }
    const auto p=bank.posterior(sc::time(4));const auto& audit=bank.audit();
    check(p.computed&&p.mean==expected.mean&&p.covariance==expected.covariance&&p.parts==expected.parts,"tagged replay must equal original candidate exactly");
    check(audit.merges==0&&audit.components.size()==96&&p.parts.size()==96,"all six nodes and sixteen fault histories retained before first merge");
    json groups=json::array();std::array<bool,96> seen{};
    for(size_t i=0;i<audit.components.size();++i) {
        const auto& c=audit.components[i];const auto& part=p.parts[i];const unsigned mask=originalMask(c.recent);
        check(c.node<6&&!seen[16*c.node+mask]&&part.mean[13]==c.gain[0]&&part.mean[14]==c.gain[1],"explicit audited component identity unique and gain-matched");
        seen[16*c.node+mask]=true;
        groups.push_back({{"node",c.node},{"recent_mask",c.recent},{"original_raw_fault_mask",mask},
            {"raw_ids",{1,2,3,4}},{"log_weight",c.log_weight},{"weight",part.weight},{"mean",part.mean},{"covariance",part.covariance}});
    }
    return groups;
}
void contracts() {
    const std::vector<cl::Pair> gains{{-.1,0},{.1,0}};
    for(double upper:{.25,.5,.75})for(double shift:{0.,.2,1.}) {
        const auto out=cl::matchedNodeEffects(fixture(),candidate(upper,shift),gains);
        check(out.at("computed")==true,"all visited nodes decompose");
        const auto& a=out.at("axes")[0];
        check(std::abs(a.at("within_node_contribution").get<double>()-shift)<1e-13,"independent within-node shift identity");
        check(std::abs(a.at("node_weight_contribution").get<double>()-(2*upper-1))<1e-13,"independent node-weight shift identity");
        check(out.at("maximum_closure_error").get<double>()<1e-13,"total mean closes");
    }
    auto unvisited=candidate(.5,0);for(auto& p:unvisited.parts)p.weight*=.9;
    cl::SharedTrajectoryPart extra;extra.weight=.1;extra.mean[13]=.3;unvisited.parts.push_back(extra);
    const auto absent=cl::matchedNodeEffects(fixture(3),unvisited,{{-.1,0},{.1,0},{.3,0}});
    check(absent.at("computed")==false&&absent.at("axes").is_null(),"unvisited node withholds global decomposition");
    check(std::abs(absent.at("candidate_mass_on_unvisited_reference_nodes").get<double>()-.1)<1e-14,"unassessed candidate mass not deleted or renormalized");
    for(unsigned mutation=0;mutation<5;++mutation) {
        auto p=candidate(.5,0);if(mutation==0)p.parts[0].mean[13]=.4;if(mutation==1)p.parts[0].weight=-.1;if(mutation==2)p.mean[0]=1;
        if(mutation==3)p.mean[0]=NAN;
        if(mutation==4)p.parts[0].mean[0]=NAN;
        bool rejected=false;try{(void)cl::matchedNodeEffects(fixture(),p,gains);}catch(const std::exception&){rejected=true;}
        check(rejected,"incorrect gain, mass or global summary rejected");
    }
    for(unsigned mask=0;mask<16;++mask)check(originalMask(originalMask(mask))==mask,"original/recent identity reversal is an involution");
    check(originalMask(1)==8&&originalMask(2)==4&&originalMask(4)==2&&originalMask(8)==1,"raw acquisition bit identity not chronological recent-bit identity");
    const auto f=sc::generate(4,990902,sc::Profile::StochasticDrift);const auto fast=cl::runMatchedCandidate(f,false);
    check(earlyGroups(f,fast.posterior).size()==96,"all explicit pre-retirement joint identities emitted without pruning");
    std::cout<<json{{"case","matched_node_mean_decomposition_contracts"},{"checks",checks},{"passed",true},{"qualified",false}}.dump()<<'\n';
}
json experiment(const json& raw) {
    const auto fixture=cl::matchedCandidateFixture(raw);const auto source=cl::validatedCollapsedRecords(raw);
    const auto expected=json::parse(cl::reconstructedCoverage(source,raw.at("state_names"),cl::contextUnsigned(raw.at("seed"))).dump());
    check(raw.at("coverage_diagnostic")==expected,"original reference uncertainty audit failed");
    const auto fast=cl::runMatchedCandidate(fixture,false);check(fast.posterior.computed,"chronological comparison unavailable");
    std::vector<cl::Pair> gains;for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior)gains.push_back(node.gain);
    auto result=cl::matchedNodeEffects(source.posterior,fast.posterior,gains);
    result["case"]="original_prior_node_mean_decomposition";result["steps"]=raw.at("steps");result["seed"]=raw.at("seed");
    result["profile"]=raw.at("profile");result["stimulus_fnv1a64"]=raw.at("stimulus_fnv1a64");result["new_sampling_draws"]=0;
    result["early_joint_groups"]=fixture.records.size()==4?earlyGroups(fixture,fast.posterior):json(nullptr);
    result["truth_used_to_map_or_select_nodes"]=false;return result;
}
}
int main(int argc,char** argv) {
    try {
        if(argc==1){contracts();return 0;}
        check(argc==3&&std::string(argv[1])=="--source","usage: test_relative_navigation_node_effects --source reference.json");
        std::ifstream file(argv[2]);check(bool(file),"reference source unavailable");std::cout<<experiment(json::parse(file)).dump()<<'\n';return 0;
    }catch(const std::exception& error){std::cerr<<"node decomposition failed: "<<error.what()<<'\n';return 1;}
}
