#include "support/relative_navigation_matched_candidate.hpp"
#include <chrono>
#include <fstream>
#include <iostream>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
json description(unsigned steps,uint64_t seed,bool missing) {
    const auto f=sc::generate(steps,seed,missing?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);
    uint64_t hash=14695981039346656037ULL;sc::hashFixture(hash,f);json ids=json::array(),truth=json::array();
    for(const auto& r:f.records)if(r.evidence==cl::Evidence::RawRetained)ids.push_back(r.packet.sequence);
    for(double value:f.truth.back())truth.push_back({{"truth",value}});
    return {{"steps",steps},{"seed",seed},{"profile",missing?"missing":"drift"},{"state_names",sc::names},
        {"stimulus_fnv1a64",std::to_string(hash)},{"packet_ids",ids},{"coverage_diagnostic",{{"axes",truth}}}};
}
void contracts() {
    for(bool missing:{false,true})for(uint64_t seed:{uint64_t(990902),UINT64_MAX}) {
        auto raw=description(16,seed,missing);const auto f=cl::matchedCandidateFixture(raw);
        check(f.records.size()==16,"full original fixture retained");
        for(unsigned kind=0;kind<8;++kind) {
            auto bad=raw;
            if(kind==0)bad["seed"]=0;
            if(kind==1)bad["profile"]="finite";
            if(kind==2)bad["steps"]=3;
            if(kind==3)bad["stimulus_fnv1a64"]="0";
            if(kind==4)bad["packet_ids"].erase(0);
            if(kind==5)bad["state_names"][0]="wrong";
            if(kind==6)bad["coverage_diagnostic"]["axes"][0]["truth"]=42.;
            if(kind==7)bad["coverage_diagnostic"]["axes"].erase(0);
            bool rejected=false;try{(void)cl::matchedCandidateFixture(bad);}catch(const std::exception&){rejected=true;}
            check(rejected,"mismatched data/law descriptor rejected");
        }
    }
    const auto s=cl::matchedCandidateSettings();const auto a=sc::continuousLoading(),b=sc::driftLoading();
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j) {
        check(s.initial_covariance[i][j]==a[i][0]*a[j][0]+a[i][1]*a[j][1],"original additive initial uncertainty");
        check(s.walk_density_covariance[i][j]==b[i][0]*b[j][0]+b[i][1]*b[j][1],"original additive process uncertainty");
    }
    check(!s.bounded_input_chart&&!s.cubature_measurement&&!s.joint_input_chart&&s.maximum_likelihood_fraction==1&&s.recent_fault_slots==4,
          "no changed-prior, likelihood, or memory rescue");
    for(bool adaptive:{false,true}) {
        const auto f=sc::generate(4,990902,sc::Profile::StochasticDrift);
        const auto x=cl::runMatchedCandidate(f,adaptive),y=cl::runMatchedCandidate(f,adaptive);
        check(x.report==y.report&&x.posterior.mean==y.posterior.mean,"chronological matched replay deterministic");
        check(x.report.at("timeline").size()==2,"every scheduled endpoint recorded");
        auto invalid=sc::generate(16,990902,sc::Profile::StochasticDrift);
        invalid.records[0].packet.interval_qualified=false;
        const auto fenced=cl::runMatchedCandidate(invalid,adaptive);
        check(!fenced.posterior.computed&&fenced.report.at("failure").at("frame")==2,
              "invalid raw packet fences model at first operation, not a late silent loss");
        check(fenced.report.at("timeline").size()==8,"all later failure endpoints stay in denominator");
        for(const auto& endpoint:fenced.report.at("timeline"))
            check(endpoint.at("computed")==false&&endpoint.at("mean").is_null()&&endpoint.at("covariance").is_null(),
                  "fenced stream never substitutes last-good state");
        const auto gaps=cl::runMatchedCandidate(sc::generate(16,990902,sc::Profile::StochasticDriftGaps),adaptive);
        check(gaps.report.at("model_survived")==true&&gaps.posterior.computed,"declared exogenous outage does not fence model");
        for(unsigned frame:{10U,12U})check(gaps.report.at("timeline")[frame/2-1].at("computed")==false&&
            gaps.report.at("timeline")[frame/2-1].at("model_valid")==true,"outage withholding distinct from failure");
        check(gaps.report.at("timeline")[6].at("computed")==true,"first fresh post-outage endpoint recovers without reset");
    }
    // Correlated two-node/multimode population, including exactly one rare
    // node/label group. Conditional motion covariance cannot be thrown away.
    std::vector<std::vector<cl::BlockRecord>> records(2);
    for(size_t c=0;c<2;++c)for(size_t k=0;k<64;++k) {
        cl::BlockRecord r;r.node=k%2;r.labels=k?uint64_t(k%4)<<60:0;
        for(size_t i=0;i<13;++i)r.mean[i]=.1*(i+1)*std::sin(double(k+c));
        r.mean[13]=r.node?.1:-.1;r.mean[14]=r.node?.2:-.2;
        for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)r.covariance[i][j]=.01*(i+1)*(j+1)+(i==j?.1:0);
        if(c==1&&k==63)r.labels=uint64_t(15)<<60;
        records[c].push_back(r);
    }
    const auto p=cl::summarizeBlocks(records,2,64);check(p.computed,"synthetic posterior valid with bit63 label");
    for(unsigned width:{0U,4U}) {
        const auto q=cl::projectMatchedRecords(p,width);
        check(q.computed&&q.parts.size()<=(width?32U:2U),"bounded declared group count");
        for(size_t i=0;i<15;++i) {
            check(std::abs(q.mean[i]-p.mean[i])<1e-12,"projection preserves mean including rare groups");
            for(size_t j=0;j<15;++j)check(std::abs(q.covariance[i][j]-p.covariance[i][j])<1e-12,"projection preserves complete covariance");
        }
        check(q.cdf(13,-.1,false)==0&&q.cdf(13,-.1)==.5,"gain atoms not blurred by numerical variance");
        auto reversed=records;std::reverse(reversed.begin(),reversed.end());for(auto& chain:reversed)std::reverse(chain.begin(),chain.end());
        const auto z=cl::projectMatchedRecords(cl::summarizeBlocks(reversed,2,64),width);
        for(size_t i=0;i<15;++i)check(std::abs(z.cdf(i,.03)-q.cdf(i,.03))<1e-12,"projection insensitive to record order within roundoff");
        const auto metrics=cl::matchedFunctionalComparison(p,q,{});check(metrics.at("computed")==true&&metrics.at("axes").size()==15,"complete effects include every state");
        if(width) {
            bool singleton=false;for(const auto& part:q.parts)singleton=singleton||part.weight==1./128;
            check(singleton,"singleton rare group contributes without pruning");
        }
    }
    for(unsigned labels:{0U,1U,4U,63U,64U}) {
        auto r=records;for(auto& chain:r)for(auto& v:chain)v.labels=0;
        const auto source=cl::summarizeBlocks(r,2,labels);
        check(cl::projectMatchedRecords(source,4).parts.size()==2,"empty/short/full label sets safe");
    }
    cl::SharedTrajectoryPosterior absent;absent.reason="fenced";
    const auto missing=cl::matchedFunctionalComparison(p,absent,{});
    check(missing.at("computed")==false&&missing.at("axes").is_null(),"unavailable candidate is not a zero-error score");
    bool rejected=false;try{(void)cl::projectMatchedRecords(p,3);}catch(const std::exception&){rejected=true;}
    check(rejected,"undeclared projection grouping rejected");
    std::cout<<json{{"case","matched_candidate_contracts"},{"checks",checks},{"passed",true},{"qualified",false}}.dump()<<'\n';
}
json experiment(const json& raw,bool adaptive) {
    const auto start=std::chrono::steady_clock::now();
    const auto f=cl::matchedCandidateFixture(raw);
    const auto source=cl::validatedCollapsedRecords(raw);
    const auto expected=json::parse(cl::reconstructedCoverage(source,raw.at("state_names"),cl::contextUnsigned(raw.at("seed"))).dump());
    check(raw.at("coverage_diagnostic")==expected,"source uncertainty audit failed");
    const auto candidate_start=std::chrono::steady_clock::now();auto candidate=cl::runMatchedCandidate(f,adaptive);
    candidate.report["wall_seconds"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-candidate_start).count();
    candidate.report["comparison"]=cl::matchedFunctionalComparison(source.posterior,candidate.posterior,source.truth);
    json projections=json::array();
    for(unsigned width:{0U,4U}) {
        const auto q=cl::projectMatchedRecords(source.posterior,width);
        projections.push_back({{"grouping",width?"node_and_last_four_raw_labels":"node"},{"recent_fault_width",width},
            {"components",q.parts.size()},{"comparison",cl::matchedFunctionalComparison(source.posterior,q,source.truth)}});
    }
    return {{"schema_version",1},{"case","matched_law_candidate_screen"},{"seed",raw.at("seed")},{"steps",raw.at("steps")},
        {"profile",raw.at("profile")},{"stimulus_fnv1a64",raw.at("stimulus_fnv1a64")},{"packet_ids",raw.at("packet_ids")},
        {"same_original_input_assumptions",true},{"exact_posterior_claim",false},{"bounded_chart_prior",false},
        {"candidate",candidate.report},{"reference_projections",projections},
        {"retained_reference_states",source.posterior.chains.size()*source.posterior.chains[0].size()},
        {"new_sampling_draws",0},{"new_truth_histories",0},{"truth_used_to_group_or_fit",false},
        {"reference_projection_is_a_filter",false},{"reference_projection_is_domain_safe_density",false},
        {"confidence_qualified",false},{"control_qualified",false},{"deadline_qualified",false},
        {"wall_seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()}};
}
}
int main(int argc,char** argv) {
    try {
        if(argc==1){contracts();return 0;}
        check(argc==5&&std::string(argv[1])=="--source"&&std::string(argv[3])=="--update",
              "usage: test_relative_navigation_matched_candidate --source reference.json --update single-linearization|adaptive-fractions");
        const std::string update=argv[4];check(update=="single-linearization"||update=="adaptive-fractions","unsupported matched update");
        std::ifstream file(argv[2]);check(bool(file),"reference source unavailable");
        auto result=experiment(json::parse(file),update=="adaptive-fractions");result["source_path"]=argv[2];std::cout<<result.dump()<<'\n';return 0;
    }catch(const std::exception& error){std::cerr<<"matched candidate failed: "<<error.what()<<'\n';return 1;}
}
