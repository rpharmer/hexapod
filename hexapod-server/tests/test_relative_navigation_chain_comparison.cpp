#include "support/relative_navigation_chain_comparison.hpp"
#include <fstream>
#include <iostream>

namespace cl=test_local::relative_navigation::conditional_likelihood;
using json=nlohmann::json;
namespace {
unsigned checks=0;
void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
json fixture(uint64_t root,double offset) {
    std::vector<std::vector<cl::BlockRecord>> records(2);json traces=json::array();
    for(size_t c=0;c<2;++c){json rows=json::array();for(size_t i=0;i<64;++i){cl::BlockRecord r;for(size_t a=0;a<15;++a)r.mean[a]=offset+.01*(c+1)*std::sin(double(i+a));for(size_t a=0;a<6;++a)r.covariance[a][a]=1;r.node=i%2;r.labels=i%4;records[c].push_back(r);rows.push_back({{"iteration",i},{"retained",true},{"cold_state",r.mean},{"cold_motion_covariance",r.covariance},{"cold_node",r.node},{"cold_labels",std::to_string(r.labels)}});}traces.push_back({{"chain",c},{"rows",rows}});}
    const auto p=cl::summarizeBlocks(std::move(records),2,2);check(p.computed,"comparison synthetic source summary");json axes=json::array(),cdf=json::array(),left=json::array(),names=json::array();for(size_t a=0;a<15;++a){axes.push_back({{"truth",0.}});cdf.push_back(p.cdf(a,0));left.push_back(p.cdf(a,0,false));names.push_back(std::to_string(a));}
    json raw={{"schema_version",1},{"case","original_collapsed_evidence_temperature_bridge"},{"computed",true},{"failures",json::array()},
        {"temperature_target","pi(node)*phi(original_inputs)*p(labels|node)*Z_labels^beta*original_input_domain_indicator"},{"cold_only_posterior_samples",true},
        {"steps",4},{"seed",17},{"profile","drift"},{"stimulus_fnv1a64","19"},{"packet_ids",{1,2}},{"chains",2},{"draws_per_chain",64},{"warmup_per_chain",0},
        {"chain_seed_override",std::to_string(root)},{"temperature_ladder",{1.,0.}},{"state_names",names},{"temperature_traces",traces},{"mean",p.mean},{"covariance",p.covariance},
        {"label_probability",p.label_probability},{"node_probability",p.node_probability},{"cdf_at_truth",cdf},{"cdf_left_at_truth",left},{"coverage_diagnostic",{{"computed",true},{"axes",axes}}}};
    for(const char* flag:{"mixing_qualified","confidence_qualified","control_qualified","deadline_qualified","importance_weights","hypothesis_pruning"})raw[flag]=false;
    raw=json::parse(raw.dump()); // Same unsigned-integer decoding as saved sources.
    raw["coverage_diagnostic"]=cl::reconstructedCoverage(cl::validatedCollapsedRecords(raw),names,17);
    return json::parse(raw.dump());
}
void contracts() {
    const auto a=fixture(17,0),b=fixture(31,.1);const auto result=cl::compareCollapsedRuns(a,b);check(result.at("computed")==true&&result.at("combined_chains")==4&&result.at("retained_states")==256,"all complete repeat chains included");
    for(size_t i=0;i<15;++i){const double expected=.5*(a.at("mean")[i].get<double>()+b.at("mean")[i].get<double>());check(std::abs(result.at("axes")[i].at("pooled_mean").get<double>()-expected)<1e-14,"pooled means use both complete sources equally");check(std::abs(result.at("axes")[i].at("pooled_cdf_at_truth").get<double>()-.5*(a.at("cdf_at_truth")[i].get<double>()+b.at("cdf_at_truth")[i].get<double>()))<1e-14,"pooled CDF includes Gaussian motion and input atoms");}
    for(const auto& value:result.at("covariance")){const auto i=value.at("axes")[0].get<size_t>(),j=value.at("axes")[1].get<size_t>();const double expected=.5*(a.at("covariance")[i][j].get<double>()+b.at("covariance")[i][j].get<double>())+.25*(b.at("mean")[i].get<double>()-a.at("mean")[i].get<double>())*(b.at("mean")[j].get<double>()-a.at("mean")[j].get<double>());check(std::abs(value.at("pooled_covariance").get<double>()-expected)<1e-13,"pooled covariance includes between-source mean difference");}
    for(unsigned kind=0;kind<13;++kind){auto bad=b;if(kind==0)bad["chain_seed_override"]="17";if(kind==1)bad["stimulus_fnv1a64"]="20";if(kind==2)bad["temperature_traces"][1]["rows"].erase(63);if(kind==3)bad["temperature_traces"][0]["rows"][0]["cold_state"]={0.};if(kind==4)bad["temperature_traces"][0]["rows"][0]["cold_motion_covariance"][0][0]=-1.;if(kind==5)bad["mean"][0]=42.;if(kind==6)bad["cdf_at_truth"][0]=42.;if(kind==7)bad["confidence_qualified"]=true;if(kind==8)bad["temperature_traces"][0]["rows"][0]["retained"]=false;if(kind==9)bad["temperature_traces"][0]["rows"][0]["cold_labels"]="64";if(kind==10)bad["packet_ids"]={1,1};if(kind==11)bad["temperature_traces"][0]["rows"][0]["cold_state"][0]=NAN;if(kind==12)bad["coverage_diagnostic"]["axes"][0]["truth"]=1.;bool rejected=false;try{(void)cl::compareCollapsedRuns(a,bad);}catch(const std::exception&){rejected=true;}check(rejected,"invalid or duplicate-root repeat rejected without partial comparison");}
    check(result.at("new_random_draws")==0&&result.at("mixing_qualified")==false&&result.at("confidence_qualified")==false,"comparison never creates evidence or authority");
    const auto audit=cl::auditCollapsedRun(a);check(audit.at("computed")==true&&audit.at("retained_states")==128&&audit.at("new_sampling_draws")==0,"single source reconstructs every uncertainty event without sampling");
    for(const char* key:{"lower_025","upper_975","cdf_left","cdf_right","pit_uniform","randomized_pit"}){auto bad=a;bad["coverage_diagnostic"]["axes"][0][key]=42.;bool rejected=false;try{(void)cl::auditCollapsedRun(bad);}catch(const std::exception&){rejected=true;}check(rejected,"altered quantile/CDF/PIT rejected");}
    for(unsigned kind=0;kind<4;++kind){auto bad=a;if(kind==0)bad["coverage_diagnostic"]["axes"][0]["covered"]=false;if(kind==1)bad["coverage_diagnostic"]["joint_bonferroni_covered"]=false;if(kind==2)bad["coverage_diagnostic"]["pit_rng_seed"]="42";if(kind==3)bad["coverage_diagnostic"]["axes"][0]["pit_metric"]["batch_mean_mc_se_diagnostic"]=42.;bool rejected=false;try{(void)cl::auditCollapsedRun(bad);}catch(const std::exception&){rejected=true;}check(rejected,"altered uncertainty provenance or event rejected");}
    std::cout<<json{{"case","complete_collapsed_chain_comparison_contracts"},{"checks",checks},{"passed",true}}.dump()<<'\n';
}
}
int main(int argc,char** argv) {
    try{if(argc==1){contracts();return 0;}check(argc==3,"usage: test_relative_navigation_chain_comparison [first.json second.json | --audit source.json]");if(std::string(argv[1])=="--audit"){std::ifstream file(argv[2]);check(bool(file),"audit source unavailable");auto result=cl::auditCollapsedRun(json::parse(file));result["source_path"]=argv[2];std::cout<<result.dump()<<'\n';return 0;}std::ifstream first(argv[1]),second(argv[2]);check(bool(first)&&bool(second),"comparison source unavailable");const auto a=json::parse(first),b=json::parse(second);auto result=cl::compareCollapsedRuns(a,b);result["source_paths"]={argv[1],argv[2]};std::cout<<result.dump()<<'\n';return 0;}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}
