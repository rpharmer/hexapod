#include "support/relative_navigation_matched_candidate.hpp"
#include "support/relative_navigation_fault_paths.hpp"
#include "support/relative_navigation_fault_input_grid.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <set>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
namespace rn=test_local::relative_navigation;
using json=nlohmann::json;
namespace {
unsigned checks{};
void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
struct Query {size_t axis{};double value{};bool inclusive{};std::string kind;};
double cdf(const cl::CollapsedGaussian& c,const Query& q) {
    const double variance=q.axis<6?c.covariance[q.axis][q.axis]:0;
    if(variance<0)return NAN;
    return variance>0?.5*std::erfc((c.mean[q.axis]-q.value)/std::sqrt(2*variance)):
        double(q.inclusive?q.value>=c.mean[q.axis]:q.value>c.mean[q.axis]);
}
bool validCdfs(const std::vector<Query>& queries,const std::vector<double>& values) {
    if(queries.size()!=values.size())return false;
    for(double value:values)if(!std::isfinite(value)||value<0||value>1)return false;
    for(size_t a=0;a<queries.size();++a)for(size_t b=0;b<queries.size();++b)
        if(queries[a].axis==queries[b].axis&&(queries[a].value<queries[b].value||
           (queries[a].value==queries[b].value&&!queries[a].inclusive&&queries[b].inclusive))&&values[a]>values[b])return false;
    return true;
}
json experiment(const json& raw,const cl::FaultInputGrid& grid,unsigned points,unsigned paths,const json& streams,const std::string& fault_rule) {
    const auto start=std::chrono::steady_clock::now();const auto fixture=cl::matchedCandidateFixture(raw);
    const unsigned steps=unsigned(fixture.records.size());check(steps==4||steps==8||steps==16||steps==64,"declared 4/8/16/64 prefix required");
    check((points==128||points==512||points==2048)&&(paths==8||paths==32),"declared input and fault path budgets required");
    check(fault_rule=="iid"||fault_rule=="shifted-net"||fault_rule=="all-observation","declared conditional fault integration rule required");
    check(streams.at("schema_version")==1&&streams.at("node_seeds").is_array()&&streams.at("node_seeds").size()==6,"six declared node streams required");
    std::set<uint64_t> roots;for(const auto& value:streams.at("node_seeds")){check(value.is_number_unsigned(),"uint64 stream seed required");roots.insert(value.get<uint64_t>());}
    check(roots.size()==6,"distinct node streams required");
    unsigned retained=0;for(const auto& r:fixture.records)retained+=r.evidence==cl::Evidence::RawRetained;
    const size_t planned=6*size_t(points)*paths;check(planned<=300000,"fixed conditional output state budget");
    const auto quadrature=cl::faultInputRule(2+2*steps,points,grid);check(quadrature.size()==points,"all input directions retained, no missing dimensions filled");
    std::vector<Query> queries;
    for(size_t axis=0;axis<15;++axis){const auto& a=raw.at("coverage_diagnostic").at("axes")[axis];
        queries.push_back({axis,a.at("lower_025"),true,"reference_lower_025"});queries.push_back({axis,a.at("upper_975"),true,"reference_upper_975"});
        queries.push_back({axis,a.at("truth"),false,"truth_left"});queries.push_back({axis,a.at("truth"),true,"truth_right"});}
    cl::SignedMoments moments;cl::ShapeQueries functions(queries.size());cl::FaultWeightAudit total_weights,input_weights;
    json nodes=json::array();size_t node=0,total_paths=0,domain_zero=0;bool complete=true;
    const auto integration_start=std::chrono::steady_clock::now();
    for(const auto& scenario:sc::prior())for(const auto& prior:scenario.conditional_prior) {
        cl::LatentTrajectory original(cl::matchedCandidateSettings(false),scenario,prior,sc::nominal(0));
        for(unsigned end=2;end<=steps;end+=2){check(original.declare(sc::plan(end)),"original fault path plan");
            for(unsigned i=end-1;i<=end;++i)check(original.predict(sc::nominal(i)),"original fault path process");
            for(unsigned i=end-1;i<=end;++i)check(original.update(fixture.records[i-1],sc::time(end)),"original fault path factors");}
        const cl::CollapsedMotionModel model(original);check(model.valid()&&model.inputDimension()==2+2*steps,"complete original input split");
        const uint64_t draws_per_point=fault_rule=="shifted-net"?retained:uint64_t(paths)*(retained+(fault_rule=="all-observation"?1:0));
        cl::FaultPathRandom random{streams.at("node_seeds")[node].get<uint64_t>(),0,uint64_t(points)*draws_per_point};
        cl::FaultWeightAudit node_weights,node_input_weights;std::set<uint64_t> seen_masks;double minimum_ess=double(paths),mean_ess=0;
        size_t valid_points=0,zero_points=0,cache_hits=0,density_evaluations=0;bool valid=true;std::string failure;
        for(const auto& q:quadrature) {
            check(q.weight>0,"positive probability quadrature only");const auto p=model.point(q.input,false,true);
            if(!p.valid){std::vector<double> full;cl::LatentTrajectory::Evaluation evaluation;cl::LatentTrajectory::Failure why;
                if(!model.expand(q.input,full)||original.evaluate(full,evaluation,false,&why)){valid=false;failure="unclassified_input_failure";break;}
                const std::string reason=why.reason;if(reason!="initial_input_out_of_domain"&&reason!="predicted_input_out_of_domain"&&reason!="exposure_projection_out_of_domain"){valid=false;failure=reason;break;}
                ++zero_points;++domain_zero;continue;}
            ++valid_points;cl::FaultWeightAudit point_weights;std::vector<uint64_t> shifts;
            if(fault_rule=="shifted-net")for(unsigned at=0;at<retained;++at)shifts.push_back(random.bits()>>12);
            std::optional<cl::AllObservationFaultPaths> all;
            if(fault_rule=="all-observation"){all.emplace(p,original.faultModel());if(!all->proposal.valid){valid=false;failure="all_observation_preparation_failed";break;}}
            for(unsigned path=0;path<paths;++path) {
                cl::ShiftedFaultNetBits net{grid.words[path],shifts};
                const auto sampled=all?all->sample(random):fault_rule=="iid"?cl::sampleMotionFaultPath(p,original.faultModel(),random):cl::sampleMotionFaultPath(p,original.faultModel(),net);
                if(fault_rule=="shifted-net")check(net.at==retained,"every retained fault coordinate consumed");
                if(!sampled.valid){valid=false;failure=sampled.reason;break;}
                const auto& c=sampled.component;const double log=c.log_weight+std::log(scenario.weight*prior.weight);
                std::vector<double> values;for(const auto& query:queries)values.push_back(cdf(c,query));
                if(!moments.add(q.weight/paths,log,c.mean,c.covariance)||!functions.add(q.weight/paths,log,values)||
                   !point_weights.add(c.log_weight)||!node_weights.add(c.log_weight)||!total_weights.add(log+double(std::log(q.weight/paths)))){valid=false;failure="nonfinite_integral";break;}
                ++total_paths;seen_masks.insert(c.fault_mask);
            }
            if(all){cache_hits+=all->cache_hits;density_evaluations+=all->density_evaluations;}
            if(!valid)break;
            const double log_point=double(point_weights.scale+std::log(point_weights.sum/paths));
            if(!node_input_weights.add(log_point)||!input_weights.add(log_point+std::log(scenario.weight*prior.weight)+double(std::log(q.weight)))){valid=false;failure="invalid_input_weight_audit";break;}
            minimum_ess=std::min(minimum_ess,point_weights.ess());mean_ess+=point_weights.ess();
        }
        complete=complete&&valid&&valid_points+zero_points==points;
        nodes.push_back({{"node",node},{"computed",valid},{"failure",failure},{"valid_input_points",valid_points},{"domain_zero_points",zero_points},
            {"point_local_history_cache_hits",cache_hits},{"full_mixture_density_evaluations",density_evaluations},
            {"stream_seed",streams.at("node_seeds")[node]},{"bit_draws",random.draws},{"maximum_bit_draws",random.maximum},
            {"observed_distinct_masks",seen_masks.size()},{"unseen_histories_not_zero_probability",true},
            {"original_input_weight_concentration_ESS",node_input_weights.ess()},
            {"minimum_conditional_path_ESS",minimum_ess},{"mean_conditional_path_ESS",valid_points?mean_ess/valid_points:0},{"node_path_ESS_diagnostic",node_weights.ess()}});
        ++node;
    }
    const double kernel=std::chrono::duration<double>(std::chrono::steady_clock::now()-integration_start).count();
    const auto value=moments.finish();const auto probabilities=functions.finish();complete=complete&&value.valid;
    const bool probabilities_valid=complete&&validCdfs(queries,probabilities);
    if(complete)check(std::abs(value.log_evidence-double(functions.scale+std::log(functions.mass)))<1e-10,"functional and moment evidence normalization");
    const auto reference=cl::validatedCollapsedRecords(raw).posterior;const auto fast=cl::runMatchedCandidate(fixture,false).posterior;
    check(fast.computed,"unchanged chronological comparator");json probes=json::array();double maximum=0,fast_maximum=0,max_mean=0;
    for(size_t i=0;i<queries.size();++i){const auto& q=queries[i];const double ref=reference.cdf(q.axis,q.value,q.inclusive),old=fast.cdf(q.axis,q.value,q.inclusive);
        const double probability=complete&&probabilities.size()==queries.size()?probabilities[i]:NAN;
        if(std::isfinite(probability))maximum=std::max(maximum,std::abs(probability-ref));
        fast_maximum=std::max(fast_maximum,std::abs(old-ref));
        probes.push_back({{"axis",sc::names[q.axis]},{"kind",q.kind},{"value",q.value},{"inclusive",q.inclusive},
            {"candidate_cdf_raw",std::isfinite(probability)?json(probability):json(nullptr)},{"reference_cdf",ref},{"chronological_cdf",old}});}
    if(complete)for(size_t axis=0;axis<15;++axis)if(reference.covariance[axis][axis]>0)
        max_mean=std::max(max_mean,std::abs(value.mean[axis]-reference.mean[axis])/std::sqrt(reference.covariance[axis][axis]));
    return {{"schema_version",1},{"case","bounded_conditional_fault_paths"},{"status",complete?"completed":"numerically_unresolved"},{"computed",complete},
        {"steps",steps},{"seed",raw.at("seed")},{"profile",raw.at("profile")},{"stimulus_fnv1a64",raw.at("stimulus_fnv1a64")},
        {"points_per_node",points},{"paths_per_point",paths},{"fault_rule",fault_rule},{"raw_count",retained},{"input_dimension",2+2*steps},
        {"planned_conditional_output_states",planned},{"actual_conditional_output_states",total_paths},{"maximum_conditional_output_states",300000},
        {"mean",complete?json(value.mean):json(nullptr)},{"covariance",complete?json(value.covariance):json(nullptr)},
        {"log_evidence",complete?json(value.log_evidence):json(nullptr)},{"nodes",nodes},{"CDF_probes",probes},{"CDF_probes_valid",probabilities_valid},
        {"maximum_raw_CDF_difference",complete?json(maximum):json(nullptr)},{"maximum_chronological_CDF_difference",fast_maximum},
        {"maximum_mean_difference_over_reference_SD",complete?json(max_mean):json(nullptr)},
        {"reference_mean",reference.mean},{"reference_covariance",reference.covariance},{"global_path_ESS_diagnostic",total_weights.ess()},
        {"original_input_weight_concentration_ESS",input_weights.ess()},
        {"integration_seconds",kernel},{"total_seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()},
        {"domain_zero_points",domain_zero},{"hypotheses_pruned",0},{"resampling",false},{"new_truth_histories",0},
        {"importance_weights_are_target_over_predictive_proposal",fault_rule!="all-observation"},{"importance_weights_are_target_over_entire_proposal",true},{"unseen_histories_not_zero_probability",true},
        {"self_normalized_ratios_not_unbiased",true},{"finite_path_error_bound_available",false},{"fixed_input_net_error_bound_available",false},
        {"within_point_fault_paths_dependent",fault_rule=="shifted-net"},{"ESS_is_weight_concentration_not_independent_sample_count",true},
        {"reference_MC_error_separate",true},{"confidence_qualified",false},{"control_qualified",false},{"deadline_qualified",false}};
}
cl::CollapsedMotionPoint toy() {
    cl::CollapsedMotionPoint p;p.valid=true;p.joint_mean=std::vector<double>(14);p.joint_covariance=cl::TrajectorySquare(14);
    for(size_t i=0;i<14;++i)for(size_t j=0;j<14;++j)p.joint_covariance[i][j]=.001+(i==j?.003:0);
    for(size_t at=0;at<4;++at){cl::CollapsedMotionPoint::Packet packet;packet.sequence=at+1;packet.camera={{{.002,0},{0,.002}}};packet.observed={.02*double(at),-.01*double(at)};p.packets.push_back(packet);}
    return p;
}
void contracts() {
    const auto point=toy();cl::FaultModel faults;faults.declared=true;faults.probability=.15;faults.covariance={{{.03,0},{0,.03}}};
    const auto exact=cl::enumerateMotionFaults(point,faults,4);check(exact.valid&&exact.components.size()==16,"exhaustive contract fixture");
    double proposal_mass=0,weighted_mass=0;std::array<double,6> first{};
    for(const auto& c:exact.components){const double q=cl::predictiveFaultLogDensity(point,faults,c.fault_mask);check(std::isfinite(q),"predictive proposal covers every supported history");
        proposal_mass+=std::exp(q);const double w=std::exp(q)*std::exp(c.log_weight-q-exact.log_evidence);weighted_mass+=w;
        for(size_t a=0;a<6;++a)first[a]+=w*c.mean[a];}
    check(std::abs(proposal_mass-1)<1e-12&&std::abs(weighted_mass-1)<1e-12,"proposal normalized and target/proposal recovers full evidence");
    for(size_t a=0;a<6;++a){double expected=0;for(const auto& c:exact.components)expected+=std::exp(c.log_weight-exact.log_evidence)*c.mean[a];check(std::abs(first[a]-expected)<1e-14,"full-law expectation identity");}
    // Unit-test bits only, not a scientific replication or truth history.
    cl::FaultPathRandom random{927401,0,4096};
    for(size_t draw=0;draw<128;++draw){const auto path=cl::sampleMotionFaultPath(point,faults,random);check(path.valid,"existing bounded predictive path kernel");
        const auto found=std::find_if(exact.components.begin(),exact.components.end(),[&](const auto& c){return c.fault_mask==path.component.fault_mask;});
        check(found!=exact.components.end(),"sample mask maps to exact history ID, not storage position");
        const auto& target=*found;const double q=cl::predictiveFaultLogDensity(point,faults,path.component.fault_mask);
        check(std::abs(q-path.log_proposal_probability)<1e-12&&std::abs(target.log_weight-q-path.component.log_weight)<1e-12,"drawn path exact likelihood and probability correction");
        check(path.component.mean==target.mean&&path.component.covariance==target.covariance,"analytic motion conditional unchanged");}
    check(random.draws==512,"one bit draw per raw label");
    for(double probability:{0.,1.}){faults.probability=probability;const auto path=cl::sampleMotionFaultPath(point,faults,random);
        check(path.valid&&path.component.fault_mask==(probability==0?0:15),"deterministic fault law endpoints");
        check(cl::predictiveFaultLogDensity(point,faults,path.component.fault_mask)==0,"deterministic proposal normalization");}
    cl::FaultPathRandom exhausted{1,0,0};bool refused=false;try{exhausted.bits();}catch(const std::runtime_error&){refused=true;}check(refused,"hard draw budget refuses before draw");
    faults.probability=.15;check(std::isnan(cl::predictiveFaultLogDensity(point,faults,16)),"invalid mask rejected");
    cl::AllObservationFaultPaths all(point,faults);check(all.proposal.valid,"all-observation proposal frozen before sampling");
    double all_mass=0,all_target=0;
    for(const auto& c:exact.components){const double log=all.proposal.logDensity(point,faults,c.fault_mask);check(std::isfinite(log),"full defensive proposal covers every history");
        all_mass+=std::exp(log);all_target+=std::exp(log)*std::exp(c.log_weight-log-exact.log_evidence);}
    check(std::abs(all_mass-1)<1e-12&&std::abs(all_target-1)<1e-12,"entire proposal mixture normalized and full original evidence recovered");
    for(unsigned draw=0;draw<128;++draw){auto uncached_random=random;const auto cached=all.sample(random),uncached=all.proposal.sample(point,faults,uncached_random);
        check(cached.valid&&uncached.valid&&random.state==uncached_random.state,"memoization preserves original proposal draws bit-for-bit");
        check(cached.component.fault_mask==uncached.component.fault_mask&&cached.component.log_weight==uncached.component.log_weight&&
              cached.component.mean==uncached.component.mean&&cached.component.covariance==uncached.component.covariance,"cache preserves exact mixture density, weight, motion and covariance");
        const auto target=std::find_if(exact.components.begin(),exact.components.end(),[&](const auto& c){return c.fault_mask==cached.component.fault_mask;});
        check(target!=exact.components.end()&&std::abs(target->log_weight-cached.log_proposal_probability-cached.component.log_weight)<1e-12,"all-observation density correction agrees with exhaustive target");}
    check(all.cache_hits>0&&all.cache_hits+all.density_evaluations==128,"only point-local repeated work memoized; every path still contributes");
    for(double probability:{0.,1.}){auto f=faults;f.probability=probability;cl::AllObservationFaultPaths deterministic(point,f);
        const auto path=deterministic.sample(random);check(path.valid&&path.component.fault_mask==(probability==0?0:15)&&path.log_proposal_probability==0,"all-observation deterministic fault law endpoints");}
    cl::FaultWeightAudit audit;check(audit.add(1000)&&audit.add(1000)&&audit.ess()==2&&!audit.add(NAN),"stable ESS is diagnostic, not error bound");
    for(unsigned count:{8U,32U})for(uint64_t shift:{uint64_t(0),uint64_t(123456789),uint64_t((1ULL<<52)-1)}) {
        std::set<unsigned> strata;const std::vector<uint64_t> shifts{shift};
        for(unsigned k=0;k<count;++k){const std::vector<uint32_t> row{uint32_t(uint64_t(k)*(1ULL<<30)/count)};cl::ShiftedFaultNetBits net{row,shifts};
            const uint64_t word=net.bits()>>12;const double uniform=std::ldexp(double(word)+.5,-52);
            check(uniform>0&&uniform<1&&net.at==1,"shifted word uses unchanged open midpoint-uniform grid");
            strata.insert(unsigned(word/(uint64_t(1)<<52>>unsigned(std::log2(count)))));
            bool exhausted=false;try{net.bits();}catch(const std::runtime_error&){exhausted=true;}check(exhausted,"net dimension exhaustion rejects instead of recycling bits");}
        check(strata.size()==count,"digital XOR preserves each dyadic first-coordinate stratum");
    }
    const std::vector<Query> atoms{{10,.1,false,"left"},{10,.1,true,"right"},{10,.2,true,"upper"}};
    check(validCdfs(atoms,{.2,.3,.4})&&!validCdfs(atoms,{.3,.2,.4})&&!validCdfs(atoms,{.2,.4,.3}),"atom and distinct-threshold CDF ordering");
    json grid={{"schema_version",2},{"dimensions",130},{"base_points",1024},{"bits",30},{"kind","fixed_digital_shift_Sobol_words"},
        {"random_scramble",false},{"shift_multiplier",2654435769ULL},{"words",std::vector<std::vector<uint64_t>>(1024,std::vector<uint64_t>(130,1234567))}};
    const cl::FaultInputGrid full(grid);check(full.valid&&full.dimensions==130,"full original 64-frame innovation grid schema");
    const auto long_points=cl::faultInputRule(130,128,full);check(long_points.size()==128,"64-frame quadrature retains every innovation direction");
    for(size_t k=0;k<128;k+=2)for(size_t j=0;j<130;++j)check(long_points[k].input[j]==-long_points[k+1].input[j]&&long_points[k].input[j]!=0,"all long-history dimensions paired, not zero-filled");
    grid["schema_version"]=1;grid["dimensions"]=34;for(auto& row:grid["words"])while(row.size()>34)row.erase(row.size()-1);
    const cl::FaultInputGrid short_grid(grid);const cl::ShapeSobolGrid original_grid(grid);
    for(unsigned count:{128U,512U,2048U}){const auto old=cl::shapeRule(34,"sobol"+std::to_string(count),&original_grid),now=cl::faultInputRule(34,count,short_grid);
        check(old.size()==now.size()&&now.size()==count,"short rule original point count unchanged");
        for(size_t k=0;k<now.size();++k)check(old[k].input==now[k].input&&old[k].weight==now[k].weight,"short-grid transform and weights bit-identical");}
    check(cl::faultInputRule(130,128,short_grid).empty()&&cl::faultInputRule(131,128,full).empty(),"insufficient dimensions refuse instead of deleting uncertainty");
    grid["schema_version"]=2;check(!cl::FaultInputGrid(grid).valid,"version/dimension mismatch rejected");
    std::cout<<json{{"case","bounded_fault_path_contracts"},{"checks",checks},{"passed",true},{"confidence_qualified",false}}.dump()<<'\n';
}
}
int main(int argc,char** argv) {
    try{if(argc==1){contracts();return 0;}
        check((argc==11||argc==13)&&std::string(argv[1])=="--source"&&std::string(argv[3])=="--grid"&&std::string(argv[5])=="--points"&&std::string(argv[7])=="--paths"&&std::string(argv[9])=="--streams",
            "usage: test_relative_navigation_fault_paths --source reference.json --grid grid.json --points 128|512|2048 --paths 8|32 --streams streams.json [--fault-rule iid|shifted-net|all-observation]");
        if(argc==13)check(std::string(argv[11])=="--fault-rule","unexpected argument");
        check((std::string(argv[6])=="128"||std::string(argv[6])=="512"||std::string(argv[6])=="2048")&&(std::string(argv[8])=="8"||std::string(argv[8])=="32"),"invalid bounded budgets");
        std::ifstream source(argv[2]),data(argv[4]),streams(argv[10]);check(bool(source)&&bool(data)&&bool(streams),"source, grid or streams unavailable");
        const cl::FaultInputGrid grid(json::parse(data));check(grid.valid,"invalid frozen grid");
        std::cout<<experiment(json::parse(source),grid,unsigned(std::stoul(argv[6])),unsigned(std::stoul(argv[8])),json::parse(streams),argc==13?argv[12]:"iid").dump()<<'\n';return 0;
    }catch(const std::exception& e){std::cerr<<"bounded fault paths failed: "<<e.what()<<'\n';return 1;}
}
