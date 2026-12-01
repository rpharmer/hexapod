#include "support/relative_navigation_subspace_chain.hpp"
#include "support/relative_navigation_matched_candidate.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <set>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
size_t checks{};void check(bool pass,const char* what){++checks;if(!pass)throw std::runtime_error(what);}
struct Bank {std::vector<cl::LatentTrajectory> originals;std::vector<cl::JointMarginalNode> nodes;size_t inputs{},dimension{};};
Bank build(const sc::Fixture& fixture,const std::shared_ptr<cl::SubspaceChainBudget>& budget){
    Bank bank;std::vector<double> probabilities;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
        cl::LatentTrajectory model(cl::matchedCandidateSettings(false),scenario,node,sc::nominal(0));
        for(unsigned end=2;end<=fixture.records.size();end+=2){check(model.declare(sc::plan(end)),"plan");
            for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"process");
            for(unsigned i=end-1;i<=end;++i)check(model.update(fixture.records[i-1],sc::time(end)),"packet");}
        probabilities.push_back(scenario.weight*node.weight);bank.originals.push_back(std::move(model));}
    check(cl::buildSubspaceJointNodes(bank.originals,probabilities,budget,bank.nodes),"subspace joint bank");
    check(bank.nodes.size()==6,"six subspace nodes");
    for(const auto& n:bank.nodes)check(n.problem.valid()&&n.rechart,"subspace node valid with rechart");
    bank.inputs=cl::CollapsedMotionModel(bank.originals.front()).inputDimension();
    bank.dimension=bank.nodes.front().problem.dimension;
    check(bank.dimension>bank.inputs,"motion subspace coordinates retained");
    return bank;
}
void contracts(){
    auto budget=std::make_shared<cl::SubspaceChainBudget>();const auto bank=build(sc::generate(4,991019,sc::Profile::StochasticDrift),budget);
    std::vector<cl::JointMarginalNode> identical;
    check(cl::buildSubspaceJointNodes({bank.originals.front(),bank.originals.front()},{.5,.5},budget,identical),"identical-chart control bank");
    const cl::CollapsedMotionModel original(bank.originals.front());const auto basis=cl::measurementSubspace(original.point(std::vector<double>(bank.inputs),false,true));
    std::vector<double> coordinates(bank.dimension);for(size_t j=bank.inputs;j<coordinates.size();++j)coordinates[j]=.2*std::sin(double(j));
    const auto unchanged=coordinates;sc::Random null_random{981043};const uint64_t before_words=null_random.state;
    check(identical[0].rechart(0,1,coordinates,null_random),"identical chart bridge computes");
    for(size_t j=0;j<coordinates.size();++j)check(std::abs(coordinates[j]-unchanged[j])<1e-12,"null draw cannot alter the measured coordinates in an identical chart");
    const uint64_t words=(null_random.state-before_words)*0xf1de83e19937733dULL;
    check(words==2*(basis.motion_dimension-basis.retained_dimension),"one normal per null coordinate, shared across all physical rows");
    cl::JointMarginalChain chain(bank.nodes);std::vector<double> zero(bank.dimension);
    check(chain.start(0,zero),"chart chain starts");sc::Random random{891043};cl::JointMarginalRecord record;
    for(unsigned i=0;i<16;++i){const auto before=chain.innovations();check(chain.scan(random,false,256,record,bank.inputs,bank.dimension),"motion subspace scan");
        for(size_t j=0;j<bank.inputs;++j)check(chain.innovations()[j]==before[j],"inputs fixed in motion scan");
        check(chain.scan(random,true,256,record,0,bank.inputs),"input and node scan");
        const auto& coordinates=chain.innovations();const cl::CollapsedMotionModel model(bank.originals[chain.node()]);
        const auto point=model.point({coordinates.begin(),coordinates.begin()+bank.inputs},false,true);
        const auto basis=cl::measurementSubspace(point);const auto evaluated=cl::evaluateMeasurementSubspace(basis,bank.originals[chain.node()].faultModel(),{coordinates.begin()+bank.inputs,coordinates.end()});
        check(evaluated.valid&&record.sample.mean==evaluated.mean&&record.sample.covariance==evaluated.covariance,"record retains independently reconstructed nullspace mean and covariance");}
    check(budget->cached_bases>0&&budget->basis_builds>0,"cache reuses only identical node/input charts");
    // The shared-m and common-z parameterizations have different conditionals;
    // a difference alone is not evidence that either target is incorrect.
    std::vector<double> bridge=chain.innovations();const size_t from=chain.node();
    bool remapped=false;sc::Random bridge_rng{441019};
    for(size_t to=0;to<bank.nodes.size();++to)if(to!=from){
        auto trial=bridge;check(bank.nodes[from].rechart(from,to,trial,bridge_rng),"rechart contract");
        for(size_t j=bank.inputs;j<bank.dimension;++j)if(trial[j]!=bridge[j])remapped=true;
        cl::BatchEvaluation value;cl::BatchTargetStatus status;
        check(cl::jointMarginalTarget(bank.nodes[to],trial,value,status)||status==cl::BatchTargetStatus::OutsideDomain,"remapped target evaluable or domain-zero");}
    check(remapped,"physical null-bridge changes measurement-subspace coordinates across nodes");
    // Descriptive comparison of the two different conditional couplings.
    sc::Random wrong_rng{551019};std::vector<double> shared_weights(6,-INFINITY),bridged_weights(6,-INFINITY);double peak_shared=-INFINITY,peak_bridged=-INFINITY;
    for(size_t to=0;to<6;++to){
        cl::BatchEvaluation a,b;cl::BatchTargetStatus sa,sb;
        const bool ok_shared=cl::jointMarginalTarget(bank.nodes[to],bridge,a,sa);
        auto trial=bridge;check(bank.nodes[from].rechart(from,to,trial,wrong_rng),"bridge for weight control");
        const bool ok_bridged=cl::jointMarginalTarget(bank.nodes[to],trial,b,sb);
        if(ok_shared&&sa==cl::BatchTargetStatus::Valid){shared_weights[to]=std::log(bank.nodes[to].probability)+a.log_likelihood;peak_shared=std::max(peak_shared,shared_weights[to]);}
        if(ok_bridged&&sb==cl::BatchTargetStatus::Valid){bridged_weights[to]=std::log(bank.nodes[to].probability)+b.log_likelihood;peak_bridged=std::max(peak_bridged,bridged_weights[to]);}
    }
    check(std::isfinite(peak_shared)&&std::isfinite(peak_bridged),"both weight systems have mass");
    double shared_mass=0,bridged_mass=0;for(double w:shared_weights)if(std::isfinite(w))shared_mass+=std::exp(w-peak_shared);
    for(double w:bridged_weights)if(std::isfinite(w))bridged_mass+=std::exp(w-peak_bridged);
    double tv=0;for(size_t i=0;i<6;++i){
        const double p=std::isfinite(shared_weights[i])?std::exp(shared_weights[i]-peak_shared)/shared_mass:0;
        const double q=std::isfinite(bridged_weights[i])?std::exp(bridged_weights[i]-peak_bridged)/bridged_mass:0;
        tv+=std::abs(p-q);}
    // No lower bound on this descriptive difference: two valid couplings may
    // agree closely. The identical-chart identity above detects a wrong draw.
    // Short chain must visit more than one node after the chart-aware heat bath.
    cl::JointMarginalChain mix(bank.nodes);sc::Random mix_rng{661019};std::vector<double> start(bank.dimension);
    for(size_t j=0;j<start.size();++j)start[j]=.05*std::sin(double(j+1));
    check(mix.start(0,start),"mixing chain starts");std::set<size_t> seen;cl::JointMarginalRecord step;
    for(unsigned i=0;i<64;++i){check(mix.scan(mix_rng,false,256,step,bank.inputs,bank.dimension),"mix motion");
        check(mix.scan(mix_rng,true,256,step,0,bank.inputs),"mix input/node");seen.insert(mix.node());}
    check(seen.size()>=2,"chart-aware node bath visits multiple nodes in a short run");
    const auto before=chain.innovations();const auto rng=random.state;auto sentinel=record;sentinel.sample.mean[0]=42;
    budget->maximum=budget->evaluations;
    check(!chain.scan(random,true,256,sentinel,0,bank.inputs)&&chain.innovations()==before&&random.state==rng&&sentinel.sample.mean[0]==42,"budget failure cannot emit an accepted sample or advance RNG/state");
    check(!chain.scan(random,false,256,sentinel,bank.dimension,bank.dimension),"empty coordinate block rejected");
    std::cout<<json{{"case","measurement_subspace_chain_contracts"},{"checks",checks},{"passed",true},
        {"shared_z_vs_bridged_node_TV",tv},{"nodes_visited_in_64_scans",seen.size()},{"confidence_qualified",false}}.dump()<<'\n';
}
void gaussianStationarityContracts(){
    // Independent Gaussian whole-transition oracle. This deliberately simple
    // CONTRACT changes its own declared noise, never a development fixture.
    auto fixture=sc::generate(4,992003,sc::Profile::StochasticDrift);
    for(auto& record:fixture.records)record.packet.camera_noise={{{.05,.01},{.01,.08}}};
    std::vector<cl::LatentTrajectory> originals;std::vector<double> priors;std::vector<cl::CollapsedGaussian> oracle;double log_mass=-INFINITY;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){auto settings=cl::matchedCandidateSettings(false);
        settings.initial_covariance={};settings.walk_density_covariance={};settings.faults.probability=0;
        cl::LatentTrajectory model(settings,scenario,node,sc::nominal(0));
        for(unsigned end=2;end<=4;end+=2){check(model.declare(sc::plan(end)),"Gaussian oracle plan");
            for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"Gaussian oracle process");
            for(unsigned i=end-1;i<=end;++i)check(model.update(fixture.records[i-1],sc::time(end)),"Gaussian oracle packet");}
        const cl::CollapsedMotionModel collapsed(model);check(collapsed.inputDimension()==0,"oracle has no nonlinear input approximation");
        const auto exact=cl::enumerateMotionFaults(collapsed.point({},false,true),settings.faults,4);
        check(exact.valid&&exact.components.size()==1,"independent dense Gaussian oracle");
        auto c=exact.components[0];c.log_weight+=std::log(scenario.weight*node.weight);
        log_mass=cl::LatentTrajectory::logAdd(log_mass,c.log_weight);oracle.push_back(c);
        originals.push_back(std::move(model));priors.push_back(scenario.weight*node.weight);}
    auto budget=std::make_shared<cl::SubspaceChainBudget>();budget->maximum=1000000;
    std::vector<cl::JointMarginalNode> nodes;check(cl::buildSubspaceJointNodes(originals,priors,budget,nodes),"Gaussian whole-kernel bank");
    std::vector<std::vector<cl::BlockRecord>> records(4);
    for(size_t c=0;c<4;++c){cl::JointMarginalChain chain(nodes);check(chain.start(c,std::vector<double>(nodes.front().problem.dimension)),"Gaussian whole-kernel start");
        sc::Random random{892003+c*1009};
        for(unsigned i=0;i<256+2048;++i){cl::JointMarginalRecord record;check(chain.scan(random,true,256,record),"complete Gaussian motion-and-node transition");
            if(i>=256)records[c].push_back(record.sample);}}
    const auto posterior=cl::summarizeBlocks(std::move(records),6,4);check(posterior.computed,"Gaussian whole-transition summary");
    for(size_t n=0;n<6;++n)check(std::abs(posterior.node_probability[n]-std::exp(oracle[n].log_weight-log_mass))<=
        6*posterior.node_diagnostics[n].batch_mc_se+1e-9,"whole transition node masses agree with exact evidence");
    for(size_t a=0;a<6;++a){double mean=0,cdf=0;for(const auto& part:oracle)mean+=std::exp(part.log_weight-log_mass)*part.mean[a];
        // Central functional: an unvisited 1e-9 tail has zero empirical MCSE
        // in this finite contract and cannot supply a tail-error certificate.
        for(const auto& part:oracle){const double w=std::exp(part.log_weight-log_mass);
            cdf+=w*.5*std::erfc((part.mean[a]-mean)/std::sqrt(2*part.covariance[a][a]));}
        check(std::abs(posterior.mean[a]-mean)<=6*posterior.mean_diagnostics[a].batch_mc_se+1e-9,"whole transition Gaussian mean oracle");
        const double cdf_error=std::abs(posterior.cdf(a,mean)-cdf),cdf_tolerance=6*posterior.cdfDiagnostic(a,mean).batch_mc_se+1e-9;
        if(cdf_error>cdf_tolerance)std::cerr<<"Gaussian CDF diagnostic axis="<<a<<" actual="<<posterior.cdf(a,mean)<<" oracle="<<cdf<<" difference="<<cdf_error<<" tolerance="<<cdf_tolerance<<'\n';
        check(cdf_error<=cdf_tolerance,"whole transition Gaussian CDF oracle");}
    std::cout<<json{{"case","subspace_bridge_Gaussian_stationarity_contracts"},{"checks",checks},{"passed",true},{"confidence_qualified",false}}.dump()<<'\n';
}
json experiment(const json& raw,const json& streams){
    const auto started=std::chrono::steady_clock::now();const auto fixture=cl::matchedCandidateFixture(raw);
    check(fixture.records.size()==4||fixture.records.size()==8||fixture.records.size()==16,"locked horizons");
    check(streams.at("schema_version")==1&&streams.at("node_seeds").size()==6,"six explicit chain streams");
    std::vector<uint64_t> seeds;std::set<uint64_t> seen;for(const auto& s:streams.at("node_seeds")){const auto seed=cl::contextMask(s);check(seen.insert(seed).second,"duplicate stream");seeds.push_back(seed);}
    auto budget=std::make_shared<cl::SubspaceChainBudget>();const auto bank=build(fixture,budget);
    constexpr unsigned warmup=128,draws=256,trials=256;
    std::vector<std::vector<cl::BlockRecord>> records(6);json ordered=json::array(),audits=json::array(),failures=json::array();
    const size_t raw_count=cl::JointMarginalChain(bank.nodes).ids().size();
    for(size_t c=0;c<6;++c){cl::JointMarginalChain chain(bank.nodes);sc::Random random{seeds[c]};json samples=json::array();
        std::vector<double> initial(bank.dimension);
        for(size_t j=0;j<initial.size();++j)initial[j]=.1*(double(c)-2.5)*std::sin(double(j+1));
        if(!chain.start(c,initial)){failures.push_back({{"chain",c},{"reason",chain.reason}});ordered.push_back(samples);continue;}
        for(unsigned i=0;i<warmup+draws;++i){auto candidate=chain;auto rng=random;cl::JointMarginalRecord motion,record;
            if(!candidate.scan(rng,false,trials,motion,bank.inputs,bank.dimension)||!candidate.scan(rng,true,trials,record,0,bank.inputs)){
                failures.push_back({{"chain",c},{"iteration",i},{"reason",candidate.reason}});break;}
            // Both blocked transitions must succeed before committing a scan.
            chain=std::move(candidate);random=rng;
            // Chart-aware null bridges draw ~motion-width normals per node heat
            // bath; f16 needs a larger frozen word budget than the pre-bridge C2.
            const uint64_t words=(random.state-seeds[c])*0xf1de83e19937733dULL;
            if(words>(uint64_t(1)<<22)){failures.push_back({{"chain",c},{"iteration",i},{"reason","chain_random_word_limit"}});break;}
            if(i>=warmup){records[c].push_back(record.sample);std::array<double,15> left{},right{};
                for(size_t a=0;a<15;++a){left[a]=cl::BlockPosterior::recordCdf(record.sample,a,fixture.truth.back()[a],false);right[a]=cl::BlockPosterior::recordCdf(record.sample,a,fixture.truth.back()[a]);}
                samples.push_back({{"mean",record.sample.mean},{"motion_covariance",record.sample.covariance},{"cdf_left",left},{"cdf_right",right},
                    {"node",record.sample.node},{"fault_responsibilities",record.fault_probability},{"sampled_mask_diagnostic",std::to_string(record.sample.labels)}});}}
        audits.push_back({{"chain",c},{"elliptical_transitions",chain.audit.scans},{"target_evaluations",chain.audit.evaluations},
            {"ellipse_trials",chain.audit.ellipse_trials},{"domain_rejections",chain.audit.domain_rejections},{"node_changes",chain.audit.node_changes},
            {"random_words",(random.state-seeds[c])*0xf1de83e19937733dULL}});ordered.push_back(std::move(samples));}
    bool complete=failures.empty();for(const auto& r:records)complete=complete&&r.size()==draws;
    cl::BlockPosterior p;if(complete)p=cl::summarizeBlocks(std::move(records),6,raw_count);
    const auto reference=cl::validatedCollapsedRecords(raw).posterior;json axes=json::array();double max_mean=0,max_cdf=0;
    for(size_t a=0;a<15&&p.computed;++a){const double delta=p.mean[a]-reference.mean[a],variance=reference.covariance[a][a];
        const double mean=variance>0?std::abs(delta)/std::sqrt(variance):(delta==0?0:INFINITY),truth=fixture.truth.back()[a];
        const double left=p.cdf(a,truth,false),right=p.cdf(a,truth),cdf=std::max(std::abs(left-reference.cdf(a,truth,false)),std::abs(right-reference.cdf(a,truth)));
        max_mean=std::max(max_mean,mean);max_cdf=std::max(max_cdf,cdf);
        axes.push_back({{"axis",sc::names[a]},{"mean_difference_over_reference_SD",mean},{"candidate_cdf_left_at_truth",left},{"candidate_cdf_at_truth",right},
            {"reference_cdf_left_at_truth",reference.cdf(a,truth,false)},{"reference_cdf_at_truth",reference.cdf(a,truth)},
            {"mean_MCSE_diagnostic",p.mean_diagnostics[a].batch_mc_se},{"left_CDF_MCSE_diagnostic",p.cdfDiagnostic(a,truth,false).batch_mc_se},
            {"right_CDF_MCSE_diagnostic",p.cdfDiagnostic(a,truth).batch_mc_se}});}
    return {{"schema_version",1},{"case","measurement_subspace_blocked_chain"},{"computed",p.computed},{"reason",p.computed?"complete_NOT_qualified":"incomplete_requested_chains"},
        {"steps",fixture.records.size()},{"seed",raw.at("seed")},{"profile",raw.at("profile")},{"stimulus_fnv1a64",raw.at("stimulus_fnv1a64")},
        {"chains",6},{"warmup_per_chain",warmup},{"retained_scans_per_chain",draws},{"input_dimension",bank.inputs},{"joint_dimension",bank.dimension},
        {"slice_trial_limit",trials},{"evaluation_limit",budget->maximum},{"target_evaluations",budget->evaluations},{"basis_builds",budget->basis_builds},{"cached_bases",budget->cached_bases},
        {"chart_aware_node_rechart",true},{"chain_random_word_limit",1<<22},{"fault_law_summed_not_pruned",true},
        {"axes",axes},{"mean",p.computed?json(p.mean):json(nullptr)},{"covariance",p.computed?json(p.covariance):json(nullptr)},{"node_probability",p.node_probability},
        {"ordered_chain_functionals",ordered},{"audit",audits},{"failures",failures},{"maximum_mean_difference_over_reference_SD",p.computed?json(max_mean):json(nullptr)},
        {"maximum_truth_CDF_difference",p.computed?json(max_cdf):json(nullptr)},{"unchanged_mean_CDF_screen_pass",p.computed&&max_mean<=.25&&max_cdf<=.05},
        {"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()},
        {"confidence_qualified",false},{"control_qualified",false},{"mixing_qualified",false},{"deadline_qualified",false},
        {"conditional_null_covariance_retained",true},{"independent_draws_claimed",false},{"evidence_available",false}};
}
}
int main(int argc,char** argv){try{
    if(argc==1){contracts();gaussianStationarityContracts();return 0;}
    check(argc==5&&std::string(argv[1])=="--source"&&std::string(argv[3])=="--streams","usage: --source frozen.json --streams six-streams.json");
    std::ifstream source(argv[2]),streams(argv[4]);check(bool(source)&&bool(streams),"inputs readable");
    std::cout<<experiment(json::parse(source),json::parse(streams)).dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<"subspace chain: "<<e.what()<<'\n';return 1;}}
