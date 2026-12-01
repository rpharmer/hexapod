#include "support/relative_navigation_nonlinear_rbpf_session.hpp"
#include <iostream>
#include <nlohmann/json.hpp>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
void require(bool value,const char* why){if(!value)throw std::runtime_error(why);}
json run(unsigned frames,uint64_t stream,bool missing,unsigned labels,bool coupled=false,bool coupled_resampling=false,bool rejuvenation=false,unsigned replicas=2){
    constexpr uint64_t truth_seed=771263;const auto fixture=sc::generate(frames,truth_seed,missing?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);
    uint64_t hash=1469598103934665603ULL;sc::hashFixture(hash,fixture);
    // The persistent pool admits at most twelve populations. The eight-replica
    // diagnostic uses the asynchronous path instead of raising that pool cap.
    cl::CompactNonlinearRbpfSession session(true,replicas==2?6:0,labels,coupled,false,coupled_resampling,rejuvenation,replicas);require(session.start(sc::prior(),sc::nominal(0),{1,2,7},stream),"history session starts");
    require(session.nodes().size()==6u*replicas,"evidence replicas stay inside the six original models");
    json checkpoints=json::array();double update_seconds=0;
    for(unsigned end=2;end<=frames;end+=2){const cl::CompactNonlinearRbpfSession::Frontier pending{true,{sc::plan(end+2)}};
        const auto admitted=session.admit(sc::plan(end),{sc::nominal(end-1),sc::nominal(end)},
            {fixture.records.at(end-2),fixture.records.at(end-1)},sc::time(end),&pending);
        require(admitted.committed,"history window commits without redraw/restart");update_seconds+=admitted.processing_seconds;
        if(end!=4&&end!=16&&end!=64&&end!=128&&end!=512&&end!=frames)continue;
        cl::CompactRbpfPosterior posterior;require(session.diagnosticPosterior(posterior),"history full moments finite and PSD");
        json cdf=json::array(),nodes=json::array();double logz=-INFINITY;
        for(const auto& node:session.nodes())logz=cl::LatentTrajectory::logAdd(logz,node.logPrior()+node.logEvidence());
        for(size_t axis=0;axis<15;++axis){const double left=posterior.cdf(axis,fixture.truth[end][axis],false),right=posterior.cdf(axis,fixture.truth[end][axis]);
            require(std::isfinite(left)&&std::isfinite(right)&&left>=0&&right<=1+1e-12&&left<=right,"both truth-CDF limits valid without atom smoothing");cdf.push_back({left,right});}
        for(const auto& node:session.nodes())nodes.push_back({{"weight",std::exp(node.logPrior()+node.logEvidence()-logz)},{"log_prior",node.logPrior()},
            {"log_evidence",node.logEvidence()},{"ess",node.ess()},{"minimum_ess",node.minimumEss()},{"initial_ancestors",node.ancestors()},
            {"largest_ancestor_mass",node.largestAncestorMass()},{"path_identities",node.pathIdentities()},{"rejuvenation_accepts",node.rejuvenationAccepts()},{"resamplings",node.resamplings()},{"domain_zeros",node.domainZeros()}});
        checkpoints.push_back({{"frame",end},{"mean",posterior.mean},{"covariance",posterior.covariance},{"truth",fixture.truth[end]},
            {"truth_cdf_limits",cdf},{"nodes",nodes},{"log_evidence",logz},{"conditional_components",posterior.parts.size()},
            {"numerical_update_seconds_so_far",update_seconds},{"posterior_finite_PSD",true}});
    }
    return {{"schema_version",1},{"case","rbpf_long_history_computational_repeats_v1"},{"frames",frames},{"truth_seed",truth_seed},
        {"stream_seed",stream},{"profile",missing?"stochastic_drift_gaps":"stochastic_drift"},{"fixture_fnv64",hash},{"analytic_recent_fault_bits",labels},
        {"coupled_model_streams",coupled},{"coupled_resampling",coupled_resampling},{"path_rejuvenation",rejuvenation},
        {"nodes",6},{"replicas_per_node",replicas},{"particles_per_population",256},{"node_workers",replicas==2?6:0},{"checkpoints",checkpoints},
        {"numerical_seconds",update_seconds},{"committed_windows",session.committedWindows()},{"accuracy_qualified",false},{"reference_resolved",false},
        {"deadline_qualified",false},{"real_time_worker_measurement",false},{"confidence_qualified",false},{"control_qualified",false},{"held_out_opened",false},{"production_connected",false}};
}
}
int main(int argc,char** argv){try{
    if(argc==1){const auto report=run(4,0x76402a13,false,2);require(report["committed_windows"]==2&&report["checkpoints"].size()==1,"default chronological smoke");
        std::cout<<json{{"passed",true},{"production_connected",false}}.dump()<<'\n';return 0;}
    require(argc>=5&&argc<=12&&std::string(argv[1])=="--frames"&&std::string(argv[3])=="--stream-seed","usage: --frames 4|16|64|128|512 --stream-seed N [--missing] [--one-label-delay] [--coupled-model-streams] [--coupled-resampling] [--path-rejuvenation] [--evidence-replicas 8]");
    const auto frames=std::stoul(argv[2]);const auto stream=std::stoull(argv[4]);require((frames==4||frames==16||frames==64||frames==128||frames==512)&&std::to_string(frames)==argv[2],"declared canonical history horizon");
    require(std::to_string(stream)==argv[4],"canonical stream seed");bool missing=false,one=false,coupled=false,coupled_resampling=false,rejuvenation=false;unsigned replicas=2;
    for(int at=5;at<argc;++at){const std::string flag=argv[at];if(flag=="--missing"){require(!missing,"duplicate missing flag");missing=true;}
        else if(flag=="--one-label-delay"){require(!one,"duplicate method flag");one=true;}
        else if(flag=="--coupled-model-streams"){require(!coupled,"duplicate coupled-stream flag");coupled=true;}
        else if(flag=="--coupled-resampling"){require(!coupled_resampling,"duplicate coupled-resampling flag");coupled_resampling=true;}
        else if(flag=="--path-rejuvenation"){require(!rejuvenation,"duplicate rejuvenation flag");rejuvenation=true;}
        else if(flag=="--evidence-replicas"){require(replicas==2&&at+1<argc,"duplicate/missing replica budget");replicas=std::stoul(argv[++at]);require(replicas==8,"only the declared eight-replica evidence budget is optional");}
        else require(false,"unknown history flag");}
    require(!(coupled&&coupled_resampling),"common-start and coupled resampling stay separate experiments");
    require(!(rejuvenation&&(coupled||coupled_resampling||replicas!=2)),"path rejuvenation stays separate from coupling and evidence-budget experiments");
    require(!(replicas!=2&&(coupled||coupled_resampling)),"eight-replica evidence resolution is not a coupling experiment");
    std::cout<<run(unsigned(frames),stream,missing,one?1:2,coupled,coupled_resampling,rejuvenation,replicas).dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<"RBPF history: "<<e.what()<<'\n';return 1;}}
