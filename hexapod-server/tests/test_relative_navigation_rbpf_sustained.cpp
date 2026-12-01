#include "support/relative_navigation_rbpf_worker.hpp"
#include <iostream>
#include <nlohmann/json.hpp>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
namespace ss=server_shadow;using json=nlohmann::json;
namespace {
void require(bool value,const char* why){if(!value)throw std::runtime_error(why);}
// Only the processor thread writes these records; the lifecycle owner reads
// them after join. This measures RETURN eligibility, not the core's later
// publication decision. Core stale/publication counters remain authoritative.
class Timed final:public cl::RbpfObservationWorker<4>::Processor {
public:
    struct Timing {uint64_t sequence,host,begin,end,evidence;bool accepted,computed;};
    cl::RbpfWindowProcessor<4> inner;std::vector<Timing> timings;ss::WorkerClock clock;
    Timed(const test_local::relative_navigation::ExposureKnot& initial,unsigned labels,unsigned windows):
        inner(sc::prior(),initial,{1,2,7},0x76402a13,6,labels){timings.reserve(windows);}
    cl::RbpfObservationWorker<4>::Processed process(const cl::RbpfWindowEvent& event,uint64_t host,std::stop_token stop)override{
        const auto begin=clock.now();auto result=inner.process(event,host,stop);const auto end=clock.now();
        timings.push_back({event.records.back().packet.sequence,host,begin,end,result.last_evidence_us,result.accepted,result.computed});return result;
    }
};
json distribution(std::vector<uint64_t> values){
    if(values.empty())return nullptr;
    std::sort(values.begin(),values.end());
    const auto q=[&](double probability){return values[size_t(std::ceil(probability*values.size()))-1];};
    return {{"count",values.size()},{"min",values.front()},{"p50",q(.5)},{"p95",q(.95)},{"p99",q(.99)},{"max",values.back()}};
}
json run(unsigned windows,unsigned labels){
    constexpr uint64_t seed=771263;const auto fixture=sc::generate(windows*2,seed,sc::Profile::StochasticDrift);
    uint64_t hash=1469598103934665603ULL;sc::hashFixture(hash,fixture);
    ss::WorkerClock clock;auto initial=sc::nominal(0);const auto start=clock.now()+20000,offset=start-initial.acquisition_us;initial.acquisition_us+=offset;
    auto processor=std::make_unique<Timed>(initial,labels,windows);auto* audit=processor.get();cl::RbpfObservationWorker<4> worker(std::move(processor));
    json offers=json::array();size_t usable=0;
    for(unsigned end=2;end<=2*windows;end+=2){
        std::this_thread::sleep_until(std::chrono::steady_clock::time_point(std::chrono::microseconds(start+uint64_t(end)*20000)));
        const auto event=cl::rbpfWindowEvent(fixture,end,offset);const auto host=clock.now();const auto status=worker.submit(event,host);const auto view=worker.trySnapshot();usable+=view.computed;
        offers.push_back({{"end_frame",end},{"status",int(status)},{"original_acquisition_us",event.records.back().packet.end_us},{"host_us",host},{"view_computed",view.computed},{"view_age_us",view.age_us},{"view_reason",int(view.reason)}});
        if(status==ss::Submission::InputLost||status==ss::Submission::Faulted)break;
    }
    const auto limit=std::chrono::steady_clock::now()+std::chrono::seconds(10);
    while(true){const auto s=worker.statistics();if(s.pending_retry)worker.retryPending();
        // Queue depth and in_flight are separate atomics. In the few
        // instructions between dequeue and in_flight=true both may look empty;
        // only the processed count proves the last admitted input completed.
        if(s.terminal!=ss::WorkerReason::NoEstimate||(s.processed==offers.size()&&!s.queued&&!s.in_flight&&!s.pending_retry))break;
        require(std::chrono::steady_clock::now()<limit,"drain timed out");std::this_thread::sleep_for(std::chrono::milliseconds(1));}
    worker.join();const auto stats=worker.statistics();json timings=json::array(),nodes=json::array();std::vector<uint64_t> processing,waits,ages;
    for(const auto& t:audit->timings){require(t.end>=t.begin&&t.begin>=t.host,"monotonic timing");processing.push_back(t.end-t.begin);waits.push_back(t.begin-t.host);
        const bool valid_age=t.evidence&&t.end>=t.evidence;if(valid_age)ages.push_back(t.end-t.evidence);
        timings.push_back({{"sequence",t.sequence},{"original_host_us",t.host},{"processing_begin_us",t.begin},{"processing_end_us",t.end},{"evidence_us",t.evidence},
            {"processing_us",t.end-t.begin},{"host_to_begin_us",t.begin-t.host},{"return_age_us",valid_age?json(t.end-t.evidence):json(nullptr)},
            {"accepted",t.accepted},{"numerically_computed",t.computed},{"eligible_at_processor_return",t.accepted&&t.computed&&valid_age&&t.end-t.evidence<=50000}});}
    cl::CompactRbpfPosterior posterior;const bool valid_posterior=audit->inner.joinedSession().diagnosticPosterior(posterior);
    for(const auto& node:audit->inner.joinedSession().nodes())nodes.push_back({{"log_prior",node.logPrior()},{"log_evidence",node.logEvidence()},{"ess",node.ess()},
        {"minimum_ess",node.minimumEss()},{"initial_ancestors",node.ancestors()},{"largest_ancestor_mass",node.largestAncestorMass()},{"resamplings",node.resamplings()},{"domain_zeros",node.domainZeros()}});
    json result={{"schema_version",1},{"case","sustained_rbpf_worker_40ms_v1"},{"truth_seed",seed},{"stream_seed",0x76402a13},{"fixture_fnv64",hash},
        {"planned_windows",windows},{"offered_windows",offers.size()},{"offers",offers},{"timings",timings},{"processing_us",distribution(processing)},
        {"host_to_begin_us",distribution(waits)},{"return_age_us",distribution(ages)},{"actual_stale_completions",stats.stale_completions},{"actual_publications",stats.publications},
        {"processed",stats.processed},{"committed_windows",audit->inner.commits()},{"refusals",audit->inner.refusals()},{"overloads",stats.overloads},{"retries",stats.retries},{"lost",stats.lost},
        {"peak_queued",stats.peak_queued},{"max_processing_us",stats.max_processing_us},{"terminal_reason",int(stats.terminal)},{"usable_offer_time_snapshots",usable},
        {"posterior_finite_PSD",valid_posterior},{"terminal_nodes",nodes},{"analytic_recent_fault_bits",labels},{"particle_record_bytes",sizeof(cl::NonlinearRbpfParticle)},
        {"queue_capacity",4},{"overflow_retention_capacity",1},{"node_workers",6},{"cadence_us",40000},{"maximum_result_age_us",50000},
        {"confidence_qualified",false},{"control_qualified",false},{"deadline_qualified",false},{"held_out_opened",false},{"accuracy_screen",false},{"production_connected",false}};
    if(valid_posterior){result["terminal_mean"]=posterior.mean;result["terminal_covariance"]=posterior.covariance;}return result;
}
}
int main(int argc,char** argv){try{
    if(argc==1){require(distribution({1,2,3,4,5})["p50"]==3,"nearest-rank median");require(distribution({}).is_null(),"empty timings not fabricated");
        require(distribution({5,1,4,2,3})["p99"]==5,"sorted nearest-rank upper percentile");std::cout<<json{{"passed",true},{"production_connected",false}}.dump()<<'\n';return 0;}
    require((argc==3||argc==4)&&std::string(argv[1])=="--windows","usage: --windows 2..256 [--one-label-delay]");
    const auto count=std::stoul(argv[2]);require(count>=2&&count<=256&&std::to_string(count)==argv[2],"bounded canonical window count");
    require(argc==3||std::string(argv[3])=="--one-label-delay","unknown method flag");std::cout<<run(unsigned(count),argc==4?1:2).dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<"sustained RBPF: "<<e.what()<<'\n';return 1;}}
