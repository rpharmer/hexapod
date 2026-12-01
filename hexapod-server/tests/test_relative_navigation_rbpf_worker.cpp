#include "support/relative_navigation_rbpf_worker.hpp"
#include <iostream>
#include <nlohmann/json.hpp>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
namespace ss=server_shadow;using json=nlohmann::json;
namespace {
size_t checks{};void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
template<class Predicate>void waitFor(Predicate ready){const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(10);
    while(!ready()){if(std::chrono::steady_clock::now()>until)throw std::runtime_error("worker test timed out");std::this_thread::sleep_for(std::chrono::milliseconds(1));}}
struct ManualClock {std::atomic<uint64_t> value{1000000};static uint64_t read(void* self)noexcept{return static_cast<ManualClock*>(self)->value.load();}
    ss::WorkerSettings settings(){ss::WorkerSettings settings;settings.clock={this,read};return settings;}};
template<size_t Capacity>class Gated final:public cl::RbpfObservationWorker<Capacity>::Processor {
    std::mutex mutex_;std::condition_variable_any cv_;bool released_{};
public:
    cl::RbpfWindowProcessor<Capacity> inner;std::atomic<bool> entered{};
    explicit Gated(unsigned labels=2):inner(sc::prior(),sc::nominal(0),{1,2,7},0x76402a13,6,labels){}
    typename cl::RbpfObservationWorker<Capacity>::Processed process(const cl::RbpfWindowEvent& event,uint64_t host,std::stop_token stop)override{
        if(!entered.exchange(true)){std::unique_lock lock(mutex_);if(!cv_.wait(lock,stop,[&]{return released_;}))return {};}
        return inner.process(event,host,stop);
    }
    void release(){std::lock_guard lock(mutex_);released_=true;cv_.notify_all();}
};
void retentionAndAge(unsigned labels){const auto fixture=sc::generate(6,991031,sc::Profile::StochasticDrift);
    ManualClock clock;auto processor=std::make_unique<Gated<1>>(labels);auto* audit=processor.get();cl::RbpfObservationWorker<1> worker(std::move(processor),clock.settings());
    check(worker.submit(cl::rbpfWindowEvent(fixture,2),sc::time(2))==ss::Submission::Accepted,"first complete window accepted");
    waitFor([&]{return audit->entered.load();});
    check(worker.submit(cl::rbpfWindowEvent(fixture,4),sc::time(4))==ss::Submission::Accepted,"one queued window retained verbatim");
    check(worker.submit(cl::rbpfWindowEvent(fixture,6),sc::time(6))==ss::Submission::RetainedUnderPressure,"one overflow input retained without coalescing");
    check(worker.trySnapshot().reason==ss::WorkerReason::Pressure,"pressure fences previous/in-flight results");
    clock.value=1100000;audit->release();
    waitFor([&]{return worker.retryPending();});
    waitFor([&]{const auto s=worker.statistics();return s.processed==3&&!s.in_flight;});
    const auto view=worker.trySnapshot();const auto stats=worker.statistics();
    check(!view.computed&&view.reason==ss::WorkerReason::Stale&&view.age_us>=100000,"queue retry cannot renew original evidence age");
    check(stats.overloads==1&&stats.retries==1&&stats.lost==0&&stats.stale_completions==3&&stats.peak_queued<=1,"bounded real-backend pressure accounting");
    check(audit->inner.commits()==3&&audit->inner.summaries()==3&&audit->inner.refusals()==0,"all three windows processed once by actual sampled bank");
    check(!view.confidence_qualified&&!view.control_qualified,"worker grants no authority");
    worker.join();cl::CompactNonlinearRbpfSession direct(true,6,labels);check(direct.start(sc::prior(),sc::nominal(0),{1,2,7},0x76402a13),"direct replay starts");
    for(unsigned end=2;end<=6;end+=2){const auto event=cl::rbpfWindowEvent(fixture,end);const auto plan=sc::plan(end);
        const cl::CompactNonlinearRbpfSession::Frontier pending{true,{sc::plan(end+2)}};
        check(direct.admit(plan,{event.knots.begin(),event.knots.end()},{event.records.begin(),event.records.end()},sc::time(end),&pending).committed,"direct comparison commits same raw windows");}
    cl::CompactRbpfPosterior a,b;check(direct.diagnosticPosterior(a)&&audit->inner.joinedSession().diagnosticPosterior(b),"joined diagnostic comparison available");
    check(a.mean==b.mean&&a.covariance==b.covariance&&a.parts.size()==b.parts.size(),"async handoff preserves full numerical posterior");
    for(size_t i=0;i<a.parts.size();++i)check(a.parts[i].weight==b.parts[i].weight&&a.parts[i].mean==b.parts[i].mean&&a.parts[i].covariance==b.parts[i].covariance,"queue pressure cannot change RNG, labels or component order");
}
void lossAndStop(){const auto fixture=sc::generate(8,991031,sc::Profile::StochasticDrift);
    {ManualClock clock;auto processor=std::make_unique<Gated<1>>();auto* gate=processor.get();cl::RbpfObservationWorker<1> worker(std::move(processor),clock.settings());
        check(worker.submit(cl::rbpfWindowEvent(fixture,2),sc::time(2))==ss::Submission::Accepted,"loss test started");waitFor([&]{return gate->entered.load();});
        check(worker.submit(cl::rbpfWindowEvent(fixture,4),sc::time(4))==ss::Submission::Accepted,"loss test queued");
        check(worker.submit(cl::rbpfWindowEvent(fixture,6),sc::time(6))==ss::Submission::RetainedUnderPressure,"loss test retained");
        check(worker.submit(cl::rbpfWindowEvent(fixture,8),sc::time(8))==ss::Submission::InputLost,"second unretainable window causes sticky loss fence");
        gate->release();waitFor([&]{return !worker.statistics().running;});
        check(!worker.trySnapshot().computed&&worker.trySnapshot().reason==ss::WorkerReason::InputLost,"late model completion cannot undo data-loss fence");worker.join();}
    {ManualClock clock;auto processor=std::make_unique<Gated<1>>();auto* gate=processor.get();cl::RbpfObservationWorker<1> worker(std::move(processor),clock.settings());
        check(worker.submit(cl::rbpfWindowEvent(fixture,2),sc::time(2))==ss::Submission::Accepted,"stop test started");waitFor([&]{return gate->entered.load();});
        worker.requestStop();worker.join();check(!worker.trySnapshot().computed&&worker.trySnapshot().reason==ss::WorkerReason::Stopped,"stop fences publication while cancelling a blocked work unit");
        check(gate->inner.commits()==0,"cancelled queued model request consumes no trajectory or random draws");}
    {ManualClock clock;auto processor=std::make_unique<cl::RbpfWindowProcessor<1>>(sc::prior(),sc::nominal(0),cl::BoundaryIdentity{1,2,7},0x76402a13);
        cl::RbpfObservationWorker<1> worker(std::move(processor),clock.settings());auto event=cl::rbpfWindowEvent(fixture,2);++event.identity.calibration_revision;
        check(worker.submit(event,sc::time(2))==ss::Submission::Faulted&&worker.identityFenced(),"identity mismatch fences at ingress, before model processing");
        check(!worker.trySnapshot().computed&&worker.trySnapshot().reason==ss::WorkerReason::SourceFault,"identity mismatch cannot become an output");worker.join();}
    {ManualClock clock;auto processor=std::make_unique<Gated<1>>();auto* gate=processor.get();cl::RbpfObservationWorker<1> worker(std::move(processor),clock.settings());
        check(worker.submit(cl::rbpfWindowEvent(fixture,2),sc::time(2))==ss::Submission::Accepted,"generation test starts old in-flight result");waitFor([&]{return gate->entered.load();});
        auto next=cl::rbpfWindowEvent(fixture,4);++next.identity.epoch;
        check(worker.submit(next,sc::time(4))==ss::Submission::Faulted&&!worker.trySnapshot().computed,"new generation immediately fences old in-flight work");
        gate->release();worker.join();check(!worker.trySnapshot().computed&&worker.trySnapshot().reason==ss::WorkerReason::SourceFault,"old completion cannot undo generation fence");}
}
json pacedBenchmark(unsigned labels){constexpr unsigned frames=64;constexpr uint64_t truth_seed=771263,stream_seed=0x76402a13;
    const auto fixture=sc::generate(frames,truth_seed,sc::Profile::StochasticDrift);const ss::WorkerClock clock;
    uint64_t fixture_hash=1469598103934665603ULL;sc::hashFixture(fixture_hash,fixture);
    auto initial=sc::nominal(0);const uint64_t start=clock.now()+20000,offset=start-initial.acquisition_us;initial.acquisition_us+=offset;
    auto processor=std::make_unique<cl::RbpfWindowProcessor<4>>(sc::prior(),initial,cl::BoundaryIdentity{1,2,7},stream_seed,6,labels);auto* audit=processor.get();
    cl::RbpfObservationWorker<4> worker(std::move(processor));json submissions=json::array();size_t usable=0;
    for(unsigned end=2;end<=frames;end+=2){const auto due=std::chrono::steady_clock::time_point(std::chrono::microseconds(start+uint64_t(end)*20000));
        std::this_thread::sleep_until(due);const auto event=cl::rbpfWindowEvent(fixture,end,offset);const uint64_t host=clock.now();
        const auto status=worker.submit(event,host);const auto view=worker.trySnapshot();usable+=view.computed;
        submissions.push_back({{"end_frame",end},{"status",int(status)},{"host_us",host},{"latest_acquisition_us",event.records.back().packet.end_us},
            {"view_computed",view.computed},{"view_reason",int(view.reason)}});
        if(status==ss::Submission::InputLost||status==ss::Submission::Faulted)break;
    }
    waitFor([&]{const auto s=worker.statistics();if(s.pending_retry)worker.retryPending();
        return s.terminal!=ss::WorkerReason::NoEstimate||(!s.queued&&!s.in_flight&&!s.pending_retry);});
    worker.join();const auto stats=worker.statistics();
    return {{"schema_version",1},{"case","paced_rbpf_worker_40ms_v1"},{"truth_seed",truth_seed},{"stream_seed",stream_seed},
        {"planned_windows",frames/2},{"offered_windows",submissions.size()},{"submissions",submissions},{"queue_capacity",4},{"overflow_retention_capacity",1},
        {"fixture_fnv64",fixture_hash},
        {"analytic_recent_fault_bits",labels},
        {"node_workers",6},{"cadence_us",40000},{"maximum_result_age_us",50000},{"committed_windows",audit->commits()},
        {"processed",stats.processed},{"overloads",stats.overloads},{"retries",stats.retries},{"lost",stats.lost},
        {"peak_queued",stats.peak_queued},{"stale_completions",stats.stale_completions},{"max_processing_us",stats.max_processing_us},
        {"terminal_reason",int(stats.terminal)},{"usable_snapshots",usable},{"deadline_qualified",false},{"confidence_qualified",false},
        {"control_qualified",false},{"held_out_opened",false},{"production_connected",false},{"accuracy_screen",false}};
}
}
int main(int argc,char** argv){try{
    if((argc==2||argc==3)&&std::string(argv[1])=="--queue-benchmark"){
        check(argc==2||std::string(argv[2])=="--one-label-delay","unknown queue method flag");std::cout<<pacedBenchmark(argc==3?1:2).dump()<<'\n';return 0;}
    check(argc==1,"usage: [--queue-benchmark [--one-label-delay]]");retentionAndAge(1);retentionAndAge(2);lossAndStop();
    std::cout<<json{{"case","rbpf_worker_contracts"},{"checks",checks},{"passed",true},{"event_bytes",sizeof(cl::RbpfWindowEvent)},
        {"payload_bytes",sizeof(cl::RbpfWorkerPayload)},{"production_connected",false},{"deadline_qualified",false}}.dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<"RBPF worker: "<<e.what()<<'\n';return 1;}}
