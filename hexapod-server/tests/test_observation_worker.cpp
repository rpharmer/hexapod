#include "utils/observation_worker.hpp"
#include <condition_variable>
#include <iostream>
#include <string>
#include <vector>

namespace {
using namespace server_shadow;
unsigned checks{};
void check(bool ok,const char* message){++checks;if(!ok)throw std::runtime_error(message);}
template<class Predicate>void await(Predicate predicate){
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(5);
    while(!predicate()){
        if(std::chrono::steady_clock::now()>deadline)throw std::runtime_error("worker test wait timed out");
        std::this_thread::yield();
    }
}
struct Clock {
    std::atomic<uint64_t> value{1000000};
    WorkerSettings settings(){return {50000,{this,[](void* p)noexcept{return static_cast<Clock*>(p)->value.load();}}};}
};
struct Event {uint64_t value{},evidence{1000000};bool reject{},throws{},uncomputed{};};
struct Payload {uint64_t count{},digest{},host{},value{};};
template<size_t Capacity>using Worker=ObservationWorker<Event,Payload,Capacity>;
struct Gate {
    std::mutex mutex;std::condition_variable_any cv;bool released{};std::atomic<bool> entered{};std::atomic<unsigned> callbacks{};
    void wait(std::stop_token stop){std::unique_lock lock(mutex);std::stop_callback callback(stop,[this]{++callbacks;});entered=true;cv.wait(lock,stop,[this]{return released;});}
    void release(){{std::lock_guard lock(mutex);released=true;}cv.notify_all();}
};
template<size_t Capacity>class Processor final:public Worker<Capacity>::Processor {
    Gate* gate_;uint64_t block_,count_{},digest_{};
public:
    Processor(Gate* gate=nullptr,uint64_t block=0):gate_(gate),block_(block){}
    typename Worker<Capacity>::Processed process(const Event& e,uint64_t host,std::stop_token stop)override{
        if(gate_&&e.value==block_)gate_->wait(stop);
        if(stop.stop_requested())return {};
        if(e.throws)throw std::runtime_error("injected processor exception");
        ++count_;digest_=digest_*31+e.value;
        return {!e.reject,!e.uncomputed,e.evidence,{count_,digest_,host,e.value}};
    }
};
template<class W>auto viewReady(W& w,uint64_t value){
    typename W::View view;await([&]{view=w.trySnapshot();return view.computed&&view.value.value==value;});return view;
}
void pressure(bool delayed){
    Clock clock;Gate gate;Worker<2> worker(std::make_unique<Processor<2>>(&gate,2),clock.settings());
    check(worker.submit({1},1000000)==Submission::Accepted,"initial accepted");viewReady(worker,1);
    check(worker.submit({2},1000000)==Submission::Accepted,"blocked work accepted");await([&]{return gate.entered.load();});
    check(worker.submit({3},1000000)==Submission::Accepted&&worker.submit({4},1000000)==Submission::Accepted,"fixed ring filled");
    check(worker.submit({5},1000000)==Submission::RetainedUnderPressure,"first overflow retained exactly");
    auto view=worker.trySnapshot();check(!view.computed&&view.reason==WorkerReason::Pressure&&view.value.value==0,"pressure fences previously valid result and clears payload");
    check(!worker.retryPending(),"full queue cannot retry or freshen staged input");
    // Solver is intentionally blocked. Reading 10,000 snapshots must not wait
    // on that solver, and neither may the producer's failed retry.
    for(unsigned i=0;i<10000;++i)check(!worker.trySnapshot().computed,"reader never takes a processor lock");
    if(delayed)clock.value=1060001;
    gate.release();await([&]{return worker.statistics().processed>=4;});
    check(worker.trySnapshot().reason==WorkerReason::Pressure,"older in-flight completions cannot clear barrier");
    check(worker.retryPending(),"retry original overflow after space opens");
    await([&]{return worker.statistics().publications==5;});
    if(delayed){view=worker.trySnapshot();check(!view.computed&&view.reason==WorkerReason::Stale,"retry preserves original admission age");
        check(worker.submit({6,1060001},1060001)==Submission::Accepted,"fresh evidence after recovered pressure accepted");view=viewReady(worker,6);
    }else view=viewReady(worker,5);
    check(view.value.count==(delayed?6u:5u)&&view.value.host==(delayed?1060001u:1000000u),"single processor history persists across exact retry");
    uint64_t digest=0;for(unsigned i=1;i<=(delayed?6u:5u);++i)digest=digest*31+i;
    check(view.value.digest==digest,"FIFO digest includes every event exactly once");
    check(!view.control_qualified&&!view.confidence_qualified,"worker cannot grant authority");
    const auto stats=worker.statistics();check(stats.peak_queued==2&&stats.overloads==1&&stats.retries==1&&stats.lost==0&&!stats.pending_retry,"bounded pressure accounting");
    worker.requestStop();worker.join();check(!worker.trySnapshot().computed&&worker.statistics().processed==stats.admitted,"stop suppresses result; all retained inputs accounted");
}
void lostInput(){
    Clock clock;Gate gate;Worker<1> worker(std::make_unique<Processor<1>>(&gate,2),clock.settings());
    worker.submit({1},1000000);viewReady(worker,1);worker.submit({2},1000000);await([&]{return gate.entered.load();});
    check(worker.submit({3},1000000)==Submission::Accepted,"lost test queued item");
    check(worker.submit({4},1000000)==Submission::RetainedUnderPressure,"lost test retained first overflow");
    check(worker.submit({5},1000000)==Submission::InputLost,"second unretainable input is not silently dropped");
    check(gate.callbacks==0,"producer-side fault fence does not invoke blocking processor cancellation callbacks");
    worker.join();const auto view=worker.trySnapshot();
    check(!view.computed&&view.reason==WorkerReason::InputLost&&view.value.count==0,"lost evidence permanently invalidates old estimate");
    check(worker.submit({6},1000000)==Submission::Faulted&&!worker.retryPending(),"no automatic prior reset or nuisance relearning after loss");
    const auto stats=worker.statistics();check(stats.lost==1&&stats.pending_retry&&stats.queued==1&&!stats.running,"unprocessed prefix and staged evidence visible after fault");
}
void freshness(){
    Clock clock;Worker<4> worker(std::make_unique<Processor<4>>(),clock.settings());
    worker.submit({1},1000000);viewReady(worker,1);clock.value=1040000;
    worker.submit({2,1000000},1040000);auto view=viewReady(worker,2);
    check(view.age_us==40000,"repeated evidence retains source age even with fresh host receipt");
    clock.value=1050001;view=worker.trySnapshot();check(!view.computed&&view.reason==WorkerReason::Stale&&view.value.count==0,"source age plus processing/read age expires");
    worker.submit({3,1000000,false,false,true},1050001);await([&]{return worker.statistics().processed==3;});
    check(worker.trySnapshot().reason==WorkerReason::Stale,"prediction or incomplete update cannot renew a raw-evidence timestamp");
    worker.submit({4,1050001},1050001);viewReady(worker,4);worker.requestStop();worker.join();
}
void faults(){
    for(unsigned fault=0;fault<4;++fault){Clock clock;Worker<2> worker(std::make_unique<Processor<2>>(),clock.settings());
        worker.submit({1},1000000);viewReady(worker,1);Event event{2};
        if(fault==0)event.reject=true;
        if(fault==1)event.throws=true;
        if(fault==2)event.evidence=1000001;
        if(fault==3)event.evidence=0;
        worker.submit(event,1000000);await([&]{return worker.statistics().terminal!=WorkerReason::NoEstimate;});worker.join();const auto view=worker.trySnapshot();
        check(!view.computed&&view.reason==(fault==1?WorkerReason::ProcessorException:WorkerReason::SourceFault),"invalid processor/source cannot leave last-good usable");
        check(worker.statistics().exceptions==(fault==1?1u:0u),"exceptions counted without crossing thread boundary");
    }
    {Clock clock;Worker<2> worker(std::make_unique<Processor<2>>(),clock.settings());worker.submit({1},1000000);viewReady(worker,1);
        clock.value=999999;check(worker.trySnapshot().reason==WorkerReason::ClockReversed,"negative queue/read age fails closed");worker.join();}
    {Clock clock;Worker<2> worker(std::make_unique<Processor<2>>(),clock.settings());check(worker.submit({1},0)==Submission::Faulted,"zero host timestamp rejected");worker.join();}
    {Clock clock;Worker<2> worker(std::make_unique<Processor<2>>(),clock.settings());worker.submit({1},1000000);viewReady(worker,1);
        check(worker.submit({2,999999},999999)==Submission::Faulted,"host-clock reversal cannot be hidden by a monotone queue clock");worker.join();}
    {Clock clock;Worker<2> worker(std::make_unique<Processor<2>>(),clock.settings());worker.submit({1},1000000);viewReady(worker,1);
        clock.value=1060000;check(worker.trySnapshot().reason==WorkerReason::Stale,"old result first expires");
        clock.value=1040000;check(worker.trySnapshot().reason==WorkerReason::ClockReversed,"clock reversal cannot revive an expired result even above original admission time");worker.join();}
}
void lifecycle(){
    for(unsigned i=0;i<32;++i){Clock clock;Worker<2> worker(std::make_unique<Processor<2>>(),clock.settings());worker.requestStop();worker.requestStop();worker.join();
        check(worker.submit({1},1000000)==Submission::Stopped&&!worker.trySnapshot().computed&&!worker.statistics().running,"idle shutdown is idempotent and cannot lose wakeup");}
    Clock clock;Gate gate;Worker<2> worker(std::make_unique<Processor<2>>(&gate,1),clock.settings());worker.submit({1},1000000);await([&]{return gate.entered.load();});
    worker.requestStop();check(gate.callbacks==0,"no processor stop callback can run on the nonwaiting signal path");
    // The condition-variable stop callback can wake the worker, which then
    // unregisters our separate audit callback before request_stop reaches it.
    worker.join();check(gate.callbacks<=1&&!worker.statistics().running&&worker.statistics().terminal==WorkerReason::NoEstimate,"lifecycle join performs cooperative cancellation, not source fault");
}
void scheduling(){
    Clock clock;auto settings=clock.settings();settings.affinity_cpu=1000000;
    {Worker<2> worker(std::make_unique<Processor<2>>(),settings);
        await([&]{return worker.statistics().terminal==WorkerReason::SchedulingUnavailable;});worker.join();
        check(!worker.trySnapshot().computed&&!worker.statistics().affinity_applied&&worker.statistics().processed==0,"unavailable requested CPU cannot silently run with unqualified scheduling");}
#ifdef __linux__
    cpu_set_t original;CPU_ZERO(&original);check(sched_getaffinity(0,sizeof(original),&original)==0,"read current caller affinity");int cpu=-1;
    for(int i=0;i<CPU_SETSIZE;++i)if(CPU_ISSET(i,&original)){cpu=i;break;}
    check(cpu>=0,"at least one caller CPU available");settings.affinity_cpu=cpu;
    {Worker<2> worker(std::make_unique<Processor<2>>(),settings);worker.submit({1},1000000);viewReady(worker,1);check(worker.statistics().affinity_applied&&worker.statistics().affinity_cpu==cpu,"explicit worker CPU applied before processing");worker.join();}
    cpu_set_t after;CPU_ZERO(&after);check(sched_getaffinity(0,sizeof(after),&after)==0&&CPU_EQUAL(&original,&after),"worker scheduling does not change caller affinity or global policy");
#endif
}
void concurrentReaders(){
    Clock clock;Worker<8> worker(std::make_unique<Processor<8>>(),clock.settings());std::atomic<bool> done{};std::atomic<uint64_t> reads{},errors{};
    std::vector<std::jthread> readers;
    for(unsigned i=0;i<3;++i)readers.emplace_back([&](std::stop_token stop){while(!done.load()&&!stop.stop_requested()){
        const auto v=worker.trySnapshot();++reads;
        if(v.control_qualified||v.confidence_qualified||(v.computed&&v.value.count!=v.value.value)||(!v.computed&&v.value.count))++errors;
    }});
    for(unsigned i=1;i<=2000;++i){const auto s=worker.submit({i},1000000);check(s==Submission::Accepted||s==Submission::RetainedUnderPressure,"single producer respects staged backpressure");
        if(s==Submission::RetainedUnderPressure)await([&]{return worker.retryPending();});}
    const auto view=viewReady(worker,2000);done=true;for(auto& reader:readers)reader.join();
    check(view.value.count==2000&&reads>0&&errors==0,"concurrent snapshots are coherent and observation-only");
    worker.requestStop();worker.join();check(worker.statistics().processed==2000&&worker.statistics().lost==0,"stress preserves all evidence exactly once");
    std::cout<<"{\"case\":\"observation_worker_concurrent_readers\",\"events\":2000,\"readers\":3,\"reads\":"<<reads<<",\"overloads\":"<<worker.statistics().overloads<<",\"lost\":0}\n";
}
}
int main(){try{pressure(false);pressure(true);lostInput();freshness();faults();lifecycle();scheduling();concurrentReaders();
    std::cout<<"{\"case\":\"observation_worker_contracts\",\"checks\":"<<checks<<",\"qualified\":false,\"status\":\"passed\"}\n";
}catch(const std::exception& e){std::cerr<<e.what()<<" after "<<checks<<" checks\n";return 1;}}
