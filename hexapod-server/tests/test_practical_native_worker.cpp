#include "support/native_geometry_fixture.hpp"
#include <atomic>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>

namespace n=practical_native;namespace a=n::async;namespace s=server_shadow;using namespace native_test;
namespace {
unsigned checks{};void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
struct Clock {std::atomic<uint64_t> now{1000000};s::WorkerClock clock(){return {this,[](void* p)noexcept{return static_cast<Clock*>(p)->now.load();}};}};
template<class Predicate>void until(Predicate predicate){const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(3);
    while(!predicate()){if(std::chrono::steady_clock::now()>end)throw std::runtime_error("worker wait exceeded 3 s");std::this_thread::yield();}}
void submit(a::Worker& worker,const a::Input& input,uint64_t host){check(worker.submit(input,host)==s::Submission::Accepted,"worker submission failed");}
void asynchronous(){Clock clock;const auto m=workerModel();s::WorkerSettings settings;settings.clock=clock.clock();
    a::Worker worker(std::make_unique<a::Processor>(m,clock.clock()),settings);
    for(size_t r=0;r<4;++r){submit(worker,{sample(r),m.descriptor.source_epoch},1000000);until([&]{return worker.statistics().processed>=r+1;});}
    until([&]{return a::snapshot(worker).available;});auto view=a::snapshot(worker);
    check(view.payload.observation.flow_sequence==1&&view.payload.new_flow_evidence,"first flow identity lost");
    check(!view.payload.control_authority&&!view.payload.native_qualified,"worker granted authority");
    clock.now=1005000;submit(worker,{sample(3),m.descriptor.source_epoch},1005000);
    until([&]{return worker.statistics().processed>=5;});until([&]{return a::snapshot(worker).result_revision==5;});view=a::snapshot(worker);
    check(view.available&&!view.payload.new_flow_evidence&&!view.payload.support_revised,"duplicate became independent flow evidence");
    check(view.payload.observation.oldest_fast_us==968000&&view.payload.history.duplicates==1,"duplicate renewed support age");
    clock.now=1020001;check(!a::snapshot(worker).available,"worker snapshot freshened original exposure");
    submit(worker,{{},m.descriptor.source_epoch,a::Kind::Tick},1020001);until([&]{return worker.statistics().processed>=6;});
    until([&]{return a::snapshot(worker).result_revision==6;});view=a::snapshot(worker);
    check(!view.available&&view.payload.status==a::Status::HistoryUnavailable,"stale tick left old geometry usable");
    clock.now=1030000;for(size_t r=0;r<4;++r)submit(worker,{sample(r,2,1025000),m.descriptor.source_epoch},1030000);
    until([&]{const auto v=a::snapshot(worker);return v.available&&v.payload.observation.flow_sequence==2;});
    submit(worker,{{},m.descriptor.source_epoch,a::Kind::SourceFault},1030000);
    until([&]{return a::snapshot(worker).reason==s::WorkerReason::SourceFault;});
    check(!a::snapshot(worker).available,"source fault left worker observation usable");worker.requestStop();worker.join();
}
void retainedAndDeadlines(){Clock clock;auto m=workerModel();a::Processor processor(m,clock.clock());std::stop_source stop;
    a::Worker::Processed out;
    // Flow first is retained. Late supports complete that same exposure; no
    // fictitious new flow sequence is created when its result becomes usable.
    out=processor.process({sample(3),m.descriptor.source_epoch},1000000,stop.get_token());
    check(out.computed&&!out.value.observation.available,"flow-only input projected without history");
    for(size_t r=0;r<3;++r)out=processor.process({sample(r),m.descriptor.source_epoch},1000000,stop.get_token());
    check(out.value.observation.available&&out.value.observation.flow_sequence==1,"late supports lost pending exposure");
    auto changed=sample(1,2,995000);out=processor.process({changed,m.descriptor.source_epoch},1000000,stop.get_token());
    check(out.value.observation.available&&!out.value.new_flow_evidence,"support update invented a new flow");
    clock.now=1060000;out=processor.process({sample(3,2,1030000),m.descriptor.source_epoch},1035000,stop.get_token());
    check(!out.value.observation.available,"worker queue delay hidden from exposure age");
    out=processor.process({{},m.descriptor.source_epoch+1,a::Kind::Tick},1060000,stop.get_token());
    check(!out.accepted,"worker silently crossed source epoch");
    auto unknown=m;unknown.descriptor.evidence[size_t(n::Premise::Mounting)].state=n::State::Unknown;
    a::Processor missing(unknown,clock.clock());out=missing.process({sample(0),m.descriptor.source_epoch},1060000,stop.get_token());
    check(out.accepted&&out.computed&&!out.value.observation.available,"unknown physical model did not report observation unavailable");
}
void completionAndSlowExpiry(){
    const auto m=workerModel();std::stop_source stop;
    struct CompletingClock {uint64_t now{1000000};unsigned reads{};bool late{};
        s::WorkerClock clock(){return {this,[](void* p)noexcept{auto& c=*static_cast<CompletingClock*>(p);++c.reads;
            if(c.late&&c.reads%2==0)c.now+=20001;
            return c.now;}};}} clock;
    a::Processor processor(m,clock.clock());
    for(size_t r=0;r<3;++r)processor.process({sample(r),m.descriptor.source_epoch},1000000,stop.get_token());
    clock.late=true;const auto late=processor.process({sample(3),m.descriptor.source_epoch},1000000,stop.get_token());
    check(late.value.status==a::Status::CompletionStale&&!late.value.observation.available,"processing time did not expire completed observation");
    check(late.value.observation.enclosure[0].lower==0&&late.value.observation.enclosure[0].upper==0,"stale completion retained usable enclosure");
    Clock realtime;s::WorkerSettings settings;settings.clock=realtime.clock();a::Worker worker(std::make_unique<a::Processor>(m,realtime.clock()),settings);
    for(size_t r=0;r<4;++r)submit(worker,{sample(r,1,r==0?853000:990000),m.descriptor.source_epoch},1000000);
    until([&]{return a::snapshot(worker).available;});
    realtime.now=1002001;const auto view=a::snapshot(worker);
    check(!view.available&&view.reason==s::WorkerReason::Ready,"slow range did not independently expire while fast evidence stayed fresh");
    check(!view.payload.observation.available,"slow-expired snapshot payload still marked available");worker.requestStop();worker.join();
}
class Blocked final:public a::Worker::Processor {
public:
    std::atomic<bool> entered{},release{};a::Processor delegate;
    Blocked(a::Model m,s::WorkerClock clock):delegate(m,clock){}
    a::Worker::Processed process(const a::Input& input,uint64_t host,std::stop_token stop)override {
        entered=true;const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(2);
        while(!release&&!stop.stop_requested()&&std::chrono::steady_clock::now()<end)std::this_thread::yield();
        return delegate.process(input,host,stop);
    }
};
void pressure(){Clock clock;const auto m=workerModel();s::WorkerSettings settings;settings.clock=clock.clock();
    auto processor=std::make_unique<Blocked>(m,clock.clock());auto* gate=processor.get();a::Worker worker(std::move(processor),settings);
    submit(worker,{sample(0),m.descriptor.source_epoch},1000000);until([&]{return gate->entered.load();});
    for(size_t i=0;i<16;++i)submit(worker,{{},m.descriptor.source_epoch,a::Kind::Tick},1000000);
    check(worker.submit({{},m.descriptor.source_epoch,a::Kind::Tick},1000000)==s::Submission::RetainedUnderPressure,"queue overflow not retained");
    check(!a::snapshot(worker).available,"pressure retained old observation");
    check(worker.submit({{},m.descriptor.source_epoch,a::Kind::Tick},1000000)==s::Submission::InputLost,"unretainable input did not fence worker");
    gate->release=true;until([&]{return worker.statistics().terminal==s::WorkerReason::InputLost;});
    check(!a::snapshot(worker).available&&worker.statistics().lost==1,"worker recovered silently after input loss");worker.requestStop();worker.join();
}
void longReplay(){Clock clock;auto m=workerModel();m.geometry.planar_acceleration_bound_mps2=.05;
    a::Processor processor(m,clock.clock());std::stop_source stop;uint64_t ready{},evictions{},max_compute{};
    std::vector<uint64_t> cost_ns;cost_ns.reserve(60000);
    const auto start=std::chrono::steady_clock::now();
    // Ten MINUTES of deterministic event time at 100 Hz, not a ten-minute
    // hardware/real-time confidence soak. Memory is bounded throughout.
    for(uint64_t cycle=1;cycle<=60000;++cycle){const uint64_t end=1000000+cycle*10000;clock.now=end+5000;
        const double time=double(cycle)*.01-.001;
        // Analytic means of continuously changing motion over the actual
        // exposure; do not compare exposure observations to an endpoint speed.
        const double vx=.06*(std::cos(.3*(time-.02))-std::cos(.3*time))/(.3*.02);
        const double vy=.03*(std::sin(.4*time)-std::sin(.4*(time-.02)))/(.4*.02);
        const auto began=std::chrono::steady_clock::now();
        a::Worker::Processed result;
        for(size_t r=0;r<4;++r){auto data=sample(r,cycle,end);
            if(r==3){data.values[0]=vx*.02/.174/.001;data.values[1]=-vy*.02/.174/.001;}
            result=processor.process({data,m.descriptor.source_epoch},clock.now.load(),stop.get_token());
            check(result.accepted,"long replay source rejected");}
        const auto& value=result.value.observation;check(value.available,"long replay lost bounded observation");
        check(value.enclosure[1].lower<=vx&&value.enclosure[1].upper>=vx&&value.enclosure[2].lower<=vy&&value.enclosure[2].upper>=vy,"long replay velocity escaped enclosure");
        for(auto count:result.value.history.retained)check(count<=32,"history exceeded fixed memory bound");
        ++ready;evictions=result.value.history.evictions;max_compute=std::max(max_compute,result.value.compute_us);
        cost_ns.push_back(uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-began).count()));
    }
    const auto elapsed=std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now()-start).count();
    std::sort(cost_ns.begin(),cost_ns.end());
    std::cout<<"{\"scope\":\"synthetic_native_history_geometry_600s_not_physical_soak\",\"event_time_s\":600,\"ready_exposures\":"<<ready
        <<",\"evictions\":"<<evictions<<",\"wall_ms\":"<<elapsed<<",\"four_event_cycle_p99_ns\":"<<cost_ns[59399]
        <<",\"four_event_cycle_max_ns\":"<<cost_ns.back()<<",\"injected_clock_compute_us\":"<<max_compute<<",\"native_qualified\":false,\"control_authority\":false}\n";
}
}
int main(){try{asynchronous();retainedAndDeadlines();completionAndSlowExpiry();pressure();longReplay();std::cout<<"native_worker checks="<<checks<<" control_authority=false native_qualified=false\n";return 0;}
catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
