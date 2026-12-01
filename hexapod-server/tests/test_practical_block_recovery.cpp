#include "support/practical_block_calibration_fixture.hpp"
#include "support/practical_tail_development_fixture.hpp"
#include <atomic>
#include <chrono>
#include <iostream>
#include <thread>

namespace t=practical_local::tail;
namespace b=t::block;
namespace a=practical_local::body_flow::async;
namespace m=practical_local::multirate;
namespace {
unsigned checks{};void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
struct Time {uint64_t value{1000000};bool late{};unsigned reads{};};
struct Harness {
    Time time{};server_shadow::WorkerClock clock{&time,[](void* p)noexcept{auto& c=*static_cast<Time*>(p);return c.value+(c.late?(c.reads++%2?51000:0):0);}};
    a::Processor processor{a::Model{},clock};a::Payload value{};
    a::Worker::Processed send(a::Input input,uint64_t host){time.value=host;const auto result=processor.process(input,host,{});if(result.computed)value=result.value;return result;}
    void evidence(m::Kind kind,uint64_t sequence,uint64_t time_us,uint64_t epoch=1){a::Input input;input.height={kind,sequence,epoch,time_us,kind==m::Kind::Range?.17:0};
        const auto result=send(input,time_us);check(result.accepted&&result.computed,"height evidence rejected");}
    a::Input flow(uint64_t end,uint64_t sequence,uint64_t epoch=1){a::Input input;input.kind=a::Kind::FlowExposure;input.flow.sequence=sequence;input.flow.epoch=epoch;input.flow.exposure_end_us=end;
        for(size_t k=0;k<4;++k)input.flow.segments[k].oldest_input_us=end-20000+k*5000+500;return input;}
    void warmup(uint64_t start,uint64_t epoch,uint64_t sequence){for(uint64_t k=0;k<=24;++k){evidence(m::Kind::Acceleration,sequence+k,start+k*10000,epoch);
        if(k%10==0)evidence(m::Kind::Range,sequence+k/10,start+k*10000,epoch);}}
};
void direct(const t::Density& shape,const t::OutputRegions& calibration){
    Harness h;h.warmup(1000000,1,1);const auto first=h.send(h.flow(1240000,1),1245000);
    check(first.value.available&&t::describeRegions(first.value,calibration,shape,b::context(),1245000).available,"baseline block view unavailable");
    const auto original=h.value;h.evidence(m::Kind::Acceleration,30,1250000);
    check(h.value.time_us==original.time_us&&h.value.oldest_fast_us==original.oldest_fast_us,"IMU tick renewed exposure");
    h.evidence(m::Kind::Acceleration,31,1271000);
    check(!h.value.available&&!t::describeRegions(h.value,calibration,shape,b::context(),1271000).available,"stale flow retained qualified region");
    h.warmup(1400000,1,100);auto packet=h.flow(1640000,2);h.time.late=true;h.time.reads=0;
    const auto missed=h.send(packet,1645000);h.time.late=false;
    check(missed.computed&&!missed.value.available&&std::string_view(missed.value.reason)=="worker_deadline_miss","deadline did not invalidate sample");
    check(!t::describeRegions(missed.value,calibration,shape,b::context(),1696000).available,"deadline failure retained block region");
    h.evidence(m::Kind::Acceleration,150,1720000);check(!h.value.available,"one IMU tick bypassed range recovery");
    h.warmup(1800000,1,200);const auto recovered=h.send(h.flow(2040000,3),2045000);
    check(recovered.value.available&&t::describeRegions(recovered.value,calibration,shape,b::context(),2045000).available,"same-epoch guarded recovery failed");
    check(!recovered.value.control_authority&&!recovered.value.uncertainty_qualified,"recovery promoted authority");
    h.warmup(2200000,2,1);const auto new_epoch=h.send(h.flow(2440000,1,2),2445000);
    check(new_epoch.value.available&&new_epoch.value.epoch==2,"actual processor did not recover new epoch");
    check(!t::describeRegions(new_epoch.value,calibration,shape,b::context(),2445000).available,"new epoch silently borrowed old calibration");
    std::stop_source stop;stop.request_stop();check(!h.processor.process({},h.time.value,stop.get_token()).computed,"cancelled work published");
}
struct PublishedThenBlocked final:a::Worker::Processor {
    a::Payload first;std::atomic<bool>& entered;unsigned calls{};
    PublishedThenBlocked(a::Payload value,std::atomic<bool>& flag):first(value),entered(flag){}
    a::Worker::Processed process(const a::Input&,uint64_t,std::stop_token stop)override{
        if(++calls==1){a::Worker::Processed result;result.computed=true;result.last_evidence_us=first.oldest_fast_us;result.value=first;return result;}
        entered.store(true);while(!stop.stop_requested())std::this_thread::yield();return {};
    }
};
template<class Predicate> void until(Predicate predicate,const char* why){const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while(!predicate()&&std::chrono::steady_clock::now()<deadline)std::this_thread::yield();check(predicate(),why);}
void pressure(const t::Density& shape,const t::OutputRegions& calibration){
    Harness h;h.warmup(1000000,1,1);h.send(h.flow(1240000,1),1245000);
    std::atomic<uint64_t> now{1245000};server_shadow::WorkerSettings settings;settings.clock={&now,[](void* p)noexcept{return static_cast<std::atomic<uint64_t>*>(p)->load();}};
    std::atomic<bool> entered{};a::Worker worker(std::make_unique<PublishedThenBlocked>(h.value,entered),settings);
    check(worker.submit({},now.load())==server_shadow::Submission::Accepted,"baseline submission failed");
    until([&]{return a::snapshot(worker).available;},"baseline worker did not publish");
    check(t::describeRegions(a::snapshot(worker).value,calibration,shape,b::context(),now.load()).available,"published baseline did not bind calibration");
    worker.submit({},now.load());until([&]{return entered.load();},"blocked worker did not enter");
    unsigned retained=0,lost=0;for(unsigned k=0;k<20;++k){const auto code=worker.submit({},now.load());retained+=code==server_shadow::Submission::RetainedUnderPressure;lost+=code==server_shadow::Submission::InputLost;}
    check(retained==1&&lost>0,"pressure did not exercise retained-input/loss fence");
    check(!a::snapshot(worker).available&&!t::describeRegions(a::snapshot(worker).value,calibration,shape,b::context(),now.load()).available,"source loss left old region available");
    worker.join();check(worker.statistics().terminal==server_shadow::WorkerReason::InputLost,"loss fence silently cleared");
}
}
int main(){try{
    const auto mapped=t::mapExposure(t::development::fixture());const t::Density reference(mapped.law);const auto law=t::standardizedLaw(reference);
    if(!law)throw std::runtime_error("score identity unavailable");const t::Density shape(*law);const auto region=b::prepared(shape);
    direct(shape,region);pressure(shape,region);
    std::cout<<"practical_block_recovery checks="<<checks<<" stale_deadline_epoch_cancel_pressure_guarded=true control_authority=false\n";return 0;
}catch(const std::exception& error){std::cerr<<error.what()<<" after "<<checks<<" checks\n";return 1;}}
