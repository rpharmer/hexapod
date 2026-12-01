#include "support/practical_body_flow_worker.hpp"
#include <atomic>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace a=practical_local::body_flow::async;
namespace m=practical_local::multirate;
namespace {
unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
a::Input evidence(m::Kind kind,uint64_t seq,uint64_t time,uint64_t epoch=1){
    a::Input in;in.height={kind,seq,epoch,time,kind==m::Kind::Range?.17:0};return in;
}
a::Input flow(uint64_t end,uint64_t seq,uint64_t epoch=1){
    a::Input in;in.kind=a::Kind::FlowExposure;auto& f=in.flow;f.sequence=seq;f.epoch=epoch;f.exposure_end_us=end;f.count=4;
    f.image={.08/.25,.04/.25}; // level sensor, h .17 + camera mount .08
    for(size_t k=0;k<4;++k){f.segments[k].oldest_input_us=end-20000+k*5000+2500-1000;f.segments[k].duration_us=5000;}
    return in;
}
void direct(){
    struct Time{uint64_t value{1000000};bool late{};unsigned reads{};} time;
    server_shadow::WorkerClock clock{&time,[](void* p)noexcept{auto& t=*static_cast<Time*>(p);return t.value+(t.late?(t.reads++%2?51000:0):0);}};
    a::Processor processor({},clock);a::Worker::Processed result;uint64_t ranges=0;
    for(uint64_t k=0;k<=40;++k){time.value=1000000+k*10000;result=processor.process(evidence(m::Kind::Acceleration,k+1,time.value),time.value,{});
        if(k%10==0)result=processor.process(evidence(m::Kind::Range,++ranges,time.value),time.value,{});}
    time.value=1405000;const auto packet=flow(1400000,1);result=processor.process(packet,time.value,{});
    check(result.accepted&&result.computed&&result.value.available,"combined worker failed nominal flow");
    check(std::abs(result.value.mean[1]-.08)<1e-12&&std::abs(result.value.mean[2]+.04)<1e-12,"combined flow wrong");
    check(result.value.time_us==1390000&&result.last_evidence_us==1380000,"flow reference or original evidence lost");
    const auto original=result.value;
    time.value=1410000;result=processor.process(evidence(m::Kind::Acceleration,42,time.value),time.value,{});
    check(result.value.available&&result.value.time_us==original.time_us&&result.last_evidence_us==1380000,"IMU tick freshened old flow");
    time.value=1420000;result=processor.process(packet,time.value,{});
    check(result.value.available&&result.last_evidence_us==1380000&&result.value.flow_sequence==1,"duplicate renewed flow identity");
    auto bad=packet;bad.flow.image[0]+=.1;check(!processor.process(bad,time.value,{}).accepted,"mutated flow ID admitted");
    bad=flow(1410000,2);check(!processor.process(bad,time.value,{}).accepted,"overlapping exposure admitted");
    time.value=1431000;result=processor.process(evidence(m::Kind::Acceleration,43,time.value),time.value,{});
    check(!result.value.available,"continued IMU ticks kept expired flow available");
    bad=flow(1440000,2);bad.synthetic=false;time.value=1445000;
    check(!processor.process(bad,time.value,{}).accepted,"physical source activated");
    bad.synthetic=true;bad.exact_timing=false;check(!processor.process(bad,time.value,{}).accepted,"unqualified timing activated");
    bad=flow(1440000,2,2);check(!processor.process(bad,time.value,{}).accepted,"mixed height/flow epoch admitted");
    bad=flow(1440000,2);bad.flow.count=17;check(!processor.process(bad,time.value,{}).accepted,"capacity exceeded");
    bad=flow(1440000,2);bad.flow.segments[0].oldest_input_us=0;check(!processor.process(bad,time.value,{}).accepted,"missing context evidence time admitted");
    bad=flow(1440000,2);time.late=true;result=processor.process(bad,time.value,{});time.late=false;
    check(!result.value.available&&std::string_view(result.value.reason)=="worker_deadline_miss","late flow result committed");
    time.value=1500000;result=processor.process(evidence(m::Kind::Acceleration,44,time.value),time.value,{});
    check(!result.value.available,"deadline recovery bypassed range warmup");
    std::stop_source stop;stop.request_stop();check(!processor.process({},time.value,stop.get_token()).computed,"cancelled result published");
    check(!original.control_authority&&!original.uncertainty_qualified,"worker gained authority");
}
void async(){
    std::atomic<uint64_t> now{2000000};server_shadow::WorkerClock clock{&now,[](void* p)noexcept{return static_cast<std::atomic<uint64_t>*>(p)->load();}};
    server_shadow::WorkerSettings settings;settings.clock=clock;
    a::Worker worker(std::make_unique<a::Processor>(a::Model{},clock),settings);uint64_t expected=0,ranges=0,flows=0;
    const auto submit=[&](a::Input input){
        check(worker.submit(input,now.load())==server_shadow::Submission::Accepted,"paced submit failed");++expected;
        const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(2);bool matched=false;
        while(std::chrono::steady_clock::now()<until){const auto out=worker.trySnapshot();if(out.computed&&out.result_sequence==expected){matched=true;break;}std::this_thread::yield();}
        check(matched,"combined worker publication missing");
    };
    for(uint64_t k=0;k<=100;++k){
        const uint64_t time=2000000+k*10000;now.store(time);submit(evidence(m::Kind::Acceleration,k+1,time));
        if(k%10==0)submit(evidence(m::Kind::Range,++ranges,time));
        if(k>=40&&k%2==0){now.store(time+5000);submit(flow(time,++flows));
            const auto out=a::snapshot(worker);check(out.available,"async flow unavailable");
            check(out.value.time_us==time-10000&&out.value.flow_sequence==flows,"async reference changed");
            check(out.value.frame==a::Frame::GravityAlignedBodyHeadingAtExposureMidpoint,"async frame changed");
            check(!out.value.control_authority&&!out.value.uncertainty_qualified,"async gained authority");}
    }
    now.store(3030001);check(!a::snapshot(worker).available,"cached flow did not expire");
    worker.join();check(!a::snapshot(worker).available,"stopped flow stayed available");
    check(!worker.statistics().lost&&worker.statistics().processed==expected,"paced worker lost input");
}
struct Blocked final:a::Worker::Processor{
    std::atomic<bool>& entered;explicit Blocked(std::atomic<bool>& flag):entered(flag){}
    a::Worker::Processed process(const a::Input&,uint64_t,std::stop_token stop)override{entered.store(true);while(!stop.stop_requested())std::this_thread::yield();return {};}
};
void pressure(){
    std::atomic<bool> entered{};a::Worker worker(std::make_unique<Blocked>(entered));server_shadow::WorkerClock clock;auto host=clock.now();
    worker.submit(evidence(m::Kind::Acceleration,1,host),host);
    const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(2);while(!entered.load()&&std::chrono::steady_clock::now()<until)std::this_thread::yield();
    check(entered.load(),"blocked worker failed to start");unsigned retained=0,lost=0;
    for(uint64_t k=2;k<21;++k){host=clock.now();const auto code=worker.submit(evidence(m::Kind::Acceleration,k,host),host);
        retained+=code==server_shadow::Submission::RetainedUnderPressure;lost+=code==server_shadow::Submission::InputLost;}
    check(retained==1&&lost>0&&!a::snapshot(worker).available,"queue pressure failed closed");worker.join();
    check(worker.statistics().terminal==server_shadow::WorkerReason::InputLost,"lost-input fence cleared");
}
struct Published final:a::Worker::Processor{
    a::Worker::Processed process(const a::Input&,uint64_t host,std::stop_token)override{
        a::Worker::Processed out;out.computed=true;out.last_evidence_us=host;
        out.value.available=true;out.value.oldest_fast_us=host;out.value.oldest_range_us=host-149000;return out;
    }
};
void separateExpiry(){
    std::atomic<uint64_t> now{4000000};server_shadow::WorkerSettings settings;
    settings.clock={&now,[](void* p)noexcept{return static_cast<std::atomic<uint64_t>*>(p)->load();}};
    a::Worker worker(std::make_unique<Published>(),settings);worker.submit({},now.load());
    const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    bool ready=false;while(std::chrono::steady_clock::now()<until){if(a::snapshot(worker).available){ready=true;break;}std::this_thread::yield();}
    check(ready,"slow-age expiry setup unavailable");
    now.fetch_add(1001);const auto out=a::snapshot(worker);
    check(!out.available&&!out.value.available,"range aged out between publications but remained available");
    worker.join();
}
}
int main(){try{direct();async();pressure();separateExpiry();std::cout<<"practical_body_flow_worker checks="<<checks<<" control_authority=false\n";return 0;}
catch(const std::exception& e){std::cerr<<e.what()<<" after "<<checks<<" checks\n";return 1;}}
