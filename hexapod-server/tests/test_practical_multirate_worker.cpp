#include "support/practical_multirate_worker.hpp"
#include <atomic>
#include <chrono>
#include <iostream>
#include <stdexcept>

namespace m=practical_local::multirate;
namespace {
unsigned checks{};
void check(bool ok,const char* reason){++checks;if(!ok)throw std::runtime_error(reason);}
void direct(){
    struct Time{uint64_t host{1000000};bool late{};unsigned calls{};} time;
    server_shadow::WorkerClock clock{&time,[](void* p)noexcept{auto& t=*static_cast<Time*>(p);return t.host+(t.late?(t.calls++%2?51000:0):0);}};
    m::Processor processor({},clock);m::Worker::Processed result;uint64_t range=0;
    for(uint64_t k=0;k<=30;++k){time.host=1000000+k*10000;
        result=processor.process({{m::Kind::Acceleration,k+1,1,time.host,0}},time.host,{});
        if(k%10==0)result=processor.process({{m::Kind::Range,++range,1,time.host,.17}},time.host,{});
    }
    check(result.value.available,"worker nominal startup unavailable");
    time.host+=10000;time.late=true;
    result=processor.process({{m::Kind::Acceleration,32,1,time.host,0}},time.host,{});
    check(!result.value.available&&result.value.compute_us==51000,"late result remained available");
    time.late=false;
    for(uint64_t k=32;k<=60;++k){
        time.host=1000000+k*10000;
        result=processor.process({{m::Kind::Acceleration,k+1,1,time.host,0}},time.host,{});
        if(k%10==0){result=processor.process({{m::Kind::Range,++range,1,time.host,.17}},time.host,{});
            check(result.value.available==(k==60),"deadline recovery reused a late result or skipped range corrections");}
    }
    check(!result.value.control_authority&&!result.value.uncertainty_qualified,"worker gained authority");
    auto physical=m::Input{{m::Kind::Range,99,1,time.host,.17},false,true};
    check(!processor.process(physical,time.host,{}).accepted,"physical source silently enabled");
    physical.synthetic=true;physical.exact_timing=false;
    check(!processor.process(physical,time.host,{}).accepted,"receipt-only input accepted as acquisition");
    std::stop_source stop;stop.request_stop();
    check(!processor.process({},time.host,stop.get_token()).computed,"cancelled worker produced result");
}
void async(){
    std::atomic<uint64_t> now{2000000};server_shadow::WorkerClock clock{&now,[](void* p)noexcept{return static_cast<std::atomic<uint64_t>*>(p)->load();}};
    server_shadow::WorkerSettings settings;settings.clock=clock;
    m::Worker worker(std::make_unique<m::Processor>(m::Settings{},clock),settings);
    uint64_t expected=0,range=0;
    const auto submit=[&](m::Input input){
        const uint64_t host=now.load();check(worker.submit(input,host)==server_shadow::Submission::Accepted,"paced input rejected");++expected;
        const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(2);
        bool matched=false;
        while(std::chrono::steady_clock::now()<until){const auto view=worker.trySnapshot();if(view.computed&&view.result_sequence==expected){matched=true;break;}std::this_thread::yield();}
        check(matched,"worker failed to publish matching result");
    };
    for(uint64_t k=0;k<=80;++k){
        now.store(2000000+k*10000);
        submit({{m::Kind::Acceleration,k+1,1,now.load(),0}});
        if(k%10==0)submit({{m::Kind::Range,++range,1,now.load(),.17}});
        if(k>=30){
            now.fetch_add(9000);const auto view=m::snapshot(worker,clock);
            check(view.available&&view.value.available,"cached multi-rate prediction unavailable");
            check(view.value.state.time_us==now.load()&&view.imu_age_us==9000,"cached prediction used an old prediction timestamp");
            check(std::abs(view.value.state.mean[0]-.17)<1e-12,"cached stationary prediction moved");
            check(!view.value.control_authority&&!view.value.uncertainty_qualified,"cached source gained authority");
        }
    }
    now.store(2900000);check(!m::snapshot(worker,clock).available,"stale acceleration renewed by cached prediction");
    worker.join();check(!m::snapshot(worker,clock).available,"stopped worker remained available");
    const auto stats=worker.statistics();check(!stats.lost&&stats.peak_queued<=16,"paced replay lost data or exceeded storage");
}
struct Blocked final:m::Worker::Processor {
    std::atomic<bool>& entered;
    explicit Blocked(std::atomic<bool>& value):entered(value){}
    m::Worker::Processed process(const m::Input&,uint64_t,std::stop_token stop)override{
        entered.store(true);while(!stop.stop_requested())std::this_thread::yield();return {};
    }
};
void pressure(){
    std::atomic<bool> entered{false};m::Worker worker(std::make_unique<Blocked>(entered));
    server_shadow::WorkerClock clock;const auto first=clock.now();
    check(worker.submit({{m::Kind::Acceleration,1,1,first,0}},first)==server_shadow::Submission::Accepted,"pressure setup failed");
    const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while(!entered.load()&&std::chrono::steady_clock::now()<until)std::this_thread::yield();
    check(entered.load(),"pressure processor did not start");unsigned retained=0,lost=0;
    for(uint64_t k=2;k<=20;++k){const auto host=clock.now();const auto result=worker.submit({{m::Kind::Acceleration,k,1,host,0}},host);
        if(result==server_shadow::Submission::RetainedUnderPressure)++retained;if(result==server_shadow::Submission::InputLost)++lost;}
    check(retained==1&&lost>0&&!m::snapshot(worker).available,"pressure/lost input did not withhold observation");
    worker.join();check(worker.statistics().terminal==server_shadow::WorkerReason::InputLost,"pressure terminal changed silently");
}
}
int main(){try{direct();async();pressure();std::cout<<"{\"role\":\"multirate_observation_worker_controls\",\"checks\":"<<checks
    <<",\"software_admission_passed\":false,\"control_authority\":false}\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
