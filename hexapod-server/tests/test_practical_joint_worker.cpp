#include "support/practical_joint_telemetry.hpp"
#include "telemetry_json.hpp"
#include <arpa/inet.h>
#include <atomic>
#include <chrono>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <sys/socket.h>
#include <unistd.h>

namespace j=practical_local::joint;
namespace {
unsigned checks{};
void check(bool ok,const char* why) {++checks;if(!ok)throw std::runtime_error(why);}
j::WorkerModel model() {
    j::WorkerModel m;
    const j::InputVector sd{.005,.005,.005,.008,.01,.01,.01,.01,.02,.02,.005,.005,.001,.001,.001,.001,.001,.001};
    for(size_t i=0;i<j::kInputs;++i)m.common_covariance[i][i]=sd[i]*sd[i];
    return m;
}
j::Event event(uint64_t sequence,uint64_t end) {
    j::Event e;
    e.sequence=sequence;e.exposure_end_us=end;e.oldest_input_us=end-10000;
    e.mean[j::Range]=.26;e.mean[j::SonarZ]=.1;e.mean[j::CameraZ]=.1;
    e.mean[j::ScaleX]=e.mean[j::ScaleY]=1;
    e.mean[j::FlowX]=.08/.26;e.mean[j::FlowY]=.04/.26;
    return e;
}
void processorChecks() {
    uint64_t clock_value=1000000;
    server_shadow::WorkerClock clock{&clock_value,[](void* p)noexcept{return *static_cast<uint64_t*>(p);}};
    j::Processor processor(model(),clock);
    j::Worker::Processed out;
    {
        j::Processor first(model(),clock);const auto input=event(1,clock_value-1000);
        const auto initial=first.process(input,clock_value,{});
        j::Bundle bundle;bundle.mean=input.mean;bundle.covariance=model().common_covariance;
        bundle.sequence=input.sequence;bundle.exposure_end_us=input.exposure_end_us;
        const auto projection=j::project(bundle);
        check(projection.valid,"cached covariance oracle setup invalid");
        // 5 ms exposure midpoint + 1 ms delivery + 39 ms remaining freshness.
        for(size_t i=0;i<3;++i)
            check(std::abs(initial.value.covariance[i][i]-(projection.covariance[i][i]+model().process_density[i]*.045))<1e-12,
                  "cached covariance omitted between-packet process uncertainty");
    }
    for(uint64_t i=1;i<=3;++i) {
        clock_value=1000000+i*20000;
        out=processor.process(event(i,clock_value-1000),clock_value,{});
        check(out.accepted&&out.computed,"worker processor rejected valid bundle");
        check(bool(out.value.available)==(i==3),"joint worker startup changed");
        check(out.last_evidence_us==clock_value-11000,"worker replaced source acquisition age");
    }
    check(!out.value.control_authority&&!out.value.uncertainty_qualified,"joint payload gained authority");
    auto future=event(4,clock_value+1);
    check(!processor.process(future,clock_value,{}).accepted,"future source time renewed");
    auto physical=event(4,clock_value);physical.simulated=0;
    check(!processor.process(physical,clock_value,{}).value.available,"physical event accepted as qualified simulation");
    for(uint64_t i=0;i<3;++i) {
        clock_value+=20000;out=processor.process(event(5+i,clock_value-1000),clock_value,{});
        check(bool(out.value.available)==(i==2),"worker fault recovery skipped samples");
    }
    auto stale=event(8,clock_value);stale.oldest_input_us=clock_value-60000;
    check(!processor.process(stale,clock_value,{}).value.available,"worker renewed stale supporting data");
    auto low=event(9,clock_value);low.quality=0;
    check(!processor.process(low,clock_value,{}).value.available,"bad source quality became available");
    auto long_exposure=event(10,clock_value);long_exposure.context_count=16;
    long_exposure.oldest_input_us=clock_value-40000;
    for(auto& context:long_exposure.contexts)context.duration_us=2500;
    const auto profile=processor.process(long_exposure,clock_value,{});
    check(!profile.value.available&&std::string(profile.value.reason)=="source_profile_not_qualified","long exposure silently admitted as a continuously fresh 50Hz source");
    auto late_delivery=event(11,clock_value-10000);
    const auto delivery=processor.process(late_delivery,clock_value,{});
    check(!delivery.value.available&&std::string(delivery.value.reason)=="delivery_budget_exceeded","out-of-profile delivery remained available");
    std::stop_source stop;stop.request_stop();
    check(!processor.process(event(10,clock_value),clock_value,stop.get_token()).computed,"cancelled processor published");

    j::Processor cadence(model(),clock);
    for(uint64_t i=1;i<=3;++i){clock_value=3000000+i*20000;out=cadence.process(event(i,clock_value-1000),clock_value,{});}
    check(out.value.available,"cadence setup unavailable");
    clock_value+=30000;out=cadence.process(event(4,clock_value-1000),clock_value,{});
    check(!out.value.available&&out.value.cadence_resets==1,"out-of-profile cadence did not reset recovery");
    for(uint64_t i=0;i<2;++i){
        clock_value+=20000;out=cadence.process(event(5+i,clock_value-1000),clock_value,{});
        check(bool(out.value.available)==(i==1),"cadence-gap recovery skipped or added samples");
    }

    uint64_t advancing=2000000;
    server_shadow::WorkerClock late_clock{&advancing,[](void* p)noexcept{
        auto* t=static_cast<uint64_t*>(p);const auto value=*t;*t+=60000;return value;
    }};
    j::Processor late(model(),late_clock);
    for(uint64_t i=1;i<=3;++i) {
        const uint64_t host=advancing;
        out=late.process(event(i,host-1000),host,{});
    }
    check(!out.value.available&&out.value.compute_us==60000&&std::string(out.value.reason)=="worker_deadline_miss","deadline-missed computation stayed available");

    struct BudgetClock{uint64_t host{5000000};unsigned calls{};bool late{};} budget_clock;
    server_shadow::WorkerClock combined_clock{&budget_clock,[](void* p)noexcept{
        auto& c=*static_cast<BudgetClock*>(p);
        return c.host+(c.late?(c.calls++%2?6000:4000):0);
    }};
    j::Processor combined(model(),combined_clock);
    for(uint64_t i=1;i<=3;++i){
        budget_clock.host+=20000;
        out=combined.process(event(i,budget_clock.host-1000),budget_clock.host,{});
    }
    check(out.value.available,"combined worker budget setup unavailable");
    budget_clock.host+=20000;budget_clock.late=true;
    out=combined.process(event(4,budget_clock.host-1000),budget_clock.host,{});
    check(!out.value.available&&out.value.compute_us==2000&&out.value.queue_delay_us==4000&&
          std::string(out.value.reason)=="worker_budget_exceeded","queue plus compute bypassed shared worker budget");
    budget_clock.late=false;
    for(uint64_t i=5;i<=7;++i){
        budget_clock.host+=20000;
        out=combined.process(event(i,budget_clock.host-1000),budget_clock.host,{});
        check(bool(out.value.available)==(i==7),"late computation committed recovery before three fresh bundles");
    }
}

void workerRun() {
    server_shadow::WorkerSettings settings;
    j::Worker worker(std::make_unique<j::Processor>(model(),settings.clock),settings);
    std::vector<uint64_t> compute,queue,age;
    j::Worker::View observed;
    for(uint64_t i=1;i<=100;++i) {
        const auto host=settings.clock.now();
        check(worker.submit(event(i,host-1000),host)==server_shadow::Submission::Accepted,"paced worker submission rejected");
        const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(2);
        do {
            observed=worker.trySnapshot();
            if(observed.computed&&observed.value.sequence==i)break;
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }while(std::chrono::steady_clock::now()<until);
        check(observed.computed&&observed.value.sequence==i&&observed.reason==server_shadow::WorkerReason::Ready,"worker failed to publish matching fresh bundle");
        check(!observed.control_qualified&&!observed.confidence_qualified&&!observed.value.control_authority&&!observed.value.uncertainty_qualified,"asynchronous worker granted authority");
        if(i>=3)check(observed.value.available,"paced joint output unavailable");
        compute.push_back(observed.value.compute_us);queue.push_back(observed.value.queue_delay_us);age.push_back(observed.age_us);
    }
    worker.join();
    std::sort(compute.begin(),compute.end());std::sort(queue.begin(),queue.end());std::sort(age.begin(),age.end());
    std::cout<<"{\"role\":\"developer_host_joint_worker_screen_not_pi_qualification\",\"samples\":100,\"compute_p99_us\":"<<compute[98]
             <<",\"queue_p99_us\":"<<queue[98]<<",\"evidence_age_p99_us\":"<<age[98]<<",\"control_authority\":false}\n";
}

struct Blocked final:j::Worker::Processor {
    std::atomic<bool>& entered;
    explicit Blocked(std::atomic<bool>& e):entered(e){}
    j::Worker::Processed process(const j::Event&,uint64_t,std::stop_token stop)override {
        entered.store(true);
        while(!stop.stop_requested())std::this_thread::yield();
        return {};
    }
};
void pressure() {
    std::atomic<bool> entered{false};
    server_shadow::WorkerSettings settings;
    j::Worker worker(std::make_unique<Blocked>(entered),settings);
    auto host=settings.clock.now();
    check(worker.submit(event(1,host-1000),host)==server_shadow::Submission::Accepted,"pressure setup rejected");
    const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while(!entered.load()&&std::chrono::steady_clock::now()<until)std::this_thread::yield();
    check(entered.load(),"pressure processor did not start");
    unsigned retained=0,lost=0;
    for(uint64_t i=2;i<=20;++i) {
        host=settings.clock.now();
        const auto result=worker.submit(event(i,host-1000),host);
        if(result==server_shadow::Submission::RetainedUnderPressure)++retained;
        if(result==server_shadow::Submission::InputLost)++lost;
    }
    const auto view=worker.trySnapshot();
    check(retained==1&&lost>=1&&view.reason==server_shadow::WorkerReason::InputLost&&!view.control_qualified,"queue loss did not fail closed");
    worker.join();
}
void publishing() {
    struct Socket {int fd{-1};~Socket(){if(fd>=0)::close(fd);}} socket;
    socket.fd=::socket(AF_INET,SOCK_DGRAM,0);check(socket.fd>=0,"UDP test socket failed");
    sockaddr_in address{};address.sin_family=AF_INET;address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);address.sin_port=0;
    check(::bind(socket.fd,reinterpret_cast<sockaddr*>(&address),sizeof(address))==0,"UDP test bind failed");
    socklen_t length=sizeof(address);check(::getsockname(socket.fd,reinterpret_cast<sockaddr*>(&address),&length)==0,"UDP test endpoint missing");
    timeval timeout{1,0};::setsockopt(socket.fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
    server_shadow::WorkerSettings settings;
    auto worker=std::make_shared<j::Worker>(std::make_unique<j::Processor>(model(),settings.clock),settings);
    auto source=std::make_shared<j::CachedTelemetrySource>(worker);
    for(uint64_t i=1;i<=3;++i) {
        const auto host=settings.clock.now();
        check(worker->submit(event(i,host-1000),host)==server_shadow::Submission::Accepted,"telemetry worker submission rejected");
        const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(2);
        while(std::chrono::steady_clock::now()<until){
            const auto view=source->trySnapshotObservation();
            if(view&&view->sequence==i)break;
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
    }
    const auto observation=source->trySnapshotObservation();
    check(observation&&observation->available,"cached telemetry source unavailable");
    telemetry::TelemetryPublisherConfig config;
    config.enabled=true;config.udp_host="127.0.0.1";config.udp_port=ntohs(address.sin_port);config.practical_local_observer=source;
    auto publisher=telemetry::makeUdpTelemetryPublisher(config,nullptr);
    telemetry::ControlStepTelemetry control;
    const auto before=telemetry_json::serializeControlStepPacket(control);
    publisher->publishControlStep(control);
    std::array<char,65536> buffer{};
    const auto count=::recv(socket.fd,buffer.data(),buffer.size(),0);
    check(count>0,"injected telemetry packet not received");
    const std::string packet(buffer.data(),static_cast<size_t>(count));
    check(packet.find("\"uncertainty_scope\":\"local_joint_exposure_ci\"")!=std::string::npos&&
          packet.find("\"world_velocity_mps\":[")!=std::string::npos&&packet.find("\"joint_covariance\":[")!=std::string::npos,
          "actual UDP publisher omitted joint observation");
    check(packet.find("\"control_qualified\":true")==std::string::npos&&packet.find("\"uncertainty_qualified\":true")==std::string::npos,
          "telemetry injection granted authority");
    check(telemetry_json::serializeControlStepPacket(control)==before,"observer changed active control packet/state");
    check(before.find("practical_local_observation")==std::string::npos,"observer not default-off");
    worker->join();
}
} // namespace
int main() {
    try {processorChecks();workerRun();pressure();publishing();
        std::cout<<"{\"test_contracts_passed\":true,\"software_admission_passed\":false,\"checks\":"<<checks<<"}\n";return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
