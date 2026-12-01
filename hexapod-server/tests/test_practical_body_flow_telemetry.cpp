#include "support/practical_body_flow_telemetry.hpp"
#include "telemetry_json.hpp"
#include "practical_observation_contract.hpp"
#include "visualiser/robot/practical_local_observation.hpp"
#include "visualiser/parsing/json_extract.hpp"
#include <arpa/inet.h>
#include <atomic>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <sys/socket.h>
#include <unistd.h>

namespace a=practical_local::body_flow::async;
namespace v=visualiser::robot;
namespace p=visualiser::parsing;
namespace c=hexapod::practical_observation;
namespace {
unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
telemetry::PracticalLocalObservation observation(uint64_t base=1000000){
    telemetry::PracticalLocalObservation out;out.local_heading_exposure=true;out.available=true;out.reason="local_heading_flow_observation";
    out.height_m=.17;out.variance_m2=.0001;out.body_heading_velocity_mps={.08,-.04};
    out.joint_covariance={.0001,.00001,0,.00001,.0002,0,0,0,.0002};
    out.epoch=1;out.sequence=7;out.exposure_us=20000;out.estimate_time_us=base+100000;
    out.oldest_fast_time_us=base+90000;out.age_us=30000;
    out.oldest_range_time_us=base+30000;out.range_age_us=90000;return out;
}
std::string wire(const telemetry::PracticalLocalObservation& input){telemetry::ControlStepTelemetry t;t.practical_local_observation=input;return telemetry_json::serializeControlStepPacket(t);}
void replace(std::string& text,std::string_view from,std::string_view to){const auto where=text.find(from);check(where!=std::string::npos,"mutation field missing");text.replace(where,from.size(),to);}
void contract(){
    v::PracticalLocalObservationView view;
    for(uint64_t k=0;k<200;++k){
        const auto input=observation(9007199254740993ULL+k*100000);const auto packet=wire(input);
        check(v::ParsePracticalLocalObservation(packet,view)&&view.available&&view.local_heading_exposure&&!view.joint_ci,"heading frame roundtrip rejected");
        check(view.estimate_time_us==input.estimate_time_us&&view.oldest_fast_time_us==input.oldest_fast_time_us&&view.oldest_range_time_us==input.oldest_range_time_us,"uint64 time truncated through floating point");
        check(view.body_heading_velocity_mps==input.body_heading_velocity_mps&&view.world_velocity_mps==std::array<double,2>{},"heading values relabelled world velocity");
        check(packet.find("\"world_velocity_mps\"")==std::string::npos&&packet.find("\"control_qualified\":true")==std::string::npos&&packet.find("\"uncertainty_qualified\":true")==std::string::npos,"wire authority/frame corruption");
    }
    const auto good=wire(observation());
    const auto reject=[&](const std::string& packet){check(v::ParsePracticalLocalObservation(packet,view)&&!view.available,"malformed/stale observation accepted");};
    for(const auto field:{"active","control_qualified","confidence_qualified","uncertainty_qualified"}){
        auto bad=good;replace(bad,std::string("\"")+field+"\":false",std::string("\"")+field+"\":true");reject(bad);
    }
    auto bad=good;replace(bad,"gravity_aligned_body_heading_at_exposure_midpoint","world_xy");reject(bad);
    bad=good;replace(bad,"\"body_heading_velocity_mps\"","\"world_velocity_mps\"");reject(bad);
    bad=good;replace(bad,"\"estimate_time_us\":1100000","\"estimate_time_us\":1100000,\"world_velocity_mps\":[0.08,-0.04]");reject(bad);
    for(const auto value:{"1100000.5","-1100000","18446744073709551616","1100000junk","01100000"}){
        bad=good;replace(bad,"\"estimate_time_us\":1100000",std::string("\"estimate_time_us\":")+value);reject(bad);
    }
    bad=good;replace(bad,"\"estimate_time_us\":1100000","\"estimate_time_us\":1100000,\"estimate_time_us\":1100000");reject(bad);
    bad=good;replace(bad,"\"range_age_us\":90000","\"range_age_us\":90001");reject(bad);
    bad=good;replace(bad,"\"body_heading_velocity_mps\":[0.08,-0.04]","\"body_heading_velocity_mps\":[0.08,-0.04,]");reject(bad);
    for(unsigned variant=0;variant<9;++variant){
        auto input=observation();
        if(variant==0)input.joint_ci=true;
        if(variant==1)input.oldest_fast_time_us=input.estimate_time_us;
        if(variant==2)input.sequence=0;
        if(variant==3)input.exposure_us=40001;
        if(variant==4)input.joint_covariance[0]=input.variance_m2=.001;
        if(variant==5)input.joint_covariance[4]=.004;
        if(variant==6)input.body_heading_velocity_mps[0]=.26;
        if(variant==7){input.age_us=50001;input.range_age_us+=20001;}
        if(variant==8){input.oldest_range_time_us=900000;input.range_age_us=220000;}
        const auto packet=wire(input);reject(packet);
        check(packet.find("\"available\":false")!=std::string::npos,"serializer did not withhold invalid/stale values");
    }
    // The exact original uncertainty limits are retained at both boundaries.
    auto boundary=observation();boundary.joint_covariance={.0004,0,0,0,.0036,0,0,0,.0036};boundary.variance_m2=.0004;
    check(v::ParsePracticalLocalObservation(wire(boundary),view)&&view.available,"exact uncertainty boundary rejected");
    boundary.joint_covariance[4]=.0036000001;reject(wire(boundary));
    check(!v::ParsePracticalLocalObservation("{}",view)&&!view.present&&!view.available&&!view.local_heading_exposure&&view.estimate_time_us==0,"absent observation retained stale frame");
    check(p::ExtractUint64Field("\"t\":18446744073709551615","t")==UINT64_MAX,"maximum uint64 rejected");
    check(!p::ExtractUint64Field("\"t\":1.0","t")&&!p::ExtractUint64Field("\"t\":+1","t"),"integer token validation relaxed");
    for(const auto malformed:{"[1.,2]","[1e,2]","[+1,2]","[01,2]","[nan,2]","[inf,2]","[1,2,]","[1 2]"})
        check(!p::ExtractDoubleArrayField(std::string("\"x\":")+malformed,"x"),"malformed array accepted as covariance/velocity");
    check(p::ExtractDoubleArrayField("\"x\":[1e-4,-2.5E+1]","x").has_value(),"valid double array rejected");
    c::HeadingTiming t{UINT64_MAX-10,UINT64_MAX-100,UINT64_MAX-100,200,200,1,1,20};
    check(!c::consistent(t),"timing arithmetic overflow accepted");
}
void publisher(){
    struct Socket{int fd{-1};~Socket(){if(fd>=0)::close(fd);}} socket;
    socket.fd=::socket(AF_INET,SOCK_DGRAM,0);check(socket.fd>=0,"loopback socket failed");
    sockaddr_in address{};address.sin_family=AF_INET;address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    check(::bind(socket.fd,reinterpret_cast<sockaddr*>(&address),sizeof(address))==0,"loopback bind failed");socklen_t length=sizeof(address);
    check(::getsockname(socket.fd,reinterpret_cast<sockaddr*>(&address),&length)==0,"loopback endpoint missing");
    timeval timeout{1,0};::setsockopt(socket.fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
    std::atomic<uint64_t> now{2000000};server_shadow::WorkerSettings settings;
    settings.clock={&now,[](void* x)noexcept{return static_cast<std::atomic<uint64_t>*>(x)->load();}};
    auto worker=std::make_shared<a::Worker>(std::make_unique<a::Processor>(a::Model{},settings.clock),settings);
    auto source=std::make_shared<a::CachedTelemetrySource>(worker);uint64_t expected=0;
    const auto submit=[&](const a::Input& input){
        check(worker->submit(input,now.load())==server_shadow::Submission::Accepted,"telemetry replay submit failed");++expected;
        const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(2);bool ready=false;
        while(std::chrono::steady_clock::now()<until){const auto out=worker->trySnapshot();if(out.computed&&out.result_sequence==expected){ready=true;break;}std::this_thread::yield();}
        check(ready,"telemetry replay completion missing");
    };
    for(uint64_t k=0;k<=40;++k){now.store(2000000+k*10000);a::Input input;
        input.height={practical_local::multirate::Kind::Acceleration,k+1,1,now.load(),0};submit(input);
        if(k%10==0){input.height={practical_local::multirate::Kind::Range,k/10+1,1,now.load(),.17};submit(input);}}
    now.store(2405000);a::Input flow;flow.kind=a::Kind::FlowExposure;flow.flow.sequence=1;flow.flow.epoch=1;flow.flow.exposure_end_us=2400000;
    flow.flow.image={.08/.25,.04/.25};
    for(size_t k=0;k<4;++k)flow.flow.segments[k].oldest_input_us=2380000+k*5000+1500;
    submit(flow);const auto observed=source->trySnapshotObservation();check(observed&&observed->available,"cached adapter unavailable");
    telemetry::TelemetryPublisherConfig config;config.enabled=true;config.udp_host="127.0.0.1";config.udp_port=ntohs(address.sin_port);config.practical_local_observer=source;
    auto pub=telemetry::makeUdpTelemetryPublisher(config,nullptr);telemetry::ControlStepTelemetry control;
    const auto before=telemetry_json::serializeControlStepPacket(control);
    const auto publish=[&](){pub->publishControlStep(control);std::array<char,65536> buffer{};const auto n=::recv(socket.fd,buffer.data(),buffer.size(),0);
        check(n>0,"actual publisher packet missing");return std::string(buffer.data(),size_t(n));};
    v::PracticalLocalObservationView parsed;
    check(v::ParsePracticalLocalObservation(publish(),parsed)&&parsed.available&&parsed.local_heading_exposure,"actual publisher/parser lost heading observation");
    const auto time=parsed.estimate_time_us;const auto fast=parsed.oldest_fast_time_us;
    now.store(2410000);a::Input imu;imu.height={practical_local::multirate::Kind::Acceleration,42,1,now.load(),0};submit(imu);
    check(v::ParsePracticalLocalObservation(publish(),parsed)&&parsed.available&&parsed.estimate_time_us==time&&parsed.oldest_fast_time_us==fast,"new IMU packet freshened flow on wire");
    now.store(2430001);v::ParsePracticalLocalObservation(publish(),parsed);check(!parsed.available,"expired flow remained available on wire");
    check(telemetry_json::serializeControlStepPacket(control)==before&&before.find("practical_local_observation")==std::string::npos,"observer mutated active/default telemetry");
    worker->join();check(!source->trySnapshotObservation(),"stopped worker adapter retained observation");
}
}
int main(){try{contract();publisher();std::cout<<"practical_body_flow_telemetry checks="<<checks<<" control_authority=false\n";return 0;}
catch(const std::exception& e){std::cerr<<e.what()<<" after "<<checks<<" checks\n";return 1;}}
