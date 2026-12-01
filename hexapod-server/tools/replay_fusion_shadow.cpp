// Software-only synthetic replay runner. No hardware bridge construction or
// live/native sensor decoder. Links test model only when tests are enabled.
#include "support/relative_navigation_managed_fixture.hpp"
#include "utils/managed_observation_session.hpp"
#include "telemetry_json.hpp"
#include <nlohmann/json.hpp>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <charconv>
#include <cerrno>
#include <fstream>
#include <fcntl.h>
#include <iostream>
#include <set>

namespace {
namespace cl=test_local::relative_navigation::conditional_likelihood;using json=nlohmann::json;
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
template<class P>void await(P p){const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(20);
    while(!p()){if(std::chrono::steady_clock::now()>end)throw std::runtime_error("replay management timeout");std::this_thread::sleep_for(std::chrono::microseconds(100));}}
json fixtureJson(const cl::ManagedReplayFixture& f){
    json j={{"schema_version",1},{"source","synthetic_known_geometry_v1"},{"seed",f.seed},{"steps",f.steps},{"frames",json::array()}};
    for(unsigned i=1;i<=f.steps;++i){const auto k=f.knot(i);const auto r=f.record(i);j["frames"].push_back({{"sequence",i},{"start_us",r.packet.start_us},
        {"end_us",r.packet.end_us},{"arrival_us",r.packet.arrival_us},{"roll",k.roll},{"pitch",k.pitch},{"height_m",k.height_m},
        {"gyro",{k.body_gyro.x,k.body_gyro.y,k.body_gyro.z}},{"acceleration",{k.known_world_acceleration.x,k.known_world_acceleration.y,0}},
        {"raw_flow",r.packet.mean_rate},{"camera_noise",r.packet.camera_noise}});}return j;
}
uint64_t fingerprint(const std::string& s){uint64_t value=14695981039346656037ULL;for(unsigned char c:s){value^=c;value*=1099511628211ULL;}return value?value:1;}
uint64_t number(const std::string& s){uint64_t n{};const auto [end,error]=std::from_chars(s.data(),s.data()+s.size(),n);
    require(error==std::errc{}&&end==s.data()+s.size(),"invalid unsigned option");return n;}
bool sameTypes(const json& a,const json& b){
    if(a.type()!=b.type()||a.size()!=b.size())return false;
    if(a.is_object()){for(auto it=a.begin();it!=a.end();++it)if(!b.contains(it.key())||!sameTypes(it.value(),b.at(it.key())))return false;}
    else if(a.is_array())for(size_t i=0;i<a.size();++i)if(!sameTypes(a[i],b[i]))return false;
    return true;
}
struct Socket {int fd{::socket(AF_INET,SOCK_DGRAM,0)};~Socket(){if(fd>=0)::close(fd);}};
}
int main(int argc,char** argv){try{
    cl::ManagedReplayFixture fixture;std::string input,output;size_t interval=24,burst=4;std::set<std::string> seen;
    for(int i=1;i<argc;++i){std::string key=argv[i];require(i+1<argc&&seen.insert(key).second,"missing or duplicate option");const std::string value=argv[++i];
        if(key=="--fixture")input=value;else if(key=="--write-fixture")output=value;
        else if(key=="--steps"){const auto n=number(value);require(n>=1&&n<=256,"steps bound 1..256");fixture.steps=unsigned(n);}
        else if(key=="--seed")fixture.seed=number(value);
        else if(key=="--checkpoint-every")interval=number(value);else if(key=="--burst-frames")burst=number(value);
        else throw std::runtime_error("unsupported option; live/hardware endpoints prohibited");}
    require(interval>0&&interval<64&&burst>0&&burst<=4,"checkpoint/burst bounds");
    if(!input.empty()){
        require(!seen.contains("--steps")&&!seen.contains("--seed"),"fixture identity cannot be overridden");std::ifstream in(input,std::ios::binary|std::ios::ate);
        const auto length=in.tellg();require(bool(in)&&length>0&&length<=4*1024*1024,"fixture size/read bound");in.seekg(0);
        std::string bytes(size_t(length),'\0');in.read(bytes.data(),std::streamsize(bytes.size()));
        require(in.gcount()==std::streamsize(bytes.size())&&in.peek()==std::char_traits<char>::eof(),"fixture changed or failed during bounded read");
        std::vector<std::set<std::string>> keys;
        const auto data=json::parse(bytes,[&](int depth,json::parse_event_t event,json& value){
            require(depth<=8,"fixture nesting bound");
            if(event==json::parse_event_t::object_start)keys.emplace_back();
            if(event==json::parse_event_t::key)require(!keys.empty()&&keys.back().insert(value.get<std::string>()).second,"duplicate fixture key");
            if(event==json::parse_event_t::object_end)keys.pop_back();
            return true;});
        require(data.at("schema_version")==1&&data.at("source")=="synthetic_known_geometry_v1","unsupported fixture/source");
        require(data.at("seed").is_number_unsigned()&&data.at("steps").is_number_unsigned(),"fixture identity requires unsigned integers");
        fixture.seed=data.at("seed").get<uint64_t>();const auto n=data.at("steps").get<uint64_t>();require(n>=1&&n<=256,"fixture steps bound");fixture.steps=unsigned(n);
        const auto canonical=json::parse(fixtureJson(fixture).dump());
        require(data==canonical&&sameTypes(data,canonical),"fixture differs from declared synthetic generator contract");
    }
    const auto encoded=fixtureJson(fixture).dump();const auto id=fingerprint(encoded);
    if(!output.empty()){
        const auto bytes=fixtureJson(fixture).dump(2)+'\n';const int fd=::open(output.c_str(),O_WRONLY|O_CREAT|O_EXCL|O_CLOEXEC,0600);
        require(fd>=0,"refusing to overwrite fixture or unable to create it");
        size_t written=0;while(written<bytes.size()){const auto n=::write(fd,bytes.data()+written,bytes.size()-written);
            if(n<0&&errno==EINTR)continue;
            if(n<=0){::close(fd);throw std::runtime_error("fixture write failed");}written+=size_t(n);}
        require(::close(fd)==0,"fixture close failed");
    }
    std::atomic<uint64_t> clock{fixture.time(0)};server_shadow::ManagedSessionSettings config;
    config.session.enabled=true;config.session.source=server_shadow::SessionSource::Synthetic;config.session.manifest_id=id;config.checkpoint_interval=interval;
    config.session.worker.clock={&clock,[](void* p)noexcept{return static_cast<std::atomic<uint64_t>*>(p)->load();}};
    auto audit=std::make_shared<cl::ManagedReplayAudit>();using Manager=server_shadow::ManagedObservationSession<cl::ShadowEvent,cl::ShadowPayload,32,64>;
    auto manager=std::make_shared<Manager>(config,std::make_unique<cl::ManagedReplayProcessor>(fixture,audit));
    cl::ShadowProcessor<> reference(fixture.settings(),fixture.knot(0),fixture.prior(),cl::ShadowCaptureMode::OrderedPerRecord);
    for(unsigned i=1;i<=fixture.steps;++i){clock=fixture.time(i);
        for(const auto& e:{cl::shadowPlan(fixture.plan(i)),cl::shadowPrediction(fixture.knot(i)),cl::shadowObservation(fixture.record(i))}){
            require(manager->submit(e,fixture.time(i))==server_shadow::Submission::Accepted,"upstream replay input not retained");require(reference.process(e,fixture.time(i),{}).accepted,"reference event rejected");}
        if(i%burst==0||i==fixture.steps)await([&]{const auto h=manager->snapshotHealth();require(h.history_complete,"managed replay lost history");return h.ingress_forwarded==3*i;});
    }
    const auto before=manager->snapshotHealth().manager_checkpoints;require(manager->requestCheckpoint(),"final checkpoint request rejected");
    await([&]{return manager->snapshotHealth().manager_checkpoints>before;});const auto recovered=audit->snapshot();require(bool(recovered),"missing numerical checkpoint");
    require(cl::sameManagedState(recovered->audit(),reference.modelAudit().audit())&&cl::sameManagedState(recovered->canonicalAnchorAudit(),reference.modelAudit().canonicalAnchorAudit()),"managed replay differs from uninterrupted full model/anchor");
    Socket listener;require(listener.fd>=0,"loopback socket");sockaddr_in address{};address.sin_family=AF_INET;address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    require(::bind(listener.fd,reinterpret_cast<sockaddr*>(&address),sizeof(address))==0,"loopback bind");socklen_t size=sizeof(address);
    require(::getsockname(listener.fd,reinterpret_cast<sockaddr*>(&address),&size)==0,"loopback address");timeval timeout{1,0};
    require(::setsockopt(listener.fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout))==0,"loopback receive bound");
    telemetry::TelemetryPublisherConfig publisher_config;publisher_config.enabled=true;publisher_config.udp_port=ntohs(address.sin_port);publisher_config.relative_navigation_shadow=manager;
    auto publisher=telemetry::makeUdpTelemetryPublisher(publisher_config,{});telemetry::ControlStepTelemetry control;publisher->publishControlStep(control);
    std::array<char,65536> bytes{};const auto received=::recv(listener.fd,bytes.data(),bytes.size(),0);require(received>0,"server telemetry missing");
    const auto packet=json::parse(std::string(bytes.data(),size_t(received)));const auto& health=packet.at("relative_navigation_shadow");
    require(health.at("control_qualified")==false&&health.at("confidence_qualified")==false&&health.contains("manager"),"shadow authority/manager telemetry contract");
    const auto& management=health.at("manager");
    require(management.at("ingress_admitted")==3*fixture.steps&&management.at("ingress_forwarded")==3*fixture.steps&&
        management.at("ingress_lost")==0&&management.at("ingress_capacity")==32&&management.at("checkpoints").get<uint64_t>()>0,
        "normal server telemetry lost manager accounting");
    const auto h=manager->snapshotHealth();manager->requestStop();manager->join();
    std::cout<<json{{"case","managed_fusion_replay"},{"schema_version",1},{"fixture_fingerprint_fnv1a64",id},{"seed",fixture.seed},{"steps",fixture.steps},
        {"events_admitted",h.ingress_admitted},{"events_forwarded",h.ingress_forwarded},{"ingress_peak",h.ingress_peak},{"ingress_lost",h.ingress_lost},
        {"checkpoints",h.manager_checkpoints},{"max_checkpoint_us",h.max_checkpoint_us},{"stale_completions",h.stale_completions},{"model_and_anchor_exact",true},
        {"server_loopback_telemetry",true},{"no_hardware_initialization",true},{"deadline_qualified",false},{"qualified",false}}.dump()<<'\n';
}catch(const std::exception& e){std::cerr<<"replay rejected: "<<e.what()<<'\n';return 1;}}
