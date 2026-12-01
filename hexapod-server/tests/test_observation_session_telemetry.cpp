#include "telemetry_json.hpp"
#include "robot_control.hpp"
#include "utils/observation_session.hpp"
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <iostream>

namespace {
using namespace server_shadow;
void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct Event {uint64_t id{},source{};};struct Payload {uint64_t id{};};
class Processor final:public ReplayableObservationProcessor<Event,Payload> {
public:
    std::unique_ptr<ReplayableObservationProcessor<Event,Payload>> cloneCheckpoint()const override{return std::make_unique<Processor>(*this);}
    ObservationWorker<Event,Payload>::Processed process(const Event& e,uint64_t,std::stop_token)override{return {true,true,e.source,{e.id}};}
};
struct Socket {int fd{::socket(AF_INET,SOCK_DGRAM,0)};~Socket(){if(fd>=0)::close(fd);}};
class NoHardware final:public IHardwareBridge {
public:
    bool isReadOnlyAsyncStateSource()const override{return true;}
    bool init()override{return true;}
    bool read(RobotState&)override{return false;} // Deliberately no robot evidence.
    bool write(const JointTargets&)override{return true;} // Never physical I/O.
};
}
int main(){try{
    Socket listener;check(listener.fd>=0,"loopback listener");sockaddr_in addr{};addr.sin_family=AF_INET;addr.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    check(::bind(listener.fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))==0,"bind ephemeral loopback port");
    socklen_t length=sizeof(addr);check(::getsockname(listener.fd,reinterpret_cast<sockaddr*>(&addr),&length)==0,"read loopback port");
    timeval timeout{1,0};check(::setsockopt(listener.fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout))==0,"bounded receiver timeout");
    SessionSettings settings;settings.enabled=true;settings.source=SessionSource::Synthetic;settings.manifest_id=1001;
    auto session=std::make_shared<ObservationSession<Event,Payload>>(settings,std::make_unique<Processor>());
    telemetry::TelemetryPublisherConfig config;config.enabled=true;config.udp_port=ntohs(addr.sin_port);config.relative_navigation_shadow=session;
    auto publisher=telemetry::makeUdpTelemetryPublisher(config,{});telemetry::ControlStepTelemetry control;
    const auto baseline=telemetry_json::serializeControlStepPacket(control);
    auto receive=[&]{publisher->publishControlStep(control);std::array<char,65536> bytes{};const auto n=::recv(listener.fd,bytes.data(),bytes.size(),0);
        check(n>0,"receive actual server publisher datagram");return std::string(bytes.data(),size_t(n));};
    auto packet=receive();check(packet.find("\"relative_navigation_shadow\":{")!=std::string::npos&&
        packet.find("\"state\":\"awaiting_evidence\"")!=std::string::npos,"injected session health reaches actual server telemetry");
    const auto now=settings.worker.clock.now();check(session->submit({1,now},now)==Submission::Accepted,"synthetic observation admitted");
    const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while(!session->trySnapshot().computed){check(std::chrono::steady_clock::now()<until,"wait ready");std::this_thread::yield();}
    packet=receive();check(packet.find("\"state\":\"running\"")!=std::string::npos,"running worker health published");
    session->noteInputLost();packet=receive();check(packet.find("\"fault\":\"input_history_lost\"")!=std::string::npos&&
        packet.find("\"history_complete\":false")!=std::string::npos,"source loss reaches telemetry immediately");
    check(session->recover()==RecoveryResult::Rejected,"diagnostic publisher cannot clear loss");session->stop();packet=receive();
    check(packet.find("\"state\":\"stopped\"")!=std::string::npos&&packet.find("\"control_qualified\":false")!=std::string::npos,"stop and no authority on server wire");
    check(telemetry_json::serializeControlStepPacket(control)==baseline,"server publication never mutates control/estimate input");
    check(publisher->counters().packets_sent==4,"all lifecycle health datagrams sent");
    control_config::ControlConfig runtime_config;check(!runtime_config.telemetry.relative_navigation_shadow,"runtime shadow absent by default");
    runtime_config.telemetry.enabled=true;runtime_config.telemetry.udp_port=ntohs(addr.sin_port);
    runtime_config.telemetry.relative_navigation_shadow=session;runtime_config.telemetry.publish_period=std::chrono::milliseconds(5);
    RobotControl robot(std::make_unique<NoHardware>(),std::make_unique<SimpleEstimator>(),{},runtime_config);
    check(robot.init(),"test-double runtime init");robot.start();bool forwarded=false;
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while(!forwarded&&std::chrono::steady_clock::now()<deadline){std::array<char,65536> bytes{};const auto n=::recv(listener.fd,bytes.data(),bytes.size(),0);
        if(n>0){const std::string text(bytes.data(),size_t(n));forwarded=text.find("\"relative_navigation_shadow\":{")!=std::string::npos&&text.find("\"state\":\"stopped\"")!=std::string::npos;}}
    robot.stop();check(forwarded,"RobotControl forwards explicitly injected shadow source to real runtime telemetry");
    check(!robot.estimatedSnapshot().valid,"shadow health cannot create a valid estimate when hardware evidence is absent");
    check(session->snapshotHealth().state==SessionState::Stopped,"runtime startup cannot auto-restart a stopped shadow");
    std::cout<<"{\"case\":\"observation_session_server_telemetry\",\"direct_datagrams\":4,\"runtime_config_forwarding\":true,\"qualified\":false}\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
