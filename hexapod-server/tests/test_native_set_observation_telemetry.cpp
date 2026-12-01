// Real server publisher/runtime and loopback UDP, with ONLY synthetic inputs
// and a no-evidence/no-I/O hardware double. Never accesses the physical robot.
#include "support/native_vertical_fixture.hpp"
#include "control/native_set_observation_preview.hpp"
#include "native_set_observation_parse.hpp"
#include "visualiser/robot/native_set_observation.hpp"
#include "robot_control.hpp"
#include "telemetry_json.hpp"
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <iostream>
#include <limits>
#include <thread>

namespace n=practical_native;namespace wire=hexapod::native_set_observation;
namespace {
unsigned checks{};
void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
template<class Predicate>void until(Predicate predicate){const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(3);
    while(!predicate()){if(std::chrono::steady_clock::now()>end)throw std::runtime_error("native telemetry wait timeout");std::this_thread::yield();}}
struct Socket {int fd{::socket(AF_INET,SOCK_DGRAM,0)};~Socket(){if(fd>=0)::close(fd);}};
class NoHardware final:public IHardwareBridge {
public:bool isReadOnlyAsyncStateSource()const override{return true;}bool init()override{return true;}
    bool read(RobotState&)override{return false;}bool write(const JointTargets&)override{return true;}
};
n::NativeEstimatorModel model(){using namespace native_test;return {descriptor(),bounds(),geometry(),inertial(),verticalSettings()};}
wire::Snapshot decode(std::string_view packet){
    visualiser::robot::NativeSetObservationView view;
    check(visualiser::robot::ParseNativeSetObservation(packet,view,9000000)&&view.present&&view.valid&&view.observation,
        "actual visualiser rejected original publisher datagram");
    return *view.observation;
}
}
int main(){try{
    Socket listener;check(listener.fd>=0,"create loopback listener");sockaddr_in address{};address.sin_family=AF_INET;address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    check(::bind(listener.fd,reinterpret_cast<sockaddr*>(&address),sizeof(address))==0,"bind ephemeral loopback port");
    socklen_t length=sizeof(address);check(::getsockname(listener.fd,reinterpret_cast<sockaddr*>(&address),&length)==0,"read loopback port");
    timeval timeout{1,0};check(::setsockopt(listener.fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout))==0,"set bounded receive timeout");
    const auto receive=[&]{std::array<char,65536> bytes{};const auto count=::recv(listener.fd,bytes.data(),bytes.size(),0);
        check(count>0&&count<=65507,"bounded server datagram not received");return std::string(bytes.data(),size_t(count));};
    telemetry::ControlStepTelemetry control;const auto baseline=telemetry_json::serializeControlStepPacket(control);
    telemetry::TelemetryPublisherConfig config;config.enabled=true;config.udp_port=ntohs(address.sin_port);
    check(!config.native_set_observer,"native observation source enabled by default");
    auto publisher=telemetry::makeUdpTelemetryPublisher(config,{});publisher->publishControlStep(control);
    check(receive()==baseline,"null source changed default control telemetry");
    std::atomic<uint64_t> now{1000000};const auto m=model();telemetry::NativeSetPreviewSettings settings;settings.enabled=true;settings.model=m;
    settings.provenance=wire::Provenance::DeclaredSyntheticModel;
    settings.worker.clock={&now,[](void* p)noexcept{return static_cast<std::atomic<uint64_t>*>(p)->load();}};
    auto source=std::make_shared<telemetry::NativeSetObservationPreview>(settings);check(source->hasWorker(),"declared synthetic preview unavailable");
    for(size_t r=0;r<4;++r)check(source->submit({native_test::sample(r,1,1000000),m.descriptor.source_epoch},now)==server_shadow::Submission::Accepted,"synthetic input rejected");
    until([&]{const auto out=source->snapshot();return out&&out->planar;});const auto expected=source->snapshot();
    config.native_set_observer=source;publisher=telemetry::makeUdpTelemetryPublisher(config,{});
    publisher->publishControlStep(control);auto out=decode(receive());
    check(out.height&&out.vertical&&out.planar,"separate observation outputs were lost on UDP");
    check(out.height->height_m.lower==expected->height->height_m.lower&&out.vertical->speed_mps.upper==expected->vertical->speed_mps.upper&&
        out.planar->mean_velocity_mps[0].lower==expected->planar->mean_velocity_mps[0].lower,"UDP changed interval endpoints");
    check(out.evaluated_us==expected->evaluated_us&&out.planar->earliest_start_us==expected->planar->earliest_start_us,"UDP relabelled source/analysis time");
    check(!out.native_qualified&&!out.uncertainty_qualified&&!out.control_authority,"wire granted native/control authority");
    check(telemetry_json::serializeControlStepPacket(control)==baseline,"publication mutated active control/estimate input");

    control_config::ControlConfig runtime_config;check(!runtime_config.telemetry.native_set_observer,"runtime source is not default-null");
    runtime_config.telemetry.enabled=true;runtime_config.telemetry.udp_port=ntohs(address.sin_port);runtime_config.telemetry.native_set_observer=source;
    runtime_config.telemetry.publish_period=std::chrono::milliseconds(5);
    RobotControl robot(std::make_unique<NoHardware>(),std::make_unique<SimpleEstimator>(),{},runtime_config);
    check(robot.init(),"no-hardware runtime init failed");robot.start();bool forwarded=false;
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while(!forwarded&&std::chrono::steady_clock::now()<deadline){const auto packet=receive();const auto root=nlohmann::json::parse(packet);
        if(root.contains("native_set_observation")){const auto value=decode(packet);forwarded=value.vertical.has_value();}}
    robot.stop();check(forwarded,"RobotControl did not forward explicit read-only injection");
    check(!robot.estimatedSnapshot().valid,"observation created a valid active estimate without hardware evidence");
    check(source->deliveryStatistics().completed==4,"runtime submitted hidden observer inputs");

    // Drain already sent runtime datagrams before checking subsequent states.
    std::array<char,65536> drain{};while(::recv(listener.fd,drain.data(),drain.size(),MSG_DONTWAIT)>0){}
    now=1030001;publisher->publishControlStep(control);out=decode(receive());
    check(out.height&&out.vertical&&!out.planar&&out.reasons[2]==wire::Reason::Stale,"flow expiry changed independent observation availability");
    now=1060000;publisher->publishControlStep(control);out=decode(receive());
    check(!out.height&&!out.vertical&&!out.planar&&out.reasons[0]==wire::Reason::Stale,"publisher freshened old cached data");
    source->requestStop();source->join();publisher->publishControlStep(control);out=decode(receive());
    check(!out.height&&out.reasons[0]==wire::Reason::Disabled,"stopped observer restarted on publication");

    settings.provenance=wire::Provenance::NativeUnqualified;
    auto unsupported=std::make_shared<telemetry::NativeSetObservationPreview>(settings);check(!unsupported->hasWorker(),"native profile created a worker");
    config.native_set_observer=unsupported;publisher=telemetry::makeUdpTelemetryPublisher(config,{});publisher->publishControlStep(control);out=decode(receive());
    check(!out.height&&!out.vertical&&!out.planar&&out.reasons[0]==wire::Reason::MissingModel,"native profile inherited synthetic qualification");
    auto invalid=control;invalid.native_set_observation=expected;invalid.native_set_observation->height->height_m.lower=std::numeric_limits<double>::quiet_NaN();
    check(telemetry_json::serializeControlStepPacket(invalid).find("\"native_set_observation\"")==std::string::npos,"malformed envelope escaped strict serializer");
    check(telemetry_json::serializeControlStepPacket(control)==baseline,"lifecycle changed original control telemetry");
    std::cout<<"native_set_telemetry checks="<<checks<<" real_udp=true runtime_forwarding=true hardware_io=false control_authority=false\n";return 0;
}catch(const std::exception& e){std::cerr<<"checks="<<checks<<" "<<e.what()<<'\n';return 1;}}
