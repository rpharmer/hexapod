#include "support/practical_joint_telemetry.hpp"
#include "robot_control.hpp"
#include "physics_sim_estimator.hpp"
#include <arpa/inet.h>
#include <chrono>
#include <iostream>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace j=practical_local::joint;
namespace {
uint64_t now(){return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());}
class MemoryOnlyBridge final:public IHardwareBridge {
    uint64_t sequence_{};
public:
    bool init()override{return true;}
    bool read(RobotState& s)override{
        s={};s.bus_ok=s.valid=s.has_valid_flag=s.has_body_twist_state=s.has_imu=s.has_power_state=true;
        s.sample_id=++sequence_;s.timestamp_us={now()};s.voltage=12;s.current=.1;
        s.body_twist_state.body_trans_m.z=.14;s.foot_contacts.fill(true);
        s.imu.valid=true;s.imu.timestamp_us=s.timestamp_us;s.imu.source=ImuSourceKind::PhysicsSimulation;
        s.imu.accel_mps2={0,0,9.80665};return true;
    }
    bool write(const JointTargets&)override{return true;} // No devices or motor commands exist here.
};
}
int main(int argc,char** argv){
    if(argc!=2||std::string_view(argv[1])!="--run-server-host-profile"){
        std::cerr<<"Explicit software-only profile flag required. No robot or Pi is used.\n";return 2;
    }
    struct Socket{int fd{-1};~Socket(){if(fd>=0)::close(fd);}} socket;
    socket.fd=::socket(AF_INET,SOCK_DGRAM,0);if(socket.fd<0)return 1;
    sockaddr_in address{};address.sin_family=AF_INET;address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    if(::bind(socket.fd,reinterpret_cast<sockaddr*>(&address),sizeof(address)))return 1;
    socklen_t length=sizeof(address);if(::getsockname(socket.fd,reinterpret_cast<sockaddr*>(&address),&length))return 1;
    j::WorkerModel model;
    const j::InputVector sd{.005,.005,.005,.008,.01,.01,.01,.01,.02,.02,.005,.005,.001,.001,.001,.001,.001,.001};
    for(size_t i=0;i<j::kInputs;++i)model.common_covariance[i][i]=sd[i]*sd[i];
    for(size_t i=0;i<8;++i)model.context_covariance[i][i]=1e-6;
    auto worker=std::make_shared<j::Worker>(std::make_unique<j::Processor>(model));
    auto source=std::make_shared<j::CachedTelemetrySource>(worker);
    control_config::ControlConfig config;
    config.telemetry.enabled=true;config.telemetry.practical_local_observer=source;
    config.telemetry.udp_host="127.0.0.1";config.telemetry.udp_port=ntohs(address.sin_port);
    RobotControl runtime(std::make_unique<MemoryOnlyBridge>(),std::make_unique<PhysicsSimEstimator>(),nullptr,config);
    if(!runtime.init())return 1;
    runtime.start();
    const uint64_t first_end=now()+20000;
    uint64_t source_sequence=0,last_seen=0,available=0,scored=0,stand=0,packets=0;
    bool pollution=false;std::vector<uint64_t> times,queue;
    for(uint64_t tick=0;tick<20000;++tick){
        const uint64_t scheduled=first_end+1000+tick*1000;
        std::this_thread::sleep_until(std::chrono::steady_clock::time_point(std::chrono::microseconds(scheduled)));
        const auto host=now();
        if(tick%100==0){
            MotionIntent intent;intent.requested_mode=RobotMode::STAND;intent.timestamp_us={host};intent.sample_id=tick+10;
            intent.twist.body_trans_m.z=.14;runtime.setMotionIntent(intent);
        }
        if(tick%20==0){
            j::Event event;event.sequence=++source_sequence;event.exposure_end_us=first_end+tick*1000;
            event.oldest_input_us=event.exposure_end_us-20000;event.context_count=16;
            for(auto& context:event.contexts)context.duration_us=1250;
            event.mean[j::Range]=.26;event.mean[j::SonarZ]=event.mean[j::CameraZ]=.1;
            event.mean[j::ScaleX]=event.mean[j::ScaleY]=1;event.mean[j::FlowX]=.08/.26;event.mean[j::FlowY]=.04/.26;
            if(worker->submit(event,host)!=server_shadow::Submission::Accepted)pollution=true;
        }
        const auto view=worker->trySnapshot();
        if(view.computed&&view.value.sequence>last_seen){
            last_seen=view.value.sequence;times.push_back(view.value.compute_us);queue.push_back(view.value.queue_delay_us);
        }
        if(tick>=100){
            ++scored;
            if(view.computed&&view.reason==server_shadow::WorkerReason::Ready&&view.value.available)++available;
            if(runtime.getStatus().active_mode==RobotMode::STAND)++stand;
            const auto active=runtime.estimatedSnapshot();
            if(std::abs(active.body_twist_state.body_trans_mps.x)>1e-9||std::abs(active.body_twist_state.body_trans_m.z-.14)>1e-6)pollution=true;
        }
        std::array<char,65536> data{};
        for(;;){
            const auto count=::recv(socket.fd,data.data(),data.size(),MSG_DONTWAIT);
            if(count<=0)break;
            const std::string_view packet(data.data(),static_cast<size_t>(count));
            if(packet.find("\"uncertainty_scope\":\"local_joint_exposure_ci\"")!=std::string_view::npos)++packets;
        }
    }
    runtime.stop();worker->join();
    const auto statistics=worker->statistics();
    std::sort(times.begin(),times.end());std::sort(queue.begin(),queue.end());
    const uint64_t p99=times.empty()?UINT64_MAX:times[size_t(std::ceil(.99*times.size()))-1];
    const uint64_t qp99=queue.empty()?UINT64_MAX:queue[size_t(std::ceil(.99*queue.size()))-1];
    const double availability=double(available)/double(scored),stand_fraction=double(stand)/double(scored);
    const bool passed=availability>=.95&&p99<=50000&&!pollution&&packets>0&&statistics.lost==0&&stand_fraction>=.95;
    std::cout<<"{\"role\":\"off_robot_server_host_software_profile\",\"source_samples\":"<<source_sequence
             <<",\"observed_results\":"<<times.size()<<",\"continuous_snapshots\":"<<scored<<",\"availability\":"<<availability
             <<",\"stand_fraction\":"<<stand_fraction<<",\"compute_p99_us\":"<<p99<<",\"queue_p99_us\":"<<qp99
             <<",\"joint_udp_packets\":"<<packets<<",\"input_lost\":"<<statistics.lost
             <<",\"active_estimate_polluted\":"<<(pollution?"true":"false")<<",\"profile_gates_passed\":"<<(passed?"true":"false")
             <<",\"software_admission_passed\":false,\"physical_work\":false,\"control_authority\":false}\n";
    return passed?0:1;
}
