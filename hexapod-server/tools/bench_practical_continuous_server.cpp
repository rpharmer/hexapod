#include "support/practical_continuous_fixture.hpp"
#include "observation/practical_v1/continuous_source.hpp"
#include "robot_control.hpp"
#include "physics_sim_estimator.hpp"
#include "visualiser/robot/practical_local_observation.hpp"
#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <iostream>

namespace a=practical_observation_v1::body_flow::async;
namespace {
uint64_t now(){return server_shadow::WorkerClock{}.now();}
class MemoryBridge final:public IHardwareBridge {
    uint64_t sequence_{};
public:
    bool init()override{return true;}
    bool read(RobotState& s)override{
        s={};s.bus_ok=s.valid=s.has_valid_flag=s.has_body_twist_state=s.has_imu=s.has_power_state=true;
        s.sample_id=++sequence_;s.timestamp_us={now()};s.voltage=12;s.current=.1;s.foot_contacts.fill(true);
        s.body_twist_state.body_trans_m.z=.14;s.imu.valid=true;s.imu.timestamp_us=s.timestamp_us;
        s.imu.source=ImuSourceKind::PhysicsSimulation;s.imu.accel_mps2={0,0,9.80665};return true;
    }
    bool write(const JointTargets&)override{return true;}
};
uint64_t p99(std::vector<uint64_t> v){if(v.empty())return UINT64_MAX;std::sort(v.begin(),v.end());return v[size_t(std::ceil(.99*v.size()))-1];}
}
int main(int argc,char** argv){
    if(argc!=2||(std::string_view(argv[1])!="--software-profile"&&std::string_view(argv[1])!="--contended-software-profile")){
        std::cerr<<"Explicit twelve-second software-only continuous profile required.\n";return 2;}
    try{
        struct Socket{int fd{-1};~Socket(){if(fd>=0)::close(fd);}} socket;
        socket.fd=::socket(AF_INET,SOCK_DGRAM,0);sockaddr_in addr{};addr.sin_family=AF_INET;addr.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
        if(socket.fd<0||::bind(socket.fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr)))throw std::runtime_error("loopback bind failed");
        socklen_t length=sizeof(addr);if(::getsockname(socket.fd,reinterpret_cast<sockaddr*>(&addr),&length))throw std::runtime_error("loopback address missing");
        ::fcntl(socket.fd,F_SETFL,O_NONBLOCK);
        namespace c=practical_continuous;namespace p=practical_observation_v1;
        c::s::Parameters parameters;parameters.segments_straight=parameters.segments_other=4;
        const auto first=c::s::packet(0,0,parameters);a::Model model;model.camera_x=first.camera_x;model.camera_y=first.camera_y;
        auto source=p::makeUnqualifiedContinuousObservationSession({true,telemetry::PracticalSourceProvenance::DeclaredSyntheticContract,{}},model);
        control_config::ControlConfig config;config.telemetry.enabled=true;config.telemetry.udp_host="127.0.0.1";
        config.telemetry.udp_port=ntohs(addr.sin_port);config.telemetry.publish_period=std::chrono::milliseconds(10);config.telemetry.practical_local_observer=source;
        RobotControl runtime(std::make_unique<MemoryBridge>(),std::make_unique<PhysicsSimEstimator>(),nullptr,config);
        if(!runtime.init())throw std::runtime_error("memory runtime failed");runtime.start();
        const bool contended=std::string_view(argv[1])=="--contended-software-profile";
        std::atomic<uint64_t> units{};std::vector<std::jthread> load;
        if(contended)for(unsigned k=0;k<2;++k)load.emplace_back([&,k](std::stop_token stop){double phase=.1+k;
            while(!stop.stop_requested()){double sum=0;for(unsigned n=0;n<1000;++n){phase+=.0001;sum+=std::sin(phase);}
                units.fetch_add(uint64_t(std::abs(sum)*1000)+1,std::memory_order_relaxed);}});
        const auto delta=now()+20000-1001000;uint64_t submitted=0,queries=0,available=0,late_queries=0,late_available=0,valid_packets=0,last_intent=0;
        bool pollution=false;std::vector<uint64_t> reads;
        const auto result=c::run(0,12,false,0,[&](const a::Input& original,uint64_t planned,const a::Payload&){
            const uint64_t scheduled=planned+delta;std::this_thread::sleep_until(std::chrono::steady_clock::time_point(std::chrono::microseconds(scheduled)));
            auto input=original;
            if(input.kind==a::Kind::HeightEvidence)input.height.acquired_us+=delta;
            else {input.flow.exposure_end_us+=delta;for(size_t q=0;q<input.flow.count;++q)input.flow.segments[q].oldest_input_us+=delta;}
            ++submitted;if(source->submit(input,scheduled)!=server_shadow::Submission::Accepted)pollution=true;
            const auto host=now();if(host-last_intent>=100000){MotionIntent intent;intent.requested_mode=RobotMode::STAND;
                intent.timestamp_us={host};intent.sample_id=submitted;intent.twist.body_trans_m.z=.14;runtime.setMotionIntent(intent);last_intent=host;}
            const auto begin=now();const auto observed=source->trySnapshotObservation();reads.push_back(now()-begin);
            if(planned>=1401000){++queries;if(observed&&observed->available)++available;
                if(planned>7001000){++late_queries;if(observed&&observed->available)++late_available;}
                const auto active=runtime.estimatedSnapshot();
                if(std::abs(active.body_twist_state.body_trans_m.z-.14)>1e-6||std::abs(active.body_twist_state.body_trans_mps.x)>1e-9)pollution=true;
                if(observed&&observed->block_regions)pollution=true;
            }
            std::array<char,65536> buffer{};for(;;){const auto n=::recv(socket.fd,buffer.data(),buffer.size(),0);if(n<=0)break;
                visualiser::robot::PracticalLocalObservationView parsed;
                if(visualiser::robot::ParsePracticalLocalObservation(std::string_view(buffer.data(),size_t(n)),parsed)&&parsed.available){
                    ++valid_packets;if(parsed.block_regions)pollution=true;}
            }
        });
        const auto until=now()+500000;while(source->statistics().processed<submitted&&now()<until)std::this_thread::yield();
        runtime.stop();source->stop();source->join();for(auto& thread:load)thread.request_stop();load.clear();
        const auto stats=source->statistics();const auto diagnostics=source->diagnostics();const auto read_cost=p99(reads);
        const double availability=queries?double(available)/queries:0,late=late_queries?double(late_available)/late_queries:0;
        const bool pass=submitted==result.events&&stats.processed==submitted&&diagnostics.events==submitted&&!diagnostics.deadline_misses&&
            diagnostics.max_combined_us<=50000&&read_cost<=50000&&availability>=.95&&late>=.95&&valid_packets>=100&&
            !stats.lost&&!stats.exceptions&&!stats.stale_completions&&stats.terminal==server_shadow::WorkerReason::NoEstimate&&
            !pollution&&!source->trySnapshotObservation();
        std::cout<<"{\"role\":\"continuous_owned_source_actual_server_profile\",\"duration_s\":12,\"source_events\":"<<submitted
            <<",\"processed\":"<<stats.processed<<",\"timed_events\":"<<diagnostics.events<<",\"queries\":"<<queries
            <<",\"availability\":"<<availability<<",\"after_six_second_availability\":"<<late<<",\"valid_packets\":"<<valid_packets
            <<",\"background_load_threads\":"<<(contended?2:0)<<",\"load_work_units\":"<<units.load()
            <<",\"max_queue_us\":"<<diagnostics.max_queue_us<<",\"max_compute_us\":"<<diagnostics.max_compute_us
            <<",\"max_combined_us\":"<<diagnostics.max_combined_us<<",\"deadline_misses\":"<<diagnostics.deadline_misses
            <<",\"cached_read_p99_us\":"<<read_cost<<",\"lost\":"<<stats.lost<<",\"stale_completions\":"<<stats.stale_completions
            <<",\"worker_terminal\":"<<unsigned(stats.terminal)<<",\"active_estimate_polluted\":"<<(pollution?"true":"false")
            <<",\"profile_gates_passed\":"<<(pass?"true":"false")<<",\"calibrated_regions\":false,\"native_qualified\":false,\"control_authority\":false}\n";
        return pass?0:1;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
