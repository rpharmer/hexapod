#include "support/practical_block_telemetry.hpp"
#include "support/practical_block_calibration_fixture.hpp"
#include "support/practical_tail_development_fixture.hpp"
#include "robot_control.hpp"
#include "physics_sim_estimator.hpp"
#include "visualiser/robot/practical_local_observation.hpp"
#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <iostream>

namespace t=practical_local::tail;
namespace a=practical_local::body_flow::async;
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
class Timed final:public a::Worker::Processor {
    a::Processor processor_;
public:
    std::vector<uint64_t> combined;
    explicit Timed(a::Model model):processor_(model){combined.reserve(1024);}
    a::Worker::Processed process(const a::Input& input,uint64_t host,std::stop_token stop)override{
        auto result=processor_.process(input,host,stop);combined.push_back(now()-host);return result;
    }
};
uint64_t p99(std::vector<uint64_t> v){if(v.empty())return UINT64_MAX;std::sort(v.begin(),v.end());return v[size_t(std::ceil(.99*v.size()))-1];}
}
int main(int argc,char** argv){
    if(argc!=2||(std::string_view(argv[1])!="--software-profile"&&std::string_view(argv[1])!="--contended-software-profile")){
        std::cerr<<"Explicit software-only source profile required. No hardware, Pi or actuator endpoint.\n";return 2;}
    try{
        struct Socket{int fd{-1};~Socket(){if(fd>=0)::close(fd);}} socket;
        socket.fd=::socket(AF_INET,SOCK_DGRAM,0);sockaddr_in addr{};addr.sin_family=AF_INET;addr.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
        if(socket.fd<0||::bind(socket.fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr)))throw std::runtime_error("loopback bind failed");
        socklen_t len=sizeof(addr);if(::getsockname(socket.fd,reinterpret_cast<sockaddr*>(&addr),&len))throw std::runtime_error("loopback address missing");
        ::fcntl(socket.fd,F_SETFL,O_NONBLOCK);
        const auto map=t::mapExposure(t::development::fixture());const t::Density reference(map.law);const auto law=t::standardizedLaw(reference);
        if(!law)throw std::runtime_error("reference law missing");auto shape=std::make_shared<const t::Density>(*law);
        auto session=t::block::makeSession(1,2026102211ULL);auto timed=std::make_unique<Timed>(session.model);auto* metrics=timed.get();
        auto worker=std::make_shared<a::Worker>(std::move(timed));
        const auto first=now()+20000,delta=first-1000000;
        auto source=std::make_shared<t::BlockTelemetrySource>(worker,shape,t::block::prepared(*shape),t::block::context(),
            telemetry::BoundedPracticalSourceSettings{true,telemetry::PracticalSourceProvenance::DeclaredSyntheticContract,first,{}});
        control_config::ControlConfig config;config.telemetry.enabled=true;config.telemetry.udp_host="127.0.0.1";
        config.telemetry.udp_port=ntohs(addr.sin_port);config.telemetry.publish_period=std::chrono::milliseconds(10);config.telemetry.practical_local_observer=source;
        RobotControl runtime(std::make_unique<MemoryBridge>(),std::make_unique<PhysicsSimEstimator>(),nullptr,config);
        if(!runtime.init())throw std::runtime_error("memory runtime failed");runtime.start();
        const bool contended=std::string_view(argv[1])=="--contended-software-profile";
        std::atomic<uint64_t> units{};std::vector<std::jthread> load;
        if(contended)for(unsigned k=0;k<2;++k)load.emplace_back([&,k](std::stop_token stop){double phase=.1+k;
            while(!stop.stop_requested()){double sum=0;for(unsigned n=0;n<1000;++n){phase+=.0001;sum+=std::sin(phase);}
                units.fetch_add(uint64_t(std::abs(sum)*1000)+1,std::memory_order_relaxed);}});
        size_t cursor=0;uint64_t queries=0,available=0,packets=0,valid_packets=0,submitted=0;bool pollution=false;
        std::vector<uint64_t> reads;
        for(uint64_t tick=0;tick<=6020;++tick){
            std::this_thread::sleep_until(std::chrono::steady_clock::time_point(std::chrono::microseconds(first+tick*1000)));
            const auto host=now();
            while(cursor<session.deliveries.size()&&session.deliveries[cursor].host+delta<=host){
                const auto original=session.deliveries[cursor].host+delta;auto input=session.deliveries[cursor++].input;
                if(input.kind==a::Kind::HeightEvidence)input.height.acquired_us+=delta;
                else {input.flow.exposure_end_us+=delta;for(size_t q=0;q<input.flow.count;++q)input.flow.segments[q].oldest_input_us+=delta;}
                ++submitted;if(worker->submit(input,original)!=server_shadow::Submission::Accepted)pollution=true;
            }
            if(tick%100==0){MotionIntent intent;intent.requested_mode=RobotMode::STAND;intent.timestamp_us={host};intent.sample_id=tick+1;
                intent.twist.body_trans_m.z=.14;runtime.setMotionIntent(intent);}
            const auto begin=now();const auto observed=source->trySnapshotObservation();reads.push_back(now()-begin);
            if(tick>=400&&tick<=6000){++queries;if(observed&&observed->available)++available;
                const auto active=runtime.estimatedSnapshot();
                if(std::abs(active.body_twist_state.body_trans_m.z-.14)>1e-6||std::abs(active.body_twist_state.body_trans_mps.x)>1e-9)pollution=true;
            }
            std::array<char,65536> buffer{};
            for(;;){const auto n=::recv(socket.fd,buffer.data(),buffer.size(),0);if(n<=0)break;
                visualiser::robot::PracticalLocalObservationView parsed;
                if(visualiser::robot::ParsePracticalLocalObservation(std::string_view(buffer.data(),size_t(n)),parsed)){
                    ++packets;if(parsed.available&&parsed.block_regions)++valid_packets;
                }
            }
        }
        runtime.stop();source->stop();worker->join();for(auto& thread:load)thread.request_stop();load.clear();
        const auto stats=worker->statistics();const auto cost=p99(metrics->combined),read_cost=p99(reads);
        const double availability=queries?double(available)/queries:0;
        const bool pass=availability>=.95&&valid_packets>=100&&cost<=50000&&read_cost<=50000&&!pollution&&
            submitted==session.deliveries.size()&&stats.processed==submitted&&!stats.lost&&!stats.exceptions&&!stats.stale_completions&&
            stats.terminal==server_shadow::WorkerReason::NoEstimate&&!source->trySnapshotObservation();
        std::cout<<"{\"role\":\"bounded_block_source_actual_server_profile\",\"source_events\":"<<submitted<<",\"processed\":"<<stats.processed
            <<",\"background_load_threads\":"<<(contended?2:0)<<",\"load_work_units\":"<<units.load()<<",\"queries\":"<<queries
            <<",\"availability\":"<<availability<<",\"packets\":"<<packets<<",\"valid_block_packets\":"<<valid_packets
            <<",\"combined_p99_us\":"<<cost<<",\"cached_source_p99_us\":"<<read_cost<<",\"lost\":"<<stats.lost
            <<",\"stale_completions\":"<<stats.stale_completions<<",\"worker_terminal\":"<<unsigned(stats.terminal)
            <<",\"active_estimate_polluted\":"<<(pollution?"true":"false")<<",\"profile_gates_passed\":"<<(pass?"true":"false")
            <<",\"native_qualified\":false,\"software_admission_passed\":false,\"control_authority\":false}\n";
        return pass?0:1;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
