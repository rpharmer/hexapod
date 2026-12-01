#include "support/practical_block_calibration_fixture.hpp"
#include "support/practical_tail_development_fixture.hpp"
#include "robot_control.hpp"
#include "physics_sim_estimator.hpp"
#include <chrono>
#include <iostream>
#include <thread>

namespace t=practical_local::tail;
namespace b=t::block;
namespace a=practical_local::body_flow::async;
namespace {
uint64_t now(){return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());}
class MemoryBridge final:public IHardwareBridge {
    uint64_t sequence_{};
public:
    bool init()override{return true;}
    bool read(RobotState& state)override{
        state={};state.bus_ok=state.valid=state.has_valid_flag=state.has_body_twist_state=state.has_imu=state.has_power_state=true;
        state.sample_id=++sequence_;state.timestamp_us={now()};state.voltage=12;state.current=.1;
        state.body_twist_state.body_trans_m.z=.14;state.foot_contacts.fill(true);
        state.imu.valid=true;state.imu.timestamp_us=state.timestamp_us;state.imu.source=ImuSourceKind::PhysicsSimulation;
        state.imu.accel_mps2={0,0,9.80665};return true;
    }
    bool write(const JointTargets&)override{return true;}
};
class TimedProcessor final:public a::Worker::Processor {
    a::Processor inner_;
public:
    std::array<uint64_t,1024> compute{},queue{},combined{};size_t count{};bool overflow{};
    explicit TimedProcessor(a::Model model):inner_(model){}
    a::Worker::Processed process(const a::Input& input,uint64_t host,std::stop_token stop)override{
        const auto start=now();auto result=inner_.process(input,host,stop);const auto end=now();
        if(count<compute.size()){compute[count]=end-start;queue[count]=start-host;combined[count]=end-host;++count;}else overflow=true;
        return result;
    }
};
template<class Range> uint64_t p99(const Range& data,size_t n){if(!n)return UINT64_MAX;std::vector<uint64_t> values(data.begin(),data.begin()+n);
    std::sort(values.begin(),values.end());return values[size_t(std::ceil(.99*n))-1];}
}
int main(int argc,char** argv){
    if(argc!=2||(std::string_view(argv[1])!="--run-server-host-profile"&&std::string_view(argv[1])!="--run-contended-profile")){
        std::cerr<<"Explicit six-second software-only server/worker profile required; no hardware or Pi.\n";return 2;}
    try{
        const auto mapped=t::mapExposure(t::development::fixture());const t::Density ref(mapped.law);const auto law=t::standardizedLaw(ref);
        if(!law)throw std::runtime_error("score identity unavailable");const t::Density shape(*law);const auto calibration=b::prepared(shape);
        auto source=b::makeSession(1,2026102201ULL);auto processor=std::make_unique<TimedProcessor>(source.model);auto* timings=processor.get();
        a::Worker worker(std::move(processor));control_config::ControlConfig config;config.telemetry.enabled=false;
        RobotControl runtime(std::make_unique<MemoryBridge>(),std::make_unique<PhysicsSimEstimator>(),nullptr,config);
        if(!runtime.init())throw std::runtime_error("in-memory runtime failed");runtime.start();
        const bool contended=std::string_view(argv[1])=="--run-contended-profile";std::atomic<uint64_t> work{};std::vector<std::jthread> load;
        if(contended)for(unsigned k=0;k<2;++k)load.emplace_back([&,k](std::stop_token stop){double phase=.1+k;
            while(!stop.stop_requested()){double sum=0;for(unsigned i=0;i<1000;++i){phase+=.0001;sum+=std::sin(phase);}
                work.fetch_add(uint64_t(std::abs(sum)*1000)+1,std::memory_order_relaxed);}});
        const uint64_t first=now()+10000,delta=first-1000000;size_t cursor=0;uint64_t submitted=0,queries=0,available=0,stand=0;
        bool pollution=false;std::vector<uint64_t> reads;std::array<double,6> extents{};
        for(uint64_t tick=0;tick<=6020;++tick){const auto scheduled=first+tick*1000;
            std::this_thread::sleep_until(std::chrono::steady_clock::time_point(std::chrono::microseconds(scheduled)));const auto host=now();
            while(cursor<source.deliveries.size()&&source.deliveries[cursor].host+delta<=host){auto input=source.deliveries[cursor++].input;
                if(input.kind==a::Kind::HeightEvidence)input.height.acquired_us+=delta;
                else {input.flow.exposure_end_us+=delta;for(size_t k=0;k<input.flow.count;++k)input.flow.segments[k].oldest_input_us+=delta;}
                ++submitted;if(worker.submit(input,now())!=server_shadow::Submission::Accepted)pollution=true;
            }
            if(tick%100==0){MotionIntent intent;intent.requested_mode=RobotMode::STAND;intent.timestamp_us={host};intent.sample_id=tick+1;
                intent.twist.body_trans_m.z=.14;runtime.setMotionIntent(intent);}
            const auto begin=now();const auto point=a::snapshot(worker);const auto view=t::describeRegions(point.value,calibration,shape,b::context(),now());reads.push_back(now()-begin);
            if(tick>=400){++queries;if(view.available){++available;for(size_t k=0;k<6;++k)extents[k]=std::max(extents[k],view.extent.half_width[k]);}
                if(runtime.getStatus().active_mode==RobotMode::STAND)++stand;
                const auto active=runtime.estimatedSnapshot();
                if(std::abs(active.body_twist_state.body_trans_m.z-.14)>1e-6||std::abs(active.body_twist_state.body_trans_mps.x)>1e-9||view.control_authority||view.uncertainty_qualified)pollution=true;
            }
        }
        runtime.stop();worker.join();for(auto& thread:load)thread.request_stop();load.clear();const auto statistics=worker.statistics();
        const auto cp=p99(timings->compute,timings->count),qp=p99(timings->queue,timings->count),dp=p99(timings->combined,timings->count),rp=p99(reads,reads.size());
        const double av=double(available)/queries;
        const bool pass=av>=.95&&double(stand)/queries>=.95&&dp<=50000&&rp<=50000&&!pollution&&!timings->overflow&&
            submitted==source.deliveries.size()&&statistics.processed==submitted&&!statistics.lost&&!statistics.exceptions&&!statistics.stale_completions;
        std::cout<<"{\"role\":\"block_region_actual_server_host_profile\",\"source_events\":"<<submitted<<",\"processed\":"<<statistics.processed
            <<",\"background_load_threads\":"<<(contended?2:0)<<",\"load_work_units\":"<<work.load()
            <<",\"timed_events\":"<<timings->count<<",\"region_availability\":"<<av<<",\"compute_p99_us\":"<<cp<<",\"queue_p99_us\":"<<qp
            <<",\"combined_p99_us\":"<<dp<<",\"cached_description_p99_us\":"<<rp<<",\"input_lost\":"<<statistics.lost
            <<",\"stale_completions\":"<<statistics.stale_completions<<",\"max_processing_us\":"<<statistics.max_processing_us
            <<",\"active_estimate_polluted\":"<<(pollution?"true":"false")<<",\"profile_gates_passed\":"<<(pass?"true":"false")
            <<",\"prepared_real_calibration_quantiles\":true,\"cached_read_scoring_or_fit\":false,\"physical_or_pinocchio_access\":false"
            <<",\"software_admission_passed\":false,\"uncertainty_qualified\":false,\"control_authority\":false}\n";
        return pass?0:1;
    }catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}
