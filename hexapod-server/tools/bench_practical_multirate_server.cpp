#include "support/practical_multirate_worker.hpp"
#include "robot_control.hpp"
#include "physics_sim_estimator.hpp"
#include <chrono>
#include <iostream>
#include <random>
#include <thread>
#include <vector>

namespace m=practical_local::multirate;
namespace {
uint64_t now(){return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());}
double height(double t){return .17+.008*std::sin(7.5398223686155035*t);}
double acceleration(double t){return -.008*7.5398223686155035*7.5398223686155035*std::sin(7.5398223686155035*t);}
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
    bool write(const JointTargets&)override{return true;} // No physical handles.
};
uint64_t p99(std::vector<uint64_t>& values){std::sort(values.begin(),values.end());return values.empty()?UINT64_MAX:values[size_t(std::ceil(.99*values.size()))-1];}
}
int main(int argc,char** argv){
    if(argc!=2||std::string_view(argv[1])!="--run-server-host-profile"){
        std::cerr<<"Explicit 10-second software-only profile flag required; no robot/Pi used.\n";return 2;
    }
    server_shadow::WorkerSettings settings;
    m::Worker worker(std::make_unique<m::Processor>(m::Settings{},settings.clock),settings);
    control_config::ControlConfig config;config.telemetry.enabled=false;
    RobotControl runtime(std::make_unique<MemoryBridge>(),std::make_unique<PhysicsSimEstimator>(),nullptr,config);
    if(!runtime.init())return 1;runtime.start();
    const uint64_t first=now()+10000;
    uint64_t acc_sequence=0,range_sequence=0,source=0,last=0,available=0,total=0,stand=0,old_range=0;
    bool pollution=false;double squared=0;std::vector<double> errors;
    std::vector<uint64_t> compute,queue,read_cost;std::mt19937_64 rng(0x4d525448);std::normal_distribution<double> normal;
    for(uint64_t tick=0;tick<10000;++tick){
        const uint64_t scheduled=first+tick*1000;
        std::this_thread::sleep_until(std::chrono::steady_clock::time_point(std::chrono::microseconds(scheduled)));
        const auto host=now();
        if(tick%100==0){MotionIntent intent;intent.requested_mode=RobotMode::STAND;intent.timestamp_us={host};intent.sample_id=tick+10;
            intent.twist.body_trans_m.z=.14;runtime.setMotionIntent(intent);}
        if(tick%10==0){m::Input input{{m::Kind::Acceleration,++acc_sequence,1,scheduled,acceleration(double(tick)*.001)+.02+.1*normal(rng)}};
            ++source;if(worker.submit(input,host)!=server_shadow::Submission::Accepted)pollution=true;}
        if(tick%100==10){const uint64_t acquired=scheduled-10000;
            m::Input input{{m::Kind::Range,++range_sequence,1,acquired,height(double(tick-10)*.001)+.005*normal(rng)}};
            ++source;if(worker.submit(input,host)!=server_shadow::Submission::Accepted)pollution=true;}
        const auto begin=now();const auto view=m::snapshot(worker,settings.clock);const auto end=now();
        read_cost.push_back(end-begin);
        if(view.result_sequence>last){last=view.result_sequence;compute.push_back(view.value.compute_us);queue.push_back(view.value.queue_us);}
        if(tick>=300){
            ++total;if(view.available)++available;if(view.available&&view.range_age_us>50000)++old_range;
            const double error=view.value.state.mean[0]-height(double(end-first)*1e-6);
            squared+=error*error;errors.push_back(std::abs(error));
            if(runtime.getStatus().active_mode==RobotMode::STAND)++stand;
            const auto active=runtime.estimatedSnapshot();
            if(std::abs(active.body_twist_state.body_trans_m.z-.14)>1e-6||std::abs(active.body_twist_state.body_trans_mps.x)>1e-9)pollution=true;
        }
    }
    runtime.stop();worker.join();const auto stats=worker.statistics();
    const auto cp99=p99(compute),qp99=p99(queue),rp99=p99(read_cost);std::sort(errors.begin(),errors.end());
    const double rmse=std::sqrt(squared/total),error95=errors[size_t(std::ceil(.95*errors.size()))-1];
    const bool pass=double(available)/total>=.95&&rmse<=.01&&error95<=.02&&cp99<=50000&&
        !pollution&&!stats.lost&&stats.processed==source&&double(stand)/total>=.95&&old_range>0;
    std::cout<<"{\"role\":\"multirate_server_host_profile\",\"source_events\":"<<source<<",\"processed\":"<<stats.processed
             <<",\"observed_completions\":"<<compute.size()<<",\"continuous_availability\":"<<double(available)/total
             <<",\"height_rmse_m\":"<<rmse<<",\"height_p95_m\":"<<error95<<",\"compute_p99_us\":"<<cp99
             <<",\"queue_p99_us\":"<<qp99<<",\"cached_prediction_p99_us\":"<<rp99
             <<",\"available_old_range_snapshots\":"<<old_range<<",\"peak_queued\":"<<stats.peak_queued
             <<",\"input_lost\":"<<stats.lost<<",\"active_estimate_polluted\":"<<(pollution?"true":"false")
             <<",\"profile_gates_passed\":"<<(pass?"true":"false")
             <<",\"pinocchio_load\":false,\"physical_work\":false,\"software_admission_passed\":false,\"control_authority\":false}\n";
    return pass?0:1;
}
