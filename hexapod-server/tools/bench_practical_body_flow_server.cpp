#include "support/practical_body_flow_worker.hpp"
#include "support/practical_joint_motion_fixture.hpp"
#include "robot_control.hpp"
#include "physics_sim_estimator.hpp"
#include <chrono>
#include <iostream>
#include <random>
#include <thread>
#include <vector>

namespace a=practical_local::body_flow::async;
namespace m=practical_local::multirate;
namespace s=practical_local::joint::synthetic;
namespace j=practical_local::joint;
namespace {
uint64_t now(){return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());}
class MemoryBridge final:public IHardwareBridge{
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
uint64_t percentile(std::vector<uint64_t>& values){std::sort(values.begin(),values.end());return values.empty()?UINT64_MAX:values[size_t(std::ceil(.99*values.size()))-1];}
double p95(std::vector<double>& values){std::sort(values.begin(),values.end());return values.empty()?INFINITY:values[size_t(std::ceil(.95*values.size()))-1];}
}
int main(int argc,char** argv){
    if(argc!=2||std::string_view(argv[1])!="--run-server-host-profile"){
        std::cerr<<"Explicit 10-second software-only profile flag required; no robot/Pi used.\n";return 2;
    }
    s::Parameters trajectory;trajectory.segments_straight=trajectory.segments_other=4;
    const auto calibration=s::packet(0,0,trajectory);
    a::Model model;model.camera_x=calibration.camera_x;model.camera_y=calibration.camera_y;
    server_shadow::WorkerSettings settings;a::Worker worker(std::make_unique<a::Processor>(model,settings.clock),settings);
    control_config::ControlConfig config;config.telemetry.enabled=false;
    RobotControl runtime(std::make_unique<MemoryBridge>(),std::make_unique<PhysicsSimEstimator>(),nullptr,config);
    if(!runtime.init())return 1;runtime.start();
    const uint64_t first=now()+10000;
    uint64_t source=0,last=0,available=0,total=0,stand=0,old_range=0;
    bool pollution=false;double square_h=0,square_v=0;std::vector<double> height_errors,velocity_errors;
    std::vector<uint64_t> compute,queue,deadline,read_cost;
    std::mt19937_64 rng(0x424f4459464c4f57);std::normal_distribution<double> normal;
    const auto submit=[&](const a::Input& input,uint64_t host){++source;if(worker.submit(input,host)!=server_shadow::Submission::Accepted)pollution=true;};
    for(uint64_t tick=0;tick<10000;++tick){
        const uint64_t scheduled=first+tick*1000;
        std::this_thread::sleep_until(std::chrono::steady_clock::time_point(std::chrono::microseconds(scheduled)));
        const auto host=now();
        if(tick%100==0){MotionIntent intent;intent.requested_mode=RobotMode::STAND;intent.timestamp_us={host};intent.sample_id=tick+10;
            intent.twist.body_trans_m.z=.14;runtime.setMotionIntent(intent);}
        if(tick%10==2){const double t=double(tick-2)*.001;constexpr double w=7.5398223686155035;
            a::Input input;input.height={m::Kind::Acceleration,(tick-2)/10+1,1,scheduled-2000,-.008*w*w*std::sin(w*t)+.02+.1*normal(rng)};submit(input,host);}
        if(tick%100==10){const double t=double(tick-10)*.001;
            a::Input input;input.height={m::Kind::Range,(tick-10)/100+1,1,scheduled-10000,s::truth(t,0,trajectory).h+.007071067811865476*normal(rng)};submit(input,host);}
        if(tick>=25&&tick%20==5){
            const uint64_t index=(tick-5)/20-1;const auto raw=s::packet(index,0,trajectory);
            const uint64_t end=scheduled-5000;const auto truth=s::truth(double(tick-15)*.001,0,trajectory);
            a::Input input;input.kind=a::Kind::FlowExposure;auto& f=input.flow;f.count=4;f.sequence=index+1;f.epoch=1;f.exposure_end_us=end;
            f.image={raw.mean[j::FlowX]+.02*normal(rng),raw.mean[j::FlowY]+.02*normal(rng)};
            for(size_t k=0;k<4;++k){const uint64_t time=end-20000+k*5000+2500;auto& c=f.segments[k];
                const auto q=s::truth(double(time-first)*1e-6,0,trajectory);
                c.mean={q.r,q.p,q.yaw-truth.yaw,q.gyro[0],q.gyro[1],q.gyro[2]};
                for(size_t i=0;i<6;++i)c.mean[i]+=(i<2?.002:i==2?.003:.004)*normal(rng);
                c.duration_us=5000;c.oldest_input_us=time-2000;}
            submit(input,host);
        }
        const auto begin=now();const auto view=a::snapshot(worker);const auto end=now();read_cost.push_back(end-begin);
        if(view.result_sequence>last){last=view.result_sequence;compute.push_back(view.value.compute_us);queue.push_back(view.value.queue_us);deadline.push_back(view.value.queue_us+view.value.compute_us);}
        if(tick>=400){
            ++total;if(view.available){++available;
                if(end>=view.value.oldest_range_us&&end-view.value.oldest_range_us>50000)++old_range;
                // Score the published reference time, not a fictitious current
                // velocity. The cache never transports observations in time.
                const auto truth=s::truth(double(view.value.time_us-first)*1e-6,0,trajectory);
                const double cy=std::cos(truth.yaw),sy=std::sin(truth.yaw);
                const double he=std::abs(view.value.mean[0]-truth.h);
                const double ve=std::hypot(view.value.mean[1]-cy*truth.velocity[0]-sy*truth.velocity[1],view.value.mean[2]+sy*truth.velocity[0]-cy*truth.velocity[1]);
                square_h+=he*he;square_v+=ve*ve;height_errors.push_back(he);velocity_errors.push_back(ve);
                if(view.value.control_authority||view.value.uncertainty_qualified)pollution=true;
            }
            if(runtime.getStatus().active_mode==RobotMode::STAND)++stand;
            const auto active=runtime.estimatedSnapshot();
            if(std::abs(active.body_twist_state.body_trans_m.z-.14)>1e-6||std::abs(active.body_twist_state.body_trans_mps.x)>1e-9)pollution=true;
        }
    }
    runtime.stop();worker.join();const auto stats=worker.statistics();
    const auto cp=percentile(compute),qp=percentile(queue),dp=percentile(deadline),rp=percentile(read_cost);
    const double hr=available?std::sqrt(square_h/available):INFINITY,vr=available?std::sqrt(square_v/available):INFINITY;
    const double hp=p95(height_errors),vp=p95(velocity_errors);
    const bool pass=double(available)/total>=.95&&hr<=.01&&hp<=.02&&vr<=.03&&vp<=.06&&dp<=50000&&
        !pollution&&!stats.lost&&stats.processed==source&&double(stand)/total>=.95&&old_range>0;
    std::cout<<"{\"role\":\"body_heading_flow_server_host_profile\",\"source_events\":"<<source<<",\"processed\":"<<stats.processed
        <<",\"observed_publications\":"<<compute.size()<<",\"continuous_observation_availability\":"<<double(available)/total
        <<",\"height_rmse_m\":"<<hr<<",\"height_p95_m\":"<<hp<<",\"planar_velocity_rmse_mps\":"<<vr<<",\"planar_velocity_p95_mps\":"<<vp
        <<",\"compute_p99_us\":"<<cp<<",\"queue_p99_us\":"<<qp<<",\"queue_plus_compute_p99_us\":"<<dp<<",\"cached_read_p99_us\":"<<rp
        <<",\"available_old_range_snapshots\":"<<old_range<<",\"peak_queued\":"<<stats.peak_queued<<",\"input_lost\":"<<stats.lost
        <<",\"active_estimate_polluted\":"<<(pollution?"true":"false")<<",\"profile_gates_passed\":"<<(pass?"true":"false")
        <<",\"current_velocity_prediction\":false,\"pinocchio_load\":false,\"physical_work\":false,\"software_admission_passed\":false,\"control_authority\":false}\n";
    return pass?0:1;
}
