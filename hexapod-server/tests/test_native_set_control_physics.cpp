// C5: actual articulated physics + actual runtime/estimator/controller, first
// with a declared interval ORACLE seam. This is NOT the owned native observer
// nor sensor accuracy/latency qualification. No physical transport is opened.
#include "robot_runtime.hpp"
#include "simulation_runtime_clock.hpp"
#include "native_set_observation_source.hpp"
#include "physics_sim_bridge.hpp"
#include "physics_sim_estimator.hpp"
#include "physics_sim_test_utils.hpp"
#include "test_limits_manifest.hpp"
#include "leg_fk.hpp"
#include "geometry_config.hpp"
#include <nlohmann/json.hpp>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <openssl/evp.h>
#include <stdexcept>
#include <thread>
#include <csignal>
#include <sys/wait.h>
#include <unistd.h>

namespace o=hexapod::native_set_observation;
namespace {
using Json=nlohmann::json;
constexpr uint64_t kDtUs=5000;
constexpr double kHeight=.14,kDt=.005;
void require(bool value,const char* why){if(!value)throw std::runtime_error(why);}
std::string fileSha256(const char* path){
    std::ifstream in(path,std::ios::binary);require(bool(in),"missing pinned experiment input");
    const std::string bytes((std::istreambuf_iterator<char>(in)),{});
    std::array<unsigned char,32> digest{};unsigned length{};
    require(EVP_Digest(bytes.data(),bytes.size(),digest.data(),&length,EVP_sha256(),nullptr)==1&&length==32,"SHA256 failed");
    std::ostringstream hex;hex<<std::hex<<std::setfill('0');for(auto x:digest)hex<<std::setw(2)<<unsigned(x);return hex.str();
}
class SimulationClock final:public ISimulationRuntimeClock {
public:
    TimePointUs now()const noexcept override{return {time.load()};}
    void advance(){time.fetch_add(kDtUs);}
private:std::atomic<uint64_t> time{1000000};
};
Mat3 rotation(const RobotState& s){const auto a=s.body_twist_state.twist_pos_rad;return Mat3::rotZ(a.z)*Mat3::rotY(a.y)*Mat3::rotX(a.x);}
Vec3 worldVelocity(const RobotState& s){return rotation(s)*s.body_twist_state.body_trans_mps.raw();}
class Oracle final:public telemetry::INativeSetObservationSource {
public:
    Oracle(){
        context.profile_revision=1001;context.source_epoch=1;context.clock_domain[0]=101;
        context.frame=o::Frame::ReviewedLocalGravityAligned;context.provenance=o::Provenance::DeclaredSyntheticModel;
        const std::string hash=NATIVE_CONTROL_PHYSICS_CONTRACT_SHA256;
        for(size_t i=0;i<32;++i)for(auto& model:context.model_sha256)model[i]=uint8_t(std::stoul(hash.substr(i*2,2),nullptr,16));
        context.initial_prior_sha256=context.model_sha256[0];
        for(size_t r=0;r<4;++r)context.streams[r][0]=uint8_t(101+r);
    }
    void sample(const RobotState& truth){
        o::Snapshot out;out.context=context;out.evaluated_us=out.completed_us=out.sampled_us=truth.timestamp_us.value;
        const auto now=out.evaluated_us;const uint64_t seq=truth.sample_id;
        const auto evidence=[&](size_t role){o::timing::Evidence e;e.clock_domain=context.clock_domain;e.stream=context.streams[role];
            e.sequence=seq;e.earliest_end_us=e.latest_end_us=now;e.basis=o::timing::Basis::AcquisitionBoundsUnqualified;
            e.role=std::array<o::timing::Role,4>{o::timing::Role::Sonar,o::timing::Role::ImuRaw,o::timing::Role::ImuQuaternion,o::timing::Role::Flow}[role];
            if(role==3)e.integration_us=1;
            return e;};
        const auto velocity=worldVelocity(truth);const double height=truth.body_twist_state.body_trans_m.z;
        out.vertical=o::VerticalState{{height-.001,height+.001},{velocity.z-.002,velocity.z+.002},now,seq,now,now,now};
        o::PlanarExposure flow;
        // Exactly integrate the test's piecewise-linear velocity extension
        // over the final 1 us of the known 5 ms acquisition step.
        const auto mean=previous_?velocity-(velocity-*previous_)*(.5e-6/kDt):velocity;
        flow.mean_velocity_mps={o::Interval{mean.x-.002,mean.x+.002},o::Interval{mean.y-.002,mean.y+.002}};
        for(size_t r=0;r<4;++r)flow.support[r]=evidence(r);
        flow.earliest_start_us=now-1;flow.latest_end_us=now;flow.oldest_fast_us=now-1;flow.oldest_range_us=now;
        out.planar=flow;out.reasons={o::Reason::MissingInput,o::Reason::Ready,o::Reason::Ready};
        require(o::validAt(out,now),"invalid oracle seam");value=out;previous_=velocity;
    }
    std::optional<o::Snapshot> snapshot()noexcept override{return value;}
    o::Context context{};std::optional<o::Snapshot> value{};
private:std::optional<Vec3> previous_{};
};
class Child {
public:
    Child(const char* executable,int port){
        pid=::fork();require(pid>=0,"fork simulator failed");
        if(pid==0){physics_sim_test_utils::quietChildProcessStdIo();const auto p=std::to_string(port);
            ::execl(executable,executable,"--serve","--serve-port",p.c_str(),nullptr);_exit(127);}
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
    }
    ~Child(){if(pid>0){::kill(pid,SIGTERM);::waitpid(pid,nullptr,0);}}
    Child(const Child&)=delete;Child& operator=(const Child&)=delete;
private:pid_t pid{-1};
};
struct Case {std::string name;double vx{},vy{},yaw{};GaitType gait{GaitType::TRIPOD};};
class BiasEstimator final:public IEstimator {
public:
    explicit BiasEstimator(double bias):bias_(bias){}
    void configure(const control_config::FusionConfig& c)override{base_.configure(c);}
    void reset()override{base_.reset();}
    RobotState update(const RobotState& raw)override{auto est=base_.update(raw);est.body_twist_state.body_trans_m.z+=bias_;return est;}
private:double bias_;PhysicsSimEstimator base_;
};
Json run(const char* executable,const Case& scenario,bool aided,double seconds,double height_bias,const std::string& trace_prefix){
    const int port=28000+(::getpid()%3000);Child child(executable,port);
    auto clock=std::make_shared<SimulationClock>();auto source=std::make_shared<Oracle>();
    auto cfg=physics_sim_test_utils::loadHarnessSettings().control_cfg;
    cfg.simulation_clock=clock;cfg.telemetry.enabled=false;
    cfg.loop_timing.bus_loop_period=cfg.loop_timing.estimator_loop_period=cfg.loop_timing.control_loop_period=cfg.loop_timing.safety_loop_period=std::chrono::microseconds(kDtUs);
    if(aided){cfg.native_set_control.enabled=true;cfg.native_set_control_source=source;cfg.native_set_control.simulation.emplace();
        auto& p=*cfg.native_set_control.simulation;p.expected=source->context;p.point_velocity_frame=native_control::PointVelocityFrame::Body;
        p.world_from_local_yaw_rad=p.ground_world_z_m=0;p.horizontal_acceleration_bound_mps2=p.vertical_acceleration_bound_mps2=2000;
    }
    auto hardware=std::make_unique<PhysicsSimBridge>("127.0.0.1",port,int(kDtUs),physics_sim_test_utils::productionProximalSolverSettings(),nullptr);
    hardware->setSimulationAcquisitionClock(clock);auto* bridge=hardware.get();
    RobotRuntime runtime(std::move(hardware),std::make_unique<BiasEstimator>(height_bias),{},cfg);
    require(runtime.init(),"physics runtime init failed");
    const unsigned warmup=560,steps=unsigned(std::llround(seconds/kDt));
    Json result{{"case",scenario.name},{"variant",aided?"interval_oracle":"baseline"},{"stage","C5_oracle_not_native_observer"},
        {"policy_sha256",NATIVE_CONTROL_PHYSICS_CONTRACT_SHA256},{"dt_us",kDtUs},{"requested_seconds",seconds},{"frames",0},
        {"gates_sha256",NATIVE_CONTROL_PHYSICS_LIMITS_SHA256},
        {"bus_failures",0},{"held",0},{"unsupported",0},{"aided_frames",0},{"fault_frames",0},{"walk_frames",0}};
    result["injected_height_bias_m"]=height_bias;
    std::ofstream trace;
    if(!trace_prefix.empty()){
        const auto path=trace_prefix+"-"+scenario.name+(aided?"-interval":"-baseline")+".jsonl";
        require(!std::filesystem::exists(path),"trace already exists; choose a new explicit prefix");
        trace.open(path,std::ios::out|std::ios::trunc);require(trace.is_open(),"cannot create explicitly requested trace");result["trace_path"]=path;
        trace<<Json{{"schema_version",1},{"imu_sampling_revision",1},{"kind","C5_plant_truth_not_native_packets"},{"dt_us",kDtUs},
            {"physics_corrections_enabled",cfg.fusion.emit_physics_sim_corrections},
            {"point_velocity_frame","body"},{"policy_sha256",NATIVE_CONTROL_PHYSICS_CONTRACT_SHA256}}.dump()<<'\n';
    }
    double min_height=1e9,max_height=-1e9,min_foot=1e9,max_penetration=0,max_height_error=0,max_velocity_error=0;
    double path=0,speed_sum=0,peak_speed=0,yaw0=0,yaw_delta=0,last_yaw=0,peak_yaw_rate=0,max_tilt=0,max_distal=0;
    double peak_planar_acceleration=0,peak_planar_component_acceleration=0,peak_vertical_acceleration=0;std::optional<Vec3> previous_velocity;
    std::optional<Vec3> start,last;std::array<Vec3,kNumLegs> stand_feet{};double foot_drift_sq=0;uint64_t foot_count=0;
    std::vector<double> height_errors,planar_errors,iterations,physics_step_ms;
    std::optional<uint64_t> rollback_start;uint64_t rollback_end=0,nonconverged=0;
    LegFK fk;const auto geometry=geometry_config::activeHexapodGeometry();
    for(unsigned index=0;index<warmup+steps;++index){
        clock->advance();runtime.busStep();const auto raw=runtime.rawSnapshot();
        if(!raw.bus_ok){result["bus_failures"]=result["bus_failures"].get<unsigned>()+1;result["failure_stage"]="bus_read";break;}
        source->sample(raw);runtime.estimatorStep();
        const auto current_velocity=worldVelocity(raw);
        if(previous_velocity){const auto acceleration=(current_velocity-*previous_velocity)*(1/kDt);
            peak_planar_acceleration=std::max(peak_planar_acceleration,std::hypot(acceleration.x,acceleration.y));
            peak_planar_component_acceleration=std::max(peak_planar_component_acceleration,std::max(std::abs(acceleration.x),std::abs(acceleration.y)));
            peak_vertical_acceleration=std::max(peak_vertical_acceleration,std::abs(acceleration.z));}
        previous_velocity=current_velocity;
        // Both arms use the same three-frame initialization. No placeholder
        // estimate or premature safety call is used to bypass native warmup.
        if(index<3)continue;
        const bool measuring=index>=warmup;
        MotionIntent intent;intent.timestamp_us=clock->now();intent.sample_id=index+1;
        const bool walking=measuring&&scenario.name!="stand";
        intent.requested_mode=walking?RobotMode::WALK:RobotMode::STAND;intent.gait=scenario.gait;intent.twist.body_trans_m.z=kHeight;
        intent.cmd_vx_mps=LinearRateMps{walking?scenario.vx:0};intent.cmd_vy_mps=LinearRateMps{walking?scenario.vy:0};
        intent.speed_mps=LinearRateMps{std::hypot(intent.cmd_vx_mps.value,intent.cmd_vy_mps.value)};
        intent.heading_rad=AngleRad{std::atan2(intent.cmd_vy_mps.value,intent.cmd_vx_mps.value)};
        intent.cmd_yaw_radps=AngularRateRadPerSec{walking?scenario.yaw:0};intent.twist.twist_vel_radps.z=walking?scenario.yaw:0;
        runtime.setMotionIntentForTest(intent);runtime.safetyStep();runtime.controlStep();
        const auto est=runtime.estimatedSnapshot();const auto status=runtime.getStatus();
        if(trace.is_open()){
            const auto p=raw.body_twist_state.body_trans_m.raw(),v=worldVelocity(raw),a=raw.imu.accel_mps2,g=raw.imu.gyro_radps.raw(),r=raw.body_twist_state.twist_pos_rad.raw();
            trace<<Json{{"time_us",clock->now().value},{"sequence",raw.sample_id},{"position_world_m",{p.x,p.y,p.z}},
                {"velocity_world_mps",{v.x,v.y,v.z}},{"rpy_rad",{r.x,r.y,r.z}},{"gyro_body_radps",{g.x,g.y,g.z}},
                {"specific_force_body_mps2",{a.x,a.y,a.z}},{"imu_valid",raw.imu.valid},
                {"imu_acceleration_operator",std::string(imuAccelerationOperatorName(raw.imu.acceleration_operator))},
                {"imu_integration_interval_s",raw.imu.integration_interval_s},{"contacts",raw.foot_contacts},
                {"measurement_window",measuring},{"aided",est.native_set_control.applied},{"mode",int(status.active_mode)},{"fault",int(status.active_fault)}}.dump()<<'\n';
        }
        if(!est.valid||status.active_fault!=FaultCode::NONE){
            result["fault_frames"]=result["fault_frames"].get<unsigned>()+1;result["first_fault"]=int(status.active_fault);
            result["failure_step"]=index;result["aid_reason"]=est.native_set_control.reason;result["failure_stage"]="runtime_fault";break;
        }
        if(!measuring)continue;
        result["frames"]=result["frames"].get<unsigned>()+1;
        result["walk_frames"]=result["walk_frames"].get<unsigned>()+unsigned(status.active_mode==RobotMode::WALK);
        result["aided_frames"]=result["aided_frames"].get<unsigned>()+unsigned(est.native_set_control.applied);
        const auto p=raw.body_twist_state.body_trans_m.raw();const double yaw=raw.body_twist_state.twist_pos_rad.z;
        if(!start){start=p;last=p;yaw0=last_yaw=yaw;}
        const Vec3 delta=p-*last;path+=std::hypot(delta.x,delta.y);last=p;
        const double dyaw=std::remainder(yaw-last_yaw,2*std::acos(-1.));yaw_delta+=dyaw;
        peak_yaw_rate=std::max(peak_yaw_rate,std::abs(dyaw)/kDt);last_yaw=yaw;
        const auto velocity=worldVelocity(raw);const double speed=std::hypot(velocity.x,velocity.y);speed_sum+=speed;peak_speed=std::max(peak_speed,speed);
        min_height=std::min(min_height,p.z);max_height=std::max(max_height,p.z);
        max_tilt=std::max(max_tilt,std::hypot(raw.body_twist_state.twist_pos_rad.x,raw.body_twist_state.twist_pos_rad.y));
        max_height_error=std::max(max_height_error,std::abs(est.body_twist_state.body_trans_m.z-p.z));
        height_errors.push_back(std::abs(est.body_twist_state.body_trans_m.z-p.z));
        const auto ev=worldVelocity(est);max_velocity_error=std::max(max_velocity_error,vecNorm(ev-velocity));
        planar_errors.push_back(std::hypot(ev.x-velocity.x,ev.y-velocity.y));
        BodyPose pose;pose.position=raw.body_twist_state.body_trans_m;pose.roll=AngleRad{raw.body_twist_state.twist_pos_rad.x};
        pose.pitch=AngleRad{raw.body_twist_state.twist_pos_rad.y};pose.yaw=AngleRad{yaw};
        for(int leg=0;leg<kNumLegs;++leg){const auto foot=fk.footInWorldFrame(raw.leg_states[leg],pose,geometry.legGeometry[leg]).pos_body_m.raw();
            min_foot=std::min(min_foot,foot.z);if(result["frames"]==1)stand_feet[leg]=foot;
            if(scenario.name=="stand"){const auto drift=foot-stand_feet[leg];foot_drift_sq+=drift.x*drift.x+drift.y*drift.y+drift.z*drift.z;++foot_count;}}
        if(const auto telemetry=bridge->latestSolverTelemetry()){const auto& solver=*telemetry;max_penetration=std::max(max_penetration,double(solver.max_contact_penetration));
            max_distal=std::max(max_distal,double(solver.max_link_preintegration_angular_speed));
            if(!rollback_start)rollback_start=solver.rollback_count;
            rollback_end=solver.rollback_count;iterations.push_back(solver.iterations);physics_step_ms.push_back(solver.total_step_time_ms);
            nonconverged+=solver.failure_reason==physics_sim::SolverFailureReason::SolverNotConverged;
            result["held"]=solver.held_state_count;result["unsupported"]=solver.unsupported_island_count;}
    }
    const auto frames=result["frames"].get<unsigned>();const double net=start&&last?std::hypot(last->x-start->x,last->y-start->y):0;
    const auto rms=[](const std::vector<double>& values){double sum=0;for(double x:values)sum+=x*x;return values.empty()?0:std::sqrt(sum/values.size());};
    const auto percentile=[](std::vector<double> values,double p){if(values.empty())return 0.;std::sort(values.begin(),values.end());return values[std::min(values.size()-1,size_t(std::ceil(p*values.size())-1))];};
    const auto rollbacks=rollback_start?rollback_end-*rollback_start:0;
    const double commanded=std::hypot(scenario.vx,scenario.vy);const double ratio=frames&&commanded?speed_sum/frames/commanded:0;
    double projection=0,cosine=0;if(start&&last&&commanded){const auto d=*last-*start;const double fx=std::cos(yaw0)*scenario.vx-std::sin(yaw0)*scenario.vy;
        const double fy=std::sin(yaw0)*scenario.vx+std::cos(yaw0)*scenario.vy;projection=(d.x*fx+d.y*fy)/commanded;cosine=net>0?projection/net:0;}
    result.update({{"min_body_height_m",frames?min_height:0},{"max_body_height_m",frames?max_height:0},{"body_undershoot_m",frames?kHeight-min_height:0},
        {"height_point_rmse_m",rms(height_errors)},{"height_point_error_p95_m",percentile(height_errors,.95)},
        {"planar_velocity_point_rmse_mps",rms(planar_errors)},{"planar_velocity_point_error_p95_mps",percentile(planar_errors,.95)},
        {"solver_iterations_p99",percentile(iterations,.99)},{"solver_iterations_max",percentile(iterations,1)},
        {"physics_step_p99_ms_at_200hz",percentile(physics_step_ms,.99)},{"measured_window_rollbacks",rollbacks},{"nonconverged_samples",nonconverged},
        {"max_estimated_height_error_m",max_height_error},{"max_estimated_world_velocity_error_mps",max_velocity_error},{"path_m",path},{"net_m",net},
        {"projection_m",projection},{"direction_cosine",cosine},{"average_speed_ratio",ratio},{"peak_speed_mps",peak_speed},{"yaw_delta_rad",yaw_delta},
        {"peak_yaw_rate_radps",peak_yaw_rate},{"average_yaw_rate_ratio",scenario.yaw&&frames?std::abs(yaw_delta)/(frames*kDt*std::abs(scenario.yaw)):0},
        {"peak_planar_acceleration_mps2",peak_planar_acceleration},{"peak_vertical_acceleration_mps2",peak_vertical_acceleration},
        {"peak_planar_component_acceleration_mps2",peak_planar_component_acceleration},
        {"max_tilt_rad",max_tilt},{"min_foot_world_z_m",frames?min_foot:0},{"max_penetration_m",max_penetration},{"max_link_angular_speed_radps",max_distal},
        {"stand_foot_drift_rms_m",foot_count?std::sqrt(foot_drift_sq/foot_count):0},{"translation_fraction",commanded&&seconds?projection/(commanded*seconds):0}});
    Json gates;gates["completed"]=frames==steps;gates["no_fault_or_bus_loss"]=result["fault_frames"]==0&&result["bus_failures"]==0;
    gates["no_held_or_unsupported"]=result["held"]==0&&result["unsupported"]==0;
    gates["body_height_10mm"]=frames&&kHeight-min_height<=.010;gates["penetration_3mm"]=max_penetration<.003;
    gates["link_speed_10radps"]=max_distal<=10;gates["adapter_height_10mm"]=max_height_error<=.010;
    gates["adapter_velocity_60mmps"]=max_velocity_error<=.06;
    if(scenario.name=="stand"){gates["stand_height_plusminus_10mm"]=frames&&std::max(std::abs(min_height-kHeight),std::abs(max_height-kHeight))<=.010;
        gates["stand_foot_drift_3mm"]=foot_count&&std::sqrt(foot_drift_sq/foot_count)<.003;
        gates["stand_zero_rollbacks"]=rollbacks==0;gates["stand_no_nonconvergence"]=nonconverged==0;
        gates["stand_p99_iterations_20"]=percentile(iterations,.99)<=20;gates["stand_no_iteration_cap"]=percentile(iterations,1)<24;
    }else if(scenario.name=="turn"){
        const std::string suite="physics_sim_walk_distance",name="turn_in_place";
        gates["turn_translation"]=net<=test_limits::getDouble(suite,name,"","max_net_horizontal_distance_m",.21);
        gates["turn_path"]=path<=test_limits::getDouble(suite,name,"","max_path_length_m",2.25);
        gates["turn_peak_yaw_rate"]=peak_yaw_rate>=test_limits::getDouble(suite,name,"","min_peak_yaw_rate_radps",.02);
        const double yaw_ratio=frames?std::abs(yaw_delta)/(frames*kDt*std::abs(scenario.yaw)):0;
        gates["turn_yaw_rate_band"]=yaw_ratio>=test_limits::getDouble(suite,name,"","min_average_yaw_rate_ratio",.05)&&yaw_ratio<=test_limits::getDouble(suite,name,"","max_average_yaw_rate_ratio",2.25);
        gates["turn_yaw"]=std::abs(yaw_delta)>=test_limits::getDouble(suite,name,"","min_yaw_delta_abs_rad",.05)&&yaw_delta*scenario.yaw>0;
        gates["stay_walk"]=result["walk_frames"]==frames;
    }else{
        const std::string suite="physics_sim_walk_distance",name=scenario.name=="reverse"?"reverse_walk":scenario.name=="slow"||scenario.name=="wave"?"slow_forward_walk":"forward_walk";
        gates["net_distance"]=net>=test_limits::getDouble(suite,name,"","min_net_horizontal_distance_m",.05);
        gates["path_distance"]=path>=test_limits::getDouble(suite,name,"","min_path_length_m",.08);
        gates["command_direction"]=projection>=test_limits::getDouble(suite,name,"","min_command_direction_projection_m",.04)&&cosine>=test_limits::getDouble(suite,name,"","min_command_direction_cosine",.5);
        gates["speed_band"]=ratio>=test_limits::getDouble(suite,name,"","min_average_speed_ratio",.2)&&ratio<=test_limits::getDouble(suite,name,"","max_average_speed_ratio",.9);
        gates["stay_walk"]=result["walk_frames"]==frames;
        gates["foot_clearance"]=min_foot>=-1e-4;
    }
    result["gates"]=gates;bool pass=true;for(const auto& value:gates)pass=pass&&value.get<bool>();result["pass"]=pass;
    result["qualification_followup_gates"]={{"translation_70_percent",!commanded||projection/(commanded*seconds)>=.7}};
    result["qualification_followup_gates"]["height_rmse_10mm"]=rms(height_errors)<=.01;
    result["qualification_followup_gates"]["height_p95_20mm"]=percentile(height_errors,.95)<=.02;
    result["qualification_followup_gates"]["planar_velocity_rmse_30mmps"]=rms(planar_errors)<=.03;
    result["qualification_followup_gates"]["planar_velocity_p95_60mmps"]=percentile(planar_errors,.95)<=.06;
    // Exceeding this finite-difference value disproves membership in the
    // earlier gentle-motion (.05 m/s^2) observer profile. Passing is NOT proof
    // of an instantaneous bound between sampled plant states.
    result["qualification_followup_gates"]["frozen_observer_planar_motion_domain_lower_bound_check"]=peak_planar_component_acceleration<=.05;
    result["qualification_admitted"]=false; // C5 oracle alone can never admit native control.
    return result;
}
}
int main(int argc,char** argv){try{
    std::string selected="stand",variant="paired",trace_prefix;double duration=10,height_bias=0;bool expect_bias_detection=false;
    const char* executable=std::getenv("HEXAPOD_PHYSICS_SIM_EXE");
    for(int i=1;i<argc;++i){const std::string arg=argv[i];if(arg=="--case"&&i+1<argc)selected=argv[++i];
        else if(arg=="--variant"&&i+1<argc)variant=argv[++i];else if(arg=="--duration"&&i+1<argc)duration=std::stod(argv[++i]);
        else if(arg=="--sim"&&i+1<argc)executable=argv[++i];
        else if(arg=="--height-bias"&&i+1<argc)height_bias=std::stod(argv[++i]);
        else if(arg=="--trace-prefix"&&i+1<argc)trace_prefix=argv[++i];
        else if(arg=="--expect-bias-detection")expect_bias_detection=true;
        else throw std::runtime_error("unknown/incomplete argument");}
    require(executable&&*executable,"simulator path required; no skipped qualification");require(duration>0&&duration<=60,"duration outside (0,60]");
    require(std::isfinite(height_bias)&&std::abs(height_bias)<=.02,"height bias outside development [-.02,.02]");
    require(!expect_bias_detection||(variant=="paired"&&selected=="stand"&&std::abs(height_bias)>.01),"negative control requires paired stand and explicit >10mm base-estimator bias");
    require(fileSha256(NATIVE_CONTROL_PHYSICS_CONTRACT_PATH)==NATIVE_CONTROL_PHYSICS_CONTRACT_SHA256,"contract changed after configure");
    require(fileSha256(NATIVE_CONTROL_PHYSICS_LIMITS_PATH)==NATIVE_CONTROL_PHYSICS_LIMITS_SHA256,"gates changed after configure");
    std::array<std::string,3> pinned_args{argv[0],"--limits-manifest",NATIVE_CONTROL_PHYSICS_LIMITS_PATH};
    std::array<char*,3> pinned_argv{pinned_args[0].data(),pinned_args[1].data(),pinned_args[2].data()};
    std::string error;require(test_limits::init(int(pinned_argv.size()),pinned_argv.data(),error)&&test_limits::loaded(),"cannot load pinned existing gates");
    const std::array<Case,7> scenarios{{{"stand"},{"forward",.1},{"reverse",-.1},{"slow",.05},{"strafe",0,.05},{"turn",0,0,.3},{"wave",.05,0,0,GaitType::WAVE}}};
    require(variant=="paired"||variant=="baseline"||variant=="interval","unknown variant");bool passed=true,found=false;
    for(const auto& scenario:scenarios){if(selected!="all"&&selected!=scenario.name)continue;found=true;
        for(bool aided:{false,true}){if(variant=="baseline"&&aided)continue;if(variant=="interval"&&!aided)continue;
            auto result=run(executable,scenario,aided,duration,height_bias,trace_prefix);
            bool expected=result["pass"].get<bool>();
            if(expect_bias_detection&&!aided){
                expected=!result["gates"]["adapter_height_10mm"].get<bool>();
                for(auto it=result["gates"].begin();it!=result["gates"].end();++it)if(it.key()!="adapter_height_10mm")expected=expected&&it.value().get<bool>();
            }
            result["negative_control_expected"]=expect_bias_detection&&!aided;result["test_expectation_met"]=expected;
            std::cout<<result.dump()<<std::endl;passed=passed&&expected;}}
    require(found,"unknown case");return passed?0:1;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}}
