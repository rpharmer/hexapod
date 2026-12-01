// Software only: all bridges below are in-process doubles. The owned observer
// receives independently generated synthetic packets; no socket/USB/GPIO access.
#include "robot_runtime.hpp"
#include "simulation_runtime_clock.hpp"
#include "native_set_observation_preview.hpp"
#include "support/native_set_observation_fixture.hpp"
#include "support/native_qualification_adapter.hpp"
#include "telemetry_json.hpp"
#include <iostream>
#include <thread>
#include <stdexcept>
#include <string>

namespace n=hexapod::native_set_observation;
namespace p=practical_native;
namespace {
unsigned checks{};
void check(bool yes,const char* why){++checks;if(!yes)throw std::runtime_error(why);}
template<class F>void until(F f){const auto deadline=Clock::now()+std::chrono::seconds(3);
    while(!f()){if(Clock::now()>deadline)throw std::runtime_error("worker wait timeout");std::this_thread::sleep_for(std::chrono::microseconds(100));}}
class Source final:public telemetry::INativeSetObservationSource {
public:
    std::optional<n::Snapshot> value{};unsigned calls{};
    std::optional<n::Snapshot> snapshot()noexcept override{++calls;return value;}
};
struct Counts {unsigned init{},read{},write{};};
class FixedClock final:public ISimulationRuntimeClock {
public:explicit FixedClock(uint64_t value=1000000):value_(value){}
    TimePointUs now()const noexcept override{return {value_};}
private:uint64_t value_;
};
class ManualClock final:public ISimulationRuntimeClock {
public:explicit ManualClock(uint64_t value):value_(value){}
    TimePointUs now()const noexcept override{return {value_.load()};}
    void set(uint64_t value){value_=value;}
    void advance(uint64_t delta){value_+=delta;}
private:std::atomic<uint64_t> value_;
};
class Body final:public IHardwareBridge {
public:
    explicit Body(Counts& c,bool simulated=true,std::shared_ptr<const ISimulationRuntimeClock> clock={}):counts(c),simulated_(simulated),clock_(std::move(clock)){}
    bool fail{},physical_raw{};RobotState sample{};JointTargets last{};
    bool supportsSimulationIntervalControl()const override{return simulated_;}
    bool init()override{++counts.init;return true;}
    bool read(RobotState& out)override{
        ++counts.read;if(fail)return false;out=sample;out.timestamp_us=clock_?clock_->now():now_us();out.sample_id=counts.read;
        out.bus_ok=out.valid=out.has_valid_flag=out.has_body_twist_state=out.has_power_state=true;
        out.estimation_evidence.simulated=!physical_raw;out.voltage=12;out.current=.1;out.foot_contacts.fill(true);
        out.body_twist_state.body_trans_m.z=.14;out.body_twist_state.body_trans_mps.x=.08;
        for(auto& q:out.joint_state_quality){q.source=JointStateSource::Simulated;q.position_valid=true;q.confidence=1;}
        return true;
    }
    bool write(const JointTargets& in)override{++counts.write;last=in;return true;}
private:Counts& counts;bool simulated_;std::shared_ptr<const ISimulationRuntimeClock> clock_;
};
class Pass final:public IEstimator {public:RobotState update(const RobotState& raw)override{return raw;}};
n::Snapshot at(uint64_t time,unsigned sequence){
    auto o=native_set_test::fixture();const auto shift=[&](uint64_t& x){x=time-(1000000-x);};
    shift(o.evaluated_us);shift(o.completed_us);shift(o.sampled_us);
    auto& v=*o.vertical;shift(v.analysis_us);shift(v.raw_support_us);shift(v.attitude_support_us);shift(v.range_support_us);v.revision=sequence;
    for(auto* s:{&o.height->support[0],&o.height->support[1],&o.planar->support[0],&o.planar->support[1],&o.planar->support[2],&o.planar->support[3]}){
        shift(s->earliest_end_us);shift(s->latest_end_us);s->sequence=sequence;
    }
    auto& f=*o.planar;shift(f.earliest_start_us);shift(f.latest_end_us);shift(f.oldest_fast_us);shift(f.oldest_range_us);return o;
}
control_config::ControlConfig config(const std::shared_ptr<telemetry::INativeSetObservationSource>& source,n::Context context){
    control_config::ControlConfig c;c.native_set_control.enabled=true;c.native_set_control.simulation.emplace();
    c.native_set_control.simulation->expected=context;c.native_set_control_source=source;
    auto& profile=*c.native_set_control.simulation;
    profile.point_velocity_frame=native_control::PointVelocityFrame::World;
    profile.world_from_local_yaw_rad=profile.ground_world_z_m=0;
    profile.horizontal_acceleration_bound_mps2=profile.vertical_acceleration_bound_mps2=0;
    c.loop_timing.stand_settling_delay=std::chrono::milliseconds(0);return c;
}
void intent(RobotRuntime& runtime,RobotMode mode,unsigned sequence,TimePointUs timestamp={}){MotionIntent in;in.requested_mode=mode;in.sample_id=sequence;in.timestamp_us=timestamp.isZero()?now_us():timestamp;
    in.twist.body_trans_m.z=.174;in.cmd_vx_mps=LinearRateMps{.04};in.speed_mps=LinearRateMps{.04};runtime.setMotionIntentForTest(in);}
void guards(){
    auto source=std::make_shared<Source>();auto good=config(source,native_set_test::fixture().context);
    for(unsigned variant=0;variant<9;++variant){
        Counts counts;auto c=good;if(variant==1)c.native_set_control_source.reset();if(variant==2)c.native_set_control.simulation.reset();
        if(variant==3)c.native_set_control.simulation->expected.provenance=n::Provenance::NativeUnqualified;
        if(variant==4)c.sonar_height_aid.enabled=true;
        if(variant==5)c.flow_velocity_aid.apply_to_estimate=true;
        if(variant==6){c.native_set_control.enabled=false;c.simulation_clock=std::make_shared<FixedClock>();}
        if(variant==7)c.native_set_control.simulation->point_velocity_frame=native_control::PointVelocityFrame::Unknown;
        if(variant==8)c.simulation_clock=std::make_shared<FixedClock>(0);
        RobotRuntime runtime(std::make_unique<Body>(counts,variant!=0&&variant!=6),std::make_unique<Pass>(),{},c);
        check(!runtime.init(),"unsupported configuration initialized");check(!counts.init&&!counts.read&&!counts.write,"guard ran after hardware I/O");
    }
    Counts counts;control_config::ControlConfig off;off.native_set_control_source=source;
    RobotRuntime baseline(std::make_unique<Body>(counts),std::make_unique<Pass>(),{},off);
    check(baseline.init(),"default runtime init");baseline.busStep();baseline.estimatorStep();
    check(!source->calls&&baseline.estimatedSnapshot().body_twist_state.body_trans_m.z==.14,"default selected observer");
}
void lifecycle(){
    auto source=std::make_shared<Source>();Counts counts;auto hardware=std::make_unique<Body>(counts);auto* body=hardware.get();
    auto c=config(source,native_set_test::fixture().context);RobotRuntime runtime(std::move(hardware),std::make_unique<Pass>(),{},c);
    check(runtime.init(),"explicit simulation failed init");
    check(!runtime.estimatedSnapshot().valid&&runtime.estimatedSnapshot().native_set_control.enabled,"startup seed bypassed aid");
    intent(runtime,RobotMode::STAND,2);runtime.controlStep();check(!runtime.getStatus().estimator_valid,"control accepted startup seed");
    for(unsigned k=1;k<=3;++k){source->value=at(now_us().value,k);runtime.busStep();runtime.estimatorStep();
        check(runtime.estimatedSnapshot().native_set_control.applied==(k==3),"runtime skipped distinct warmup");std::this_thread::sleep_for(std::chrono::milliseconds(2));}
    auto before=runtime.estimatedSnapshot();check(before.body_twist_state.body_trans_m.z>.169&&before.body_twist_state.body_trans_mps.x<.031,"runtime did not consume fusion intervals");
    const auto original=source->value;const auto calls=source->calls;body->fail=true;runtime.busStep();runtime.estimatorStep();
    auto held=runtime.estimatedSnapshot();check(!held.valid&&!held.native_set_control.applied&&source->calls==calls,"bus failure fetched/revived source");
    check(held.timestamp_us.value==before.timestamp_us.value&&held.sample_id==before.sample_id,"bus failure renewed sample");
    body->fail=false;
    for(unsigned k=4;k<=6;++k){source->value=at(now_us().value,k);runtime.busStep();runtime.estimatorStep();std::this_thread::sleep_for(std::chrono::milliseconds(2));}
    check(runtime.estimatedSnapshot().native_set_control.applied,"bus recovery failed");
    // Freeze only observer evidence, while repeatedly refreshing the base bus.
    std::this_thread::sleep_for(std::chrono::milliseconds(55));runtime.busStep();runtime.estimatorStep();
    check(!runtime.estimatedSnapshot().valid&&!runtime.estimatedSnapshot().native_set_control.applied,"fresh bus revived expired evidence");
    intent(runtime,RobotMode::WALK,20);runtime.controlStep();runtime.safetyStep();
    check(!runtime.getStatus().estimator_valid&&runtime.getSafetyState().inhibit_motion,"stale aid did not inhibit control/safety");
    body->physical_raw=true;source->value=at(now_us().value,20);runtime.busStep();runtime.estimatorStep();
    check(std::string(runtime.estimatedSnapshot().native_set_control.reason)=="not_simulated","physical sample slipped through simulation bridge");
    check(original->sampled_us<source->value->sampled_us,"fixture did not advance");
    // Recovery of the numerical aid is not automatic rearming. Preserve the
    // existing supervisor's explicit SAFE_IDLE dwell before accepting WALK.
    body->physical_raw=false;
    for(unsigned k=21;k<90;++k){
        source->value=at(now_us().value,k);runtime.busStep();runtime.estimatorStep();
        intent(runtime,RobotMode::SAFE_IDLE,k+100);runtime.safetyStep();runtime.controlStep();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    check(runtime.estimatedSnapshot().native_set_control.applied&&runtime.getSafetyState().active_fault==FaultCode::NONE,
          "healthy SAFE_IDLE dwell failed existing supervisor recovery");
    check(runtime.getSafetyState().inhibit_motion,"SAFE_IDLE recovery automatically rearmed motion");
    intent(runtime,RobotMode::STAND,999);runtime.safetyStep();runtime.controlStep();
    check(runtime.getStatus().estimator_valid&&runtime.getStatus().active_mode==RobotMode::STAND,"explicit STAND failed after supervised recovery");
}
void ownedWorker(){
    namespace q=native_qualification;
    // Use the qualified component's admission/tick/flow scheduler, not the
    // older per-arrival development schedule (four redundant solves per batch).
    auto model=q::candidate(false,true);const uint64_t origin=now_us().value;
    model.vertical.initial.time_us=origin-30000;
    // Functional integration uses ONE declared simulation clock for the
    // source, worker, bridge, control and safety. Host scheduler load must not
    // silently change the qualified input cadence. lifecycle() above retains
    // real monotonic expiry checks; dedicated worker tests cover deadlines.
    auto clock=std::make_shared<ManualClock>(origin);telemetry::NativeSetPreviewSettings preview;
    preview.enabled=true;preview.provenance=n::Provenance::DeclaredSyntheticModel;preview.model=model;
    preview.worker.clock={clock.get(),[](void* context)noexcept{return static_cast<ManualClock*>(context)->now().value;}};
    auto source=std::make_shared<telemetry::NativeSetObservationPreview>(preview);check(source->hasWorker(),"owned observer unavailable");
    n::Context context;const auto& d=model.descriptor;context.profile_revision=d.profile_revision;context.source_epoch=d.source_epoch;
    context.clock_domain=d.clock_domain;context.streams=d.streams;context.frame=n::Frame::ReviewedLocalGravityAligned;context.provenance=n::Provenance::DeclaredSyntheticModel;
    context.model_sha256={model.geometry.evidence.artifact_sha256,model.temporal.evidence.artifact_sha256,model.inertial.evidence.artifact_sha256,model.vertical.provider_evidence.artifact_sha256};
    context.initial_prior_sha256=model.vertical.initial.evidence.artifact_sha256;
    auto c=config(source,context);c.native_set_control.simulation->horizontal_acceleration_bound_mps2=.05;
    c.simulation_clock=clock;
    c.native_set_control.simulation->vertical_acceleration_bound_mps2=.04;
    // One lost 50 Hz packet plus scheduler/compute latency can exceed 50 ms
    // between admitted velocity states. This is a NEW explicit state horizon,
    // not the unchanged 50 ms fast-observation age. Bounds continue to grow.
    c.native_set_control.simulation->max_planar_prediction_us=100000;
    Counts counts;auto hardware=std::make_unique<Body>(counts,true,clock);auto* body=hardware.get();
    RobotRuntime runtime(std::move(hardware),std::make_unique<Pass>(),{},c);check(runtime.init(),"owned runtime failed init");
    q::Scenario scenario(782135,false,true);unsigned applied{},walking{};double max_height_error{},max_velocity_error{};
    bool pipeline_started=false;unsigned predictions{};
    std::array<uint64_t,3> last_submitted_support{};
    uint64_t last_range_event_us{};
    for(unsigned cycle=1;cycle<=100;++cycle){
        clock->set(origin+uint64_t(cycle)*10000);const uint64_t end=clock->now().value,completed=source->deliveryStatistics().completed;
        const auto publications=source->statistics().publications;
        const bool flow_due=cycle%2==0 && cycle!=48; // One deliberate missing flow packet.
        // Schedule range at its declared rate in the common acquisition clock,
        // never by host loop count or by increasing the 150 ms source lease.
        const bool range_due=!last_range_event_us||end-last_range_event_us>=100000;
        unsigned admitted{};
        for(unsigned role=0;role<4;++role){
            // Declared nominal acquisition schedule: range 10 Hz, raw/attitude
            // 100 Hz and 20 ms flow exposures at 50 Hz. Recomputing range/flow
            // at 100 Hz is a different, unqualified workload.
            if(role==0&&!range_due)continue;
            if(role==3&&!flow_due)continue;
            q::Event event{end,cycle,end-1000,end,int(role),false};
            const auto packet=q::measurement(scenario,event,model);
            if(role==0){check(!last_range_event_us||end-last_range_event_us>=100000,"range producer exceeded declared 10 Hz");last_range_event_us=end;}
            if(role<last_submitted_support.size())last_submitted_support[role]=packet.timing.earliest_end_us;
            check(source->submit({packet,d.source_epoch},end)==server_shadow::Submission::Accepted,"owned worker input rejected");
            ++admitted;
        }
        if(!flow_due){check(source->submit({{},d.source_epoch,p::async::Kind::Tick},end)==server_shadow::Submission::Accepted,"analysis tick rejected");++admitted;}
        // Processing counters advance before publication. Wait only in this
        // test producer, never in runtime/control, for the actual final cache.
        until([&]{const auto stats=source->statistics();return source->deliveryStatistics().completed>=completed+admitted&&
            stats.publications>publications&&!stats.in_flight&&!stats.queued;});
        runtime.busStep();runtime.estimatorStep();const auto estimated=runtime.estimatedSnapshot();
        if(estimated.native_set_control.applied){
            ++applied;const double time=double(estimated.timestamp_us.value-model.vertical.initial.time_us)*1e-6;
            predictions+=estimated.native_set_control.planar_predicted;
            const auto truth=scenario.truth(time);
            max_height_error=std::max(max_height_error,std::abs(estimated.body_twist_state.body_trans_m.z-truth.height));
            max_velocity_error=std::max(max_velocity_error,std::hypot(estimated.body_twist_state.body_trans_mps.x-truth.velocity[0],estimated.body_twist_state.body_trans_mps.y-truth.velocity[1]));
            intent(runtime,cycle<25?RobotMode::STAND:RobotMode::WALK,cycle+2,clock->now());
            runtime.safetyStep();runtime.controlStep();pipeline_started=true;
            walking+=runtime.getStatus().active_mode==RobotMode::WALK;
            for(const auto& leg:body->last.leg_states)for(const auto& joint:leg.joint_state)
                check(std::isfinite(joint.pos_rad.value),"control produced nonfinite joint target");
        }else if(pipeline_started){
            const auto observation=source->snapshot();
            const auto failure_now=clock->now().value;
            std::cerr<<"cycle="<<cycle<<" aid_reason="<<estimated.native_set_control.reason
                     <<" now="<<failure_now<<" wall_now="<<now_us().value<<" event="<<end<<" raw="<<estimated.timestamp_us.value
                     <<" measurement="<<estimated.native_set_control.planar_measurement_analysis_us
                     <<" flow_sequence="<<estimated.native_set_control.flow_sequence;
            if(observation)std::cerr<<" evaluation="<<observation->evaluated_us<<" reasons="<<int(observation->reasons[0])<<','<<int(observation->reasons[1])<<','<<int(observation->reasons[2]);
            const auto source_diagnostic_now=failure_now;
            std::cerr<<" source_diagnostic_now="<<source_diagnostic_now;
            for(size_t role=0;role<last_submitted_support.size();++role)std::cerr<<" submitted_support_age_us_"<<role<<'='<<
                (source_diagnostic_now>=last_submitted_support[role]?source_diagnostic_now-last_submitted_support[role]:uint64_t(0));
            if(observation&&observation->vertical){const auto& v=*observation->vertical;const auto diagnostic_now=failure_now;
                const auto age=[&](uint64_t stamp){return diagnostic_now>=stamp?diagnostic_now-stamp:uint64_t(0);};
                std::cerr<<" diagnostic_now="<<diagnostic_now<<" vertical_analysis="<<v.analysis_us
                         <<" vertical_raw_age_us="<<age(v.raw_support_us)<<" vertical_attitude_age_us="<<age(v.attitude_support_us)
                         <<" vertical_range_age_us="<<age(v.range_support_us)<<" sampled_us="<<observation->sampled_us;
            }
            std::cerr<<'\n';check(false,"owned observer lost aiding availability mid-screen");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if(applied<50||!walking)std::cerr<<"applied="<<applied<<" walking="<<walking<<" mode="<<int(runtime.getStatus().active_mode)<<" fault="<<int(runtime.getStatus().active_fault)<<" reason="<<runtime.estimatedSnapshot().native_set_control.reason<<'\n';
    check(applied>50&&walking>20,"changing-motion observer did not reach actual WALK pipeline");
    check(predictions>0,"missing flow packet did not exercise bounded prediction in runtime");
    check(max_height_error<.01&&max_velocity_error<.06,"integration point error exceeded development screen");
    telemetry::ControlStepTelemetry packet;packet.estimated_state=runtime.estimatedSnapshot();packet.native_set_observation=source->snapshot();
    const auto json=telemetry_json::serializeControlStepPacket(packet);
    check(json.find("native_set_control_experiment")!=std::string::npos&&json.find("\"control_qualified\":false")!=std::string::npos,"simulation authority not visible");
    check(json.find("\"control_authority\":false")!=std::string::npos,"wire observer authority changed");
    // Consumer expiry also works without another estimatorStep().
    clock->advance(55000);intent(runtime,RobotMode::WALK,999,clock->now());runtime.controlStep();runtime.safetyStep();
    check(!runtime.getStatus().estimator_valid&&runtime.getSafetyState().inhibit_motion,"stopped estimator kept WALK authority");
    // A genuinely late producer is still rejected. Fresh bridge/raw activity
    // must not renew old range/flow evidence just because functional time is
    // injected; this does not grant an extended freshness or queue deadline.
    clock->advance(151000);runtime.busStep();runtime.estimatorStep();
    check(!runtime.estimatedSnapshot().valid&&!runtime.estimatedSnapshot().native_set_control.applied,
          "late producer or fresh bus revived expired sensor support");
    source->requestStop();source->join();
    std::cout<<"owned_worker applied="<<applied<<" walking="<<walking<<" predictions="<<predictions<<" max_height_error_m="<<max_height_error<<" max_velocity_error_mps="<<max_velocity_error<<"\n";
}
}
int main(){try{guards();lifecycle();ownedWorker();std::cout<<"native_set_control_runtime checks="<<checks<<" hardware_io=false control_qualified=false\n";return 0;}
catch(const std::exception& e){std::cerr<<"checks="<<checks<<" "<<e.what()<<'\n';return 1;}}
