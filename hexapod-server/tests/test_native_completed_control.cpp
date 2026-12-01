#include "native_completed_control_aid.hpp"
#include "robot_runtime.hpp"
#include "runtime_freshness_gate.hpp"
#include "simulation_runtime_clock.hpp"
#include <atomic>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <vector>

namespace nc=native_completed_state;
namespace po=probabilistic_observer;
namespace wo=probabilistic_observation;
static unsigned checks{};
static void need(bool value,const char* message){++checks;if(!value)throw std::runtime_error(message);}
static void close(double a,double b,const char* message){need(std::abs(a-b)<1e-12,message);}
static po::Settings settings(){
    po::Settings s;s.enabled=s.tilt99_observation=true;
    s.profile=po::Profile::DeclaredSyntheticCompletedInterval;
    s.model=probabilistic_control::qualifiedSyntheticModel();s.model->gravity=9.81;return s;
}
static RobotState raw(uint64_t time){
    RobotState r;r.valid=r.has_valid_flag=r.bus_ok=r.has_body_twist_state=r.has_power_state=true;
    r.sample_id=time;r.timestamp_us={time};r.estimation_evidence.simulated=true;
    r.body_twist_state.body_trans_m={.3,.2,.16};r.body_twist_state.twist_pos_rad={.05,.03,.4};
    r.body_twist_state.body_trans_mps={.01,.02,.03};r.foot_contacts.fill(true);r.voltage=12;
    for(auto& q:r.joint_state_quality){q.position_valid=q.velocity_valid=true;q.source=JointStateSource::Simulated;}
    return r;
}
static wo::Snapshot observation(uint64_t time){
    wo::Snapshot o;o.epoch=1;o.clock_domain=7;o.input_revision=time;o.completed_interval=o.completed_at_query=true;
    o.estimate_us=o.query_us=o.completed_us=o.imu_us=o.range_us=o.flow_us=time;
    o.health=wo::Health::Ready;o.height_available=o.velocity_available=o.tilt_available=o.tilt99_enabled=true;
    o.mean={.14,.08,-.03};o.covariance={1e-6,0,0,0,1e-5,0,0,0,1e-5};
    o.tilt_rp={.02,-.03};o.tilt_covariance={1e-6,0,0,1e-6};return o;
}
static po::PhysicsIntervalInputSource::Stats stats(uint64_t time){
    po::PhysicsIntervalInputSource::Stats s;s.epoch=1;s.native_boot[0]=1;s.native_generation=1;
    s.native_available=true;
    s.last_complete_us=s.last_delivered_us=time;s.initial_heading_rad=.7;return s;
}
static RobotState accept(nc::SimulationAid& aid){
    RobotState out;
    for(uint64_t t=1000000;t<=1015000;t+=5000){
        const auto r=raw(t);out=r;aid.apply(r,out,observation(t==1000000?t:t-5000),stats(t),7,{t});
    }
    need(out.valid&&out.probabilistic_control.applied,"three distinct queries not accepted");return out;
}
static void component(){
    using Cycle=nc::PhasedCycle;
    const auto start=Cycle::Clock::time_point{std::chrono::microseconds(1000)};
    Cycle cycle{.source={1,7,2,{1}},.query=1000000,.sample=1000000,.started=start};
    const auto sample=raw(cycle.query);
    auto different=cycle.source;++different.generation;
    need(cycle.matches(cycle.source,sample)&&!cycle.matches(different,sample)&&
         !cycle.matches(cycle.source,raw(cycle.query+5000)),"phase lease changed acquisition identity");
    need(cycle.timely(cycle.query+2000,start+std::chrono::microseconds(4999))&&
         !cycle.timely(cycle.query+1999,start)&&!cycle.timely(cycle.query+5000,start)&&
         !cycle.timely(cycle.query+2000,start+std::chrono::microseconds(5000))&&
         !cycle.timely(cycle.query+2000,start-std::chrono::microseconds(1)),
         "phase lease did not distinguish original logical and wall deadlines");
    need(cycle.timely(cycle.query+2000,start+std::chrono::milliseconds(8),nc::Timing::Lockstep)&&
         !cycle.timely(cycle.query+5000,start,nc::Timing::Lockstep)&&
         !cycle.timely(cycle.query+2000,start+Cycle::LockstepWatchdog,nc::Timing::Lockstep),
         "lockstep changed logical expiry or ignored the stall watchdog");
    need(cycle.timely(cycle.query,start+std::chrono::microseconds(4999),nc::Timing::Pipelined)&&
         !cycle.timely(cycle.query+1,start,nc::Timing::Pipelined)&&
         !cycle.timely(cycle.query,start+std::chrono::microseconds(5000),nc::Timing::Pipelined),
         "pipelined handoff did not retain one exact logical endpoint and the wall fence");
    need(!nc::Settings{}.enabled&&nc::Settings{true}.valid(settings()),"default or declared model guard");
    for(unsigned k=0;k<7;++k){auto s=settings();
        if(k==0)s.enabled=false;
        if(k==1)s.profile=po::Profile::Physical;
        if(k==2)s.collect_interval_endpoints=true;
        if(k==3)s.tilt99_observation=false;
        if(k==4)s.model->gravity=9.80665;
        if(k==5)s.model->camera[0]+=.001;
        if(k==6)s.model.reset();
        need(!nc::Settings{true}.valid(s),"unreviewed observer settings admitted");
    }
    auto r=raw(1000000),out=r;nc::SimulationAid off;off.apply(r,out,observation(1000000),stats(1000000),7,{1000000});
    need(out.valid&&!out.probabilistic_control.enabled&&out.sample_id==r.sample_id,"off changed base");
    nc::SimulationAid aid({true});out=accept(aid);
    need(out.timestamp_us.value==1010000&&out.sample_id==1010000&&out.probabilistic_control.mapped_at_us==1015000&&
         out.probabilistic_control.expires_at_us==1015000,"original completed identity/expiry changed");
    close(out.body_twist_state.body_trans_m.z,.14,"height not mapped");
    close(out.body_twist_state.twist_pos_rad.z,.4,"heading replaced");
    const auto before=raw(1010000).body_twist_state;
    const auto world_before=(Mat3::rotZ(.4)*Mat3::rotY(.03)*Mat3::rotX(.05))*before.body_trans_mps.raw();
    const auto world=(Mat3::rotZ(.4)*Mat3::rotY(-.03)*Mat3::rotX(.02))*out.body_twist_state.body_trans_mps.raw();
    close(world.x,std::cos(.7)*.08+std::sin(.7)*.03,"heading gauge x");
    close(world.y,std::sin(.7)*.08-std::cos(.7)*.03,"heading gauge y");close(world.z,world_before.z,"vertical speed changed");
    need(!out.estimation_evidence.planar_velocity_measured&&out.estimation_evidence.planar_velocity_aided,
         "statistical velocity marked measured");
    // Current state MUST NOT overwrite delayed joints/XY/contacts. Independent
    // raw safety and gyro must nevertheless survive the overlay.
    r=raw(1020000);r.body_twist_state.body_trans_m.x=99;r.body_twist_state.body_trans_m.z=.03;
    r.body_twist_state.twist_pos_rad.x=.7;r.leg_states[0].joint_state[0].pos_rad.value=.6;r.foot_contacts.fill(false);
    r.has_imu=r.imu.valid=true;r.imu.gyro_radps.x=1.;out=r;
    aid.apply(r,out,observation(1015000),stats(1020000),7,{1020000});
    need(out.valid&&out.probabilistic_control.applied&&out.timestamp_us.value==1015000&&out.body_twist_state.body_trans_m.x==.3&&
         out.leg_states[0].joint_state[0].pos_rad.value==0&&out.foot_contacts[0]&&out.imu.gyro_radps.x==1.,"mixed-time state or masked gyro");
    close(out.probabilistic_control.safety_height_m,.03,"raw collapse masked");
    close(out.probabilistic_control.safety_roll_abs,.7,"raw tilt masked");
    control_config::SafetyConfig safety_config;safety_config.max_tilt_rad=AngleRad{.25};
    safety_config.body_height_collapse_min_safe_m=.06;SafetySupervisor safety(safety_config);
    MotionIntent safety_intent;safety_intent.sample_id=1;safety_intent.timestamp_us={1020000};
    safety_intent.requested_mode=RobotMode::WALK;safety_intent.twist.body_trans_m.z=.14;
    need(safety.evaluate(r,out,safety_intent,{},TimePointUs{1020000}).active_fault!=FaultCode::NONE,
         "completed posterior masked independent safety fault");
    MotionIntent intent;intent.sample_id=1;intent.timestamp_us={1020001};out.timestamp_us={1020001};
    FreshnessPolicy freshness;RuntimeFreshnessGate gate(freshness);
    need(!gate.evaluate(RuntimeFreshnessGate::EvaluationMode::SafetyLenient,{1020001},out,intent).estimator.valid,
         "renewed state timestamp extended original expiry");
    for(unsigned k=0;k<20;++k){nc::SimulationAid a({true});(void)accept(a);r=raw(1020000);out=r;
        auto o=observation(1015000);auto s=stats(1020000);uint64_t domain=7,now=1020000;
        switch(k){case 0:now++;break;case 1:o.query_us=o.estimate_us=1020001;break;
        case 2:o.epoch=2;break;case 3:o.clock_domain=8;break;case 4:s.native_generation++;break;
        case 5:s.native_boot[0]++;break;case 6:s.native_available=false;break;case 7:r.bus_ok=false;break;
        case 8:r.estimation_evidence.simulated=false;break;case 9:r.joint_state_quality[2].source=JointStateSource::CommandEcho;break;
        case 10:o.health=wo::Health::DeadlineMiss;break;case 11:o.mean[0]=NAN;break;
        case 12:o.completed_us=now+1;break;case 13:o.input_revision=0;break;
        case 14:o.query_us=o.estimate_us=1015001;break;case 15:domain=8;break;
        case 16:o.tilt_available=false;break;case 17:o.collection_allowance_us=20000;break;
        case 18:o.covariance[4]=-1;break;case 19:r.body_twist_state.body_trans_mps.x=NAN;break;}
        out=r;a.apply(r,out,o,s,domain,{now});need(!out.valid&&!out.probabilistic_control.applied,"invalid/deadline/source input admitted");
    }
    // Repeated calls with the same query do not satisfy recovery.
    nc::SimulationAid duplicate({true});r=raw(1000000);
    for(unsigned k=0;k<10;++k){out=r;duplicate.apply(r,out,observation(1000000),stats(1000000),7,{1000000});need(!out.valid,"duplicate query warmed up");}
    nc::SimulationAid outage({true});out=accept(outage);const auto original_time=out.timestamp_us;
    outage.busUnavailable(out);
    need(!out.valid&&!out.probabilistic_control.applied&&out.timestamp_us.value==original_time.value,"bus loss renewed evidence");
    r=raw(1020000);out=r;outage.apply(r,out,observation(1020000),stats(1020000),7,{1020000});
    need(!out.valid,"bus loss silently reused same epoch");
    for(uint64_t t=1025000;t<=1035000;t+=5000){r=raw(t);out=r;auto s=stats(t);s.epoch=2;s.losses=1;auto o=observation(t);o.epoch=2;
        outage.apply(r,out,o,s,7,{t});}
    need(out.valid&&out.probabilistic_control.consistent_samples==3,"explicit new epoch did not recover");
    nc::SimulationAid busy({true});out=accept(busy);busy.metadataUnavailable(out);
    need(!out.valid&&!out.probabilistic_control.applied,"busy source metadata retained feedback");
    for(uint64_t t=1020000;t<=1030000;t+=5000){r=raw(t);out=r;busy.apply(r,out,observation(t-5000),stats(t),7,{t});}
    need(out.valid&&out.probabilistic_control.consistent_samples==3,"metadata contention required a source restart");
}
struct Bridge:IHardwareBridge {
    unsigned inits{};bool simulation{true},async{};const po::PhysicsIntervalInputSource* source{};
    const ISimulationRuntimeClock* acquisition_clock{};
    bool init()override{++inits;return true;}bool read(RobotState&)override{return false;}bool write(const JointTargets&)override{return true;}
    bool supportsSimulationIntervalControl()const override{return simulation;}
    bool isAsyncDrivingStateSource()const override{return async;}
    const po::PhysicsIntervalInputSource* nativeIntervalSource()const override{return source;}
    const ISimulationRuntimeClock* nativeIntervalClock()const override{return acquisition_clock;}
};
struct Pass:IEstimator {RobotState update(const RobotState& r)override{return r;}};
struct Counted:Pass {
    uint64_t last{};unsigned updates{};bool duplicate{};
    RobotState update(const RobotState& r)override{duplicate|=r.sample_id==last;last=r.sample_id;++updates;return r;}
};
struct NativeTestClock:ISimulationRuntimeClock {
    std::atomic<uint64_t> value{1000000};TimePointUs now()const noexcept override{return {value.load()};}
};
static void timing(control_config::ControlConfig& c){
    c.loop_timing.bus_loop_period=c.loop_timing.estimator_loop_period=c.loop_timing.control_loop_period=
        c.loop_timing.safety_loop_period=std::chrono::microseconds(5000);
    c.fusion.emit_physics_sim_corrections=false;
}
struct NativeBridge:Bridge {
    std::shared_ptr<NativeTestClock> clock;std::shared_ptr<po::PhysicsIntervalInputSource> input;uint64_t tick{};
    std::array<std::pair<uint64_t,std::chrono::steady_clock::time_point>,4> wall_ingress{};
    NativeBridge(std::shared_ptr<NativeTestClock> c,std::shared_ptr<po::PhysicsIntervalInputSource> s):clock(std::move(c)),input(std::move(s)){
        source=input.get();acquisition_clock=clock.get();
    }
    bool read(RobotState& out)override{
        const auto t=clock->now().value;
        po::NativeImuAcquisition a;a.native_sequence=tick+1;a.clock_domain=7;a.start_us=t-5000;a.end_us=a.delivered_us=t;
        a.valid=true;a.source=ImuSourceKind::PhysicsSimulation;
        a.op=ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom;a.specific_force={0,0,9.81};a.world_gravity={0,0,-9.81};
        physics_sim::acquisition::Reply r;r.session=7;r.step=uint32_t(tick+1);r.status=physics_sim::acquisition::Status::Ok;
        r.boot[0]=1;r.generation=1;r.endpoint_us=tick*5000;
        if(tick%20==0){r.range=physics_sim::acquisition::Validity::Valid;r.distance_m=.155;}
        if(tick&&tick%4==0){r.flow=physics_sim::acquisition::Validity::Valid;r.flow_start_us=r.endpoint_us-20000;
            r.flow_end_us=r.endpoint_us;r.substeps=12;r.min_depth_m=r.max_depth_m=.18;}
        if(!input->publishNativeAcquisition(a,r))return false;
        wall_ingress[tick%wall_ingress.size()]={t,std::chrono::steady_clock::now()};
        out=raw(t);out.body_twist_state.twist_pos_rad={};out.body_twist_state.body_trans_mps={};++tick;return true;
    }
};
static void asynchronousRuntime(){
    auto clock=std::make_shared<NativeTestClock>();auto source=std::make_shared<po::PhysicsIntervalInputSource>(*settings().model,7,true);
    need(source->beginEpoch(1),"runtime source epoch");
    control_config::ControlConfig c;c.simulation_clock=clock;c.native_completed_control.enabled=true;
    c.probabilistic_observation=settings();c.probabilistic_input=source;
    timing(c);
    RobotRuntime runtime(std::make_unique<NativeBridge>(clock,source),std::make_unique<Pass>(),{},c);
    need(runtime.init(),"asynchronous runtime initialization");unsigned used=0;
    for(uint64_t k=0;k<260;++k){clock->value=1005000+k*5000;runtime.busStep();runtime.estimatorStep();
        const auto e=runtime.estimatedSnapshot();
        if(k>60&&e.probabilistic_control.applied){++used;
            need(e.valid&&e.timestamp_us.value+5000==clock->value&&e.probabilistic_control.expires_at_us==clock->value,
                 "runtime changed fixed-lag query or original deadline");
            need(std::abs(e.body_twist_state.body_trans_m.z-.14)<.002,"runtime did not apply completed height");
        }
        // Test-driver scheduling only: one estimator call per bus endpoint.
        // No polling/waiting is introduced in RobotRuntime or its consumer.
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    need(used>180,"actual worker did not sustain bounded completed feedback");
    const auto selected=runtime.estimatedSnapshot();need(selected.probabilistic_control.applied,"runtime final state unavailable");
    // A stalled consumer must expire even if the control tick still runs.
    clock->value=selected.probabilistic_control.expires_at_us+1;
    runtime.controlStep();need(!runtime.getStatus().estimator_valid,"control retained expired completed evidence");
    // Deliberately miss the consumer deadline, with no new acquisition. The
    // current-query worker result is also stale: no nearest/base fallback.
    clock->value+=10000;runtime.estimatorStep();
    need(!runtime.estimatedSnapshot().valid&&!runtime.estimatedSnapshot().probabilistic_control.applied,"late worker fell back to ideal state");
    // Queue-pressure/source loss is distinct from a deadline miss.
    source->sourceLost();runtime.estimatorStep();
    need(!runtime.estimatedSnapshot().valid,"source loss retained completed feedback");
}
static void queuePressure(){
    auto clock=std::make_shared<NativeTestClock>();auto source=std::make_shared<po::PhysicsIntervalInputSource>(*settings().model,7,true);
    need(source->beginEpoch(1),"queue pressure epoch");NativeBridge producer(clock,source);RobotState unused;bool fenced=false;
    for(uint64_t k=0;k<70;++k){clock->value=1005000+k*5000;if(!producer.read(unused)){fenced=true;break;}}
    const auto full=source->tryStats();need(fenced&&full&&!full->native_available&&full->losses==1,"queue pressure silently dropped native input");
    need(source->beginEpoch(2),"pressure restart epoch");producer.tick=0;clock->value+=5000;
    need(producer.read(unused),"pressure restart seed");
    const auto recovered=source->tryStats();
    need(recovered&&recovered->native_available&&recovered->epoch==2&&recovered->losses==1,
         "cumulative loss counter confused with current epoch health");
}
static void runtimeGuards(){
    for(unsigned k=0;k<19;++k){
        auto source=std::make_shared<po::PhysicsIntervalInputSource>(*settings().model,7,k!=6);
        auto other=std::make_shared<po::PhysicsIntervalInputSource>(*settings().model,7,true);
        control_config::ControlConfig c;c.native_completed_control.enabled=true;c.probabilistic_observation=settings();c.probabilistic_input=source;
        timing(c);c.simulation_clock=std::make_shared<NativeTestClock>();
        auto other_clock=std::make_shared<NativeTestClock>();
        auto h=std::make_unique<Bridge>();auto* b=h.get();b->source=source.get();b->acquisition_clock=c.simulation_clock.get();
        switch(k){case 0:c.probabilistic_input.reset();break;case 1:b->source=other.get();break;
        case 2:b->simulation=false;break;case 3:b->async=true;break;case 4:c.probabilistic_control.enabled=true;break;
        case 5:c.native_set_control.enabled=true;break;case 6:break;case 7:c.sonar_height_aid.enabled=true;break;
        case 8:c.flow_velocity_aid.apply_to_estimate=true;break;case 9:c.probabilistic_observation.model->flow_sd*=2;break;
        case 10:c.probabilistic_observation.collect_interval_endpoints=true;break;
        case 11:c.simulation_clock.reset();break;case 12:b->acquisition_clock=nullptr;break;
        case 13:c.loop_timing.bus_loop_period=std::chrono::microseconds(4000);break;
        case 14:c.loop_timing.estimator_loop_period=std::chrono::microseconds(4000);break;
        case 15:c.loop_timing.control_loop_period=std::chrono::microseconds(4000);break;
        case 16:c.loop_timing.safety_loop_period=std::chrono::microseconds(4000);break;
        case 17:c.fusion.emit_physics_sim_corrections=true;break;
        case 18:b->acquisition_clock=other_clock.get();break;}
        RobotRuntime runtime(std::move(h),std::make_unique<Pass>(),{},c);
        need(!runtime.init()&&b->inits==0,"invalid native consumer opened transport");
    }
    auto source=std::make_shared<po::PhysicsIntervalInputSource>(*settings().model,7,true);
    need(!source->supportsSimulationControl(),"native source grants point-profile authority");
    control_config::ControlConfig c;c.native_completed_control.enabled=true;c.probabilistic_observation=settings();c.probabilistic_input=source;
    timing(c);c.simulation_clock=std::make_shared<NativeTestClock>();
    auto h=std::make_unique<Bridge>();auto* b=h.get();b->source=source.get();b->acquisition_clock=c.simulation_clock.get();
    RobotRuntime runtime(std::move(h),std::make_unique<Pass>(),{},c);
    need(runtime.init()&&b->inits==1&&!runtime.estimatedSnapshot().valid,"explicit native startup not withheld");
    runtime.busStep();runtime.estimatorStep();
    need(!runtime.estimatedSnapshot().valid&&!runtime.estimatedSnapshot().probabilistic_control.applied,"bus loss kept native feedback");
}
static void wallTimingBench(bool phased=false,bool coordinator=false,bool result_wake=false){
    auto clock=std::make_shared<NativeTestClock>();auto source=std::make_shared<po::PhysicsIntervalInputSource>(*settings().model,7,true);
    need(source->beginEpoch(1),"wall timing source epoch");
    control_config::ControlConfig c;c.simulation_clock=clock;c.native_completed_control.enabled=true;
    c.probabilistic_observation=settings();c.probabilistic_input=source;timing(c);
    c.native_completed_control.phased_timing=coordinator;
    auto hardware=std::make_unique<NativeBridge>(clock,source);auto* producer=hardware.get();
    auto base=std::make_unique<Counted>();auto* counted=base.get();
    RobotRuntime runtime(std::move(hardware),std::move(base),{},c);need(runtime.init(),"wall timing runtime init");
    std::vector<double> age_us;unsigned zero_headroom=0,over_budget=0,wake_misses=0;uint64_t original_expiry=0;
    const auto started=std::chrono::steady_clock::now();
    for(uint64_t k=0;k<240;++k){
        // One attempt per real scheduled tick, not sleep-after-work and not
        // polling for a worker result. Wall evidence is separate from virtual q.
        std::this_thread::sleep_until(started+std::chrono::microseconds(5000*k));
        const uint64_t query=1005000+k*5000;
        clock->value=query;
        if(coordinator){
            const auto before=counted->updates;
            need(runtime.nativePhasedDispatch(),"phase dispatch rejected");
            need(!runtime.nativePhasedDispatch()&&!runtime.nativePhasedConsume()&&counted->updates==before,
                 "duplicate dispatch or early consumption updated base");
        }else{runtime.busStep();runtime.estimatorStep();}
        if(phased){
            // Test-local dispatch/consume prototype, not a new runtime cadence
            // admission. Fixed phase; no result polling or wait inside runtime.
            std::this_thread::sleep_until(started+std::chrono::microseconds(5000*k+2000));
            if(result_wake&&!runtime.nativePhasedAwaitReadyUs())++wake_misses;
            clock->value=query+2000;
            if(!coordinator)runtime.estimatorStep();
        }
        MotionIntent intent;intent.sample_id=k+1;intent.timestamp_us=clock->now();intent.requested_mode=RobotMode::SAFE_IDLE;
        runtime.setMotionIntentForTest(intent);
        const bool handed_off=coordinator&&runtime.nativePhasedConsume();
        if(coordinator){
            need(!runtime.nativePhasedConsume(),"duplicate consumption staged a command");
            if(!handed_off)continue;
        }
        const auto e=runtime.estimatedSnapshot();
        if(!e.probabilistic_control.applied)continue;
        if(!coordinator)runtime.controlStep();
        else need(e.timestamp_us.value==query&&runtime.nativePhasedLastHandoffUs()>0&&runtime.nativePhasedLastHandoffUs()<5000,
                  "phased handoff lost current identity or wall deadline");
        const auto used_at=std::chrono::steady_clock::now();const auto& d=e.probabilistic_control;
        const auto found=std::find_if(producer->wall_ingress.begin(),producer->wall_ingress.end(),
            [&](const auto& item){return item.first==d.estimate_us;});
        need(found!=producer->wall_ingress.end(),"wall timing lost exact ingress identity");
        const double elapsed=std::chrono::duration<double,std::micro>(used_at-found->second).count();
        need(std::isfinite(elapsed)&&elapsed>=0,"invalid monotonic wall age");age_us.push_back(elapsed);
        over_budget+=elapsed>5000;zero_headroom+=d.expires_at_us==clock->now().value;original_expiry=d.expires_at_us;
    }
    need(age_us.size()>120&&!source->stats().losses,"wall timing bench did not sustain enough valid evidence");
    if(coordinator){
        need(!counted->duplicate&&counted->updates<=240,"base updated more than once per raw sample");
        const auto query=1005000+240*5000;
        clock->value=query;need(runtime.nativePhasedDispatch(),"deadline injection dispatch");
        std::this_thread::sleep_for(std::chrono::milliseconds(6));
        need(!runtime.nativePhasedAwaitReadyUs(),"expired coordinator woke for old result");
        clock->value=query+2000; // Still fresh in logical time; actual wall lease has expired.
        const auto before=counted->updates;
        need(!runtime.nativePhasedConsume()&&counted->updates==before&&!runtime.estimatedSnapshot().valid,
             "wall stall got authority from logical phase");
    }else{clock->value=original_expiry+1;runtime.controlStep();}
    need(!runtime.getStatus().estimator_valid,"wall timing expiry fence failed");
    std::sort(age_us.begin(),age_us.end());
    const auto p99=age_us[size_t(std::ceil(.99*age_us.size()))-1];
    std::cout<<"{\"kind\":\"native_wall_ingress_to_control_diagnostic\",\"runtime_coordinator\":"<<(coordinator?"true":"false")
        <<",\"result_wake\":"<<(result_wake?"true":"false")<<",\"result_wake_misses\":"<<wake_misses
        <<",\"test_local_dispatch_consume_phase_us\":"<<(phased?2000:0)
        <<",\"samples\":"<<age_us.size()
        <<",\"wall_age_min_us\":"<<age_us.front()<<",\"wall_age_p99_us\":"<<p99<<",\"wall_age_max_us\":"<<age_us.back()
        <<",\"over_5000us_samples\":"<<over_budget<<",\"zero_logical_headroom_samples\":"<<zero_headroom
        <<",\"original_expiry_revoked\":true,\"host_scheduler_qualified\":false,\"promotion_ready\":false,\"physical_admission\":false}\n";
}
int main(int argc,char** argv){try{
    if(argc==2&&std::string_view(argv[1])=="--wall-timing-bench"){wallTimingBench();return 0;}
    if(argc==2&&std::string_view(argv[1])=="--wall-timing-phased-bench"){wallTimingBench(true);return 0;}
    if(argc==2&&std::string_view(argv[1])=="--wall-timing-coordinator"){wallTimingBench(true,true);return 0;}
    if(argc==2&&std::string_view(argv[1])=="--wall-timing-ready-coordinator"){wallTimingBench(true,true,true);return 0;}
    need(argc==1,"unexpected native consumer test arguments");
    component();runtimeGuards();asynchronousRuntime();queuePressure();std::cout<<"native completed consumer checks="<<checks<<" physical_admission=false\n";}
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
