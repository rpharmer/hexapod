#include "observation/probabilistic_observer.hpp"
#include "probabilistic_observation_json.hpp"
#include "visualiser/robot/probabilistic_observation.hpp"
#include "robot_runtime.hpp"
#include "simulation_runtime_clock.hpp"
#include "telemetry_json.hpp"
#include <nlohmann/json.hpp>
#include <atomic>
#include <deque>
#include <iostream>
#include <thread>

namespace p=probabilistic_observer;namespace w=probabilistic_observation;
using Json=nlohmann::json;
static unsigned checks{};
static void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
struct Source:p::IInputSource {
    bool control_capable{};
    bool supportsSimulationControl()const noexcept override{return control_capable;}
    std::deque<p::Message> pending;unsigned calls{};
    std::optional<p::Message> tryTake(uint64_t)noexcept override{++calls;if(pending.empty())return {};auto m=pending.front();pending.pop_front();return m;}
    void reset(uint64_t epoch,uint64_t start){pending.push_back({p::Message::Type::Reset,epoch,start,{}});}
    void packets(uint64_t epoch,uint64_t start,uint64_t k,double vx=0,double ax=0,std::optional<double> exposure_vx={}){
        const auto t=start+k*5000;p::Event e;e.kind=p::Kind::Imu;e.sequence=k+1;e.start_us=e.end_us=e.delivered_us=t;e.values[8]=9.80665;
        e.values[6]=ax;pending.push_back({p::Message::Type::Event,epoch,0,e});
        if(k%20==0){auto r=e;r.kind=p::Kind::Range;r.sequence=k/20+1;r.values={};r.values[0]=.155;pending.push_back({p::Message::Type::Event,epoch,0,r});}
        if(k&&k%4==0){auto f=e;f.kind=p::Kind::Flow;f.sequence=k/4;f.start_us=t-20000;f.values={};f.values[0]=exposure_vx.value_or(vx)/.18*.02;pending.push_back({p::Message::Type::Event,epoch,0,f});}
    }
};
static p::Settings settings(){p::Settings s;s.enabled=true;s.profile=p::Profile::DeclaredSyntheticPointImuFlowRange;s.model.emplace();s.tilt99_observation=true;return s;}
template<class F>static void until(F f){const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(3);
    while(!f()){if(std::chrono::steady_clock::now()>end)throw std::runtime_error("worker synchronization timeout");std::this_thread::sleep_for(std::chrono::microseconds(100));}}
static void observer(){
    std::atomic<uint64_t> now{1000000};auto source=std::make_shared<Source>();
    p::Observer off({},source,[&]{return now.load();});off.step(true);check(!off.hasWorker()&&!source->calls,"off starts work");
    check(!p::Settings{}.tilt99_observation,"tilt default was enabled");
    {auto no_tilt=settings();no_tilt.tilt99_observation=false;auto legacy_source=std::make_shared<Source>();
        p::Observer legacy(no_tilt,legacy_source,[&]{return now.load();});const auto start=now.load();legacy_source->reset(1,start);
        w::Snapshot value;
        for(uint64_t k=0;k<=60;++k){now=start+k*5000;legacy_source->packets(1,start,k);
            until([&]{legacy.step(true);value=legacy.snapshot(now);return value.estimate_us==now;});}
        check(value.height_available&&value.velocity_available&&!value.tilt99_enabled&&!value.tilt_available,"legacy observer changed opt-in semantics");
        check(!Json::parse(w::serialize(value,now)).contains("tilt99"),"default observer emitted tilt");}
    for(unsigned variant=0;variant<4;++variant){auto s=settings();if(variant==0)s.profile=p::Profile::Physical;
        if(variant==1)s.model.reset();
        if(variant==2)s.model->camera[0]=NAN;
        if(variant==3)s.model->range_sd=-1;
        p::Observer bad(s,source,[&]{return now.load();});bad.step(true);check(!bad.hasWorker()&&!source->calls,"unsupported model/source ran");}
    p::Observer observed(settings(),source,[&]{return now.load();});check(observed.hasWorker(),"explicit supported observer missing");
    w::Snapshot last;
    for(unsigned episode=1;episode<=4;++episode){
        const uint64_t start=now.load();source->reset(episode,start);
        for(uint64_t k=0;k<=100;++k){now=start+k*5000;
            const double t=k*.005,omega=2.0;
            const double vx=episode==1?0:episode==2?.08:episode==3?-.08:.06*std::sin(omega*t);
            const double ax=episode==4?.06*omega*std::cos(omega*t):0;
            const double integral_vx=episode==4?.06*(std::cos(omega*(t-.02))-std::cos(omega*t))/(omega*.02):vx;
            source->packets(episode,start,k,vx,ax,integral_vx);
            until([&]{observed.step(true);last=observed.snapshot(now);return last.estimate_us==now;});
            if(k>=60){check(last.height_available&&last.velocity_available,"supported packets unavailable");
                check(last.tilt99_enabled&&last.tilt_available,"explicit fresh tilt observation unavailable");
                check(std::abs(last.mean[0]-.14)<.002&&std::abs(last.mean[1]-vx)<.004,"stationary/moving/reverse observation inaccurate");}
        }
        if(episode<4){now+=100000;auto stale=observed.snapshot(now);check(!stale.height_available&&!stale.velocity_available&&!stale.tilt_available,"stale cached result renewed");
            observed.step(false);check(observed.snapshot(now).health==w::Health::BusUnavailable,"bus loss did not revoke");now+=100000;}
    }
    // Wire round-trip uses the actual server serializer and visualiser parser.
    telemetry::ControlStepTelemetry step;step.timestamp_us={now.load()};step.probabilistic_observation=last;
    const auto text=telemetry_json::serializeControlStepPacket(step);auto j=Json::parse(text);
    check(j["probabilistic_observation"]["active"]==false&&j["probabilistic_observation"]["control_authority"]==false,"wire authority");
    visualiser::robot::ProbabilisticObservationView view;
    check(visualiser::robot::ParseProbabilisticObservation(text,view,500)&&view.valid&&view.value.velocity_available&&view.displayRecent(500),"viewer roundtrip");
    check(view.value.tilt99_enabled&&view.value.tilt_available,"viewer lost explicit tilt metadata");
    check(!view.displayRecent(50501),"viewer retained stale velocity");
    auto forged=j;forged["probabilistic_observation"]["control_authority"]=true;
    visualiser::robot::ParseProbabilisticObservation(forged.dump(),view,500);check(!view.valid,"viewer accepted authority promotion");
    forged=j;forged["probabilistic_observation"]["frame"]="world_xy";
    visualiser::robot::ParseProbabilisticObservation(forged.dump(),view,500);check(!view.valid,"viewer accepted wrong frame");
    forged=j;forged["probabilistic_observation"]["covariance_h_vx_vy"][0]=-1;
    visualiser::robot::ParseProbabilisticObservation(forged.dump(),view,500);check(!view.valid,"viewer accepted negative variance");
    for(unsigned variant=0;variant<4;++variant){
        forged=j;auto& t=forged["probabilistic_observation"]["tilt99"];
        if(variant==0)t["probability"]=.95;
        if(variant==1)t["chi2_limit"]=5.99146454710798;
        if(variant==2)t["qualified"]=true;
        if(variant==3)t["covariance_rp"][0]=-1;
        visualiser::robot::ParseProbabilisticObservation(forged.dump(),view,500);check(!view.valid,"viewer accepted invalid tilt profile");
    }
    auto legacy=last;legacy.tilt99_enabled=legacy.tilt_available=false;
    check(!Json::parse(w::serialize(legacy,now)).contains("tilt99"),"tilt was not default-off on wire");
    auto expired=last;w::refresh(expired,expired.estimate_us+50001);check(!expired.tilt_available,"expired tilt remained available");
    auto late=last;late.completed_us=late.estimate_us+50001;w::refresh(late,late.completed_us);
    check(!late.tilt_available&&!late.height_available&&!late.velocity_available,"post-projection late sample remained fresh");
    auto corrupt=last;corrupt.mean[0]=NAN;auto safe=Json::parse(w::serialize(corrupt,now));
    check(safe["height_available"]==false&&safe["mean_h_vx_vy"][0]==0,"nonfinite JSON publication");
    // Wrong epoch fences old work; a reset cannot re-use the epoch.
    source->pending.push_back({p::Message::Type::Event,1,0,{}});observed.step(true);
    check(!observed.snapshot(now).velocity_available,"wrong epoch reused result");
    check(!observed.snapshot(now).tilt_available,"wrong epoch reused tilt");
    source->reset(4,now);observed.step(true);check(!observed.snapshot(now).height_available,"epoch reuse rearmed");
    now+=100000;source->reset(5,now);observed.step(true);
    source->pending.push_back({p::Message::Type::SourceLost,5,0,{}});observed.step(true);
    check(!observed.snapshot(now).height_available,"queue/source loss retained result");
    check(!observed.snapshot(now).tilt_available,"queue/source loss retained tilt");
}
struct ManualClock:ISimulationRuntimeClock {std::atomic<uint64_t> value{1000000};TimePointUs now()const noexcept override{return {value.load()};}};
static void projectionDeadline(){
    std::atomic<uint64_t> now{5000000};auto source=std::make_shared<Source>();
    const auto owner=std::this_thread::get_id();bool inject=false;unsigned calls=0;
    p::Observer observed(settings(),source,[&]{
        // Third main-thread clock read is projection completion, after the
        // step timestamp and the worker-result consumption timestamp.
        if(std::this_thread::get_id()==owner&&inject&&++calls==3)now+=50001;
        return now.load();});
    source->reset(1,5000000);
    for(uint64_t k=0;k<=60;++k){now=5000000+k*5000;source->packets(1,5000000,k);
        until([&]{observed.step(true);return observed.snapshot(now).estimate_us==now;});}
    now+=5000;source->packets(1,5000000,61);inject=true;
    until([&]{calls=0;observed.step(true);return observed.snapshot(now).health==w::Health::DeadlineMiss;});
    const auto out=observed.snapshot(now);
    check(out.deadline_misses>=1&&!out.tilt_available&&!out.height_available&&!out.velocity_available,"projection deadline was not counted and withheld");
}
struct Body:IHardwareBridge {
    std::shared_ptr<ManualClock> clock;JointTargets written{};unsigned writes{},reads{};
    bool physical{},fail{},simulation{true};unsigned inits{};
    explicit Body(std::shared_ptr<ManualClock> c):clock(std::move(c)){}
    bool supportsSimulationIntervalControl()const override{return simulation;}
    bool init()override{++inits;return true;}
    bool read(RobotState& out)override{if(fail)return false;out={};out.timestamp_us=clock->now();out.sample_id=++reads;
        out.valid=out.has_valid_flag=out.bus_ok=out.has_power_state=out.has_body_twist_state=true;
        out.estimation_evidence.simulated=!physical;out.voltage=12;out.foot_contacts.fill(true);out.body_twist_state.body_trans_m.z=.14;
        for(auto& q:out.joint_state_quality){q.source=JointStateSource::Simulated;q.position_valid=true;q.confidence=1;}
        return true;}
    bool write(const JointTargets& q)override{written=q;++writes;return true;}
};
struct Pass:IEstimator {RobotState update(const RobotState& raw)override{return raw;}};
struct Sink:telemetry::ITelemetryPublisher {
    telemetry::ControlStepTelemetry last;unsigned calls{};
    void publishGeometry(const HexapodGeometry&)override{}
    void publishControlStep(const telemetry::ControlStepTelemetry& s)override{last=s;++calls;}
    telemetry::TelemetryPublishCounters counters()const override{return {};}
};
static void runtime(){
    auto clock=std::make_shared<ManualClock>();auto input=std::make_shared<Source>();
    control_config::ControlConfig base;base.simulation_clock=clock;base.telemetry.enabled=true;base.telemetry.publish_period=std::chrono::milliseconds(1);
    base.loop_timing.stand_settling_delay=std::chrono::milliseconds(0);
    auto enabled=base;enabled.probabilistic_observation=settings();enabled.probabilistic_input=input;
    auto h0=std::make_unique<Body>(clock),h1=std::make_unique<Body>(clock);auto* b0=h0.get();auto* b1=h1.get();
    auto t0=std::make_unique<Sink>(),t1=std::make_unique<Sink>();auto* s0=t0.get();auto* s1=t1.get();
    RobotRuntime baseline(std::move(h0),std::make_unique<Pass>(),{},base,std::move(t0));
    RobotRuntime observed(std::move(h1),std::make_unique<Pass>(),{},enabled,std::move(t1));
    check(baseline.init()&&observed.init(),"runtime initialization");input->reset(1,1000000);bool ready=false,saw_walk=false;
    for(uint64_t k=0;k<=200;++k){clock->value=1000000+k*5000;input->packets(1,1000000,k,.08);
        MotionIntent intent;intent.requested_mode=k>=80&&k<160?RobotMode::WALK:RobotMode::STAND;intent.timestamp_us=clock->now();intent.sample_id=k+2;intent.twist.body_trans_m.z=.14;
        if(intent.requested_mode==RobotMode::WALK){intent.cmd_vx_mps=LinearRateMps{.04};intent.speed_mps=LinearRateMps{.04};}
        for(auto* r:{&baseline,&observed}){r->setMotionIntentForTest(intent);r->busStep();r->estimatorStep();r->safetyStep();r->controlStep();}
        const auto a=baseline.estimatedSnapshot(),b=observed.estimatedSnapshot();
        check(a.timestamp_us.value==b.timestamp_us.value&&a.sample_id==b.sample_id&&a.valid==b.valid&&
            a.body_twist_state.body_trans_m.z==b.body_twist_state.body_trans_m.z&&
            a.body_twist_state.body_trans_mps.x==b.body_twist_state.body_trans_mps.x,"observation changed active estimate");
        check(baseline.getStatus().active_mode==observed.getStatus().active_mode&&baseline.getSafetyState().active_fault==observed.getSafetyState().active_fault,"observation changed mode/fault");
        saw_walk=saw_walk||baseline.getStatus().active_mode==RobotMode::WALK;
        check(b0->writes==b1->writes,"observer changed bridge writes");
        for(size_t l=0;l<kNumLegs;++l)for(size_t q=0;q<kJointsPerLeg;++q)
            check(b0->written.leg_states[l].joint_state[q].pos_rad.value==b1->written.leg_states[l].joint_state[q].pos_rad.value&&
                b0->written.leg_states[l].joint_state[q].vel_radps.value==b1->written.leg_states[l].joint_state[q].vel_radps.value,"observer changed joint targets");
        check(!s0->last.probabilistic_observation,"off runtime published observer");
        if(s1->last.probabilistic_observation&&s1->last.probabilistic_observation->velocity_available)ready=true;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    check(s0->calls&&s1->calls&&ready,"runtime did not publish useful observation");
    check(saw_walk,"off/on comparison never exercised WALK");
}
struct Biased:IEstimator {RobotState update(const RobotState& raw)override{auto e=raw;
    e.body_twist_state.body_trans_m.z=.16;e.body_twist_state.body_trans_mps.x=-.02;e.body_twist_state.twist_pos_rad.x=.04;return e;}};
static control_config::ControlConfig consumerConfig(std::shared_ptr<ManualClock> clock,std::shared_ptr<Source> input){
    control_config::ControlConfig cfg;cfg.simulation_clock=clock;cfg.probabilistic_observation=settings();cfg.probabilistic_input=input;
    cfg.probabilistic_observation.model=probabilistic_control::qualifiedSyntheticModel();
    auto& s=cfg.probabilistic_control;s.enabled=s.height=s.velocity=s.tilt=true;
    s.velocity_frame=probabilistic_control::VelocityFrame::Body;s.world_from_local_yaw_rad=s.ground_world_z_m=0;
    s.expected_model=cfg.probabilistic_observation.model;cfg.loop_timing.stand_settling_delay=std::chrono::milliseconds(0);
    return cfg;
}
static void runtimeControl(){
    auto clock=std::make_shared<ManualClock>();auto input=std::make_shared<Source>();input->control_capable=true;
    auto cfg=consumerConfig(clock,input);cfg.telemetry.enabled=true;cfg.telemetry.publish_period=std::chrono::milliseconds(1);
    auto hw=std::make_unique<Body>(clock);auto* body=hw.get();auto sink=std::make_unique<Sink>();auto* output=sink.get();
    RobotRuntime rt(std::move(hw),std::make_unique<Biased>(),{},cfg,std::move(sink));check(rt.init(),"consumer init");
    check(!rt.estimatedSnapshot().valid,"consumer startup granted authority");input->reset(1,1000000);
    bool walk=false;unsigned used=0;
    for(uint64_t k=0;k<=220;++k){clock->value=1000000+k*5000;const double t=k*.005;
        const double vx=.06*std::sin(2*t),ax=.12*std::cos(2*t);
        const double exposure=.06*(std::cos(2*(t-.02))-std::cos(2*t))/.04;
        input->packets(1,1000000,k,vx,ax,exposure);rt.busStep();
        until([&]{rt.estimatorStep();return rt.probabilisticObservationSnapshot().estimate_us==clock->value;});
        const auto e=rt.estimatedSnapshot();
        if(k>=60){check(e.valid&&e.probabilistic_control.applied,"fresh consumer not applied");++used;
            check(std::abs(e.body_twist_state.body_trans_m.z-.14)<.002&&std::abs(e.body_twist_state.body_trans_mps.x-vx)<.004,
                "consumer did not replace biased estimates on changing motion");
            check(std::abs(e.body_twist_state.twist_pos_rad.x)<.002,"tilt consumer not selected");}
        MotionIntent intent;intent.timestamp_us=clock->now();intent.sample_id=k+2;intent.twist.body_trans_m.z=.14;
        intent.requested_mode=k<65?RobotMode::SAFE_IDLE:k<120?RobotMode::STAND:RobotMode::WALK;
        if(k>=120){intent.cmd_vx_mps=LinearRateMps{.04};intent.speed_mps=LinearRateMps{.04};}
        rt.setMotionIntentForTest(intent);
        if(k>=60){rt.safetyStep();rt.controlStep();walk=walk||rt.getStatus().active_mode==RobotMode::WALK;}
    }
    check(used>150&&walk&&body->writes,"consumer did not reach active WALK");
    const auto packet=Json::parse(telemetry_json::serializeControlStepPacket(output->last));
    check(packet.at("probabilistic_control_experiment").at("applied")==true&&
        packet.at("probabilistic_observation").at("control_authority")==false,"observer authority changed with consumer");
    // No estimator step: the independent control gate must expire ORIGINAL evidence.
    clock->value+=50001;MotionIntent intent;intent.timestamp_us=clock->now();intent.sample_id=999;
    intent.requested_mode=RobotMode::WALK;rt.setMotionIntentForTest(intent);rt.controlStep();
    check(!rt.getStatus().estimator_valid&&rt.getStatus().active_mode!=RobotMode::WALK,"stalled worker did not revoke control");
    body->fail=true;rt.busStep();rt.estimatorStep();
    check(!rt.estimatedSnapshot().valid&&!rt.estimatedSnapshot().probabilistic_control.applied,"bus failure kept consumer active");
    body->fail=false;body->physical=true;rt.busStep();rt.estimatorStep();
    check(!rt.estimatedSnapshot().valid,"physical sample accepted by simulation consumer");
    for(unsigned variant=0;variant<8;++variant){auto c=consumerConfig(clock,input);auto h=std::make_unique<Body>(clock);auto* b=h.get();
        switch(variant){case 0:c.probabilistic_control.expected_model->range_sd*=2;break;
        case 1:c.native_set_control.enabled=true;break;case 2:c.sonar_height_aid.enabled=true;break;
        case 3:c.flow_velocity_aid.apply_to_estimate=true;break;case 4:c.probabilistic_observation.profile=p::Profile::Physical;break;
        case 5:c.probabilistic_observation.enabled=false;break;case 6:c.probabilistic_input=std::make_shared<Source>();break;
        case 7:b->simulation=false;break;}
        RobotRuntime invalid(std::move(h),std::make_unique<Pass>(),{},c);
        check(!invalid.init()&&b->inits==0,"invalid consumer opened transport");
    }
}
int main(){try{observer();projectionDeadline();runtime();runtimeControl();std::cout<<"probabilistic observer checks="<<checks<<" physical_control_authority=false\n";return 0;}
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
