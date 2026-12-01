#include "support/practical_interval_worker.hpp"
#include "observation/probabilistic_observer.hpp"
#include "observation/completed_endpoint_collection.hpp"
#include "observation/probabilistic_replay_source.hpp"
#include "probabilistic_observation_json.hpp"
#include "visualiser/robot/probabilistic_observation.hpp"
#include "robot_runtime.hpp"
#include "simulation_runtime_clock.hpp"
#include "telemetry_json.hpp"
#include <nlohmann/json.hpp>
#include <atomic>
#include <iostream>
#include <limits>
#include <fstream>

namespace i=practical_interval;namespace p=practical_probabilistic;
namespace o=probabilistic_observer;namespace w=probabilistic_observation;
using Json=nlohmann::json;
static unsigned checks{};
static void check(bool good,const char* why){++checks;if(!good)throw std::runtime_error(why);}
template<class F>void until(F f){const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(3);
    while(!f()){if(std::chrono::steady_clock::now()>end)throw std::runtime_error("interval worker synchronization timeout");
        std::this_thread::sleep_for(std::chrono::microseconds(100));}}
static p::Event imu(uint64_t k){p::Event e;e.sequence=k+1;e.end=e.delivered=1000000+k*5000;e.start=k?e.end-5000:e.end;e.values[8]=9.80665;return e;}
static bool reset(i::Worker& worker,uint64_t epoch=1,uint64_t start=1000000){return worker.reset(epoch,start,7,
    ImuSourceKind::PhysicsSimulation,ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom);}
struct Gate {
    std::atomic<bool> entered{},release{};
    void wait(){entered=true;until([&]{return release.load();});}
    ~Gate(){release=true;}
};
static void worker(){
    std::atomic<uint64_t> now{1000000};i::Worker worker({},[&]{return now.load();});
    check(reset(worker)&&worker.submit(1,7,imu(0))&&worker.query(1,now),"worker start");
    using Wall=i::Worker::WallClock;
    const auto ready=worker.waitForResult(1,now,Wall::now()+std::chrono::seconds(1));
    check(ready.has_value(),"exact result did not wake scheduler");
    check(!worker.waitForResult(2,now,Wall::now()+std::chrono::milliseconds(1))&&
          !worker.waitForResult(1,now+5000,Wall::now()+std::chrono::milliseconds(1))&&
          !worker.waitForResult(1,now,Wall::now()),"wrong or expired wake matched");
    std::optional<i::Worker::Result> r;until([&]{r=worker.take();return bool(r);});
    check(r->published_wall==*ready,"wake consumed or changed original result");
    check(r->observation&&r->observation->current_complete&&r->observation->state.time==1000000,"completed seed state");
    now=1005000;check(worker.query(1,now),"past-state query");until([&]{r=worker.take();return bool(r);});
    check(r->observation&&!r->observation->current_complete&&!r->observation->height_observable&&
        r->observation->state.time==1000000,"past completion turned into prediction");
    check(worker.submit(1,8,imu(1)),"clock-change enqueue");until([&]{return worker.blocked();});
    check(!worker.take()&&!worker.query(1,now),"clock change retained result");
    check(!worker.waitForResult(1,now,Wall::now()+std::chrono::milliseconds(1)),"revoked generation woke scheduler");
    now=1100000;check(reset(worker,2,now),"new epoch restart");
    until([&]{return worker.stats().processed>=6;});
    check(!reset(worker,2,now)&&worker.blocked(),"reused epoch enqueued");
    check(worker.stats().rejected>=2,"reused epoch was accepted");
    check(!worker.reset(10,now,0,ImuSourceKind::Unknown,ImuAccelerationOperator::Unknown),"untyped reset accepted");
    check(!reset(worker,3,now),"failed reset forgot the highest attempted epoch");
}
static void pressure(){
    // A running old-generation query may finish, but must not leak after reset.
    std::atomic<uint64_t> now{1000000};Gate gate;
    i::Worker worker({},[&]{return now.load();},{[&]{gate.wait();},{}});
    check(reset(worker)&&worker.submit(1,7,imu(0))&&worker.query(1,now),"pressure setup");until([&]{return gate.entered.load();});
    for(size_t n=0;n<i::Worker::QueueCapacity;++n)check(worker.submit(1,7,imu(0)),"queue capacity unexpectedly small");
    check(!worker.submit(1,7,imu(0))&&worker.blocked(),"queue overflow did not fence");gate.release=true;
    until([&]{return worker.stats().processed>=3;});check(!worker.take()&&worker.stats().overflows==1,"cancelled query escaped");
    now=1100000;check(reset(worker,2,now),"reset after overflow");
    auto seed=imu(0);seed.start=seed.end=seed.delivered=now;
    check(worker.submit(2,7,seed)&&worker.query(2,now),"restart after overflow");
    std::optional<i::Worker::Result> r;until([&]{r=worker.take();return bool(r);});
    check(r->epoch==2&&r->observation&&r->observation->state.time==now,"old generation leaked");
    // Slow completion and slow consumption are independently rejected.
    for(bool slow_compute:{false,true}){
        std::atomic<uint64_t> t{1000000};i::Worker late({},[&]{return t.load();},{{},[&]{if(slow_compute)t+=50001;}});
        check(reset(late)&&late.submit(1,7,imu(0))&&late.query(1,t),"deadline setup");
        until([&]{return late.stats().processed==3;});if(!slow_compute)t+=50001;
        auto out=late.take();check(out&&out->outcome==i::Worker::Outcome::DeadlineMiss&&!out->observation&&late.stats().deadline_misses==1,"late result published");
    }
    std::atomic<uint64_t> t{1000000};i::Worker full({},[&]{return t.load();});
    check(reset(full)&&full.submit(1,7,imu(0)),"result pressure start");
    for(size_t n=0;n<=i::Worker::ResultCapacity;++n){t=1000000+n*1000;check(full.query(1,t),"result query enqueue");
        until([&]{return full.stats().processed==n+3;});}
    check(full.blocked()&&!full.take()&&full.stats().overflows==1,"result overflow kept snapshots");
}
static void equivalence(){
    std::atomic<uint64_t> now{1000000};p::Model m;
    for(size_t a=0;a<9;++a)for(size_t b=0;b<9;++b)m.white[a][b]=a==b?1e-6:1e-8;
    i::Filter direct(1000000,m);i::Worker worker(m,[&]{return now.load();});check(reset(worker),"equivalence reset");
    for(uint64_t k=0;k<=80;++k){now=1000000+k*5000;auto e=imu(k);e.values[0]=.01*std::sin(k*.01);e.values[6]=.03;
        // Same-time range arrives before the interval: both paths must replay it.
        if(k%20==0){auto r=e;r.kind=p::Kind::Range;r.sequence=k/20+1;r.start=r.end;r.values={};r.values[0]=.155;
            check(direct.submit(r)&&worker.submit(1,7,r),"early range equivalence");}
        check(direct.submit(e)&&worker.submit(1,7,e)&&worker.query(1,now),"equivalence submit");
        std::optional<i::Worker::Result> r;until([&]{r=worker.take();return bool(r);});
        const auto expected=direct.snapshot(now);
        check(r->observation&&r->observation->state.x==expected.x&&r->observation->state.p==expected.p,"worker changed interval mean or covariance");
    }
}
struct Source:o::IInputSource {
    std::deque<o::Message> pending;unsigned calls{};
    std::optional<o::Message> tryTake(uint64_t)noexcept override{++calls;if(pending.empty())return {};auto m=pending.front();pending.pop_front();return m;}
    static o::Message tag(o::Message m){m.clock_domain=7;m.imu_source=ImuSourceKind::PhysicsSimulation;
        m.acceleration_operator=ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom;return m;}
    void reset(){pending.push_back(tag({o::Message::Type::Reset,1,1000000,{}}));}
    void packets(uint64_t k){const auto e=imu(k);
        o::Event event{o::Kind::Imu,e.sequence,e.start,e.end,e.delivered,e.values};pending.push_back(tag({o::Message::Type::Event,1,0,event}));
        if(k%20==0){event.kind=o::Kind::Range;event.sequence=k/20+1;event.start_us=event.end_us;event.values={};event.values[0]=.155;
            pending.push_back(tag({o::Message::Type::Event,1,0,event}));}
        if(k&&k%4==0){event.kind=o::Kind::Flow;event.sequence=k/4;event.start_us=event.end_us-20000;event.values={};
            pending.push_back(tag({o::Message::Type::Event,1,0,event}));}
    }
};
static o::Settings settings(){o::Settings s;s.enabled=true;s.profile=o::Profile::DeclaredSyntheticCompletedInterval;
    s.model.emplace();s.tilt99_observation=true;return s;}
static void collected(){
    o::CompletedEndpointCollection collector;check(collector.reset(1000000),"collection reset");
    const auto seed=imu(0);o::Event e{o::Kind::Imu,seed.sequence,seed.start,seed.end,seed.delivered,seed.values};
    check(collector.submit(e,1020000),"collection seed");
    auto next=e;next.sequence=2;next.start_us=1000000;next.end_us=next.delivered_us=1005000;
    check(collector.submit(next,1020000)&&!collector.release(1019999),"collection fired early");
    const auto first=collector.release(1020000);
    check(first&&first->query==1000000&&first->ready==1020000&&first->max_assimilated==1000000&&
        first->events.size()==1&&first->events[0].start_us==e.start_us&&first->events[0].end_us==e.end_us&&
        first->events[0].delivered_us==1020000&&collector.pending()==1,"collection admitted future input or changed acquisition");
    check(!collector.submit(e,1020000)&&collector.blocked(),"post-cutoff packet revised fixed result");
    for(unsigned variant=0;variant<5;++variant){check(collector.reset(1000000),"collection guard reset");auto bad=e;
        if(variant==0)bad.delivered_us=1020001;
        if(variant==1)bad.end_us=1000001;
        if(variant==2)bad.sequence=0;
        if(variant==3)bad.values[0]=std::numeric_limits<double>::quiet_NaN();
        if(variant==4)bad.delivered_us=1030000;
        check(!collector.submit(bad,1020000)&&collector.blocked(),"collection accepted wrong delay/cadence/value");}
    check(collector.reset(1000000),"missing seed reset");
    check(!collector.release(1020000)&&collector.blocked(),"missing seed invented state");
    check(collector.reset(1000000),"overflow reset");
    for(size_t n=0;n<collector.Capacity;++n)check(collector.submit(e,1000000),"collection capacity too small");
    check(!collector.submit(e,1000000)&&collector.blocked(),"collection overflow not fenced");

    std::atomic<uint64_t> now{1000000};auto source=std::make_shared<Source>();auto cfg=settings();cfg.collect_interval_endpoints=true;
    o::Observer observed(cfg,source,[&]{return now.load();});source->reset();
    i::Session direct({});check(direct.reset(1,1000000,7,ImuSourceKind::PhysicsSimulation,
        ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom),"direct collected session reset");
    std::vector<o::Event> pending;w::Snapshot last;
    for(uint64_t k=0;k<=84;++k){now=1000000+k*5000;source->packets(k);
        // Changing force makes accidental future-IMU assimilation observable.
        for(auto& message:source->pending)if(message.type==o::Message::Type::Event&&message.event.kind==o::Kind::Imu)
            message.event.values[6]=.02*std::sin(double(k));
        for(const auto& message:source->pending)if(message.type==o::Message::Type::Event)pending.push_back(message.event);
        if(k<4){observed.step(true);check(!observed.snapshot(now).completed_at_query,"collection queried before ready");continue;}
        const uint64_t q=now-20000;
        for(auto it=pending.begin();it!=pending.end();){if(it->end_us>q){++it;continue;}
            const auto a=*it;p::Event event{p::Kind(a.kind),a.sequence,a.start_us,a.end_us,q+20000,a.values};
            check(direct.submit(1,7,event),"direct collected input");it=pending.erase(it);}
        const auto expected=direct.snapshot(q);check(bool(expected),"direct collected state absent");
        until([&]{observed.step(true);last=observed.snapshot(now);return last.query_us==q;});
        check(last.collection_allowance_us==20000&&last.data_ready_us==q+20000&&last.max_assimilated_end_us==q&&
            last.estimate_us==q&&last.completed_at_query,"collected time policy lost");
        const std::array<size_t,3> at{0,4,5};
        for(size_t a=0;a<3;++a){check(last.mean[a]==expected->state.x[at[a]],"collection changed mean vs frozen policy");
            for(size_t b=0;b<3;++b)check(last.covariance[a*3+b]==expected->state.p[at[a]][at[b]],"collection changed covariance vs frozen policy");}
    }
    check(last.height_available&&last.velocity_available&&last.tilt_available,"collected observation never ready");
    auto packet=Json::parse("{\"probabilistic_observation\":"+w::serialize(last,now)+"}");
    visualiser::robot::ProbabilisticObservationView view;
    visualiser::robot::ParseProbabilisticObservation(packet.dump(),view,100);
    check(view.valid&&view.value.collection_allowance_us==20000&&view.value.velocity_available,"viewer lost collection policy");
    for(unsigned variant=0;variant<5;++variant){auto bad=packet;auto& value=bad["probabilistic_observation"];
        if(variant==0)value["collection_allowance_us"]=10000;
        if(variant==1)value["data_ready_us"]=last.query_us;
        if(variant==2)value["max_assimilated_end_us"]=last.query_us+5000;
        if(variant==3)value.erase("data_ready_us");
        if(variant==4)value["data_ready_us"]="not a timestamp";
        visualiser::robot::ParseProbabilisticObservation(bad.dump(),view,100);check(!view.valid,"viewer accepted forged collection metadata");}
    now+=50001;check(!observed.snapshot(now).velocity_available,"collected cache renewed expiry");
    observed.step(false);check(observed.snapshot(now).health==w::Health::BusUnavailable,"collected bus loss retained authority");
    cfg.profile=o::Profile::DeclaredSyntheticPointImuFlowRange;
    o::Observer point(cfg,source,[&]{return now.load();});check(!point.hasWorker(),"point profile accepted collection policy");
}
static void observer(){
    std::atomic<uint64_t> now{1000000};auto source=std::make_shared<Source>();
    o::Observer off({},source,[&]{return now.load();});off.step(true);check(!off.hasWorker()&&!source->calls,"default started interval work");
    o::Observer observed(settings(),source,[&]{return now.load();});source->reset();w::Snapshot last;
    for(uint64_t k=0;k<=80;++k){now=1000000+k*5000;source->packets(k);
        until([&]{observed.step(true);last=observed.snapshot(now);return last.query_us==now;});
        check(last.completed_interval&&last.completed_at_query&&last.estimate_us==now&&last.clock_domain==7,"interval metadata lost");
        if(k>=60)check(last.height_available&&last.velocity_available&&last.tilt_available&&std::abs(last.mean[0]-.14)<.002,"fresh observation missing");
    }
    telemetry::ControlStepTelemetry step;step.timestamp_us={now.load()};step.probabilistic_observation=last;
    auto text=telemetry_json::serializeControlStepPacket(step);auto packet=Json::parse(text);const auto& j=packet.at("probabilistic_observation");
    check(j.at("profile")==i::kProfile&&j.at("kind")=="completed_interval_state"&&j.at("future_prediction")==false&&
        j.at("control_authority")==false&&j.at("uncertainty_qualified")==false,"interval wire mislabeled");
    visualiser::robot::ProbabilisticObservationView view;
    check(visualiser::robot::ParseProbabilisticObservation(text,view,100)&&view.valid&&view.value.completed_interval&&view.value.velocity_available,"interval viewer roundtrip");
    check(view.value.input_revision==last.input_revision&&last.input_revision>0,"viewer lost input revision");
    auto legacy=packet;legacy["probabilistic_observation"].erase("input_revision");
    visualiser::robot::ParseProbabilisticObservation(legacy.dump(),view,100);
    check(view.valid&&!view.value.input_revision,"older interval packets stopped displaying");
    for(unsigned variant=0;variant<8;++variant){auto bad=packet;auto& v=bad["probabilistic_observation"];
        if(variant==0)v["future_prediction"]=true;
        if(variant==1)v["completed_at_query"]=false;
        if(variant==2)v["clock_domain"]=0;
        if(variant==3)v["query_us"]=now.load()+1;
        if(variant==4)v["control_authority"]=true;
        if(variant==5)v["acceleration_operator"]="gravity_only_proxy";
        if(variant==6)v["tilt_qualified"]=true;
        if(variant==7)v["joint_package_admission"]=true;
        visualiser::robot::ParseProbabilisticObservation(bad.dump(),view,100);check(!view.valid,"viewer accepted interval forgery");}
    now+=1000;observed.step(true);last=observed.snapshot(now);
    check(last.query_us==1400000&&last.estimate_us==1400000&&last.estimate_us<now,"completed result retimestamped to wall clock");
    now+=50001;check(!observed.snapshot(now).height_available,"stale result renewed");
    observed.step(false);check(observed.snapshot(now).health==w::Health::BusUnavailable,"bus loss retained observation");
    auto fresh=std::make_shared<Source>();o::Observer bad(settings(),fresh,[&]{return now.load();});
    fresh->pending.push_back({o::Message::Type::Reset,1,now.load(),{}});bad.step(true);
    check(bad.snapshot(now).health==w::Health::RestartRequired,"untyped reset accepted");
    auto s=settings();s.profile=o::Profile::Physical;o::Observer physical(s,fresh,[&]{return now.load();});
    check(!physical.hasWorker(),"physical source started worker");
    // Source metadata is required throughout a session, not only at reset.
    for(unsigned variant=0;variant<3;++variant){auto input=std::make_shared<Source>();now=1000000;
        o::Observer guarded(settings(),input,[&]{return now.load();});input->reset();input->packets(0);
        if(variant==0)input->pending[1].clock_domain=8;
        if(variant==1)input->pending[1].imu_source=ImuSourceKind::PhysicalUnqualified;
        if(variant==2)input->pending[1].acceleration_operator=ImuAccelerationOperator::PhysicsMeanWithEndpointLeverApproximation;
        until([&]{guarded.step(true);return guarded.snapshot(now).health==w::Health::RestartRequired;});
        check(!guarded.snapshot(now).height_available,"source contract change retained observation");}
}
static void lateUpdates(){
    std::atomic<uint64_t> now{1000000};auto source=std::make_shared<Source>();
    o::Observer observed(settings(),source,[&]{return now.load();});source->reset();w::Snapshot last;
    o::Message delayed;
    for(uint64_t k=0;k<=60;++k){now=1000000+k*5000;source->packets(k);
        if(k==60){delayed=source->pending.back();source->pending.pop_back();}
        until([&]{observed.step(true);last=observed.snapshot(now);return last.query_us==now;});
    }
    const auto original=last;now+=1000;delayed.event.delivered_us=now;
    delayed.event.values[0]=.001;source->pending.push_back(delayed);
    until([&]{observed.step(true);last=observed.snapshot(now);return last.input_revision>original.input_revision;});
    check(last.estimate_us==original.estimate_us&&last.query_us==original.query_us&&
        last.imu_us==original.imu_us&&last.flow_us==original.estimate_us,"late flow renewed acquisition times");
    check(last.velocity_available&&last.mean!=original.mean&&last.covariance!=original.covariance,
        "late flow did not revise the completed endpoint");
    const auto revised=last;source->pending.push_back(delayed);observed.step(true);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));observed.step(true);last=observed.snapshot(now);
    check(last.input_revision==revised.input_revision&&last.mean==revised.mean&&last.velocity_available,
        "duplicate republished or cleared a valid correction");
    now=original.estimate_us+50001;observed.step(true);last=observed.snapshot(now);
    check(last.health==w::Health::RestartRequired&&!last.height_available&&!last.velocity_available&&!last.tilt_available,
        "silent source did not fence after the ORIGINAL expiry");
    source->packets(61);observed.step(true);
    check(observed.snapshot(now).health==w::Health::RestartRequired,"late packet silently rearmed a timed-out source");
    source->pending.push_back(Source::tag({o::Message::Type::Reset,2,now.load(),{}}));
    o::Event seed;seed.sequence=1;seed.start_us=seed.end_us=seed.delivered_us=now;seed.values[8]=9.80665;
    source->pending.push_back(Source::tag({o::Message::Type::Event,2,0,seed}));
    until([&]{observed.step(true);last=observed.snapshot(now);return last.epoch==2&&last.query_us==now;});
    check(last.input_revision==1&&!last.height_available,"new epoch reused old warmup or revision");
    source->pending.push_back(Source::tag({static_cast<o::Message::Type>(255),2,0,{}}));observed.step(true);
    check(observed.snapshot(now).health==w::Health::RestartRequired,"malformed message type accepted as sensor data");
    now=2000000;auto empty=std::make_shared<Source>();o::Observer never_seeded(settings(),empty,[&]{return now.load();});
    empty->pending.push_back(Source::tag({o::Message::Type::Reset,1,now.load(),{}}));never_seeded.step(true);
    now+=50001;never_seeded.step(true);
    check(never_seeded.snapshot(now).health==w::Health::RestartRequired,"missing first IMU stayed initializing forever");
}
struct ManualClock:ISimulationRuntimeClock {std::atomic<uint64_t> value{1000000};TimePointUs now()const noexcept override{return {value.load()};}};
struct Body:IHardwareBridge {
    std::shared_ptr<ManualClock> clock;JointTargets written{};unsigned writes{},reads{},inits{};bool simulation{true};
    explicit Body(std::shared_ptr<ManualClock> c):clock(std::move(c)){}
    bool supportsSimulationIntervalControl()const override{return simulation;}
    bool init()override{++inits;return true;}
    bool read(RobotState& out)override{out={};out.timestamp_us=clock->now();out.sample_id=++reads;
        out.valid=out.has_valid_flag=out.bus_ok=out.has_power_state=out.has_body_twist_state=true;
        out.estimation_evidence.simulated=true;out.voltage=12;out.foot_contacts.fill(true);out.body_twist_state.body_trans_m.z=.14;
        for(auto& q:out.joint_state_quality){q.source=JointStateSource::Simulated;q.position_valid=true;q.confidence=1;}
        return true;}
    bool write(const JointTargets& q)override{written=q;++writes;return true;}
};
struct Pass:IEstimator {RobotState update(const RobotState& raw)override{return raw;}};
struct Sink:telemetry::ITelemetryPublisher {
    telemetry::ControlStepTelemetry last;
    void publishGeometry(const HexapodGeometry&)override{}
    void publishControlStep(const telemetry::ControlStepTelemetry& s)override{last=s;}
    telemetry::TelemetryPublishCounters counters()const override{return {};}
};
static void runtime(bool collected=false){
    auto clock=std::make_shared<ManualClock>();auto source=std::make_shared<Source>();
    control_config::ControlConfig base;base.simulation_clock=clock;base.telemetry.enabled=true;
    base.telemetry.publish_period=std::chrono::milliseconds(1);base.loop_timing.stand_settling_delay=std::chrono::milliseconds(0);
    auto cfg=base;cfg.probabilistic_observation=settings();cfg.probabilistic_input=source;
    cfg.probabilistic_observation.collect_interval_endpoints=collected;
    auto h0=std::make_unique<Body>(clock),h1=std::make_unique<Body>(clock);auto* b0=h0.get();auto* b1=h1.get();
    auto t0=std::make_unique<Sink>(),t1=std::make_unique<Sink>();auto* s0=t0.get();auto* s1=t1.get();
    RobotRuntime baseline(std::move(h0),std::make_unique<Pass>(),{},base,std::move(t0));
    RobotRuntime observed(std::move(h1),std::make_unique<Pass>(),{},cfg,std::move(t1));
    check(baseline.init()&&observed.init(),"interval runtime init");source->reset();bool ready=false,walk=false;
    for(uint64_t k=0;k<=200;++k){clock->value=1000000+k*5000;source->packets(k);
        MotionIntent intent;intent.requested_mode=k>=80&&k<160?RobotMode::WALK:RobotMode::STAND;
        intent.timestamp_us=clock->now();intent.sample_id=k+2;intent.twist.body_trans_m.z=.14;
        if(intent.requested_mode==RobotMode::WALK){intent.cmd_vx_mps=LinearRateMps{.04};intent.speed_mps=LinearRateMps{.04};}
        for(auto* r:{&baseline,&observed}){r->setMotionIntentForTest(intent);r->busStep();r->estimatorStep();r->safetyStep();r->controlStep();}
        const auto a=baseline.estimatedSnapshot(),b=observed.estimatedSnapshot();
        check(a.timestamp_us.value==b.timestamp_us.value&&a.sample_id==b.sample_id&&a.valid==b.valid&&
            a.body_twist_state.body_trans_m.z==b.body_twist_state.body_trans_m.z&&
            a.body_twist_state.body_trans_mps.x==b.body_twist_state.body_trans_mps.x,"interval changed active estimate");
        check(baseline.getStatus().active_mode==observed.getStatus().active_mode&&
            baseline.getSafetyState().active_fault==observed.getSafetyState().active_fault,"interval changed mode or safety");
        check(b0->writes==b1->writes&&!s0->last.probabilistic_observation,"off runtime changed");
        for(size_t leg=0;leg<kNumLegs;++leg)for(size_t joint=0;joint<kJointsPerLeg;++joint)
            check(b0->written.leg_states[leg].joint_state[joint].pos_rad.value==b1->written.leg_states[leg].joint_state[joint].pos_rad.value&&
                b0->written.leg_states[leg].joint_state[joint].vel_radps.value==b1->written.leg_states[leg].joint_state[joint].vel_radps.value,"interval changed servo targets");
        if(s1->last.probabilistic_observation){const auto& v=*s1->last.probabilistic_observation;
            check(v.completed_interval,"runtime published point label");ready=ready||v.velocity_available;}
        walk=walk||baseline.getStatus().active_mode==RobotMode::WALK;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    check(ready&&walk,"paired runtime never reached useful interval observation and WALK");
    // No existing point-profile admission can authorize this backend.
    cfg.probabilistic_control.enabled=cfg.probabilistic_control.height=true;
    auto denied_bridge=std::make_unique<Body>(clock);auto* denied=denied_bridge.get();
    RobotRuntime refused(std::move(denied_bridge),std::make_unique<Pass>(),{},cfg);
    check(!refused.init()&&!denied->inits,"unqualified interval opened transport for control");
}
// Engineering regression against saved outputs, not another qualification run.
// Only this test harness reads expected output; the server source never does.
static void archivedEquivalence(const char* input,const char* expected){
    auto source=std::make_shared<o::ReplayInputSource>(input,o::Profile::DeclaredSyntheticCompletedInterval);
    std::atomic<uint64_t> now{source->originalStartUs()};auto cfg=source->settings();
    cfg.collect_interval_endpoints=cfg.tilt99_observation=true;
    o::Observer observed(cfg,source,[&]{return now.load();});observed.step(true);
    std::ifstream file(expected);check(bool(file),"archived output unavailable");
    std::string line;size_t rows=0;
    while(std::getline(file,line)){
        const auto ref=Json::parse(line);const auto q=ref.at("query_us").get<uint64_t>();now=q+20000;
        w::Snapshot out;until([&]{observed.step(true);out=observed.snapshot(now);return out.query_us==q;});
        check(out.completed_at_query&&out.estimate_us==q&&out.collection_allowance_us==20000&&
              out.data_ready_us==q+20000&&out.max_assimilated_end_us==q,"archived source/time policy mismatch");
        for(size_t a=0;a<3;++a){check(out.mean[a]==ref.at("mean_h_vx_vy").at(a).get<double>(),"archived mean mismatch");
            for(size_t b=0;b<3;++b)check(out.covariance[a*3+b]==ref.at("covariance_h_vx_vy").at(a).at(b).get<double>(),"archived covariance mismatch");}
        if(out.tilt_available)for(size_t a=0;a<2;++a){check(out.tilt_rp[a]==ref.at("tilt_rp_rad").at(a).get<double>(),"archived tilt mean mismatch");
            for(size_t b=0;b<2;++b)check(out.tilt_covariance[a*2+b]==ref.at("tilt_covariance_rp").at(a).at(b).get<double>(),"archived tilt covariance mismatch");}
        ++rows;
    }
    check(rows==2401,"archived schedule incomplete");
    std::cout<<"archived collected endpoints="<<rows<<" exact mean/covariance agreement; checks="<<checks<<'\n';
}
int main(int argc,char** argv){try{
    if(argc==4&&std::string(argv[1])=="--collected-equivalence"){archivedEquivalence(argv[2],argv[3]);return 0;}
    if(argc!=1)throw std::runtime_error("usage: test_practical_interval_integration [--collected-equivalence INPUTS.json CANDIDATE.jsonl]");
    worker();pressure();equivalence();collected();observer();lateUpdates();runtime();runtime(true);std::cout<<"interval integration checks="<<checks<<'\n';return 0;}
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
