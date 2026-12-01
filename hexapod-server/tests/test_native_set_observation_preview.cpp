// Unregistered delivery preparation only; no runtime, service or hardware.
#include "support/native_vertical_fixture.hpp"
#include "support/native_qualification_adapter.hpp"
#include "control/native_set_observation_preview.hpp"
#include "native_set_observation_json.hpp"
#include "native_set_observation_parse.hpp"
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace n=practical_native;namespace t=hexapod::native_set_observation;
using native_test::descriptor;using native_test::bounds;using native_test::geometry;
using native_test::inertial;using native_test::verticalSettings;using native_test::sample;
namespace {
unsigned checks{};
void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
template<class Predicate>void until(Predicate predicate){
    const auto limit=std::chrono::steady_clock::now()+std::chrono::seconds(3);
    while(!predicate()){if(std::chrono::steady_clock::now()>limit)throw std::runtime_error("preview wait timeout");std::this_thread::yield();}
}
n::NativeEstimatorModel model(){return {descriptor(),bounds(),geometry(),inertial(),verticalSettings()};}
telemetry::NativeSetPreviewSettings settings(std::atomic<uint64_t>& now){
    telemetry::NativeSetPreviewSettings out;out.enabled=true;out.model=model();out.provenance=t::Provenance::DeclaredSyntheticModel;
    out.worker.clock={&now,[](void* p)noexcept{return static_cast<std::atomic<uint64_t>*>(p)->load();}};return out;
}
bool empty(const t::Snapshot& out){return !out.height&&!out.vertical&&!out.planar;}
void disabled(){
    std::atomic<uint64_t> now{1000000};auto s=settings(now);s.enabled=false;
    telemetry::NativeSetObservationPreview off(s);check(!off.hasWorker(),"disabled preview allocated a worker");
    auto out=off.snapshot();check(out&&empty(*out)&&out->reasons[0]==t::Reason::Disabled,"off preview invented an output");
    for(auto provenance:{t::Provenance::Unknown,t::Provenance::NativeUnqualified}){
        s=settings(now);s.provenance=provenance;telemetry::NativeSetObservationPreview unsupported(s);
        check(!unsupported.hasWorker(),"unknown/physical profile started a worker");
        out=unsupported.snapshot();check(out&&empty(*out)&&out->reasons[0]==t::Reason::MissingModel,"physical profile inherited synthetic admission");
        check(unsupported.submit({sample(0),s.model->descriptor.source_epoch},1000000)==server_shadow::Submission::Stopped,"inactive source accepted input");
    }
    s=settings(now);s.model.reset();telemetry::NativeSetObservationPreview absent(s);
    check(!absent.hasWorker(),"absent model silently selected defaults");
    s=settings(now);s.model->geometry.source_epoch++;telemetry::NativeSetObservationPreview mismatch(s);
    check(!mismatch.hasWorker(),"mismatched model context started a worker");
    s=settings(now);s.model->geometry.flat_horizontal_plane.state=n::State::Unknown;telemetry::NativeSetObservationPreview no_plane(s);
    check(!no_plane.hasWorker(),"unknown ground-plane model started a worker");
    s=settings(now);s.worker.clock.read=nullptr;bool rejected=false;
    try{telemetry::NativeSetObservationPreview invalid(s);}catch(const std::invalid_argument&){rejected=true;}
    check(rejected,"missing clock callback was accepted");
}
void delivery(){
    std::atomic<uint64_t> now{1000000};auto s=settings(now);const auto m=*s.model;
    telemetry::NativeSetObservationPreview preview(s);check(preview.hasWorker(),"explicit synthetic preview unavailable");
    s.model->descriptor.source_epoch++;s.model->geometry.evidence.artifact_sha256[0]++;
    n::NativeEstimatorPipeline reference(m);n::NativeEstimatorView expected;
    for(size_t r=0;r<4;++r){const n::async::Input input{sample(r,1,1000000),m.descriptor.source_epoch};
        expected=reference.process(input,1000000,1000000);
        check(preview.submit(input,1000000)==server_shadow::Submission::Accepted,"preview input rejected");}
    until([&]{const auto out=preview.snapshot();return out&&out->height&&out->vertical&&out->planar;});
    auto out=preview.snapshot();check(out&&t::validAt(*out,now),"owned output rejected by transport contract");
    telemetry::INativeSetObservationSource& read_only=preview;
    static_assert(noexcept(read_only.snapshot()));
    const auto consumer_view=read_only.snapshot();check(consumer_view&&consumer_view->vertical,"read-only consumer interface changed the result");
    check(out->evaluated_us==expected.evaluated_us&&out->completed_us==1000000&&out->sampled_us==1000000,"transport relabelled analysis/receipt times");
    check(out->height->height_m.lower==expected.height.height_m.lower&&out->height->height_m.upper==expected.height.height_m.upper,"transport changed height bounds");
    check(out->vertical->height_m.lower==expected.vertical.state[0].lower&&out->vertical->speed_mps.upper==expected.vertical.state[1].upper,"transport changed vertical state");
    check(out->vertical->analysis_us==expected.vertical.time_us&&out->vertical->revision==expected.vertical.revision,"transport invented a state revision/time");
    check(out->context.source_epoch==m.descriptor.source_epoch&&out->context.model_sha256[0]==m.geometry.evidence.artifact_sha256,"external settings mutated the owned model binding");
    check(out->height->support[0].sequence==expected.height.evidence[0].sequence&&out->planar->support[3].sequence==expected.flow_sequence,"transport changed source identity");
    check(out->planar->mean_velocity_mps[0].lower==expected.flow.enclosure[1].lower&&out->planar->mean_velocity_mps[1].upper==expected.flow.enclosure[2].upper,"transport changed exposure-mean velocity");
    check(out->planar->earliest_start_us==expected.flow.exposure_earliest_start_us&&out->planar->latest_end_us==expected.flow.exposure_latest_end_us,"transport relabelled whole exposure");
    const auto wire=t::serialize(*out,now);check(bool(wire),"owned observation could not serialize");
    const auto parsed=t::parseObservation(*wire);check(parsed&&parsed->vertical&&parsed->planar,"owned observation failed strict round trip");
    check(!parsed->native_qualified&&!parsed->uncertainty_qualified&&!parsed->control_authority,"delivery granted authority");
    now=1030001;out=preview.snapshot();check(out&&out->height&&out->vertical&&!out->planar,"flow expiry invalidated independent outputs");
    check(out->reasons[2]==t::Reason::Stale&&out->evaluated_us==1000000,"expired flow was relabelled or misreported");
    now=1060000;out=preview.snapshot();check(out&&empty(*out)&&out->reasons[0]==t::Reason::Stale,"old worker result was freshened by delivery");
    const auto completed=preview.deliveryStatistics().completed;
    check(preview.submit({{},m.descriptor.source_epoch,n::async::Kind::Tick},now)==server_shadow::Submission::Accepted,"fresh analysis tick rejected");
    until([&]{return preview.deliveryStatistics().completed>completed;});
    until([&]{const auto value=preview.snapshot();return value&&value->height&&value->evaluated_us==1060000;});
    out=preview.snapshot();check(out&&out->height&&!out->vertical&&!out->planar,"old range-time height became a current state");
    check(t::validAt(*out,now),"independent old-range observation rejected");
    check(preview.submit({{},m.descriptor.source_epoch,n::async::Kind::SourceFault},now)==server_shadow::Submission::Faulted,"source fault did not fence immediately");
    out=preview.snapshot();check(out&&empty(*out)&&out->reasons[0]==t::Reason::SourceFault,"faulted cache remained visible");
    preview.requestStop();preview.join();out=preview.snapshot();check(out&&empty(*out)&&out->reasons[0]==t::Reason::Disabled,"stopped source remained available");
}
void heightOnly(){
    std::atomic<uint64_t> now{1000000};auto s=settings(now);auto& m=*s.model;
    m.descriptor.evidence[size_t(n::Premise::GyroAccelErrorModel)].state=n::State::Unknown;m.vertical.descriptor=m.descriptor;
    telemetry::NativeSetObservationPreview preview(s);check(preview.hasWorker(),"height-only model required inertial admission");
    for(size_t r:{size_t(0),size_t(2)})check(preview.submit({sample(r),m.descriptor.source_epoch},now)==server_shadow::Submission::Accepted,"independent height source rejected");
    until([&]{const auto out=preview.snapshot();return out&&out->height;});
    const auto out=preview.snapshot();check(out&&out->height&&!out->vertical&&!out->planar&&t::validAt(*out,now),"height-only output suppressed or misrepresented");
    preview.requestStop();preview.join();
}
void admissionAndFault(){
    std::atomic<uint64_t> now{1000000};auto s=settings(now);s.model->schedule=n::NativeEvaluationSchedule::AnalysisTickAndFlow;const auto m=*s.model;
    telemetry::NativeSetObservationPreview preview(s);
    for(size_t r=0;r<3;++r)check(preview.submit({sample(r,1,1000000),m.descriptor.source_epoch},now)==server_shadow::Submission::Accepted,"admission-only input rejected");
    until([&]{return preview.deliveryStatistics().completed==3;});
    auto out=preview.snapshot();check(out&&empty(*out),"admission-only work published a fabricated analysis");
    check(preview.submit({sample(3,1,1000000),m.descriptor.source_epoch},now)==server_shadow::Submission::Accepted,"flow analysis trigger rejected");
    until([&]{const auto value=preview.snapshot();return value&&value->planar;});
    const auto original=preview.snapshot();const auto completed=preview.deliveryStatistics().completed;
    now=1001000;check(preview.submit({sample(1,2,1001000),m.descriptor.source_epoch},now)==server_shadow::Submission::Accepted,"new raw admission rejected");
    until([&]{return preview.deliveryStatistics().completed>completed;});out=preview.snapshot();
    check(out&&out->vertical&&out->evaluated_us==original->evaluated_us&&out->completed_us==original->completed_us&&out->vertical->revision==original->vertical->revision,"admission refreshed the transport evaluation");
    auto conflict=sample(0,1,1000000);conflict.values[0]+=.001;
    check(preview.submit({conflict,m.descriptor.source_epoch},now)==server_shadow::Submission::Faulted,"same-ID conflicting input did not fence immediately");
    out=preview.snapshot();check(out&&empty(*out)&&out->reasons[0]==t::Reason::SourceFault,"conflicting input left the previous cache visible");preview.join();
    now=1000000;telemetry::NativeSetObservationPreview epoch(s);
    check(epoch.submit({sample(0),m.descriptor.source_epoch+1},now)==server_shadow::Submission::Faulted,"wrong epoch was accepted");
    out=epoch.snapshot();check(out&&empty(*out)&&out->reasons[0]==t::Reason::SourceFault,"wrong epoch inherited old context output");epoch.join();
}
void prime(telemetry::NativeSetObservationPreview& preview,const n::NativeEstimatorModel& m){
    for(size_t r=0;r<4;++r)check(preview.submit({sample(r,1,1000000),m.descriptor.source_epoch},1000000)==server_shadow::Submission::Accepted,"priming input rejected");
    until([&]{const auto value=preview.snapshot();return value&&value->planar;});
}
struct DelayClock {
    const std::thread::id producer{std::this_thread::get_id()};
    std::atomic<uint64_t> now{1000000};std::atomic<unsigned> worker_reads{};std::atomic<bool> armed{};
    unsigned trip{};
    static uint64_t read(void* raw)noexcept{
        auto& c=*static_cast<DelayClock*>(raw);
        if(std::this_thread::get_id()!=c.producer&&c.armed&&c.worker_reads.fetch_add(1)+1==c.trip)c.now=1060001;
        return c.now.load();
    }
};
void deadline(){
    // Generic worker read, processor begin/end: trip 1 means queue wait,
    // trip 3 means compute overrun. Only the test clock advances; no sleeping
    // sensor, hardware access, real deadline relaxation or source retiming.
    for(unsigned trip:{1U,3U}){
        DelayClock clock;clock.trip=trip;auto s=settings(clock.now);s.worker.clock={&clock,DelayClock::read};const auto m=*s.model;
        telemetry::NativeSetObservationPreview preview(s);prime(preview,m);clock.armed=true;
        check(preview.submit({{},m.descriptor.source_epoch,n::async::Kind::Tick},1000000)==server_shadow::Submission::Accepted,"delayed input rejected");
        until([&]{const auto stats=preview.deliveryStatistics();return stats.deadline_misses==1&&stats.completed==5;});
        // Counter completion precedes the generic worker's publication lock.
        // A SnapshotBusy/NoEstimate result is legitimately unavailable during
        // that tiny window; it is not a renewed/ready result or a deadline miss
        // being excused. Require no visible payload on EVERY sampled retry.
        until([&]{const auto out=preview.snapshot();if(out&&!empty(*out))throw std::runtime_error("late completion exposed a renewed cached result");
            return out&&(out->reasons[0]==t::Reason::Stale||out->reasons[0]==t::Reason::DeadlineMiss);});
        const auto out=preview.snapshot();check(out&&empty(*out),"late completion exposed a renewed cached result");
        const auto stats=preview.deliveryStatistics();check(stats.max_queue_compute_us==60001&&stats.completed==5,"deadline work missing from counters");
        check(trip==1?stats.max_queue_us==60001:stats.max_compute_us==60001,"queue and compute delay were conflated");
        preview.requestStop();preview.join();
    }
}
struct BlockClock {
    const std::thread::id producer{std::this_thread::get_id()};
    std::atomic<uint64_t> now{1000000};std::atomic<bool> armed{},entered{},released{};
    static uint64_t read(void* raw)noexcept{
        auto& c=*static_cast<BlockClock*>(raw);
        if(std::this_thread::get_id()!=c.producer&&c.armed&&!c.entered.exchange(true))while(!c.released)std::this_thread::yield();
        return c.now.load();
    }
};
void queueLoss(){
    BlockClock clock;auto s=settings(clock.now);s.worker.clock={&clock,BlockClock::read};const auto m=*s.model;
    telemetry::NativeSetObservationPreview preview(s);
    // Release the deliberately blocked clock BEFORE source destruction on any
    // assertion exception; no timeout path can strand a worker in this test.
    struct Release {BlockClock& clock;~Release(){clock.released=true;}} release{clock};
    prime(preview,m);clock.armed=true;
    check(preview.submit({{},m.descriptor.source_epoch,n::async::Kind::Tick},1000000)==server_shadow::Submission::Accepted,"blocked analysis rejected");
    until([&]{return clock.entered.load();});
    bool retained=false,lost=false;
    for(unsigned i=0;i<24&&!lost;++i){const auto result=preview.submit({{},m.descriptor.source_epoch,n::async::Kind::Tick},1000000);
        retained=retained||result==server_shadow::Submission::RetainedUnderPressure;lost=result==server_shadow::Submission::InputLost;}
    check(retained&&lost,"queue pressure/loss injection did not exercise the fence");
    const auto out=preview.snapshot();check(out&&empty(*out)&&out->reasons[0]==t::Reason::QueueLoss,"queue loss left a fresh old cache visible");
    check(preview.statistics().lost>0,"lost input absent from source counters");
    clock.released=true;preview.join();
}
void reversedClock(){
    std::atomic<uint64_t> now{1000000};auto s=settings(now);const auto m=*s.model;telemetry::NativeSetObservationPreview preview(s);prime(preview,m);
    now=999999;auto out=preview.snapshot();check(out&&empty(*out)&&out->reasons[0]==t::Reason::Invalid,"reversed clock left outputs visible");
    now=1000000;out=preview.snapshot();check(out&&empty(*out),"restored clock resurrected a faulted cache");preview.join();
}
void expandedModel(){
    // The earlier unit fixture is profile 7. Independently exercise actual
    // profile-8 expanded compound-motion inputs too, without evaluation seeds
    // or a qualification claim. Compare every scheduled analysis bit-for-bit.
    namespace f=native_qualification;const f::Scenario scenario(101,true,true,true);const auto m=f::candidate(true,true);
    std::atomic<uint64_t> now{1000000};auto s=settings(now);s.model=m;telemetry::NativeSetObservationPreview preview(s);
    n::NativeEstimatorPipeline reference(m);uint64_t admitted=0,queries=0;
    for(const auto& event:f::events(scenario,100)){
        now=event.arrival;n::async::Input input;input.epoch=m.descriptor.source_epoch;input.kind=event.query?n::async::Kind::Tick:n::async::Kind::Evidence;
        if(!event.query)input.sample=f::measurement(scenario,event,m);
        const auto expected=reference.process(input,now,now);
        check(preview.submit(input,now)==server_shadow::Submission::Accepted,"expanded profile input rejected");++admitted;
        until([&]{return preview.deliveryStatistics().completed==admitted;});
        if(!event.query)continue;
        until([&]{const auto out=preview.snapshot();return out&&out->evaluated_us==event.arrival&&out->vertical&&out->vertical->revision==expected.vertical.revision;});
        const auto out=preview.snapshot();check(out&&out->height&&out->vertical&&t::validAt(*out,now),"expanded profile output did not satisfy transport");
        check(out->context.profile_revision==8&&out->context.model_sha256[0]==m.geometry.evidence.artifact_sha256,"expanded model lost its context");
        check(out->height->height_m.lower==expected.height.height_m.lower&&out->height->height_m.upper==expected.height.height_m.upper&&
            out->vertical->height_m.lower==expected.vertical.state[0].lower&&out->vertical->height_m.upper==expected.vertical.state[0].upper&&
            out->vertical->speed_mps.lower==expected.vertical.state[1].lower&&out->vertical->speed_mps.upper==expected.vertical.state[1].upper,"expanded delivery changed state bounds");
        check(bool(out->planar)==expected.flow.available,"expanded delivery changed planar availability");
        if(out->planar)for(size_t axis=0;axis<2;++axis)check(out->planar->mean_velocity_mps[axis].lower==expected.flow.enclosure[axis+1].lower&&
            out->planar->mean_velocity_mps[axis].upper==expected.flow.enclosure[axis+1].upper,"expanded delivery changed flow bounds");
        const auto json=t::serialize(*out,now);check(json&&t::parseObservation(*json).has_value(),"expanded output failed strict JSON round trip");++queries;
    }
    check(queries==100&&admitted==361,"expanded delivery dropped original inputs or queries");preview.requestStop();preview.join();
    check(preview.snapshotFailures()==0,"expanded observation delivery had a hidden cache exception");
}
}
int main(){try{disabled();delivery();heightOnly();admissionAndFault();deadline();queueLoss();reversedClock();expandedModel();std::cout<<"native_set_preview checks="<<checks<<" unwired=true native_profiles_disabled=true authority=false\n";return 0;}
catch(const std::exception& e){std::cerr<<"checks="<<checks<<" "<<e.what()<<'\n';return 1;}}
