#include "support/native_set_observation_fixture.hpp"
#include "observation/experimental/native_bounded_lag_observation.hpp"
#include "control/native_set_observation_preview.hpp"
#include "support/native_vertical_fixture.hpp"
#include <chrono>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>
namespace n=practical_native::experimental;namespace t=hexapod::native_set_observation;
namespace {
unsigned checks{};
void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
struct Cache final:telemetry::INativeSetObservationSource {
    std::optional<t::Snapshot> value=native_set_test::fixture();
    uint64_t* advancing_clock{};
    std::optional<t::Snapshot> snapshot()noexcept override{
        if(value&&advancing_clock)value->sampled_us=++*advancing_clock;
        return value;}
};
void ownedWorker(){
    namespace m=practical_native;
    std::atomic<uint64_t> now{1000000};telemetry::NativeSetPreviewSettings settings;
    settings.enabled=true;settings.provenance=t::Provenance::DeclaredSyntheticModel;
    settings.model=m::NativeEstimatorModel{native_test::descriptor(),native_test::bounds(),native_test::geometry(),native_test::inertial(),native_test::verticalSettings()};
    settings.worker.clock={&now,[](void* p)noexcept{return static_cast<std::atomic<uint64_t>*>(p)->load();}};
    telemetry::NativeSetObservationPreview preview(settings);check(preview.hasWorker(),"existing explicit preview did not start");
    for(size_t role=0;role<4;++role)check(preview.submit({native_test::sample(role,1,1000000),settings.model->descriptor.source_epoch},now)==server_shadow::Submission::Accepted,"existing worker rejected fixture");
    const n::BoundedLagPolicy policy{{150000,50000,50000}};
    const auto limit=std::chrono::steady_clock::now()+std::chrono::seconds(3);
    std::optional<n::BoundedLagObservation> view;
    do {view=n::boundedLagSnapshot(preview,settings.worker.clock,policy);
        if(view&&view->windows[2])break;
        if(std::chrono::steady_clock::now()>limit)throw std::runtime_error("owned preview delivery timed out");
        std::this_thread::yield();
    }while(true);
    const auto original=preview.snapshot();
    check(original&&view->source.planar->mean_velocity_mps[0].lower==original->planar->mean_velocity_mps[0].lower,"owned delivery altered bounds");
    check(view->windows[2]->meaning==n::EstimateMeaning::ExposureMean&&view->windows[2]->start_earliest_us<view->windows[2]->end_latest_us,"worker mean relabelled as endpoint");
    now=1030001;view=n::boundedLagSnapshot(preview,settings.worker.clock,policy);
    check(view&&view->source.height&&!view->source.planar&&!view->windows[2],"original exposure expiry bypassed");
    check(preview.submit({{},settings.model->descriptor.source_epoch,m::async::Kind::SourceFault},now)==server_shadow::Submission::Faulted,"fault did not fence worker");
    view=n::boundedLagSnapshot(preview,settings.worker.clock,policy);check(view&&!view->source.height&&!view->source.vertical&&!view->source.planar,"faulted worker revived delayed observation");
    preview.requestStop();preview.join();
}
}
int main(){try{
    const auto source=native_set_test::fixture();const n::BoundedLagPolicy policy{{150000,50000,50000}};
    auto out=n::boundedLagAt(source,1000000,policy);check(bool(out),"valid cache rejected");
    check(out->windows[0]&&out->windows[1]&&out->windows[2],"missing independent windows");
    const auto h=*out->windows[0],v=*out->windows[1],p=*out->windows[2];
    check(h.meaning==n::EstimateMeaning::RangeAcquisition&&h.start_earliest_us==950000&&h.end_latest_us==952000,"range retimed");
    check(v.meaning==n::EstimateMeaning::AnalysisState&&v.start_earliest_us==999000&&v.end_latest_us==999000,"analysis state retimed");
    check(p.meaning==n::EstimateMeaning::ExposureMean&&p.start_earliest_us==964000&&p.start_latest_us==966000&&p.end_earliest_us==984000&&p.end_latest_us==986000,"exposure uncertainty collapsed");
    check(p.age_lower_us==14000&&p.age_upper_us==36000&&p.availability_time_us==999500,"availability and estimate age mixed");
    check(out->source.sampled_us==source.sampled_us&&out->source.evaluated_us==source.evaluated_us&&out->source.completed_us==source.completed_us,"source clocks renewed");
    check(out->source.planar->mean_velocity_mps[0].lower==source.planar->mean_velocity_mps[0].lower&&out->source.planar->mean_velocity_mps[1].upper==source.planar->mean_velocity_mps[1].upper,"bounds shrunk");
    check(out->source.context.model_sha256==source.context.model_sha256&&out->source.planar->support[3].sequence==source.planar->support[3].sequence,"source binding changed");
    static_assert(!n::BoundedLagObservation::control_authority&&!n::BoundedLagObservation::native_qualified&&!n::BoundedLagObservation::uncertainty_qualified);
    out=n::boundedLagAt(source,1000000,{{50000,1000,36000}});check(out&&out->windows[0]&&out->windows[1]&&out->windows[2],"inclusive age boundary rejected");
    out=n::boundedLagAt(source,1000001,{{50000,1000,36000}});
    check(out&&!out->source.height&&!out->source.vertical&&!out->source.planar,"age limit silently relaxed");
    check(out->source.reasons[2]==t::Reason::Stale&&t::validAt(out->source,1000001),"expiry corrupted source structure");
    out=n::boundedLagAt(source,1000000,{{0,50000,0}});check(out&&!out->source.height&&out->source.vertical&&!out->source.planar,"independent/disabled age policies changed");
    check(!n::boundedLagAt(source,999999,policy),"backward observer clock accepted");
    check(!n::boundedLagAt(source,1060000,{{UINT64_MAX,UINT64_MAX,UINT64_MAX}}),"lag policy bypassed original freshness");
    auto bad=source;bad.completed_us=1000001;check(!n::boundedLagAt(bad,1000000,policy),"future availability accepted");
    bad=source;bad.planar->support[3].basis=t::timing::Basis::HostChunkReceipt;check(!n::boundedLagAt(bad,1000000,policy),"receipt became exposure");
    bad=source;bad.planar->support[3].clock_domain[0]++;check(!n::boundedLagAt(bad,1000000,policy),"clock-domain mismatch accepted");
    bad=source;bad.planar->support[3].stream[0]++;check(!n::boundedLagAt(bad,1000000,policy),"stream mismatch accepted");
    bad=source;bad.planar->support[3].integration_us=0;check(!n::boundedLagAt(bad,1000000,policy),"point became mean");
    bad=source;bad.planar->mean_velocity_mps[0].lower=std::numeric_limits<double>::quiet_NaN();check(!n::boundedLagAt(bad,1000000,policy),"nonfinite payload accepted");
    uint64_t sampled_now=1000000;server_shadow::WorkerClock clock{&sampled_now,[](void* p)noexcept{return *static_cast<uint64_t*>(p);}};
    Cache cache;out=n::boundedLagSnapshot(cache,clock,policy);check(out&&out->source.planar,"owned cache adapter failed");
    cache.advancing_clock=&sampled_now;out=n::boundedLagSnapshot(cache,clock,policy);
    check(out&&out->observed_at_us==1000001&&out->source.sampled_us==1000001,"delivery read the observer clock before copying cache");
    cache.advancing_clock=nullptr;
    cache.value->planar.reset();cache.value->reasons[2]=t::Reason::QueueLoss;
    out=n::boundedLagSnapshot(cache,clock,policy);check(out&&!out->windows[2]&&out->source.reasons[2]==t::Reason::QueueLoss,"queue loss revived planar cache");
    auto absent_clock=clock;absent_clock.read=nullptr;check(!n::boundedLagSnapshot(cache,absent_clock,policy),"missing clock accepted");
    cache.value.reset();check(!n::boundedLagSnapshot(cache,clock,policy),"missing cache fabricated");
    ownedWorker();
    std::cout<<"bounded_lag checks="<<checks<<" observation_only=true current_velocity_field=false\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
