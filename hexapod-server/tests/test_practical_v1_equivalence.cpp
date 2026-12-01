#include "support/practical_block_calibration_fixture.hpp"
#include "support/practical_tail_development_fixture.hpp"
#include "support/practical_block_telemetry.hpp"
#include "observation/practical_v1/source.hpp"
#include <bit>
#include <cstring>
#include <iostream>

namespace old=practical_local::body_flow::async;
namespace next=practical_observation_v1::body_flow::async;
namespace t=practical_local::tail;
namespace {
unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
void same(const old::Worker::Processed& x,const next::Worker::Processed& y){
    check(x.accepted==y.accepted&&x.computed==y.computed&&x.last_evidence_us==y.last_evidence_us,"processor decision changed");
    const auto& a=x.value;const auto& b=y.value;
    check(a.mean==b.mean&&a.covariance==b.covariance,"point or covariance changed");
    check(a.time_us==b.time_us&&a.exposure_start_us==b.exposure_start_us&&a.flow_sequence==b.flow_sequence&&a.epoch==b.epoch&&
          a.oldest_fast_us==b.oldest_fast_us&&a.oldest_range_us==b.oldest_range_us&&a.queue_us==b.queue_us&&
          a.compute_us==b.compute_us&&a.exposure_us==b.exposure_us,"reference/evidence/latency changed");
    check(a.available==b.available&&a.control_authority==b.control_authority&&a.uncertainty_qualified==b.uncertainty_qualified&&
          uint8_t(a.frame)==uint8_t(b.frame)&&std::strcmp(a.reason,b.reason)==0,"frame, status or authority changed");
}
void processors(){
    for(unsigned regime=0;regime<3;++regime){auto session=t::block::makeSession(regime,2026102230ULL+regime);
        uint64_t now=1000000;server_shadow::WorkerClock clock{&now,[](void* p)noexcept{return *static_cast<uint64_t*>(p);}};
        old::Processor before(session.model,clock);next::Processor after(std::bit_cast<next::Model>(session.model),clock);
        for(const auto& delivery:session.deliveries){now=delivery.host;
            same(before.process(delivery.input,now,{}),after.process(std::bit_cast<next::Input>(delivery.input),now,{}));}
        auto input=session.deliveries.back().input;
        for(unsigned fault=0;fault<5;++fault){now+=1000;auto changed=input;
            if(fault==0)changed.synthetic=false;
            if(fault==1)changed.exact_timing=false;
            if(fault==2)changed.kind=static_cast<old::Kind>(255);
            if(fault==3){changed.kind=old::Kind::HeightEvidence;changed.height={practical_local::multirate::Kind::Range,1,2,now,.17};}
            if(fault==4){changed.kind=old::Kind::HeightEvidence;changed.height={practical_local::multirate::Kind::Acceleration,1,2,now,std::nan("")};}
            same(before.process(changed,now,{}),after.process(std::bit_cast<next::Input>(changed),now,{}));
        }
        std::stop_source stop;stop.request_stop();same(before.process(input,now,stop.get_token()),after.process(std::bit_cast<next::Input>(input),now,stop.get_token()));
    }
}
void producer(){
    auto disabled=practical_observation_v1::makeSyntheticBlockObservationSession();
    check(!disabled->workerCreated()&&!disabled->trySnapshotObservation()&&disabled->submit({},1)==server_shadow::Submission::Stopped,"default source started a worker");
    std::atomic<uint64_t> now{1000000};server_shadow::WorkerSettings settings;
    settings.clock={&now,[](void* p)noexcept{return static_cast<std::atomic<uint64_t>*>(p)->load();}};
    telemetry::BoundedPracticalSourceSettings config{true,telemetry::PracticalSourceProvenance::Native,1000000,settings.clock};
    auto native=practical_observation_v1::makeSyntheticBlockObservationSession(config);
    check(!native->workerCreated()&&!native->trySnapshotObservation(),"native provenance started qualified-model worker");
    config.provenance=telemetry::PracticalSourceProvenance::DeclaredSyntheticContract;
    auto session=t::block::makeSession(1,2026102240ULL);
    auto source=practical_observation_v1::makeSyntheticBlockObservationSession(config,std::bit_cast<next::Model>(session.model));
    auto old_worker=std::make_shared<old::Worker>(std::make_unique<old::Processor>(session.model,settings.clock),settings);
    const auto mapped=t::mapExposure(t::development::fixture());const t::Density reference(mapped.law);const auto law=t::standardizedLaw(reference);
    check(bool(law),"reference law missing");auto shape=std::make_shared<const t::Density>(*law);
    t::BlockTelemetrySource comparator(old_worker,shape,t::block::prepared(*shape),t::block::context(),config);
    uint64_t count=0,paired_available=0;
    for(const auto& d:session.deliveries){if(d.host>2000000)break;now=d.host;++count;
        check(source->submit(std::bit_cast<next::Input>(d.input),d.host)==server_shadow::Submission::Accepted&&
              old_worker->submit(d.input,d.host)==server_shadow::Submission::Accepted,"paired source submission failed");
        const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(2);bool ready=false;
        while(std::chrono::steady_clock::now()<until){const auto x=source->statistics();const auto y=old_worker->statistics();
            if(x.publications==count&&y.publications==count&&!x.in_flight&&!y.in_flight){ready=true;break;}std::this_thread::yield();}
        check(ready,"paired publication missing");const auto a=comparator.trySnapshotObservation(),b=source->trySnapshotObservation();
        check(bool(a)==bool(b),"producer availability presence changed");
        if(a&&b){check(a->available==b->available,"producer availability changed");
            if(a->available){++paired_available;check(a->height_m==b->height_m&&a->joint_covariance==b->joint_covariance&&
                a->body_heading_velocity_mps==b->body_heading_velocity_mps&&a->estimate_time_us==b->estimate_time_us&&
                a->oldest_fast_time_us==b->oldest_fast_time_us&&a->oldest_range_time_us==b->oldest_range_time_us&&
                a->block_regions->thresholds==b->block_regions->thresholds&&a->block_regions->half_width==b->block_regions->half_width,"production source altered frozen output/regions");}}
    }
    check(paired_available>50,"producer equivalence lacked available observations");
    now.fetch_add(150001);const auto stale=source->trySnapshotObservation();check(stale&&!stale->available,"production source freshened stale exposure");
    source->stop();source->join();old_worker->join();check(!source->trySnapshotObservation(),"production source stop did not fence output");
}
}
int main(){try{processors();producer();std::cout<<"practical_v1_equivalence checks="<<checks<<" namespace_only_kernels=true native_qualified=false control_authority=false\n";return 0;}
catch(const std::exception& e){std::cerr<<e.what()<<" after "<<checks<<" checks\n";return 1;}}
