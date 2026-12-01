#include "support/practical_calibrated_output_adapter.hpp"
#include <atomic>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace t=practical_local::tail;
namespace a=practical_local::body_flow::async;
namespace m=practical_local::multirate;
namespace {
unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
a::Payload actualWorker(uint64_t& clock){
    server_shadow::WorkerClock timing{&clock,[](void* p)noexcept{return *static_cast<uint64_t*>(p);}};a::Processor processor({},timing);
    for(unsigned k=0;k<=40;++k){const uint64_t time=1000000+k*10000;
        a::Input imu;imu.height={m::Kind::Acceleration,k+1,1,time,0};clock=time+1000;
        check(processor.process(imu,clock,{}).computed,"IMU input rejected");
        if(k%10==0){a::Input range;range.height={m::Kind::Range,k/10+1,1,time,.17};clock=time+8000;
            check(processor.process(range,clock,{}).computed,"range input rejected");}
    }
    a::Input input;input.kind=a::Kind::FlowExposure;input.flow.sequence=1;input.flow.epoch=1;input.flow.exposure_end_us=1400000;
    for(size_t k=0;k<4;++k)input.flow.segments[k].oldest_input_us=1380000+k*5000+500;
    clock=1409000;const auto result=processor.process(input,clock,{});
    check(result.accepted&&result.computed&&result.value.available,"real chronological worker not available");return result.value;
}
}
int main(){try{
    t::AffineLaw law;law.count=3;for(size_t k=0;k<3;++k)law.columns[k][k]=1;const t::Density shape(law);
    const t::CalibrationContext context{101,102,1,true};std::vector<t::OutputScores> samples(100,{{3,3,10},shape.signature(),context});
    const auto regions=t::OutputRegions::fit(shape,samples,context);uint64_t now{};const auto original=actualWorker(now);
    const auto view=t::describeRegions(original,regions,shape,context,now);
    check(view.available&&view.observation.mean==original.mean&&view.observation.covariance==original.covariance,"adapter changed point/covariance");
    check(view.observation.time_us==original.time_us&&view.observation.oldest_fast_us==original.oldest_fast_us&&view.observation.oldest_range_us==original.oldest_range_us,"adapter refreshed evidence");
    check(!view.control_authority&&!view.uncertainty_qualified,"adapter promoted authority");
    check(!t::describeRegions(original,regions,shape,context,original.oldest_fast_us+50001).available,"cached fast evidence did not expire");
    auto old=original;old.oldest_range_us=now-150001;
    check(!t::describeRegions(old,regions,shape,context,now).available,"range age relaxed");
    auto changed=original;changed.epoch=2;check(!t::describeRegions(changed,regions,shape,context,now).available,"epoch borrowed calibration");
    auto other=context;other.noise_law=103;check(!t::describeRegions(original,regions,shape,other,now).available,"noise profile borrowed calibration");
    other=context;other.synthetic_exchangeable=false;check(!t::describeRegions(original,regions,shape,other,now).available,"native evidence invented");
    changed=original;changed.queue_us=49999;changed.compute_us=2;
    check(!t::describeRegions(changed,regions,shape,context,now).available,"deadline sum ignored");
    changed=original;changed.queue_us=UINT64_MAX;check(!t::describeRegions(changed,regions,shape,context,now).available,"deadline overflow accepted");
    changed=original;changed.time_us++;check(!t::describeRegions(changed,regions,shape,context,now).available,"wrong midpoint accepted");
    changed=original;changed.exposure_start_us=UINT64_MAX-5;check(!t::describeRegions(changed,regions,shape,context,now).available,"exposure overflow accepted");
    changed=original;changed.available=false;check(!t::describeRegions(changed,regions,shape,context,now).available,"unavailable source renewed");
    changed=original;changed.control_authority=true;check(!t::describeRegions(changed,regions,shape,context,now).available,"active sample relabelled observe-only");
    changed=original;changed.frame=static_cast<a::Frame>(99);check(!t::describeRegions(changed,regions,shape,context,now).available,"wrong frame accepted");
    changed=original;changed.mean[1]=std::numeric_limits<double>::quiet_NaN();check(!t::describeRegions(changed,regions,shape,context,now).available,"nonfinite mean accepted");
    changed=original;changed.covariance[1][1]=.00360001;check(!t::describeRegions(changed,regions,shape,context,now).available,"velocity std relaxed");
    std::atomic<unsigned> failures{};std::array<std::thread,4> readers;
    for(auto& reader:readers)reader=std::thread([&]{for(unsigned k=0;k<1000;++k){const auto cached=t::describeRegions(original,regions,shape,context,now);
        if(!cached.available||cached.observation.mean!=original.mean||cached.observation.time_us!=original.time_us||cached.thresholds!=regions.thresholds())++failures;}});
    for(auto& reader:readers)reader.join();check(failures==0,"concurrent cached adapter changed");
    std::cout<<"practical_calibrated_output_adapter checks="<<checks<<" real_processor=true density_scored_on_cached_read=false runtime_selected=false\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
