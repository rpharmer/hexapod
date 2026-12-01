#include "support/practical_calibrated_output_adapter.hpp"
#include <iostream>
#include <stdexcept>
#include <thread>
#include <atomic>
namespace t=practical_local::tail;
namespace {unsigned checks{};void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}}
int main(){try{
    t::AffineLaw law;law.count=3;for(size_t k=0;k<3;++k)law.columns[k][k]=1;const t::Density shape(law);
    const t::CalibrationContext context{1,2,3,true};const t::Matrix c{{{.0001,.00002,0},{.00002,.0004,.0001},{0,.0001,.0009}}};
    const auto s=t::outputScores(shape,{.005,.01,-.02},c,context,t::JointScore::BlockMaximum);
    check(s&&s->values[2]==std::max(s->values[0],s->values[1]),"joint block score wrong");
    std::array<t::OutputRegions,3> groups;
    for(size_t g=0;g<3;++g){std::vector<t::OutputScores> samples(2048,*s);
        for(size_t k=0;k<samples.size();++k){const double v=double(k)/2048+g*.1;samples[k].values={v,2*v,2*v};}
        groups[g]=t::OutputRegions::fit(shape,samples,context,g+1);check(groups[g].available(),"calibration group invalid");}
    const auto envelope=t::OutputRegions::envelope(groups);check(envelope.available()&&envelope.groups()==3&&envelope.rank()==1947,"three-group envelope wrong");
    for(size_t k=0;k<3;++k)check(envelope.thresholds()[k]==groups[2].thresholds()[k],"not all calibration groups preserved");
    check(envelope.method()==t::JointScore::BlockMaximum&&!envelope.control_authority&&!envelope.uncertainty_qualified,"method/authority wrong");
    const auto extent=t::blockExtent(envelope,c);check(extent&&extent->useful,"nominal compact region rejected");
    check(std::abs(extent->half_width[3]-envelope.thresholds()[2]*.01)<1e-12,"joint height projection wrong");
    auto duplicate=groups;duplicate[1]=duplicate[0];check(!t::OutputRegions::envelope(duplicate).available(),"duplicate group accepted");
    auto wrong=groups;std::vector<t::OutputScores> samples(2048,*s);samples[0].method=t::JointScore::Density;
    check(!t::OutputRegions::fit(shape,samples,context).available(),"mixed scoring method accepted");
    samples.assign(2048,*s);samples[0].values[2]+=1;check(!t::OutputRegions::fit(shape,samples,context).available(),"corrupt joint maximum accepted");
    samples.assign(2048,*s);for(auto& sample:samples)sample.values={10,10,10};
    const auto broad=t::OutputRegions::fit(shape,samples,context,1);const auto broad_extent=t::blockExtent(broad,c);
    check(broad_extent&&!broad_extent->useful,"arbitrarily broad prediction region accepted");
    auto observed=practical_local::body_flow::async::Payload{};observed.mean={.17,0,0};observed.covariance=c;
    observed.epoch=3;observed.available=true;observed.flow_sequence=1;observed.time_us=1010000;observed.exposure_start_us=1000000;
    observed.exposure_us=20000;observed.oldest_fast_us=1000000;observed.oldest_range_us=950000;
    check(t::describeRegions(observed,envelope,shape,context,1021000).available,"compact unqualified adapter rejected");
    check(!t::describeRegions(observed,broad,shape,context,1021000).available,"adapter silently clipped oversized region");
    t::QuantileRecord record{shape.signature(),context,t::JointScore::BlockMaximum,1,2048,1947,groups[0].thresholds()};
    const auto restored=t::OutputRegions::restore(shape,record,context);check(restored.available()&&restored.thresholds()==groups[0].thresholds(),"frozen quantiles changed");
    auto corrupt=record;corrupt.rank=1946;check(!t::OutputRegions::restore(shape,corrupt,context).available(),"wrong finite-sample rank restored");
    corrupt=record;corrupt.density_signature++;check(!t::OutputRegions::restore(shape,corrupt,context).available(),"model identity borrowed quantiles");
    corrupt=record;corrupt.context.source_epoch++;check(!t::OutputRegions::restore(shape,corrupt,context).available(),"wrong epoch restored");
    corrupt=record;corrupt.thresholds[2]=0;check(!t::OutputRegions::restore(shape,corrupt,context).available(),"inconsistent joint quantile restored");
    auto expired=observed;expired.oldest_range_us=1021000-150001;
    check(!t::describeRegions(expired,envelope,shape,context,1021000).available,"new method relaxed slow evidence age");
    expired=observed;expired.oldest_fast_us=1021000-50001;
    check(!t::describeRegions(expired,envelope,shape,context,1021000).available,"new method relaxed fast evidence age");
    auto late=observed;late.queue_us=49999;late.compute_us=2;
    check(!t::describeRegions(late,envelope,shape,context,1021000).available,"new method ignored cumulative deadline");
    auto native=context;native.synthetic_exchangeable=false;
    check(!t::describeRegions(observed,envelope,shape,native,1021000).available,"native model qualification invented");
    auto changed=observed;changed.epoch=4;
    check(!t::describeRegions(changed,envelope,shape,context,1021000).available,"new source epoch borrowed calibration");
    const auto broad_view=t::describeRegions(observed,broad,shape,context,1021000);
    check(!broad_view.available&&broad_view.extent.half_width[0]>.03919927969,"width rejection hidden or clipped");
    std::atomic<unsigned> failures{};std::array<std::thread,4> threads;
    for(auto& thread:threads)thread=std::thread([&]{for(unsigned k=0;k<1000;++k){const auto view=t::describeRegions(observed,envelope,shape,context,1021000);
        if(!view.available||view.thresholds!=envelope.thresholds()||view.calibration_groups!=3||view.method!=t::JointScore::BlockMaximum)++failures;}});
    for(auto& thread:threads)thread.join();check(failures==0,"concurrent block-region reads changed");
    std::cout<<"practical_block_regions checks="<<checks<<" native_profile_selection=false control_authority=false\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
