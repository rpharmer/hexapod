#include "support/practical_joint_estimator.hpp"
#include <iostream>
#include <stdexcept>

namespace j=practical_local::joint;
namespace {
unsigned checks{};
void check(bool condition,const char* reason){++checks;if(!condition)throw std::runtime_error(reason);}
j::Bundle sample(uint64_t sequence,uint64_t end,uint32_t exposure_us=20000){
    j::Bundle b;b.sequence=sequence;b.exposure_end_us=end;
    b.mean[j::Range]=.27;b.mean[j::SonarZ]=b.mean[j::CameraZ]=.1;
    b.mean[j::ScaleX]=b.mean[j::ScaleY]=1;b.mean[j::FlowX]=.08/.27;b.mean[j::FlowY]=.04/.27;
    b.segment_count=exposure_us==40000?16:4;
    for(size_t i=0;i<b.segment_count;++i)b.segments[i].duration_us=exposure_us/static_cast<uint32_t>(b.segment_count);
    const j::InputVector sd{.005,.005,.005,.008,.01,.01,.01,.01,.02,.02,.005,.005,.001,.001,.001,.001,.001,.001};
    for(size_t i=0;i<j::kInputs;++i)b.covariance[i][i]=sd[i]*sd[i];
    return b;
}
void silentGap(){
    j::Estimator estimator({.0036,.01,.01});
    for(uint64_t i=1;i<=3;++i){
        const auto end=1000000+i*20000;
        const auto result=estimator.update(sample(i,end),end+1000,end-20000);
        check(result.available==(i==3),"gap setup startup");
    }
    check(!estimator.snapshot(1500000).available,"silent gap retained a fresh view");
    for(uint64_t i=0;i<3;++i){
        const uint64_t end=1600000+i*20000;
        const auto resumed=estimator.update(sample(4+i,end),end+1000,end-20000);
        check(resumed.available==(i==2),"silent gap recovery did not require three new bundles");
    }
}
void exposureAge(){
    j::Estimator estimator({.0036,.01,.01});
    const auto bundle=sample(1,1000000,20000);
    const auto shortened=estimator.update(bundle,1001000,990000);
    check(!shortened.available&&std::string(shortened.reason)=="exposure_age_not_preserved",
          "exposure midpoint was allowed to renew its older supporting history");
}
double continuousAvailability(uint32_t exposure,uint64_t period=20000,uint64_t delivery=1000){
    j::Estimator estimator({.0036,.01,.01});
    unsigned available=0,total=0;
    for(uint64_t i=1;i<=20;++i){
        const uint64_t end=2000000+i*period;
        estimator.update(sample(i,end,exposure),end+delivery,end-exposure);
        if(i<4)continue;
        // Midpoints of 500 us bins, covering the WHOLE inter-packet interval.
        for(uint64_t delay=delivery+250;delay<delivery+period;delay+=500){
            ++total;
            const auto view=estimator.snapshot(end+delay);
            if(view.available)++available;
            check(!view.control_authority&&!view.uncertainty_qualified,"boundary view gained authority");
        }
    }
    return double(available)/total;
}
}
int main(){
    try{
        silentGap();
        exposureAge();
        const auto normal=continuousAvailability(20000),long_exposure=continuousAvailability(40000);
        const auto exposed_holdout_profile=continuousAvailability(30000,25000,2500);
        check(normal>=.95,"20 ms source profile misses continuous availability");
        // An honest known limitation, not a second nominal availability pass.
        check(long_exposure<.95,"long-exposure limitation unexpectedly absent; review assumptions");
        check(exposed_holdout_profile<.95,"packet-scored held-out profile unexpectedly continuously qualified");
        std::cout<<"{\"role\":\"continuous_time_boundary_regression\",\"nominal_20ms_exposure_availability\":"<<normal
                 <<",\"long_40ms_exposure_availability\":"<<long_exposure
                 <<",\"exposed_heldout_30ms_at_40Hz_availability\":"<<exposed_holdout_profile
                 <<",\"long_exposure_nominal_gate_passed\":false,\"software_admission_passed\":false,\"checks\":"<<checks<<"}\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
