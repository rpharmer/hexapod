#include "support/native_continuous_motion_fixture.hpp"
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace n=practical_native;namespace f=native_motion_test;
namespace {
unsigned checks{};void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
bool contains(n::NativeEnclosure x,double v){return x.lower<=v&&v<=x.upper;}
double errorUpper(n::NativeEnclosure x,double v){return std::max(std::abs(x.lower-v),std::abs(x.upper-v));}
void profile(const char* name,bool wide=false,bool exact=false,unsigned raw_period=1,double bad_flow=0,uint64_t cycles=240){
    const auto m=f::model(wide);n::NativeEstimatorPipeline pipeline(m);std::vector<uint64_t> costs;std::vector<double> herror,verror;
    size_t height_ready{},vertical_ready{},flow_ready{},flow_outside{},flow_queries{};std::array<double,3> widths{};
    n::NativeEstimatorView out;
    for(uint64_t cycle=1;cycle<=cycles;++cycle){const uint64_t now=990000+cycle*10000;const double time=double(now-m.vertical.initial.time_us)/1000000.;
        const auto start=std::chrono::steady_clock::now();
        for(size_t role=0;role<4;++role){if(role==0&&cycle!=1&&cycle%10)continue;
            if((role==1||role==2)&&cycle!=1&&cycle%raw_period)continue;
            if(role==3&&cycle%2)continue;
            out=pipeline.process({f::measurement(role,cycle,now,m,exact,bad_flow),m.descriptor.source_epoch},now,now);}
        // A tick covers cycles with no new channel and cannot renew its source.
        out=pipeline.process({{},m.descriptor.source_epoch,n::async::Kind::Tick},now,now);
        costs.push_back(uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-start).count()));
        if(out.height.available)++height_ready;
        if(out.vertical.available){++vertical_ready;const auto truth=f::truth(time);
            check(contains(out.vertical.state[0],truth.height)&&contains(out.vertical.state[1],truth.velocity[2]),"continuous native vertical truth escaped enclosure");
            herror.push_back(errorUpper(out.vertical.state[0],truth.height));}
        if(cycle%2==0){++flow_queries;if(out.flow.available){++flow_ready;const auto truth=f::exposureMeanVelocity(time);
            const bool inside=contains(out.flow.enclosure[1],truth[0])&&contains(out.flow.enclosure[2],truth[1]);
            if(!inside)++flow_outside;
            if(!bad_flow)check(inside,"admitted combined-motion flow escaped enclosure");
            verror.push_back(std::hypot(errorUpper(out.flow.enclosure[1],truth[0]),errorUpper(out.flow.enclosure[2],truth[1])));
            for(size_t k=0;k<3;++k)widths[k]=std::max(widths[k],out.flow.enclosure[k].upper-out.flow.enclosure[k].lower);}}
    }
    std::sort(costs.begin(),costs.end());std::sort(herror.begin(),herror.end());std::sort(verror.begin(),verror.end());
    const auto rmse=[](const std::vector<double>& values){double sum=0;for(double x:values)sum+=x*x;return values.empty()?0:std::sqrt(sum/values.size());};
    std::cout<<"{\"scope\":\"native_development_not_qualification\",\"profile\":\""<<name<<"\",\"cycles\":"<<cycles<<",\"height_ready\":"<<height_ready
        <<",\"vertical_ready\":"<<vertical_ready<<",\"flow_queries\":"<<flow_queries<<",\"flow_ready\":"<<flow_ready
        <<",\"truth_outside_flow\":"<<flow_outside<<",\"maximum_full_width\":["<<widths[0]<<','<<widths[1]<<','<<widths[2]
        <<"],\"height_error_bound_rms_m\":"<<rmse(herror)<<",\"velocity_error_bound_rms_mps\":"<<rmse(verror)
        <<",\"height_error_bound_p95_m\":"<<(herror.empty()?0:herror[herror.size()*95/100-1])
        <<",\"velocity_error_bound_p95_mps\":"<<(verror.empty()?0:verror[verror.size()*95/100-1])
        <<",\"cycle_p99_ns\":"<<costs[costs.size()*99/100-1]<<",\"cycle_max_ns\":"<<costs.back()<<",\"raw_period_cycles\":"<<raw_period
        <<",\"exact_timing_software_oracle\":"<<(exact?"true":"false")<<",\"outside_contract_flow_bias_mps\":"<<bad_flow
        <<",\"native_qualified\":false,\"control_authority\":false}\n";
    check(height_ready==cycles&&vertical_ready>cycles*5/6&&flow_ready>cycles*5/12,"development path withheld most nominal outputs");
    if(bad_flow)check(flow_outside>0&&!out.flow.native_qualified&&!out.control_authority,"outside-contract bias was not retained as a known unqualified failure");
}
}
int main(){try{profile("combined_100hz");profile("combined_wider_bounds",true);profile("combined_25hz_diagnostic",false,false,4);
    profile("exact_timing_software_oracle",false,true);profile("unmodelled_flow_bias_outside_contract",false,false,1,.05);
    profile("combined_reversal_100hz",false,false,1,0,600);profile("combined_reversal_wider_bounds",true,false,1,0,600);
    std::cout<<"native_development checks="<<checks<<" no_confidence_claim=true control_authority=false\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
