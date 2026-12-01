// Separate continuous-session DEVELOPMENT screen. No evaluation seeds, live
// inputs, estimator selection or control authority. Can build standalone while
// the separately frozen qualification source closure remains unchanged.
#include "support/native_qualification_adapter.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <string_view>
#include <vector>

namespace f=native_qualification;namespace n=practical_native;
namespace {
bool contains(n::NativeEnclosure x,double value){return x.lower<=value&&value<=x.upper;}
double error(n::NativeEnclosure x,double value){return std::max(std::abs(x.lower-value),std::abs(x.upper-value));}
double rms(const std::vector<double>& x){return std::sqrt(std::inner_product(x.begin(),x.end(),x.begin(),0.)/double(x.size()));}
double p95(std::vector<double> x){std::sort(x.begin(),x.end());return x[(95*x.size()+99)/100-1];}
}
int main(int argc,char** argv){try{
    const bool long_run=argc==2&&std::string_view(argv[1])=="--long";
    if(argc!=1&&!long_run)throw std::invalid_argument("use no arguments for self-test or --long for 600 s event-time replay");
    const unsigned cycles=long_run?60000:100;
    const f::Scenario scenario(101,true,true,true);const auto model=f::candidate(true,true);
    if(model.schedule!=n::NativeEvaluationSchedule::AnalysisTickAndFlow)throw std::runtime_error("new schedule not selected by expanded candidate");
    n::NativeEstimatorPipeline pipeline(model);std::vector<uint64_t> acquisition(cycles+1),costs;
    std::vector<double> height_error,flow_error;uint64_t count=0,admitted=0,height_ready=0,vertical_ready=0,flow_ready=0,outside=0;
    size_t max_boundaries=0,max_accelerations=0,max_heights=0;uint64_t cost=0;
    for(const auto& event:f::events(scenario,cycles)){
        n::async::Input input;input.epoch=model.descriptor.source_epoch;input.kind=event.query?n::async::Kind::Tick:n::async::Kind::Evidence;
        if(!event.query){input.sample=f::measurement(scenario,event,model);++admitted;if(event.role==3)acquisition.at(event.sequence)=event.actual_end;}
        const auto start=std::chrono::steady_clock::now();const auto view=pipeline.process(input,event.arrival,event.arrival);
        cost+=uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-start).count());
        if(!event.query)continue;
        ++count;costs.push_back(cost);cost=0;
        const auto truth=scenario.truth(double(event.arrival-model.vertical.initial.time_us)/1e6);
        if(view.height.available){++height_ready;const auto span=f::heightExtrema(scenario,view.height.earliest_us,view.height.latest_us);
            outside+=!contains(view.height.height_m,span[0])||!contains(view.height.height_m,span[1]);}
        if(view.vertical.available){++vertical_ready;height_error.push_back(error(view.vertical.state[0],truth.height));
            outside+=!contains(view.vertical.state[0],truth.height)||!contains(view.vertical.state[1],truth.velocity[2]);
            if(view.vertical.time_us!=event.arrival)throw std::runtime_error("analysis state timestamp relabelled");}
        if(event.sequence%2==0&&view.flow.available){++flow_ready;
            if(view.flow_sequence!=event.sequence||!acquisition.at(view.flow_sequence))throw std::runtime_error("new exposure replaced with older or unarrived flow");
            const double end=double(acquisition[view.flow_sequence]-model.vertical.initial.time_us)/1e6;const auto mean=scenario.meanVelocity(end-.02,end);
            outside+=!contains(view.flow.enclosure[1],mean[0])||!contains(view.flow.enclosure[2],mean[1]);
            flow_error.push_back(std::hypot(error(view.flow.enclosure[1],mean[0]),error(view.flow.enclosure[2],mean[1])));}
        max_boundaries=std::max(max_boundaries,view.vertical.replay_boundaries);
        max_accelerations=std::max(max_accelerations,view.vertical.retained_accelerations);max_heights=std::max(max_heights,view.vertical.retained_heights);
    }
    if(height_error.empty()||flow_error.empty())throw std::runtime_error("continuous session lost every output");
    std::sort(costs.begin(),costs.end());const auto p99=costs[(99*costs.size()+99)/100-1];
    const auto hr=rms(height_error),hp=p95(height_error),fr=rms(flow_error),fp=p95(flow_error);
    if(!std::isfinite(hr)||!std::isfinite(hp)||!std::isfinite(fr)||!std::isfinite(fp))throw std::runtime_error("non-finite long-session metric");
    const bool pass=count==cycles&&admitted==2*uint64_t(cycles)+cycles/2+cycles/10+1&&height_ready*100>=uint64_t(cycles)*95&&
        vertical_ready*100>=uint64_t(cycles)*95&&flow_ready*100>=uint64_t(cycles/2)*95&&outside==0&&max_boundaries<=64&&max_accelerations<=32&&max_heights<=32&&
        hr<=.01&&hp<=.02&&fr<=.03&&fp<=.06&&p99<=50000000;
    std::cout<<std::setprecision(17)<<"{\"scope\":\"native_scheduled_long_development\",\"seed\":101,\"regime\":3,\"cycles\":"<<cycles<<",\"event_time_s\":"<<cycles/100
        <<",\"input_records\":"<<admitted<<",\"height_ready\":"<<height_ready<<",\"vertical_ready\":"<<vertical_ready<<",\"flow_ready\":"<<flow_ready
        <<",\"truth_outside\":"<<outside<<",\"height_error_upper_rms_m\":"<<hr<<",\"height_error_upper_p95_m\":"<<hp
        <<",\"flow_error_upper_rms_mps\":"<<fr<<",\"flow_error_upper_p95_mps\":"<<fp<<",\"cycle_processing_p99_ns\":"<<p99
        <<",\"max_boundaries\":"<<max_boundaries<<",\"max_acceleration_proofs\":"<<max_accelerations<<",\"max_height_proofs\":"<<max_heights
        <<",\"pass\":"<<(pass?"true":"false")<<",\"qualification_trials\":0,\"conditional_software_set_qualified\":false,\"native_qualified\":false,\"uncertainty_qualified\":false,\"control_authority\":false}\n";
    return pass?0:1;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
