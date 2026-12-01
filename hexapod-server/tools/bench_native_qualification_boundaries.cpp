#include "support/native_qualification_adapter.hpp"
#include <iomanip>
#include <iostream>
#include <numeric>
#include <string_view>
#include <vector>

namespace f=native_qualification;namespace n=practical_native;
namespace {
double rms(const std::vector<double>& x){return std::sqrt(std::inner_product(x.begin(),x.end(),x.begin(),0.)/double(x.size()));}
double p95(std::vector<double> x){std::sort(x.begin(),x.end());return x[(95*x.size()+99)/100-1];}
bool contains(n::NativeEnclosure x,double truth){return x.lower<=truth&&truth<=x.upper;}
double error(n::NativeEnclosure x,double truth){return std::max(std::abs(x.lower-truth),std::abs(x.upper-truth));}
}
int main(int argc,char** argv){try{
    if(argc!=2||std::string_view(argv[1])!="--development")throw std::invalid_argument("explicit --development required; never qualification");
    bool all=true;unsigned cases=0;
    std::cout<<std::setprecision(17)<<"{\"scope\":\"native_boundary_development\",\"qualification_trials\":0,\"control_authority\":false,\"cases\":[";
    for(uint64_t seed:{202ULL,1001ULL,1023ULL})for(unsigned regime:{1U,3U})for(int range_sign:{-1,1})for(int attitude_sign:{-1,1}){
        f::Scenario scenario(seed,true,regime>=2,true);
        // Deterministic edges of the GENERATOR'S existing persistent-error
        // ranges. Candidate budgets, priors and gates remain unchanged.
        scenario.range_error=range_sign*.002;scenario.attitude_error=attitude_sign*.006;scenario.validate();
        const auto model=f::candidate(true,true);n::NativeEstimatorPipeline pipeline(model);
        std::vector<double> heights,flows;unsigned height_ready=0,vertical_ready=0,flow_ready=0,outside=0;std::array<uint64_t,601> acquired{};
        for(const auto& event:f::events(scenario,600)){
            n::async::Input input;input.epoch=model.descriptor.source_epoch;input.kind=event.query?n::async::Kind::Tick:n::async::Kind::Evidence;
            if(!event.query){input.sample=f::measurement(scenario,event,model);if(event.role==3)acquired.at(event.sequence)=event.actual_end;}
            const auto out=pipeline.process(input,event.arrival,event.arrival);if(!event.query)continue;
            const auto truth=scenario.truth(double(event.arrival-model.vertical.initial.time_us)/1e6);
            if(out.height.available){++height_ready;const auto span=f::heightExtrema(scenario,out.height.earliest_us,out.height.latest_us);
                outside+=!contains(out.height.height_m,span[0])||!contains(out.height.height_m,span[1]);}
            if(out.vertical.available){++vertical_ready;heights.push_back(error(out.vertical.state[0],truth.height));
                outside+=!contains(out.vertical.state[0],truth.height)||!contains(out.vertical.state[1],truth.velocity[2]);}
            if(event.sequence%2==0&&out.flow.available){++flow_ready;const double end=double(acquired.at(out.flow_sequence)-model.vertical.initial.time_us)/1e6;
                const auto mean=scenario.meanVelocity(end-.02,end);flows.push_back(std::hypot(error(out.flow.enclosure[1],mean[0]),error(out.flow.enclosure[2],mean[1])));
                outside+=!contains(out.flow.enclosure[1],mean[0])||!contains(out.flow.enclosure[2],mean[1]);}
        }
        if(heights.empty()||flows.empty())throw std::runtime_error("boundary case has no usable outputs");
        const double hr=rms(heights),hp=p95(heights),fr=rms(flows),fp=p95(flows);
        if(!std::isfinite(hr)||!std::isfinite(hp)||!std::isfinite(fr)||!std::isfinite(fp))throw std::runtime_error("non-finite boundary metrics");
        const bool pass=outside==0&&height_ready>=570&&vertical_ready>=570&&flow_ready>=285&&hr<=.01&&hp<=.02&&fr<=.03&&fp<=.06;all=all&&pass;
        std::cout<<(cases++?",":"")<<"{\"seed\":"<<seed<<",\"regime\":"<<regime<<",\"range_error_m\":"<<scenario.range_error<<",\"attitude_error_rad\":"<<scenario.attitude_error
            <<",\"height_ready\":"<<height_ready<<",\"vertical_ready\":"<<vertical_ready<<",\"flow_ready\":"<<flow_ready<<",\"truth_outside\":"<<outside
            <<",\"height_error_upper_rms_m\":"<<hr<<",\"height_error_upper_p95_m\":"<<hp<<",\"flow_error_upper_rms_mps\":"<<fr<<",\"flow_error_upper_p95_mps\":"<<fp<<",\"pass\":"<<(pass?"true":"false")<<'}'<<std::flush;
    }
    std::cout<<"],\"case_count\":"<<cases<<",\"pass\":"<<(all?"true":"false")<<",\"conditional_software_set_qualified\":false,\"native_qualified\":false,\"uncertainty_qualified\":false}\n";
    return all?0:1;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}}
