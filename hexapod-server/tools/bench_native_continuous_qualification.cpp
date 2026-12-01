#include "support/native_qualification_adapter.hpp"
#include <charconv>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <string_view>

namespace f=native_qualification;namespace n=practical_native;
namespace {
uint64_t number(std::string_view text){uint64_t v{};auto [ptr,ec]=std::from_chars(text.data(),text.data()+text.size(),v);if(ec!=std::errc{}||ptr!=text.data()+text.size())throw std::invalid_argument("invalid unsigned argument");return v;}
void interval(n::NativeEnclosure x){if(!std::isfinite(x.lower)||!std::isfinite(x.upper)||x.lower>x.upper)throw std::runtime_error("non-finite output enclosure");std::cout<<'['<<x.lower<<','<<x.upper<<']';}
template<size_t N>std::string hex(const std::array<uint8_t,N>& bytes){std::string text;for(auto b:bytes){text+="0123456789abcdef"[b>>4];text+="0123456789abcdef"[b&15];}return text;}
}
int main(int argc,char** argv){try{
    uint64_t seed=0,regime=0,cycles=600;bool development=false,simultaneous=false,expanded=false,trace=false,evaluation=false;
    for(int k=1;k<argc;++k){const std::string_view a=argv[k];if(a=="--development")development=true;else if(a=="--simultaneous")simultaneous=true;
        else if(a=="--expanded")expanded=trace=true;else if(a=="--trace")trace=true;else if(a=="--frozen-evaluation")evaluation=true;
        else if((a=="--seed"||a=="--regime"||a=="--cycles")&&k+1<argc){const auto v=number(argv[++k]);if(a=="--seed")seed=v;else if(a=="--regime")regime=v;else cycles=v;}
        else throw std::invalid_argument("use --development --seed N --regime 0..3 [--cycles 1..600] [--simultaneous]");}
    if(development==evaluation||!seed||regime>3||!cycles||cycles>600||(evaluation&&(!expanded||simultaneous||cycles!=600||seed<1000000000000ULL)))throw std::invalid_argument("explicit development or frozen expanded evaluation required");
    const f::Scenario scenario(seed,regime%2,regime>=2,expanded);const auto m=f::candidate(scenario.wide,expanded);n::NativeEstimatorPipeline estimator(m);
    const auto schedule=f::events(scenario,unsigned(cycles),simultaneous);std::vector<uint64_t> flow_end(cycles+1);uint64_t cost=0,event_count=0;
    std::map<std::pair<unsigned,uint64_t>,uint64_t> source_ids;
    std::cout<<std::setprecision(17)<<"{\"type\":\"header\",\"schema_version\":"<<(trace?2:1)<<",\"scope\":\""<<(evaluation?"independent_generator_evaluation":"independent_generator_development")<<"\",\"seed\":"<<seed<<",\"regime\":"<<regime<<",\"cycles\":"<<cycles<<",\"simultaneous\":"<<(simultaneous?"true":"false")<<",\"qualification_trials\":"<<(evaluation?1:0)<<",\"control_authority\":false";
    if(trace){std::cout<<",\"expanded\":"<<(expanded?"true":"false")<<",\"query_offset_us\":"<<(simultaneous?0:(expanded?9000:5000))
        <<",\"output_frame\":\"reviewed_local_gravity_aligned\",\"profile_revision\":"<<m.descriptor.profile_revision<<",\"source_epoch\":"<<m.descriptor.source_epoch<<",\"clock_domain\":\""<<hex(m.descriptor.clock_domain)<<"\",\"streams\":[";
        for(unsigned k=0;k<4;++k)std::cout<<(k?",":"")<<'"'<<hex(m.descriptor.streams[k])<<'"';
        std::cout<<"],\"models\":[\""<<hex(m.geometry.evidence.artifact_sha256)<<"\",\""<<hex(m.temporal.evidence.artifact_sha256)<<"\",\""<<hex(m.inertial.evidence.artifact_sha256)<<"\",\""<<hex(m.vertical.provider_evidence.artifact_sha256)<<"\"]";}
    std::cout<<"}\n";
    for(const auto& e:schedule){n::async::Input input;input.epoch=m.descriptor.source_epoch;input.kind=e.query?n::async::Kind::Tick:n::async::Kind::Evidence;
        if(!e.query){input.sample=f::measurement(scenario,e,m);if(e.role==3)flow_end.at(e.sequence)=e.actual_end;
            source_ids[{unsigned(e.role),input.sample.timing.earliest_end_us}]=e.sequence;
            if(trace){const auto& t=input.sample.timing;std::cout<<"{\"type\":\"input\",\"arrival_us\":"<<e.arrival<<",\"original_host_us\":"<<e.arrival<<",\"role\":"<<e.role<<",\"sequence\":"<<t.sequence<<",\"clock_domain\":\""<<hex(t.clock_domain)<<"\",\"stream\":\""<<hex(t.stream)<<"\",\"earliest_us\":"<<t.earliest_end_us<<",\"latest_us\":"<<t.latest_end_us<<",\"actual_end_us\":"<<e.actual_end<<",\"integration_us\":"<<t.integration_us<<",\"quality\":"<<unsigned(input.sample.quality)<<",\"values\":[";
                const unsigned count=std::array<unsigned,4>{1,6,4,2}.at(e.role);for(unsigned j=0;j<count;++j)std::cout<<(j?",":"")<<input.sample.values[j];std::cout<<"]}\n";}}
        const auto start=std::chrono::steady_clock::now();const auto out=estimator.process(input,e.arrival,e.arrival);++event_count;
        cost+=uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-start).count());
        if(!e.query)continue;
        const auto truth=scenario.truth(double(e.arrival-m.vertical.initial.time_us)/1e6);
        std::cout<<"{\"type\":\"query\",\"sequence\":"<<e.sequence<<",\"time_us\":"<<e.arrival<<",\"height\":";
        if(out.height.available){interval(out.height.height_m);const auto range=f::heightExtrema(scenario,out.height.earliest_us,out.height.latest_us);
            std::cout<<",\"height_truth\":["<<range[0]<<','<<range[1]<<"],\"height_time_us\":["<<out.height.earliest_us<<','<<out.height.latest_us<<']';}
        else std::cout<<"null,\"height_truth\":null,\"height_time_us\":null";
        std::cout<<",\"vertical\":";if(out.vertical.available){std::cout<<'[';interval(out.vertical.state[0]);std::cout<<',';interval(out.vertical.state[1]);std::cout<<']';}else std::cout<<"null";
        std::cout<<",\"vertical_truth\":["<<truth.height<<','<<truth.velocity[2]<<"],\"vertical_status\":"<<unsigned(out.vertical.status)<<",\"flow_query\":"<<(e.sequence%2==0?"true":"false")<<",\"flow\":";
        if(e.sequence%2==0&&out.flow.available){const auto acquired=flow_end.at(out.flow_sequence);if(!acquired)throw std::runtime_error("flow identity has no forward truth");
            const double end=double(acquired-m.vertical.initial.time_us)/1e6;const auto mean=scenario.meanVelocity(end-.02,end);
            std::cout<<'[';interval(out.flow.enclosure[1]);std::cout<<',';interval(out.flow.enclosure[2]);std::cout<<"],\"flow_truth\":["<<mean[0]<<','<<mean[1]<<"],\"flow_sequence\":"<<out.flow_sequence
                <<",\"flow_actual_end_us\":"<<acquired<<",\"flow_exposure_us\":["<<out.flow.exposure_earliest_start_us<<','<<out.flow.exposure_latest_end_us<<']';}
        else std::cout<<"null,\"flow_truth\":null,\"flow_sequence\":null,\"flow_actual_end_us\":null,\"flow_exposure_us\":null";
        std::cout<<",\"flow_status\":"<<unsigned(out.flow.error)<<",\"oldest_fast_us\":"<<out.flow.oldest_fast_us<<",\"oldest_range_us\":"<<out.flow.oldest_range_us
            <<",\"vertical_time_us\":"<<out.vertical.time_us<<",\"vertical_raw_us\":"<<out.vertical.latest_raw_us<<",\"vertical_attitude_us\":"<<out.vertical.latest_attitude_us<<",\"vertical_range_us\":"<<out.vertical.latest_range_us
            <<",\"proof_counts\":["<<out.vertical.retained_accelerations<<','<<out.vertical.retained_heights<<"],\"replay_boundaries\":"<<out.vertical.replay_boundaries<<",\"processing_ns\":"<<cost;
        if(trace){std::cout<<",\"source_keys\":{\"height\":";
            if(out.height.available)std::cout<<'['<<out.height.evidence[0].sequence<<','<<out.height.evidence[1].sequence<<']';else std::cout<<"null";
            std::cout<<",\"vertical\":";if(out.vertical.available)std::cout<<'['<<source_ids.at({1,out.vertical.latest_raw_us})<<','<<source_ids.at({2,out.vertical.latest_attitude_us})<<','<<source_ids.at({0,out.vertical.latest_range_us})<<']';else std::cout<<"null";
            std::cout<<",\"flow\":";if(e.sequence%2==0&&out.flow.available){std::cout<<'[';for(unsigned j=0;j<4;++j)std::cout<<(j?",":"")<<out.flow.evidence[j].sequence;std::cout<<']';}else std::cout<<"null";
            std::cout<<'}';}
        std::cout<<"}\n";cost=0;
    }
    std::cout<<"{\"type\":\"complete\",\"queries\":"<<cycles<<",\"events\":"<<event_count<<",\"qualification_trials\":"<<(evaluation?1:0)<<",\"control_authority\":false}\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
