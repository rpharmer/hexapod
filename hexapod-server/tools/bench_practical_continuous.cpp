#include "support/practical_continuous_fixture.hpp"
#include <iostream>

namespace c=practical_continuous;
int main(int argc,char** argv){
    if(argc!=2||(std::string_view(argv[1])!="--self-test"&&std::string_view(argv[1])!="--long-run"&&std::string_view(argv[1])!="--cadence-screen"&&std::string_view(argv[1])!="--phase-screen")){
        std::cerr<<"Explicit software functional run required; no hardware/native admission or coverage scoring.\n";return 2;}
    try{
        if(std::string_view(argv[1])=="--phase-screen"){
            for(const auto& [period,phase]:std::array<std::pair<unsigned,unsigned>,3>{{{10,3},{10,9},{20,3}}}){
                const auto r=c::run(0,10,false,0,nullptr,period,phase);const double availability=double(r.available)/r.queries;
                const bool supported=availability>=.99;c::require(c::accurate(r),"phase screen point accuracy failed");
                c::require(period==20?!supported:supported,"phase characterization changed; inspect without loosening bounds");
                std::cout<<"{\"role\":\"native_phase_software_characterization\",\"imu_period_ms\":"<<period<<",\"imu_phase_ms\":"<<phase
                    <<",\"duration_s\":10,\"queries\":"<<r.queries<<",\"available_queries\":"<<r.available<<",\"availability\":"<<availability
                    <<",\"availability_gate\":0.99,\"availability_gate_passed\":"<<(supported?"true":"false")
                    <<",\"height_rmse_m\":"<<std::sqrt(r.h_squared/r.available)<<",\"velocity_rmse_mps\":"<<std::sqrt(r.v_squared/r.available)
                    <<",\"native_qualified\":false,\"control_authority\":false}\n";
            }return 0;
        }
        if(std::string_view(argv[1])=="--cadence-screen"){
            for(unsigned period:{10U,20U,40U}){const auto r=c::run(0,10,false,0,nullptr,period);const double availability=double(r.available)/r.queries;
                const bool supported=availability>=.99;
                c::require(c::accurate(r),"cadence screen point error failed");
                c::require(period==40?!supported:supported,"cadence characterization changed; inspect without loosening bounds");
                std::cout<<"{\"role\":\"native_rate_software_characterization\",\"imu_period_ms\":"<<period<<",\"duration_s\":10"
                    <<",\"queries\":"<<r.queries<<",\"available_queries\":"<<r.available<<",\"availability\":"<<availability
                    <<",\"availability_gate\":0.99,\"availability_gate_passed\":"<<(supported?"true":"false")
                    <<",\"height_rmse_m\":"<<std::sqrt(r.h_squared/r.available)<<",\"velocity_rmse_mps\":"<<std::sqrt(r.v_squared/r.available)
                    <<",\"native_qualified\":false,\"control_authority\":false}\n";
            }return 0;
        }
        const bool long_run=std::string_view(argv[1])=="--long-run";
        for(unsigned profile=0;profile<3;++profile){const unsigned duration=long_run?600:8;const auto r=c::run(profile,duration);
            const double availability=double(r.available)/r.queries;
            const bool pass=c::accurate(r)&&availability>=.99;
            std::cout<<"{\"role\":\"continuous_functional_profile\",\"profile\":"<<profile<<",\"duration_s\":"<<duration
                <<",\"events\":"<<r.events<<",\"queries\":"<<r.queries<<",\"available_queries\":"<<r.available
                <<",\"availability\":"<<availability<<",\"height_rmse_m\":"<<std::sqrt(r.h_squared/r.available)
                <<",\"height_max_error_m\":"<<r.max_h<<",\"velocity_rmse_mps\":"<<std::sqrt(r.v_squared/r.available)
                <<",\"velocity_max_error_mps\":"<<r.max_v<<",\"processor_bytes\":"<<sizeof(c::a::Processor)
                <<",\"gates_passed\":"<<(pass?"true":"false")<<",\"uncertainty_qualified\":false,\"control_authority\":false}\n";
            c::require(pass,"continuous functional accuracy/availability gate failed");
        }
        const auto fault=c::run(0,25,true);
        for(size_t i=0;i<3;++i)c::require(fault.unavailable_checks[i]&&fault.recovered_us[i]&&fault.recovered_us[i]<=600000,"continuous stale/recovery gate failed");
        c::require(c::accurate(fault),"continuous fault recovery accuracy failed");
        const auto negative=c::run(0,10,false,.035);
        c::require(negative.final_available&&negative.final_height_error_m>=.025,"range-bias limitation was silently corrected/hidden");
        std::cout<<"{\"role\":\"continuous_functional_faults_and_limit\",\"unavailable_probes_passed\":true,\"recovery_us\":["
            <<fault.recovered_us[0]<<','<<fault.recovered_us[1]<<','<<fault.recovered_us[2]
            <<"],\"persistent_range_bias_followed_m\":"<<negative.final_height_error_m
            <<",\"gates_passed\":true,\"statistical_coverage_scored\":false,\"native_qualified\":false,\"control_authority\":false}\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
