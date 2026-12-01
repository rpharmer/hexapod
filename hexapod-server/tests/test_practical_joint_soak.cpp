#include "support/practical_joint_estimator.hpp"
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <vector>

int main(){
    namespace j=practical_local::joint;
    try{
        j::Bundle b;
        b.segment_count=16;b.mean[j::Range]=.27;b.mean[j::SonarZ]=b.mean[j::CameraZ]=.1;
        b.mean[j::ScaleX]=b.mean[j::ScaleY]=1;b.mean[j::FlowX]=.08/.27;b.mean[j::FlowY]=.04/.27;
        const j::InputVector sd{.005,.005,.005,.008,.01,.01,.01,.01,.02,.02,.005,.005,.001,.001,.001,.001,.001,.001};
        for(size_t i=0;i<j::kInputs;++i)b.covariance[i][i]=sd[i]*sd[i];
        for(auto& segment:b.segments){
            segment.duration_us=2500;
            for(size_t i=0;i<8;++i)segment.covariance[i][i]=1e-6;
        }
        j::Estimator estimator({.0036,.01,.01});
        std::vector<uint64_t> timings;timings.reserve(30000);
        size_t peak_retained=0,peak_replays=0;unsigned unavailable=0;
        const auto begin=std::chrono::steady_clock::now();
        for(uint64_t i=0;i<30000;++i){
            b.sequence=i+1;b.exposure_end_us=1000000+i*20000;
            const auto start=std::chrono::steady_clock::now();
            const auto out=estimator.update(b,b.exposure_end_us+1000,b.exposure_end_us-40000);
            timings.push_back(static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-start).count()));
            peak_retained=std::max(peak_retained,out.retained);peak_replays=std::max(peak_replays,out.replay_count);
            if(i>=3&&!out.available)++unavailable;
            if(peak_retained>16||peak_replays>16||out.control_authority||out.uncertainty_qualified||
               !std::isfinite(out.mean[0])||std::abs(out.mean[0]-.17)>.01||
               std::hypot(out.mean[1]-.08,out.mean[2]+.04)>.03)
                throw std::runtime_error("joint maximum-exposure soak violated bounds, accuracy or authority");
        }
        if(unavailable)throw std::runtime_error("nominal accelerated soak lost availability");
        const double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
        std::sort(timings.begin(),timings.end());
        std::cout<<"{\"role\":\"accelerated_software_soak_not_wall_clock_or_pi_qualification\",\"updates\":30000,\"simulated_duration_s\":600,"
                 <<"\"segments_per_exposure\":16,\"elapsed_s\":"<<elapsed<<",\"update_p99_us\":"<<timings[29699]
                 <<",\"update_max_us\":"<<timings.back()<<",\"peak_retained\":"<<peak_retained<<",\"peak_replays\":"<<peak_replays
                 <<",\"estimator_fixed_storage_bytes\":"<<sizeof(j::Estimator)<<",\"unavailable_after_startup\":0,\"software_admission_passed\":false,\"control_authority\":false}\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
