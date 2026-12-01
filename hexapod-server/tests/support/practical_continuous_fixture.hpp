#pragma once
#include "observation/practical_v1/practical_body_flow_worker.hpp"
#include "practical_joint_motion_fixture.hpp"
#include <chrono>
#include <stdexcept>

namespace practical_continuous {
namespace a=practical_observation_v1::body_flow::async;
namespace m=practical_observation_v1::multirate;
namespace s=practical_local::joint::synthetic;
namespace j=practical_local::joint;
inline void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct Result {
    uint64_t queries{},available{},events{},authority_leaks{};
    double h_squared{},v_squared{},max_h{},max_v{};
    std::array<uint64_t,3> recovered_us{};
    std::array<bool,3> unavailable_checks{};
    double final_height_error_m{};
    bool final_available{};
};
// Independent existing renderer supplies sensor observations, not an estimator
// truth callback. A run has one uninterrupted epoch except the named fault.
// No region calibration/95% coverage is attached beyond the six-second scope.
template<class Sink=std::nullptr_t>
inline Result run(unsigned regime,unsigned seconds,bool faults=false,double range_offset=0,Sink sink=nullptr,unsigned imu_period_ms=10,unsigned imu_phase_ms=0){
    require(imu_period_ms>0&&imu_period_ms<=50&&imu_phase_ms<imu_period_ms,"invalid software IMU cadence/phase");
    s::Parameters parameters;parameters.segments_straight=parameters.segments_other=4;
    if(range_offset)parameters.height_amplitude_m=0;
    const auto first=s::packet(0,regime,parameters);a::Model model;
    model.camera_x=first.camera_x;model.camera_y=first.camera_y;
    uint64_t clock_us=1001000,epoch=1;server_shadow::WorkerClock clock{&clock_us,[](void* p)noexcept{return *static_cast<uint64_t*>(p);}};
    a::Processor processor(model,clock);a::Payload cached{};Result result;
    uint64_t acc_sequence=0,range_sequence=0,flow_sequence=0;
    const auto process=[&](const a::Input& input){const auto out=processor.process(input,clock_us,{});
        require(out.accepted&&out.computed,"continuous nominal input rejected");cached=out.value;++result.events;
        if constexpr(!std::is_same_v<Sink,std::nullptr_t>)sink(input,clock_us,cached);};
    for(uint64_t tick=0;tick<=uint64_t(seconds)*1000;++tick){
        const uint64_t acquired=1000000+tick*1000;clock_us=acquired+1000;
        if(faults&&tick==20000){epoch=2;acc_sequence=range_sequence=flow_sequence=0;}
        if(tick==0||tick%imu_period_ms==imu_phase_ms){const double time=double(tick)*.001,w=6.2831853071795864769*parameters.height_hz;
            a::Input input;input.height={m::Kind::Acceleration,++acc_sequence,epoch,acquired,
                -parameters.height_amplitude_m*w*w*std::sin(w*time)};process(input);
        }
        if(tick%100==0&&!(faults&&tick>=15000&&tick<15300)){a::Input input;
            input.height={m::Kind::Range,++range_sequence,epoch,acquired,s::truth(double(tick)*.001,regime,parameters).h+range_offset};process(input);}
        if(tick&&tick%20==0&&!(faults&&tick>=10000&&tick<10250)){
            const auto raw=s::packet(tick/20-1,regime,parameters);a::Input input;input.kind=a::Kind::FlowExposure;
            auto& f=input.flow;f.sequence=++flow_sequence;f.epoch=epoch;f.exposure_end_us=acquired;f.count=4;
            f.image={raw.mean[j::FlowX],raw.mean[j::FlowY]};
            const auto middle=s::truth(double(tick-10)*.001,regime,parameters);
            for(size_t q=0;q<4;++q){const uint64_t mid=acquired-20000+q*5000+2500;
                const auto truth=s::truth(double(mid-1000000)*1e-6,regime,parameters);auto& c=f.segments[q];
                c.mean={truth.r,truth.p,truth.yaw-middle.yaw,truth.gyro[0],truth.gyro[1],truth.gyro[2]};
                c.oldest_input_us=mid-2000;c.duration_us=5000;}
            process(input);
        }
        const bool available=cached.available&&cached.oldest_fast_us&&cached.oldest_range_us&&
            clock_us>=cached.oldest_fast_us&&clock_us>=cached.oldest_range_us&&
            clock_us-cached.oldest_fast_us<=50000&&clock_us-cached.oldest_range_us<=150000;
        result.authority_leaks+=cached.control_authority||cached.uncertainty_qualified;
        if(faults){
            for(size_t i=0;i<3;++i){constexpr std::array<uint64_t,3> probes{10100,15200,20050},ends{10250,15300,20000};
                if(tick==probes[i])result.unavailable_checks[i]=!available;
                // For epoch recovery, the first 50ms must remain unavailable.
                if(tick>=(i==2?20050:ends[i])&&available&&!result.recovered_us[i])result.recovered_us[i]=(tick-ends[i])*1000;}
        }
        if(tick<400)continue;++result.queries;
        if(!available)continue;++result.available;
        for(double x:cached.mean)require(std::isfinite(x),"non-finite continuous point");
        for(const auto& row:cached.covariance)for(double x:row)require(std::isfinite(x),"non-finite continuous covariance");
        const auto truth=s::truth(double(cached.time_us-1000000)*1e-6,regime,parameters);
        const double cy=std::cos(truth.yaw),sy=std::sin(truth.yaw);
        const double dh=cached.mean[0]-truth.h,dx=cached.mean[1]-cy*truth.velocity[0]-sy*truth.velocity[1],
            dy=cached.mean[2]+sy*truth.velocity[0]-cy*truth.velocity[1];
        result.h_squared+=dh*dh;result.v_squared+=dx*dx+dy*dy;
        result.max_h=std::max(result.max_h,std::abs(dh));result.max_v=std::max(result.max_v,std::hypot(dx,dy));
        result.final_height_error_m=dh;result.final_available=available;
    }
    require(!result.authority_leaks,"continuous test leaked qualification/authority");
    return result;
}
inline bool accurate(const Result& r){return r.available&&std::sqrt(r.h_squared/r.available)<=.01&&r.max_h<=.02&&
    std::sqrt(r.v_squared/r.available)<=.03&&r.max_v<=.06;}
static_assert(m::Estimator::kCapacity==16&&sizeof(a::Processor)<=20480);
} // namespace practical_continuous
