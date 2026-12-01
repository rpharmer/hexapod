#pragma once
#include "practical_calibrated_output_adapter.hpp"
#include "practical_joint_motion_fixture.hpp"
#include <random>
#include <stdexcept>
#include <string_view>

namespace practical_local::tail::block {
namespace a=body_flow::async;
namespace m=multirate;
namespace s=joint::synthetic;
inline CalibrationContext context(){return {0x424c4f434b5631ULL,0x554c4dULL,1,true};}
inline uint64_t selectedTick(uint64_t seed){std::mt19937_64 rng(seed^0x7157494d45534c49ULL);return std::uniform_int_distribution<uint64_t>(400,6000)(rng);}
struct Delivery {a::Input input{};uint64_t host{};};
struct Session {
    s::Parameters settings{};a::Model model{};std::vector<Delivery> deliveries;
};
inline Session makeSession(unsigned regime,uint64_t seed){
    if(regime>2)throw std::runtime_error("unsupported noise/motion profile");
    Session out;auto& settings=out.settings;
    std::mt19937_64 parameters(seed^0x424c4f434b504152ULL),rng(seed);std::normal_distribution<double> normal;
    const auto p=[&](double lo,double hi){return lo+(hi-lo)*(double(parameters()>>11)+.5)*0x1p-53;};
    const auto unit=[&](){return (double(rng()>>11)+.5)*0x1p-53;};
    const auto draw=[&](){if(regime==0)return (unit()-.5)*std::sqrt(12.);
        if(regime==1){const double u=unit()-.5;return -std::copysign(1.,u)*std::log1p(-2*std::abs(u))/std::sqrt(2.);}
        return normal(rng)*(unit()<.05?std::sqrt(15.25):.5);};
    settings.height_center_m=p(.15,.195);settings.height_amplitude_m=p(.003,.007);settings.height_hz=p(.6,1.);
    settings.yaw_rate=p(.10,.24);settings.velocity_scale=p(.65,.95);settings.reversal_begin_s=p(1.2,1.8);settings.acceleration_m_s2=p(.3,.5);
    settings.camera_yaw=p(-.26,-.1);settings.segments_straight=settings.segments_other=4;
    const auto geometry=s::packet(0,regime,settings);out.model.camera_x=geometry.camera_x;out.model.camera_y=geometry.camera_y;
    const double range_bias=.007071067811865476*draw(),acceleration_bias=.05*draw();
    for(size_t i=0;i<2;++i)out.model.common_mean[body_flow::ScaleX+i]+=.005*draw();
    for(size_t i=0;i<3;++i)out.model.common_mean[body_flow::CameraX+i]+=.001*draw();
    std::array<double,6> persistent_context{};for(double& value:persistent_context)value=draw();
    for(uint64_t k=0;k<=600;++k){const uint64_t time=1000000+k*10000;const double seconds=double(k)*.01,w=6.2831853071795864769*settings.height_hz;
        a::Input imu;imu.height={m::Kind::Acceleration,k+1,1,time,-settings.height_amplitude_m*w*w*std::sin(w*seconds)+acceleration_bias+.1*draw()};
        out.deliveries.push_back({imu,time+1000+uint64_t(rng()%2001)});
        if(k%10==0){a::Input range;range.height={m::Kind::Range,k/10+1,1,time,s::truth(seconds,regime,settings).h+range_bias+.007071067811865476*draw()};
            out.deliveries.push_back({range,time+8000+uint64_t(rng()%4001)});}
    }
    for(uint64_t k=0;k<300;++k){const auto raw=s::packet(k,regime,settings);a::Input input;input.kind=a::Kind::FlowExposure;auto& flow=input.flow;
        flow.sequence=k+1;flow.epoch=1;flow.exposure_end_us=1000000+(k+1)*20000;flow.count=4;
        flow.image={raw.mean[joint::FlowX]+.02*draw(),raw.mean[joint::FlowY]+.02*draw()};
        const auto midpoint=s::truth(double(flow.exposure_end_us-1010000)*1e-6,regime,settings);
        for(size_t q=0;q<4;++q){const uint64_t time=flow.exposure_end_us-20000+q*5000+2500;
            const auto truth=s::truth(double(time-1000000)*1e-6,regime,settings);auto& c=flow.segments[q];
            c.mean={truth.r,truth.p,truth.yaw-midpoint.yaw,truth.gyro[0],truth.gyro[1],truth.gyro[2]};
            for(size_t i=0;i<6;++i){const double sd=i<2?.002:i==2?.003:.004;c.mean[i]+=sd*(std::sqrt(.7)*persistent_context[i]+std::sqrt(.3)*draw());}
            c.duration_us=5000;c.oldest_input_us=time-2000;
        }
        out.deliveries.push_back({input,flow.exposure_end_us+1000+uint64_t(rng()%3001)});
    }
    std::stable_sort(out.deliveries.begin(),out.deliveries.end(),[](const auto& x,const auto& y){return x.host<y.host;});return out;
}
struct Episode {
    OutputScores score{};a::Payload selected{};uint64_t selected_host{},queries{},available{},region_available{},extent_rejections{};
    double height_squared{},velocity_squared{};std::vector<double> height_errors,velocity_errors;
    std::array<double,6> max_extent{};
};
inline Episode episode(unsigned regime,uint64_t seed,const Density& shape,const OutputRegions* region=nullptr,bool calibration_only=false){
    auto session=makeSession(regime,seed);const auto tick_selected=selectedTick(seed);
    uint64_t clock_us=1000000;server_shadow::WorkerClock clock{&clock_us,[](void* p)noexcept{return *static_cast<uint64_t*>(p);}};
    a::Processor processor(session.model,clock);a::Payload cached{};Episode out;size_t cursor=0;bool scored=false;
    const uint64_t final_tick=calibration_only?tick_selected:6000;
    for(uint64_t tick=0;tick<=final_tick;++tick){const uint64_t host=1000000+tick*1000;
        while(cursor<session.deliveries.size()&&session.deliveries[cursor].host<=host){const auto& delivery=session.deliveries[cursor++];clock_us=delivery.host;
            const auto result=processor.process(delivery.input,clock_us,{});if(!result.accepted||!result.computed)throw std::runtime_error("episode input rejected; no redraw");cached=result.value;}
        if(tick<400)continue;++out.queries;
        const bool fresh=cached.available&&cached.oldest_fast_us&&host>=cached.oldest_fast_us&&host-cached.oldest_fast_us<=50000&&
            cached.oldest_range_us&&host>=cached.oldest_range_us&&host-cached.oldest_range_us<=150000;
        if(!fresh){if(tick==tick_selected)throw std::runtime_error("selected nominal observation unavailable; no redraw");continue;}
        ++out.available;const auto truth=s::truth(double(cached.time_us-1000000)*1e-6,regime,session.settings);
        const double cy=std::cos(truth.yaw),sy=std::sin(truth.yaw);
        const Vector error{cached.mean[0]-truth.h,cached.mean[1]-cy*truth.velocity[0]-sy*truth.velocity[1],cached.mean[2]+sy*truth.velocity[0]-cy*truth.velocity[1]};
        if(!calibration_only){out.height_squared+=error[0]*error[0];out.velocity_squared+=error[1]*error[1]+error[2]*error[2];
            out.height_errors.push_back(std::abs(error[0]));out.velocity_errors.push_back(std::hypot(error[1],error[2]));}
        if(region){const auto view=describeRegions(cached,*region,shape,context(),host);out.region_available+=view.available;
            if(!view.available&&std::string_view(view.reason)=="prediction_region_too_wide")++out.extent_rejections;
            for(size_t k=0;k<6;++k)out.max_extent[k]=std::max(out.max_extent[k],view.extent.half_width[k]);}
        if(tick==tick_selected){const auto score=outputScores(shape,error,cached.covariance,context(),JointScore::BlockMaximum);
            if(!score)throw std::runtime_error("selected score invalid; no discard/redraw");out.score=*score;out.selected=cached;out.selected_host=host;scored=true;}
    }
    if(!scored||!out.available)throw std::runtime_error("incomplete episode");return out;
}
} // namespace practical_local::tail::block
