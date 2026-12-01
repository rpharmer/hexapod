#include "support/practical_body_flow_worker.hpp"
#include "support/practical_joint_motion_fixture.hpp"
#include <iostream>
#include <random>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace a=practical_local::body_flow::async;
namespace m=practical_local::multirate;
namespace j=practical_local::joint;
namespace s=j::synthetic;
namespace {
double lower(unsigned covered){const double n=200,z=1.6448536269514722,p=double(covered)/n;
    return (p+z*z/(2*n)-z*std::sqrt(p*(1-p)/n+z*z/(4*n*n)))/(1+z*z/n);}
double p95(std::vector<double>& values){std::sort(values.begin(),values.end());return values[size_t(std::ceil(.95*values.size()))-1];}
bool score(unsigned regime){
    s::Parameters settings;settings.height_center_m=.15+.025*regime;settings.height_amplitude_m=.006;settings.height_hz=.9;
    settings.yaw_rate=.12+.04*regime;settings.velocity_scale=.85;settings.reversal_begin_s=1.6;settings.acceleration_m_s2=.45;
    settings.segments_straight=4;settings.segments_other=4;settings.camera_yaw=-.22;
    const auto calibration=s::packet(0,regime,settings);
    a::Model model;model.camera_x=calibration.camera_x;model.camera_y=calibration.camera_y;
    unsigned hc=0,vc=0,jc=0;uint64_t count=0,available=0,old_range=0;
    double hs=0,vs=0;std::vector<double> he,ve;
    for(unsigned trial=0;trial<200;++trial){
        std::mt19937_64 rng(4204789760ULL+regime*10000+trial);std::normal_distribution<double> normal;
        const auto unit=[&](){return (double(rng()>>11)+.5)*0x1p-53;};
        const auto draw=[&](){
            if(regime==0)return (unit()-.5)*std::sqrt(12.);
            if(regime==1){const double u=unit()-.5;return -std::copysign(1.,u)*std::log1p(-2*std::abs(u))/std::sqrt(2.);}
            return normal(rng)*(unit()<.05?std::sqrt(15.25):.5);
        };
        const double rb=.007071067811865476*draw(),ab=.05*draw();
        std::array<double,2> scale{.005*draw(),.005*draw()};std::array<double,3> mount{.001*draw(),.001*draw(),.001*draw()};
        std::array<double,6> persistent_context{};for(double& z:persistent_context)z=draw();
        auto trial_model=model;
        trial_model.common_mean[practical_local::body_flow::ScaleX]+=scale[0];trial_model.common_mean[practical_local::body_flow::ScaleY]+=scale[1];
        for(size_t k=0;k<3;++k)trial_model.common_mean[practical_local::body_flow::CameraX+k]+=mount[k];
        struct Delivery{a::Input input;uint64_t host{};};std::vector<Delivery> deliveries;
        for(uint64_t k=0;k<=600;++k){
            const uint64_t time=1000000+k*10000;const double t=double(k)*.01;
            const double w=6.2831853071795864769*settings.height_hz;
            a::Input imu;imu.height={m::Kind::Acceleration,k+1,1,time,-settings.height_amplitude_m*w*w*std::sin(w*t)+ab+.1*draw()};
            deliveries.push_back({imu,time+2000});
            if(k%10==0){a::Input range;range.height={m::Kind::Range,k/10+1,1,time,s::truth(t,regime,settings).h+rb+.007071067811865476*draw()};
                deliveries.push_back({range,time+8000+uint64_t(rng()%4001)});}
        }
        for(uint64_t k=0;k<300;++k){
            const auto raw=s::packet(k,regime,settings);a::Input input;input.kind=a::Kind::FlowExposure;auto& f=input.flow;
            f.sequence=k+1;f.epoch=1;f.exposure_end_us=1000000+(k+1)*20000;f.count=4;
            f.image={raw.mean[j::FlowX]+.02*draw(),raw.mean[j::FlowY]+.02*draw()};
            const auto ref=s::truth(double(f.exposure_end_us-1010000)*1e-6,regime,settings);
            for(size_t q=0;q<4;++q){const uint64_t time=f.exposure_end_us-20000+q*5000+2500;const auto truth=s::truth(double(time-1000000)*1e-6,regime,settings);
                auto& context=f.segments[q];context.mean={truth.r,truth.p,truth.yaw-ref.yaw,truth.gyro[0],truth.gyro[1],truth.gyro[2]};
                for(size_t i=0;i<6;++i){const double sd=i<2?.002:i==2?.003:.004;
                    context.mean[i]+=sd*(std::sqrt(.7)*persistent_context[i]+std::sqrt(.3)*draw());}
                context.oldest_input_us=time-2000;context.duration_us=5000;
            }
            deliveries.push_back({input,f.exposure_end_us+1000+uint64_t(rng()%3001)});
        }
        std::stable_sort(deliveries.begin(),deliveries.end(),[](const auto& x,const auto& y){return x.host<y.host;});
        uint64_t clock_us=1000000;server_shadow::WorkerClock clock{&clock_us,[](void* p)noexcept{return *static_cast<uint64_t*>(p);}};
        a::Processor processor(trial_model,clock);size_t cursor=0;a::Payload cached{};
        for(uint64_t tick=0;tick<=6000;++tick){
            const uint64_t host=1000000+tick*1000;
            while(cursor<deliveries.size()&&deliveries[cursor].host<=host){
                clock_us=deliveries[cursor].host;const auto result=processor.process(deliveries[cursor].input,clock_us,{});
                if(!result.accepted||!result.computed)throw std::runtime_error("frozen deterministic pipeline rejected an input");
                cached=result.value;++cursor;
            }
            if(tick<400)continue;
            ++count;
            const bool fresh=cached.available&&cached.oldest_fast_us&&host>=cached.oldest_fast_us&&host-cached.oldest_fast_us<=50000&&
                cached.oldest_range_us&&host>=cached.oldest_range_us&&host-cached.oldest_range_us<=150000;
            if(!fresh)continue;
            ++available;if(host-cached.oldest_range_us>50000)++old_range;
            const auto truth=s::truth(double(cached.time_us-1000000)*1e-6,regime,settings);
            const double cy=std::cos(truth.yaw),sy=std::sin(truth.yaw);
            const j::Vector error{cached.mean[0]-truth.h,cached.mean[1]-cy*truth.velocity[0]-sy*truth.velocity[1],cached.mean[2]+sy*truth.velocity[0]-cy*truth.velocity[1]};
            hs+=error[0]*error[0];vs+=error[1]*error[1]+error[2]*error[2];he.push_back(std::abs(error[0]));ve.push_back(std::hypot(error[1],error[2]));
            if(tick==5900){
                const auto& c=cached.covariance;
                if(std::abs(error[0])<=1.959963984540054*std::sqrt(c[0][0]))++hc;
                const double det=c[1][1]*c[2][2]-c[1][2]*c[2][1];
                if(det>0&&(c[2][2]*error[1]*error[1]-2*c[1][2]*error[1]*error[2]+c[1][1]*error[2]*error[2])/det<=5.991464547107979)++vc;
                j::Covariance inverse{};if(!j::inverse(c,inverse))throw std::runtime_error("frozen covariance singular");
                double d=0;for(size_t i=0;i<3;++i)for(size_t k=0;k<3;++k)d+=error[i]*inverse[i][k]*error[k];if(d<=7.814727903251179)++jc;
            }
        }
    }
    if(!available)throw std::runtime_error("no scored observations");
    const double hr=std::sqrt(hs/available),vr=std::sqrt(vs/available),hp=p95(he),vp=p95(ve),hl=lower(hc),vl=lower(vc),jl=lower(jc),av=double(available)/count;
    const bool pass=hr<=.01&&hp<=.02&&vr<=.03&&vp<=.06&&hl>=.90&&vl>=.90&&jl>=.90&&av>=.95&&old_range>0;
    std::cout<<"{\"role\":\"frozen_body_heading_flow_holdout\",\"regime\":"<<regime<<",\"trials\":200,\"height_rmse_m\":"<<hr
        <<",\"height_p95_m\":"<<hp<<",\"velocity_rmse_m_s\":"<<vr<<",\"velocity_p95_m_s\":"<<vp
        <<",\"height_coverage_lower\":"<<hl<<",\"velocity_coverage_lower\":"<<vl<<",\"joint_coverage_lower\":"<<jl
        <<",\"continuous_observation_availability\":"<<av<<",\"post_startup_queries\":"<<count<<",\"available_with_old_range\":"<<old_range
        <<",\"metric_gates_passed\":"<<(pass?"true":"false")<<",\"current_velocity_prediction\":false,\"software_admission_passed\":false,\"control_authority\":false}"<<std::endl;
    return pass;
}
}
int main(int argc,char** argv){
    if(argc!=2||std::string_view(argv[1])!="--score-frozen"){
        std::cerr<<"Use the one-shot runner with the frozen manifest. No routine CTest or physical inputs.\n";return 2;
    }
    try{bool pass=true;for(unsigned r=0;r<3;++r)pass=score(r)&&pass;
        std::cout<<"{\"all_metric_gates_passed\":"<<(pass?"true":"false")<<",\"software_admission_passed\":false,\"control_authority\":false}\n";return pass?0:1;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
