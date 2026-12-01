#include "support/practical_body_flow.hpp"
#include "support/practical_joint_motion_fixture.hpp"
#include <iostream>
#include <random>
#include <stdexcept>
#include <vector>

namespace b=practical_local::body_flow;
namespace m=practical_local::multirate;
namespace s=practical_local::joint::synthetic;
namespace j=practical_local::joint;
namespace {
unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
double lower(unsigned covered){const double n=200,z=1.6448536269514722,p=covered/n;return
    (p+z*z/(2*n)-z*std::sqrt(p*(1-p)/n+z*z/(4*n*n)))/(1+z*z/n);}
double p95(std::vector<double>& e){std::sort(e.begin(),e.end());return e[size_t(std::ceil(.95*e.size()))-1];}
bool run(unsigned regime){
    struct Delivery{m::Event event;uint64_t host{};};
    s::Parameters settings;settings.segments_straight=settings.segments_other=4;
    double squared_h=0,squared_v=0;std::vector<double> heights,velocities;
    uint64_t packets=0,available=0,old_range=0;unsigned covered=0;
    for(unsigned trial=0;trial<200;++trial){
        std::mt19937_64 rng(3103784960ULL+regime*10000+trial);std::normal_distribution<double> normal;
        const double rb=.007071067811865476*normal(rng),ab=.05*normal(rng);
        std::array<double,2> scale{.005*normal(rng),.005*normal(rng)};
        std::array<double,3> mount{.001*normal(rng),.001*normal(rng),.001*normal(rng)};
        std::vector<Delivery> deliveries;
        for(uint64_t k=0;k<=600;++k){const uint64_t time=1000000+k*10000;const double t=double(k)*.01;
            constexpr double w=7.5398223686155035;
            deliveries.push_back({{m::Kind::Acceleration,k+1,1,time,-.008*w*w*std::sin(w*t)+ab+.1*normal(rng)},time+2000});
            if(k%10==0)deliveries.push_back({{m::Kind::Range,k/10+1,1,time,s::truth(t,regime,settings).h+rb+.007071067811865476*normal(rng)},time+10000});
        }
        std::stable_sort(deliveries.begin(),deliveries.end(),[](const auto& a,const auto& c){return a.host<c.host;});
        m::Estimator estimator;size_t cursor=0;
        for(uint64_t index=0;index<300;++index){
            const uint64_t end=1000000+(index+1)*20000,host=end+5000;
            while(cursor<deliveries.size()&&deliveries[cursor].host<=host){estimator.update(deliveries[cursor].event,deliveries[cursor].host);++cursor;}
            if(index<19)continue;
            ++packets;
            // Independent forward sensor renderer, not an inverse of candidate.
            // It does not supply truth height to the estimator or bundle.
            const auto raw=s::packet(index,regime,settings);
            b::Bundle input;input.sequence=index+1;input.epoch=1;input.exposure_end_us=end;input.segment_count=4;
            input.camera_x=raw.camera_x;input.camera_y=raw.camera_y;
            input.mean[b::ScaleX]=1+scale[0];input.mean[b::ScaleY]=1+scale[1];
            input.mean[b::FlowX]=raw.mean[j::FlowX]+.02*normal(rng);input.mean[b::FlowY]=raw.mean[j::FlowY]+.02*normal(rng);
            input.covariance[b::FlowX][b::FlowX]=input.covariance[b::FlowY][b::FlowY]=.02*.02;
            input.covariance[b::ScaleX][b::ScaleX]=input.covariance[b::ScaleY][b::ScaleY]=.005*.005;
            for(size_t k=0;k<3;++k){input.mean[b::CameraX+k]=raw.mean[j::CameraX+k]+mount[k];input.covariance[b::CameraX+k][b::CameraX+k]=.001*.001;}
            const double reference_t=double(end-1000000-10000)*1e-6;
            const auto truth=s::truth(reference_t,regime,settings);
            std::array<double,6> shared{};for(double& value:shared)value=normal(rng);
            for(size_t k=0;k<4;++k)input.segments[k].duration_us=5000;
            bool joined=true;
            for(size_t k=0;k<4;++k){const uint64_t time=end-20000+k*5000+2500;
                const auto h=estimator.history(time,host);
                if(h.available&&h.range_age_us>50000)++old_range;
                b::Context context;context.time_us=time;context.oldest_input_us=time-2000;context.epoch=1;context.synthetic_exact=true;
                const auto q=s::truth(double(time-1000000)*1e-6,regime,settings);
                context.mean={q.r,q.p,q.yaw-truth.yaw,q.gyro[0],q.gyro[1],q.gyro[2]};
                for(size_t a=0;a<6;++a){const double sd=a<2?.002:a==2?.003:.004;
                    context.mean[a]+=sd*(shared[a]+normal(rng))/std::sqrt(2.);context.covariance[a][a]=sd*sd;}
                joined=b::setSegment(input,k,h,context)&&joined;
            }
            const auto out=b::project(input);
            check(!out.control_authority&&!out.uncertainty_qualified,"candidate granted authority");
            if(!joined||!out.value.valid||!out.available)continue;
            ++available;
            // Truth is used only to score the output, never to estimate height.
            const double cy=std::cos(truth.yaw),sy=std::sin(truth.yaw);
            const j::Vector expected{truth.h,cy*truth.velocity[0]+sy*truth.velocity[1],-sy*truth.velocity[0]+cy*truth.velocity[1]};
            j::Vector error{};for(size_t a=0;a<3;++a)error[a]=out.value.mean[a]-expected[a];
            const double he=std::abs(error[0]),ve=std::hypot(error[1],error[2]);
            squared_h+=he*he;squared_v+=ve*ve;heights.push_back(he);velocities.push_back(ve);
            check(std::isfinite(he)&&std::isfinite(ve),"nonfinite combined observation");
            if(index==294){j::Covariance inverse{};check(j::inverse(out.value.covariance,inverse),"singular combined covariance");
                double d2=0;for(size_t a=0;a<3;++a)for(size_t c=0;c<3;++c)d2+=error[a]*inverse[a][c]*error[c];
                if(d2<=7.814727903251179)++covered;}
        }
    }
    check(available&&old_range,"combined screen did not use predicted slow range");
    const double hr=std::sqrt(squared_h/available),vr=std::sqrt(squared_v/available),hp=p95(heights),vp=p95(velocities),coverage=lower(covered);
    const bool pass=hr<=.01&&hp<=.02&&vr<=.03&&vp<=.06&&coverage>=.90&&double(available)/packets>=.95;
    std::cout<<"{\"role\":\"body_heading_flow_development\",\"regime\":"<<regime<<",\"independent_trials\":200,\"packets\":"<<packets
        <<",\"height_rmse_m\":"<<hr<<",\"height_p95_m\":"<<hp<<",\"planar_velocity_rmse_mps\":"<<vr<<",\"planar_velocity_p95_mps\":"<<vp
        <<",\"joint_coverage_lower\":"<<coverage<<",\"packet_availability\":"<<double(available)/packets<<",\"segments_with_old_range\":"<<old_range
        <<",\"scenario_gates_passed\":"<<(pass?"true":"false")<<",\"software_admission_passed\":false,\"control_authority\":false}"<<std::endl;
    return pass;
}
}
int main(){try{bool passed=true;for(unsigned regime=0;regime<3;++regime)passed=run(regime)&&passed;
    std::cout<<"{\"all_development_gates_passed\":"<<(passed?"true":"false")<<",\"checks\":"<<checks<<",\"software_admission_passed\":false}\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
