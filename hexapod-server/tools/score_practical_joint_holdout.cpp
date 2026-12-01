#include "support/practical_joint_motion_fixture.hpp"
#include <iostream>
#include <random>
#include <string_view>
#include <vector>

namespace j=practical_local::joint;
namespace s=j::synthetic;
namespace {
double lower(unsigned covered) {
    const double n=200,z=1.6448536269514722,p=double(covered)/n;
    return (p+z*z/(2*n)-z*std::sqrt(p*(1-p)/n+z*z/(4*n*n)))/(1+z*z/n);
}
bool score(unsigned regime) {
    s::Parameters settings;
    settings.period_s=.025;settings.height_center_m=.13+.04*regime;settings.height_amplitude_m=.006;settings.height_hz=.8;
    settings.yaw_rate=.15+.025*regime;settings.velocity_scale=.8;settings.reversal_begin_s=1.4;settings.acceleration_m_s2=.5;
    settings.segments_straight=3;settings.segments_other=6;settings.camera_yaw=-.25;
    const auto model=s::packet(0,regime,settings);
    j::InputCovariance l{};
    for(size_t i=0;i<j::kInputs;++i)for(size_t k=0;k<=i;++k) {
        double v=model.covariance[i][k];for(size_t a=0;a<k;++a)v-=l[i][a]*l[k][a];
        l[i][k]=i==k?std::sqrt(v):v/l[k][k];
    }
    unsigned hc=0,vc=0,available=0,total=0;
    double hs=0,vs=0;std::vector<double> he,ve;
    for(unsigned trial=0;trial<200;++trial) {
        std::mt19937_64 rng(721420288ULL+regime*10000+trial);std::normal_distribution<double> normal;
        const auto unit=[&](){return (double(rng()>>11)+.5)*0x1p-53;};
        const auto draw=[&](){
            if(regime==0)return (unit()-.5)*std::sqrt(12.);
            if(regime==1){const double u=unit()-.5;return -std::copysign(1.,u)*std::log1p(-2*std::abs(u))/std::sqrt(2.);}
            return normal(rng)*(unit()<.05?std::sqrt(15.25):.5);
        };
        j::InputVector persistent{};for(auto& z:persistent)z=draw();
        j::Estimator estimator({.0036,.01,.01});
        for(uint64_t k=0;k<120;++k) {
            auto b=s::packet(k,regime,settings);
            b.independent_segment_errors=false;
            j::InputVector latent{};for(size_t i=0;i<j::kInputs;++i)latent[i]=std::sqrt(.8)*persistent[i]+std::sqrt(.2)*draw();
            for(size_t i=0;i<j::kInputs;++i)for(size_t a=0;a<=i;++a)b.mean[i]+=l[i][a]*latent[a];
            std::array<double,8> local{};for(auto& z:local)z=draw();
            for(size_t segment=0;segment<b.segment_count;++segment)for(size_t a=0;a<8;++a) {
                const double value=regime==0?draw():regime==1?local[a]:(segment%2?-local[a]:local[a]);
                b.segments[segment].offset[a]+=std::sqrt(b.segments[segment].covariance[a][a])*value;
            }
            const auto out=estimator.update(b,b.exposure_end_us+2500,b.exposure_end_us-b.segment_count*5000);
            const auto q=s::truth(double(k+1)*.025+.0025,regime,settings);
            const double dh=out.mean[0]-q.h,dx=out.mean[1]-q.velocity[0],dy=out.mean[2]-q.velocity[1];
            if(k>=3){++total;if(out.available)++available;hs+=dh*dh;vs+=dx*dx+dy*dy;he.push_back(std::abs(dh));ve.push_back(std::hypot(dx,dy));}
            if(k==(regime==1?65:119)) {
                if(out.available&&std::abs(dh)<=1.959963984540054*std::sqrt(out.covariance[0][0]))++hc;
                const auto& c=out.covariance;const double det=c[1][1]*c[2][2]-c[1][2]*c[2][1];
                if(out.available&&det>0&&(c[2][2]*dx*dx-2*c[1][2]*dx*dy+c[1][1]*dy*dy)/det<=5.991464547107979)++vc;
            }
        }
    }
    std::sort(he.begin(),he.end());std::sort(ve.begin(),ve.end());const auto p95=size_t(std::ceil(.95*total))-1;
    const double hr=std::sqrt(hs/total),vr=std::sqrt(vs/total),hl=lower(hc),vl=lower(vc),av=double(available)/total;
    const bool pass=hr<=.01&&he[p95]<=.02&&vr<=.03&&ve[p95]<=.06&&hl>=.9&&vl>=.9&&av>=.95;
    std::cout<<"{\"role\":\"frozen_practical_joint_holdout\",\"regime\":"<<regime<<",\"trials\":200,\"height_rmse_m\":"<<hr
             <<",\"height_p95_m\":"<<he[p95]<<",\"velocity_rmse_m_s\":"<<vr<<",\"velocity_p95_m_s\":"<<ve[p95]
             <<",\"height_coverage_lower\":"<<hl<<",\"velocity_coverage_lower\":"<<vl<<",\"availability\":"<<av
             <<",\"metric_gates_passed\":"<<(pass?"true":"false")<<",\"software_admission_passed\":false}"<<std::endl;
    return pass;
}
}
int main(int argc,char** argv) {
    if(argc!=2||std::string_view(argv[1])!="--score-frozen") {
        std::cerr<<"Use the one-shot runner with its frozen manifest; this tool is not a routine CTest.\n";return 2;
    }
    bool pass=true;for(unsigned r=0;r<3;++r)if(!score(r))pass=false;
    std::cout<<"{\"all_metric_gates_passed\":"<<(pass?"true":"false")<<",\"software_admission_passed\":false,\"control_authority\":false}\n";
    return pass?0:1;
}
