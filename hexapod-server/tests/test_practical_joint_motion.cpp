#include "support/practical_joint_estimator.hpp"
#include <iostream>
#include <random>
#include <stdexcept>
#include <vector>

namespace j=practical_local::joint;
namespace {
unsigned checks{};
void check(bool condition,const char* reason) {++checks;if(!condition)throw std::runtime_error(reason);}
using V=j::Vector;
V cross(V a,V b) {return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
double dot(V a,V b) {return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
V rotation(V v,double r,double p,double yaw) {
    const double cr=std::cos(r),sr=std::sin(r),cp=std::cos(p),sp=std::sin(p),cy=std::cos(yaw),sy=std::sin(yaw);
    const double matrix[3][3]={{cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr},
                             {sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr},{-sp,cp*sr,cp*cr}};
    V out{};for(size_t i=0;i<3;++i)for(size_t k=0;k<3;++k)out[i]+=matrix[i][k]*v[k];
    return out;
}
struct Truth {double h{},r{},p{},yaw{},vz{};V gyro{},velocity{};};
Truth truth(double t,unsigned regime) {
    Truth q;
    constexpr double pi=3.141592653589793;
    q.h=.17+.008*std::sin(2*pi*1.2*t);q.vz=.008*2*pi*1.2*std::cos(2*pi*1.2*t);
    q.r=.03*std::sin(2*t);q.p=.025*std::sin(1.5*t+.2);q.yaw=.2*t;
    const double rd=.06*std::cos(2*t),pd=.0375*std::cos(1.5*t+.2),yd=.2;
    q.gyro={rd-yd*std::sin(q.p),pd*std::cos(q.r)+yd*std::sin(q.r)*std::cos(q.p),
            -pd*std::sin(q.r)+yd*std::cos(q.r)*std::cos(q.p)};
    if(regime==0)q.velocity={.07+.04*std::sin(2*t),-.03+.025*std::cos(1.3*t),q.vz};
    else if(regime==1)q.velocity={std::clamp(.1-.65*std::max(0.,t-1.25),-.1,.1),.02*std::sin(2*t),q.vz};
    else q.velocity={0,0,q.vz};
    return q;
}
j::Bundle packet(uint64_t index,unsigned regime) {
    j::Bundle b;
    b.sequence=index+1;b.exposure_end_us=1000000+(index+1)*20000;
    b.segment_count=regime==0?4:8;b.independent_segment_errors=regime==0;
    b.mean[j::ScaleX]=b.mean[j::ScaleY]=1;
    b.mean[j::SonarX]=-.02;b.mean[j::SonarY]=.01;b.mean[j::SonarZ]=.09;
    b.mean[j::CameraX]=.04;b.mean[j::CameraY]=-.03;b.mean[j::CameraZ]=.08;
    b.sonar_axis={.04,0,-std::sqrt(1-.04*.04)};
    b.camera_x=rotation({1,0,0},.02,.03,.3);b.camera_y=rotation({0,-1,0},.02,.03,.3);
    const auto beam=cross(b.camera_x,b.camera_y);
    const V sonar{b.mean[j::SonarX],b.mean[j::SonarY],b.mean[j::SonarZ]},camera{b.mean[j::CameraX],b.mean[j::CameraY],b.mean[j::CameraZ]};
    const double end=double(index+1)*.02,exposure=double(b.segment_count)*.005;
    double image_x=0,image_y=0;
    for(size_t k=0;k<b.segment_count;++k) {
        auto& s=b.segments[k];s.duration_us=5000;
        const double t=end-exposure+(double(k)+.5)*.005;
        const auto q=truth(t,regime);
        const auto ws=rotation(sonar,q.r,q.p,q.yaw),wb=rotation(b.sonar_axis,q.r,q.p,q.yaw);
        const double range=(-q.h-ws[2])/wb[2];
        const std::array<double,8> context{range,q.r,q.p,q.yaw,q.gyro[0],q.gyro[1],q.gyro[2],q.vz};
        if(k==0)for(size_t i=0;i<8;++i)b.mean[i]=context[i];
        for(size_t i=0;i<8;++i)s.offset[i]=context[i]-b.mean[i];
        const auto wc=rotation(camera,q.r,q.p,q.yaw),flow_beam=rotation(beam,q.r,q.p,q.yaw);
        const double depth=(-q.h-wc[2])/flow_beam[2];
        const auto lever=rotation(cross(q.gyro,camera),q.r,q.p,q.yaw);
        const auto wx=rotation(b.camera_x,q.r,q.p,q.yaw),wy=rotation(b.camera_y,q.r,q.p,q.yaw);
        V velocity=q.velocity;for(size_t i=0;i<3;++i)velocity[i]+=lever[i];
        const auto spin=cross(q.gyro,beam);
        image_x+=(dot(velocity,wx)/depth+dot(spin,b.camera_x))/double(b.segment_count);
        image_y+=(dot(velocity,wy)/depth+dot(spin,b.camera_y))/double(b.segment_count);
        const std::array<double,8> stddev{.002,.002,.002,.003,.004,.004,.004,.005};
        for(size_t i=0;i<8;++i)s.covariance[i][i]=stddev[i]*stddev[i];
    }
    b.mean[j::FlowX]=image_x;b.mean[j::FlowY]=image_y;
    const j::InputVector sd{.005,.005,.005,.008,.01,.01,.01,.01,.02,.02,.005,.005,.001,.001,.001,.001,.001,.001};
    for(size_t i=0;i<j::kInputs;++i)b.covariance[i][i]=sd[i]*sd[i];
    b.covariance[j::Range][j::GyroY]=b.covariance[j::GyroY][j::Range]=.3*sd[j::Range]*sd[j::GyroY];
    b.covariance[j::Roll][j::FlowX]=b.covariance[j::FlowX][j::Roll]=-.2*sd[j::Roll]*sd[j::FlowX];
    return b;
}
double lower95(unsigned covered) {
    const double n=200,z=1.6448536269514722,p=double(covered)/n;
    return (p+z*z/(2*n)-z*std::sqrt(p*(1-p)/n+z*z/(4*n*n)))/(1+z*z/n);
}
void run(unsigned regime) {
    const auto model=packet(0,regime);
    j::InputCovariance l{};
    for(size_t i=0;i<j::kInputs;++i)for(size_t k=0;k<=i;++k) {
        double value=model.covariance[i][k];for(size_t a=0;a<k;++a)value-=l[i][a]*l[k][a];
        l[i][k]=i==k?std::sqrt(value):value/l[k][k];
    }
    unsigned hc=0,vc=0,available=0,total=0;
    double hsquared=0,vsquared=0;
    std::vector<double> he,ve;
    for(unsigned trial=0;trial<200;++trial) {
        std::mt19937_64 rng(553648128ULL+regime*10000+trial);std::normal_distribution<double> normal;
        j::InputVector persistent{};for(auto& z:persistent)z=normal(rng);
        j::Estimator estimator({.0036,.01,.01});
        for(uint64_t k=0;k<120;++k) {
            auto b=packet(k,regime);
            j::InputVector white{},latent{};for(auto& z:white)z=normal(rng);
            for(size_t i=0;i<j::kInputs;++i)latent[i]=(persistent[i]+white[i])/std::sqrt(2.);
            for(size_t i=0;i<j::kInputs;++i)for(size_t a=0;a<=i;++a)b.mean[i]+=l[i][a]*latent[a];
            std::array<double,8> shared{};for(auto& z:shared)z=normal(rng);
            for(size_t s=0;s<b.segment_count;++s)for(size_t i=0;i<8;++i) {
                const double error=regime==0?normal(rng):regime==1?shared[i]:(s%2?-shared[i]:shared[i]);
                b.segments[s].offset[i]+=std::sqrt(b.segments[s].covariance[i][i])*error;
            }
            const auto out=estimator.update(b,b.exposure_end_us+1000,b.exposure_end_us-b.segment_count*5000);
            const auto q=truth(double(k+1)*.02+.001,regime);
            const double dh=out.mean[0]-q.h,dx=out.mean[1]-q.velocity[0],dy=out.mean[2]-q.velocity[1];
            if(k>=3) {
                ++total;if(out.available)++available;
                hsquared+=dh*dh;vsquared+=dx*dx+dy*dy;he.push_back(std::abs(dh));ve.push_back(std::hypot(dx,dy));
            }
            const uint64_t score=regime==1?70:119;
            if(k==score) {
                if(out.available&&std::abs(dh)<=1.959963984540054*std::sqrt(out.covariance[0][0]))++hc;
                const double a=out.covariance[1][1],c=out.covariance[1][2],d=out.covariance[2][2],det=a*d-c*c;
                if(out.available&&det>0&&(d*dx*dx-2*c*dx*dy+a*dy*dy)/det<=5.991464547107979)++vc;
            }
            check(!out.control_authority&&!out.uncertainty_qualified,"motion observation gained authority");
        }
    }
    std::sort(he.begin(),he.end());std::sort(ve.begin(),ve.end());
    const auto p95=static_cast<size_t>(std::ceil(.95*double(total)))-1;
    const double hr=std::sqrt(hsquared/total),vr=std::sqrt(vsquared/total),hl=lower95(hc),vl=lower95(vc);
    std::cout<<"{\"role\":\"joint_motion_development\",\"regime\":"<<regime<<",\"height_rmse_m\":"<<hr
             <<",\"height_p95_m\":"<<he[p95]<<",\"velocity_rmse_m_s\":"<<vr<<",\"velocity_p95_m_s\":"<<ve[p95]
             <<",\"height_coverage_lower\":"<<hl<<",\"velocity_coverage_lower\":"<<vl<<",\"availability\":"<<double(available)/total
             <<",\"software_admission_passed\":false}"<<std::endl;
    check(hr<=.01&&he[p95]<=.02,"changing motion height accuracy failed");
    check(vr<=.03&&ve[p95]<=.06,"changing motion velocity accuracy failed");
    check(hl>=.9&&vl>=.9&&double(available)/total>=.95,"changing motion coverage or availability failed");
}
} // namespace
int main() {
    try {for(unsigned regime=0;regime<3;++regime)run(regime);
        std::cout<<"{\"test_contracts_passed\":true,\"software_admission_passed\":false,\"checks\":"<<checks<<"}\n";return 0;
    } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
