#pragma once
#include "practical_joint_estimator.hpp"

// Independent simulated sensor renderer used only by software comparisons.
// The estimator receives a noisy Bundle, never these truth states/functions.
namespace practical_local::joint::synthetic {
using V=Vector;
inline V cross(V a,V b) {return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
inline double dot(V a,V b) {return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
inline V rotation(V v,double r,double p,double yaw) {
    const double cr=std::cos(r),sr=std::sin(r),cp=std::cos(p),sp=std::sin(p),cy=std::cos(yaw),sy=std::sin(yaw);
    const double matrix[3][3]={{cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr},
                             {sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr},{-sp,cp*sr,cp*cr}};
    V out{};for(size_t i=0;i<3;++i)for(size_t k=0;k<3;++k)out[i]+=matrix[i][k]*v[k];
    return out;
}
struct Parameters {
    double period_s{.02},height_center_m{.17},height_amplitude_m{.008},height_hz{1.2};
    double yaw_rate{.2},velocity_scale{1},reversal_begin_s{1.25},acceleration_m_s2{.65};
    unsigned segments_straight{4},segments_other{8};
    double camera_yaw{.3};
};
struct Truth {double h{},r{},p{},yaw{},vz{};V gyro{},velocity{};};
inline Truth truth(double t,unsigned regime,const Parameters& settings={}) {
    Truth q;
    constexpr double pi=3.141592653589793;
    q.h=settings.height_center_m+settings.height_amplitude_m*std::sin(2*pi*settings.height_hz*t);
    q.vz=settings.height_amplitude_m*2*pi*settings.height_hz*std::cos(2*pi*settings.height_hz*t);
    q.r=.03*std::sin(2*t);q.p=.025*std::sin(1.5*t+.2);q.yaw=settings.yaw_rate*t;
    const double rd=.06*std::cos(2*t),pd=.0375*std::cos(1.5*t+.2),yd=settings.yaw_rate;
    q.gyro={rd-yd*std::sin(q.p),pd*std::cos(q.r)+yd*std::sin(q.r)*std::cos(q.p),
            -pd*std::sin(q.r)+yd*std::cos(q.r)*std::cos(q.p)};
    if(regime==0)q.velocity={settings.velocity_scale*(.07+.04*std::sin(2*t)),settings.velocity_scale*(-.03+.025*std::cos(1.3*t)),q.vz};
    else if(regime==1)q.velocity={settings.velocity_scale*std::clamp(.1-settings.acceleration_m_s2*std::max(0.,t-settings.reversal_begin_s),-.1,.1),settings.velocity_scale*.02*std::sin(2*t),q.vz};
    else q.velocity={0,0,q.vz};
    return q;
}
inline Bundle packet(uint64_t index,unsigned regime,const Parameters& settings={}) {
    Bundle b;
    b.sequence=index+1;b.exposure_end_us=1000000+static_cast<uint64_t>(std::llround(double(index+1)*settings.period_s*1e6));
    b.segment_count=regime==0?settings.segments_straight:settings.segments_other;b.independent_segment_errors=regime==0;
    b.mean[ScaleX]=b.mean[ScaleY]=1;
    b.mean[SonarX]=-.02;b.mean[SonarY]=.01;b.mean[SonarZ]=.09;
    b.mean[CameraX]=.04;b.mean[CameraY]=-.03;b.mean[CameraZ]=.08;
    b.sonar_axis={.04,0,-std::sqrt(1-.04*.04)};
    b.camera_x=rotation({1,0,0},.02,.03,settings.camera_yaw);b.camera_y=rotation({0,-1,0},.02,.03,settings.camera_yaw);
    const auto beam=cross(b.camera_x,b.camera_y);
    const V sonar{b.mean[SonarX],b.mean[SonarY],b.mean[SonarZ]},camera{b.mean[CameraX],b.mean[CameraY],b.mean[CameraZ]};
    const double end=double(index+1)*settings.period_s,exposure=double(b.segment_count)*.005;
    double image_x=0,image_y=0;
    for(size_t k=0;k<b.segment_count;++k) {
        auto& s=b.segments[k];s.duration_us=5000;
        const auto q=truth(end-exposure+(double(k)+.5)*.005,regime,settings);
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
    b.mean[FlowX]=image_x;b.mean[FlowY]=image_y;
    const InputVector sd{.005,.005,.005,.008,.01,.01,.01,.01,.02,.02,.005,.005,.001,.001,.001,.001,.001,.001};
    for(size_t i=0;i<kInputs;++i)b.covariance[i][i]=sd[i]*sd[i];
    b.covariance[Range][GyroY]=b.covariance[GyroY][Range]=.3*sd[Range]*sd[GyroY];
    b.covariance[Roll][FlowX]=b.covariance[FlowX][Roll]=-.2*sd[Roll]*sd[FlowX];
    return b;
}
} // namespace practical_local::joint::synthetic
