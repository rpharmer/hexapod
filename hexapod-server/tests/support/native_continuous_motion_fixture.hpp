#pragma once
#include "native_vertical_fixture.hpp"
#include "observation/native_estimator_pipeline.hpp"

namespace native_motion_test {
using V=std::array<double,3>;using M=std::array<V,3>;
inline V cross(V a,V b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
inline V rotate(const M& m,V v,bool inverse=false){V out{};for(size_t a=0;a<3;++a)for(size_t b=0;b<3;++b)out[a]+=(inverse?m[b][a]:m[a][b])*v[b];return out;}
struct Truth {M rotation{};V omega{},alpha{},velocity{},acceleration{};std::array<double,4> quaternion{};double height{};};
inline V angularVelocity(double t){const double r=.06*std::sin(.7*t),p=.07*std::sin(.5*t),rd=.042*std::cos(.7*t),pd=.035*std::cos(.5*t),yd=.06*std::cos(.4*t);
    return {rd-yd*std::sin(p),pd*std::cos(r)+yd*std::sin(r)*std::cos(p),-pd*std::sin(r)+yd*std::cos(r)*std::cos(p)};}
inline Truth truth(double t){Truth x;const double r=.06*std::sin(.7*t),p=.07*std::sin(.5*t),y=.15*std::sin(.4*t);
    const double cr=std::cos(r),sr=std::sin(r),cp=std::cos(p),sp=std::sin(p),cy=std::cos(y),sy=std::sin(y);
    x.rotation={{{cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr},{sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr},{-sp,cp*sr,cp*cr}}};
    x.quaternion={std::cos(r/2)*std::cos(p/2)*std::cos(y/2)+std::sin(r/2)*std::sin(p/2)*std::sin(y/2),
        std::sin(r/2)*std::cos(p/2)*std::cos(y/2)-std::cos(r/2)*std::sin(p/2)*std::sin(y/2),
        std::cos(r/2)*std::sin(p/2)*std::cos(y/2)+std::sin(r/2)*std::cos(p/2)*std::sin(y/2),
        std::cos(r/2)*std::cos(p/2)*std::sin(y/2)-std::sin(r/2)*std::sin(p/2)*std::cos(y/2)};
    x.height=.174+.005*std::sin(2*t);x.velocity={.06*std::cos(.5*t),.03*std::sin(.4*t),.01*std::cos(2*t)};
    x.acceleration={-.03*std::sin(.5*t),.012*std::cos(.4*t),-.02*std::sin(2*t)};x.omega=angularVelocity(t);
    const auto before=angularVelocity(t-1e-5),after=angularVelocity(t+1e-5);for(size_t k=0;k<3;++k)x.alpha[k]=(after[k]-before[k])/2e-5;
    return x;
}
inline practical_native::NativeEstimatorModel model(bool wide=false){using namespace native_test;
    practical_native::NativeEstimatorModel m{descriptor(),bounds(),geometry(),inertial(),verticalSettings()};
    m.temporal.force_rate_mps3=2.5;m.temporal.attitude_rate_radps=.15;m.temporal.gyro_rate_radps2=.2;m.temporal.range_rate_mps=.05;
    m.temporal.attitude_base_error_rad=wide?.01:.004;m.temporal.range_base_error_m=wide?.003:.001;
    m.temporal.force_base_error_mps2=wide?.02:.01;
    m.geometry.sonar_origin_body={.02,-.01,.015};m.geometry.camera_origin_body={.035,.01,.04};
    m.geometry.range_bias_m=.005;m.geometry.range_bias_error_m=.0005;m.geometry.planar_acceleration_bound_mps2=.05;
    m.inertial.imu_origin_body={.04,-.025,.04};m.inertial.angular_acceleration_bound_radps2=.2;m.inertial.bias_norm_error_mps2=.002;
    return m;
}
// Synthetic property oracle, not a native recording. Exact-timing comparison
// changes ONLY these declared synthetic intervals; it supplies no physical proof.
inline practical_native::HistorySample measurement(size_t role,uint64_t sequence,uint64_t end,const practical_native::NativeEstimatorModel& model,
    bool exact_timing=false,double unmodelled_flow_bias=0){using namespace native_test;
    auto s=sample(role,sequence,end);const double time=double(end-model.vertical.initial.time_us)/1000000.-.001;
    if(exact_timing)s.timing.earliest_end_us=s.timing.latest_end_us=end-1000;
    const auto t=truth(time);
    if(role==0){const auto axis=rotate(t.rotation,{0,0,-1}),origin=rotate(t.rotation,model.geometry.sonar_origin_body);
        s.values[0]=(t.height+origin[2])/(-axis[2])+model.geometry.range_bias_m+.0004+.0003*std::sin(1.1*time);}
    if(role==1){V world=t.acceleration;world[2]+=9.80665;const auto force=rotate(t.rotation,world,true);
        const auto c=cross(t.omega,cross(t.omega,model.inertial.imu_origin_body)),a=cross(t.alpha,model.inertial.imu_origin_body);
        for(size_t k=0;k<3;++k){s.values[k]=force[k]+c[k]+a[k]+.001;s.values[k+3]=t.omega[k];}}
    if(role==2){const double half=.0015/2,co=std::cos(half),si=std::sin(half);const auto q=t.quaternion;
        s.values[0]=q[0]*co-q[1]*si;s.values[1]=q[1]*co+q[0]*si;s.values[2]=q[2]*co+q[3]*si;s.values[3]=q[3]*co-q[2]*si;}
    if(role==3){std::array<double,2> integral{};
        for(size_t k=0;k<100;++k){const auto x=truth(time-.02+(double(k)+.5)*.02/100);
            const auto wx=rotate(x.rotation,{1,0,0}),wy=rotate(x.rotation,{0,-1,0}),beam=rotate(x.rotation,{0,0,-1});
            const auto origin=rotate(x.rotation,model.geometry.camera_origin_body);const double depth=(x.height+origin[2])/(-beam[2]);
            const auto spin=cross(x.omega,{0,0,-1}),lever=cross(x.omega,model.geometry.camera_origin_body);
            integral[0]+=.02/100*((wx[0]*(x.velocity[0]+unmodelled_flow_bias)+wx[1]*x.velocity[1]+wx[2]*x.velocity[2]+lever[0])/depth+spin[0]);
            integral[1]+=.02/100*((wy[0]*(x.velocity[0]+unmodelled_flow_bias)+wy[1]*x.velocity[1]+wy[2]*x.velocity[2]-lever[1])/depth-spin[1]);}
        s.values[0]=integral[0]/.001;s.values[1]=integral[1]/.001;}
    return s;
}
inline V exposureMeanVelocity(double t){return {.06*(std::sin(.5*(t-.001))-std::sin(.5*(t-.021)))/(.5*.02),
    .03*(std::cos(.4*(t-.021))-std::cos(.4*(t-.001)))/(.4*.02),0};}
} // namespace native_motion_test
