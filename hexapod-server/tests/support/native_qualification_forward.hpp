#pragma once
// Independent forward model: standard-library only, no estimator/fixture maths.
// Synthetic central-ray/point-flow model, NOT physical sensor qualification.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace native_qualification {
using Vec=std::array<double,3>;
using Mat=std::array<Vec,3>;
using Quat=std::array<double,4>;
inline Vec add(Vec a,Vec b){for(unsigned k=0;k<3;++k)a[k]+=b[k];return a;}
inline Vec scale(Vec a,double s){for(double& x:a)x*=s;return a;}
inline double length(Vec a){return std::hypot(a[0],a[1],a[2]);}
inline Vec cross(Vec a,Vec b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
inline Vec rotate(const Mat& r,Vec x,bool transpose=false){Vec y{};for(unsigned i=0;i<3;++i)for(unsigned j=0;j<3;++j)y[i]+=(transpose?r[j][i]:r[i][j])*x[j];return y;}
inline Quat product(Quat a,Quat b){return {a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]};}
inline Quat axisQuaternion(Vec axis,double angle){return {std::cos(angle/2),axis[0]*std::sin(angle/2),axis[1]*std::sin(angle/2),axis[2]*std::sin(angle/2)};}
inline Mat matrix(Quat q){return {{{1-2*(q[2]*q[2]+q[3]*q[3]),2*(q[1]*q[2]-q[0]*q[3]),2*(q[1]*q[3]+q[0]*q[2])},
    {2*(q[1]*q[2]+q[0]*q[3]),1-2*(q[1]*q[1]+q[3]*q[3]),2*(q[2]*q[3]-q[0]*q[1])},
    {2*(q[1]*q[3]-q[0]*q[2]),2*(q[2]*q[3]+q[0]*q[1]),1-2*(q[1]*q[1]+q[2]*q[2])}}};}
struct Random {
    uint64_t state;
    uint64_t next(){uint64_t z=(state+=0x9e3779b97f4a7c15ULL);z=(z^(z>>30))*0xbf58476d1ce4e5b9ULL;z=(z^(z>>27))*0x94d049bb133111ebULL;return z^(z>>31);}
    double unit(){return double(next()>>11)*0x1.0p-53;}
    double signedUnit(){return 2*unit()-1;}
};
struct Truth {
    Mat rotation{};std::array<double,4> quaternion{};
    Vec velocity{},acceleration{},omega{},alpha{};double height{};
};
struct Limits {double angular_rate{},angular_acceleration{},force_rate{},range_rate{},planar_acceleration{},flow_lipschitz{},integration_error_rad{};};
struct Scenario {
    uint64_t seed{};bool wide{},reversal{},expanded{};
    Vec axis{},force_bias{},gyro_bias{},attitude_error_axis{};
    double angle_amplitude{},angle_frequency{},angle_phase{},height_amplitude{},height_frequency{},height_phase{};
    double vx_amplitude{},vy_amplitude{},vx_frequency{},vy_frequency{},vx_phase{},vy_phase{};
    double attitude_error{},range_error{},range_wobble{},timing_phase{};
    Vec second_axis{};double second_amplitude{},second_frequency{},second_phase{},gravity{9.80665};
    Quat imu_mount{1,0,0,0},sonar_mount{1,0,0,0},camera_mount{0,1,0,0},reference{1,0,0,0};
    Vec imu_origin{.04,-.025,.04},range_origin{.02,-.01,.015},camera_origin{.035,.01,.04};
    static constexpr unsigned quadrature_panels=256;
    explicit Scenario(uint64_t value,bool wider=false,bool reverse=false,bool broader=false):seed(value),wide(wider),reversal(reverse),expanded(broader){
        Random r{seed};axis={r.signedUnit(),r.signedUnit(),r.signedUnit()};if(length(axis)<.1)axis={1,0,0};axis=scale(axis,1/length(axis));
        attitude_error_axis={r.signedUnit(),r.signedUnit(),r.signedUnit()};if(length(attitude_error_axis)<.1)attitude_error_axis={0,1,0};attitude_error_axis=scale(attitude_error_axis,1/length(attitude_error_axis));
        angle_amplitude=.025+.045*r.unit();angle_frequency=.3+.4*r.unit();angle_phase=6.28*r.unit();
        height_amplitude=.001+.003*r.unit();height_frequency=.8+.9*r.unit();height_phase=6.28*r.unit();
        vx_amplitude=.025+.025*r.unit();vy_amplitude=.01+.015*r.unit();vx_frequency=reverse?.65+.05*r.unit():.25+.15*r.unit();vy_frequency=.3+.25*r.unit();
        vx_phase=6.28*r.unit();vy_phase=6.28*r.unit();attitude_error=(wide?.006:.002)*r.signedUnit();
        range_error=(wide?.002:.0006)*r.signedUnit();range_wobble=.0001*r.signedUnit();timing_phase=6.28*r.unit();
        for(unsigned k=0;k<3;++k){force_bias[k]=.003*r.signedUnit();gyro_bias[k]=.0002*r.signedUnit();}
        if(expanded){
            second_axis=cross(axis,std::abs(axis[2])<.9?Vec{0,0,1}:Vec{1,0,0});second_axis=scale(second_axis,1/length(second_axis));
            second_amplitude=.01+.015*r.unit();second_frequency=.4+.4*r.unit();second_phase=6.28*r.unit();
            imu_mount=axisQuaternion(attitude_error_axis,.0005*r.signedUnit());sonar_mount=axisQuaternion(second_axis,.0005*r.signedUnit());
            camera_mount=product(axisQuaternion(axis,.0005*r.signedUnit()),{0,1,0,0});reference=axisQuaternion(second_axis,.0004*r.signedUnit());
            for(unsigned k=0;k<3;++k){imu_origin[k]+=.0002*r.signedUnit();range_origin[k]+=.0002*r.signedUnit();camera_origin[k]+=.0002*r.signedUnit();}
            gravity+=.0005*r.signedUnit();
        }
        validate();
    }
    Truth truth(double t)const{
        Truth x;const double angle=angle_amplitude*std::sin(angle_frequency*t+angle_phase),c=std::cos(angle),s=std::sin(angle);
        const Mat skew{{{0,-axis[2],axis[1]},{axis[2],0,-axis[0]},{-axis[1],axis[0],0}}};
        for(unsigned i=0;i<3;++i)for(unsigned j=0;j<3;++j)x.rotation[i][j]=(i==j?c:0)+(1-c)*axis[i]*axis[j]+s*skew[i][j];
        x.quaternion={std::cos(angle/2),axis[0]*std::sin(angle/2),axis[1]*std::sin(angle/2),axis[2]*std::sin(angle/2)};
        x.omega=scale(axis,angle_amplitude*angle_frequency*std::cos(angle_frequency*t+angle_phase));
        x.alpha=scale(axis,-angle_amplitude*angle_frequency*angle_frequency*std::sin(angle_frequency*t+angle_phase));
        if(expanded){const double psi=second_amplitude*std::sin(second_frequency*t+second_phase),pd=second_amplitude*second_frequency*std::cos(second_frequency*t+second_phase),pdd=-second_amplitude*second_frequency*second_frequency*std::sin(second_frequency*t+second_phase);
            const auto qb=axisQuaternion(second_axis,psi);const auto rb=matrix(qb);const auto first=rotate(rb,x.omega,true);
            x.alpha=add(add(rotate(rb,x.alpha,true),scale(cross(scale(second_axis,pd),first),-1)),scale(second_axis,pdd));
            x.omega=add(first,scale(second_axis,pd));x.quaternion=product(x.quaternion,qb);x.rotation=matrix(x.quaternion);}
        x.height=.174+height_amplitude*std::sin(height_frequency*t+height_phase);
        x.velocity={vx_amplitude*std::cos(vx_frequency*t+vx_phase),vy_amplitude*std::cos(vy_frequency*t+vy_phase),height_amplitude*height_frequency*std::cos(height_frequency*t+height_phase)};
        x.acceleration={-vx_amplitude*vx_frequency*std::sin(vx_frequency*t+vx_phase),-vy_amplitude*vy_frequency*std::sin(vy_frequency*t+vy_phase),-height_amplitude*height_frequency*height_frequency*std::sin(height_frequency*t+height_phase)};
        return x;
    }
    Vec specificForce(double t)const{auto x=truth(t);auto a=x.acceleration;a[2]+=gravity;
        return rotate(matrix(imu_mount),add(rotate(x.rotation,a,true),add(cross(x.alpha,imu_origin),cross(x.omega,cross(x.omega,imu_origin)))),true);}
    double range(double t)const{const auto x=truth(t);const auto o=rotate(x.rotation,range_origin),d=rotate(x.rotation,rotate(matrix(sonar_mount),{0,0,-1}));return (x.height+o[2])/(-d[2]);}
    std::array<double,4> observedQuaternion(double t)const{
        const auto inv=Quat{reference[0],-reference[1],-reference[2],-reference[3]};
        const auto q=product(product(inv,truth(t).quaternion),imu_mount);const double c=std::cos(attitude_error/2),s=std::sin(attitude_error/2);
        const Vec v{q[1],q[2],q[3]},e=scale(attitude_error_axis,s);const auto w=add(add(scale(e,q[0]),scale(v,c)),cross(v,e));
        return {q[0]*c-(v[0]*e[0]+v[1]*e[1]+v[2]*e[2]),w[0],w[1],w[2]};
    }
    std::array<double,2> imageRate(double t)const{
        const auto x=truth(t);const auto body_velocity=add(rotate(x.rotation,x.velocity,true),cross(x.omega,camera_origin));
        const auto camera=matrix(camera_mount);const auto optical_origin=rotate(x.rotation,camera_origin),optical_axis=rotate(x.rotation,rotate(camera,{0,0,1}));
        const double depth=(x.height+optical_origin[2])/(-optical_axis[2]);
        // Negative normalized image displacement of a fixed plane point at
        // the principal ray. Camera mounting is diag(1,-1,-1).
        const auto v=rotate(camera,body_velocity,true),w=rotate(camera,x.omega,true);
        return {v[0]/depth+w[1],v[1]/depth-w[0]};
    }
    std::array<double,2> flowIntegral(double end,double duration=.02,unsigned panels=quadrature_panels)const{
        if(!panels||duration<=0)throw std::invalid_argument("positive flow quadrature required");
        std::array<double,2> sum{};for(unsigned k=0;k<panels;++k){const auto f=imageRate(end-duration+(double(k)+.5)*duration/panels);for(unsigned j=0;j<2;++j)sum[j]+=f[j]*duration/panels;}return sum;
    }
    Vec meanVelocity(double start,double end)const{
        if(end<=start)throw std::invalid_argument("positive exposure required");
        const auto mean=[](double a,double w,double p,double l,double u){return a*(std::sin(w*u+p)-std::sin(w*l+p))/(w*(u-l));};
        return {mean(vx_amplitude,vx_frequency,vx_phase,start,end),mean(vy_amplitude,vy_frequency,vy_phase,start,end),mean(height_amplitude*height_frequency,height_frequency,height_phase,start,end)};
    }
    // Analytic global derivative envelopes, NOT extrema inferred from a grid.
    Limits limits()const{
        const double w1=angle_amplitude*angle_frequency,w2=second_amplitude*second_frequency;
        const double a1=w1*angle_frequency,a2=w2*second_frequency;
        const double w=w1+w2,a=a1+a2+w1*w2,b=a1*angle_frequency+a2*second_frequency+2*w2*a1+a2*w1+w2*w2*w1;
        const double vz=height_amplitude*height_frequency,hmin=.174-height_amplitude;
        const double v=std::hypot(vx_amplitude,vy_amplitude,vz),acc=std::hypot(vx_amplitude*vx_frequency,vy_amplitude*vy_frequency,height_amplitude*height_frequency*height_frequency);
        const double jerk=std::hypot(vx_amplitude*vx_frequency*vx_frequency,vy_amplitude*vy_frequency*vy_frequency,height_amplitude*std::pow(height_frequency,3));
        const double ri=length(imu_origin),rs=length(range_origin),rc=length(camera_origin),cosine=std::cos(angle_amplitude+second_amplitude+(expanded?.001:0));
        const double rangederivative=(vz+w*rs)/cosine+(.174+height_amplitude+rs)*w/(cosine*cosine);
        const double depthmin=hmin-rc,depthderivative=(vz+w*rc)/cosine+(.174+height_amplitude+rc)*w/(cosine*cosine);
        const double lipschitz=(acc+w*v+a*rc)/depthmin+(v+w*rc)*depthderivative/(depthmin*depthmin)+a;
        return {w,a,jerk+w*(acc+gravity)+b*ri+2*w*a*ri,rangederivative+.0001*1.1,
            std::hypot(vx_amplitude*vx_frequency,vy_amplitude*vy_frequency),lipschitz,lipschitz*.02*.02/(4*quadrature_panels)+1e-12};
    }
    void validate()const{const auto l=limits();if(l.angular_rate>.15||l.angular_acceleration>.2||l.force_rate>2.5||l.range_rate>.05||l.planar_acceleration>.05||l.integration_error_rad>3e-6||
        .174-height_amplitude<.17||.174+height_amplitude>.18||length(force_bias)>(wide?.02:.01)||length(gyro_bias)>.001||std::abs(attitude_error)>(wide?.01:.004)||std::abs(range_error)+std::abs(range_wobble)>(wide?.003:.001))throw std::runtime_error("forward scenario exceeds declared envelope");}
};
} // namespace native_qualification
