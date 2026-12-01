// Independent continuous-trajectory algebra screen, not an estimator/control
// mode. An IMU-point state must be transformed back to the chassis explicitly.
#include "../tools/support/native_gait_forward.hpp"
#include <iostream>
namespace f=native_gait_forward;
namespace {
unsigned checks{};void near(double a,double b,double tolerance,const char* reason){++checks;if(!std::isfinite(a)||!std::isfinite(b)||std::abs(a-b)>tolerance)throw std::runtime_error(reason);}
f::Trajectory trajectory(bool changing_axis=false){std::vector<f::Knot> knots;const auto q0=f::fromRpy({.12,-.15,.7});const f::V axis{.6,.8,0};
    for(uint64_t k=0;k<=12;++k){const double t=.005*k;f::Knot p;p.time_us=1000000+k*5000;p.sequence=k+1;
        p.position={.1*t+t*t, -.04*t+.5*t*t,.174+.01*t};p.velocity={.1+2*t,-.04+t,.01};
        p.quaternion=f::product(q0,f::axis(axis,.3*t+5*t*t));p.omega=f::scale(axis,.3+10*t);
        if(changing_axis){const double a=.3*t+5*t*t,b=-.2*t+2*t*t,ad=.3+10*t,bd=-.2+4*t;
            p.quaternion=f::product(f::product(q0,f::axis({1,0,0},a)),f::axis({0,1,0},b));p.omega={ad*std::cos(b),bd,ad*std::sin(b)};}
        knots.push_back(p);}return f::Trajectory(knots);
}
f::V leverVelocity(const f::State& s,const f::Geometry& g){return f::rotate(f::matrix(s.quaternion),f::cross(s.omega,g.imu_origin));}
f::V leverAcceleration(const f::State& s,const f::Geometry& g){return f::rotate(f::matrix(s.quaternion),f::add(f::cross(s.alpha,g.imu_origin),f::cross(s.omega,f::cross(s.omega,g.imu_origin))));}
void identities(){auto g=f::Geometry{};g.body_from_imu=f::axis({0,0,1},.2);const auto path=trajectory();
    for(unsigned k=0;k<=200;++k){const double t=1.01+.04*k/200;const auto s=path.at(t);
        const auto L=leverVelocity(s,g),D=leverAcceleration(s,g),vi=f::add(s.velocity,L),ai=f::add(s.acceleration,D);
        const auto force=f::force(s,g);const auto imu_to_local=f::matrix(f::product(s.quaternion,g.body_from_imu));auto observed_ai=f::rotate(imu_to_local,force);observed_ai[2]-=g.gravity;
        const auto point=[&](double time){const auto p=path.at(time);return f::add(p.position,f::rotate(f::matrix(p.quaternion),g.imu_origin));};
        const auto before=point(t-2e-6),center=point(t),after=point(t+2e-6);
        for(size_t axis=0;axis<3;++axis){near(observed_ai[axis],ai[axis],1e-10,"specific force is not IMU-point acceleration");
            near((after[axis]-before[axis])/4e-6,vi[axis],1e-7,"independent IMU-point position derivative");
            near((after[axis]-2*center[axis]+before[axis])/4e-12,ai[axis],8e-5,"independent IMU-point second derivative");
            near(vi[axis]-L[axis],s.velocity[axis],1e-13,"IMU velocity relabelled as chassis velocity");}
        auto zero=s;zero.velocity[0]=zero.velocity[1]=0;const auto body_c=f::imageRate(zero,g),image=f::imageRate(s,g);
        auto x=zero,y=zero;x.velocity[0]=1;y.velocity[1]=1;const auto ix=f::imageRate(x,g),iy=f::imageRate(y,g);
        for(size_t row=0;row<2;++row){const double ax=ix[row]-body_c[row],ay=iy[row]-body_c[row];
            const double imu_c=body_c[row]-ax*L[0]-ay*L[1];near(ax*vi[0]+ay*vi[1]+imu_c,image[row],1e-12,"IMU-point flow offset/vertical/lever identity");}
    }
    f::V impulse{};constexpr unsigned panels=2000;const double start=1.015,end=1.045,dt=(end-start)/panels;
    for(unsigned k=0;k<=panels;++k){const auto p=path.at(start+k*dt);const auto D=leverAcceleration(p,g);const double weight=k==0||k==panels?1:(k%2?4:2);
        for(size_t axis=0;axis<3;++axis)impulse[axis]+=weight*D[axis]*dt/3;}
    const auto a=leverVelocity(path.at(start),g),b=leverVelocity(path.at(end),g);
    for(size_t axis=0;axis<3;++axis)near(impulse[axis],b[axis]-a[axis],1e-8,"lever acceleration integral must equal endpoint lever velocity difference");
}
void weighted(bool changing_axis){const auto path=trajectory(changing_axis);f::Geometry g;g.body_from_imu=f::axis({0,0,1},.2);
    g.body_from_camera=f::product(g.body_from_camera,f::axis({0,1,0},.08));
    constexpr double start=1.015,end=1.045;constexpr unsigned panels=200,inner_panels=64;
    const auto endpoint=path.at(end);const auto ell_end=leverVelocity(endpoint,g);
    std::array<double,4> integrated_A{};std::array<double,2> body{},imu{},weighted_ell{},direct_acceleration{};
    for(unsigned k=0;k<=panels;++k){const double time=start+(end-start)*k/panels;const auto s=path.at(time);const auto ell=leverVelocity(s,g);
        const auto R=f::matrix(s.quaternion),C=f::matrix(g.body_from_camera);const auto origin=f::rotate(R,g.camera_origin),beam=f::rotate(R,f::rotate(C,{0,0,1}));
        const double depth=(s.position[2]+origin[2])/(-beam[2]),weight=(k==0||k==panels?1:(k%2?4:2))*(end-start)/(3*panels);
        f::V integral_acceleration{};
        for(unsigned j=0;j<=inner_panels;++j){const auto p=path.at(time+(end-time)*j/inner_panels);const double w=(j==0||j==inner_panels?1:(j%2?4:2))*(end-time)/(3*inner_panels);
            for(size_t axis=0;axis<3;++axis)integral_acceleration[axis]+=p.acceleration[axis]*w;}
        for(size_t row=0;row<2;++row){f::V axis{};axis[row]=1;const auto a=f::rotate(R,f::rotate(C,axis));
            for(size_t col=0;col<2;++col){const double factor=weight*a[col]/depth;integrated_A[2*row+col]+=factor;
                body[row]+=factor*(endpoint.velocity[col]-s.velocity[col]);imu[row]+=factor*(endpoint.velocity[col]+ell_end[col]-s.velocity[col]-ell[col]);
                weighted_ell[row]+=factor*ell[col];direct_acceleration[row]+=factor*integral_acceleration[col];}}
    }
    double omitted=0;for(size_t row=0;row<2;++row){const double endpoint_term=integrated_A[2*row]*ell_end[0]+integrated_A[2*row+1]*ell_end[1];
        near(body[row],imu[row]-endpoint_term+weighted_ell[row],1e-12,"changing-camera weighted lever identity");
        near(body[row],direct_acceleration[row],1e-8,"independent nested acceleration quadrature");omitted=std::max(omitted,std::abs(body[row]-(imu[row]-endpoint_term)));}
    near(omitted>1e-5?1:0,1,0,"test does not detect incorrectly dropped weighted lever term");
}
}
int main(){try{identities();weighted(false);weighted(true);std::cout<<"native_imu_point_kinematics checks="<<checks<<" weighted_body_IMU_identity_tested=true estimator_implemented=false qualification_admitted=false hardware_io=false\n";return 0;}
catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}
