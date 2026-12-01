#include "relative_navigation_sensor_model.hpp"
#include <algorithm>
#include <cmath>
namespace test_local::relative_navigation {
namespace {
double dot(const Vec3& a,const Vec3& b){return a.x*b.x+a.y*b.y+a.z*b.z;}
Vec3 vector(const std::array<double,3>& a){return {a[0],a[1],a[2]};}
bool solve(const SensorInput& in,std::array<double,2>& z,double& rate,double& range,std::string& reason){
    namespace f=hexapod_bridge::flow;
    if(!in.acquisition_interval_qualified){reason="acquisition_interval_unqualified";return false;}
    if(!in.constant_motion_over_interval){reason="interval_motion_model_unqualified";return false;}
    if(!in.mount.configured||!f::valid_mount(in.mount)||!std::isfinite(in.exposure_s)||in.exposure_s<=0||in.exposure_s>.04||
       !std::all_of(in.value.begin(),in.value.end(),[](double v){return std::isfinite(v);})){
        reason="invalid_model_input";return false;
    }
    const auto& a=in.value;const auto r=Mat3::rotY(a[7])*Mat3::rotX(a[6]);
    const auto x=vector(in.mount.x),y=vector(in.mount.y),beam=vector(f::beam(in.mount)),mount=vector(in.mount.position_m);
    const auto lx=r*x,ly=r*y,lb=r*beam;
    const double determinant=lx.x*ly.y-lx.y*ly.x;
    if(lb.z>-std::cos(.35)||std::abs(determinant)<.8||std::abs(a[6])>.35||std::abs(a[7])>.35){
        reason="tilt_or_projection_rejected";return false;
    }
    range=(a[5]+(r*mount).z)/(-lb.z);
    if(range<.08||range>6){reason="height_unavailable";return false;}
    const Vec3 omega{a[2],a[3],a[4]};const auto image=cross(omega,beam),lever=cross(omega,mount);
    const double u=range*(a[0]-dot(image,x))-dot(lever,x)-lx.z*a[8];
    const double v=range*(a[1]-dot(image,y))-dot(lever,y)-ly.z*a[8];
    const double mx=(ly.y*u-lx.y*v)/determinant,my=(-ly.x*u+lx.x*v)/determinant;
    rate=(std::sin(a[6])*a[3]+std::cos(a[6])*a[4])/std::cos(a[7]);
    if(std::abs(rate)>.5||vecNorm(omega)>.5){reason="rate_rejected";return false;}
    // Mean apparent translation over the exposure is sinc(delta/2) times the
    // midpoint level-body velocity. Map that mean to END-of-exposure coordinates.
    const double half=rate*in.exposure_s/2;
    const double sinc=std::abs(half)<1e-8?1-half*half/6:std::sin(half)/half;
    z={(std::cos(half)*mx+std::sin(half)*my)/sinc,
       (-std::sin(half)*mx+std::cos(half)*my)/sinc};
    if(!std::isfinite(z[0])||!std::isfinite(z[1])||std::hypot(z[0],z[1])>.5){reason="velocity_rejected";return false;}
    return true;
}
}
bool projectSensor(const SensorInput& input,SensorProjection& result,std::string& reason){
    SensorProjection out;
    if(!solve(input,out.level_body_velocity,out.yaw_rate,out.slant_range,reason))return false;
    for(size_t k=0;k<kInputSize;++k){
        constexpr double epsilon=1e-6;auto lo=input,hi=input;lo.value[k]-=epsilon;hi.value[k]+=epsilon;
        std::array<double,2> zl{},zh{};double rl{},rh{},unused{};
        if(!solve(lo,zl,rl,unused,reason)||!solve(hi,zh,rh,unused,reason))return false;
        for(size_t axis=0;axis<2;++axis)out.velocity_jacobian[axis][k]=(zh[axis]-zl[axis])/(2*epsilon);
        out.yaw_rate_jacobian[k]=(rh-rl)/(2*epsilon);
    }
    for(size_t axis=0;axis<2;++axis){
        out.calibration_velocity_jacobian[axis][0]=out.velocity_jacobian[axis][5];
        out.calibration_velocity_jacobian[axis][7]=out.velocity_jacobian[axis][6];
        out.calibration_velocity_jacobian[axis][8]=out.velocity_jacobian[axis][7];
    }
    out.calibration_yaw_rate_jacobian[7]=out.yaw_rate_jacobian[6];
    out.calibration_yaw_rate_jacobian[8]=out.yaw_rate_jacobian[7];
    // Mount-position and infinitesimal mount-axis rotation, expressed in BODY axes.
    // Rotation does not silently rotate the separately specified mounting position.
    constexpr double epsilon=1e-6;
    for(size_t k=0;k<6;++k){
        auto lo=input,hi=input;
        if(k<3){lo.mount.position_m[k]-=epsilon;hi.mount.position_m[k]+=epsilon;}
        else{
            const auto rm=k==3?Mat3::rotX(-epsilon):(k==4?Mat3::rotY(-epsilon):Mat3::rotZ(-epsilon));
            const auto rp=k==3?Mat3::rotX(epsilon):(k==4?Mat3::rotY(epsilon):Mat3::rotZ(epsilon));
            auto assign=[](std::array<double,3>& a,const Vec3& v){a={v.x,v.y,v.z};};
            assign(lo.mount.x,rm*vector(input.mount.x));assign(lo.mount.y,rm*vector(input.mount.y));
            assign(hi.mount.x,rp*vector(input.mount.x));assign(hi.mount.y,rp*vector(input.mount.y));
        }
        std::array<double,2> zl{},zh{};double unused{},rate{};
        if(!solve(lo,zl,rate,unused,reason)||!solve(hi,zh,rate,unused,reason))return false;
        for(size_t axis=0;axis<2;++axis)out.calibration_velocity_jacobian[axis][k+1]=(zh[axis]-zl[axis])/(2*epsilon);
    }
    result=out;reason="test_local_interval_projection";return true;
}
bool makeSensorFlow(const SensorInput& input,const SensorNoise& noise,uint64_t stream,uint64_t sequence,
                    uint64_t time,bool shared,Flow& output,SensorProjection& projection,std::string& reason,uint64_t revision){
    if(!stream||!sequence||!time){reason="invalid_identity";return false;}
    if(!std::all_of(noise.stddev.begin(),noise.stddev.end(),[](double s){return std::isfinite(s)&&s>=0&&s<=1;})){
        reason="invalid_sensor_uncertainty";return false;
    }
    if(noise.stddev[5]>0&&!noise.height_error_independent_per_exposure){
        reason="persistent_height_error_not_modeled";return false;
    }
    if(!projectSensor(input,projection,reason))return false;
    if(time<std::ceil(input.exposure_s*1000000)){reason="invalid_acquisition_interval";return false;}
    Flow candidate;candidate.stream=stream;candidate.sequence=sequence;candidate.acquisition_us=time;
    candidate.level_body_velocity_mps=projection.level_body_velocity;candidate.noise={};
    candidate.calibration_revision=revision;
    if(revision){
        candidate.calibration_velocity_model=true;
        candidate.calibration_jacobian=projection.calibration_velocity_jacobian;
        const auto& j=projection.velocity_jacobian;
        const double determinant=j[0][0]*j[1][1]-j[0][1]*j[1][0];
        if(std::abs(determinant)<1e-12){reason="calibration_velocity_projection_singular";return false;}
        constexpr double dv=.001;
        for(size_t u=0;u<2;++u){
            auto lo=input,hi=input;
            const double dx=(u==0?j[1][1]:-j[0][1])*dv/determinant;
            const double dy=(u==0?-j[1][0]:j[0][0])*dv/determinant;
            lo.value[0]-=dx;lo.value[1]-=dy;hi.value[0]+=dx;hi.value[1]+=dy;
            SensorProjection pl,ph;
            if(!projectSensor(lo,pl,reason)||!projectSensor(hi,ph,reason))return false;
            for(size_t axis=0;axis<2;++axis)for(size_t k=0;k<kCalibrationSize;++k){
                const double slope=(ph.calibration_velocity_jacobian[axis][k]-pl.calibration_velocity_jacobian[axis][k])/(2*dv);
                candidate.calibration_velocity_sensitivity[u][axis][k]=slope;
                candidate.calibration_jacobian[axis][k]-=slope*projection.level_body_velocity[u];
            }
        }
    }
    for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)for(size_t k=0;k<kInputSize;++k)
        candidate.noise[i][j]+=projection.velocity_jacobian[i][k]*projection.velocity_jacobian[j][k]*noise.stddev[k]*noise.stddev[k];
    if(shared)for(size_t i=0;i<2;++i)for(size_t k=0;k<kInputSize;++k)
        candidate.cross[4][i]-=input.exposure_s*projection.yaw_rate_jacobian[k]*projection.velocity_jacobian[i][k]*noise.stddev[k]*noise.stddev[k];
    if(candidate.noise[0][0]<=0||candidate.noise[1][1]<=0){reason="missing_measurement_uncertainty";return false;}
    output=candidate;reason="test_local_interval_covariance";return true;
}
}
