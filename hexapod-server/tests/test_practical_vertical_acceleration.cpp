#include "support/practical_vertical_acceleration.hpp"
#include <iostream>
#include <random>
#include <stdexcept>

namespace a=practical_local::native_acceleration;
using V=std::array<double,3>;
namespace {
unsigned checks{};
void check(bool value,const char* reason){++checks;if(!value)throw std::runtime_error(reason);}
void near(double x,double y,double tolerance,const char* reason){check(std::isfinite(x)&&std::isfinite(y)&&std::abs(x-y)<tolerance,reason);}
V cross(V x,V y){return {x[1]*y[2]-x[2]*y[1],x[2]*y[0]-x[0]*y[2],x[0]*y[1]-x[1]*y[0]};}
V transposeRotate(V v,double r,double p){
    return {std::cos(p)*v[0]-std::sin(p)*v[2],std::sin(r)*std::sin(p)*v[0]+std::cos(r)*v[1]+std::sin(r)*std::cos(p)*v[2],
        std::cos(r)*std::sin(p)*v[0]-std::sin(r)*v[1]+std::cos(r)*std::cos(p)*v[2]};
}
a::Covariance covariance(){
    a::Covariance p{};const a::Inputs sd{.005,.005,.1,.1,.1,.01,.01,.01,.05,.05,.05,.001,.001,.001};
    for(size_t i=0;i<a::kInputs;++i)p[i][i]=sd[i]*sd[i];
    p[a::Roll][a::ForceY]=p[a::ForceY][a::Roll]=.3*sd[a::Roll]*sd[a::ForceY];
    p[a::GyroX][a::AlphaY]=p[a::AlphaY][a::GyroX]=-.2*sd[a::GyroX]*sd[a::AlphaY];return p;
}
}
int main(){try{
    std::mt19937_64 rng(0x4143435a);std::uniform_real_distribution<double> number(-.2,.2);
    const auto p=covariance();
    for(unsigned trial=0;trial<200;++trial){
        a::Inputs input{};input[a::Roll]=number(rng);input[a::Pitch]=number(rng);
        const V omega{number(rng),number(rng),number(rng)},alpha{number(rng),number(rng),number(rng)},mount{.08,-.04,.12};
        const V world_accel{number(rng),number(rng),number(rng)};
        auto body=transposeRotate({world_accel[0],world_accel[1],world_accel[2]+9.80665},input[a::Roll],input[a::Pitch]);
        const auto lever=cross(alpha,mount),spin=cross(omega,cross(omega,mount));
        for(size_t k=0;k<3;++k){input[a::ForceX+k]=body[k]+lever[k]+spin[k];input[a::GyroX+k]=omega[k];input[a::AlphaX+k]=alpha[k];input[a::MountX+k]=mount[k];}
        const auto out=a::project(input,p,true);check(out.valid,"valid vertical geometry rejected");
        near(out.mean_mps2,world_accel[2],1e-12,"gravity/mount compensation disagrees with independent force construction");
        a::Inputs finite_difference{};
        for(size_t k=0;k<a::kInputs;++k){auto plus=input,minus=input;plus[k]+=1e-6;minus[k]-=1e-6;
            finite_difference[k]=(a::project(plus,p,true).mean_mps2-a::project(minus,p,true).mean_mps2)/2e-6;
            near(finite_difference[k],out.jacobian[k],1e-8,"vertical acceleration Jacobian differs from independent finite differences");}
        double variance=0;for(size_t i=0;i<a::kInputs;++i)for(size_t j=0;j<a::kInputs;++j)variance+=finite_difference[i]*p[i][j]*finite_difference[j];
        near(out.variance_m2ps4,variance,1e-9,"shared-input covariance lost in acceleration mapping");
        check(!out.control_authority&&!out.uncertainty_qualified,"mapped geometry granted qualification");
        auto no_lever=input;for(size_t k=0;k<3;++k)no_lever[a::MountX+k]=0;
        if(trial==0)check(std::abs(a::project(no_lever,p,true).mean_mps2-world_accel[2])>1e-4,"lever-arm negative control is ineffective");
    }
    a::Inputs resting{};resting[a::ForceZ]=9.80665;
    near(a::project(resting,p,true).mean_mps2,0,1e-12,"rest gravity was treated as acceleration");
    check(!a::project(resting,p,false).valid,"missing angular acceleration silently set to zero");
    auto bad=p;bad[a::Roll][a::Pitch]=1;
    check(!a::project(resting,bad,true).valid,"asymmetric/invalid source covariance repaired silently");
    auto indefinite=p;indefinite[a::ForceZ][a::ForceZ]=-1;
    check(!a::project(resting,indefinite,true).valid,"negative covariance accepted");
    std::cout<<"{\"role\":\"body_origin_vertical_acceleration_geometry\",\"checks\":"<<checks
             <<",\"temporal_noise_model_qualified\":false,\"control_authority\":false,\"software_admission_passed\":false}\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
