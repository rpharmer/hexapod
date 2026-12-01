#pragma once
#include "practical_joint_geometry.hpp"

namespace practical_local::native_acceleration {
constexpr size_t kInputs=14;
using Inputs=std::array<double,kInputs>;
using Covariance=std::array<Inputs,kInputs>;
// Full BODY-frame force and rotational kinematics. RPY is body relative to a
// gravity-aligned reference; yaw cancels from the vertical projection.
enum Input:size_t {Roll,Pitch,ForceX,ForceY,ForceZ,GyroX,GyroY,GyroZ,
    AlphaX,AlphaY,AlphaZ,MountX,MountY,MountZ};
struct Observation {
    double mean_mps2{},variance_m2ps4{};Inputs jacobian{};
    bool valid{},control_authority{false},uncertainty_qualified{false};
    const char* reason{"uninitialized"};
};
inline Observation project(const Inputs& mean,const Covariance& covariance,bool rotational_kinematics_supplied){
    namespace d=joint::detail;Observation out;
    const auto reject=[](const char* reason){Observation x;x.reason=reason;return x;};
    if(!rotational_kinematics_supplied)return reject("angular_acceleration_unavailable");
    for(size_t i=0;i<kInputs;++i)if(!std::isfinite(mean[i])||covariance[i][i]<0)return reject("invalid_input");
    if(!test_local::relative_navigation::detail::covariancePsd(covariance,kInputs))return reject("invalid_covariance");
    double omega2=0,alpha2=0;
    for(size_t i=0;i<3;++i){omega2+=mean[GyroX+i]*mean[GyroX+i];alpha2+=mean[AlphaX+i]*mean[AlphaX+i];
        if(std::abs(mean[MountX+i])>1)return reject("invalid_mount");}
    if(std::abs(mean[Roll])>.35||std::abs(mean[Pitch])>.35||omega2>.25||alpha2>25)return reject("outside_motion_profile");
    std::array<d::Dual,kInputs> x;
    for(size_t i=0;i<kInputs;++i){x[i]=mean[i];x[i].derivative[i]=1;}
    const d::DVector force{x[ForceX],x[ForceY],x[ForceZ]},omega{x[GyroX],x[GyroY],x[GyroZ]},
        alpha{x[AlphaX],x[AlphaY],x[AlphaZ]},r{x[MountX],x[MountY],x[MountZ]};
    const auto centripetal=d::cross(omega,d::cross(omega,r)),tangential=d::cross(alpha,r);
    d::DVector origin;
    for(size_t i=0;i<3;++i)origin[i]=force[i]-centripetal[i]-tangential[i];
    const auto world=d::rotate(origin,x[Roll],x[Pitch],d::Dual(0));
    const auto vertical=world[2]-d::Dual(9.80665);
    if(!std::isfinite(vertical.value)||std::abs(vertical.value)>20)return reject("invalid_vertical_acceleration");
    out.mean_mps2=vertical.value;
    for(size_t i=0;i<kInputs;++i){out.jacobian[i]=vertical.derivative[i];if(!std::isfinite(out.jacobian[i]))return reject("invalid_jacobian");}
    for(size_t i=0;i<kInputs;++i)for(size_t j=0;j<kInputs;++j)
        out.variance_m2ps4+=out.jacobian[i]*covariance[i][j]*out.jacobian[j];
    if(!std::isfinite(out.variance_m2ps4)||out.variance_m2ps4<=0)return reject("invalid_output_uncertainty");
    out.valid=true;out.reason="local_vertical_acceleration_geometry";return out;
}
} // namespace practical_local::native_acceleration
