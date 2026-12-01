#include "support/native_qualification_adapter.hpp"
#include "../tools/support/native_gait_forward.hpp"
#include "observation/experimental/native_imu_point.hpp"
#include <iostream>
namespace n=practical_native;namespace e=n::experimental;namespace f=native_gait_forward;
namespace {
unsigned checks{};void check(bool value,const char* reason){++checks;if(!value)throw std::runtime_error(reason);}
bool contains(n::NativeEnclosure x,double y){return x.lower<=y&&x.upper>=y;}
f::Trajectory trajectory(){std::vector<f::Knot> knots;const auto q0=f::fromRpy({.12,-.15,.7});const f::V axis{.6,.8,0};
    for(uint64_t k=0;k<=12;++k){const double t=.005*k;f::Knot p;p.time_us=1000000+k*5000;p.sequence=k+1;
        p.position={.1*t+t*t,-.04*t+.5*t*t,.174+.01*t};p.velocity={.1+2*t,-.04+t,.01};p.quaternion=f::product(q0,f::axis(axis,.3*t+5*t*t));p.omega=f::scale(axis,.3+10*t);knots.push_back(p);}return f::Trajectory(knots);}
struct Fixture {
    f::Trajectory path=trajectory();f::Geometry physical{};n::NativeEstimatorModel m=native_qualification::candidate(false,true);
    std::array<n::HistorySample,4> samples{};n::NativeVerticalMotion vertical{};n::NativeExposureHeight height{};
    Fixture(){physical.body_from_imu=f::axis({0,0,1},.2);m.geometry.body_from_imu=physical.body_from_imu;
        const auto bound=path.envelope(physical);m.temporal.force_rate_mps3=bound.force_rate;m.temporal.gyro_rate_radps2=m.inertial.angular_acceleration_bound_radps2=bound.gyro_rate;
        m.temporal.attitude_rate_radps=bound.attitude_rate;m.temporal.range_rate_mps=bound.range_rate;m.geometry.planar_acceleration_bound_mps2=bound.planar_component_acceleration;
        const auto s=path.at(1.02);const auto force=f::force(s,physical),gyro=f::rotate(f::matrix(physical.body_from_imu),s.omega,true);const auto q=f::product(s.quaternion,physical.body_from_imu);
        for(size_t role=0;role<4;++role){auto& p=samples[role];p.timing.clock_domain=m.descriptor.clock_domain;p.timing.stream=m.descriptor.streams[role];p.timing.sequence=1;
            p.timing.earliest_end_us=role==3?1020000:1019500;p.timing.latest_end_us=1020000;p.timing.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;
            p.timing.role=std::array<hexapod_bridge::timing::Role,4>{hexapod_bridge::timing::Role::Sonar,hexapod_bridge::timing::Role::ImuRaw,hexapod_bridge::timing::Role::ImuQuaternion,hexapod_bridge::timing::Role::Flow}[role];
            if(role==0)p.values[0]=f::range(s,physical);
            if(role==1)for(size_t k=0;k<3;++k){p.values[k]=force[k];p.values[k+3]=gyro[k];}
            if(role==2)for(size_t k=0;k<4;++k)p.values[k]=q[k];
            if(role==3){const auto flow=f::flow(path,physical,1,1.02);p.values[0]=flow[0]/.001;p.values[1]=flow[1]/.001;p.quality=100;p.timing.integration_us=20000;}}
        vertical.evidence=m.temporal.evidence;vertical.profile_revision=m.descriptor.profile_revision;vertical.source_epoch=m.descriptor.source_epoch;vertical.clock_domain=m.descriptor.clock_domain;
        vertical.earliest_start_us=1000000;vertical.latest_end_us=1022000;vertical.local_vertical_velocity_mps={.0099,.0101};
        height.evidence=vertical.evidence;height.profile_revision=vertical.profile_revision;height.source_epoch=vertical.source_epoch;height.clock_domain=vertical.clock_domain;
        height.geometry_sha256=m.geometry.evidence.artifact_sha256;height.earliest_start_us=1000000;height.latest_end_us=1022000;height.body_height_m={.174,.175};
    }
    e::ImuPointAccelerationSpan acceleration(uint64_t l,uint64_t r)const{return e::projectImuPointAcceleration(m.descriptor,samples[1],samples[2],m.descriptor.source_epoch,1022000,l,r,m.temporal,m.geometry,m.inertial);}
    e::ImuLeverSpan lever(uint64_t l,uint64_t r)const{return e::projectImuLever(m.descriptor,samples[1],samples[2],m.descriptor.source_epoch,1022000,l,r,m.temporal,m.geometry,m.inertial,true);}
};
void wholeSpan(){const Fixture x;const auto a=x.acceleration(1016000,1020000);const auto l=x.lever(1016000,1020000);
    check(a.available&&l.available,"typed IMU-point proof unavailable");
    for(unsigned k=0;k<=1000;++k){const auto s=x.path.at(1.016+.004*k/1000);const auto R=f::matrix(f::product(s.quaternion,x.physical.body_from_imu));auto ai=f::rotate(R,f::force(s,x.physical));ai[2]-=x.physical.gravity;
        const auto ell=f::rotate(f::matrix(s.quaternion),f::cross(s.omega,x.physical.imu_origin));
        for(size_t axis=0;axis<3;++axis){check(contains(a.imu_acceleration_mps2[axis],ai[axis]),"true IMU acceleration escaped full-span proof");check(contains(l.local_velocity_mps[axis],ell[axis]),"true lever velocity escaped full-span proof");}}
    check(a.point==e::MotionPoint::ImuOrigin&&!a.control_authority&&!a.uncertainty_qualified,"typed point or authority semantics");
    check(a.imu_acceleration_mps2[0].upper>x.m.geometry.planar_acceleration_bound_mps2,"body acceleration cap incorrectly applied to IMU-point proof");
    check(a.body_premise.evidence[0].earliest_end_us==1019500&&a.body_premise.earliest_us==1016000,"point proof renewed original source time");
    auto m=x.m;m.inertial.gravity_evidence.state=n::State::Unknown;
    check(!e::projectImuPointAcceleration(m.descriptor,x.samples[1],x.samples[2],m.descriptor.source_epoch,1022000,1016000,1020000,m.temporal,m.geometry,m.inertial).available,"unknown gravity granted point proof");
}
void recenteredWholeSpan(){const Fixture x;const auto p=e::projectRecenteredImuPointFlowSpan(x.m.descriptor,x.samples,x.m.descriptor.source_epoch,1022000,
        1016000,1020000,x.m.temporal,x.m.geometry,x.m.inertial,x.vertical,x.height);
    check(p.available&&p.recentered_offset_radps.has_value(),"recentered camera proof missing");
    for(unsigned k=0;k<=1000;++k){const auto s=x.path.at(1.016+.004*k/1000);const auto R=f::matrix(s.quaternion),C=f::matrix(x.physical.body_from_camera);
        const auto origin=f::rotate(R,x.physical.camera_origin),beam=f::rotate(R,f::rotate(C,{0,0,1}));
        const double depth=(s.position[2]+origin[2])/(-beam[2]);const auto rate=f::imageRate(s,x.physical);
        const auto ell=f::rotate(R,f::cross(s.omega,x.physical.imu_origin));
        for(size_t row=0;row<2;++row){f::V axis{};axis[row]=1;const auto world_axis=f::rotate(R,f::rotate(C,axis));
            const double c=rate[row]-(world_axis[0]*(s.velocity[0]+ell[0])+world_axis[1]*(s.velocity[1]+ell[1]))/depth;
            check(contains((*p.recentered_offset_radps)[row],c),"recentered camera offset lost full-span independent truth");}}
    auto model=x.m;model.inertial.evidence.state=n::State::Unknown;
    check(!e::projectRecenteredImuPointFlowSpan(model.descriptor,x.samples,model.descriptor.source_epoch,1022000,1016000,1020000,
        model.temporal,model.geometry,model.inertial,x.vertical,x.height).available,"unknown point calibration admitted recentered equation");
}
void solveAndReject(bool recenter=false){const Fixture x;std::vector<e::ImuPointAccelerationSpan> acceleration;std::vector<n::NativeAccelerationObservation> body_acceleration;
    std::vector<e::ImuPointFlowSpan> geometry;std::vector<e::DeclaredFlowGeometrySpan> body_geometry;
    for(uint64_t l=1000000;l<1022000;l+=1000){acceleration.push_back(x.acceleration(l,l+1000));check(acceleration.back().available,"point acceleration support missing");auto b=acceleration.back().body_premise;
        for(size_t axis=0;axis<2;++axis)b.acceleration_local_mps2[axis]=e::exposure_detail::intersect(b.acceleration_local_mps2[axis],{-x.m.geometry.planar_acceleration_bound_mps2,x.m.geometry.planar_acceleration_bound_mps2});
        body_acceleration.push_back(b);}
    for(uint64_t l=1000000;l<1020000;l+=1000){const auto b=e::projectSensorFlowSpan(x.m.descriptor,x.samples,x.m.descriptor.source_epoch,1022000,l,l+1000,x.m.temporal,x.m.geometry,x.vertical,x.height,true);
        check(b.available,"independent body geometry missing");body_geometry.push_back(b.equation);
        geometry.push_back(recenter?e::projectRecenteredImuPointFlowSpan(x.m.descriptor,x.samples,x.m.descriptor.source_epoch,1022000,l,l+1000,
            x.m.temporal,x.m.geometry,x.m.inertial,x.vertical,x.height):e::makeImuPointFlowSpan(b,x.lever(l,l+1000)));}
    e::ExposureMean identity;identity.available=true;identity.epoch=x.m.descriptor.source_epoch;identity.flow=x.samples[3].timing;identity.geometry_sha256=x.m.geometry.evidence.artifact_sha256;identity.temporal_sha256=x.m.temporal.evidence.artifact_sha256;
    std::array<n::NativeEnclosure,2> integral{};for(size_t k=0;k<2;++k){const double f=x.samples[3].values[k]*.001;integral[k]={f-3e-6,f+3e-6};}
    const auto solve=[&](const auto& a,const auto& g){return e::solveImuPointFlow(x.m.descriptor,identity,x.m.inertial.evidence.artifact_sha256,integral,g,a,1022000,true);};
    const auto p=solve(acceleration,geometry);check(p.available,"typed point integration unavailable");
    const auto body=e::solveIntegratedPointFlow(x.m.descriptor,identity,x.m.inertial.evidence.artifact_sha256,integral,body_geometry,body_acceleration,1022000,true);
    const auto lever=x.lever(1022000,1022000);const auto converted=e::chassisVelocityFromImuPoint(x.m.descriptor,p,lever,body,1022000);
    check(body.available&&converted.available,"mandatory body constraint or conversion unavailable");const auto s=x.path.at(1.022);const auto ell=f::rotate(f::matrix(s.quaternion),f::cross(s.omega,x.physical.imu_origin));
    for(size_t k=0;k<2;++k){check(contains(p.local_velocity_mps[k],s.velocity[k]+ell[k]),"point velocity lost independent reference");check(contains(converted.local_velocity_mps[k],s.velocity[k]),"chassis conversion lost independent reference");
        check(converted.local_velocity_mps[k].lower>=body.local_velocity_mps[k].lower&&converted.local_velocity_mps[k].upper<=body.local_velocity_mps[k].upper,"point result discarded body constraint");}
    for(unsigned variant=0;variant<6;++variant){auto a=acceleration;auto g=geometry;
        if(variant==0)a[5].body_premise.geometry_sha256[0]^=1;
        if(variant==1)a[5].imu_acceleration_mps2[0]={NAN,NAN};
        if(variant==2)a[5].available=false;
        if(variant==3)g[5].lever.source.epoch++;
        if(variant==4)g[5].body_equation.original_support[1].sequence++;
        if(variant==5)g[5].body_equation.evaluated_us=1022001;
        check(!solve(a,g).available,"invalid typed point witness admitted");}
    if(recenter){auto g=geometry;(*g[5].recentered_offset_radps)[0]={100,101};check(!solve(acceleration,g).available,"conflicting recentered equation hidden by fallback");
        (*g[5].recentered_offset_radps)[0]={NAN,NAN};check(!solve(acceleration,g).available,"nonfinite recentered equation admitted");}
    auto wrong=p;wrong.at_us++;check(!e::chassisVelocityFromImuPoint(x.m.descriptor,wrong,lever,body,1022000).available,"point time relabelled at chassis boundary");
    auto missing=body;missing.available=false;check(!e::chassisVelocityFromImuPoint(x.m.descriptor,p,lever,missing,1022000).available,"point result silently bypassed body constraint");
    auto conflict=body;conflict.local_velocity_mps[0]={100,101};check(!e::chassisVelocityFromImuPoint(x.m.descriptor,p,lever,conflict,1022000).available,"empty point/body intersection hidden by fallback");
    check(!e::chassisVelocityFromImuPoint(x.m.descriptor,p,lever,body,1080000).available,"current point proof silently refreshed");
}
}
int main(){try{wholeSpan();recenteredWholeSpan();solveAndReject();solveAndReject(true);std::cout<<"native_imu_point_proofs checks="<<checks<<" qualification_admitted=false hardware_io=false\n";return 0;}
catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
