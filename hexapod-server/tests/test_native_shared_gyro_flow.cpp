#include "support/native_qualification_adapter.hpp"
#include "../tools/support/native_gait_forward.hpp"
#include "observation/experimental/native_shared_gyro_flow.hpp"
#include "observation/experimental/native_coupled_motion.hpp"
#include <iostream>
namespace n=practical_native;namespace e=n::experimental;namespace f=native_gait_forward;
namespace {
unsigned checks{};void check(bool value,const char* reason){++checks;if(!value)throw std::runtime_error(reason);}
bool contains(n::NativeEnclosure x,double y){return x.lower<=y&&x.upper>=y;}
f::Trajectory trajectory(){std::vector<f::Knot> knots;
    for(uint64_t k=0;k<=12;++k){const double t=.005*k,r=.12+.2*t+.4*t*t,p=-.15+.1*t-.2*t*t;
        f::Knot x;x.time_us=1000000+k*5000;x.sequence=k+1;x.position={.1*t+t*t,-.04*t+.5*t*t,.174+.01*t};x.velocity={.1+2*t,-.04+t,.01};
        x.quaternion=f::fromRpy({r,p,.7+.3*t});const double rd=.2+.8*t,pd=.1-.4*t;
        x.omega={rd-.3*std::sin(p),pd*std::cos(r)+.3*std::sin(r)*std::cos(p),-pd*std::sin(r)+.3*std::cos(r)*std::cos(p)};knots.push_back(x);}
    return f::Trajectory(knots);
}
struct Fixture {
    f::Trajectory path=trajectory();f::Geometry physical{};n::NativeEstimatorModel m=native_qualification::candidate(false,true);
    std::array<n::HistorySample,4> samples{};n::NativeVerticalMotion vertical{};n::NativeExposureHeight height{};
    n::HistorySample first{},last{};e::ExposureMean identity{};
    uint64_t uncertainty{};double actual_end{};
    n::HistorySample attitude(double time,uint64_t sequence)const{n::HistorySample p;const auto& d=m.descriptor;auto& t=p.timing;
        t.role=hexapod_bridge::timing::Role::ImuQuaternion;t.clock_domain=d.clock_domain;t.stream=d.streams[2];t.sequence=sequence;
        t.earliest_end_us=uint64_t(std::llround(time*1e6))-100;t.latest_end_us=t.earliest_end_us+200;t.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;
        const auto q=f::product(f::product(f::conjugate(m.geometry.local_from_vendor),path.at(time).quaternion),physical.body_from_imu);
        for(size_t k=0;k<4;++k)p.values[k]=q[k];
        return p;
    }
    Fixture(uint64_t uncertain=0,double end=1.03):uncertainty(uncertain),actual_end(end){
        physical.body_from_imu=f::axis({0,0,1},.2);m.geometry.body_from_imu=physical.body_from_imu;m.geometry.local_from_vendor=f::axis({0,1,0},-.2);
        const auto bounds=path.envelope(physical);m.temporal.force_rate_mps3=bounds.force_rate;m.temporal.range_rate_mps=bounds.range_rate;
        m.temporal.gyro_rate_radps2=m.inertial.angular_acceleration_bound_radps2=500;m.temporal.attitude_rate_radps=bounds.attitude_rate;
        m.geometry.planar_acceleration_bound_mps2=bounds.planar_component_acceleration;
        const auto s=path.at(1.03);const auto force=f::force(s,physical),gyro=f::rotate(f::matrix(physical.body_from_imu),s.omega,true);
        for(size_t role=0;role<4;++role){auto& p=samples[role];auto& t=p.timing;t.clock_domain=m.descriptor.clock_domain;t.stream=m.descriptor.streams[role];t.sequence=20;
            t.earliest_end_us=t.latest_end_us=1030000;t.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;
            t.role=std::array<hexapod_bridge::timing::Role,4>{hexapod_bridge::timing::Role::Sonar,hexapod_bridge::timing::Role::ImuRaw,hexapod_bridge::timing::Role::ImuQuaternion,hexapod_bridge::timing::Role::Flow}[role];
            if(role==0)p.values[0]=f::range(s,physical);
            if(role==1)for(size_t k=0;k<3;++k){p.values[k]=force[k];p.values[k+3]=gyro[k];}
            if(role==2)p=attitude(1.03,20);
            if(role==3){const auto value=f::flow(path,physical,actual_end-.02,actual_end);p.values[0]=value[0]/.001;p.values[1]=value[1]/.001;p.quality=100;t.integration_us=20000;t.latest_end_us+=uncertainty;}}
        first=attitude(1.01,10);last=attitude(1.03,20);
        vertical.evidence=m.temporal.evidence;vertical.profile_revision=m.descriptor.profile_revision;vertical.source_epoch=m.descriptor.source_epoch;vertical.clock_domain=m.descriptor.clock_domain;
        vertical.earliest_start_us=1000000;vertical.latest_end_us=1033000;vertical.local_vertical_velocity_mps={.0099,.0101};
        height.evidence=vertical.evidence;height.profile_revision=vertical.profile_revision;height.source_epoch=vertical.source_epoch;height.clock_domain=vertical.clock_domain;
        height.geometry_sha256=m.geometry.evidence.artifact_sha256;height.earliest_start_us=1000000;height.latest_end_us=1033000;height.body_height_m={.174,.175};
        identity.available=true;identity.flow=samples[3].timing;identity.epoch=m.descriptor.source_epoch;identity.geometry_sha256=m.geometry.evidence.artifact_sha256;identity.temporal_sha256=m.temporal.evidence.artifact_sha256;
    }
    std::vector<e::SharedBodyFlowSpan> spans()const{std::vector<e::SharedBodyFlowSpan> out;
        for(uint64_t l=1010000;l<1030000+uncertainty;l+=1000)out.push_back(e::projectSharedBodyFlowSpan(m.descriptor,samples,m.descriptor.source_epoch,1033000,l,std::min(l+1000,1030000+uncertainty),m.temporal,m.geometry,vertical,height));
        return out;}
    e::SharedBodyFlowIntegral integral(const std::vector<e::SharedBodyFlowSpan>& p)const{return e::projectSharedBodyFlowIntegral(m.descriptor,identity,p,first,last,1033000,m.temporal,m.geometry);}
    f::V offset(double time)const{const auto s=path.at(time);const auto R=f::matrix(s.quaternion),C=f::matrix(physical.body_from_camera);
        const auto origin=f::rotate(R,physical.camera_origin),beam=f::rotate(R,f::rotate(C,{0,0,1}));const auto rate=f::imageRate(s,physical);const double depth=(s.position[2]+origin[2])/(-beam[2]);f::V result{};
        for(size_t row=0;row<2;++row){f::V axis{};axis[row]=1;const auto w=f::rotate(R,f::rotate(C,axis));result[row]=rate[row]-(w[0]*s.velocity[0]+w[1]*s.velocity[1])/depth;}return result;}
};
void physical(uint64_t uncertainty,double actual_end=1.03,bool shared_height=false){const Fixture x(uncertainty,actual_end);const auto spans=x.spans();
    const auto height_difference=e::projectNativeHeightDifference(x.m.descriptor,x.samples[0],x.first,x.last,x.m.descriptor.source_epoch,1033000,1010000,1030000,uncertainty,x.m.temporal,x.m.geometry);
    check(height_difference.available,"source-pinned height difference unavailable");
    const auto proof=e::projectSharedBodyFlowIntegral(x.m.descriptor,x.identity,spans,x.first,x.last,1033000,x.m.temporal,x.m.geometry,shared_height?&height_difference:nullptr);
    check(proof.available,"shared exposure offset unavailable");
    for(const auto& p:spans)for(unsigned sample=0;sample<=4;++sample){const double time=(double(p.body.equation.start_us)+(p.body.equation.end_us-p.body.equation.start_us)*sample/4.)*1e-6;
        const auto s=x.path.at(time);const auto c=x.offset(time);
        for(size_t row=0;row<2;++row){auto value=p.nongyro_offset_radps[row];for(size_t k=0;k<3;++k)value=value+p.gyro_coefficient[3*row+k]*n::NativeEnclosure{s.omega[k],s.omega[k]};
            check(contains(value,c[row]),"shared gyro coefficient or nongyro term lost independent whole-span point truth");}}
    for(unsigned which=0;which<=10;++which){const double end=1.03+double(uncertainty)*1e-6*which/10,start=end-.02;f::V sum{};
        check(contains(height_difference.difference_m,x.path.at(end).position[2]-x.path.at(start).position[2]),"height displacement lost allowed exposure endpoint");
        constexpr unsigned panels=400;for(unsigned k=0;k<=panels;++k){const double time=start+.02*k/panels;const auto c=x.offset(time);const double weight=k==0||k==panels?1:(k%2?4:2);
            for(size_t row=0;row<2;++row)sum[row]+=weight*c[row]*.02/(3*panels);}
        for(size_t row=0;row<2;++row)check(contains(proof.equation.angular_integral_rad[row],sum[row]),"true offset integral escaped uncertain-exposure union");}
    bool narrower=false;for(size_t row=0;row<2;++row){const auto a=proof.equation.angular_integral_rad[row],b=proof.direct_offset_integral_rad[row];check(a.lower>=b.lower&&a.upper<=b.upper,"shared proof discarded original offset constraint");narrower=narrower||(a.upper-a.lower<(b.upper-b.lower)*.8);}
    check(narrower,"shared attitude constraint has no leverage in intended unit regime");
    std::vector<n::NativeAccelerationObservation> acceleration;
    for(uint64_t l=1010000;l<1033000;l+=1000){auto a=n::projectNativeAcceleration(x.m.descriptor,x.samples[1],x.samples[2],x.m.descriptor.source_epoch,1033000,l,l+1000,x.m.temporal,x.m.geometry,x.m.inertial);
        for(size_t k=0;k<2;++k)a.acceleration_local_mps2[k]=e::exposure_detail::intersect(a.acceleration_local_mps2[k],{-x.m.geometry.planar_acceleration_bound_mps2,x.m.geometry.planar_acceleration_bound_mps2});
        acceleration.push_back(a);}
    std::array<n::NativeEnclosure,2> angle{};for(size_t k=0;k<2;++k){const double a=x.samples[3].values[k]*.001;angle[k]={a-3e-6,a+3e-6};}
    const auto solved=e::solveWithSharedBodyFlowIntegral(x.m.descriptor,x.identity,x.m.inertial.evidence.artifact_sha256,angle,proof,acceleration,1033000);
    check(solved.available,"shared offset solver unavailable");const auto truth=x.path.at(1.033);for(size_t k=0;k<2;++k)check(contains(solved.local_velocity_mps[k],truth.velocity[k]),"shared offset solve lost chassis velocity");
    check(solved.algebra_budget.available&&solved.algebra_budget.diagnostic_only&&!solved.algebra_budget.control_authority,"algebra budget missing or granted authority");
    std::array<double,4> integrated_A{};f::V integrated_motion{};const auto endpoint=x.path.at(actual_end);
    constexpr unsigned panels=400;
    for(unsigned k=0;k<=panels;++k){const double time=actual_end-.02+.02*k/panels;const auto s=x.path.at(time);const auto R=f::matrix(s.quaternion),C=f::matrix(x.physical.body_from_camera);
        const auto origin=f::rotate(R,x.physical.camera_origin),beam=f::rotate(R,f::rotate(C,{0,0,1}));const double depth=(s.position[2]+origin[2])/(-beam[2]);
        const double weight=(k==0||k==panels?1:(k%2?4:2))*.02/(3*panels);
        for(size_t row=0;row<2;++row){f::V axis{};axis[row]=1;const auto w=f::rotate(R,f::rotate(C,axis));
            for(size_t col=0;col<2;++col){integrated_A[2*row+col]+=weight*w[col]/depth;integrated_motion[row]+=weight*w[col]/depth*(endpoint.velocity[col]-s.velocity[col]);}}}
    for(size_t k=0;k<4;++k)check(contains(solved.algebra_budget.matrix[k],integrated_A[k]),"budget integrated matrix lost independent truth");
    for(size_t k=0;k<2;++k){check(contains(solved.algebra_budget.motion[k],integrated_motion[k]),"budget acceleration-motion integral lost independent truth");
        check(contains(solved.algebra_budget.after[k],truth.velocity[k]-endpoint.velocity[k]),"budget post-exposure transport lost independent truth");}
    for(unsigned variant=0;variant<9;++variant){auto bad=proof;
        if(variant==0)bad.original_spans[5].gyro_coefficient[0]={NAN,NAN};
        if(variant==1)bad.original_attitude_integral.original_attitude[0].clock_domain[0]^=1;
        if(variant==2)bad.equation.geometry_sha256[0]^=1;
        if(variant==3)bad.original_spans[5].available=false;
        if(variant==4)bad.equation.angular_integral_rad[0]={100,101};
        if(variant==5)bad.original_attitude_integral.start_us++;
        if(variant==6)bad.original_spans[5].body.original_support[1].sequence=0;
        if(variant==7)bad.original_attitude_integral.bound.available=false;
        if(variant==8)bad.original_attitude_integral.bound.integral_rad[0]={NAN,NAN};
        check(!e::solveWithSharedBodyFlowIntegral(x.m.descriptor,x.identity,x.m.inertial.evidence.artifact_sha256,angle,bad,acceleration,1033000).available,"invalid shared-exposure proof admitted");}
    check(!e::solveWithSharedBodyFlowIntegral(x.m.descriptor,x.identity,x.m.inertial.evidence.artifact_sha256,angle,proof,acceleration,1090000).available,"expired shared-exposure proof renewed");
    if(shared_height)for(unsigned variant=0;variant<6;++variant){auto bad=proof;auto& h=*bad.original_height_difference;
        if(variant==0)h.difference_m={NAN,NAN};
        if(variant==1)h.available=false;
        if(variant==2)h.shift_us++;
        if(variant==3)h.original_support[0].clock_domain[0]^=1;
        if(variant==4)bad.original_height_difference.reset();
        if(variant==5)bad.requires_height_difference=false;
        check(!e::solveWithSharedBodyFlowIntegral(x.m.descriptor,x.identity,x.m.inertial.evidence.artifact_sha256,angle,bad,acceleration,1033000).available,"invalid shared height prerequisite hidden by fallback");}
    check(!proof.control_authority&&!solved.uncertainty_qualified,"shared exposure granted authority");
    std::cout<<"shared_gyro_exposure uncertainty_us="<<uncertainty<<" shared_height="<<shared_height<<" offset_width="<<proof.equation.angular_integral_rad[0].upper-proof.equation.angular_integral_rad[0].lower<<" original_width="<<proof.direct_offset_integral_rad[0].upper-proof.direct_offset_integral_rad[0].lower<<'\n';
}
void coupled(uint64_t uncertainty,double actual_end,bool integrated_impulse=false){const Fixture x(uncertainty,actual_end);const auto geometry=x.spans();const auto offset=x.integral(geometry);
    const auto samplesAt=[&](uint64_t at){const auto acquired=std::min<uint64_t>(1030000,1000000+((at-1000000+2500)/5000)*5000);const auto s=x.path.at(double(acquired)*1e-6);
        auto att=x.attitude(double(acquired)*1e-6,acquired/5000);auto raw=att;raw.timing.role=hexapod_bridge::timing::Role::ImuRaw;raw.timing.stream=x.m.descriptor.streams[1];
        const auto f=f::force(s,x.physical),w=f::rotate(f::matrix(x.physical.body_from_imu),s.omega,true);
        for(size_t k=0;k<3;++k){raw.values[k]=f[k];raw.values[k+3]=w[k];}return std::array<n::HistorySample,2>{raw,att};};
    std::vector<e::ImuPointAccelerationSpan> force;std::vector<e::ImuLeverSpan> levers;std::vector<e::ImuPointImpulseSpan> impulses;
    for(const auto& g:geometry){const auto l=g.body.equation.start_us,r=g.body.equation.end_us;const auto p=samplesAt(l+(r-l)/2);
        const auto impulse=e::projectImuPointImpulse(x.m.descriptor,p[0],p[1],x.m.descriptor.source_epoch,1033000,l,r,x.m.temporal,x.m.geometry,x.m.inertial);
        check(impulse.available,"IMU acceleration integral unavailable");
        const auto left=x.path.at(double(l)*1e-6),right=x.path.at(double(r)*1e-6);
        const auto ell_l=f::rotate(f::matrix(left.quaternion),f::cross(left.omega,x.physical.imu_origin)),ell_r=f::rotate(f::matrix(right.quaternion),f::cross(right.omega,x.physical.imu_origin));
        const auto dt=e::exposure_detail::seconds(r-l);
        for(size_t axis=0;axis<3;++axis){check(contains(impulse.delta_velocity_mps[axis],(right.velocity[axis]-left.velocity[axis])+(ell_r[axis]-ell_l[axis])),"integrated IMU acceleration lost independent velocity increment");
            const auto old=impulse.original.imu_acceleration_mps2[axis]*dt;check(impulse.delta_velocity_mps[axis].lower>=old.lower&&impulse.delta_velocity_mps[axis].upper<=old.upper,"acceleration integral discarded original whole-span proof");}
        force.push_back(impulse.original);if(integrated_impulse)impulses.push_back(impulse);}
    for(size_t k=0;k<=geometry.size();++k){const auto at=k==geometry.size()?1030000+uncertainty:geometry[k].body.equation.start_us;const auto p=samplesAt(at);
        levers.push_back(e::projectImuLever(x.m.descriptor,p[0],p[1],x.m.descriptor.source_epoch,1033000,at,at,x.m.temporal,x.m.geometry,x.m.inertial,true));}
    const auto motion=e::projectCoupledBodyMotion(x.m.descriptor,x.identity,x.m.inertial.evidence.artifact_sha256,geometry,force,levers,x.m.geometry,1033000,impulses);
    check(motion.available,"coupled body motion unavailable");check(motion.contracted_body_nodes>0,"coupled fixture does not exercise interval contraction");
    const auto endpoint=x.path.at(double(1030000+uncertainty)*1e-6);const auto last_ell=f::rotate(f::matrix(endpoint.quaternion),f::cross(endpoint.omega,x.physical.imu_origin));
    for(size_t k=0;k<=geometry.size();++k){const auto at=k==geometry.size()?1030000+uncertainty:geometry[k].body.equation.start_us;const auto s=x.path.at(double(at)*1e-6);
        const auto ell=f::rotate(f::matrix(s.quaternion),f::cross(s.omega,x.physical.imu_origin));
        for(size_t axis=0;axis<2;++axis){check(contains(motion.body_increment[k][axis],s.velocity[axis]-endpoint.velocity[axis]),"contractor lost body node truth");
            check(contains(motion.imu_increment[k][axis],(s.velocity[axis]-endpoint.velocity[axis])+(ell[axis]-last_ell[axis])),"contractor lost IMU node truth");
            check(contains(motion.lever_velocity[k][axis],ell[axis]),"contractor lost lever truth");}}
    for(unsigned sample=0;sample<=10;++sample){const double end=1.03+double(uncertainty)*1e-6*sample/10;const auto finish=x.path.at(end);std::array<double,2> H{};constexpr unsigned panels=400;
        for(unsigned k=0;k<=panels;++k){const auto s=x.path.at(end-.02+.02*k/panels);const auto R=f::matrix(s.quaternion),C=f::matrix(x.physical.body_from_camera);
            const auto origin=f::rotate(R,x.physical.camera_origin),beam=f::rotate(R,f::rotate(C,{0,0,1}));const double depth=(s.position[2]+origin[2])/(-beam[2]);const double weight=(k==0||k==panels?1:(k%2?4:2))*.02/(3*panels);
            for(size_t row=0;row<2;++row){f::V axis{};axis[row]=1;const auto a=f::rotate(R,f::rotate(C,axis));
                for(size_t col=0;col<2;++col)H[row]+=weight*a[col]/depth*(finish.velocity[col]-s.velocity[col]);}}
        for(size_t row=0;row<2;++row)check(contains(motion.equation.angular_integral_rad[row],H[row]),"coupled motion lost full uncertain-endpoint integral truth");}
    std::vector<n::NativeAccelerationObservation> body;for(uint64_t l=1010000;l<1033000;l+=1000){const auto p=samplesAt(l+500);
        auto a=n::projectNativeAcceleration(x.m.descriptor,p[0],p[1],x.m.descriptor.source_epoch,1033000,l,l+1000,x.m.temporal,x.m.geometry,x.m.inertial);
        for(size_t axis=0;axis<2;++axis)a.acceleration_local_mps2[axis]=e::exposure_detail::intersect(a.acceleration_local_mps2[axis],{-x.m.geometry.planar_acceleration_bound_mps2,x.m.geometry.planar_acceleration_bound_mps2});
        body.push_back(a);}
    std::array<n::NativeEnclosure,2> angle{};for(size_t k=0;k<2;++k){const double a=x.samples[3].values[k]*.001;angle[k]={a-3e-6,a+3e-6};}
    const auto solve=[&](const auto& p){return e::solveWithCoupledBodyMotion(x.m.descriptor,x.identity,x.m.inertial.evidence.artifact_sha256,angle,offset,p,body,1033000);};
    const auto solved=solve(motion),old=e::solveWithSharedBodyFlowIntegral(x.m.descriptor,x.identity,x.m.inertial.evidence.artifact_sha256,angle,offset,body,1033000);
    check(solved.available&&old.available,"coupled integrated solve unavailable");const auto truth=x.path.at(1.033);
    for(size_t k=0;k<2;++k)check(contains(solved.local_velocity_mps[k],truth.velocity[k]),"coupled solve lost current chassis truth");
    for(unsigned variant=0;variant<10;++variant){auto bad=motion;
        if(variant==0)bad.original_acceleration[5].available=false;
        if(variant==1)bad.original_levers[5].source.evidence[0].clock_domain[0]^=1;
        if(variant==2)bad.original_acceleration[5].body_premise.earliest_us++;
        if(variant==3)bad.equation.angular_integral_rad[0]={100,101};
        if(variant==4)bad.original_body_acceleration_cap_mps2=NAN;
        if(variant==5)bad.count--;
        if(variant==6)bad.body_increment[5][0]={NAN,NAN};
        if(variant==7)bad.equation.inertial_sha256[0]^=1;
        if(variant==8)bad.original_levers[5].source.earliest_us++;
        if(variant==9)bad.passes=0;
        check(!solve(bad).available,"invalid coupled constraint admitted or silently bypassed");}
    check(!solved.uncertainty_qualified&&!motion.control_authority,"coupled motion granted authority");
    if(integrated_impulse)for(unsigned variant=0;variant<6;++variant){auto bad=motion;
        if(variant==0)bad.original_impulses.reset();
        if(variant==1)bad.requires_impulses=false;
        if(variant==2)(*bad.original_impulses)[3].delta_velocity_mps[0]={NAN,NAN};
        if(variant==3)(*bad.original_impulses)[3].original.body_premise.evidence[0].sequence++;
        if(variant==4)(*bad.original_impulses)[3].available=false;
        if(variant==5)(*bad.original_impulses)[3].original.imu_acceleration_mps2[0]={NAN,NAN};
        check(!solve(bad).available,"missing or corrupt acceleration integral hidden by fallback");}
    std::cout<<"coupled_motion uncertainty_us="<<uncertainty<<" integrated_impulse="<<integrated_impulse<<" contracted_nodes="<<motion.contracted_body_nodes<<" H_width="<<solved.algebra_budget.motion[0].upper-solved.algebra_budget.motion[0].lower
        <<" old_H_width="<<old.algebra_budget.motion[0].upper-old.algebra_budget.motion[0].lower<<'\n';
}
}
int main(){try{physical(0);physical(1000);physical(1000,1.0305);physical(1000,1.031);physical(0,1.03,true);physical(1000,1.0305,true);physical(1000,1.031,true);coupled(0,1.03);coupled(1000,1.0305);coupled(1000,1.031);coupled(0,1.03,true);coupled(1000,1.0305,true);coupled(1000,1.031,true);std::cout<<"native_shared_gyro_flow checks="<<checks<<" qualification_admitted=false hardware_io=false\n";return 0;}
catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}
