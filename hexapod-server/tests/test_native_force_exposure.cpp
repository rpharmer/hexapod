#include "support/native_qualification_adapter.hpp"
#include "observation/experimental/native_force_exposure.hpp"
#include "../tools/support/native_gait_forward.hpp"
#include <iostream>
namespace n=practical_native;namespace e=n::experimental;namespace f=native_gait_forward;
unsigned checks{};
void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
bool contains(n::NativeEnclosure box,double value){return box.lower<=value&&value<=box.upper;}
e::ForceExposureContract contract(const n::NativeEstimatorModel& m){
    e::ForceExposureContract c;c.descriptor=m.descriptor;c.stream[0]=91;c.declaration_sha256[0]=71;
    c.geometry_sha256=m.geometry.evidence.artifact_sha256;c.temporal_sha256=m.temporal.evidence.artifact_sha256;c.inertial_sha256=m.inertial.evidence.artifact_sha256;
    c.semantics=e::ForceExposureSemantics::UniformSensorAxisIntegral;c.units=e::ForceExposureUnits::MetresPerSecond;
    c.maximum_duration_us=10000;c.maximum_age_us=50000;c.integral_norm_error_mps=1e-7;c.true_specific_force_norm_bound_mps2=30;return c;
}
e::SpecificForceExposure packet(const e::ForceExposureContract& c,uint64_t start,uint64_t end){
    e::SpecificForceExposure p;p.stream=c.stream;p.clock_domain=c.descriptor.clock_domain;p.declaration_sha256=c.declaration_sha256;
    p.profile_revision=c.descriptor.profile_revision;p.epoch=c.descriptor.source_epoch;p.sequence=(start-1000000)/5000+1;
    p.start_us=start;p.end_us=end;p.received_us=end+2000;p.semantics=c.semantics;p.units=c.units;return p;
}
n::HistorySample attitude(const n::NativeEstimatorModel& m,uint64_t time,f::Q q={1,0,0,0}){
    n::HistorySample sample;auto& t=sample.timing;t.clock_domain=m.descriptor.clock_domain;t.stream=m.descriptor.streams[2];
    t.earliest_end_us=t.latest_end_us=time;t.sequence=(time-1000000)/5000+1;t.role=hexapod_bridge::timing::Role::ImuQuaternion;
    t.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;for(size_t j=0;j<4;++j)sample.values[j]=q[j];return sample;
}
void pulses(){auto m=native_qualification::candidate(false,true);const auto c=contract(m);
    for(int sign:{-1,1}){e::ForceExposureSession session(c,m);
        for(uint64_t k=0;k<20;++k){const auto start=1000000+k*5000,end=start+5000;auto p=packet(c,start,end);
            const double amplitude=sign*((k/4)%2?-9.5:9.5),delta=amplitude*.005*2/3;
            p.sensor_axis_integral_mps={delta,0,9.80665*.005};
            const auto result=session.process(p,attitude(m,start),end+2000);
            check(result.available&&result.point==e::MotionPoint::ImuOrigin,"valid explicit force exposure rejected/relabelled");
            check(contains(result.local_delta_velocity_mps[0],delta)&&contains(result.local_delta_velocity_mps[2],0),"exact polynomial impulse/gravity containment");
            check(!contains(result.local_delta_velocity_mps[0],-delta),"explicit impulse failed to distinguish periodic signs");
            check(!result.control_authority&&!result.native_qualified&&!result.uncertainty_qualified,"test-local exposure granted authority");}}
}
double difference(double(*function)(double),double start,double end,double frequency){return (function(frequency*end)-function(frequency*start))/frequency;}
void changing(){auto m=native_qualification::candidate(false,true);m.temporal.attitude_rate_radps=5;const auto c=contract(m);
    // Independent analytic force: f_sensor=(0,0,g), R=Rz(2t)Rx(3t).
    // Its inertial IMU-point acceleration is R*f_sensor-gravity, even when
    // the fixed nonzero IMU origin requires different chassis translation.
    e::ForceExposureSession session(c,m);double missing_rotation_error=0;
    for(uint64_t k=0;k<100;++k){const auto start=1000000+k*5000,end=start+5000;const double a=k*.005,b=(k+1)*.005,g=9.80665;
        auto p=packet(c,start,end);p.sensor_axis_integral_mps[2]=g*.005;
        const auto q=f::product(f::axis({0,0,1},2*a),f::axis({1,0,0},3*a));
        const auto out=session.process(p,attitude(m,start,q),end+2000);
        const f::V truth{g/2*(difference(std::sin,a,b,-1)-difference(std::sin,a,b,5)),
            g/2*(difference(std::cos,a,b,5)+difference(std::cos,a,b,1)),g*difference(std::sin,a,b,3)-g*.005};
        auto wrong=f::rotate(f::matrix(q),f::V{0,0,g*.005});wrong[2]-=g*.005;
        for(size_t j=0;j<3;++j)missing_rotation_error=std::max(missing_rotation_error,std::abs(wrong[j]-truth[j]));
        check(out.available&&out.changing_rotation_error_mps>0,"changing rotation remainder missing");
        for(size_t j=0;j<3;++j)check(contains(out.local_delta_velocity_mps[j],truth[j]),"noncommuting exact integral outside exposure enclosure");}
    check(missing_rotation_error>1e-4,"changing-axis test does not expose frozen-rotation error");
}
void bias(){auto m=native_qualification::candidate(false,true);m.inertial.accelerometer_bias_sensor={.2,-.1,.05};
    const auto c=contract(m);auto p=packet(c,1000000,1005000);p.sensor_axis_integral_mps={.2*.005,-.1*.005,(9.80665+.05)*.005};
    const auto out=e::projectForceExposure(c,p,attitude(m,1000000),m,p.received_us);
    check(out.available&&out.measurement_and_bias_error_mps>c.integral_norm_error_mps,"integrated bias uncertainty omitted");
    for(auto box:out.local_delta_velocity_mps)check(contains(box,0),"bias*time/gravity correction has wrong units");}
void accumulated_rotation(){auto m=native_qualification::candidate(false,true);
    m.temporal.attitude_rate_radps=2;m.temporal.attitude_base_error_rad=0;m.geometry.reference_angle_error_rad=0;
    m.inertial.bias_norm_error_mps2=0;m.inertial.gravity_magnitude_mps2={9.80665,9.80665};
    auto c=contract(m);c.true_specific_force_norm_bound_mps2=10;c.integral_norm_error_mps=0;
    auto p=packet(c,1000000,1005000);p.sensor_axis_integral_mps[0]=.05;
    for(int offset:{-1000,0,2000,5000,6000}){
        const auto anchor=uint64_t(int64_t(p.start_us)+offset);auto q=attitude(m,anchor);
        const auto out=e::projectForceExposure(c,p,q,m,p.received_us);
        check(out.available,"accumulated rotation valid anchor rejected");
        // Exact integral of |t-anchor| for anchors both inside and outside
        // the exposure. The implemented endpoint trapezoid can be wider,
        // but never smaller than that required first-order radius.
        const double lo=-offset*1e-6,hi=(5000-offset)*1e-6;
        const double area=lo>=0?(hi*hi-lo*lo)/2:(hi<=0?(lo*lo-hi*hi)/2:(lo*lo+hi*hi)/2);
        const double required=10*2*area;
        check(out.changing_rotation_error_mps>=required,"accumulated rotation radius below exact distance integral");
        check(out.changing_rotation_error_mps<=.0006,"rotation error did not retain original maximum chord cap");
        if(offset==0)check(out.changing_rotation_error_mps<.000251,"start-anchor rotation integral was not tightened");
    }
    // Nonzero acquisition bounds remain a union, not a selected midpoint.
    auto q=attitude(m,p.start_us);q.timing.earliest_end_us-=100;q.timing.latest_end_us+=100;
    const auto out=e::projectForceExposure(c,p,q,m,p.received_us);
    check(out.available&&out.changing_rotation_error_mps>.00025,"uncertain attitude timing was discarded");
}
void anchor_and_drift(){auto m=native_qualification::candidate(false,true);m.inertial.bias_norm_error_mps2=0;
    m.temporal.attitude_rate_radps=0;auto c=contract(m);c.true_specific_force_norm_bound_mps2=103;c.integral_norm_error_mps=0;
    auto p=packet(c,1000000,1005000);p.sensor_axis_integral_mps[2]=9.80665*.005;
    auto out=e::projectForceExposure(c,p,attitude(m,p.start_us),m,p.received_us);
    check(out.available&&out.changing_rotation_error_mps<.0003,"fixed-anchor uncertainty still uses F_max*dt instead of measured resultant");
    // Constant unknown tilt within the ORIGINAL quaternion/base error.
    const double x=9.80665*.005*std::sin(.004),z=9.80665*.005*(std::cos(.004)-1);
    check(contains(out.local_delta_velocity_mps[0],x)&&contains(out.local_delta_velocity_mps[2],z),"fixed tilt alternative discarded");
    // Continuous force f_x=A*(1-2t/h) has ZERO sensor-axis integral but
    // nonzero inertial impulse under Rz(W*t). Its rate is bounded explicitly.
    m.temporal.attitude_rate_radps=2;m.temporal.force_rate_mps3=2000;m.geometry.planar_acceleration_bound_mps2=20;
    c=contract(m);c.true_specific_force_norm_bound_mps2=10;c.integral_norm_error_mps=0;
    p=packet(c,1000000,1010000);const double h=.01,w=2,A=10;
    out=e::projectForceExposure(c,p,attitude(m,p.start_us),m,p.received_us);
    const double ix=A*(-std::sin(w*h)/w-2*(std::cos(w*h)-1)/(h*w*w));
    const double iy=A*((1+std::cos(w*h))/w-2*std::sin(w*h)/(h*w*w));
    check(out.available&&std::abs(iy)>.0003&&out.changing_rotation_error_mps>.0009,"cancelling resultant incorrectly erased rotational drift");
    check(contains(out.local_delta_velocity_mps[0],ix)&&contains(out.local_delta_velocity_mps[1],iy)&&contains(out.local_delta_velocity_mps[2],-9.80665*h),
        "rotating continuous cancelling force excluded");
}
void two_anchors(){auto m=native_qualification::candidate(false,true);m.temporal.attitude_rate_radps=5;const auto c=contract(m);
    auto p=packet(c,1000000,1005000);p.sensor_axis_integral_mps[2]=9.80665*.005;
    const auto start=attitude(m,p.start_us),end=attitude(m,p.end_us,f::axis({1,0,0},.015));
    const auto both=e::projectForceExposureAnchors(c,p,start,end,m,p.received_us);
    check(both.available&&!both.control_authority&&!both.native_qualified,"two-anchor observation unavailable or grants authority");
    // Exact R_x(3t)*g integral, independently integrated over this exposure.
    const std::array<double,3> truth{0,9.80665*(std::cos(.015)-1)/3,9.80665*std::sin(.015)/3-9.80665*.005};
    bool tighter=false;
    for(size_t k=0;k<3;++k){const auto a=both.anchors[0].local_delta_velocity_mps[k],b=both.anchors[1].local_delta_velocity_mps[k],v=both.local_delta_velocity_mps[k];
        check(contains(v,truth[k])&&v.lower>=a.lower&&v.upper<=a.upper&&v.lower>=b.lower&&v.upper<=b.upper,"endpoint intersection excludes truth or discards an original bound");
        tighter=tighter||v.upper-v.lower<a.upper-a.lower;}
    check(tighter,"changing attitude endpoint never tightens a force increment");
    auto bad=end;bad.timing.clock_domain[0]++;
    check(!e::projectForceExposureAnchors(c,p,start,bad,m,p.received_us).available,"bad end context fell back to start anchor");
    bad=end;bad.timing.sequence=start.timing.sequence;
    check(!e::projectForceExposureAnchors(c,p,start,bad,m,p.received_us).available,"duplicate endpoint accepted");
    bad=end;bad.timing.earliest_end_us--;
    check(!e::projectForceExposureAnchors(c,p,start,bad,m,p.received_us).available,"uncertain endpoint silently retimed");
    bad=end;const auto opposite=f::axis({1,0,0},1);for(size_t k=0;k<4;++k)bad.values[k]=opposite[k];
    const auto inconsistent=e::projectForceExposureAnchors(c,p,start,bad,m,p.received_us);
    check(!inconsistent.available&&inconsistent.error==e::ForceExposureError::Disjoint,"inconsistent anchors silently fall back");
}
void rejection(){const auto m=native_qualification::candidate(false,true);const auto c=contract(m);auto p=packet(c,1000000,1005000);
    p.sensor_axis_integral_mps[2]=9.80665*.005;const auto q=attitude(m,p.start_us);
    for(unsigned k=0;k<12;++k){auto bad=p;
        if(k==0)bad.semantics=e::ForceExposureSemantics::Unknown;
        if(k==1)bad.units=e::ForceExposureUnits::Unknown;
        if(k==2)bad.point=e::MotionPoint::BodyOrigin;
        if(k==3)bad.acquisition_uncertainty_us=1;
        if(k==4)bad.clock_domain[0]+=1;
        if(k==5)bad.epoch+=1;
        if(k==6)bad.declaration_sha256[0]+=1;
        if(k==7)bad.received_us=bad.end_us-1;
        if(k==8)bad.sensor_axis_integral_mps[0]=std::numeric_limits<double>::quiet_NaN();
        if(k==9)bad.sensor_axis_integral_mps[0]=100;
        if(k==10)bad.end_us=bad.start_us;
        if(k==11)bad.sequence=0;
        check(!e::projectForceExposure(c,bad,q,m,p.received_us).available,"invalid exposure semantics/context accepted");}
    auto wrong=c;wrong.stream=m.descriptor.streams[1];check(!e::validForceExposureContract(wrong,m),"instantaneous raw stream relabelled as exposure");
    wrong=c;wrong.descriptor.evidence[0].state=n::State::Unknown;
    check(!e::validForceExposureContract(wrong,m),"changed prerequisite context accepted");
    auto unsupported=m;unsupported.descriptor.evidence[0].state=n::State::Unknown;
    wrong=c;wrong.descriptor=unsupported.descriptor;check(!e::validForceExposureContract(wrong,unsupported),"unsupported base premise bypassed");
    check(!e::projectForceExposure(c,p,q,m,1100000).available,"stale exposure accepted");
    auto singular=q;singular.values[0]=0;check(!e::projectForceExposure(c,p,singular,m,p.received_us).available,"singular attitude accepted");
    e::ForceExposureSession session(c,m);check(session.process(p,q,p.received_us).available,"initial session impulse unavailable");
    check(!session.process(p,q,p.received_us).available,"duplicate impulse accepted as new evidence");
    auto next=packet(c,1005000,1010000);next.sensor_axis_integral_mps=p.sensor_axis_integral_mps;
    check(!session.process(next,attitude(m,1005000),next.received_us).available,"faulted session silently rearms/falls back");
    e::ForceExposureSession fresh(c,m);check(fresh.process(next,attitude(m,1005000),next.received_us).available,"explicit new session cannot start");
}
int main(){try{pulses();changing();bias();accumulated_rotation();anchor_and_drift();two_anchors();rejection();std::cout<<"native_force_exposure checks="<<checks<<" source_semantics_verified=false runtime_selection=false hardware_io=false\n";return 0;}
catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}
