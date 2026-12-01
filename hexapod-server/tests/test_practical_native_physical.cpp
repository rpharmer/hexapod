#include "support/native_vertical_fixture.hpp"
#include <iostream>
#include <random>
#include <stdexcept>

namespace n=practical_native;namespace g=n::geometry_detail;using namespace native_test;
namespace {
unsigned checks{};void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
bool contains(n::NativeEnclosure x,double value){return x.lower<=value&&x.upper>=value;}
void outputs(){auto d=descriptor();auto model=geometry();const auto b=bounds();
    d.streams[1]={};d.streams[3]={};
    for(auto premise:{n::Premise::GyroAccelErrorModel,n::Premise::FlowUnitsScale,n::Premise::ExposureRegistration,n::Premise::RelativeHeadingRegistration,n::Premise::ContinuousSessionModel})
        d.evidence[size_t(premise)].state=n::State::Unknown;
    const auto range=sample(0,1,990000,d),attitude=sample(2,1,990000,d);
    check(n::assessNativeOutput(d,n::NativeOutput::HeightObservation).prerequisites_supported,"height retained flow/raw prerequisite");
    check(!n::assess(d,n::Outputs::HeightAndPlanarVelocity,n::Session::Continuous).prerequisites_supported,"old combined contract weakened");
    const auto out=n::projectNativeHeight(d,range,attitude,d.source_epoch,1000000,b,model);
    check(out.available&&contains(out.height_m,.174),"height without raw/flow unavailable");
    check(out.earliest_us==988000&&out.latest_us==990000&&!out.native_qualified,"height became a current qualified state");
    n::NativeHistory<> history(d,n::NativeOutput::HeightObservation);
    check(history.insert(range,d.source_epoch,1000000)==n::HistoryError::None&&history.insert(attitude,d.source_epoch,1000000)==n::HistoryError::None,"height-only history failed");
    check(history.latest(0).has_value()&&history.closest(2,988000,990000).has_value()&&!history.latest(3),"history fabricated missing flow");
    d.evidence[size_t(n::Premise::RangeDatumBias)].state=n::State::Unknown;
    check(!n::projectNativeHeight(d,range,attitude,d.source_epoch,1000000,b,model).available,"unknown height datum ignored");
    d=descriptor();d.streams[0]={};d.streams[3]={};d.evidence[size_t(n::Premise::RangeDatumBias)].state=n::State::Unknown;
    for(auto premise:{n::Premise::FlowUnitsScale,n::Premise::ExposureRegistration,n::Premise::RelativeHeadingRegistration,n::Premise::ContinuousSessionModel})d.evidence[size_t(premise)].state=n::State::Unknown;
    const auto acceleration=n::projectNativeAcceleration(d,sample(1,1,990000,d),sample(2,1,990000,d),d.source_epoch,1000000,988000,990000,b,model,inertial());
    check(acceleration.available,"acceleration retained range/flow prerequisite");
    for(auto interval:acceleration.acceleration_local_mps2)check(contains(interval,0),"stationary acceleration did not enclose zero");
}
void failure(){const auto d=descriptor();const auto r=sample(0),raw=sample(1),q=sample(2);auto b=bounds();auto model=geometry();auto i=inertial();
    for(unsigned kind=0;kind<13;++kind){auto bb=b;auto mm=model;auto ii=i;auto qq=q;auto rr=raw;
        if(kind==0)ii.gravity_evidence.state=n::State::Unknown;
        if(kind==1)ii.gravity_magnitude_mps2={0,1};
        if(kind==2)ii.angular_acceleration_bound_radps2=-1;
        if(kind==3)ii.imu_origin_body[0]=NAN;
        if(kind==4)++ii.source_epoch;
        if(kind==5)qq.timing.basis=t::Basis::SyntheticExact;
        if(kind==6)rr.values[0]=NAN;
        if(kind==7)bb.force_rate_mps3=std::numeric_limits<double>::max();
        if(kind==8)mm.body_from_imu={};
        if(kind==9)ii.bias_norm_error_mps2=-1;
        if(kind==10)bb.evidence.state=n::State::Declared;
        if(kind==11)qq.timing.clock_domain[0]=9;
        if(kind==12)ii.streams[0][0]=9;
        check(!n::projectNativeAcceleration(d,rr,qq,d.source_epoch,1000000,968000,990000,bb,mm,ii).available,"invalid inertial model/sample accepted");
    }
    auto old=q;old.timing.earliest_end_us=old.timing.latest_end_us=900000;
    check(!n::projectNativeHeight(d,r,old,d.source_epoch,1000000,b,model).available,"old attitude passed current-height guard");
    auto receipt=r;receipt.timing.basis=t::Basis::HostChunkReceipt;receipt.timing.earliest_end_us=receipt.timing.latest_end_us;
    check(!n::projectNativeHeight(d,receipt,q,d.source_epoch,1000000,b,model).available,"height invented acquisition timing");
    auto stale=r;stale.timing.earliest_end_us=stale.timing.latest_end_us=800000;
    check(!n::projectNativeHeight(d,stale,q,d.source_epoch,1000000,b,model,n::EvidenceUse::RetainedHistory).available,"retrospective correction bypassed 150 ms range age");
}
// Independent matrix forward model, not inverse-projector quaternion algebra.
using V=std::array<double,3>;using M=std::array<V,3>;
V cross(V a,V b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
M rotation(double r,double p,double y){double cr=std::cos(r),sr=std::sin(r),cp=std::cos(p),sp=std::sin(p),cy=std::cos(y),sy=std::sin(y);
    return {{{cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr},{sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr},{-sp,cp*sr,cp*cr}}};}
V rotate(const M& m,V v,bool transpose=false){V out{};for(size_t a=0;a<3;++a)for(size_t b=0;b<3;++b)out[a]+=(transpose?m[b][a]:m[a][b])*v[b];return out;}
g::Quaternion quaternion(double r,double p,double y){return {std::cos(r/2)*std::cos(p/2)*std::cos(y/2)+std::sin(r/2)*std::sin(p/2)*std::sin(y/2),
    std::sin(r/2)*std::cos(p/2)*std::cos(y/2)-std::cos(r/2)*std::sin(p/2)*std::sin(y/2),
    std::cos(r/2)*std::sin(p/2)*std::cos(y/2)+std::sin(r/2)*std::cos(p/2)*std::sin(y/2),
    std::cos(r/2)*std::cos(p/2)*std::sin(y/2)-std::sin(r/2)*std::sin(p/2)*std::cos(y/2)};}
void forwardTruth(){const auto d=descriptor();std::mt19937 random(0x7651);std::uniform_real_distribution<double> u(-1,1);
    for(size_t trial=0;trial<1000;++trial){auto b=bounds();auto model=geometry();auto i=inertial();auto raw=sample(1),attitude=sample(2);
        const double r=.25*u(random),p=.25*u(random),y=3.141592653589793+.5*u(random);const auto R=rotation(r,p,y);
        const auto q=quaternion(r,p,y);for(size_t k=0;k<4;++k)attitude.values[k]=q[k];
        V a{.2*u(random),.2*u(random),.3*u(random)},omega{.5*u(random),.5*u(random),.5*u(random)},alpha{.2*u(random),.2*u(random),.2*u(random)};
        i.imu_origin_body={.06,-.025,.04};i.angular_acceleration_bound_radps2=.35;i.imu_origin_error_m=.0001;i.bias_norm_error_mps2=.002;
        const auto c=cross(omega,cross(omega,i.imu_origin_body)),tangential=cross(alpha,i.imu_origin_body);
        V sensor_acceleration=rotate(R,a,true);const auto gravity=rotate(R,{0,0,9.80665},true);
        for(size_t k=0;k<3;++k){raw.values[k]=sensor_acceleration[k]+gravity[k]+c[k]+tangential[k]+.001*u(random);raw.values[k+3]=omega[k];}
        const auto out=n::projectNativeAcceleration(d,raw,attitude,d.source_epoch,1000000,968000,990000,b,model,i);
        check(out.available,"bounded forward inertial truth unavailable");
        for(size_t k=0;k<3;++k)check(contains(out.acceleration_local_mps2[k],a[k]),"gravity/lever/attitude correction lost true chassis acceleration");
        if(trial%2==0){model.body_from_imu={0,0,0,1};const auto flipped=g::multiply(q,model.body_from_imu);
            for(size_t k=0;k<4;++k)attitude.values[k]=flipped[k];
            raw.values[0]=-raw.values[0];raw.values[1]=-raw.values[1];raw.values[3]=-raw.values[3];raw.values[4]=-raw.values[4];
            const auto mounted=n::projectNativeAcceleration(d,raw,attitude,d.source_epoch,1000000,968000,990000,b,model,i);
            check(mounted.available,"backwards IMU mount failed");for(size_t k=0;k<3;++k)check(contains(mounted.acceleration_local_mps2[k],a[k]),"mounted IMU acceleration sign wrong");}
    }
}
void directionalRotation(){std::mt19937 rng(0x8873);std::uniform_real_distribution<double> u(-1,1);
    for(size_t trial=0;trial<6000;++trial){V vector{10*u(rng),10*u(rng),10*u(rng)},axis{u(rng),u(rng),u(rng)};
        const double length=std::hypot(axis[0],axis[1],axis[2]);for(double& x:axis)x/=length;
        const double bound=trial%3==0?3.5:std::abs(u(rng))*.2,angle=bound*std::abs(u(rng));
        const auto product=cross(axis,vector);double projection=0;for(size_t k=0;k<3;++k)projection+=axis[k]*vector[k];
        const auto enclosure=g::rotationEnclosure(vector,bound);
        for(size_t k=0;k<3;++k){const double actual=vector[k]*std::cos(angle)+product[k]*std::sin(angle)+axis[k]*projection*(1-std::cos(angle));
            check(contains(enclosure[k],actual),"directional rotation bound excluded independent Rodrigues truth");}
    }
    const auto gravity=g::rotationEnclosure({0,0,9.80665},.01);
    check(gravity[2].upper-gravity[2].lower<.001,"near-level gravity still used first-order vertical rotation error");
}
}
int main(){try{outputs();failure();forwardTruth();directionalRotation();std::cout<<"native_physical checks="<<checks<<" height_independent_of_flow=true control_authority=false\n";return 0;}
catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
