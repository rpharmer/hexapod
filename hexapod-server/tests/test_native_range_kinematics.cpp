#include "support/native_vertical_fixture.hpp"
#include "../tools/support/native_gait_forward.hpp"
#include "observation/experimental/native_range_kinematics.hpp"
#include <iostream>

namespace n=practical_native;namespace e=n::experimental;namespace f=native_gait_forward;
namespace {
unsigned checks{};void check(bool yes,const char* why){++checks;if(!yes)throw std::runtime_error(why);}
bool contains(n::NativeEnclosure x,double value){return x.lower<=value&&x.upper>=value;}
struct Fixture {n::Descriptor d=native_test::descriptor();n::TemporalMotionBounds b=native_test::bounds();n::NativeGeometryProfile m=native_test::geometry();std::array<n::HistorySample,3> samples{};
    Fixture(){for(size_t r=0;r<3;++r){samples[r]=native_test::sample(r,9,1020000);samples[r].timing.earliest_end_us=1020000;}samples[0].values[0]=.2;}
    e::RangeKinematicSpan get(uint64_t now=1022000,uint64_t l=1000000,uint64_t r=1020000)const{return e::projectRangeKinematics(d,samples,d.source_epoch,now,l,r,b,m);}
};
void stationary(){const Fixture f;const auto x=f.get();check(x.available&&contains(x.height_m,.2)&&contains(x.vertical_velocity_mps,0),"stationary range kinematics unavailable");
    check(x.original_support[0].earliest_end_us==1020000&&x.start_us==1000000,"sonar acquisition retimed to derived span");
    check(x.vertical_velocity_mps.lower<=-.02&&x.vertical_velocity_mps.upper>=.02,"declared range rate lost");
    check(!x.control_authority&&!x.native_qualified&&!x.uncertainty_qualified,"derived range span granted authority");
    check(f.get(1022000,1022000,1022000).available,"point-time derived enclosure rejected");
}
void invalid(){for(unsigned k=0;k<17;++k){Fixture f;
        if(k==0)f.b.evidence.state=n::State::Unknown;
        if(k==1)f.m.flat_horizontal_plane.state=n::State::Unknown;
        if(k==2)++f.b.source_epoch;
        if(k==3)f.samples[1].timing.clock_domain[0]^=1;
        if(k==4)f.samples[2].values[0]=NAN;
        if(k==5)f.b.range_rate_mps=-1;
        if(k==6)f.m.sonar_origin_body[0]=INFINITY;
        if(k==7)f.samples[0].timing.earliest_end_us=f.samples[0].timing.latest_end_us=800000;
        if(k==8)f.samples[1].timing.earliest_end_us=f.samples[1].timing.latest_end_us=960000;
        if(k==9)f.samples[2].timing.basis=hexapod_bridge::timing::Basis::SyntheticExact;
        if(k==10)f.m.body_from_sonar={};
        if(k==11)f.m.body_from_imu={};
        if(k==12)f.m.range_bias_error_m=NAN;
        if(k==13)f.samples[0].values[0]=-.2;
        if(k==14)f.samples[2].quality=100;
        if(k==15)f.b.attitude_rate_radps=NAN;
        if(k==16)f.m.body_from_sonar={0,1,0,0};
        check(!f.get().available,"invalid range-kinematic premise accepted");}
    Fixture f;check(!f.get(1022000,1022000,1023000).available,"future span admitted");
    check(!f.get(1170001).available,"IMU/range expiry bypassed by derived time");
    f.d.evidence[size_t(n::Premise::FlowUnitsScale)].state=n::State::Unknown;check(f.get().available,"independent vertical envelope required flow calibration");
}
void independent(){Fixture x;f::Geometry physical;physical.body_from_imu=f::axis({0,0,1},.2);
    x.m.body_from_imu=physical.body_from_imu;x.m.sonar_origin_body=physical.sonar_origin;x.m.range_bias_m=physical.range_bias;
    x.b.attitude_rate_radps=.7;x.b.gyro_rate_radps2=1;x.b.range_rate_mps=.3;
    const f::V axis{.6,.8,0};const auto q0=f::fromRpy({.1,-.08,.6});std::vector<f::Knot> knots;
    for(uint64_t i=0;i<=4;++i){const double t=double(i)*.005;f::Knot k;k.time_us=1000000+i*5000;k.sequence=i+1;
        k.position={.1*t,0,.2+.01*t};k.velocity={.1,0,.01};k.quaternion=f::product(q0,f::axis(axis,.5*t));k.omega=f::scale(axis,.5);knots.push_back(k);}
    const f::Trajectory path(knots);const auto state=path.at(1.02);x.samples[0].values[0]=f::range(state,physical);
    const auto gyro=f::rotate(f::matrix(physical.body_from_imu),state.omega,true);const auto q=f::product(state.quaternion,physical.body_from_imu);
    for(size_t k=0;k<3;++k)x.samples[1].values[k+3]=gyro[k];
    for(size_t k=0;k<4;++k)x.samples[2].values[k]=q[k];
    const auto span=x.get();check(span.available,"moving tilted sonar span unavailable");
    for(unsigned k=0;k<=200;++k){const auto truth=path.at(1+double(k)*.0001);
        check(contains(span.height_m,truth.position[2]),"independent height escaped full span");
        check(contains(span.vertical_velocity_mps,truth.velocity[2]),"independent height derivative escaped full span");}
}
}
int main(){try{stationary();invalid();independent();std::cout<<"native_range_kinematics checks="<<checks<<" control_admission=false hardware_io=false\n";return 0;}
catch(const std::exception& x){std::cerr<<x.what()<<'\n';return 1;}}
