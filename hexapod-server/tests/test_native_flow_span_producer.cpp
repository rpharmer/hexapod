#include "support/native_vertical_fixture.hpp"
#include "../tools/support/native_gait_forward.hpp"
#include "observation/experimental/native_flow_span_producer.hpp"
#include <iostream>

namespace n=practical_native;namespace e=n::experimental;namespace f=native_gait_forward;
namespace {
unsigned checks{};void check(bool yes,const char* why){++checks;if(!yes)throw std::runtime_error(why);}
bool contains(n::NativeEnclosure x,double value){return x.lower<=value&&x.upper>=value;}
struct Fixture {
    n::Descriptor descriptor=native_test::descriptor();n::TemporalMotionBounds bounds=native_test::bounds();n::NativeGeometryProfile model=native_test::geometry();
    std::array<n::HistorySample,4> samples{};n::NativeVerticalMotion velocity=native_test::verticalMotion();n::NativeExposureHeight height{};
    Fixture(){for(size_t r=0;r<4;++r){samples[r]=native_test::sample(r,7,1020000);samples[r].timing.earliest_end_us=1020000;}
        samples[0].values[0]=.2;velocity.earliest_start_us=1000000;velocity.latest_end_us=1020000;velocity.local_vertical_velocity_mps={0,0};
        height.evidence=velocity.evidence;height.geometry_sha256=model.evidence.artifact_sha256;height.profile_revision=descriptor.profile_revision;
        height.source_epoch=descriptor.source_epoch;height.clock_domain=descriptor.clock_domain;height.earliest_start_us=1000000;height.latest_end_us=1020000;height.body_height_m={.2,.2};}
    e::SensorFlowSpan evaluate(uint64_t now=1022000,uint64_t l=1000000,uint64_t r=1020000)const{
        return e::projectSensorFlowSpan(descriptor,samples,descriptor.source_epoch,now,l,r,bounds,model,velocity,height);}
};
void basic(){const Fixture fixture;const auto out=fixture.evaluate();check(out.available,"stationary sensor span unavailable");
    check(contains(out.equation.matrix_rad_per_m[0],5)&&contains(out.equation.matrix_rad_per_m[3],-5),"camera mounting sign/scale");
    check(contains(out.equation.matrix_rad_per_m[1],0)&&contains(out.equation.offset_radps[0],0),"stationary cross term/spin");
    check(out.original_support[3].sequence==7&&out.original_support[3].integration_us==20000,"flow stamp changed");
    check(!out.control_authority&&!out.native_qualified&&!out.uncertainty_qualified,"sensor producer granted authority");
    const auto narrow=fixture.evaluate(1022000,1018000,1020000);check(narrow.available,"time-local subspan rejected");
    check(narrow.equation.matrix_rad_per_m[0].upper-narrow.equation.matrix_rad_per_m[0].lower<out.equation.matrix_rad_per_m[0].upper-out.equation.matrix_rad_per_m[0].lower,"subspan did not reduce temporal widening");
}
void failure(){for(unsigned k=0;k<25;++k){Fixture f;
        if(k==0)f.bounds.evidence.state=n::State::Unknown;
        if(k==1)f.model.flat_horizontal_plane.state=n::State::Unknown;
        if(k==2)++f.model.profile_revision;
        if(k==3)f.samples[1].timing.stream[0]^=1;
        if(k==4)f.samples[2].values[0]=NAN;
        if(k==5)f.samples[3].quality=0;
        if(k==6)f.velocity.command_echo_as_measurement=true;
        if(k==7)f.height.body_height_m={-.1,-.05};
        if(k==8)f.height.geometry_sha256[0]^=1;
        if(k==9)f.height.evidence.artifact_sha256[0]^=1;
        if(k==10)f.model.body_from_camera={};
        if(k==11)f.model.body_from_sonar={1,0,1,0};
        if(k==12)f.model.raw_to_angular_integral={};
        if(k==13)f.bounds.range_rate_mps=-1;
        if(k==14)f.velocity.earliest_start_us=1000001;
        if(k==15)f.height.latest_end_us=1019999;
        if(k==16)f.samples[0].timing.earliest_end_us=f.samples[0].timing.latest_end_us=800000;
        if(k==17)f.samples[1].timing.earliest_end_us=f.samples[1].timing.latest_end_us=960000;
        if(k==18)f.model.body_from_camera={1,0,0,0};
        if(k==19)f.model.camera_origin_error_m=INFINITY;
        if(k==20)f.samples[3].timing.integration_us=0;
        if(k==21)f.velocity.source_epoch++;
        if(k==22)f.bounds.clock_domain[0]^=1;
        if(k==23)f.model.projection_error_radps=NAN;
        if(k==24)f.samples[3].timing.basis=hexapod_bridge::timing::Basis::HostChunkReceipt;
        check(!f.evaluate().available,"invalid or stale span evidence accepted");}
    Fixture f;check(!f.evaluate(1022000,999999,1020000).available,"geometry extends before exposure union");
    check(!f.evaluate(1022000,1000000,1020001).available,"geometry extends after exposure union");
    check(!f.evaluate(1050001).available,"oldest exposure expiry bypassed");
    // A contradiction between supported motion and gyro premises is empty,
    // never a clipped rate or an excuse to silently discard either premise.
    f.samples[1].values[3]=20;
    check(!e::projectSensorFlowSpan(f.descriptor,f.samples,f.descriptor.source_epoch,1022000,1000000,1020000,
        f.bounds,f.model,f.velocity,f.height,true).available,"empty gyro/rate intersection accepted");
}
void independentForward(){Fixture x;f::Geometry physical;physical.body_from_imu=f::axis({0,0,1},.2);
    x.model.body_from_imu=physical.body_from_imu;x.model.sonar_origin_body=physical.sonar_origin;x.model.camera_origin_body=physical.camera_origin;
    x.model.range_bias_m=physical.range_bias;x.model.raw_to_angular_integral={{{.001,0},{0,.001}}};
    x.bounds.attitude_rate_radps=.7;x.bounds.gyro_rate_radps2=1;x.bounds.range_rate_mps=.3;
    x.velocity.local_vertical_velocity_mps={.01,.01};x.height.body_height_m={.1998,.2002};
    std::vector<f::Knot> knots;const auto q0=f::fromRpy({.1,-.08,.6});const f::V axis{.6,.8,0};
    for(uint64_t i=0;i<=4;++i){const double t=double(i)*.005;f::Knot k;k.time_us=1000000+i*5000;k.sequence=i+1;
        k.position={.1*t,-.04*t,.2+.01*t};k.velocity={.1,-.04,.01};k.omega=f::scale(axis,.5);k.quaternion=f::product(q0,f::axis(axis,.5*t));knots.push_back(k);}
    const f::Trajectory path(knots);const auto at=path.at(1.02);x.samples[0].values[0]=f::range(at,physical);
    const auto gyro=f::rotate(f::matrix(physical.body_from_imu),at.omega,true),force=f::force(at,physical);
    const auto q=f::product(at.quaternion,physical.body_from_imu);
    for(size_t i=0;i<3;++i){x.samples[1].values[i]=force[i];x.samples[1].values[i+3]=gyro[i];}
    for(size_t i=0;i<4;++i)x.samples[2].values[i]=q[i];
    const auto span=x.evaluate();check(span.available,"tilted moving camera span unavailable");
    for(unsigned i=0;i<=200;++i){auto state=path.at(1+double(i)*.0001);auto zero=state;zero.velocity[0]=zero.velocity[1]=0;
        const auto offset=f::imageRate(zero,physical);auto vx=zero,vy=zero;vx.velocity[0]=1;vy.velocity[1]=1;
        const auto ax=f::imageRate(vx,physical),ay=f::imageRate(vy,physical);
        for(size_t row=0;row<2;++row){check(contains(span.equation.matrix_rad_per_m[2*row],ax[row]-offset[row]),"independent changing-pose A_x escaped span");
            check(contains(span.equation.matrix_rad_per_m[2*row+1],ay[row]-offset[row]),"independent changing-pose A_y escaped span");
            check(contains(span.equation.offset_radps[row],offset[row]),"independent gyro/lever/vertical offset escaped span");}}
}
}
int main(){try{basic();failure();independentForward();std::cout<<"native_flow_span_producer checks="<<checks<<" control_admission=false hardware_io=false\n";return 0;}
catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
