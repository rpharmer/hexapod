#include "support/practical_body_flow.hpp"
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string_view>

namespace b=practical_local::body_flow;
namespace m=practical_local::multirate;
namespace j=practical_local::joint;
namespace {
unsigned checks{};
void check(bool x,const char* why){++checks;if(!x)throw std::runtime_error(why);}
void near(double x,double y,double tolerance,const char* why){check(std::isfinite(x)&&std::isfinite(y)&&std::abs(x-y)<=tolerance,why);}
using V=j::Vector;
V cross(V a,V c){return {a[1]*c[2]-a[2]*c[1],a[2]*c[0]-a[0]*c[2],a[0]*c[1]-a[1]*c[0]};}
double dot(V a,V c){return a[0]*c[0]+a[1]*c[1]+a[2]*c[2];}
// Independent quaternion geometry. No implementation projection/Jacobian is
// used to create the optical observation or its truth velocity.
V rotate(V v,double r,double p,double y){
    const double cr=std::cos(r/2),sr=std::sin(r/2),cp=std::cos(p/2),sp=std::sin(p/2),cy=std::cos(y/2),sy=std::sin(y/2);
    const double w=cr*cp*cy+sr*sp*sy;const V q{sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy};
    const auto a=cross(q,v),c=cross(q,a);for(size_t i=0;i<3;++i)v[i]+=2*(w*a[i]+c[i]);return v;
}
V inverse(V v,double r,double p,double y){return {dot(rotate({1,0,0},r,p,y),v),dot(rotate({0,1,0},r,p,y),v),dot(rotate({0,0,1},r,p,y),v)};}
m::View height(uint64_t time,double h,double vz){
    m::View v;v.available=true;v.epoch=1;v.state.time_us=time;v.state.imu_time_us=time-1000;v.state.range_time_us=time-80000;
    v.imu_age_us=1000;v.range_age_us=80000;v.state.mean={h,vz,0,0,0};
    for(size_t i=0;i<m::kSize;++i)v.state.covariance[i][i]=.0001;
    v.state.covariance[0][0]=.006*.006;v.state.covariance[1][1]=.025*.025;
    v.state.covariance[0][1]=v.state.covariance[1][0]=.5*.006*.025;return v;
}
b::Bundle fixture(V velocity={.08,-.04,0},double world_yaw=.7,size_t segments=8){
    b::Bundle out;out.sequence=7;out.epoch=1;out.exposure_end_us=2000000;out.segment_count=segments;
    out.mean[b::ScaleX]=out.mean[b::ScaleY]=1;
    out.mean[b::CameraX]=.04;out.mean[b::CameraY]=-.03;out.mean[b::CameraZ]=.08;
    out.camera_x=rotate({1,0,0},.02,.03,.15);out.camera_y=rotate({0,-1,0},.02,.03,.15);
    const auto beam=cross(out.camera_x,out.camera_y);const V mount{.04,-.03,.08};
    for(size_t k=0;k<segments;++k)out.segments[k].duration_us=40000/uint32_t(segments);
    for(size_t k=0;k<segments;++k){
        const uint64_t time=1960000+(k*40000+20000)/segments;
        const double t=(double(time)-1980000)*1e-6,r=.1+.06*t,p=-.08-.03*t,yaw=world_yaw+.3*t;
        const double h=.17+.008*std::sin(6*t),vz=.048*std::cos(6*t);
        const V gyro{.06-.3*std::sin(p),-.03*std::cos(r)+.3*std::sin(r)*std::cos(p),.03*std::sin(r)+.3*std::cos(r)*std::cos(p)};
        b::Context context;context.mean={r,p,.3*t,gyro[0],gyro[1],gyro[2]};
        context.time_us=time;context.oldest_input_us=time-2000;context.epoch=1;context.synthetic_exact=true;
        for(size_t i=0;i<6;++i)context.covariance[i][i]=i<3?.002*.002:.004*.004;
        context.covariance[0][4]=context.covariance[4][0]=.3*.002*.004;
        check(b::setSegment(out,k,height(time,h,vz),context),"could not attach joint height/vertical velocity");
        const auto camera=rotate(mount,r,p,yaw),wb=rotate(beam,r,p,yaw);
        const double depth=(-h-camera[2])/wb[2];
        V world_velocity=rotate({velocity[0],velocity[1],0},0,0,world_yaw);world_velocity[2]=vz;
        const auto body_velocity=inverse(world_velocity,r,p,yaw),lever=cross(gyro,mount),spin=cross(gyro,beam);
        V point_velocity{};for(size_t i=0;i<3;++i)point_velocity[i]=-body_velocity[i]-lever[i]-depth*spin[i];
        out.mean[b::FlowX]+=-dot(point_velocity,out.camera_x)/depth/double(segments);
        out.mean[b::FlowY]+=-dot(point_velocity,out.camera_y)/depth/double(segments);
    }
    // Independent common flow/scale/mount errors; context belongs only to local
    // covariance. Unknown history/context correlation is conservatively bounded.
    out.covariance[b::FlowX][b::FlowX]=out.covariance[b::FlowY][b::FlowY]=.02*.02;
    out.covariance[b::ScaleX][b::ScaleX]=out.covariance[b::ScaleY][b::ScaleY]=.005*.005;
    for(size_t k=b::CameraX;k<=b::CameraZ;++k)out.covariance[k][k]=.001*.001;
    return out;
}
void geometry(){
    for(size_t n: {1U,2U,4U,8U,16U})for(V velocity:{V{.08,-.04,0},V{-.1,.02,0},V{0,0,0}}){
        const auto input=fixture(velocity,.7,n);const auto out=b::project(input);
        check(out.value.valid&&out.available,"valid heading observation rejected");
        near(out.value.mean[1],velocity[0],1e-12,"incorrect heading-frame forward velocity");
        near(out.value.mean[2],velocity[1],1e-12,"incorrect heading-frame lateral velocity");
        check(out.value.time_us==1980000&&out.value.exposure_us==40000,"reference time/exposure mismatch");
        check(!out.control_authority&&!out.uncertainty_qualified,"observation granted authority");
        check(std::string_view(out.frame)=="gravity_aligned_body_heading_at_exposure_midpoint","frame mislabeled");
    }
    const auto reference=fixture();const auto expected=b::project(reference);
    for(unsigned k=0;k<500;++k){
        const auto shifted=fixture({.08,-.04,0},-20.+.081*double(k));const auto out=b::project(shifted);
        check(out.value.valid,"absolute yaw gauge changed validity");
        near(shifted.mean[b::FlowX],reference.mean[b::FlowX],1e-13,"global yaw changed image observation");
        for(size_t i=0;i<3;++i){near(out.value.mean[i],expected.value.mean[i],1e-12,"absolute yaw gauge leaked into mean");
            for(size_t c=0;c<3;++c)near(out.value.covariance[i][c],expected.value.covariance[i][c],1e-12,"absolute yaw leaked into uncertainty");}
    }
    auto wrong=reference;for(size_t k=0;k<wrong.segment_count;++k)wrong.segments[k].offset[7]=0;
    const auto uncompensated=b::project(wrong);
    check(uncompensated.value.valid&&std::hypot(uncompensated.value.mean[1]-.08,uncompensated.value.mean[2]+.04)>.003,
          "vertical compensation negative control too weak");
    wrong=reference;for(size_t k=0;k<wrong.segment_count;++k)for(size_t i=4;i<=6;++i)wrong.segments[k].offset[i]=0;
    check(std::hypot(b::project(wrong).value.mean[1]-.08,b::project(wrong).value.mean[2]+.04)>.01,"gyro compensation negative control too weak");
}
void derivatives(){
    const auto input=fixture();const auto out=b::project(input);check(out.value.valid,"derivative input invalid");
    std::array<j::InputVector,3> jac{};
    std::array<std::array<std::array<double,8>,16>,3> local{};
    constexpr double step=1e-6;
    for(size_t k=0;k<j::kInputs;++k){
        if(k>=b::UnusedX&&k<=b::UnusedZ)continue;
        auto plus=input,minus=input;
        if(k==b::RelativeHeading){for(size_t s=0;s<input.segment_count;++s){plus.segments[s].offset[3]+=step;minus.segments[s].offset[3]-=step;}}
        else {plus.mean[k]+=step;minus.mean[k]-=step;}
        const auto p=b::project(plus),n=b::project(minus);check(p.value.valid&&n.value.valid,"finite difference invalid");
        for(size_t i=0;i<3;++i){jac[i][k]=(p.value.mean[i]-n.value.mean[i])/(2*step);near(jac[i][k],out.value.jacobian[i][k],2e-9,"common Jacobian mismatch");}
    }
    for(size_t s=0;s<input.segment_count;++s)for(size_t k=0;k<8;++k){
        auto plus=input,minus=input;plus.segments[s].offset[k]+=step;minus.segments[s].offset[k]-=step;
        const auto p=b::project(plus),n=b::project(minus);check(p.value.valid&&n.value.valid,"segment finite difference invalid");
        for(size_t i=0;i<3;++i){local[i][s][k]=(p.value.mean[i]-n.value.mean[i])/(2*step);near(local[i][s][k],out.value.segment_jacobian[i][s][k],2e-9,"segment Jacobian mismatch");}
    }
    for(size_t i=0;i<3;++i)for(size_t c=0;c<3;++c){
        double expected=0;
        for(size_t a=0;a<j::kInputs;++a)for(size_t z=0;z<j::kInputs;++z)expected+=jac[i][a]*input.covariance[a][z]*jac[c][z];
        for(size_t s=0;s<input.segment_count;++s)for(size_t a=0;a<8;++a)for(size_t z=0;z<8;++z)
            expected+=double(input.segment_count)*local[i][s][a]*input.segments[s].covariance[a][z]*local[c][s][z];
        near(expected,out.value.covariance[i][c],2e-12,"joint covariance mismatch against finite differences");
    }
    auto diagonal=input;
    for(size_t s=0;s<input.segment_count;++s)diagonal.segments[s].covariance[0][7]=diagonal.segments[s].covariance[7][0]=0;
    check(std::abs(b::project(diagonal).value.covariance[0][1]-out.value.covariance[0][1])>1e-8,"height/vertical-velocity cross term had no effect");
}
void history(){
    m::Estimator e;uint64_t ranges=0;
    for(uint64_t k=0;k<=30;++k){const uint64_t t=1000000+k*10000;e.update({m::Kind::Acceleration,k+1,1,t,0},t+1000);
        if(k%10==0)e.update({m::Kind::Range,++ranges,1,t,.17},t+1000);}
    check(!e.history(1195000,1301000).available,"pre-recovery history admitted");
    const auto before=e.history(1255000,1301000);check(before.available,"retained causal history unavailable");
    check(before.state.time_us==1255000&&before.state.imu_time_us==1250000&&before.state.range_time_us==1200000,"history relabeled or included future evidence");
    const auto causal=before.state;
    e.update({m::Kind::Range,++ranges,1,1300000,.19},1301000);
    const auto after=e.history(1255000,1301000);check(after.available,"later correction removed history");
    for(size_t i=0;i<m::kSize;++i){near(after.state.mean[i],causal.mean[i],0,"future correction contaminated historical mean");
        for(size_t k=0;k<m::kSize;++k)near(after.state.covariance[i][k],causal.covariance[i][k],0,"future correction contaminated historical covariance");}
    check(!e.history(1190000,1301000).available,"retired/old history admitted");
    check(!e.history(1310000,1301000).available,"future query admitted");
    check(!e.history(1255000,1300000).available,"backward receipt clock admitted");
    e.invalidate(1301000);check(!e.history(1255000,1301000).available,"history bypassed fault recovery");
}
void rejection(){
    const auto input=fixture();
    auto x=input;x.mean[b::RelativeHeading]=1;check(!b::project(x).value.valid,"world heading silently accepted");
    x=input;x.mean[b::UnusedX]=.02;check(!b::project(x).value.valid,"sonar mount used as height");
    x=input;x.covariance[b::UnusedZ][b::UnusedZ]=1e-4;check(!b::project(x).value.valid,"sonar covariance silently discarded");
    x=input;x.epoch=0;check(!b::project(x).value.valid,"missing epoch admitted");
    x=input;x.segments[0].offset[0]=.01;check(!b::project(x).value.valid,"invalid clearance admitted");
    x=input;x.segments[0].covariance[0][7]=1;check(!b::project(x).value.valid,"indefinite joint covariance admitted");
    x=input;x.mean[b::FlowX]=std::numeric_limits<double>::quiet_NaN();check(!b::project(x).value.valid,"NaN admitted");
    x=input;x.segment_count=17;check(!b::project(x).value.valid,"unbounded exposure admitted");
    x=input;for(size_t k=0;k<x.segment_count;++k)x.segments[k].covariance[0][0]=.04*.04;
    const auto uncertain_height=b::project(x);
    check(uncertain_height.value.valid&&!uncertain_height.available,"height uncertainty bound bypassed");
    x=input;x.covariance[b::FlowX][b::FlowX]=4;
    const auto uncertain_velocity=b::project(x);
    check(uncertain_velocity.value.valid&&!uncertain_velocity.available,"velocity uncertainty bound bypassed");
    b::Context c;c.time_us=1962500;c.oldest_input_us=c.time_us-1000;c.epoch=1;c.synthetic_exact=true;
    auto h=height(c.time_us,.17,0);check(b::setSegment(x=input,0,h,c),"valid source refused");
    const auto original=x.segments[0];
    h.state.imu_time_us=c.time_us-50001;check(!b::setSegment(x,0,h,c),"stale fast source admitted");
    check(x.segments[0].offset==original.offset&&x.segments[0].covariance==original.covariance,"rejection mutated bundle");
    h=height(c.time_us,.17,0);h.state.range_time_us=c.time_us-150001;check(!b::setSegment(x,0,h,c),"stale range admitted");
    h=height(c.time_us+1,.17,0);check(!b::setSegment(x,0,h,c),"asynchronous context silently snapped");
    h=height(c.time_us,.17,0);c.synthetic_exact=false;check(!b::setSegment(x,0,h,c),"unqualified native timing admitted");
    c.synthetic_exact=true;c.epoch=2;check(!b::setSegment(x,0,h,c),"mixed epoch admitted");
}
}
int main(){try{geometry();derivatives();history();rejection();std::cout<<"practical_body_flow checks="<<checks<<" control_authority=false\n";return 0;}
catch(const std::exception& e){std::cerr<<e.what()<<" after "<<checks<<" checks\n";return 1;}}
