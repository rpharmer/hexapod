#include "support/native_vertical_fixture.hpp"
#include "observation/experimental/native_exposure_transport.hpp"
#include <iostream>
#include <random>

namespace n=practical_native;namespace e=n::experimental;namespace g=n::geometry_detail;
namespace {
unsigned checks{};
void check(bool yes,const char* why){++checks;if(!yes)throw std::runtime_error(why);}
bool contains(n::NativeEnclosure x,double v){return x.lower<=v&&x.upper>=v;}
e::ExposureMean mean(){e::ExposureMean m;m.available=true;m.epoch=native_test::descriptor().source_epoch;
    m.flow=native_test::sample(3,17,1020000).timing;m.flow.earliest_end_us=m.flow.latest_end_us;
    m.geometry_sha256=native_test::geometry().evidence.artifact_sha256;m.temporal_sha256=native_test::bounds().evidence.artifact_sha256;
    m.local_velocity_mps={n::NativeEnclosure{.1,.1},n::NativeEnclosure{-.05,-.05}};return m;}
n::NativeAccelerationObservation proof(uint64_t start,uint64_t end,n::NativeEnclosure acceleration){
    n::NativeAccelerationObservation p;p.available=true;p.error=n::PhysicalError::None;p.epoch=native_test::descriptor().source_epoch;
    p.earliest_us=start;p.latest_us=p.evaluated_us=end;p.inertial_sha256=native_test::inertial().evidence.artifact_sha256;
    p.geometry_sha256=native_test::geometry().evidence.artifact_sha256;p.temporal_sha256=native_test::bounds().evidence.artifact_sha256;
    for(size_t i=0;i<2;++i)p.evidence[i]=native_test::sample(i+1,end,end).timing;
    p.acceleration_local_mps2={acceleration,acceleration,n::NativeEnclosure{0,0}};return p;
}
e::TransportedVelocity solve(const e::ExposureMean& m,const std::vector<n::NativeAccelerationObservation>& spans,uint64_t now=1024000){
    return e::transportExposure(native_test::descriptor(),m,native_test::inertial().evidence.artifact_sha256,spans,now);}
void algebra(){auto m=mean();std::vector<n::NativeAccelerationObservation> spans{proof(1000000,1010000,{3,3}),proof(1010000,1020000,{3,3}),proof(1020000,1024000,{3,3})};
    auto result=solve(m,spans);check(result.available,"constant acceleration transport missing");check(contains(result.local_velocity_mps[0],.142),"mean converted to wrong current velocity");
    check(contains(result.local_velocity_mps[1],-.008),"second component transport sign");
    check(result.original_flow.sequence==17&&result.original_flow.integration_us==20000&&result.exposure_start_us==1000000,"flow evidence replaced");
    check(!result.control_authority&&!result.native_qualified&&!result.uncertainty_qualified,"transport granted authority");
    std::vector<n::NativeAccelerationObservation> whole{proof(1000000,1024000,{3,3})};
    const auto unpartitioned=solve(m,whole);check(contains(unpartitioned.local_velocity_mps[0],.142),"weight failed across exposure end");
    // One perfectly correlated bias shared by all spans is NOT averaged down.
    for(auto& p:spans)for(size_t i=0;i<2;++i)p.acceleration_local_mps2[i]={2,4};
    result=solve(m,spans);check(contains(result.local_velocity_mps[0],.128)&&contains(result.local_velocity_mps[0],.156),"shared bias incorrectly discounted");
    const auto partitioned=solve(m,{proof(1000000,1024000,{2,4})});
    check(std::abs(result.local_velocity_mps[0].lower-partitioned.local_velocity_mps[0].lower)<1e-14,"partition changed bias lower bound");
    check(std::abs(result.local_velocity_mps[0].upper-partitioned.local_velocity_mps[0].upper)<1e-14,"partition changed bias upper bound");
    std::mt19937_64 random(9917);std::uniform_real_distribution<double> a(-6,6),jerk(-200,200);
    for(unsigned trial=0;trial<1000;++trial){const double a0=a(random),j=jerk(random);spans.clear();
        for(uint64_t l=1000000;l<1024000;l+=2000){const auto r=l+2000;const double x=a0+j*double(l-1000000)*1e-6,y=a0+j*double(r-1000000)*1e-6;
            spans.push_back(proof(l,r,{std::min(x,y)-.01,std::max(x,y)+.01}));}
        result=solve(m,spans);const double expected=a0*(.024-.01)+j*(.024*.024/2-.02*.02/6);
        check(result.available&&contains(result.local_velocity_mps[0],.1+expected),"changing acceleration escaped transport");
    }
}
void failures(){const auto original=mean();const std::vector<n::NativeAccelerationObservation> original_spans{proof(1000000,1024000,{0,0})};
    for(unsigned k=0;k<16;++k){auto m=original;auto spans=original_spans;uint64_t now=1024000;
        if(k==0)m.available=false;
        if(k==1)m.flow.earliest_end_us=m.flow.latest_end_us+1;
        if(k==2)++m.epoch;
        if(k==3)m.flow.stream[0]^=1;
        if(k==4)m.flow.integration_us=0;
        if(k==5)now=1060000;
        if(k==6)spans.clear();
        if(k==7)spans[0].earliest_us+=1;
        if(k==8)spans[0].latest_us-=1;
        if(k==9)spans[0].inertial_sha256[0]^=1;
        if(k==10)spans[0].acceleration_local_mps2[0]={1,-1};
        if(k==11)spans[0].evidence[0].earliest_end_us=900000;
        if(k==12)spans[0].evaluated_us=now+1;
        if(k==13)m.local_velocity_mps[0]={NAN,NAN};
        if(k==14)spans.push_back(spans[0]);
        if(k==15)spans[0].available=false;
        check(!solve(m,spans,now).available,"invalid/missing/uncertain transport support accepted");
    }
    // Exercise the existing sensor->acceleration projector, not only fabricated
    // interval proofs. This fixture is conditional software, never calibration.
    auto p=native_test::acceleration(1,1000000,1020000);p.evaluated_us=1020000;
    const auto result=solve(original,{p},1020000);
    check(result.available&&contains(result.local_velocity_mps[0],.1),"existing inertial proof not consumable");
}
void uncertainTiming(){auto m=mean();m.flow.earliest_end_us=1019000;m.flow.latest_end_us=1021000;
    for(unsigned trial=0;trial<401;++trial){const double a=(double(trial)-200)/50;
        const double error=std::abs(a)*.001;m.local_velocity_mps={n::NativeEnclosure{.1-error,.1+error},n::NativeEnclosure{.1-error,.1+error}};
        const std::vector<n::NativeAccelerationObservation> spans{proof(999000,1009000,{a,a}),proof(1009000,1019000,{a,a}),proof(1019000,1024000,{a,a})};
        const auto out=solve(m,spans);check(out.available&&contains(out.local_velocity_mps[0],.1+a*.014),"uncertain-time union lost a valid endpoint explanation");
        check(out.original_flow.earliest_end_us==1019000&&out.original_flow.latest_end_us==1021000&&out.exposure_start_us==999000,"uncertain evidence was replaced by midpoint");
    }
    auto bad=m;bad.flow.earliest_end_us=970000;
    check(!solve(bad,{proof(950000,1024000,{0,0})}).available,"oldest possible exposure bypassed 50ms age");
}
void integratedGeometry(){const auto m=mean();const auto d=native_test::descriptor();const auto h=native_test::inertial().evidence.artifact_sha256;
    e::DeclaredFlowGeometrySpan geometry;geometry.start_us=1000000;geometry.end_us=1020000;
    geometry.geometry_sha256=m.geometry_sha256;geometry.temporal_sha256=m.temporal_sha256;
    geometry.matrix_rad_per_m={n::NativeEnclosure{5,5},n::NativeEnclosure{},n::NativeEnclosure{},n::NativeEnclosure{-5,-5}};
    geometry.offset_radps={n::NativeEnclosure{.01,.01},n::NativeEnclosure{-.02,-.02}};
    std::vector<n::NativeAccelerationObservation> acceleration{proof(1000000,1024000,{3,3})};
    const std::array<n::NativeEnclosure,2> angle{n::NativeEnclosure{.0132,.0132},n::NativeEnclosure{-.0024,-.0024}};
    auto result=e::solveIntegratedPointFlow(d,m,h,angle,std::array{geometry},acceleration,1024000);
    check(result.available&&contains(result.local_velocity_mps[0],.172),"integrated geometry X/current transport");
    check(contains(result.local_velocity_mps[1],.062),"integrated geometry Y/current transport");
    {auto uncertain=geometry;uncertain.matrix_rad_per_m={n::NativeEnclosure{4.99,5.01},n::NativeEnclosure{-.005,.005},n::NativeEnclosure{-.005,.005},n::NativeEnclosure{-5.01,-4.99}};
        uncertain.offset_radps={n::NativeEnclosure{.009,.011},n::NativeEnclosure{-.021,-.019}};
        auto noisy=angle;for(auto& value:noisy){value.lower-=3e-6;value.upper+=3e-6;}
        const auto out=e::solveIntegratedPointFlow(d,m,h,noisy,std::array{uncertain},std::array{proof(1000000,1024000,{2.95,3.05})},1024000);
        check(out.available&&contains(out.local_velocity_mps[0],.172)&&contains(out.local_velocity_mps[1],.062),"shared geometry/sensor intervals lost truth");
        check(out.local_velocity_mps[0].upper-out.local_velocity_mps[0].lower<.01,"conditional noisy integrated screen too wide");}
    // Changing A and accelerating v: integrate their PRODUCT analytically.
    // This is the term a single exposure-mean A/velocity factorization loses.
    for(unsigned trial=0;trial<80;++trial){const double a=.5+.08*trial,slope=trial%2?5:-5,T=.02,v0=.1;
        std::vector<e::DeclaredFlowGeometrySpan> geometry_spans;acceleration.clear();
        for(uint64_t l=1000000;l<1020000;l+=1000){auto span=geometry;span.start_us=l;span.end_us=l+1000;
            const double x=5+slope*double(l-1000000)*1e-6,y=5+slope*double(l+1000-1000000)*1e-6;
            span.matrix_rad_per_m[0]={std::min(x,y),std::max(x,y)};span.offset_radps={};geometry_spans.push_back(span);}
        acceleration.push_back(proof(1000000,1020000,{a,a}));
        const double f=5*v0*T+(5*a+slope*v0)*T*T/2+slope*a*T*T*T/3;
        const double fy=-5*(v0*T+a*T*T/2);
        result=e::solveIntegratedPointFlow(d,m,h,{n::NativeEnclosure{f,f},n::NativeEnclosure{fy,fy}},geometry_spans,acceleration,1020000);
        check(result.available&&contains(result.local_velocity_mps[0],v0+a*T)&&contains(result.local_velocity_mps[1],v0+a*T),"changing A/v escaped integrated enclosure");
        check(result.local_velocity_mps[0].upper-result.local_velocity_mps[0].lower<.001,"time-local geometry unexpectedly wide");
    }
    for(unsigned k=0;k<6;++k){auto bad=geometry;auto stamp=m;auto f=angle;
        if(k==0)++bad.start_us;
        if(k==1)bad.geometry_sha256[0]^=1;
        if(k==2)bad.matrix_rad_per_m[0]={-5,5};
        if(k==3)bad.offset_radps[0]={NAN,NAN};
        if(k==4)--stamp.flow.earliest_end_us;
        if(k==5)f[0]={NAN,NAN};
        check(!e::solveIntegratedPointFlow(d,stamp,h,f,std::array{bad},std::array{proof(1000000,1024000,{3,3})},1024000).available,"invalid integrated geometry accepted");}
}
void uncertainIntegratedGeometry(){auto m=mean();m.flow.earliest_end_us=1019000;m.flow.latest_end_us=1021000;
    const auto d=native_test::descriptor();const auto h=native_test::inertial().evidence.artifact_sha256;
    for(unsigned trial=0;trial<50;++trial){const double a=-4+.16*trial,slope=trial%2?5:-5,v0=.1;
        std::vector<e::DeclaredFlowGeometrySpan> geometry;
        for(uint64_t l=999000;l<1021000;l+=1000){e::DeclaredFlowGeometrySpan s;s.start_us=l;s.end_us=l+1000;
            s.geometry_sha256=m.geometry_sha256;s.temporal_sha256=m.temporal_sha256;
            const double x=5+slope*double(l-999000)*1e-6,y=5+slope*double(l+1000-999000)*1e-6;
            s.matrix_rad_per_m={n::NativeEnclosure{std::min(x,y),std::max(x,y)},n::NativeEnclosure{},n::NativeEnclosure{},n::NativeEnclosure{-5,-5}};geometry.push_back(s);}
        const std::array spans{proof(999000,1024000,{a-.01,a+.01})};
        for(uint64_t end=1019000;end<=1021000;end+=100){const double lo=double(end-20000-999000)*1e-6,hi=double(end-999000)*1e-6;
            const auto F=[&](double t){return 5*v0*t+(5*a+slope*v0)*t*t/2+slope*a*t*t*t/3;};
            const double fx=F(hi)-F(lo),fy=-5*(v0*(hi-lo)+a*(hi*hi-lo*lo)/2);
            const auto out=e::solveIntegratedPointFlow(d,m,h,{n::NativeEnclosure{fx,fx},n::NativeEnclosure{fy,fy}},geometry,spans,1024000);
            check(out.available&&contains(out.local_velocity_mps[0],v0+a*.025)&&contains(out.local_velocity_mps[1],v0+a*.025),"uncertain integrated boundary lost valid geometry/motion explanation");
            check(out.original_flow.earliest_end_us==1019000&&out.original_flow.latest_end_us==1021000,"integrated union replaced original timing");
            const auto contracted=e::solveIntegratedPointFlow(d,m,h,{n::NativeEnclosure{fx,fx},n::NativeEnclosure{fy,fy}},geometry,spans,1024000,true);
            check(contracted.available&&contains(contracted.local_velocity_mps[0],v0+a*.025)&&contains(contracted.local_velocity_mps[1],v0+a*.025),"contracted uncertain geometry lost supported boundary/motion");
            for(size_t k=0;k<2;++k)check(contracted.local_velocity_mps[k].lower>=out.local_velocity_mps[k].lower&&
                contracted.local_velocity_mps[k].upper<=out.local_velocity_mps[k].upper,"uncertain-window contractor widened original result");}
    }
    // With constant coefficients, recentering uses the known total exposure
    // duration even when no common window belongs to every possible exposure.
    m.flow.earliest_end_us=1010000;m.flow.latest_end_us=1035000;
    e::DeclaredFlowGeometrySpan s;s.start_us=990000;s.end_us=1035000;s.geometry_sha256=m.geometry_sha256;s.temporal_sha256=m.temporal_sha256;
    s.matrix_rad_per_m={n::NativeEnclosure{5,5},n::NativeEnclosure{},n::NativeEnclosure{},n::NativeEnclosure{-5,-5}};
    const auto out=e::solveIntegratedPointFlow(d,m,h,{n::NativeEnclosure{.01,.01},n::NativeEnclosure{-.01,-.01}},std::array{s},std::array{proof(990000,1037000,{0,0})},1037000);
    check(out.available&&contains(out.local_velocity_mps[0],.1)&&contains(out.local_velocity_mps[1],.1),"empty common exposure window was mistaken for missing motion");
    check(out.local_velocity_mps[0].upper-out.local_velocity_mps[0].lower<1e-10,"constant geometry suffered unnecessary boundary widening");
}
void linearConstraintContraction(){using I=n::NativeEnclosure;double largest_reduction=0;
    for(unsigned trial=0;trial<240;++trial){const std::array<double,4> point{4+.001*trial,.12*std::sin(trial),.1*std::cos(trial),-5-.001*trial};
        std::array<I,4> A{};for(size_t k=0;k<4;++k)A[k]={point[k]-.2,point[k]+.2};
        const std::array<double,2> truth{.3*std::sin(.3*trial),.2*std::cos(.2*trial)};
        std::array<I,2> b{};for(size_t k=0;k<2;++k){const double value=point[2*k]*truth[0]+point[2*k+1]*truth[1];b[k]={value-1e-7,value+1e-7};}
        const auto det=A[0]*A[3]-A[1]*A[2];const std::array<I,2> original{(A[3]*b[0]-A[1]*b[1])/det,(A[0]*b[1]-A[2]*b[0])/det};
        const auto refined=e::exposure_detail::contractLinearSystem(A,b,original);
        for(size_t k=0;k<2;++k){check(contains(refined[k],truth[k]),"linear contractor discarded independently generated solution");
            check(refined[k].lower>=original[k].lower&&refined[k].upper<=original[k].upper,"linear contractor expanded input outer box");
            largest_reduction=std::max(largest_reduction,(original[k].upper-original[k].lower)-(refined[k].upper-refined[k].lower));}
    }
    check(largest_reduction>.02,"linear contractor failed to reduce duplicated-coefficient widening");
    const std::array<I,2> initial{I{-1,1},I{-1,1}};
    const auto unchanged=e::exposure_detail::contractLinearSystem({I{.9,1.1},I{.9,1.1},I{.9,1.1},I{.9,1.1}},{I{},I{}},initial);
    check(unchanged[0].lower==-1&&unchanged[1].upper==1,"singular arithmetic preconditioner changed original box");
    const auto empty=e::exposure_detail::contractLinearSystem({I{1,1},I{},I{},I{1,1}},{I{2,2},I{2,2}},initial);
    check(!n::geometry_detail::valid(empty[0])||!n::geometry_detail::valid(empty[1]),"inconsistent linear constraints were saturated");
    auto identity=mean();identity.flow.earliest_end_us=1019000;identity.flow.latest_end_us=1021000;
    e::DeclaredFlowGeometrySpan geometry;geometry.start_us=999000;geometry.end_us=1021000;
    geometry.geometry_sha256=identity.geometry_sha256;geometry.temporal_sha256=identity.temporal_sha256;
    geometry.matrix_rad_per_m={I{4.8,5.2},I{-.1,.1},I{-.1,.1},I{-5.2,-4.8}};
    const auto d=native_test::descriptor();const auto h=native_test::inertial().evidence.artifact_sha256;
    const auto result=e::solveIntegratedPointFlow(d,identity,h,{I{.01,.01},I{-.02,-.02}},std::array{geometry},std::array{proof(999000,1024000,{0,0})},1024000,true);
    check(result.available&&contains(result.local_velocity_mps[0],.1)&&contains(result.local_velocity_mps[1],.2),"uncertain-boundary contraction lost valid current velocity");
    std::cout<<"linear_constraint_contractor largest_full_width_reduction_mps="<<largest_reduction<<"\n";
}
}
int main(){try{algebra();failures();uncertainTiming();integratedGeometry();uncertainIntegratedGeometry();linearConstraintContraction();std::cout<<"native_exposure_transport checks="<<checks<<" control_admission=false hardware_io=false\n";return 0;}
catch(const std::exception& x){std::cerr<<x.what()<<'\n';return 1;}}
