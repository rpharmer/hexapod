#include "support/native_vertical_fixture.hpp"
#include <iostream>
#include <random>
#include <stdexcept>
#include <vector>

namespace practical_native {
struct NativeVerticalSetReferenceAudit {
    // A separately computed long-double half-plane vertex oracle. The tiny
    // long-double guard is only reference classification at an exact facet;
    // production uses directed interval arithmetic, never this tolerance.
    static bool enclosed(const NativeVerticalSet& set){
        const auto bounds=set.bounds();size_t count=0;
        const auto fresh=NativeVerticalSet::boundsFrom(set.enumerateVertices());
        for(size_t k=0;k<2;++k)if(bounds[k].lower!=fresh[k].lower||bounds[k].upper!=fresh[k].upper)return false;
        constexpr std::array<std::array<double,2>,12> objectives{{{1,0},{-1,0},{0,1},{0,-1},{1,.003},{1,-.017},{-1,.033},{-1,-.141},{1,.199},{-1,-.205},{.37,.051},{-.93,.283}}};
        std::array<long double,objectives.size()> reference{};reference.fill(-INFINITY);
        for(size_t i=0;i<set.kDirections;++i)for(size_t j=i+1;j<set.kDirections;++j){
            const long double a=set.directions[i][0],b=set.directions[i][1],c=set.directions[j][0],d=set.directions[j][1];
            const long double determinant=a*d-b*c;if(!determinant)continue;
            const long double x=(static_cast<long double>(set.support_[i])*d-b*set.support_[j])/determinant;
            const long double y=(a*set.support_[j]-static_cast<long double>(set.support_[i])*c)/determinant;
            bool feasible=true;
            for(size_t k=0;k<set.kDirections;++k){
                const long double p=set.directions[k][0]*x,q=set.directions[k][1]*y;
                const long double guard=8*std::numeric_limits<long double>::epsilon()*(std::abs(p)+std::abs(q)+std::abs(set.support_[k]));
                if(p+q>set.support_[k]+guard){feasible=false;break;}}
            if(!feasible)continue;
            ++count;
            if(!(bounds[0].lower<=x&&x<=bounds[0].upper&&bounds[1].lower<=y&&y<=bounds[1].upper))return false;
            for(size_t k=0;k<objectives.size();++k)reference[k]=std::max(reference[k],objectives[k][0]*x+objectives[k][1]*y);
        }
        // A bounding-box check alone would miss a lost slanted extreme point.
        // Audit support at off-grid objectives using the independent all-pairs
        // oracle, not the facet-clipping arithmetic used by the implementation.
        for(size_t k=0;k<objectives.size();++k){const auto objective=objectives[k];
            const double bound=NativeVerticalSet::maximum(set.vertices(),{{{objective[0],objective[0]},{objective[1],objective[1]}}});
            if(static_cast<long double>(bound)<reference[k])return false;
        }
        return count>0;
    }
    static bool degeneracies(){
        NativeVerticalSet point;point.valid_=true;point.support_.fill(0);
        if(!point.available()||!enclosed(point))return false;
        for(const auto& bounds:point.bounds())if(!(bounds.lower<=0&&bounds.upper>=0))return false;
        for(double scale:{1e-6,1.,1000.}){
            NativeVerticalSet line({.174*scale,.174*scale},{-.02*scale,.03*scale});
            if(!line.available()||!enclosed(line))return false;
            if(!line.constrainSpeed({.001*scale,.001*scale})||!enclosed(line))return false;
        }
        return true;
    }
    static bool coastingNoWrap(){
        NativeVerticalSet set({.17,.18},{-.15,.15});
        for(unsigned step=1;step<=20;++step){
            if(!set.predict(10000,{0,0}))return false;
            const long double time=static_cast<long double>(step)/100;
            // Exact sheared initial rectangle, independently evaluated at all
            // its corners. No sensor data, fitted seed or stochastic premise.
            for(double velocity_weight:{-.23,-.173,-.019,0.,.007,.087,.223})for(double position_weight:{-1.,1.}){
                long double exact=-INFINITY;
                for(double h:{.17,.18})for(double v:{-.15,.15})exact=std::max(exact,position_weight*(h+time*v)+velocity_weight*v);
                const double bound=NativeVerticalSet::maximum(set.vertices(),{{{position_weight,position_weight},{velocity_weight,velocity_weight}}});
                // 1e-11 is solely a numerical no-wrapping regression ceiling,
                // not a feasibility epsilon or any physical/model tolerance.
                if(static_cast<long double>(bound)<exact||static_cast<long double>(bound)-exact>1e-11L)return false;
            }
        }
        return true;
    }
};
}
namespace n=practical_native;using namespace native_test;
namespace {
unsigned checks{};void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
bool contains(n::NativeEnclosure x,double value){return x.lower<=value&&x.upper>=value;}
void accelerationKernel(){
    // Independent long-double antiderivative, including roots INSIDE a step.
    // The bang-bang maximizing acceleration may change at that root: a single
    // constant-acceleration line would fail this check.
    for(double position:{-1.,0.,1.})for(double speed:{-.2,-.1,-.005,0.,.005,.1,.2})
        for(uint64_t micros:{1ULL,5000ULL,10000ULL})for(n::NativeEnclosure a:std::array<n::NativeEnclosure,3>{{{-.3,.2},{.1,.4},{-.4,-.1}}}){
            const long double t=static_cast<long double>(micros)/1000000;
            const auto primitive=[&](long double s){return static_cast<long double>(position)*(t*s-s*s/2)+static_cast<long double>(speed)*s;};
            const long double root=position?std::clamp(t+static_cast<long double>(speed)/position,0.L,t):0.L;
            const auto integrate=[&](long double left,long double right){const long double middle=(left+right)/2;
                const long double kernel=position*(t-middle)+speed;return (primitive(right)-primitive(left))*(kernel>=0?a.upper:a.lower);};
            const long double exact=integrate(0,root)+integrate(root,t);
            const double seconds=double(micros)/1000000.;
            const n::NativeEnclosure dt{n::geometry_detail::down(seconds),n::geometry_detail::up(seconds)};
            const auto bound=n::vertical_detail::accelerationSupport({position,speed},dt,a);
            check(static_cast<long double>(bound.lower)<=exact&&exact<=static_cast<long double>(bound.upper),"arbitrary-acceleration support lost bang-bang extremum");
            // Separately integrate a smooth varying acceleration by its exact
            // polynomial moments. It too must remain below the support.
            const long double smooth=a.lower+(a.upper-a.lower)/2.L;
            const long double dh=a.lower*t*t/2+(a.upper-a.lower)*t*t/6;
            const long double objective=position*dh+speed*t*smooth;
            check(objective<=static_cast<long double>(bound.upper),"varying-acceleration integral exceeded support");
        }
    const auto tightened=n::vertical_detail::accelerationSupport({1,-.005},{.01,.01},{-1,1});
    check(tightened.upper<.000026,"interior sign-change support reverted to independent-integral box");
}
void setProperties(){std::mt19937 rng(0x753c);std::uniform_real_distribution<double> u(-1,1);
    check(n::NativeVerticalSetReferenceAudit::degeneracies(),"facet geometry lost a point, line or scaled degeneracy");
    check(n::NativeVerticalSetReferenceAudit::coastingNoWrap(),"10 ms propagation wrapped the exact coasting parallelogram");
    for(size_t trial=0;trial<60;++trial){double h=.174,v=.015;n::NativeVerticalSet set({h-.001,h+.001},{v-.002,v+.002});
        for(size_t k=0;k<100;++k){const double a=.2*u(rng),j=2*u(rng),dt=.01;
            const n::NativeEnclosure acceleration{std::min(a,a+j*dt),std::max(a,a+j*dt)};
            check(set.predict(10000,acceleration),"joint set prediction failed");
            h+=v*dt+.5*a*dt*dt+j*dt*dt*dt/6;v+=a*dt+.5*j*dt*dt;
            const auto box=set.bounds();check(contains(box[0],h)&&contains(box[1],v),"varying-acceleration truth escaped joint set");
            if(k%10==0){check(set.constrainHeight({h-.001,h+.001}),"valid height constraint rejected");
                check(contains(set.bounds()[1],v),"height correction over-contracted true velocity");
                check(n::NativeVerticalSetReferenceAudit::enclosed(set),"optimized bounds excluded independently computed half-plane vertex");}
        }
    }
    n::NativeVerticalSet bias({.174,.174},{0,0});for(size_t i=0;i<100;++i)check(bias.predict(10000,{-.1,.1}),"persistent-bias propagation failed");
    check(bias.bounds()[1].lower<=-.1&&bias.bounds()[1].upper>=.1,"persistent bias averaged down like white noise");
    const auto before=bias.bounds();check(!bias.constrainHeight({10,11}),"inconsistent height clipped into validity");
    check(bias.bounds()[0].lower==before[0].lower&&bias.bounds()[0].upper==before[0].upper,"failed correction mutated state");
    check(!bias.predict(10001,{0,0}),"prediction step budget bypassed");
}
void replay(){auto settings=verticalSettings();const auto a=acceleration(1,970000,1000000);const auto h=height(1,990000);
    check(a.available&&h.available,"fixture projection failed");
    std::array<n::NativeEnclosure,2> reference{};
    for(size_t run=0;run<2;++run){n::NativeVerticalProvider stable(settings);
        if(run){stable.addHeight(h,1000000);stable.addAcceleration(a,1000000);}else{stable.addAcceleration(a,1000000);stable.addHeight(h,1000000);}
        auto final=stable.advance(1000000);check(final.available&&contains(final.state[0],.174)&&contains(final.state[1],0),"vertical initialization/constraint failed");
        if(!run)reference=final.state;
        for(size_t k=0;k<2;++k)check(final.state[k].lower==reference[k].lower&&final.state[k].upper==reference[k].upper,"delivery order changed replay result");
        const auto exposure=stable.exposure(970000,990000,1000000);
        check(exposure.evidence.state==n::State::Supported&&contains(exposure.local_vertical_velocity_mps,0),"full-exposure vertical speed unavailable");
        const auto exposure_height=stable.exposureHeight(970000,990000,1000000);
        check(exposure_height.evidence.state==n::State::Supported&&contains(exposure_height.body_height_m,.174),"full-exposure height unavailable");
        stable.addHeight(h,1000000);stable.addAcceleration(a,1000000);final=stable.advance(1000000);
        for(size_t k=0;k<2;++k)check(final.state[k].lower==reference[k].lower&&final.state[k].upper==reference[k].upper,"duplicates/replay narrowed state");
        check(stable.advance(1010000).status==n::VerticalStatus::MissingAcceleration,"uncovered tail acceleration silently filled");
        check(!n::nonzero(stable.exposure(980000,990000,1000000).evidence.artifact_sha256),"failed advance left old exposure reusable");
        const auto next=acceleration(2,1000000,1020000);const auto delayed=height(2,1010000);
        if(run){stable.addHeight(delayed,1020000);stable.addAcceleration(next,1020000);}else{stable.addAcceleration(next,1020000);stable.addHeight(delayed,1020000);}
        check(stable.advance(1020000).available,"late correction did not replay");
        stable.sourceFault();check(!stable.advance(1020000).available&&!n::nonzero(stable.exposure(1000000,1020000,1020000).evidence.artifact_sha256),"source fault resurrected vertical history");
    }
}
void failures(){auto settings=verticalSettings();settings.initial.evidence.state=n::State::Unknown;n::NativeVerticalProvider noSeed(settings);
    check(noSeed.advance(1000000).status==n::VerticalStatus::InitialUnavailable,"unknown initial speed became zero");
    settings=verticalSettings();n::NativeVerticalProvider jump(settings);check(jump.advance(10000000).status==n::VerticalStatus::ReplayLimit,"unbounded catch-up loop accepted");
    n::NativeVerticalProvider bad(settings);auto input=acceleration(1,970000,1000000);input.evaluated_us=1000000;input.epoch++;
    check(bad.addAcceleration(input,1000000)==n::VerticalStatus::InvalidInput,"source epoch mismatch accepted");
    n::NativeVerticalProvider conflict(settings);input=acceleration(1,970000,1000000);input.evaluated_us=1000000;
    conflict.addAcceleration(input,1000000);input.acceleration_local_mps2[2].lower+=.001;
    check(conflict.addAcceleration(input,1000000)==n::VerticalStatus::SourceFault,"same-ID conflicting acceleration accepted");
}
}
int main(){try{accelerationKernel();setProperties();replay();failures();std::cout<<"native_vertical checks="<<checks<<" no_zero_velocity_default=true control_authority=false\n";return 0;}
catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
