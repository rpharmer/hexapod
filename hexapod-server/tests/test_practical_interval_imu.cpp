#include "support/practical_interval_imu.hpp"
#include "support/practical_interval_session.hpp"
#include <iostream>
#include <random>

namespace p=practical_probabilistic;namespace i=practical_interval;
unsigned checks{};
void check(bool good,const char* why){++checks;if(!good)throw std::runtime_error(why);}
void near(double a,double b,double tol,const char* why){check(std::abs(a-b)<=tol,why);}
p::Model model(){p::Model m;m.white={};m.persistent_sd={};m.range_bias_sd=0;m.accel_process_density=0;return m;}
p::Event imu(uint64_t k,double acceleration=0){p::Event e;e.kind=p::Kind::Imu;e.sequence=k+1;
    e.end=e.delivered=1000000+k*5000;e.start=k?e.end-5000:e.end;e.values[8]=9.80665+acceleration;return e;}
p::State seed(const p::Model& m){p::Filter f(1000000,m);auto s=f.snapshot(1000000);p::apply(s,imu(0),m);s.x[0]=.14;return s;}
void impulse(){
    auto m=model();auto s=seed(m);s.p={};i::advance(s,imu(1,100),m);
    near(s.x[1],.5,1e-12,"completed impulse did not change CURRENT velocity");
    near(s.x[0],.14125,1e-12,"constant-acceleration position model");
    i::advance(s,imu(2,0),m);near(s.x[1],.5,1e-12,"old interval force forecast into next interval");
    near(s.x[0],.14375,1e-12,"coast interval displacement");
    p::Filter original(1000000,m);check(original.submit(imu(0)),"point seed");
    check(!original.submit(imu(1,100)),"old qualified point filter silently accepted interval input");
    i::Filter correct(1000000,m);check(correct.submit(imu(0))&&correct.submit(imu(1,100)),"interval submit");
    const auto held=correct.snapshot(1010000);check(held.time==1005000,"past state retimestamped as present prediction");
    near(held.x[1],.5,1e-12,"query manufactured an unobserved acceleration");
}
void covariance(){
    auto m=model();m.white[8][8]=.0004;auto s=seed(m);s.p={};s.p[0][0]=.0001;s.p[1][1]=.0009;
    i::advance(s,imu(1),m);constexpr double dt=.005,q=.0004;
    near(s.p[1][1],.0009+dt*dt*q,1e-12,"velocity covariance missed new packet uncertainty");
    near(s.p[0][0],.0001+dt*dt*.0009+.25*std::pow(dt,4)*q,1e-12,"height covariance");
    near(s.p[1][p::Held+8],-dt*q,1e-12,"new force/velocity cross covariance lost");
    near(s.p[0][p::Held+8],-.5*dt*dt*q,1e-12,"new force/height cross covariance lost");
    near(s.p[p::Held+8][p::Held+8],q,1e-12,"new held variance lost");
    // Same accelerometer uncertainty drives multiple intervals through a
    // persistent error, and must not be replaced by independent white draws.
    m=model();s=seed(m);s.p={};s.p[p::Bias+8][p::Bias+8]=q;
    for(unsigned k=1;k<=4;++k)i::advance(s,imu(k),m);
    near(s.p[1][1],.02*.02*q,2e-11,"persistent force variance was redrawn each interval");
    near(s.p[1][p::Bias+8],-.02*q,2e-11,"persistent force cross covariance lost");
    // Verify the full two-context linearized covariance using independent
    // directional perturbations. No hypothesis deletion or variance repair.
    m=model();m.accel_process_density=0;
    std::mt19937 rng(1781);std::normal_distribution<double> normal;
    for(unsigned trial=0;trial<30;++trial){auto before=seed(m);before.p={};before.x[4]=.07;before.context[0]=.03;
        before.context[1]=-.02;auto e=imu(1);e.values[0]=.031;e.values[1]=-.019;e.values[6]=.2;
        std::array<p::Vector,4> old_directions{};std::array<i::Noise,3> new_directions{};
        for(auto& d:old_directions)for(auto& v:d)v=normal(rng)*.0001;
        for(auto& d:new_directions)for(auto& v:d)v=normal(rng)*.0001;
        for(size_t a=0;a<p::N;++a)for(size_t b=0;b<p::N;++b)
            for(const auto& d:old_directions)before.p[a][b]+=d[a]*d[b];
        // Positive diagonal keeps the model's independent Cholesky validation
        // away from rank-deficient white-covariance roundoff in this test.
        m.white={};for(size_t a=0;a<9;++a){m.white[a][a]=1e-12;
            for(size_t b=0;b<9;++b)for(const auto& d:new_directions)m.white[a][b]+=d[a]*d[b];}
        auto after=before;i::advance(after,e,m);p::finite(after);
        p::Matrix expected{};constexpr double eps=1e-3;
        for(const auto& d:old_directions){auto plus=before,minus=before;
            for(size_t a=0;a<p::N;++a){plus.x[a]+=eps*d[a];minus.x[a]-=eps*d[a];}
            const auto x=i::transition(plus,e,m),y=i::transition(minus,e,m);p::Vector response{};
            for(size_t a=0;a<p::N;++a)response[a]=(x[a]-y[a])/(2*eps);
            for(size_t a=0;a<p::N;++a)for(size_t b=0;b<p::N;++b)expected[a][b]+=response[a]*response[b];}
        for(size_t n=0;n<12;++n){i::Noise d{};
            if(n<3)d=new_directions[n];else d[n-3]=1e-6;
            auto plus=d,minus=d;for(size_t a=0;a<9;++a){plus[a]*=eps;minus[a]*=-eps;}
            const auto x=i::transition(before,e,m,plus),y=i::transition(before,e,m,minus);p::Vector response{};
            for(size_t a=0;a<p::N;++a)response[a]=(x[a]-y[a])/(2*eps);
            for(size_t a=0;a<p::N;++a)for(size_t b=0;b<p::N;++b)expected[a][b]+=response[a]*response[b];}
        for(size_t a=0;a<p::N;++a)for(size_t b=0;b<p::N;++b)
            near(after.p[a][b],expected[a][b],1e-11,"joint two-packet covariance differs from directional oracle");
    }
}
void ordering(){
    const auto m=model();i::Filter ordered(1000000,m),delayed(1000000,m);
    const auto first=imu(0);check(ordered.submit(first)&&delayed.submit(first),"seed rejection");
    p::Event range=first;range.kind=p::Kind::Range;range.values={};range.values[0]=.155;
    check(ordered.submit(range)&&delayed.submit(range),"initial range");
    for(uint64_t k=1;k<=40;++k){auto e=imu(k,.05*std::sin(double(k)));check(ordered.submit(e),"ordered interval");
        if(k==20){auto r=range;r.sequence=2;r.start=r.end=r.delivered=e.end;
            check(ordered.submit(r)&&delayed.submit(r),"early range not retained");}
        check(delayed.submit(e),"delayed interval replay");}
    const auto a=ordered.snapshot(1200000),b=delayed.snapshot(1200000);
    check(a.x==b.x&&a.p==b.p,"contact-order-independent chronological replay lost");
    auto duplicate=imu(40,.05*std::sin(40.));duplicate.delivered+=1000;
    const auto revision=delayed.revision();
    check(delayed.submit(duplicate),"identical duplicate rejected");
    check(delayed.revision()==revision,"duplicate invented a new input revision");
    duplicate.values[8]+=.01;check(!delayed.submit(duplicate),"mutated interval ID accepted");
    bool revoked=false;try{(void)delayed.snapshot(1201000);}catch(const std::exception&){revoked=true;}
    check(revoked,"integrity failure published old state");
    i::Filter long_run(1000000,m);check(long_run.submit(first),"long seed");
    for(uint64_t k=1;k<=300;++k){check(long_run.submit(imu(k)),"bounded history retirement broke contiguity");
        check(long_run.retained()<=42&&long_run.applications()<=2,"unbounded history or whole-window replay on ordered stream");}
    for(unsigned mode=0;mode<4;++mode){i::Filter bad(1000000,m);check(bad.submit(first),"bad-case seed");auto e=imu(1);
        if(mode==0)e.start=e.end;
        if(mode==1)e.values[6]=NAN;
        if(mode==2)e.sequence=2,e.start=1000000,e.end=e.delivered=1010000;
        if(mode==3)e.delivered=e.end-1;
        check(!bad.submit(e),"unsupported operator/time/value accepted");}
}
void session(){
    const auto m=model();
    for(auto source:{ImuSourceKind::Unknown,ImuSourceKind::PhysicalUnqualified,ImuSourceKind::ContactPlaneSynthetic}){
        i::Session bad(m);check(!bad.reset(1,1000000,17,source,ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom),
            "physical/unknown source entered interval session");}
    for(auto op:{ImuAccelerationOperator::Unknown,ImuAccelerationOperator::GravityOnlyProxy,
                 ImuAccelerationOperator::PhysicsMeanWithEndpointLeverApproximation}){
        i::Session bad(m);check(!bad.reset(1,1000000,17,ImuSourceKind::PhysicsSimulation,op),"unsupported operator entered session");}
    i::Session owned(m);check(owned.reset(1,1000000,17,ImuSourceKind::PhysicsSimulation,
        ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom),"owned interval session reset");
    for(uint64_t k=0;k<=60;++k){auto e=imu(k);check(owned.submit(1,17,e),"session interval");
        if(k%20==0){auto r=e;r.kind=p::Kind::Range;r.sequence=k/20+1;r.start=r.end;r.values={};r.values[0]=.155;
            check(owned.submit(1,17,r),"session range");}
        if(k&&k%4==0){auto f=e;f.kind=p::Kind::Flow;f.sequence=k/4;f.start=f.end-20000;f.values={};
            check(owned.submit(1,17,f),"session exposure");}
        const auto out=owned.snapshot(e.end);check(bool(out)&&out->state.time==e.end&&out->current_complete,"current completed endpoint");
        if(k>=50)check(out->height_observable&&out->velocity_observable&&out->tilt_observable,"supported observations unavailable");
        check(!out->control_authority&&!out->uncertainty_qualified,"session grants authority");
    }
    const auto old=owned.snapshot(1305000);check(old&&!old->current_complete&&old->state.time==1300000&&
        !old->height_observable&&!old->velocity_observable&&!old->tilt_observable,"past state masqueraded as a current observation");
    check(!owned.snapshot(1304000)&&owned.requiresRestart(),"clock rollback did not fence session");
    check(!owned.reset(1,1400000,17,ImuSourceKind::PhysicsSimulation,ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom),
        "same epoch rearmed failed source");
    check(owned.reset(2,1400000,19,ImuSourceKind::PhysicsSimulation,ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom),"fresh epoch failed");
    auto first=imu(0);first.start=first.end=first.delivered=1400000;
    check(!owned.submit(2,17,first)&&owned.requiresRestart(),"wrong clock domain accepted");
    check(owned.reset(3,1500000,19,ImuSourceKind::PhysicsSimulation,ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom),"new clock epoch");
    owned.sourceLost();check(!owned.snapshot(1500000)&&owned.requiresRestart(),"source loss did not revoke");
    i::Session missing(m);check(missing.reset(1,1000000,17,ImuSourceKind::PhysicsSimulation,
        ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom)&&missing.submit(1,17,imu(0)),"missing-interval setup");
    // New packets keep arriving, but the missing FIRST interval cannot be
    // hidden by the later acquisition timestamps or treated as zero force.
    for(uint64_t k=2;k<=12;++k)check(missing.submit(1,17,imu(k)),"pending interval rejected too early");
    check(!missing.snapshot(1060000)&&missing.requiresRestart(),"unresolved interval hole outlived the 50 ms limit");
}
int main(){try{impulse();covariance();ordering();session();std::cout<<"interval IMU checks="<<checks<<" control_authority=false uncertainty_qualified=false\n";return 0;}
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
