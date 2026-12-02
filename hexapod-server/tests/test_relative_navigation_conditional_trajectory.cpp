#include "support/relative_navigation_conditional_trajectory.hpp"
#include "support/relative_navigation_history_search.hpp"
#include <chrono>
#include "support/relative_navigation_shadow_worker.hpp"
#include "support/relative_navigation_deadline_profile.hpp"
#include <condition_variable>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>
using namespace test_local::relative_navigation;
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace hs=cl::history_search;
namespace {
unsigned checks=0;double maximum_error=0,maximum_mean_error=0,maximum_covariance_error=0,maximum_evidence_error=0;bool mixed=false,maneuver=false;uint64_t cadence_us=10000;
void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
void near(double a,double b,double tolerance,const char* why){check(std::isfinite(a)&&std::isfinite(b),why);maximum_error=std::max(maximum_error,std::abs(a-b));check(std::abs(a-b)<tolerance,why);}
uint64_t timeAt(unsigned i){uint64_t t=1000000;for(unsigned j=1;j<=i;++j)t+=mixed?std::array<uint64_t,3>{5000,20000,10000}[(j-1)%3]:cadence_us;return t;}
ExposureKnot knot(unsigned i){ExposureKnot k;k.stream=1;k.sequence=i+2;k.acquisition_us=timeAt(i);k.calibration_revision=7;
    k.mount.configured=k.acquisition_qualified=true;k.mount.position_m={.03,-.015,.01};const double t=(timeAt(i)-timeAt(0))*1e-6;
    k.height_m=.17+.003*std::sin(3*t);k.body_gyro={0,0,maneuver?.45:.12+.02*std::sin(2*t)};
    k.known_world_acceleration=maneuver?Vec3{t<=.1200001?.6:-.8,.3*std::sin(8*t),0}:Vec3{.15*std::cos(3*t),-.1*std::sin(2*t),0};return k;}
std::vector<cl::Node> nodes(bool persistent_fault=false,unsigned order=3){std::vector<cl::Node> out;const auto one=cl::gaussianNodes(order);
    for(const auto& a:one)for(const auto& b:one){cl::Node n;n.weight=a[1]*b[1];n.gain={.08*a[0],.02*a[0]+.06*b[0]};
        n.mean={.12,-.04,.003*a[0],-.002*b[0]};n.covariance[0][0]=n.covariance[1][1]=.0016;n.covariance[2][2]=.000225;n.covariance[3][3]=.000144;
        if(!persistent_fault)out.push_back(n);
        else for(unsigned mode=0;mode<3;++mode){auto c=n;c.weight*=mode==0?.8:.1;const double offset=mode==0?0:(mode==1?.2:-.2);c.mean[2]+=offset;c.mean[3]+=offset;out.push_back(c);}}
    return out;
}
cl::TrajectorySettings settings(size_t cap=6,double faults=0){cl::TrajectorySettings s;s.known_geometry_model_declared=true;s.maximum_knots=cap;s.faults.declared=true;s.faults.probability=faults;return s;}
cl::CapturePlan plan(unsigned first,unsigned count=4){cl::CapturePlan p;p.epoch=1;p.stream=2;p.calibration_revision=7;
    for(unsigned i=first;i<first+count;++i)p.slots.push_back({i,timeAt(i>1?i-2:0),timeAt(i)});
    return p;}
cl::TrajectoryRecord record(unsigned i,unsigned arrival){cl::TrajectoryRecord r;auto& p=r.packet;p.stream=2;p.sequence=i;
    p.start_us=timeAt(i>1?i-2:0);p.end_us=timeAt(i);p.arrival_us=timeAt(arrival);p.calibration_revision=7;
    p.interval_qualified=p.independent_camera_noise=true;p.mean_rate={.65+.004*i,.21-.003*i};return r;}
using Rows=std::vector<std::vector<double>>;
struct BatchResult {std::vector<double> mean;cl::TrajectorySquare covariance;double log_evidence{},nis{};};
// Original independent primitive construction. No cloned propagation, recursive
// covariance update, reused gains or replay checkpoint in this batch oracle.
struct PrimitiveBatch {
    unsigned last;size_t n,basis;std::vector<double> mean;Rows coefficients;std::vector<double> yaw;
    explicit PrimitiveBatch(unsigned end,const cl::Node& node):last(end),n(4*(end+1)+2),basis(4+4*end),mean(n),coefficients(n,std::vector<double>(basis)),yaw(end+1){
        std::array<std::array<double,4>,4> lower{};
        for(size_t i=0;i<4;++i)for(size_t j=0;j<=i;++j){double v=node.covariance[i][j];for(size_t k=0;k<j;++k)v-=lower[i][k]*lower[j][k];
            if(i==j)lower[i][j]=std::sqrt(v);else lower[i][j]=lower[j][j]?v/lower[j][j]:0;}
        for(unsigned i=0;i<=end;++i){const double t=(timeAt(i)-timeAt(0))*1e-6;mean[4*i]=node.mean[0]*t;mean[4*i+1]=node.mean[1]*t;mean[4*i+2]=node.mean[0];mean[4*i+3]=node.mean[1];
            for(size_t a=0;a<2;++a)for(size_t u=0;u<4;++u){coefficients[4*i+a][u]=t*lower[a][u];coefficients[4*i+2+a][u]=lower[a][u];}
            for(unsigned j=1;j<=i;++j){const double dt=(timeAt(j)-timeAt(j-1))*1e-6,after=(timeAt(i)-timeAt(j))*1e-6,sd=.05*std::sqrt(dt);const auto k=knot(j);
                yaw[i]+=dt*k.body_gyro.z;
                for(size_t a=0;a<2;++a){const double acceleration=a?k.known_world_acceleration.y:k.known_world_acceleration.x;
                    mean[4*i+a]+=acceleration*dt*(after+.5*dt);mean[4*i+2+a]+=acceleration*dt;
                    const size_t u=4+4*(j-1)+2*a;coefficients[4*i+a][u]=sd*(after+.5*dt);coefficients[4*i+a][u+1]=sd*dt/std::sqrt(12.);coefficients[4*i+2+a][u]=sd;}}
        }
        for(size_t a=0;a<2;++a){mean[n-2+a]=node.mean[2+a];for(size_t u=0;u<4;++u)coefficients[n-2+a][u]=lower[2+a][u];}
    }
    double covariance(size_t i,size_t j)const{double v=0;for(size_t u=0;u<basis;++u)v+=coefficients[i][u]*coefficients[j][u];return v;}
    std::array<std::vector<double>,2> h(const cl::TrajectoryRecord& r,const cl::Node& node,cl::Pair& offset)const{
        std::array<std::vector<double>,2> out{std::vector<double>(n),std::vector<double>(n)};offset={};const double span=(r.packet.end_us-r.packet.start_us)*1e-6;
        for(unsigned i=1;i<=last;++i)if(timeAt(i)>r.packet.start_us&&timeAt(i)<=r.packet.end_us){const auto a=knot(i-1),b=knot(i);const double dt=(timeAt(i)-timeAt(i-1))*1e-6;
            const double range=.5*(a.height_m+b.height_m)+.01,angle=.5*(yaw[i-1]+yaw[i]),c=std::cos(angle),s=std::sin(angle),weight=dt/span;
            const std::array<cl::Pair,2> t{{{c/range,s/range},{s/range,-c/range}}};const cl::Pair d{.015*b.body_gyro.z/range,-.03*b.body_gyro.z/range};
            for(size_t axis=0;axis<2;++axis){offset[axis]+=weight*(1-node.gain[axis])*d[axis];out[axis][n-2+axis]=-1;
                for(size_t j=0;j<2;++j){const double v=weight*(1-node.gain[axis])*t[axis][j]/dt;out[axis][4*i+j]+=v;out[axis][4*(i-1)+j]-=v;}}}
        return out;
    }
    BatchResult condition(const std::vector<cl::TrajectoryRecord>& records,const cl::Node& node,unsigned mask=0,const cl::FaultModel& faults={})const{
        const size_t m=2*records.size();Rows hrows;std::vector<double> residual;Rows noise(m,std::vector<double>(m));
        for(size_t i=0;i<records.size();++i){cl::Pair offset{};const auto rows=h(records[i],node,offset);const auto& r=((mask>>i)&1)?faults.covariance:records[i].packet.camera_noise;
            for(size_t a=0;a<2;++a){hrows.push_back(rows[a]);double v=records[i].packet.mean_rate[a]-offset[a];for(size_t j=0;j<n;++j)v-=rows[a][j]*mean[j];residual.push_back(v);
                for(size_t b=0;b<2;++b)noise[2*i+a][2*i+b]=r[a][b];}}
        Rows cross(n,std::vector<double>(m)),observation(m,std::vector<double>(basis));
        for(size_t j=0;j<m;++j)for(size_t u=0;u<basis;++u)for(size_t i=0;i<n;++i)observation[j][u]+=hrows[j][i]*coefficients[i][u];
        for(size_t i=0;i<n;++i)for(size_t j=0;j<m;++j)for(size_t u=0;u<basis;++u)cross[i][j]+=coefficients[i][u]*observation[j][u];
        Rows l(m,std::vector<double>(m));
        for(size_t i=0;i<m;++i)for(size_t j=0;j<=i;++j){double v=noise[i][j];for(size_t u=0;u<basis;++u)v+=observation[i][u]*observation[j][u];for(size_t u=0;u<j;++u)v-=l[i][u]*l[j][u];
            if(i==j){check(v>0,"primitive batch positive innovation");l[i][j]=std::sqrt(v);}else l[i][j]=v/l[j][j];}
        auto solve=[&](std::vector<double> x){for(size_t i=0;i<m;++i){for(size_t j=0;j<i;++j)x[i]-=l[i][j]*x[j];x[i]/=l[i][i];}
            for(size_t i=m;i-->0;){for(size_t j=i+1;j<m;++j)x[i]-=l[j][i]*x[j];x[i]/=l[i][i];}return x;};
        BatchResult out;out.mean=mean;out.covariance=cl::TrajectorySquare(n);const auto alpha=solve(residual);
        for(size_t i=0;i<m;++i)out.nis+=residual[i]*alpha[i];
        for(size_t i=0;i<m;++i)out.log_evidence-=.5*residual[i]*alpha[i]+std::log(l[i][i])+.5*std::log(2*std::acos(-1.));
        Rows solved(n);for(size_t i=0;i<n;++i)solved[i]=solve(cross[i]);
        for(size_t i=0;i<n;++i){for(size_t j=0;j<m;++j)out.mean[i]+=cross[i][j]*alpha[j];for(size_t j=0;j<n;++j){double v=covariance(i,j);for(size_t u=0;u<m;++u)v-=cross[i][u]*solved[j][u];out.covariance[i][j]=v;}}
        return out;
    }
};
void compareBatch(const cl::ConditionalTrajectory& filter,unsigned last,const std::vector<cl::TrajectoryRecord>& records,const std::vector<cl::Node>& prior){
    const auto& state=filter.audit();const size_t dimension=state.components[0].mean.size(),retained=state.knots.size();
    const auto original=[&](size_t i){return i<4*retained?i+4*(last+1-retained):4*(last+1)+i-4*retained;};
    std::vector<BatchResult> expected;std::vector<double> weights;double maximum=-INFINITY;
    for(const auto& node:prior){PrimitiveBatch oracle(last,node);expected.push_back(oracle.condition(records,node));const double w=std::log(node.weight)+expected.back().log_evidence;weights.push_back(w);maximum=std::max(maximum,w);}
    double sum=0;for(double w:weights)sum+=std::exp(w-maximum);const double evidence=maximum+std::log(sum);
    maximum_evidence_error=std::max(maximum_evidence_error,std::abs(state.log_evidence-evidence));
    near(state.log_evidence,evidence,1e-7,"complete marginal likelihood vs original primitives");check(state.components.size()==prior.size(),"no prior-node resampling/pruning");
    for(size_t k=0;k<prior.size();++k){const auto& c=state.components[k];near(c.log_weight,weights[k]-evidence,1e-7,"persistent node posterior probability vs batch");
        for(size_t i=0;i<dimension;++i){maximum_mean_error=std::max(maximum_mean_error,std::abs(c.mean[i]-expected[k].mean[original(i)]));near(c.mean[i],expected[k].mean[original(i)],1e-8,"full retained conditional mean vs primitive batch");
            for(size_t j=0;j<dimension;++j){maximum_covariance_error=std::max(maximum_covariance_error,std::abs(c.covariance[i][j]-expected[k].covariance[original(i)][original(j)]));near(c.covariance[i][j],expected[k].covariance[original(i)][original(j)],1e-9,"full retained cross covariance vs primitive batch");}}}
}
void bounded(const cl::ConditionalTrajectory& f,size_t cap){const auto& d=f.diagnostics();check(f.audit().knots.size()<=cap&&d.anchor_knots<=2*cap&&d.peak_workspace_knots<=2*cap+1,"explicit trajectory/anchor bounds");
    check(d.accepted==d.folded+d.pending&&d.factor_applications<=128*d.replay_passes,"exact-once factors and bounded replay work");}
void algebra(){const auto prior=nodes();
    for(unsigned profile=0;profile<2;++profile){mixed=profile;std::array<unsigned,4> order{0,1,2,3};std::vector<double> canonical;
        do{cl::ConditionalTrajectory f(settings());check(f.start(knot(0),prior)&&f.beginWindow(plan(1)),"conditional start/plan");for(unsigned i=1;i<=5;++i)check(f.predict(knot(i)),"conditional stochastic prediction");
            check(!f.posterior(timeAt(5)).computed,"prior/incomplete schedule not posterior availability");std::vector<cl::TrajectoryRecord> captured;
            for(unsigned j:order){const auto r=record(j+1,5);check(f.update(r,timeAt(5)),"delayed overlapping conditional factor");captured.push_back(r);std::sort(captured.begin(),captured.end(),[](const auto& a,const auto& b){return a.packet.end_us<b.packet.end_us;});compareBatch(f,5,captured,prior);}
            const auto out=f.posterior(timeAt(5));check(out.computed&&!out.confidence_qualified&&!out.control_qualified,"diagnostic conditional posterior only");
            std::vector<double> fingerprint;for(const auto& c:f.audit().components){fingerprint.push_back(c.log_weight);fingerprint.insert(fingerprint.end(),c.mean.begin(),c.mean.end());fingerprint.insert(fingerprint.end(),c.covariance.values.begin(),c.covariance.values.end());}
            if(canonical.empty())canonical=fingerprint;else check(fingerprint==canonical,"all 24 orders bitwise identical conditional components");bounded(f,6);
        }while(std::next_permutation(order.begin(),order.end()));
    }
}
void retirement(){const auto prior=nodes();
    for(unsigned profile=0;profile<2;++profile){mixed=profile;cl::ConditionalTrajectory small(settings(4)),large(settings(12));
        check(small.start(knot(0),prior)&&large.start(knot(0),prior),"retirement starts");std::vector<cl::TrajectoryRecord> all;
        for(unsigned i=1;i<=24;++i){if(i%4==1){const auto p=plan(i);check(small.beginWindow(p)&&large.beginWindow(p),"capture windows do not reset priors");}
            check(small.predict(knot(i))&&large.predict(knot(i)),"retiring process propagation");const auto r=record(i,i);check(small.update(r,timeAt(i))&&large.update(r,timeAt(i)),"retiring overlapping observations");all.push_back(r);
            const auto& a=small.audit();const auto& b=large.audit();const size_t na=a.components[0].mean.size(),nb=b.components[0].mean.size();
            for(size_t c=0;c<prior.size();++c){near(a.components[c].log_weight,b.components[c].log_weight,1e-8,"retirement preserves gain posterior");
                for(size_t j=0;j<6;++j){const size_t u=na-6+j,v=nb-6+j;near(a.components[c].mean[u],b.components[c].mean[v],1e-8,"current motion AND persistent bias means retained");
                    for(size_t k=0;k<6;++k)near(a.components[c].covariance[u][na-6+k],b.components[c].covariance[v][nb-6+k],1e-9,"current motion/bias/gain dependency retained");}}
            bounded(small,4);bounded(large,12);if(i==8||i==24)compareBatch(small,i,all,prior);
        }
        check(small.diagnostics().folded>12,"retirement exercised beyond original window");
        const auto count=small.diagnostics().accepted;check(!small.update(record(1,24),timeAt(24))&&small.diagnostics().accepted==count,"retired prior-window record cannot re-enter");
    }
}
void changingMotion(){mixed=false;maneuver=true;cadence_us=20000;const auto prior=nodes();PrimitiveBatch generated(24,prior[4]);
    cl::ConditionalTrajectory filter(settings(4));check(filter.start(knot(0),prior),"acceleration/reversal setup");std::vector<cl::TrajectoryRecord> records;
    for(unsigned i=1;i<=24;++i){if(i%4==1)check(filter.beginWindow(plan(i)),"maneuver capture continuity");auto r=record(i,i);cl::Pair offset{};const auto h=generated.h(r,prior[4],offset);
        for(size_t a=0;a<2;++a){r.packet.mean_rate[a]=offset[a];for(size_t j=0;j<generated.n;++j)r.packet.mean_rate[a]+=h[a][j]*generated.mean[j];}
        check(filter.predict(knot(i))&&filter.update(r,timeAt(i)),"accelerate/decelerate/reverse with rotating image frame");records.push_back(r);
        if(i==12||i==24)compareBatch(filter,i,records,prior);
        bounded(filter,4);}
    const auto posterior=filter.posterior(timeAt(24));check(posterior.computed&&posterior.mean[2]<-.05,"tracked actual commanded reversal, not constant-velocity fixture");
    maneuver=false;cadence_us=10000;
}
void fences(){mixed=false;const auto prior=nodes();cl::ConditionalTrajectory f(settings());check(f.start(knot(0),prior)&&f.beginWindow(plan(1)),"fence start");
    for(unsigned i=1;i<=4;++i)check(f.predict(knot(i)),"fence predict");
    for(unsigned i=1;i<=3;++i)check(f.update(record(i,4),timeAt(4)),"partial window raw");
    check(!f.posterior(timeAt(4)).computed&&!f.beginWindow(plan(5)),"cannot hide missing planned slot by starting next window");
    auto missing=record(4,4);missing.evidence=cl::Evidence::ExogenousMissing;missing.exogenous_missing_qualified=true;
    check(f.update(missing,timeAt(4))&&f.posterior(timeAt(4)).computed&&f.posterior(timeAt(4)).last_acquisition_us==timeAt(3),"exogenous missing does not refresh evidence");
    const auto count=f.diagnostics().accepted,passes=f.diagnostics().replay_passes;
    check(f.update(record(3,4),timeAt(4))&&f.diagnostics().accepted==count&&f.diagnostics().replay_passes==passes,"duplicate not reconditioned");
    check(!f.posterior(timeAt(4)+50001).computed&&!f.posterior(timeAt(4)-1).computed,"stale/reversed host cannot renew posterior");
    missing.guard_rejected=true;check(!f.update(missing,timeAt(4))&&!f.posterior(timeAt(4)).computed,"altered missing/rejected identity fences");
    check(!f.start(knot(5),prior,2),"no blind restart redrawing persistent nuisance prior");
    cl::ConditionalTrajectory censored(settings());check(censored.start(knot(0),prior)&&censored.beginWindow(plan(1))&&censored.predict(knot(1)),"censor setup");auto r=record(1,1);r.evidence=cl::Evidence::GateOnlyCensored;
    check(!censored.update(r,timeAt(1))&&censored.diagnostics().reason=="censored_likelihood_required","no hidden gate likelihood");
    cl::ConditionalTrajectory exhausted(settings(6,.15));check(exhausted.start(knot(0),prior)&&exhausted.beginWindow(plan(1)),"fault branch setup");
    for(unsigned i=1;i<=3;++i)check(exhausted.predict(knot(i))&&exhausted.update(record(i,i),timeAt(i)),"declared packet fault branches");
    const auto before=exhausted.audit().components[0].mean;check(exhausted.predict(knot(4)),"exhaustion prediction");const auto predicted=exhausted.audit().components[0].mean;
    check(!exhausted.update(record(4,4),timeAt(4))&&exhausted.diagnostics().reason=="mixture_component_bound"&&exhausted.audit().components.size()==72&&
          exhausted.audit().components[0].mean==predicted&&!exhausted.posterior(timeAt(4)).computed,"exact mixture exhaustion transactional, no pruning or R switch");check(before!=predicted,"actual prediction preceded bound");
    auto bad=settings();bad.known_geometry_model_declared=false;check(!cl::ConditionalTrajectory(bad).start(knot(0),prior),"known geometry cannot be assumed");
    cl::ConditionalTrajectory numeric(settings());check(numeric.start(knot(0),prior)&&numeric.beginWindow(plan(1))&&numeric.predict(knot(1)),"numerical rejection setup");
    auto invalid=record(1,1);invalid.packet.mean_rate[0]=NAN;const auto numeric_before=numeric.audit().components[0].mean;
    check(!numeric.update(invalid,timeAt(1))&&numeric.audit().components[0].mean==numeric_before&&numeric.diagnostics().accepted==0,"NaN never enters replay");
    invalid.packet.mean_rate[0]=1e250;check(!numeric.update(invalid,timeAt(1))&&numeric.audit().components[0].mean==numeric_before&&!numeric.posterior(timeAt(1)).computed,"overflow rollback, not clipping");
    cl::ConditionalTrajectory source(settings());check(source.start(knot(0),prior),"source setup");auto k=knot(1);k.calibration_revision++;
    check(!source.predict(k)&&!source.posterior(timeAt(1)).computed,"calibration/source discontinuity cannot bridge epoch");
    cl::ConditionalTrajectory waiting(settings());check(waiting.start(knot(0),prior)&&waiting.beginWindow(plan(1)),"waiting setup");
    check(!waiting.update(record(1,1),timeAt(1))&&waiting.diagnostics().reason=="awaiting_gyro_history"&&waiting.predict(knot(1))&&waiting.update(record(1,1),timeAt(1)),"awaiting-history packet remains retryable");
}
ExposureSettings guardSettings(bool zero=false){ExposureSettings s;s.exact_known_geometry_products=true;s.flow_error_model_qualified=s.gyro_error_model_qualified=true;
    s.prior.calibration_revision=7;s.maximum_knots=4;s.history_us=200000;s.gyro_error_std=0;
    s.prior.initial_bias_std=s.prior.gyro_density=s.prior.bias_walk_density=0;s.prior.acceleration_density=.05;s.prior.initial_velocity_std=.04;
    if(!zero){const std::array<std::array<double,4>,4> l{{{.08,0,0,0},{.02,.06,0,0},{.003,0,.015,0},{0,-.002,0,.012}}};const std::array<size_t,4> order{2,3,0,1};
        for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)for(size_t k=0;k<4;++k)s.flow_error_covariance[order[i]][order[j]]+=l[i][k]*l[j][k];}
    return s;
}
void reacquisition(){mixed=false;maneuver=false;cadence_us=10000;cl::ConditionalTrajectory filter(settings(4,.15));const auto initial=nodes();
    check(filter.start(knot(0),initial)&&filter.beginWindow(plan(1,3)),"joint reacquisition setup");
    for(unsigned i=1;i<=3;++i)check(filter.predict(knot(i))&&filter.update(record(i,i),timeAt(i)),"old conditional fault history");
    const auto old=filter.audit();cl::IndependentTrajectoryPrior prior;prior.source=EpochPriorSource::IndependentSyntheticOracle;prior.evidence_id=51;
    prior.acquisition_us=timeAt(20);prior.velocity={-.08,.02};prior.covariance={{{.0009,.0001},{.0001,.0004}}};
    prior.independent_of_retained_nuisance=prior.no_unrepresented_capture_evidence=true;
    auto bad=prior;bad.source=EpochPriorSource::ReusedFlowHistory;
    check(!filter.reacquire(knot(20),bad,2,timeAt(20))&&filter.audit().components[0].mean==old.components[0].mean,"flow-derived motion cannot reset its own joint history");
    bad=prior;bad.independent_of_retained_nuisance=false;check(!filter.reacquire(knot(20),bad,2,timeAt(20)),"joint independence declaration required");
    bad=prior;bad.covariance[0][0]=-.1;check(!filter.reacquire(knot(20),bad,2,timeAt(20)),"negative new velocity covariance rejected transactionally");
    check(filter.reacquire(knot(20),prior,2,timeAt(20)),"independent synthetic motion, correctly retained nuisance mixture");
    const auto& next=filter.audit();check(next.knots.size()==1&&next.components.size()==72&&next.log_evidence==old.log_evidence,"no old evidence erased, no mixture components dropped");
    bool changed_from_original_prior=false;
    for(size_t i=0;i<next.components.size();++i){const auto& a=old.components[i];const auto& b=next.components[i];const size_t bias=a.mean.size()-2;
        check(a.log_weight==b.log_weight&&a.gain==b.gain&&a.node==b.node&&b.window_faults==0,"gain weights and identity persist, window labels do not");
        for(size_t axis=0;axis<2;++axis){check(b.mean[axis]==0&&b.mean[2+axis]==prior.velocity[axis]&&b.mean[4+axis]==a.mean[bias+axis],"new relative origin and independent velocity, old conditional bias");
            changed_from_original_prior|=b.mean[4+axis]!=initial[b.node].mean[2+axis];
            for(size_t j=0;j<2;++j){check(b.covariance[2+axis][2+j]==prior.covariance[axis][j]&&b.covariance[4+axis][4+j]==a.covariance[bias+axis][bias+j],"new and retained covariance blocks exact");
                check(b.covariance[axis][j]==0&&b.covariance[2+axis][4+j]==0,"origin exact, independent new velocity assertion explicit");}}
    }
    check(changed_from_original_prior&&!filter.posterior(timeAt(20)).computed,"not a fresh old prior, reacquisition alone does not refresh flow evidence");
    auto new_plan=plan(21,1);new_plan.epoch=2;new_plan.slots[0].start_us=timeAt(20);
    // 72 components would branch past the existing 128 cap on new raw data.
    // Reacquisition must not silently delete the old fault mixture to avoid it.
    check(filter.beginWindow(new_plan)&&filter.predict(knot(21)),"new epoch capture retains original component bound");
    auto r=record(21,21);r.packet.start_us=timeAt(20);
    check(!filter.update(r,timeAt(21))&&filter.diagnostics().reason=="mixture_component_bound"&&!filter.posterior(timeAt(21)).computed,"reacquisition cannot bypass exact-mixture bound");
    cl::ConditionalTrajectory inlier(settings(4));check(inlier.start(knot(0),initial)&&inlier.beginWindow(plan(1,1))&&inlier.predict(knot(1))&&inlier.update(record(1,1),timeAt(1)),"inlier reacquisition setup");
    check(inlier.reacquire(knot(20),prior,2,timeAt(20))&&inlier.beginWindow(new_plan)&&inlier.predict(knot(21))&&inlier.update(r,timeAt(21)),"new raw likelihood after independent reacquisition");
    const auto posterior=inlier.posterior(timeAt(21));check(posterior.computed&&posterior.epoch==2&&posterior.last_acquisition_us==timeAt(21)&&!posterior.confidence_qualified&&!posterior.control_qualified,"only new raw evidence refreshes test posterior, no authority");
    check(!inlier.reacquire(knot(30),prior,3,timeAt(30)),"old independent prior identity not reusable");
    cl::ConditionalTrajectory censored(settings());check(censored.start(knot(0),initial)&&censored.beginWindow(plan(1,1))&&censored.predict(knot(1)),"censored reacquisition setup");
    auto gate_only=record(1,1);gate_only.evidence=cl::Evidence::GateOnlyCensored;
    check(!censored.update(gate_only,timeAt(1))&&!censored.reacquire(knot(20),prior,2,timeAt(20))&&censored.diagnostics().reason=="censored_likelihood_required","new prior cannot erase unrepresented censor likelihood or its original cause");
}
void gaussianLimit(){mixed=false;auto s=guardSettings(true);s.gaussian_consistency_oracle=true;ExposureFilter reference(s);
    cl::Node prior;prior.weight=1;prior.covariance[0][0]=prior.covariance[1][1]=.0016;cl::ConditionalTrajectory candidate(settings(4));
    check(reference.start(knot(0))&&candidate.start(knot(0),{prior}),"zero-nuisance Gaussian limit setup");
    for(unsigned i=1;i<=12;++i){if(i%4==1)check(candidate.beginWindow(plan(i)),"Gaussian limit window");
        const auto r=record(i,i);check(reference.predict(knot(i))&&candidate.predict(knot(i))&&reference.update(r.packet)&&candidate.update(r,timeAt(i)),"Gaussian limit propagation and observation");
        if(i%4==0){const auto a=candidate.posterior(timeAt(i));const auto b=reference.state();check(a.computed,"Gaussian limit complete");
            for(size_t j=0;j<4;++j){near(a.mean[j],b.x[j],1e-9,"same stochastic motion mean as ExposureFilter");for(size_t k=0;k<4;++k)near(a.covariance[j][k],b.covariance[j][k],1e-10,"same shared-process covariance as ExposureFilter");}}}
}
struct Score {unsigned runs{},covered{},eligible{},eligible_covered{},wrong_covered{};double ks_all{},ks_eligible{};};
void familyAudit(){
    // Independent dense conditioning of original primitives, not recursive
    // auxiliary updates. Include correlated noise and singular origin support.
    unsigned density_checks=0,direction_checks=0;double worst_excess=-INFINITY;
    const auto node=nodes()[4];
    for(unsigned profile=0;profile<2;++profile){mixed=profile;maneuver=true;cadence_us=20000;
        PrimitiveBatch batch(5,node);std::vector<cl::TrajectoryRecord> history;
        auto s=settings(6,.15);s.faults.covariance={{{.0225,.004},{.004,.016}}};
        for(unsigned i=1;i<=4;++i){auto r=record(i,5);r.packet.camera_noise={{{.000009,.000002},{.000002,.000016}}};history.push_back(r);}
        // Also audit separately anchored subfamilies with the first two fault
        // labels fixed. The shared prefix's likelihood/NIS cancels in Delta.
        for(int prefix=-1;prefix<4;++prefix){const unsigned low_mask=prefix<0?0:unsigned(prefix),high_mask=prefix<0?15:unsigned(prefix)|12;
        const auto low=batch.condition(history,node,low_mask,s.faults),high=batch.condition(history,node,high_mask,s.faults);
        const double delta=low.nis-high.nis;check(delta>=0,"dense ordered observation Mahalanobis difference");
        auto future=record(5,5);future.packet.camera_noise=history[0].packet.camera_noise;
        cl::Pair offset{};const auto h=batch.h(future,node,offset);
        for(unsigned mask=0;mask<16;++mask){if(prefix>=0&&(mask&3)!=unsigned(prefix))continue;const auto actual=batch.condition(history,node,mask,s.faults);
            auto lower=actual.covariance,upper=high.covariance;
            for(size_t i=0;i<batch.n;++i)for(size_t j=0;j<batch.n;++j){lower[i][j]-=low.covariance[i][j];upper[i][j]-=actual.covariance[i][j];}
            check(detail::covariancePsd(lower,batch.n)&&detail::covariancePsd(upper,batch.n),"every dense branch lies between extreme covariances");
            // Coordinate, exposure and mixed state directions; PSD test does
            // not depend on inverting a singular state/origin covariance.
            Rows directions;for(size_t i=0;i<batch.n;++i){directions.emplace_back(batch.n);directions.back()[i]=1;}
            directions.push_back(h[0]);directions.push_back(h[1]);
            for(unsigned k=0;k<16;++k){directions.emplace_back(batch.n);for(size_t i=0;i<batch.n;++i)directions.back()[i]=std::sin((i+1)*(k+1)*.37);}
            for(const auto& d:directions){double centre=0,anchored=0,width=0,growth=0;
                for(size_t i=0;i<batch.n;++i){centre+=d[i]*(actual.mean[i]-.5*(low.mean[i]+high.mean[i]));anchored+=d[i]*(actual.mean[i]-low.mean[i]);
                    for(size_t j=0;j<batch.n;++j){width+=d[i]*(high.covariance[i][j]-low.covariance[i][j])*d[j];growth+=d[i]*lower[i][j]*d[j];}}
                check(centre*centre<=.25*delta*width+1e-9*(1+std::abs(delta*width)),"dense branch mean inside centred parameter ellipsoid");
                check(anchored*anchored<=delta*growth+1e-9*(1+std::abs(delta*growth)),"dense mean displacement coupled to covariance growth");++direction_checks;}
            for(double x:{-.6,-.2,0.,.2,.6})for(double y:{-.6,-.2,0.,.2,.6})for(const auto& noise:{future.packet.camera_noise,s.faults.covariance}){
                cl::Pair raw=offset;for(size_t a=0;a<2;++a)for(size_t i=0;i<batch.n;++i)raw[a]+=h[a][i]*low.mean[i];raw[0]+=x;raw[1]+=y;
                double bound=0;check(cl::gaussian_family::ellipsoidPeak(low,high,h,raw,offset,noise,delta,bound),"finite family likelihood envelope");
                // Direct predictive Gaussian density with independently formed
                // H P H' + R and its 2x2 inverse, no shared update kernel.
                auto covariance=noise;cl::Pair r=raw;
                for(size_t a=0;a<2;++a){r[a]-=offset[a];for(size_t i=0;i<batch.n;++i){r[a]-=h[a][i]*actual.mean[i];
                    for(size_t b=0;b<2;++b)for(size_t j=0;j<batch.n;++j)covariance[a][b]+=h[a][i]*actual.covariance[i][j]*h[b][j];}}
                const double determinant=covariance[0][0]*covariance[1][1]-covariance[0][1]*covariance[1][0];
                const double nis=(covariance[1][1]*r[0]*r[0]-(covariance[0][1]+covariance[1][0])*r[0]*r[1]+covariance[0][0]*r[1]*r[1])/determinant;
                const double log_density=-std::log(2*std::acos(-1.))-.5*(std::log(determinant)+nis);
                worst_excess=std::max(worst_excess,log_density-bound);check(log_density<=bound+1e-9,"family envelope dominates EVERY dense branch predictive density");++density_checks;
            }
        }
        }
    }
    mixed=false;maneuver=false;cadence_us=10000;
    std::cout<<"{\"case\":\"independent_gaussian_family_audit\",\"density_comparisons\":"<<density_checks<<",\"mean_direction_comparisons\":"<<direction_checks<<",\"maximum_log_density_excess\":"<<worst_excess<<",\"formal_floating_point_certificate\":false}\n";
}
std::vector<double> familyFingerprint(const cl::TrajectoryState& state){std::vector<double> out{state.log_evidence,state.log_error_odds};
    for(const auto* group:{&state.components,&state.covariance_floors,&state.covariance_ceilings})for(const auto& c:*group){out.push_back(c.log_weight);out.insert(out.end(),c.mean.begin(),c.mean.end());out.insert(out.end(),c.covariance.values.begin(),c.covariance.values.end());}
    for(const auto* group:{&state.log_error_odds_by_node,&state.cumulative_min_nis,&state.cumulative_max_nis})out.insert(out.end(),group->begin(),group->end());
    for(const auto& f:state.error_families){out.insert(out.end(),{f.log_odds,f.min_nis,f.max_nis});for(const auto* c:{&f.floor,&f.ceiling}){out.insert(out.end(),c->mean.begin(),c->mean.end());out.insert(out.end(),c->covariance.values.begin(),c->covariance.values.end());}}
    return out;
}
void familyOrderAndFences(){auto prior=std::vector<cl::Node>{nodes()[4]};prior[0].weight=1;auto s=settings(6,.15);s.maximum_components=8;s.maximum_posterior_error=.005;s.conditional_covariance_error_bound=s.conditional_mean_error_bound=true;
    for(size_t families:{0u,2u})for(unsigned profile=0;profile<2;++profile){s.maximum_error_families=families;mixed=profile;PrimitiveBatch batch(5,prior[0]);std::array<unsigned,4> order{1,2,3,4};std::vector<double> canonical;
        do{cl::ConditionalTrajectory f(s);check(f.start(knot(0),prior)&&f.beginWindow(plan(1)),"family permutation start");for(unsigned i=1;i<=5;++i)check(f.predict(knot(i)),"family permutation gyro");
            for(unsigned i:order){auto r=record(i,5);cl::Pair offset{};const auto h=batch.h(r,prior[0],offset);r.packet.mean_rate=offset;
                for(size_t a=0;a<2;++a)for(size_t j=0;j<batch.n;++j)r.packet.mean_rate[a]+=h[a][j]*batch.mean[j];
                check(f.update(r,timeAt(5)),"family partial-subset budget and order");}
            const auto fingerprint=familyFingerprint(f.audit());if(canonical.empty())canonical=fingerprint;else check(fingerprint==canonical,"all 24 orders bitwise identical retained AND auxiliary state");
            check(f.posterior(timeAt(5)).computed&&f.audit().pruned_components>0,"approximation actually exercised by order test");
        }while(std::next_permutation(order.begin(),order.end()));}
    mixed=false;
    auto unordered=s;unordered.faults.covariance={{{.000010,.000003},{.000003,.000010}}};cl::ConditionalTrajectory f(unordered);
    check(f.start(knot(0),prior)&&f.beginWindow(plan(1,1))&&f.predict(knot(1)),"unordered covariance setup");const auto before=familyFingerprint(f.audit());
    check(!f.update(record(1,1),timeAt(1))&&f.diagnostics().reason=="unordered_fault_camera_noise"&&familyFingerprint(f.audit())==before&&!f.posterior(timeAt(1)).computed,"positive-diagonal indefinite noise difference rejected transactionally");
    for(double probability:{0.,1.}){auto endpoint=unordered;endpoint.faults.probability=probability;cl::ConditionalTrajectory single(endpoint);
        check(single.start(knot(0),prior)&&single.beginWindow(plan(1,1))&&single.predict(knot(1))&&single.update(record(1,1),timeAt(1)),"single active noise endpoint needs no inactive-noise order");
        check(single.posterior(timeAt(1)).approximation_error_upper==0&&single.audit().components.size()==1,"endpoint remains exact, no invented error");}
    auto excessive=s;excessive.maximum_error_families=129;check(!cl::ConditionalTrajectory(excessive).start(knot(0),prior),"anchored auxiliary hard allocation bound");
    auto asymmetric=record(1,1);asymmetric.packet.camera_noise[0][1]=1e-16;cl::ConditionalTrajectory symmetry(s);
    check(symmetry.start(knot(0),prior)&&symmetry.beginWindow(plan(1,1))&&symmetry.predict(knot(1))&&!symmetry.update(asymmetric,timeAt(1))&&symmetry.diagnostics().reason=="asymmetric_family_noise","family proof refuses even small input-noise asymmetry");
    std::cout<<"{\"case\":\"gaussian_family_replay_order\",\"delivery_permutations\":96,\"component_cap\":8,\"error_budget\":0.005,\"unordered_noise_rejected\":true,\"probability_endpoints_exact\":true}\n";
}
void faultBudget(bool extended){mixed=false;maneuver=false;cadence_us=10000;auto bounded_settings=settings(4,.15);bounded_settings.maximum_components=16;bounded_settings.maximum_posterior_error=.05;
    auto one=std::vector<cl::Node>{nodes()[4]};one[0].weight=1;
    for(unsigned rule:{0u,2u,3u,4u}){bounded_settings.conditional_covariance_error_bound=rule>=2;bounded_settings.conditional_mean_error_bound=rule>=3;bounded_settings.maximum_error_families=rule==4?4:0;
    auto exact_settings=settings(4,.15);exact_settings.maximum_components=1024;exact_settings.maximum_posterior_error=.05;
    cl::ConditionalTrajectory exact(exact_settings),bounded(bounded_settings);
    check(exact.start(knot(0),one)&&bounded.start(knot(0),one),"retained-subdensity setup");bool pruned=false;
    for(unsigned i=1;i<=8;++i){auto capture=plan(i,1);check(exact.beginWindow(capture)&&bounded.beginWindow(capture)&&exact.predict(knot(i))&&bounded.predict(knot(i)),"bounded/exact chronological capture");
        const auto r=record(i,i);check(exact.update(r,timeAt(i)),"small full exact mixture");const auto snapshot=bounded.audit().components[0].mean;
        if(!bounded.update(r,timeAt(i))){check(bounded.diagnostics().reason=="posterior_error_budget"&&bounded.audit().components[0].mean==snapshot&&!bounded.posterior(timeAt(i)).computed,"future evidence amplification withholds, transactionally");break;}
        const auto a=exact.posterior(timeAt(i)),b=bounded.posterior(timeAt(i));check(a.computed&&b.computed,"exact and bounded posterior available");
        if(rule>=2){const auto& floor=bounded.audit().covariance_floors[0];for(const auto& component:exact.audit().components){auto difference=component.covariance;
                for(size_t j=0;j<difference.n;++j)for(size_t k=0;k<difference.n;++k)difference[j][k]-=floor.covariance[j][k];
                check(detail::covariancePsd(difference,difference.n),"all-camera conditional covariance lower than EVERY exact fault branch");}}
        if(rule>=3){std::vector<cl::TrajectoryRecord> history;for(unsigned j=1;j<=i;++j)history.push_back(record(j,j));PrimitiveBatch original(i,one[0]);
            const auto low=original.condition(history,one[0],0,bounded_settings.faults),high=original.condition(history,one[0],(1U<<i)-1,bounded_settings.faults);
            near(bounded.audit().cumulative_min_nis[0],low.nis,1e-7,"all-camera cumulative NIS vs independent original-primitives batch");
            near(bounded.audit().cumulative_max_nis[0],high.nis,1e-7,"all-fault cumulative NIS vs independent original-primitives batch");}
        check(bounded.audit().components.size()<=16&&b.approximation_error_upper<=.05&&!b.confidence_qualified&&!b.control_qualified,"error/component caps and authority");
        for(size_t coordinate=0;coordinate<4;++coordinate)for(unsigned j=1;j<20;++j){const double x=a.quantile(coordinate,j/20.);const auto band=b.cdfBounds(coordinate,x);check(a.cdf(coordinate,x)>=band[0]-1e-12&&a.cdf(coordinate,x)<=band[1]+1e-12,"retained mixture CDF enclosure versus exact all-branch posterior");}
        if(b.approximation_error_upper>0){pruned=true;check(b.log_evidence_is_retained_lower&&b.log_evidence<=a.log_evidence+1e-12,"retained evidence explicitly lower, not relabelled full evidence");
            check(1-std::exp(b.log_evidence-a.log_evidence)<=b.approximation_error_upper+1e-12,"true lost posterior mass below carried bound");
            const auto interval=b.boundedInterval(0);
            if(b.approximation_error_upper<.00625)check(std::isfinite(interval[0])&&a.cdf(0,interval[0])<=.00625+1e-10&&a.cdf(0,interval[1])>=.99375-1e-10,"credible tails include approximation error");
            else check(std::isnan(interval[0]),"tails below carried approximation error withheld");
            auto next_epoch=bounded;cl::IndependentTrajectoryPrior prior;prior.source=EpochPriorSource::IndependentSyntheticOracle;prior.evidence_id=77;prior.acquisition_us=timeAt(20);
            prior.independent_of_retained_nuisance=prior.no_unrepresented_capture_evidence=true;prior.covariance={{{.001,0},{0,.001}}};
            check(next_epoch.reacquire(knot(20),prior,2,timeAt(20))&&next_epoch.audit().log_error_odds==bounded.audit().log_error_odds,"independent reacquisition cannot erase discarded-history error");
            check(next_epoch.audit().cumulative_min_nis==bounded.audit().cumulative_min_nis&&next_epoch.audit().cumulative_max_nis==bounded.audit().cumulative_max_nis,"independent epoch keeps full-history Mahalanobis bounds");
            check(next_epoch.audit().error_families.size()==bounded.audit().error_families.size(),"epoch retains all anchored omitted families");
            for(size_t k=0;k<bounded.audit().error_families.size();++k){const auto& old=bounded.audit().error_families[k];const auto& fresh=next_epoch.audit().error_families[k];
                check(old.log_odds==fresh.log_odds&&old.min_nis==fresh.min_nis&&old.max_nis==fresh.max_nis,"anchored odds/NIS never reset on independent epoch");
                for(size_t a=0;a<2;++a){check(fresh.floor.mean[4+a]==old.floor.mean[old.floor.mean.size()-2+a]&&fresh.ceiling.mean[4+a]==old.ceiling.mean[old.ceiling.mean.size()-2+a],"anchored conditional nuisance survives epoch");}}
            check(!next_epoch.posterior(timeAt(20)).computed,"independent epoch does not renew flow freshness");}
    }
    check(pruned,"actual controlled truncation exercised");
    }
    if(!extended)return;
    const auto prior=nodes();PrimitiveBatch generated(12,prior[4]);std::mt19937_64 random(461);std::normal_distribution<double> normal;
    auto truth=generated.mean;std::vector<double> primitive(generated.basis);for(double& v:primitive)v=normal(random);
    for(size_t i=0;i<truth.size();++i)for(size_t j=0;j<primitive.size();++j)truth[i]+=generated.coefficients[i][j]*primitive[j];
    std::vector<cl::TrajectoryRecord> records;
    for(unsigned i=1;i<=12;++i){auto r=record(i,i);cl::Pair offset{};const auto h=generated.h(r,prior[4],offset);const bool fault=std::generate_canonical<double,53>(random)<.15;
        for(size_t a=0;a<2;++a){r.packet.mean_rate[a]=offset[a]+(fault?.15:.003)*normal(random);for(size_t j=0;j<truth.size();++j)r.packet.mean_rate[a]+=h[a][j]*truth[j];}records.push_back(r);}
    for(unsigned rule:{0u,2u,3u,4u})for(size_t cap:{128,512,1024}){auto s=settings(4,.15);s.maximum_components=cap;s.maximum_posterior_error=.005;s.conditional_covariance_error_bound=rule>=2;s.conditional_mean_error_bound=rule>=3;s.maximum_error_families=rule==4?64:0;cl::ConditionalTrajectory candidate(s);check(candidate.start(knot(0),prior),"controlled history opt-in");unsigned accepted=0;
        for(unsigned i=1;i<=12;++i){if(i%4==1)check(candidate.beginWindow(plan(i)),"controlled history capture");if(!candidate.predict(knot(i))||!candidate.update(records[i-1],timeAt(i)))break;++accepted;}
        const auto& d=candidate.diagnostics();std::cout<<"{\"case\":\"controlled_fault_history\",\"rule\":"<<rule<<",\"cap\":"<<cap<<",\"steps\":"<<accepted<<",\"reason\":\""<<d.reason<<"\",\"components\":"<<d.components<<",\"auxiliary_models\":"<<d.auxiliary_models<<",\"pruned\":"<<d.pruned_components<<",\"last_committed_error_upper\":"<<d.approximation_error_upper<<",\"staged_old_error\":"<<d.staged_old_error<<",\"staged_new_drop_error\":"<<d.staged_new_drop_error<<",\"staged_total_error\":"<<d.staged_total_error<<",\"qualification\":false}\n";
        check(accepted==12||d.reason=="posterior_error_budget","no hidden branch exhaustion, numerical failure or model change");
        if(rule>=3&&cap==1024)check(accepted==12,"state-aware bound clears unchanged twelve-observation regression at existing cap/error budget");
    }
}
double ks(std::vector<double> sample){if(sample.empty())return NAN;std::sort(sample.begin(),sample.end());double worst=0;
    for(size_t i=0;i<sample.size();++i)worst=std::max({worst,std::abs(sample[i]-double(i)/sample.size()),std::abs(sample[i]-double(i+1)/sample.size())});
    return worst;}
void familyScreen(bool anchored){mixed=false;maneuver=true;cadence_us=20000;const auto prior=nodes();std::vector<double> weights;for(const auto& n:prior)weights.push_back(n.weight);
    // Fixed seeds/counts declared before execution. Unavailable runs remain in
    // every all-run calibration denominator with unknown PIT interval [0,1].
    for(const auto& [steps,runs]:{std::pair{12u,64u},std::pair{24u,8u},std::pair{48u,4u}}){
        unsigned available=0,withheld=0,covered=0,min_steps=steps,max_steps=0;double peak_error=0,peak_rejected_error=0;uint64_t pruned=0;
        std::array<std::vector<cl::Pair>,4> pit;const auto started=std::chrono::steady_clock::now();
        struct Refusal {unsigned seed,steps;double total,global,anchored,new_drop;};std::vector<Refusal> refusals;
        for(unsigned seed=0;seed<runs;++seed){std::mt19937_64 random(751000+steps*1000+seed);std::normal_distribution<double> normal;std::discrete_distribution<size_t> choose(weights.begin(),weights.end());
            const auto& truth_node=prior[choose(random)];PrimitiveBatch generated(steps,truth_node);auto truth=generated.mean;std::vector<double> primitive(generated.basis);for(double& v:primitive)v=normal(random);
            for(size_t i=0;i<truth.size();++i)for(size_t j=0;j<primitive.size();++j)truth[i]+=generated.coefficients[i][j]*primitive[j];
            std::vector<cl::TrajectoryRecord> records;
            for(unsigned i=1;i<=steps;++i){auto r=record(i,i);cl::Pair offset{};const auto h=generated.h(r,truth_node,offset);const bool fault=std::generate_canonical<double,53>(random)<.15;
                for(size_t a=0;a<2;++a){r.packet.mean_rate[a]=offset[a]+(fault?.15:.003)*normal(random);for(size_t j=0;j<truth.size();++j)r.packet.mean_rate[a]+=h[a][j]*truth[j];}records.push_back(r);}
            auto s=settings(4,.15);s.maximum_components=1024;s.maximum_posterior_error=.005;s.conditional_covariance_error_bound=s.conditional_mean_error_bound=true;
            s.maximum_error_families=anchored?64:0;
            cl::ConditionalTrajectory candidate(s);check(candidate.start(knot(0),prior),"state-aware matched ensemble initialization");unsigned accepted=0;
            for(unsigned i=1;i<=steps;++i){if(i%4==1)check(candidate.beginWindow(plan(i)),"state-aware fixed capture windows");
                if(!candidate.predict(knot(i))||!candidate.update(records[i-1],timeAt(i)))break;
                check(candidate.audit().error_families.size()<=s.maximum_error_families&&candidate.diagnostics().auxiliary_models<=18+2*s.maximum_error_families,"bounded auxiliary storage distinct from retained components");
                ++accepted;peak_error=std::max(peak_error,candidate.diagnostics().approximation_error_upper);}
            min_steps=std::min(min_steps,accepted);max_steps=std::max(max_steps,accepted);pruned+=candidate.diagnostics().pruned_components;
            const auto posterior=candidate.posterior(timeAt(steps));check(!posterior.confidence_qualified&&!posterior.control_qualified,"state-aware experiment has no runtime/physical authority");
            if(accepted==steps){check(posterior.computed,"completed state-aware run publishes bounded diagnostic");++available;bool simultaneous=true;
                for(size_t j=0;j<4;++j){const auto band=posterior.cdfBounds(j,truth[4*steps+j]);pit[j].push_back(band);const auto interval=posterior.boundedInterval(j);
                    check(std::isfinite(interval[0])&&std::isfinite(interval[1]),"unchanged error allowance resolves requested simultaneous tails");simultaneous&=truth[4*steps+j]>=interval[0]&&truth[4*steps+j]<=interval[1];}covered+=simultaneous;
            }else{++withheld;check(candidate.diagnostics().reason=="posterior_error_budget"&&!posterior.computed,"all-run budget refusal visible, not invalid numerical state");
                const auto& d=candidate.diagnostics();refusals.push_back({seed,accepted,d.staged_total_error,d.staged_global_error,d.staged_anchored_error,d.staged_new_drop_error});
                peak_rejected_error=std::max(peak_rejected_error,candidate.diagnostics().staged_total_error);for(auto& axis:pit)axis.push_back({0,1});}
        }
        double discrepancy=0;
        for(const auto& axis:pit)for(unsigned k=0;k<=1000;++k){const double x=k/1000.;unsigned definitely=0,possibly=0;for(const auto& interval:axis){definitely+=interval[1]<=x;possibly+=interval[0]<=x;}
            discrepancy=std::max({discrepancy,double(definitely)/runs-x,x-double(possibly)/runs});}
        // 4 coordinates * 3 prespecified history screens, family delta 1e-6.
        const double dkw=std::sqrt(std::log(24/1e-6)/(2*runs));check(discrepancy<=dkw,"all-run PIT brackets compatible with declared model (not selected-only calibration)");
        const double seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
        std::cout<<"{\"case\":\"state_aware_fault_history_screen\",\"maximum_error_families\":"<<(anchored?64:0)<<",\"seed_base\":"<<751000+steps*1000<<",\"steps\":"<<steps<<",\"runs\":"<<runs<<",\"available\":"<<available<<",\"withheld\":"<<withheld<<",\"simultaneously_covered_available\":"<<covered
                 <<",\"minimum_completed_steps\":"<<min_steps<<",\"maximum_completed_steps\":"<<max_steps<<",\"maximum_committed_error_upper\":"<<peak_error<<",\"maximum_rejected_error_upper\":"<<peak_rejected_error<<",\"pruned_components\":"<<pruned<<",\"all_run_pit_bracket_discrepancy\":"<<discrepancy<<",\"family_dkw_allowance\":"<<dkw<<",\"wall_seconds\":"<<seconds<<",\"availability_gate_passed\":"<<(available==runs?"true":"false")<<",\"qualified\":false,\"withheld_cases\":[";
        for(size_t i=0;i<refusals.size();++i){const auto& r=refusals[i];if(i)std::cout<<',';std::cout<<"{\"seed_offset\":"<<r.seed<<",\"accepted_steps\":"<<r.steps<<",\"staged_total_error\":"<<r.total<<",\"staged_global_error\":"<<r.global<<",\"staged_anchored_error\":"<<r.anchored<<",\"staged_new_drop_error\":"<<r.new_drop<<'}';}
        std::cout<<"]}"<<std::endl;
    }
    mixed=false;maneuver=false;cadence_us=10000;
}
hs::Model historyModel(const PrimitiveBatch& original,const cl::Node& node,size_t index,const std::vector<cl::TrajectoryRecord>& input){
    auto records=input;std::sort(records.begin(),records.end(),[](const auto& a,const auto& b){return a.packet.end_us<b.packet.end_us;});
    hs::Model out;out.node=index;out.weight=node.weight;out.fault=cl::FaultModel{}.covariance;const size_t m=2*records.size();Rows observation(m,std::vector<double>(original.basis));
    if(records.empty()||records.size()>original.last)return out;
    // This adapter supports only the declared synthetic COMPLETE raw fixture.
    // It cannot turn censoring, missing packets or real receipt times into
    // independent camera observations by silently assembling a matrix.
    for(size_t k=0;k<records.size();++k){const auto& r=records[k];const auto& p=r.packet;const unsigned i=k+1;
        if(r.evidence!=cl::Evidence::RawRetained||!p.interval_qualified||!p.independent_camera_noise||p.stream!=2||p.calibration_revision!=7||p.sequence!=i||
           p.start_us!=timeAt(i>1?i-2:0)||p.end_us!=timeAt(i))return out;}
    out.synthetic_joint_model_declared=true;
    for(size_t k=0;k<records.size();++k){cl::Pair offset{};const auto rows=original.h(records[k],node,offset);out.camera.push_back(records[k].packet.camera_noise);
        for(size_t a=0;a<2;++a){double r=records[k].packet.mean_rate[a]-offset[a];for(size_t i=0;i<original.n;++i){r-=rows[a][i]*original.mean[i];for(size_t u=0;u<original.basis;++u)observation[2*k+a][u]+=rows[a][i]*original.coefficients[i][u];}out.residual.push_back(r);}}
    out.latent=Rows(m,std::vector<double>(m));out.cross=Rows(6,std::vector<double>(m));
    for(size_t i=0;i<m;++i)for(size_t j=0;j<m;++j)for(size_t u=0;u<original.basis;++u)out.latent[i][j]+=observation[i][u]*observation[j][u];
    const std::array<size_t,6> output{4*original.last,4*original.last+1,4*original.last+2,4*original.last+3,original.n-2,original.n-1};
    for(size_t i=0;i<6;++i){out.mean[i]=original.mean[output[i]];for(size_t j=0;j<6;++j)out.covariance[i][j]=original.covariance(output[i],output[j]);
        for(size_t j=0;j<m;++j)for(size_t u=0;u<original.basis;++u)out.cross[i][j]+=original.coefficients[output[i]][u]*observation[j][u];}
    return out;
}
std::vector<cl::TrajectoryRecord> historyRecords(unsigned steps,uint64_t seed,bool fixed=false,hs::Six* actual=nullptr){const auto prior=nodes();std::vector<double> weights;for(const auto& n:prior)weights.push_back(n.weight);
    std::mt19937_64 random(seed);std::normal_distribution<double> normal;std::discrete_distribution<size_t> choose(weights.begin(),weights.end());const auto& node=prior[fixed?4:choose(random)];
    PrimitiveBatch generated(steps,node);auto truth=generated.mean;std::vector<double> primitive(generated.basis);for(double& v:primitive)v=normal(random);
    for(size_t i=0;i<truth.size();++i)for(size_t u=0;u<primitive.size();++u)truth[i]+=generated.coefficients[i][u]*primitive[u];
    if(actual)for(size_t j=0;j<6;++j)(*actual)[j]=truth[j<4?4*steps+j:generated.n-6+j];
    std::vector<cl::TrajectoryRecord> records;for(unsigned i=1;i<=steps;++i){auto r=record(i,i);cl::Pair offset{};const auto h=generated.h(r,node,offset);const bool fault=std::generate_canonical<double,53>(random)<.15;
        for(size_t a=0;a<2;++a){r.packet.mean_rate[a]=offset[a]+(fault?.15:.003)*normal(random);for(size_t j=0;j<truth.size();++j)r.packet.mean_rate[a]+=h[a][j]*truth[j];}records.push_back(r);}return records;
}
std::vector<hs::Model> historyModels(unsigned steps,const std::vector<cl::TrajectoryRecord>& records){const auto prior=nodes();std::vector<hs::Model> out;
    for(size_t i=0;i<prior.size();++i)out.push_back(historyModel(PrimitiveBatch(steps,prior[i]),prior[i],i,records));
    return out;
}
hs::Model historyPrefix(hs::Model p,unsigned count){const size_t m=2*count;p.residual.resize(m);p.camera.resize(count);p.latent.resize(m);for(auto& row:p.latent)row.resize(m);for(auto& row:p.cross)row.resize(m);return p;}
double exhaustiveEvidence(const std::vector<hs::Model>& models){double result=-INFINITY;for(const auto& p:models)for(uint64_t mask=0;mask<(uint64_t(1)<<p.camera.size());++mask){const auto f=hs::evaluate(p,mask);check(f.valid,"exhaustive batch evidence finite");result=hs::add(result,hs::logPrior(p,mask)+f.log_density);}return result;}
void historyAudit(){mixed=true;maneuver=true;cadence_us=20000;auto prior=nodes()[4];prior.weight=1;PrimitiveBatch original(6,prior);auto records=historyRecords(6,17);
    const auto model=historyModel(original,prior,0,records);check(hs::valid(model),"joint observation program valid");std::vector<double> evidence(64);
    for(unsigned mask=0;mask<64;++mask){const auto fast=hs::evaluate(model,mask);const auto full=original.condition(records,prior,mask,cl::FaultModel{});near(fast.log_density,full.log_evidence,1e-8,"joint observation evidence vs original full-state batch");
        const auto g=hs::condition(model,mask);const auto index=[&](size_t i){return i<4?24+i:original.n-6+i;};
        for(size_t i=0;i<6;++i){near(g.mean[i],full.mean[index(i)],1e-8,"six-coordinate motion/bias batch posterior");
            for(size_t j=0;j<6;++j)near(g.covariance[i][j],full.covariance[index(i)][index(j)],1e-9,"all motion/bias cross covariances versus independent full batch");}evidence[mask]=hs::logPrior(model,mask)+fast.log_density;}
    unsigned subtree_checks=0;
    for(unsigned code=0;code<729;++code){unsigned value=code;uint64_t fixed=0,faults=0;double prior_mass=0;
        for(unsigned i=0;i<6;++i){const unsigned digit=value%3;value/=3;if(digit){fixed|=uint64_t(1)<<i;if(digit==2)faults|=uint64_t(1)<<i;prior_mass+=digit==2?std::log(.15):std::log(.85);}}
        const auto low=hs::evaluate(model,faults),high=hs::evaluate(model,faults|(63&~fixed));const double upper=prior_mass+low.log_density+.5*(low.nis-high.nis);
        double actual=-INFINITY;for(unsigned mask=0;mask<64;++mask)if((mask&fixed)==faults)actual=hs::add(actual,evidence[mask]);check(actual<=upper+1e-8,"whole-history subtree bound dominates exhaustive sum, not only best leaf");++subtree_checks;}
    hs::Settings settings;settings.error_allowance=.005;const auto result=hs::search({model},settings);check(result.computed&&!result.confidence_qualified&&!result.control_qualified,"bounded small-history search completes without authority");
    double exact=-INFINITY;for(double x:evidence)exact=hs::add(exact,x);const double lost=-std::expm1(result.log_retained-exact);check(lost<=result.error_upper+1e-9,"search unresolved bound encloses exact omitted probability");
    const auto kept=hs::mixture({model},result);std::vector<hs::Gaussian> all;for(unsigned mask=0;mask<64;++mask){auto g=hs::condition(model,mask);g.weight=std::exp(evidence[mask]-exact);all.push_back(g);}
    for(bool incumbent:{false,true}){auto complete_settings=settings;complete_settings.incumbent_partition=incumbent;complete_settings.exhaustive_audit=true;const auto complete=hs::search({model},complete_settings);
        check(complete.computed&&complete.leaves.size()==64&&complete.error_upper==0,"both frontier partitions exhaust to all exact leaves, no double count");near(complete.log_retained,exact,1e-10,"partition evidence conservation");
        std::vector<uint64_t> masks;for(const auto& leaf:complete.leaves)masks.push_back(leaf.mask);std::sort(masks.begin(),masks.end());for(size_t i=0;i<64;++i)check(masks[i]==i,"every original fault history occurs exactly once");}
    for(size_t coordinate=0;coordinate<6;++coordinate)for(int i=-10;i<=10;++i){const double x=model.mean[coordinate]+i*.02;check(std::abs(hs::cdf(kept,coordinate,x)-hs::cdf(all,coordinate,x))<=result.error_upper+1e-9,"batch search CDF error vs all exact leaves");}
    const auto reduced=hs::reduce(all,8,0);check(reduced.valid&&reduced.mixture.size()==8,"bounded Runnalls-cost reduction");
    near(reduced.kl_upper,reduced.pair_cost_sum,1e-8,"direct original-to-final-cluster Gaussian KL versus moment telescoping (not KL triangle inequality)");
    for(size_t coordinate=0;coordinate<6;++coordinate)for(int i=-10;i<=10;++i){const double x=model.mean[coordinate]+i*.02;check(std::abs(hs::cdf(reduced.mixture,coordinate,x)-hs::cdf(all,coordinate,x))<=reduced.event_error_upper+1e-9,"Pinsker reduction CDF bound versus full posterior");}
    for(size_t i=0;i<6;++i){double a=0,b=0;for(const auto& g:all)a+=g.weight*g.mean[i];for(const auto& g:reduced.mixture)b+=g.weight*g.mean[i];near(a,b,1e-10,"merge preserves first moment");
        for(size_t j=0;j<6;++j){a=b=0;for(const auto& g:all)a+=g.weight*(g.covariance[i][j]+g.mean[i]*g.mean[j]);for(const auto& g:reduced.mixture)b+=g.weight*(g.covariance[i][j]+g.mean[i]*g.mean[j]);near(a,b,1e-10,"merge preserves full second moments, including bias");}}
    auto reversed=records;std::reverse(reversed.begin(),reversed.end());const auto reordered=historyModel(original,prior,0,reversed);const auto replay=hs::search({reordered},settings);
    check(reordered.latent==model.latent&&reordered.residual==model.residual&&replay.computed&&replay.log_retained==result.log_retained&&replay.error_upper==result.error_upper,"canonical record reconstruction makes search order independent");
    settings.maximum_evaluations=1;const auto stopped=hs::search({model},settings);check(!stopped.computed&&stopped.reason=="evaluation_budget"&&stopped.evaluations<=1,"fixed search work budget refuses, no posterior");
    check(hs::mixture({model},stopped).empty()&&std::isnan(hs::cdf(hs::mixture({model},stopped),0,0)),"withheld search cannot publish a selected-leaf CDF");
    auto frontier_settings=hs::Settings{};frontier_settings.maximum_frontier=1;const auto frontier_stop=hs::search({model},frontier_settings);check(!frontier_stop.computed&&frontier_stop.reason=="frontier_budget"&&frontier_stop.peak_frontier==1,"frontier limit and peak truthful on refusal");
    auto leaf_settings=hs::Settings{};leaf_settings.exhaustive_audit=true;leaf_settings.maximum_leaves=1;const auto leaf_stop=hs::search({model},leaf_settings);check(!leaf_stop.computed&&leaf_stop.reason=="leaf_budget"&&leaf_stop.leaves.size()==1,"leaf limit cannot publish an incomplete audit");
    const auto pair_stop=hs::reduce(all,8,0,true,1);check(!pair_stop.valid&&pair_stop.reason=="pair_evaluation_budget"&&pair_stop.pair_evaluations==1,"merge pair budget is a real fixed work limit");
    auto singular=all[0];singular.weight=1;for(size_t i=0;i<6;++i)singular.covariance[0][i]=singular.covariance[i][0]=0;check(!hs::reduce({singular},1,0).valid,"singular reduction covariance refused without jitter");
    auto invalid=model;invalid.latent[5].clear();check(!hs::search({invalid}).computed,"malformed dimensions fail before indexed access");invalid=model;invalid.camera[0][0][0]=NAN;check(!hs::search({invalid}).computed,"NaN noise rejected");
    invalid=model;invalid.cross[0][0]=1e3;check(hs::search({invalid}).reason=="invalid_model","inconsistent prior/output cross-covariance rejected");
    invalid=model;invalid.synthetic_joint_model_declared=false;check(!hs::search({invalid}).computed,"model declaration not inferred from finite packets");
    invalid=model;invalid.camera.resize(49);check(!hs::search({invalid}).computed,"fixed reconstructable history bound, no implicit sliding reset");
    invalid=model;invalid.residual[0]=1e308;check(hs::search({invalid}).reason=="invalid_factorization","overflow is numerical rejection, not a pretend work-budget failure");
    invalid=model;invalid.camera[0][0][1]=1e-16;check(!hs::search({invalid}).computed,"asymmetric noise refused, not silently symmetrized");
    invalid=model;invalid.fault={{{.000010,.000003},{.000003,.000010}}};check(!hs::search({invalid}).computed,"indefinite fault-minus-camera covariance rejected");
    auto duplicate=model;duplicate.weight=.5;check(hs::search({duplicate,duplicate}).reason=="duplicate_node_identity","duplicate gain identity rejected");
    auto bad_records=records;bad_records[0].evidence=cl::Evidence::GateOnlyCensored;check(!hs::valid(historyModel(original,prior,0,bad_records)),"censored fixture cannot become raw likelihood");
    bad_records=records;bad_records[0].evidence=cl::Evidence::ExogenousMissing;bad_records[0].exogenous_missing_qualified=true;check(!hs::valid(historyModel(original,prior,0,bad_records)),"missing factors require an explicit batch model, not raw reinterpretation");
    bad_records=records;bad_records[1]=bad_records[0];check(!hs::valid(historyModel(original,prior,0,bad_records)),"duplicate record identity rejected before conditioning");
    bad_records=records;bad_records[0].packet.independent_camera_noise=false;check(!hs::valid(historyModel(original,prior,0,bad_records)),"correlated image noise cannot be declared independent");
    bad_records=records;bad_records[0].packet.calibration_revision++;check(!hs::valid(historyModel(original,prior,0,bad_records)),"calibration/source mismatch rejected");
    bad_records=records;bad_records.push_back(record(7,7));check(!hs::valid(historyModel(original,prior,0,bad_records)),"observation beyond retained gyro geometry cannot enter a batch model");
    auto other=all[0];other.node=1;other.weight=.5;auto first=all[0];first.weight=.5;check(hs::reduce({first,other},1,0).reason=="gain_node_floor","persistent gain nodes cannot be merged");
    mixed=false;maneuver=false;cadence_us=10000;
    std::cout<<"{\"case\":\"history_search_algebra\",\"subtree_comparisons\":"<<subtree_checks<<",\"exact_fault_patterns\":64,\"actual_omitted_probability\":"<<lost<<",\"error_upper\":"<<result.error_upper<<",\"reduction_kl_upper\":"<<reduced.kl_upper<<",\"reduction_event_error_upper\":"<<reduced.event_error_upper<<",\"qualified\":false}\n";
}
void historyCensus(){mixed=false;maneuver=true;cadence_us=20000;
    for(unsigned offset:{27u,41u,46u}){const auto records=historyRecords(12,763000+offset);const auto full=historyModels(12,records);std::vector<hs::Leaf> beam;
        for(size_t k=0;k<full.size();++k)beam.push_back({k,0,std::log(full[k].weight)});
        auto settings_bounded=settings(4,.15);settings_bounded.maximum_components=1024;settings_bounded.maximum_posterior_error=.005;settings_bounded.conditional_covariance_error_bound=settings_bounded.conditional_mean_error_bound=true;settings_bounded.maximum_error_families=64;
        cl::ConditionalTrajectory candidate(settings_bounded);check(candidate.start(knot(0),nodes()),"census old candidate start");bool rejected=false;
        for(unsigned i=1;i<=12;++i){std::vector<hs::Model> prefix;for(const auto& p:full)prefix.push_back(historyPrefix(p,i));std::vector<hs::Leaf> next;
            for(const auto& parent:beam)for(unsigned fault=0;fault<2;++fault){const uint64_t mask=parent.mask|(uint64_t(fault)<<(i-1));const auto& p=prefix[parent.model];const auto f=hs::evaluate(p,mask);check(f.valid,"beam re-evaluation finite");next.push_back({parent.model,mask,hs::logPrior(p,mask)+f.log_density});}
            std::stable_sort(next.begin(),next.end(),[](const auto& a,const auto& b){return a.log_evidence>b.log_evidence;});if(next.size()>1024)next.resize(1024);beam=std::move(next);double kept=-INFINITY;for(const auto& leaf:beam)kept=hs::add(kept,leaf.log_evidence);
            if(i%4==1)check(candidate.beginWindow(plan(i)),"census capture");
            check(candidate.predict(knot(i)),"census prediction");
            if(candidate.update(records[i-1],timeAt(i))){near(candidate.audit().log_evidence,kept,1e-7,"independent batch beam matches recursive retained evidence");continue;}
            check(candidate.diagnostics().reason=="posterior_error_budget","census named refusal reproduced");const double exact=exhaustiveEvidence(prefix),lost=std::max(0.,-std::expm1(kept-exact));
            check(lost<=candidate.diagnostics().staged_total_error+1e-8,"actual discarded probability inside stated bound");
            std::cout<<"{\"case\":\"discarded_probability_census\",\"seed\":"<<763000+offset<<",\"refused_observation\":"<<i<<",\"exact_leaf_count\":"<<full.size()*(uint64_t(1)<<i)<<",\"actual_omitted_probability\":"<<lost<<",\"staged_error_upper\":"<<candidate.diagnostics().staged_total_error<<",\"actual_probability_below_005\":"<<(lost<=.005?"true":"false")<<",\"qualified\":false}"<<std::endl;rejected=true;break;}
        check(rejected,"prespecified failure seed remains a failure, no selected-only census");}
    maneuver=false;cadence_us=10000;
}
void historyFeasibility(bool full_screen=false){mixed=false;maneuver=true;cadence_us=20000;std::vector<std::pair<unsigned,unsigned>> cases;
    if(full_screen){for(const auto& [steps,runs]:{std::pair{12u,64u},std::pair{24u,8u},std::pair{48u,4u}})for(unsigned seed=0;seed<runs;++seed)cases.push_back({steps,751000+1000*steps+seed});}
    else cases={{12,763027},{12,763041},{12,763046},{24,775000},{24,775005},{48,799000},{48,799001}};
    struct Totals {unsigned steps{},trial{},runs{},available{},reduced_available{},reduced_runs{};};std::vector<Totals> totals;
    for(const auto& [steps,seed]:cases){const auto records=historyRecords(steps,seed);const auto models=historyModels(steps,records);
        for(unsigned trial=0;trial<3;++trial){const double target=trial==2?.0025:.005;hs::Settings search_settings;search_settings.error_allowance=target;search_settings.incumbent_partition=trial>0;
        auto found=std::find_if(totals.begin(),totals.end(),[&](const auto& t){return t.steps==steps&&t.trial==trial;});if(found==totals.end()){totals.push_back({steps,trial});found=totals.end()-1;}auto& total=*found;++total.runs;
        const auto started=std::chrono::steady_clock::now();const auto result=hs::search(models,search_settings);const double seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
        check(result.evaluations<=16384&&result.peak_frontier<=4096&&result.leaves.size()<=1024&&!result.confidence_qualified&&!result.control_qualified,"batch search explicit resource/authority contract");
        check(result.computed||result.reason=="evaluation_budget"||result.reason=="frontier_budget"||result.reason=="leaf_budget","feasibility budget failure, not broken model");
        total.available+=result.computed;
        if(!full_screen&&steps==12)check(result.computed,"three previously refused short histories now resolve under unchanged total allowance");
        std::cout<<"{\"case\":\"history_search_feasibility\",\"steps\":"<<steps<<",\"seed\":"<<seed<<",\"incumbent_partition\":"<<(search_settings.incumbent_partition?"true":"false")<<",\"search_error_allowance\":"<<target<<",\"computed\":"<<(result.computed?"true":"false")<<",\"reason\":\""<<result.reason<<"\",\"evaluations\":"<<result.evaluations<<",\"expansions\":"<<result.expansions<<",\"peak_frontier\":"<<result.peak_frontier<<",\"leaves\":"<<result.leaves.size()<<",\"event_error_upper\":"<<result.error_upper<<",\"wall_seconds\":"<<seconds<<",\"qualified\":false}"<<std::endl;
        if(!result.computed||target==.005)continue;
        const auto exact_leaves=hs::mixture(models,result);for(bool all_pairs:{false,true}){const auto merge_started=std::chrono::steady_clock::now();const auto reduced=hs::reduce(exact_leaves,64,result.error_upper,all_pairs);const double merge_seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-merge_started).count();
        if(all_pairs){++total.reduced_runs;total.reduced_available+=reduced.valid&&reduced.event_error_upper<=.005;}
        check(reduced.valid||reduced.reason=="pair_evaluation_budget","single-query reduction finite or bounded refusal");if(!reduced.valid){std::cout<<"{\"case\":\"history_search_reduction\",\"steps\":"<<steps<<",\"seed\":"<<seed<<",\"all_pairs\":"<<(all_pairs?"true":"false")<<",\"reason\":\"pair_evaluation_budget\",\"pair_evaluations\":"<<reduced.pair_evaluations<<",\"qualified\":false}"<<std::endl;continue;}double worst_cdf=0;
        for(size_t j=0;j<6;++j)for(const auto& g:exact_leaves)for(double sigma:{-2.,0.,2.}){const double x=g.mean[j]+sigma*std::sqrt(g.covariance[j][j]);worst_cdf=std::max(worst_cdf,std::abs(hs::cdf(exact_leaves,j,x)-hs::cdf(reduced.mixture,j,x)));}
        check(worst_cdf<=std::sqrt(reduced.kl_upper/2)+1e-8,"observed leaf-mixture CDF change inside analytic reduction allowance");
        std::cout<<"{\"case\":\"history_search_reduction\",\"steps\":"<<steps<<",\"seed\":"<<seed<<",\"all_pairs\":"<<(all_pairs?"true":"false")<<",\"input_components\":"<<exact_leaves.size()<<",\"output_components\":"<<reduced.mixture.size()<<",\"pair_evaluations\":"<<reduced.pair_evaluations<<",\"kl_upper\":"<<reduced.kl_upper<<",\"combined_event_error_upper\":"<<reduced.event_error_upper<<",\"observed_leaf_cdf_change\":"<<worst_cdf<<",\"wall_seconds\":"<<merge_seconds<<",\"same_005_budget_passed\":"<<(reduced.event_error_upper<=.005?"true":"false")<<",\"future_update_certificate\":false,\"qualified\":false}"<<std::endl;
        }
        }
    }
    for(const auto& t:totals)std::cout<<"{\"case\":\"history_search_screen_summary\",\"full_screen\":"<<(full_screen?"true":"false")<<",\"steps\":"<<t.steps<<",\"trial\":"<<t.trial<<",\"runs\":"<<t.runs<<",\"available\":"<<t.available<<",\"reduced_runs\":"<<t.reduced_runs<<",\"reduced_available\":"<<t.reduced_available<<",\"availability_gate_passed\":"<<(t.available==t.runs?"true":"false")<<",\"qualified\":false}"<<std::endl;
    maneuver=false;cadence_us=10000;
}
struct CertificateTrial {
    hs::Certificate certificate;double seconds{},log_retained{-INFINITY};uint64_t accepted{},factor_applications{},replay_passes{};
    size_t auxiliary_models{},evaluations{},peak_frontier{},leaves{};std::string reason;
};
CertificateTrial anchoredCertificate(unsigned steps,const std::vector<cl::TrajectoryRecord>& records,const std::vector<hs::Model>& models){
    const auto started=std::chrono::steady_clock::now();CertificateTrial out;out.certificate.target=models;
    auto s=settings(4,.15);s.maximum_components=1024;s.maximum_posterior_error=.005;
    s.conditional_covariance_error_bound=s.conditional_mean_error_bound=true;s.maximum_error_families=64;
    cl::ConditionalTrajectory reference(s);check(reference.start(knot(0),nodes()),"selector reference independent initialization");
    for(unsigned i=1;i<=steps;++i){if(i%4==1)check(reference.beginWindow(plan(i,std::min(4u,steps-i+1))),"selector reference explicit complete schedule");
        if(!reference.predict(knot(i))||!reference.update(records[i-1],timeAt(i)))break;
        ++out.accepted;}
    const auto p=reference.posterior(timeAt(steps));const auto& d=reference.diagnostics();out.reason=d.reason;
    out.factor_applications=d.factor_applications;out.replay_passes=d.replay_passes;out.auxiliary_models=d.auxiliary_models;
    out.certificate.computed=out.accepted==steps&&p.computed&&p.last_acquisition_us==timeAt(steps);
    if(out.certificate.computed){out.certificate.error_upper=p.approximation_error_upper;out.log_retained=p.log_evidence;
        for(const auto& component:reference.audit().components){hs::Gaussian g;g.node=component.node;g.weight=std::exp(component.log_weight);
            const size_t first=component.mean.size()-6;
            for(size_t i=0;i<6;++i){g.mean[i]=component.mean[first+i];for(size_t j=0;j<6;++j)g.covariance[i][j]=component.covariance[first+i][first+j];}
            out.certificate.posterior.push_back(g);}}
    else check(!p.computed&&d.reason=="posterior_error_budget","selector cannot reuse an accepted prefix after full-query refusal");
    check(!p.confidence_qualified&&!p.control_qualified&&d.auxiliary_models<=146,"selector reference authority/storage bounds");
    out.seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();return out;
}
CertificateTrial searchCertificate(const std::vector<hs::Model>& models){
    const auto started=std::chrono::steady_clock::now();CertificateTrial out;out.certificate.target=models;
    hs::Settings s;s.incumbent_partition=true;const auto result=hs::search(models,s);out.reason=result.reason;
    out.certificate.computed=result.computed;out.certificate.error_upper=result.error_upper;out.certificate.posterior=hs::mixture(models,result);out.log_retained=result.log_retained;
    out.evaluations=result.evaluations;out.peak_frontier=result.peak_frontier;out.leaves=result.leaves.size();
    check(!result.confidence_qualified&&!result.control_qualified&&result.evaluations<=16384&&result.peak_frontier<=4096&&result.leaves.size()<=1024,"selector search authority/work bounds");
    check(result.computed||result.reason=="evaluation_budget"||result.reason=="frontier_budget"||result.reason=="leaf_budget","selector search refusal is explicit budget, not invalid algebra");
    out.seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();return out;
}
void certificateAudit(){mixed=false;maneuver=true;cadence_us=20000;
    const auto records=historyRecords(4,763015);const auto models=historyModels(4,records);
    const auto anchored=anchoredCertificate(4,records,models),searched=searchCertificate(models);
    std::array<hs::Certificate,2> candidates{anchored.certificate,searched.certificate};
    check(candidates[0].computed&&candidates[0].error_upper==0&&candidates[1].computed,"small selector inputs are complete audited posteriors");
    const auto selected=hs::selectCertificates(models,candidates);
    check(selected.computed&&selected.selected==0&&selected.posterior.size()==candidates[0].posterior.size()&&selected.error_upper==0&&!selected.confidence_qualified&&!selected.control_qualified,"selector chooses one exact posterior, not a blend");
    const double evidence=exhaustiveEvidence(models);std::vector<hs::Gaussian> exact;
    for(const auto& model:models)for(uint64_t mask=0;mask<16;++mask){auto g=hs::condition(model,mask);g.weight=std::exp(hs::logPrior(model,mask)+hs::evaluate(model,mask).log_density-evidence);exact.push_back(g);}
    for(size_t j=0;j<6;++j)for(int i=-8;i<=8;++i){const double x=models[4].mean[j]+.01*i;
        near(hs::cdf(selected.posterior,j,x),hs::cdf(exact,j,x),1e-8,"selected reference six-coordinate CDF vs exhaustive original-history posterior");
        const auto band=selected.cdfBounds(j,x);check(hs::cdf(exact,j,x)>=band[0]-1e-8&&hs::cdf(exact,j,x)<=band[1]+1e-8,"selected current-query CDF enclosure");}
    candidates[0].computed=false;candidates[0].posterior.clear();const auto only_search=hs::selectCertificates(models,candidates);
    check(only_search.computed&&only_search.selected==1&&only_search.posterior.size()==candidates[1].posterior.size(),"reference refusal can select independent batch result");
    for(size_t j=0;j<6;++j)for(int i=-8;i<=8;++i){const double x=models[4].mean[j]+.01*i;const auto band=only_search.cdfBounds(j,x);
        check(hs::cdf(exact,j,x)>=band[0]-1e-8&&hs::cdf(exact,j,x)<=band[1]+1e-8,"search-selected posterior encloses exhaustive motion and bias CDF");}
    candidates={anchored.certificate,searched.certificate};candidates[1]=candidates[0];
    check(hs::selectCertificates(models,candidates).selected==0,"equal certificates prefer reference deterministically");
    candidates[0].error_upper=.004;candidates[1].error_upper=.003;
    check(hs::selectCertificates(models,candidates).selected==1,"smaller pointwise bound selects one certificate without adding errors");
    candidates[0].error_upper=candidates[1].error_upper=.00500001;
    auto refused=hs::selectCertificates(models,candidates);check(!refused.computed&&refused.posterior.empty()&&std::isnan(refused.cdfBounds(0,0)[0]),"unchanged .005 bound refuses both, no CDF");
    candidates={anchored.certificate,searched.certificate};candidates[1].target[0].probability=.16;
    refused=hs::selectCertificates(models,candidates);check(!refused.computed&&refused.reason=="different_posterior_target"&&refused.posterior.empty(),"mismatched target fails closed even after first valid certificate");
    candidates={anchored.certificate,searched.certificate};candidates[1].target[0]=historyPrefix(candidates[1].target[0],2);
    check(!hs::selectCertificates(models,candidates).computed,"older partial-query target cannot impersonate a fresh full-history certificate");
    auto invalid=models;invalid[0].synthetic_joint_model_declared=false;
    check(!hs::selectCertificates(invalid,{anchored.certificate,searched.certificate}).computed,"undeclared Gaussian program cannot be certified by selector");
    for(unsigned mutation=0;mutation<8;++mutation){candidates={anchored.certificate,searched.certificate};auto& c=candidates[1];
        switch(mutation){case 0:c.target[0].residual[0]+=.01;break;case 1:c.target[0].camera[0][0][0]*=2;break;
        case 2:c.target[0].cross[0][0]+=.001;break;case 3:c.target[0].mean[0]+=.1;break;
        case 4:c.target[0].latent[0][0]+=.01;break;case 5:c.target[0].node=99;break;
        case 6:c.target[0].fault[0][0]*=2;break;case 7:c.target[0].weight*=2;break;}
        check(!hs::selectCertificates(models,candidates).computed,"entire original Gaussian program and prior must match, not only seed/dimensions");}
    for(unsigned mutation=0;mutation<8;++mutation){candidates={anchored.certificate,searched.certificate};auto& c=candidates[1];
        switch(mutation){case 0:c.computed=false;break;case 1:c.error_upper=NAN;break;case 2:c.posterior[0].weight*=2;break;
        case 3:c.posterior[0].mean[0]=NAN;break;case 4:c.posterior[0].covariance[0][0]=-1;break;
        case 5:c.posterior[0].node=99;break;case 6:c.control_qualified=true;break;case 7:c.confidence_qualified=true;break;}
        check(!hs::selectCertificates(models,candidates).computed,"partial/invalid/authority-bearing candidates cannot leak a selected result");}
    candidates={anchored.certificate,searched.certificate};for(auto& c:candidates){c.computed=false;c.posterior.clear();}
    check(!hs::selectCertificates(models,candidates).computed,"both unavailable remain an all-run refusal");
    check(!hs::selectCertificates(models,candidates,.006).computed,"selector cannot increase existing allowance");
    auto reversed=records;std::reverse(reversed.begin(),reversed.end());const auto reordered=historyModels(4,reversed);
    check(reordered==models&&hs::selectCertificates(reordered,{anchored.certificate,searched.certificate}).selected==selected.selected,"canonical reverse-arrival reconstruction selects same posterior");
    std::cout<<"{\"case\":\"certificate_selector_audit\",\"exact_patterns\":144,\"coordinates\":6,\"qualified\":false}\n";
    mixed=false;maneuver=false;cadence_us=10000;
}
void certificateScreen(bool full){mixed=false;maneuver=true;cadence_us=20000;
    for(const auto& [steps,runs]:{std::pair{12u,64u},std::pair{24u,8u},std::pair{48u,4u}}){
        if(!full&&steps!=12)continue;
        unsigned old_available=0,search_available=0,combined=0,both=0,old_only=0,search_only=0,neither=0,old_selected=0;
        double peak_seconds=0,all_seconds=0,peak_error=0;
        const unsigned count=full?runs:7;
        for(unsigned offset=0;offset<count;++offset){const unsigned seed=full?751000+1000*steps+offset:763000+std::array<unsigned,7>{15,59,27,30,41,44,46}[offset];
            const auto started=std::chrono::steady_clock::now();const auto records=historyRecords(steps,seed);const auto models=historyModels(steps,records);
            // Always run BOTH for this comparison; failed/unused work and
            // target construction/copies are included in combined wall cost.
            const auto old=anchoredCertificate(steps,records,models),search=searchCertificate(models);
            const auto selected=hs::selectCertificates(models,{old.certificate,search.certificate});
            const double seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
            all_seconds+=seconds;peak_seconds=std::max(peak_seconds,seconds);old_available+=old.certificate.computed;search_available+=search.certificate.computed;
            both+=old.certificate.computed&&search.certificate.computed;old_only+=old.certificate.computed&&!search.certificate.computed;
            search_only+=!old.certificate.computed&&search.certificate.computed;neither+=!old.certificate.computed&&!search.certificate.computed;
            check(selected.computed==(old.certificate.computed||search.certificate.computed),"compatible valid certificates provide exactly union availability, no selected-denominator shortcut");
            check(!selected.confidence_qualified&&!selected.control_qualified,"offline selection cannot promote authority");
            double actual_omitted=NAN;
            if(selected.computed){++combined;old_selected+=selected.selected==0;peak_error=std::max(peak_error,selected.error_upper);
                const auto& source=selected.selected==0?old.certificate:search.certificate;
                check(selected.error_upper==source.error_upper&&selected.error_upper<=.005&&selected.posterior.size()==source.posterior.size(),"selected result inherits exactly one unchanged certificate");
                for(size_t j=0;j<6;++j){const double x=models[4].mean[j];near(hs::cdf(selected.posterior,j,x),hs::cdf(source.posterior,j,x),1e-14,"selected CDF is source CDF, not a multiplied or averaged posterior");}
                if(!full){const double exact=exhaustiveEvidence(models);actual_omitted=-std::expm1((selected.selected==0?old.log_retained:search.log_retained)-exact);
                    check(std::isfinite(actual_omitted)&&actual_omitted>=-1e-8&&actual_omitted<=selected.error_upper+1e-8,"seven complementary selections enclose actual omitted label probability after all twelve factors");}}
            else check(selected.posterior.empty()&&std::isnan(selected.cdfBounds(0,0)[0]),"unavailable remains without posterior or CDF");
            std::cout<<"{\"case\":\"certificate_selection_query\",\"steps\":"<<steps<<",\"seed\":"<<seed<<",\"reference_available\":"<<(old.certificate.computed?"true":"false")<<",\"search_available\":"<<(search.certificate.computed?"true":"false")
                <<",\"computed\":"<<(selected.computed?"true":"false")<<",\"selected\":\""<<(selected.computed?(selected.selected==0?"anchored_reference":"joint_history_search"):"none")<<"\",\"event_error_upper\":"<<selected.error_upper
                <<",\"reference_accepted_steps\":"<<old.accepted<<",\"reference_factor_applications\":"<<old.factor_applications<<",\"reference_replay_passes\":"<<old.replay_passes<<",\"reference_auxiliary_models\":"<<old.auxiliary_models
                <<",\"search_evaluations\":"<<search.evaluations<<",\"search_peak_frontier\":"<<search.peak_frontier<<",\"search_leaves\":"<<search.leaves<<",\"reference_seconds\":"<<old.seconds<<",\"search_seconds\":"<<search.seconds<<",\"combined_seconds\":"<<seconds
                <<",\"reference_reason\":\""<<old.reason<<"\",\"search_reason\":\""<<search.reason<<"\",\"actual_omitted_label_probability\":";
            if(std::isfinite(actual_omitted))std::cout<<actual_omitted;else std::cout<<"null";
            std::cout<<",\"reason\":\""<<selected.reason<<"\",\"qualified\":false}"<<std::endl;
        }
        check(both+old_only+search_only+neither==count&&combined+neither==count,"every prescribed input stays in availability denominator");
        if(steps==12)check(combined==count,"selector closes all prescribed short gaps without relaxing certificate");
        std::cout<<"{\"case\":\"certificate_selection_summary\",\"full_screen\":"<<(full?"true":"false")<<",\"steps\":"<<steps<<",\"runs\":"<<count<<",\"reference_available\":"<<old_available<<",\"search_available\":"<<search_available<<",\"combined_available\":"<<combined
            <<",\"both\":"<<both<<",\"reference_only\":"<<old_only<<",\"search_only\":"<<search_only<<",\"neither\":"<<neither<<",\"reference_selected\":"<<old_selected<<",\"peak_error_upper\":"<<peak_error<<",\"total_combined_seconds\":"<<all_seconds<<",\"peak_combined_seconds\":"<<peak_seconds
            <<",\"availability_gate_passed\":"<<(combined==count?"true":"false")<<",\"qualified\":false}"<<std::endl;
    }
    mixed=false;maneuver=false;cadence_us=10000;
}
cl::TrajectorySettings approximateSettings(size_t knots=4,size_t lag=4){auto s=settings(knots,.15);s.approximate_fixed_lag=true;s.recent_fault_slots=lag;s.maximum_components=nodes().size()*(1U<<lag);return s;}
unsigned feedHistory(cl::ConditionalTrajectory& filter,const std::vector<cl::TrajectoryRecord>& records){unsigned accepted=0;
    for(unsigned i=1;i<=records.size();++i){if(i%4==1)check(filter.beginWindow(plan(i,std::min(4u,unsigned(records.size())-i+1))),"approximate complete capture plan");
        if(!filter.predict(knot(i))||!filter.update(records[i-1],timeAt(i)))break;
        ++accepted;}return accepted;
}
std::vector<hs::Gaussian> currentSix(const cl::ConditionalTrajectory& f){std::vector<hs::Gaussian> out;
    for(const auto& c:f.audit().components){hs::Gaussian g;g.node=c.node;g.weight=std::exp(c.log_weight);const size_t first=c.mean.size()-6;
        for(size_t i=0;i<6;++i){g.mean[i]=c.mean[first+i];for(size_t j=0;j<6;++j)g.covariance[i][j]=c.covariance[first+i][first+j];}out.push_back(g);}return out;
}
void approximateAudit(){mixed=false;maneuver=true;cadence_us=20000;
    for(unsigned steps:{4u,5u}){const auto records=historyRecords(steps,763041);auto a=approximateSettings(8),b=settings(8,.15);b.maximum_components=1024;b.maximum_posterior_error=.005;
        cl::ConditionalTrajectory candidate(a),exact(b);check(candidate.start(knot(0),nodes())&&exact.start(knot(0),nodes()),"approximate and no-pruning exact initialization");
        check(feedHistory(candidate,records)==steps&&feedHistory(exact,records)==steps,"exact-vs-approximate short sequence completes");
        check(exact.diagnostics().pruned_components==0,"short comparison is exact, not certified pruned reference");
        const auto& x=candidate.audit();const auto& y=exact.audit();const size_t n=x.components[0].mean.size();
        for(size_t i=0;i<n;++i){double xm=0,ym=0;for(const auto& c:x.components)xm+=std::exp(c.log_weight)*c.mean[i];for(const auto& c:y.components)ym+=std::exp(c.log_weight)*c.mean[i];near(xm,ym,1e-9,"projection preserves all clone/bias means at first merge");
            for(size_t j=0;j<n;++j){double xp=0,yp=0;for(const auto& c:x.components)xp+=std::exp(c.log_weight)*(c.covariance[i][j]+c.mean[i]*c.mean[j]);for(const auto& c:y.components)yp+=std::exp(c.log_weight)*(c.covariance[i][j]+c.mean[i]*c.mean[j]);near(xp,yp,1e-9,"projection preserves all clone/bias cross moments at first merge");}}
        const auto p=candidate.posterior(timeAt(steps));check(p.computed&&p.approximate_uncertified&&!p.confidence_qualified&&!p.control_qualified&&!p.log_evidence_is_retained_lower&&std::isnan(p.approximation_error_upper),"approximate result cannot masquerade as retained-mass certificate");
        check(std::isnan(p.cdfBounds(0,0)[0])&&std::isnan(p.boundedInterval(0)[0])&&std::isfinite(p.quantile(0,.5)),"nominal quantile allowed, certified interval unavailable");
        check(candidate.diagnostics().pruned_components==0&&candidate.diagnostics().moment_merges==(steps==5?144:0)&&candidate.diagnostics().approximate_uncertified,"no mass pruning and explicit moment-projection count");
        near(candidate.audit().log_evidence,exact.audit().log_evidence,1e-8,"evidence exact through first moment projection, not a later evidence certificate");
        if(steps==4){const auto c=currentSix(candidate),e=currentSix(exact);for(size_t j=0;j<6;++j)for(int i=-4;i<=4;++i)near(hs::cdf(c,j,.01*i),hs::cdf(e,j,.01*i),1e-10,"without projection complete mixture agrees with exact oracle");}
    }
    // Later readings change an EARLIER fault probability; no label is selected
    // from the guard or simulation truth, and no branch is hard-rejected.
    auto prior=nodes()[4];prior.weight=1;auto s=approximateSettings(8);cl::ConditionalTrajectory revisited(s);
    check(revisited.start(knot(0),{prior})&&revisited.beginWindow(plan(1)),"recent fault revision setup");PrimitiveBatch ideal(4,prior);double first_probability=0;
    for(unsigned i=1;i<=4;++i){auto r=record(i,i);cl::Pair offset{};const auto h=ideal.h(r,prior,offset);
        for(size_t a=0;a<2;++a){r.packet.mean_rate[a]=offset[a]+(i==1?.15:0);for(size_t j=0;j<ideal.n;++j)r.packet.mean_rate[a]+=h[a][j]*ideal.mean[j];}
        check(revisited.predict(knot(i))&&revisited.update(r,timeAt(i)),"ambiguous first packet followed by clean evidence");
        if(i==1)for(const auto& c:revisited.audit().components)if(c.recent_faults&1)first_probability+=std::exp(c.log_weight);}
    const double revised=revisited.posterior(timeAt(4)).fault_probability[0];check(std::abs(first_probability-revised)>1e-4,"new evidence actually revisits earlier fault interpretation");
    // Approximation must still replay canonically after merges, not only in
    // the easy no-projection four-packet regime.
    const auto records=historyRecords(8,763041);std::array<unsigned,4> order{4,5,6,7};std::vector<double> canonical;
    do{cl::ConditionalTrajectory f(approximateSettings(12));check(f.start(knot(0),nodes())&&f.beginWindow(plan(1)),"projected replay setup");
        for(unsigned i=1;i<=4;++i)check(f.predict(knot(i))&&f.update(records[i-1],timeAt(i)),"first replay window");
        check(f.beginWindow(plan(5)),"second replay window");for(unsigned i=5;i<=8;++i)check(f.predict(knot(i)),"known delayed gyro geometry");
        for(unsigned j:order){auto r=records[j];r.packet.arrival_us=timeAt(8);check(f.update(r,timeAt(8)),"delayed projected factor");}
        const auto p=f.posterior(timeAt(8));check(p.computed&&f.diagnostics().moment_merges>0,"projected replay really merged old regimes");
        std::vector<double> fingerprint;for(const auto& c:f.audit().components){fingerprint.push_back(c.log_weight);fingerprint.insert(fingerprint.end(),c.mean.begin(),c.mean.end());fingerprint.insert(fingerprint.end(),c.covariance.values.begin(),c.covariance.values.end());}
        if(canonical.empty())canonical=fingerprint;else check(fingerprint==canonical,"all 24 post-projection delivery orders bitwise identical");
        const auto count=f.diagnostics().accepted;check(f.update(records[7],timeAt(8))&&f.diagnostics().accepted==count,"duplicate does not recondition projected posterior");
    }while(std::next_permutation(order.begin(),order.end()));
    for(unsigned seed:{763015u,763041u,763059u}){auto checked_settings=approximateSettings();checked_settings.audit_every_intermediate_covariance=true;checked_settings.cache_approximate_predictions=false;
        cl::ConditionalTrajectory checked(checked_settings),committed(approximateSettings());const auto sample=historyRecords(12,seed);
        check(checked.start(knot(0),nodes())&&committed.start(knot(0),nodes())&&feedHistory(checked,sample)==12&&feedHistory(committed,sample)==12,"PSD validation schedule comparison completes");
        check(checked.diagnostics().anchor_audit_reuses==0&&committed.diagnostics().anchor_audit_reuses==12&&
              committed.diagnostics().anchor_audits==12&&checked.diagnostics().anchor_audits==24,
              "reuse only unchanged validated anchors: every new prediction anchor remains fully audited");
        const auto& a=checked.audit().components;const auto& b=committed.audit().components;check(a.size()==b.size(),"PSD validation schedule preserves mixture size");
        for(size_t i=0;i<a.size();++i)check(a[i].log_weight==b[i].log_weight&&a[i].mean==b[i].mean&&a[i].covariance.values==b[i].covariance.values,"committed-state PSD audits change no estimator arithmetic versus checking every transient");
        for(unsigned next=13;next<=16;++next){check(checked.predict(knot(next))&&committed.predict(knot(next)),"cached gyro-only prediction comparator");
            const auto x=currentSix(checked),y=currentSix(committed);check(x.size()==y.size(),"cached prediction preserves mixture size");
            for(size_t i=0;i<x.size();++i){near(x[i].weight,y[i].weight,1e-8,"cached prediction preserves gain/regime weights");
                for(size_t j=0;j<6;++j){near(x[i].mean[j],y[i].mean[j],1e-8,"cached gyro-only mean agrees with full replay");
                    for(size_t k=0;k<6;++k)near(x[i].covariance[j][k],y[i].covariance[j][k],1e-9,"cached gyro-only covariance agrees with full replay");}}
        }
    }
    {const auto sample=historyRecords(24,775005);cl::ConditionalTrajectory short_lag(approximateSettings(4)),long_lag(approximateSettings(8));
        check(short_lag.start(knot(0),nodes())&&long_lag.start(knot(0),nodes())&&feedHistory(short_lag,sample)==24&&feedHistory(long_lag,sample)==24,"retirement comparison completes well beyond original bound refusals");
        const auto a=currentSix(short_lag),b=currentSix(long_lag);check(a.size()==b.size(),"retirement preserves recent-regime/gain groups");
        for(size_t i=0;i<a.size();++i){near(a[i].weight,b[i].weight,1e-7,"retirement keeps learned persistent gain probabilities");
            for(size_t j=0;j<6;++j){near(a[i].mean[j],b[i].mean[j],1e-7,"retirement keeps current motion and persistent image-bias means");
                for(size_t k=0;k<6;++k)near(a[i].covariance[j][k],b[i].covariance[j][k],1e-8,"retirement keeps full current/bias cross covariance");}}
    }
    for(unsigned mutation=0;mutation<5;++mutation){auto bad=approximateSettings();switch(mutation){case 0:bad.maximum_posterior_error=.005;break;case 1:bad.conditional_covariance_error_bound=true;break;case 2:bad.maximum_components=143;break;case 3:bad.recent_fault_slots=3;break;case 4:bad.recent_fault_slots=7;break;}
        cl::ConditionalTrajectory f(bad);check(!f.start(knot(0),nodes()),"approximation incompatible with certificate settings or inadequate group budget");}
    cl::ConditionalTrajectory fenced(approximateSettings());check(fenced.start(knot(0),nodes())&&fenced.beginWindow(plan(1)),"approximate source fence setup");
    for(unsigned i=1;i<=4;++i)check(fenced.predict(knot(i)),"fence gyro history");
    auto changed=record(1,4);changed.packet.calibration_revision++;
    check(!fenced.update(changed,timeAt(4))&&!fenced.posterior(timeAt(4)).computed,"approximate path cannot bypass source-change quarantine");
    check(!fenced.start(knot(4),nodes(),2),"approximate path cannot restart nuisance prior after failure");
    for(unsigned mutation=0;mutation<4;++mutation){cl::ConditionalTrajectory f(approximateSettings());check(f.start(knot(0),nodes())&&f.beginWindow(plan(1)),"approximate evidence guard setup");
        for(unsigned i=1;i<=4;++i)check(f.predict(knot(i)),"approximate evidence guard gyro");
        auto r=record(1,4);switch(mutation){case 0:r.evidence=cl::Evidence::GateOnlyCensored;break;case 1:r.evidence=cl::Evidence::ExogenousMissing;break;case 2:r.packet.independent_camera_noise=false;break;case 3:r.packet.mean_rate[0]=NAN;break;}
        check(!f.update(r,timeAt(4))&&!f.posterior(timeAt(4)).computed,"approximation cannot turn censored/unqualified/NaN evidence into a fresh estimate");
    }
    std::cout<<"{\"case\":\"approximate_smoother_audit\",\"recent_fault_slots\":4,\"first_fault_probability\":"<<first_probability<<",\"revised_fault_probability\":"<<revised<<",\"delivery_permutations_after_projection\":24,\"qualified\":false}\n";
    mixed=false;maneuver=false;cadence_us=10000;
}
void approximateScreen(){mixed=false;maneuver=true;cadence_us=20000;
    for(const auto& [steps,runs]:{std::pair{12u,64u},std::pair{24u,8u},std::pair{48u,4u}}){unsigned available=0,covered=0;double position_squared=0,velocity_squared=0,seconds=0;uint64_t merges=0;std::array<std::vector<double>,4> pit;
        for(unsigned offset=0;offset<runs;++offset){const unsigned seed=751000+1000*steps+offset;hs::Six truth{};const auto records=historyRecords(steps,seed,false,&truth);cl::ConditionalTrajectory f(approximateSettings());
            const auto started=std::chrono::steady_clock::now();check(f.start(knot(0),nodes()),"approximate screen initialization");const unsigned accepted=feedHistory(f,records);const auto p=f.posterior(timeAt(steps));
            const double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();seconds+=elapsed;merges+=f.diagnostics().moment_merges;
            check(!p.confidence_qualified&&!p.control_qualified&&p.approximate_uncertified&&std::isnan(p.approximation_error_upper),"screen stays approximate, never certified");
            check(f.audit().components.size()<=144&&f.diagnostics().peak_workspace_components<=288&&f.audit().recent_raw_sequences.size()<=4,"bounded mixture and label storage");bounded(f,4);
            bool simultaneous=true;if(accepted==steps&&p.computed){++available;for(size_t j=0;j<4;++j){const double q=p.cdf(j,truth[j]);pit[j].push_back(q);simultaneous&=q>=.00625&&q<=.99375;(j<2?position_squared:velocity_squared)+=std::pow(p.mean[j]-truth[j],2);}covered+=simultaneous;}
            std::cout<<"{\"case\":\"approximate_smoother_query\",\"steps\":"<<steps<<",\"seed\":"<<seed<<",\"accepted\":"<<accepted<<",\"computed\":"<<(p.computed?"true":"false")<<",\"reason\":\""<<f.diagnostics().reason<<"\",\"components\":"<<f.diagnostics().components<<",\"moment_merges\":"<<f.diagnostics().moment_merges<<",\"seconds\":"<<elapsed<<",\"qualified\":false}"<<std::endl;
        }
        double worst_ks=0;for(const auto& axis:pit)if(!axis.empty())worst_ks=std::max(worst_ks,ks(axis));
        std::cout<<"{\"case\":\"approximate_smoother_summary\",\"steps\":"<<steps<<",\"runs\":"<<runs<<",\"available\":"<<available<<",\"simultaneously_covered_all_runs\":"<<covered<<",\"nominal_marginal_pit_ks\":"<<worst_ks<<",\"position_rms_m\":"<<std::sqrt(position_squared/(2*runs))<<",\"velocity_rms_mps\":"<<std::sqrt(velocity_squared/(2*runs))<<",\"seconds\":"<<seconds<<",\"moment_merges\":"<<merges<<",\"qualified\":false}"<<std::endl;
        check(available==runs,"approximate candidate must complete every original prescribed history, no selected-only availability");
    }
    mixed=false;maneuver=false;cadence_us=10000;
}
struct StreamingFixture {std::vector<cl::TrajectoryRecord> records;std::vector<hs::Six> truth;};
StreamingFixture streamingFixture(unsigned steps,uint64_t seed,unsigned profile=0){const auto prior=nodes();std::vector<double> weights;for(const auto& n:prior)weights.push_back(n.weight);
    std::mt19937_64 random(seed);std::normal_distribution<double> normal;std::discrete_distribution<size_t> choose(weights.begin(),weights.end());const auto& node=prior[choose(random)];
    std::array<std::array<double,4>,4> lower{};for(size_t i=0;i<4;++i)for(size_t j=0;j<=i;++j){double x=node.covariance[i][j];for(size_t k=0;k<j;++k)x-=lower[i][k]*lower[j][k];lower[i][j]=i==j?std::sqrt(x):x/lower[j][j];}
    std::array<double,4> draw{};for(double& x:draw)x=normal(random);auto initial=node.mean;
    for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)initial[i]+=lower[i][j]*draw[j];
    StreamingFixture out;out.truth.push_back({0,0,initial[0],initial[1],initial[2],initial[3]});std::vector<double> yaw{0};
    for(unsigned i=1;i<=steps;++i){auto truth=out.truth.back();const auto input=knot(i);const double dt=(timeAt(i)-timeAt(i-1))*1e-6,sd=.05*std::sqrt(dt);
        for(size_t a=0;a<2;++a){const double z=normal(random),w=normal(random),acceleration=a?input.known_world_acceleration.y:input.known_world_acceleration.x;
            truth[a]+=truth[2+a]*dt+.5*acceleration*dt*dt+sd*dt*(.5*z+w/std::sqrt(12.));truth[2+a]+=acceleration*dt+sd*z;}
        out.truth.push_back(truth);yaw.push_back(yaw.back()+dt*input.body_gyro.z);auto r=record(i,i);const unsigned begin=i>1?i-2:0;const double span=(timeAt(i)-timeAt(begin))*1e-6;
        const bool fault=std::generate_canonical<double,53>(random)<.15;
        for(size_t a=0;a<2;++a){r.packet.mean_rate[a]=-truth[4+a]+(fault?.15:.003)*normal(random);
            for(unsigned j=begin+1;j<=i;++j){const auto x=knot(j-1),y=knot(j);const double duration=(timeAt(j)-timeAt(j-1))*1e-6,range=.5*(x.height_m+y.height_m)+.01,angle=.5*(yaw[j-1]+yaw[j]);
                const double vx=(out.truth[j][0]-out.truth[j-1][0])/duration,vy=(out.truth[j][1]-out.truth[j-1][1])/duration;
                const double image=a?(std::sin(angle)*vx-std::cos(angle)*vy-.03*y.body_gyro.z)/range:(std::cos(angle)*vx+std::sin(angle)*vy+.015*y.body_gyro.z)/range;
                r.packet.mean_rate[a]+=duration/span*(1-node.gain[a])*image;}
            if(profile==1&&i%73<8)r.packet.mean_rate[a]+=.2; // Undeclared correlated bursts: robustness only.
            if(profile==3)r.packet.mean_rate[a]+=.5; // Deliberately wrong persistent-bias prior.
        }
        if(profile==2&&(i%17==0||(i>=80&&i<92))){r.evidence=cl::Evidence::ExogenousMissing;r.exogenous_missing_qualified=true;}
        out.records.push_back(r);
    }return out;
}
void approximateContinuous(){mixed=false;maneuver=false;cadence_us=20000;
    for(unsigned profile=0;profile<3;++profile){mixed=profile==1;constexpr unsigned steps=1024;const auto fixture=streamingFixture(steps,864000+profile,profile);cl::ConditionalTrajectory f(approximateSettings());
        check(f.start(knot(0),nodes()),"continuous approximate initialization");unsigned complete_windows=0,available=0,missing_withheld=0,recovered_windows=0;double position_squared=0,velocity_squared=0;std::vector<double> durations;
        for(unsigned i=1;i<=steps;++i){if(i%4==1)check(f.beginWindow(plan(i)),"continuous capture cannot reset old nuisance history");
            const auto started=std::chrono::steady_clock::now();check(f.predict(knot(i)),"continuous changing-motion prediction");
            if(!f.update(fixture.records[i-1],timeAt(i))){std::cerr<<"continuous profile="<<profile<<" step="<<i<<" reason="<<f.diagnostics().reason<<'\n';check(false,"continuous update must not exhaust fault histories");}
            durations.push_back(std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count());bounded(f,4);
            check(f.audit().components.size()<=144&&f.diagnostics().peak_workspace_components<=288&&f.audit().recent_raw_sequences.size()<=4,"continuous mixture/raw-label storage independent of run duration");
            if(i%4==0){++complete_windows;const auto p=f.posterior(timeAt(i));check(p.approximate_uncertified&&!p.confidence_qualified&&!p.control_qualified,"continuous output remains non-authoritative");
                if(p.computed){++available;recovered_windows+=profile==2&&i>92;for(size_t j=0;j<2;++j){position_squared+=std::pow(p.mean[j]-fixture.truth[i][j],2);velocity_squared+=std::pow(p.mean[2+j]-fixture.truth[i][2+j],2);}}
                else{++missing_withheld;check(profile==2&&p.reason=="raw_evidence_stale_or_missing","only declared long evidence gap withholds a complete continuous window");}}
        }
        check(f.diagnostics().moment_merges>10000&&f.diagnostics().pruned_components==0&&f.diagnostics().folded>900,"continuous retirement and moment projection actually exercised");
        if(profile==2)check(missing_withheld>0&&recovered_windows>0,"missing data degrades freshness, later raw data recovers without restarting calibration");
        else check(available==complete_windows,"continuous complete raw windows all remain available");
        check(!f.posterior(timeAt(steps)+50001).computed,"continuous predictions/old likelihood cannot renew raw freshness");
        std::sort(durations.begin(),durations.end());const double p99=durations[size_t(.99*(durations.size()-1))];
        std::cout<<"{\"case\":\"approximate_smoother_continuous\",\"profile\":"<<profile<<",\"steps\":"<<steps<<",\"elapsed_simulated_s\":"<<(timeAt(steps)-timeAt(0))*1e-6<<",\"complete_windows\":"<<complete_windows<<",\"available\":"<<available<<",\"missing_withheld\":"<<missing_withheld
            <<",\"position_rms_m\":"<<std::sqrt(position_squared/(2*available))<<",\"velocity_rms_mps\":"<<std::sqrt(velocity_squared/(2*available))<<",\"processing_p99_s\":"<<p99<<",\"processing_max_s\":"<<durations.back()<<",\"processing_20ms_gate_passed\":"<<(p99<.02?"true":"false")<<",\"moment_merges\":"<<f.diagnostics().moment_merges<<",\"merge_evaluations_including_replay\":"<<f.diagnostics().merge_evaluations<<",\"qualified\":false}"<<std::endl;
    }
    mixed=false;maneuver=false;cadence_us=10000;
}
void approximateCalibration(){mixed=false;maneuver=true;cadence_us=20000;constexpr unsigned runs=128,steps=48;
    for(unsigned profile:{0u,3u}){unsigned available=0,covered=0;std::array<std::vector<double>,4> pit;double squared_position=0,squared_velocity=0;
        for(unsigned seed=0;seed<runs;++seed){const auto fixture=streamingFixture(steps,875000+seed,profile);cl::ConditionalTrajectory f(approximateSettings());check(f.start(knot(0),nodes()),"independent approximate calibration initialization");
            const unsigned accepted=feedHistory(f,fixture.records);const auto p=f.posterior(timeAt(steps));bool simultaneous=true;
            if(accepted==steps&&p.computed){++available;for(size_t j=0;j<4;++j){const double q=p.cdf(j,fixture.truth.back()[j]);pit[j].push_back(q);simultaneous&=q>=.00625&&q<=.99375;
                    (j<2?squared_position:squared_velocity)+=std::pow(p.mean[j]-fixture.truth.back()[j],2);}covered+=simultaneous;}
        }
        double worst_ks=0;for(const auto& axis:pit)worst_ks=std::max(worst_ks,ks(axis));const double dkw=std::sqrt(std::log(16/1e-6)/(2*runs));
        std::cout<<"{\"case\":\"approximate_smoother_calibration\",\"profile\":"<<profile<<",\"runs\":"<<runs<<",\"steps\":"<<steps<<",\"available\":"<<available<<",\"simultaneously_covered_all_runs\":"<<covered<<",\"nominal_pit_ks\":"<<worst_ks<<",\"family_dkw_allowance\":"<<dkw<<",\"position_rms_m\":"<<std::sqrt(squared_position/(2*runs))<<",\"velocity_rms_mps\":"<<std::sqrt(squared_velocity/(2*runs))<<",\"qualified\":false}"<<std::endl;
        check(available==runs,"calibration denominator includes every input, no refusal selection");
        if(profile==0)check(double(covered)/runs>.90&&worst_ks<dkw,"matched-model approximate all-run coverage and PIT screen");
        else check(double(covered)/runs<.90,"incorrect persistent-bias prior remains a failing confidence negative control");
    }
    mixed=false;maneuver=false;cadence_us=10000;
}
template<class Predicate>void workerAwait(Predicate predicate){
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(10);
    while(!predicate()){
        if(std::chrono::steady_clock::now()>deadline)throw std::runtime_error("shadow worker wait timed out");
        std::this_thread::yield();
    }
}
struct ShadowClock {
    std::atomic<uint64_t> value{1000000};
    server_shadow::WorkerSettings settings(){return {50000,{this,[](void* p)noexcept{return static_cast<ShadowClock*>(p)->value.load();}}};}
};
void compareShadow(const cl::ShadowPayload& actual,const cl::ConditionalTrajectory& reference,unsigned step,size_t maximum_knots=4){
    const auto components=currentSix(reference);hs::Six mean{};hs::SixSquare covariance{};std::array<double,9> gain{};
    for(const auto& c:components)for(size_t j=0;j<6;++j)mean[j]+=c.weight*c.mean[j];
    for(const auto& c:components)for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)
        covariance[i][j]+=c.weight*(c.covariance[i][j]+(c.mean[i]-mean[i])*(c.mean[j]-mean[j]));
    for(const auto& c:reference.audit().components)gain[c.node]+=std::exp(c.log_weight);
    for(size_t i=0;i<6;++i){near(actual.mean[i],mean[i],1e-12,"worker current pose/velocity/bias mean matches synchronous history");
        for(size_t j=0;j<6;++j)near(actual.covariance[i][j],covariance[i][j],1e-12,"worker full covariance matches synchronous history");}
    for(size_t i=0;i<9;++i)near(actual.gain_probability[i],gain[i],1e-12,"worker preserves learned gain weights");
    const auto& recent=reference.audit().recent_raw_sequences;
    check(actual.recent_count==recent.size(),"recent fault-label lag is independent of capture transaction length");
    for(size_t i=0;i<recent.size();++i){check(actual.recent_sequences[i]==recent[i],"recent raw identity persists across capture boundaries");double probability=0;
        for(const auto& c:reference.audit().components)if(c.recent_faults&(1U<<(recent.size()-1-i)))probability+=std::exp(c.log_weight);
        near(actual.recent_fault_probability[i],probability,1e-12,"recent fault probabilities match chronological oracle");}
    check(actual.epoch==1&&actual.stream==2&&actual.calibration_revision==7&&actual.pose_time_us==timeAt(step)&&actual.gyro_sequence==step+2,"snapshot preserves source and pose-time provenance");
    check(actual.components<=144&&actual.knots<=maximum_knots&&actual.recent_count<=4,"worker bounded model snapshot");
    check(actual.moment_merges==reference.diagnostics().moment_merges&&actual.factor_applications==reference.diagnostics().factor_applications,"worker does not restart nuisance history or reapply retries");
    check(actual.approximate_uncertified&&!actual.confidence_qualified&&!actual.control_qualified&&!actual.event_error_certificate_available,"snapshot never grants control or confidence authority");
}
template<size_t Capacity>void shadowSend(cl::ShadowWorker<Capacity>& worker,const cl::ShadowEvent& event,uint64_t host){
    const auto count=worker.statistics().processed;
    check(worker.submit(event,host)==server_shadow::Submission::Accepted,"paced correctness input accepted without dropping");
    workerAwait([&]{const auto d=worker.statistics();return d.processed>count&&!d.in_flight;});
    check(worker.statistics().terminal==server_shadow::WorkerReason::NoEstimate,"worker model accepted declared replay event");
}
template<size_t Capacity>auto shadowRead(cl::ShadowWorker<Capacity>& worker,unsigned step,uint64_t flow_sequence=0){
    typename cl::ShadowWorker<Capacity>::View view;
    workerAwait([&]{view=worker.trySnapshot();return view.computed&&view.value.pose_time_us==timeAt(step)&&(!flow_sequence||view.value.flow_sequence==flow_sequence);});
    check(!view.control_qualified&&!view.confidence_qualified,"publication cannot enable control");return view;
}
void shadowIntegration(){mixed=false;maneuver=true;cadence_us=20000;
    for(unsigned profile:{0u,2u}){constexpr unsigned steps=128;const auto fixture=streamingFixture(steps,920000+profile,profile);ShadowClock clock;
        cl::ConditionalTrajectory reference(approximateSettings());check(reference.start(knot(0),nodes()),"worker independent synchronous reference start");
        cl::ShadowWorker<> worker(std::make_unique<cl::ShadowProcessor<>>(approximateSettings(),knot(0),nodes()),clock.settings());unsigned ready=0,stale=0;
        for(unsigned i=1;i<=steps;++i){clock.value=timeAt(i);if(i%4==1){const auto p=plan(i);check(reference.beginWindow(p),"reference immutable window");shadowSend(worker,cl::shadowPlan(p),timeAt(i));}
            check(reference.predict(knot(i)),"reference prediction");shadowSend(worker,cl::shadowPrediction(knot(i)),timeAt(i));
            check(reference.update(fixture.records[i-1],timeAt(i)),"reference raw/missing observation");shadowSend(worker,cl::shadowObservation(fixture.records[i-1]),timeAt(i));
            if(i%4==0){const auto p=reference.posterior(timeAt(i));const auto view=worker.trySnapshot();
                if(p.computed){const auto fresh=shadowRead(worker,i);compareShadow(fresh.value,reference,i);
                    const auto& recent=reference.audit().recent_raw_sequences;const uint64_t last_raw=recent.empty()?0:recent.back();
                    check(fresh.value.flow_sequence==last_raw,"missing slots must not manufacture a latest raw sequence");++ready;}
                else{check(!view.computed&&view.reason==server_shadow::WorkerReason::Stale,"declared missing interval cannot retain a fresh historical result");++stale;}}
        }
        check(ready>0&&(profile!=2||stale>0),"missingness and fresh recovery actually exercised");
        worker.requestStop();worker.join();const auto d=worker.statistics();check(d.admitted==d.processed&&d.lost==0&&d.peak_queued<=16,"integration accounts for all submitted records");
        std::cout<<"{\"case\":\"shadow_worker_integration\",\"profile\":"<<profile<<",\"steps\":"<<steps<<",\"ready_windows\":"<<ready<<",\"stale_windows\":"<<stale<<",\"processed\":"<<d.processed<<",\"qualified\":false}\n";
    }
    // Delayed/out-of-order raw delivery stays on the worker, not the producer.
    for(const auto order:std::array<std::array<unsigned,4>,3>{{{1,2,3,4},{4,3,2,1},{2,4,1,3}}}){
        ShadowClock clock;cl::ConditionalTrajectory reference(approximateSettings(8));check(reference.start(knot(0),nodes()),"delayed reference start");
        cl::ShadowWorker<> worker(std::make_unique<cl::ShadowProcessor<>>(approximateSettings(8),knot(0),nodes()),clock.settings());
        check(reference.beginWindow(plan(1)),"delayed reference plan");shadowSend(worker,cl::shadowPlan(plan(1)),timeAt(0));
        for(unsigned i=1;i<=4;++i){check(reference.predict(knot(i)),"delayed reference prediction");shadowSend(worker,cl::shadowPrediction(knot(i)),timeAt(i));}
        for(unsigned i:order){auto r=record(i,4);check(reference.update(r,timeAt(4)),"delayed reference replay");shadowSend(worker,cl::shadowObservation(r),timeAt(4));}
        compareShadow(shadowRead(worker,4).value,reference,4,8);
        auto duplicate=record(order.back(),4);shadowSend(worker,cl::shadowObservation(duplicate),timeAt(4));compareShadow(shadowRead(worker,4).value,reference,4,8);
        // A changed source, unlike a duplicate, permanently quarantines worker.
        cl::ShadowEvent changed;
        if(order[0]==1){duplicate.packet.calibration_revision=8;changed=cl::shadowObservation(duplicate);}
        else if(order[0]==4){duplicate.packet.stream=3;changed=cl::shadowObservation(duplicate);}
        else{auto next=plan(5);next.epoch=2;changed=cl::shadowPlan(next);}
        check(worker.submit(changed,timeAt(4))==server_shadow::Submission::Accepted,"source/epoch/calibration-change event queued");
        workerAwait([&]{return worker.statistics().terminal==server_shadow::WorkerReason::SourceFault;});worker.join();
        check(!worker.trySnapshot().computed,"calibration/source change fences old worker result");
    }
    mixed=false;maneuver=false;cadence_us=10000;
}
struct ShadowGate {std::mutex mutex;std::condition_variable_any cv;std::atomic<bool> entered{};bool release{};};
class GatedShadowProcessor final:public cl::ShadowWorker<2>::Processor {
    cl::ShadowProcessor<2> inner_;ShadowGate& gate_;
public:
    explicit GatedShadowProcessor(ShadowGate& gate):inner_(approximateSettings(),knot(0),nodes()),gate_(gate){}
    cl::ShadowWorker<2>::Processed process(const cl::ShadowEvent& e,uint64_t host,std::stop_token stop)override{
        if(e.kind==cl::ShadowEvent::Kind::Prediction&&e.knot.sequence==7){std::unique_lock lock(gate_.mutex);gate_.entered=true;
            gate_.cv.wait(lock,stop,[this]{return gate_.release;});}
        return inner_.process(e,host,stop);
    }
};
void shadowPressure(){mixed=false;maneuver=true;cadence_us=20000;ShadowClock clock;ShadowGate gate;
    const auto fixture=streamingFixture(32,930001);cl::ConditionalTrajectory reference(approximateSettings());check(reference.start(knot(0),nodes()),"pressure synchronous history start");
    cl::ShadowWorker<2> worker(std::make_unique<GatedShadowProcessor>(gate),clock.settings());
    for(unsigned i=1;i<=32;++i){if(i%4==1){const auto p=plan(i);check(reference.beginWindow(p),"pressure reference window");shadowSend(worker,cl::shadowPlan(p),timeAt(i));}
        check(reference.predict(knot(i)),"pressure reference prediction");
        if(i==5){check(worker.submit(cl::shadowPrediction(knot(i)),timeAt(i))==server_shadow::Submission::Accepted,"hold a real smoother prediction in flight");workerAwait([&]{return gate.entered.load();});}
        else if(i==6)check(worker.submit(cl::shadowPrediction(knot(i)),timeAt(i))==server_shadow::Submission::Accepted,"second queued real event");
        else shadowSend(worker,cl::shadowPrediction(knot(i)),timeAt(i));
        check(reference.update(fixture.records[i-1],timeAt(i)),"pressure reference observation");
        if(i==5)check(worker.submit(cl::shadowObservation(fixture.records[i-1]),timeAt(i))==server_shadow::Submission::Accepted,"first queued real event");
        else if(i==6){check(worker.submit(cl::shadowObservation(fixture.records[i-1]),timeAt(i))==server_shadow::Submission::RetainedUnderPressure,"real raw record retained for exact retry");
            check(worker.trySnapshot().reason==server_shadow::WorkerReason::Pressure,"old valid smoother output hidden immediately");clock.value=1060001;
            {std::lock_guard lock(gate.mutex);gate.release=true;}gate.cv.notify_all();
            workerAwait([&]{return worker.retryPending();});workerAwait([&]{const auto d=worker.statistics();return d.processed==d.admitted&&!d.in_flight;});
            check(!worker.trySnapshot().computed,"delayed exact retry cannot freshen evidence or clear incomplete-window barrier");
        }else shadowSend(worker,cl::shadowObservation(fixture.records[i-1]),timeAt(i));
        if(i%4==0){const auto view=shadowRead(worker,i);compareShadow(view.value,reference,i);}
    }
    worker.requestStop();worker.join();const auto d=worker.statistics();check(d.overloads==1&&d.retries==1&&d.lost==0&&d.admitted==d.processed&&d.peak_queued==2,"real-model pressure drains exact FIFO with persistent learned priors");
    std::cout<<"{\"case\":\"shadow_worker_pressure\",\"steps\":32,\"queue_capacity\":2,\"peak_queued\":"<<d.peak_queued<<",\"overloads\":"<<d.overloads<<",\"exact_retries\":"<<d.retries<<",\"lost\":"<<d.lost<<",\"processed\":"<<d.processed<<",\"qualified\":false}\n";
    mixed=false;maneuver=false;cadence_us=10000;
}
void shadowAsynchronous(bool per_record=false,bool pin_worker=false,bool reuse_workspace=true){mixed=false;maneuver=true;cadence_us=20000;constexpr unsigned steps=1024;const auto fixture=streamingFixture(steps,940001);
    auto options=approximateSettings();options.cache_chronological_updates=per_record;options.reuse_approximate_workspace=reuse_workspace;
    server_shadow::WorkerSettings worker_options;if(pin_worker){worker_options.affinity_cpu=cl::deadline_probe::allowedCpu(cl::deadline_probe::allowedCpu());check(worker_options.affinity_cpu>=0,"isolated stream requires two allowed Linux CPUs; producer mask is unchanged");}
    cl::ShadowWorker<> worker(std::make_unique<cl::ShadowProcessor<>>(options,knot(0),nodes(),per_record?cl::ShadowCaptureMode::OrderedPerRecord:cl::ShadowCaptureMode::FixedWindow),worker_options);std::vector<double> admission_us;unsigned views=0,unavailable=0,previous_ready=0,previous_late=0;uint64_t max_age=0,max_producer_late_us=0;
    const auto start=std::chrono::steady_clock::now();const auto process_cpu_before=cl::deadline_probe::processCpuNanos();
    auto send=[&](const cl::ShadowEvent& e){const auto before=std::chrono::steady_clock::now();const auto host=timeAt(0)+uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(before-start).count());const auto outcome=worker.submit(e,host);
        admission_us.push_back(std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-before).count());
        check(outcome==server_shadow::Submission::Accepted||outcome==server_shadow::Submission::RetainedUnderPressure,"50Hz asynchronous producer stays within declared bounded capacity");};
    for(unsigned i=1;i<=steps;++i){std::this_thread::sleep_until(start+std::chrono::microseconds(20000*i));
        // Physical acquisition timing is not inferred here: these are declared
        // synthetic source timestamps, independent of the worker's age clock.
        const auto host=timeAt(0)+uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-start).count());
        max_producer_late_us=std::max(max_producer_late_us,host-timeAt(i));
        if(per_record||i%4==1)send(cl::shadowPlan(plan(i,per_record?1:4)));
        auto r=fixture.records[i-1];r.packet.arrival_us=host;
        send(cl::shadowPrediction(knot(i)));send(cl::shadowObservation(r));
        const auto view=worker.trySnapshot();if(view.computed){++views;max_age=std::max(max_age,view.age_us);check(!view.control_qualified&&!view.confidence_qualified,"async readers cannot authorize motion");}else ++unavailable;
        if(i>1){if(view.computed&&view.value.flow_sequence>=i-1)++previous_ready;else ++previous_late;}
    }
    workerAwait([&]{if(worker.statistics().pending_retry)worker.retryPending();const auto d=worker.statistics();return d.processed==d.admitted&&!d.in_flight;});
    const auto view=shadowRead(worker,steps);check(view.value.moment_merges>0,"asynchronous history actually retires and projects old alternatives");worker.requestStop();worker.join();
    const auto process_cpu_after=cl::deadline_probe::processCpuNanos();const bool cpu_supported=process_cpu_before>0&&process_cpu_after>=process_cpu_before;
    const double process_cpu_us=cpu_supported?double(process_cpu_after-process_cpu_before)*.001:0;
    std::sort(admission_us.begin(),admission_us.end());const auto d=worker.statistics();
    check(d.lost==0&&d.peak_queued<=16&&views>0,"asynchronous integration maintains bounded evidence continuity");
    if(per_record)check(d.publications==steps,"each complete predeclared record produces a distinct result, not one per four inputs");
    const bool timely=!previous_late&&!d.stale_completions&&!d.overloads&&!d.lost&&max_producer_late_us<20000;
    std::cout<<"{\"case\":\"shadow_worker_asynchronous_50hz\",\"per_record\":"<<(per_record?"true":"false")<<",\"steps\":"<<steps<<",\"elapsed_s\":"<<std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()<<",\"processed\":"<<d.processed<<",\"publications\":"<<d.publications<<",\"stale_completions\":"<<d.stale_completions<<",\"ready_polls\":"<<views<<",\"unavailable_polls\":"<<unavailable<<",\"peak_queued\":"<<d.peak_queued<<",\"overloads\":"<<d.overloads<<",\"lost\":"<<d.lost
        <<",\"previous_frame_ready_polls\":"<<previous_ready<<",\"previous_frame_late_polls\":"<<previous_late<<",\"timely_50hz_screen_passed\":"<<(timely?"true":"false")<<",\"affinity_cpu\":"<<d.affinity_cpu<<",\"affinity_applied\":"<<(d.affinity_applied?"true":"false")<<",\"producer_late_max_us\":"<<max_producer_late_us
        <<",\"workspace_reuse\":"<<(reuse_workspace?"true":"false")<<",\"process_cpu_supported\":"<<(cpu_supported?"true":"false")<<",\"process_cpu_us\":"<<process_cpu_us<<",\"process_cpu_per_frame_us\":"<<process_cpu_us/steps
        <<",\"admission_p99_us\":"<<admission_us[size_t(.99*(admission_us.size()-1))]<<",\"admission_max_us\":"<<admission_us.back()<<",\"max_published_age_us\":"<<max_age<<",\"max_processing_us\":"<<d.max_processing_us<<",\"qualified\":false}\n";
    if(pin_worker)check(d.affinity_applied&&timely,"isolated longer stream must meet every next-frame poll and producer timing budget; no relabelled timing success");
    mixed=false;maneuver=false;cadence_us=10000;
}
void shadowCadenceAudit(){mixed=false;maneuver=true;cadence_us=20000;
    for(unsigned profile=0;profile<3;++profile){mixed=profile==1;const auto fixture=streamingFixture(128,950000+profile,profile);
        cl::ConditionalTrajectory reference(approximateSettings());check(reference.start(knot(0),nodes()),"capture-boundary oracle start");
        cl::ShadowProcessor<> candidate(approximateSettings(),knot(0),nodes(),cl::ShadowCaptureMode::OrderedPerRecord);unsigned available=0,stale=0;
        for(unsigned i=1;i<=128;++i){if(i%4==1)check(reference.beginWindow(plan(i)),"four-record mathematical reference schedule");
            const auto declared=candidate.process(cl::shadowPlan(plan(i,1)),timeAt(i),{});check(declared.accepted&&!declared.computed,"one record is declared before its value is observed");
            check(reference.predict(knot(i)),"capture-boundary oracle prediction");const auto prediction=candidate.process(cl::shadowPrediction(knot(i)),timeAt(i),{});
            check(prediction.accepted&&!prediction.computed,"an unfulfilled declaration cannot be called a completed transaction");
            check(reference.update(fixture.records[i-1],timeAt(i)),"four-record oracle raw or qualified missing record");
            const auto result=candidate.process(cl::shadowObservation(fixture.records[i-1]),timeAt(i),{});check(result.accepted,"per-record update preserves source and evidence contracts");
            const auto& recent=reference.audit().recent_raw_sequences;const bool eligible=!recent.empty()&&timeAt(i)-timeAt(unsigned(recent.back()))<=50000;
            check(result.computed==eligible,"only original raw freshness controls per-record availability");
            if(result.computed){++available;compareShadow(result.value,reference,i);check(result.value.flow_sequence==recent.back()&&result.last_evidence_us==timeAt(unsigned(recent.back())),"missing transactions preserve last genuine raw provenance");}
            else ++stale;
        }
        check(profile==2?stale>0:available==128,"nominal captures publish every record; long missingness honestly withholds");
        const auto duplicate=candidate.process(cl::shadowObservation(fixture.records.back()),timeAt(128),{});
        check(duplicate.accepted&&duplicate.computed&&duplicate.value.factor_applications==reference.diagnostics().factor_applications,"duplicate cache remains idempotent after many ring wraps");
        check(!candidate.process(cl::shadowObservation(fixture.records.front()),timeAt(128),{}).accepted,"expired transaction identity cannot reenter through the duplicate cache");
        std::cout<<"{\"case\":\"shadow_worker_capture_cadence\",\"profile\":"<<profile<<",\"steps\":128,\"computed\":"<<available<<",\"withheld\":"<<stale<<",\"qualified\":false}\n";
    }
    mixed=false;
    for(const auto order:std::array<std::array<unsigned,4>,3>{{{1,2,3,4},{4,3,2,1},{2,4,1,3}}}){
        cl::ConditionalTrajectory reference(approximateSettings(8));check(reference.start(knot(0),nodes())&&reference.beginWindow(plan(1)),"delayed transaction oracle start");
        cl::ShadowProcessor<> candidate(approximateSettings(8),knot(0),nodes(),cl::ShadowCaptureMode::OrderedPerRecord);
        for(unsigned i=1;i<=4;++i){check(candidate.process(cl::shadowPlan(plan(i,1)),timeAt(i),{}).accepted,"bounded declarations survive later transactions");
            check(reference.predict(knot(i))&&candidate.process(cl::shadowPrediction(knot(i)),timeAt(i),{}).accepted,"delayed transaction gyro history retained");}
        for(unsigned i=1;i<=4;++i)check(reference.update(record(i,4),timeAt(4)),"canonical delayed dense replay reference");
        cl::ShadowWorker<>::Processed result;for(size_t at=0;at<order.size();++at){result=candidate.process(cl::shadowObservation(record(order[at],4)),timeAt(4),{});
            check(result.accepted&&result.computed==(at+1==order.size()),"later raw data cannot publish through a missing declared prefix");}
        compareShadow(result.value,reference,4,8);const auto applications=result.value.factor_applications;
        result=candidate.process(cl::shadowObservation(record(order.front(),4)),timeAt(4),{});
        check(result.accepted&&result.computed&&result.value.factor_applications==applications,"cross-transaction duplicate cannot reapply evidence");
        auto altered=record(order.front(),4);altered.packet.mean_rate[0]+=.1;
        check(!candidate.process(cl::shadowObservation(altered),timeAt(4),{}).accepted,"altered committed identity rejected across transactions");
    }
    for(unsigned mutation=0;mutation<6;++mutation){cl::ShadowProcessor<> candidate(approximateSettings(),knot(0),nodes(),cl::ShadowCaptureMode::OrderedPerRecord);
        check(candidate.process(cl::shadowPlan(plan(1,1)),timeAt(1),{}).accepted&&candidate.process(cl::shadowPrediction(knot(1)),timeAt(1),{}).accepted,"negative capture case initialization");
        auto r=record(1,1);if(mutation==0)r.packet.arrival_us=timeAt(1)+1;
        if(mutation==1)r.packet.independent_camera_noise=false;
        if(mutation==2){r.evidence=cl::Evidence::ExogenousMissing;r.exogenous_missing_qualified=false;}
        if(mutation==3)r.evidence=cl::Evidence::GateOnlyCensored;
        if(mutation==4)r.packet.sequence=2;
        if(mutation==5)r.packet.calibration_revision=8;
        check(!candidate.process(cl::shadowObservation(r),timeAt(1),{}).accepted,"invalid held input rejected at receipt, not repaired by later data");
    }
    {cl::ShadowProcessor<> candidate(approximateSettings(12),knot(0),nodes(),cl::ShadowCaptureMode::OrderedPerRecord);
        for(unsigned i=1;i<=8;++i)check(candidate.process(cl::shadowPlan(plan(i,1)),timeAt(0),{}).accepted,"eight outstanding declarations remain bounded");
        check(!candidate.process(cl::shadowPlan(plan(9,1)),timeAt(0),{}).accepted,"ninth unresolved declaration cannot overwrite missing evidence");}
    {ShadowClock clock;cl::ShadowWorker<> worker(std::make_unique<cl::ShadowProcessor<>>(approximateSettings(),knot(0),nodes(),cl::ShadowCaptureMode::OrderedPerRecord),clock.settings());
        shadowSend(worker,cl::shadowPlan(plan(1,1)),timeAt(0));
        for(unsigned i=1;i<=5;++i)shadowSend(worker,cl::shadowPrediction(knot(i)),timeAt(i));
        check(worker.submit(cl::shadowObservation(record(1,5)),timeAt(5))==server_shadow::Submission::Accepted,"expired head reaches worker validation");
        workerAwait([&]{return worker.statistics().terminal==server_shadow::WorkerReason::SourceFault;});worker.join();
        check(!worker.trySnapshot().computed,"retention overflow fails closed instead of discarding an inconvenient early exposure");}
    mixed=false;maneuver=false;cadence_us=10000;
}
void shadowOutage(){mixed=false;maneuver=true;cadence_us=20000;constexpr unsigned steps=1024;auto fixture=streamingFixture(steps,960001,2);
    for(unsigned i=80;i<=720;++i){fixture.records[i-1].evidence=cl::Evidence::ExogenousMissing;fixture.records[i-1].exogenous_missing_qualified=true;}
    ShadowClock clock;cl::ConditionalTrajectory reference(approximateSettings());check(reference.start(knot(0),nodes()),"long outage reference starts once");
    cl::ShadowWorker<> worker(std::make_unique<cl::ShadowProcessor<>>(approximateSettings(),knot(0),nodes(),cl::ShadowCaptureMode::OrderedPerRecord),clock.settings());
    unsigned withheld=0,recovered=0;uint64_t last_raw=0;
    for(unsigned i=1;i<=steps;++i){clock.value=timeAt(i);const auto capture=plan(i,1);check(reference.beginWindow(capture),"long outage remains explicitly declared, not inferred from dropped transport");shadowSend(worker,cl::shadowPlan(capture),timeAt(i));
        check(reference.predict(knot(i)),"gyro continues through long flow outage");shadowSend(worker,cl::shadowPrediction(knot(i)),timeAt(i));
        const auto& r=fixture.records[i-1];check(reference.update(r,timeAt(i)),"long outage oracle preserves folded motion and nuisance history");shadowSend(worker,cl::shadowObservation(r),timeAt(i));
        if(r.evidence==cl::Evidence::RawRetained)last_raw=i;
        const bool fresh=last_raw&&timeAt(i)-timeAt(unsigned(last_raw))<=50000;
        if(fresh){const auto view=shadowRead(worker,i,last_raw);check(view.source_time_us==timeAt(unsigned(last_raw)),"long outage cannot fabricate an evidence time");
            if(i%16==0||i==721)compareShadow(view.value,reference,i);
            if(i>720)++recovered;
        }else{const auto view=worker.trySnapshot();check(!view.computed&&view.reason==server_shadow::WorkerReason::Stale,"long flow absence expires observation without a prior reset");++withheld;}
    }
    check(withheld>600&&recovered>250,"outage lasts far beyond retained clone history and later real evidence recovers");
    check(reference.diagnostics().folded>200&&reference.diagnostics().moment_merges>0,"long-outage audit exercises retirement and persistent approximate history");
    worker.requestStop();worker.join();const auto stats=worker.statistics();check(stats.processed==3*steps&&stats.lost==0&&stats.terminal==server_shadow::WorkerReason::NoEstimate,"all explicit outage records accounted without session restart");
    // A gyro gap is different: no unobserved acceleration/rotation interval is
    // invented. An independently justified reacquisition contract is required.
    {ShadowClock gap_clock;cl::ShadowWorker<> gap_worker(std::make_unique<cl::ShadowProcessor<>>(approximateSettings(),knot(0),nodes(),cl::ShadowCaptureMode::OrderedPerRecord),gap_clock.settings());
        shadowSend(gap_worker,cl::shadowPlan(plan(1,1)),timeAt(1));shadowSend(gap_worker,cl::shadowPrediction(knot(1)),timeAt(1));shadowSend(gap_worker,cl::shadowObservation(record(1,1)),timeAt(1));shadowRead(gap_worker,1,1);
        check(gap_worker.submit(cl::shadowPrediction(knot(4)),timeAt(4))==server_shadow::Submission::Accepted,"missing gyro interval reaches model validation");
        workerAwait([&]{return gap_worker.statistics().terminal==server_shadow::WorkerReason::SourceFault;});gap_worker.join();
        check(!gap_worker.trySnapshot().computed,"gyro outage cannot silently restore a fresh pose using later flow");}
    std::cout<<"{\"case\":\"shadow_worker_long_outage\",\"steps\":"<<steps<<",\"declared_blind_records\":641,\"blind_interval_s\":12.82,\"withheld\":"<<withheld<<",\"recovered_fresh_records\":"<<recovered<<",\"processed\":"<<stats.processed<<",\"lost\":0,\"nuisance_restart\":false,\"qualified\":false}\n";
    mixed=false;maneuver=false;cadence_us=10000;
}
struct WorkPermits {
    std::mutex mutex;std::condition_variable_any cv;size_t permits{};
    bool take(std::stop_token stop){std::unique_lock lock(mutex);cv.wait(lock,stop,[this]{return permits>0;});if(stop.stop_requested())return false;--permits;return true;}
    void give(size_t n=1){{std::lock_guard lock(mutex);permits+=n;}cv.notify_all();}
};
class ThrottledShadowProcessor final:public cl::ShadowWorker<8>::Processor {
    cl::ShadowProcessor<8> inner_;WorkPermits& permits_;
public:
    explicit ThrottledShadowProcessor(WorkPermits& permits):inner_(approximateSettings(),knot(0),nodes(),cl::ShadowCaptureMode::OrderedPerRecord),permits_(permits){}
    cl::ShadowWorker<8>::Processed process(const cl::ShadowEvent& e,uint64_t host,std::stop_token stop)override{
        if(!permits_.take(stop))return {};
        return inner_.process(e,host,stop);
    }
};
void shadowSustainedPressure(){mixed=false;maneuver=true;cadence_us=20000;ShadowClock clock;WorkPermits permits;
    const auto fixture=streamingFixture(257,970001);cl::ConditionalTrajectory reference(approximateSettings());check(reference.start(knot(0),nodes()),"sustained-pressure oracle starts once");
    cl::ShadowWorker<8> worker(std::make_unique<ThrottledShadowProcessor>(permits),clock.settings());
    auto enqueue=[&](const cl::ShadowEvent& event,uint64_t host){const auto result=worker.submit(event,host);
        check(result==server_shadow::Submission::Accepted||result==server_shadow::Submission::RetainedUnderPressure,"backpressured producer retains every offered event");
        if(result==server_shadow::Submission::RetainedUnderPressure){clock.value.fetch_add(60000);permits.give();workerAwait([&]{return worker.retryPending();});
            check(!worker.trySnapshot().computed,"continuous pressure cannot publish through its monotone input fence");}};
    for(unsigned i=1;i<=256;++i){const auto capture=plan(i,1);check(reference.beginWindow(capture),"pressure oracle one-record declaration");enqueue(cl::shadowPlan(capture),timeAt(i));
        check(reference.predict(knot(i)),"pressure oracle prediction");enqueue(cl::shadowPrediction(knot(i)),timeAt(i));
        check(reference.update(fixture.records[i-1],timeAt(i)),"pressure oracle original raw record");enqueue(cl::shadowObservation(fixture.records[i-1]),timeAt(i));}
    clock.value.fetch_add(60000);permits.give(1024);workerAwait([&]{const auto d=worker.statistics();return d.admitted==d.processed&&!d.in_flight;});
    check(worker.trySnapshot().reason==server_shadow::WorkerReason::Stale,"draining a delayed backlog does not renew its original admission times");
    const auto capture=plan(257,1);check(reference.beginWindow(capture),"fresh post-pressure declaration");shadowSend(worker,cl::shadowPlan(capture),timeAt(257));
    check(reference.predict(knot(257)),"fresh post-pressure prediction");shadowSend(worker,cl::shadowPrediction(knot(257)),timeAt(257));
    check(reference.update(fixture.records[256],timeAt(257)),"fresh post-pressure raw record");shadowSend(worker,cl::shadowObservation(fixture.records[256]),timeAt(257));
    compareShadow(shadowRead(worker,257,257).value,reference,257);worker.requestStop();worker.join();const auto stats=worker.statistics();
    check(stats.overloads>100&&stats.retries==stats.overloads&&stats.lost==0&&stats.processed==771&&stats.peak_queued==8&&stats.stale_completions>0,"sustained pressure stays bounded, all exact retries counted, learned history intact");
    std::cout<<"{\"case\":\"shadow_worker_sustained_pressure\",\"steps\":257,\"processed\":"<<stats.processed<<",\"peak_queued\":"<<stats.peak_queued<<",\"overloads\":"<<stats.overloads<<",\"exact_retries\":"<<stats.retries<<",\"stale_completions\":"<<stats.stale_completions<<",\"lost\":0,\"nuisance_restart\":false,\"qualified\":false}\n";
    mixed=false;maneuver=false;cadence_us=10000;
}
void compareCache(const cl::ConditionalTrajectory& fast,const cl::ConditionalTrajectory& reference,double& mean_error,double& covariance_error,double& weight_error,double& log_weight_error){
    const auto& a=fast.audit();const auto& b=reference.audit();check(a.knots.size()==b.knots.size()&&a.components.size()==b.components.size()&&a.recent_raw_sequences==b.recent_raw_sequences,"cache preserves clone/regime/node identities");
    for(size_t i=0;i<a.components.size();++i){const auto& x=a.components[i];const auto& y=b.components[i];
        check(x.node==y.node&&x.gain==y.gain&&x.recent_faults==y.recent_faults&&x.window_faults==y.window_faults&&x.mean.size()==y.mean.size(),"cache cannot choose another fault history");
        check(std::isfinite(x.log_weight)&&std::isfinite(y.log_weight),"finite cached/reference log weights");
        log_weight_error=std::max(log_weight_error,std::abs(x.log_weight-y.log_weight));
        weight_error=std::max(weight_error,std::abs(std::exp(x.log_weight)-std::exp(y.log_weight)));
        for(size_t j=0;j<x.mean.size();++j){check(std::isfinite(x.mean[j])&&std::isfinite(y.mean[j]),"finite cached/reference clone means");mean_error=std::max(mean_error,std::abs(x.mean[j]-y.mean[j]));}
        for(size_t j=0;j<x.covariance.values.size();++j){check(std::isfinite(x.covariance.values[j])&&std::isfinite(y.covariance.values[j]),"finite cached/reference full covariance");covariance_error=std::max(covariance_error,std::abs(x.covariance.values[j]-y.covariance.values[j]));}
    }
    if(!(mean_error<1e-8&&covariance_error<1e-9&&weight_error<1e-8))std::cerr<<std::setprecision(15)<<"cache errors mean="<<mean_error<<" covariance="<<covariance_error<<" probability="<<weight_error<<" log_weight="<<log_weight_error<<" at source="<<a.knots.back().input.acquisition_us<<'\n';
    check(std::isfinite(mean_error)&&std::isfinite(covariance_error)&&std::isfinite(weight_error)&&mean_error<1e-8&&covariance_error<1e-9&&weight_error<1e-8,"chronological cache stays within existing cached-prediction oracle tolerances");
    near(a.log_evidence,b.log_evidence,1e-8,"cache preserves approximate log evidence within numerical tolerance, not an evidence certificate");
    const auto& ac=fast.canonicalAnchorAudit().components;const auto& bc=reference.canonicalAnchorAudit().components;check(ac.size()==bc.size(),"cache retains canonical anchor cardinality");
    for(size_t i=0;i<ac.size();++i)check(ac[i].log_weight==bc[i].log_weight&&ac[i].mean==bc[i].mean&&ac[i].covariance.values==bc[i].covariance.values,"canonical anchor stays bitwise identical despite live-cache arithmetic");
}
void chronologicalCacheAudit(){mixed=false;maneuver=true;cadence_us=20000;double mean_error=0,covariance_error=0,weight_error=0,log_weight_error=0;uint64_t saved=0,cached=0;
    constexpr unsigned steps=1024;size_t maximum_chain=0;
    for(unsigned profile=0;profile<3;++profile){mixed=profile==1;const auto fixture=streamingFixture(steps,980000+profile,profile);
        auto slow_options=approximateSettings(),fast_options=slow_options;fast_options.cache_chronological_updates=true;
        cl::ConditionalTrajectory reference(slow_options),fast(fast_options);check(reference.start(knot(0),nodes())&&fast.start(knot(0),nodes()),"chronological cache starts from identical declared priors");
        size_t chain=0;uint64_t previous_cached=0,previous_canonical=0;
        const bool per_record=profile!=0;
        for(unsigned i=1;i<=steps;++i){if(per_record||i%4==1)check(reference.beginWindow(plan(i,per_record?1:4))&&fast.beginWindow(plan(i,per_record?1:4)),"cache respects immutable fixed-window or per-record capture boundary");
            check(reference.predict(knot(i))&&fast.predict(knot(i)),"cached/reference prediction pair");
            check(reference.update(fixture.records[i-1],timeAt(i))&&fast.update(fixture.records[i-1],timeAt(i)),"cached/reference raw/missing pair");compareCache(fast,reference,mean_error,covariance_error,weight_error,log_weight_error);
            const auto& work=fast.diagnostics();if(work.cached_updates>previous_cached)++chain;
            else if(work.canonical_updates>previous_canonical){chain=0;const auto& x=fast.audit().components;const auto& y=reference.audit().components;
                for(size_t j=0;j<x.size();++j)check(x[j].log_weight==y[j].log_weight&&x[j].mean==y[j].mean&&x[j].covariance.values==y[j].covariance.values,"bounded-chain checkpoint restores bitwise canonical arithmetic without resetting history");}
            maximum_chain=std::max(maximum_chain,chain);check(chain<=fast_options.recent_fault_slots,"cache chain cannot outlive the existing recent-fault lag");previous_cached=work.cached_updates;previous_canonical=work.canonical_updates;
            const auto p=fast.posterior(timeAt(i));check(p.computed==reference.posterior(timeAt(i)).computed&&!p.confidence_qualified&&!p.control_qualified,"cache changes no availability or authority decision");
        }
        check(fast.diagnostics().factor_applications<reference.diagnostics().factor_applications&&fast.diagnostics().cached_updates>fast.diagnostics().accepted/2,"cache eliminates actual repeated factor work rather than relabeling counters");
        saved+=reference.diagnostics().factor_applications-fast.diagnostics().factor_applications;cached+=fast.diagnostics().cached_updates;
    }
    mixed=false;const auto records=historyRecords(8,763041);std::array<unsigned,4> order{4,5,6,7};unsigned permutations=0;
    do{auto options=approximateSettings(8),slow=options;options.cache_chronological_updates=true;cl::ConditionalTrajectory fast(options),reference(slow);
        check(fast.start(knot(0),nodes())&&reference.start(knot(0),nodes())&&fast.beginWindow(plan(1))&&reference.beginWindow(plan(1)),"cache late-window setup");
        for(unsigned i=1;i<=4;++i)check(fast.predict(knot(i))&&reference.predict(knot(i))&&fast.update(records[i-1],timeAt(i))&&reference.update(records[i-1],timeAt(i)),"warm cache before delayed geometry");
        check(fast.beginWindow(plan(5))&&reference.beginWindow(plan(5)),"delayed cache next fixed capture");
        for(unsigned i=5;i<=8;++i)check(fast.predict(knot(i))&&reference.predict(knot(i)),"future geometry before delayed raw values");
        for(unsigned j:order){auto r=records[j];r.packet.arrival_us=timeAt(8);check(fast.update(r,timeAt(8))&&reference.update(r,timeAt(8)),"late raw uses canonical path");}
        const auto& x=fast.audit().components;const auto& y=reference.audit().components;check(x.size()==y.size(),"canonical delayed cardinality");
        for(size_t i=0;i<x.size();++i)check(x[i].log_weight==y[i].log_weight&&x[i].mean==y[i].mean&&x[i].covariance.values==y[i].covariance.values,"all delayed-window permutations recover bitwise canonical state after projection");
        const auto applications=fast.diagnostics().factor_applications;check(fast.update(records[7],timeAt(8))&&fast.diagnostics().factor_applications==applications,"duplicate never reuses cache as another likelihood");++permutations;
    }while(std::next_permutation(order.begin(),order.end()));
    {auto slow=settings(4),options=slow;options.cache_chronological_updates=true;cl::ConditionalTrajectory reference(slow),fast(options);check(reference.start(knot(0),nodes())&&fast.start(knot(0),nodes()),"strict modes ignore approximate cache");
        for(unsigned i=1;i<=12;++i){if(i%4==1)check(reference.beginWindow(plan(i))&&fast.beginWindow(plan(i)),"strict cache schedule");check(reference.predict(knot(i))&&fast.predict(knot(i))&&reference.update(record(i,i),timeAt(i))&&fast.update(record(i,i),timeAt(i)),"strict update pair");}
        check(fast.diagnostics().cached_updates==0&&fast.diagnostics().factor_applications==reference.diagnostics().factor_applications,"cache cannot leak into exact/certified equation paths");}
    std::cout<<"{\"case\":\"chronological_cache_audit\",\"steps_per_profile\":"<<steps<<",\"profiles\":3,\"per_record_profiles\":2,\"maximum_cached_chain\":"<<maximum_chain<<",\"max_full_clone_mean_error\":"<<mean_error<<",\"max_full_clone_covariance_error\":"<<covariance_error<<",\"max_component_probability_error\":"<<weight_error<<",\"max_log_weight_error\":"<<log_weight_error<<",\"saved_factor_applications\":"<<saved<<",\"cached_updates\":"<<cached<<",\"canonical_delayed_permutations\":"<<permutations<<",\"qualified\":false}\n";
    mixed=false;maneuver=false;cadence_us=10000;
}
void workspaceStateEqual(const cl::TrajectoryState& a,const cl::TrajectoryState& b){
    check(a.knots.size()==b.knots.size()&&a.recent_raw_sequences==b.recent_raw_sequences&&a.log_evidence==b.log_evidence&&
          a.log_error_odds==b.log_error_odds&&a.moment_merges==b.moment_merges&&a.pruned_components==b.pruned_components&&a.components.size()==b.components.size(),"workspace keeps canonical state/evidence identities");
    for(size_t i=0;i<a.components.size();++i){const auto& x=a.components[i];const auto& y=b.components[i];
        check(x.node==y.node&&x.gain==y.gain&&x.window_faults==y.window_faults&&x.recent_faults==y.recent_faults&&x.log_weight==y.log_weight&&
              x.mean==y.mean&&x.covariance.n==y.covariance.n&&x.covariance.values==y.covariance.values,"workspace full Gaussian and probability arithmetic is bitwise identical to allocating oracle");}
}
struct SessionAudit {std::optional<cl::ConditionalTrajectory> model;};
class SessionProcessor final:public server_shadow::ReplayableObservationProcessor<cl::ShadowEvent,cl::ShadowPayload,2> {
    cl::ShadowProcessor<2> inner_;ShadowGate* gate_{};SessionAudit* audit_{};
public:
    SessionProcessor(cl::TrajectorySettings options,ShadowGate* gate,SessionAudit* audit)
        :inner_(options,knot(0),nodes(),cl::ShadowCaptureMode::OrderedPerRecord),gate_(gate),audit_(audit){}
    std::unique_ptr<server_shadow::ReplayableObservationProcessor<cl::ShadowEvent,cl::ShadowPayload,2>> cloneCheckpoint()const override{
        if(audit_)audit_->model=inner_.modelAudit();
        return std::make_unique<SessionProcessor>(*this);
    }
    cl::ShadowWorker<2>::Processed process(const cl::ShadowEvent& event,uint64_t host,std::stop_token stop)override{
        if(gate_&&event.kind==cl::ShadowEvent::Kind::Prediction&&event.knot.sequence==knot(9).sequence&&!gate_->entered.load()){
            std::unique_lock lock(gate_->mutex);gate_->entered=true;gate_->cv.wait(lock,stop,[this]{return gate_->release;});}
        return inner_.process(event,host,stop);
    }
};
void shadowSessionRecovery(){mixed=false;maneuver=true;cadence_us=20000;ShadowClock clock;ShadowGate gate;SessionAudit audit;
    using Session=server_shadow::ObservationSession<cl::ShadowEvent,cl::ShadowPayload,64,2>;
    server_shadow::SessionSettings config;config.enabled=true;config.source=server_shadow::SessionSource::QualifiedReplay;config.manifest_id=970001;config.worker=clock.settings();
    auto options=approximateSettings();options.cache_chronological_updates=true;
    Session session(config,std::make_unique<SessionProcessor>(options,&gate,&audit));
    const auto data=streamingFixture(64,970001);cl::ConditionalTrajectory reference(options);check(reference.start(knot(0),nodes()),"session replay oracle start");
    auto send=[&](const cl::ShadowEvent& event,uint64_t host){const auto before=session.snapshotHealth().processed;
        check(session.submit(event,host)==server_shadow::Submission::Accepted,"session input accepted without hidden dropping");
        workerAwait([&]{return session.snapshotHealth().processed>before;});};
    auto compare_checkpoint=[&]{workerAwait([&]{return session.checkpoint()==server_shadow::CheckpointResult::Advanced;});
        check(audit.model.has_value(),"checkpoint exports complete owned model for audit");workspaceStateEqual(audit.model->audit(),reference.audit());
        workspaceStateEqual(audit.model->canonicalAnchorAudit(),reference.canonicalAnchorAudit());
        check(!session.trySnapshot().computed,"checkpoint cannot renew raw publication");};
    for(unsigned i=1;i<=64;++i){
        check(reference.beginWindow(plan(i,1))&&reference.predict(knot(i))&&reference.update(data.records[i-1],timeAt(i)),"session reference continuous learned state");
        if(i==9){
            send(cl::shadowPlan(plan(9,1)),timeAt(9));
            check(session.submit(cl::shadowPrediction(knot(9)),timeAt(9))==server_shadow::Submission::Accepted,"block real prediction at recovery boundary");workerAwait([&]{return gate.entered.load();});
            check(session.submit(cl::shadowObservation(data.records[8]),timeAt(9))==server_shadow::Submission::Accepted,"retained raw9");
            check(session.submit(cl::shadowPlan(plan(10,1)),timeAt(10))==server_shadow::Submission::Accepted,"retained plan10");
            check(session.submit(cl::shadowPrediction(knot(10)),timeAt(10))==server_shadow::Submission::RetainedUnderPressure,"retained prediction overflow");
            check(session.submit(cl::shadowObservation(data.records[9]),timeAt(10))==server_shadow::Submission::InputLost,"raw10 worker loss retained by separate journal");
            check(reference.beginWindow(plan(10,1))&&reference.predict(knot(10))&&reference.update(data.records[9],timeAt(10)),"reference includes every recovery event");
            check(session.recover()==server_shadow::RecoveryResult::Recovered&&!session.trySnapshot().computed,"real model exact replay recovers without publishing retimestamped results");
            check(session.snapshotHealth().history_complete&&session.snapshotHealth().recoveries==1,"numerical recovery has explicit complete-history provenance");
            compare_checkpoint();++i;continue;
        }
        send(cl::shadowPlan(plan(i,1)),timeAt(i));
        if(i==31){workerAwait([&]{return session.checkpoint()==server_shadow::CheckpointResult::Advanced;});
            check(!session.trySnapshot().computed,"checkpoint preserves an outstanding declared capture without manufacturing completion");}
        send(cl::shadowPrediction(knot(i)),timeAt(i));send(cl::shadowObservation(data.records[i-1]),timeAt(i));
        cl::ShadowWorker<2>::View view;workerAwait([&]{view=session.trySnapshot();return view.computed&&view.value.flow_sequence==i;});compareShadow(view.value,reference,i);
        if(i%8==0){compare_checkpoint();
            if(i==16){send(cl::shadowObservation(data.records[i-1]),timeAt(i));
                workerAwait([&]{view=session.trySnapshot();return view.computed;});compareShadow(view.value,reference,i);
                check(view.value.factor_applications==reference.diagnostics().factor_applications,"checkpoint retains committed duplicate identity cache");}}
    }
    const auto health=session.snapshotHealth();check(health.recoveries==1&&health.lost==1&&health.journal_size==0&&health.checkpoints==10,"numerical replay and checkpoint accounting");
    {Session bad(config,std::make_unique<SessionProcessor>(options,nullptr,nullptr));auto gap=knot(1);gap.acquisition_us+=100000;
        check(bad.submit(cl::shadowPrediction(gap),gap.acquisition_us)==server_shadow::Submission::Accepted,"unknown gyro is admitted, not fabricated");
        workerAwait([&]{return bad.snapshotHealth().state==server_shadow::SessionState::Faulted;});
        check(bad.recover()==server_shadow::RecoveryResult::Rejected&&!bad.trySnapshot().computed,"replay cannot invent missing gyro history or restart calibration prior");}
    std::cout<<"{\"case\":\"shadow_session_recovery\",\"steps\":64,\"recoveries\":"<<health.recoveries<<",\"checkpoints\":"<<health.checkpoints
        <<",\"full_state_and_anchor_exact\":true,\"unknown_gyro_recovery_rejected\":true,\"qualified\":false}\n";
    mixed=false;maneuver=false;cadence_us=10000;
}
void workspaceAudit(){mixed=false;maneuver=true;cadence_us=20000;size_t peak_bytes=0;uint64_t projections=0;
    // Independent allocating Gaussian kernel remains unchanged; compare full
    // outputs, not just marginal pose or whether a deadline happened to pass.
    std::mt19937 rng(1001001);std::uniform_real_distribution<double> uniform(-.2,.2);
    for(size_t n:{4u,6u,18u,34u,102u})for(unsigned trial=0;trial<8;++trial){
        std::vector<double> mean(n),lower(n*n);for(double& v:mean)v=uniform(rng);for(double& v:lower)v=uniform(rng);
        cl::TrajectorySquare p(n);for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j){double value=i==j?.1:0;for(size_t k=0;k<n;++k)value+=lower[i*n+k]*lower[j*n+k];p[i][j]=p[j][i]=value;}
        std::array<std::vector<double>,2> h{std::vector<double>(n),std::vector<double>(n)};for(auto& row:h)for(double& v:row)v=uniform(rng);
        std::vector<cl::Pair> ph(n),gain(n);for(size_t i=0;i<n;++i)for(size_t a=0;a<2;++a){double value=0;for(size_t j=0;j<n;++j)value+=p[i][j]*h[a][j];ph[i][a]=value;}
        auto old_mean=mean;auto old_p=p;std::vector<double> next_mean(n);cl::TrajectorySquare next(n);Noise noise{{{.01,.002},{.002,.02}}};
        const auto old=cl::conditionGaussian(old_mean,old_p,h,{.1,-.2},noise,n);
        const auto fast=cl::conditionGaussianPrepared(mean,p,h,{.1,-.2},noise,n,ph,gain,next_mean,next);
        check(old.valid&&fast.valid&&old.log_likelihood==fast.log_likelihood&&old.nis==fast.nis&&old_mean==next_mean&&old_p.values==next.values,"prepared Joseph kernel exactly matches allocating independent kernel across dimensions");
        for(unsigned fault=0;fault<3;++fault){auto bad=noise;if(fault==0)bad[0][0]=NAN;if(fault==1)bad[1][1]=INFINITY;if(fault==2){bad[0][0]=-1000;bad[1][1]=-1000;}
            auto m=mean;auto covariance=p;const auto reference=cl::conditionGaussian(m,covariance,h,{.1,-.2},bad,n);
            const auto candidate=cl::conditionGaussianPrepared(mean,p,h,{.1,-.2},bad,n,ph,gain,next_mean,next);
            check(!reference.valid&&!candidate.valid,"prepared kernel preserves invalid innovation/noise rejection");}
        check(!cl::conditionGaussianPrepared(mean,p,h,{.1,-.2},noise,n,ph,gain,mean,p).valid,"prepared output cannot alias immutable parent Gaussian");
    }
    for(unsigned fault=0;fault<7;++fault){cl::TrajectorySquare p(4);p[3][3]=1;p[1][1]=.5;bool expected=true;
        if(fault==1){p[0][0]=-1e-6;expected=false;}if(fault==2){p[0][1]=NAN;expected=false;}
        if(fault==3){p[0][1]=1e-8;expected=false;}if(fault==4){p[0][0]=INFINITY;expected=false;}
        if(fault==5){p[0][0]=p[1][1]=1;p[0][1]=p[1][0]=2;expected=false;}if(fault==6)p[0][0]=-1e-13;
        auto scratch=p;check(detail::covariancePsd(p,4)==expected&&detail::covariancePsdInPlace(scratch,4)==expected,"scratch PSD audit preserves finite/symmetry/pivot/indefinite and epsilon decisions");}
    constexpr unsigned steps=256;
    for(unsigned profile=0;profile<3;++profile){mixed=profile==1;const auto fixture=streamingFixture(steps,1002000+profile,profile);
        auto fast_options=approximateSettings(profile==1?8:4);fast_options.cache_chronological_updates=true;auto old_options=fast_options;old_options.reuse_approximate_workspace=false;
        cl::ConditionalTrajectory fast(fast_options),reference(old_options);check(fast.start(knot(0),nodes())&&reference.start(knot(0),nodes()),"workspace oracle initialization");size_t warm_bytes=0;
        for(unsigned i=1;i<=steps;++i){if(profile||i%4==1)check(fast.beginWindow(plan(i,profile?1:4))&&reference.beginWindow(plan(i,profile?1:4)),"workspace oracle fixed and per-record declarations");
            check(fast.predict(knot(i))&&reference.predict(knot(i)),"workspace oracle propagation");
            workspaceStateEqual(fast.audit(),reference.audit());workspaceStateEqual(fast.canonicalAnchorAudit(),reference.canonicalAnchorAudit());
            check(fast.update(fixture.records[i-1],timeAt(i))&&reference.update(fixture.records[i-1],timeAt(i)),"workspace oracle raw/missing evidence");
            workspaceStateEqual(fast.audit(),reference.audit());workspaceStateEqual(fast.canonicalAnchorAudit(),reference.canonicalAnchorAudit());
            check(fast.posterior(timeAt(i)).computed==reference.posterior(timeAt(i)).computed,"workspace changes no freshness availability");
            const auto bytes=fast.workspaceStorageBytes();peak_bytes=std::max(peak_bytes,bytes);if(i==128)warm_bytes=bytes;
            if(i>128){if(bytes>warm_bytes)std::cerr<<"workspace capacity profile="<<profile<<" step="<<i<<" warm_bytes="<<warm_bytes<<" bytes="<<bytes<<'\n';check(bytes<=warm_bytes,"workspace capacity does not grow after all bounded shapes have warmed");}
            check(reference.workspaceStorageBytes()==0,"allocating comparison path and strict paths cannot use hidden scratch");
        }
        projections+=fast.diagnostics().shared_gaussian_projections;
        const size_t bound_dimension=4*(2*fast_options.maximum_knots+1)+2;
        check(fast.workspaceStorageBytes()<8*fast_options.maximum_components*(bound_dimension*bound_dimension+bound_dimension)*sizeof(double),"retained numeric workspace stays inside conservative existing model-dimension/component bound");
        std::cout<<"{\"case\":\"workspace_storage\",\"profile\":"<<profile<<",\"maximum_knots\":"<<fast_options.maximum_knots<<",\"numeric_workspace_capacity_bytes\":"<<fast.workspaceStorageBytes()<<",\"capacity_stable_after_step\":128,\"qualified\":false}\n";
    }
    mixed=false;const auto records=historyRecords(8,763041);std::array<unsigned,4> order{4,5,6,7};unsigned permutations=0;
    do{auto options=approximateSettings(8);options.cache_chronological_updates=true;auto old=options;old.reuse_approximate_workspace=false;
        cl::ConditionalTrajectory fast(options),reference(old);check(fast.start(knot(0),nodes())&&reference.start(knot(0),nodes())&&fast.beginWindow(plan(1))&&reference.beginWindow(plan(1)),"workspace delayed replay setup");
        for(unsigned i=1;i<=4;++i)check(fast.predict(knot(i))&&reference.predict(knot(i))&&fast.update(records[i-1],timeAt(i))&&reference.update(records[i-1],timeAt(i)),"workspace warm delayed oracle");
        check(fast.beginWindow(plan(5))&&reference.beginWindow(plan(5)),"workspace delayed declaration");for(unsigned i=5;i<=8;++i)check(fast.predict(knot(i))&&reference.predict(knot(i)),"workspace delayed gyro");
        for(unsigned j:order){auto r=records[j];r.packet.arrival_us=timeAt(8);check(fast.update(r,timeAt(8))&&reference.update(r,timeAt(8)),"workspace delayed update");}
        workspaceStateEqual(fast.audit(),reference.audit());workspaceStateEqual(fast.canonicalAnchorAudit(),reference.canonicalAnchorAudit());
        const auto count=fast.diagnostics().shared_gaussian_projections;check(fast.update(records[7],timeAt(8))&&count==fast.diagnostics().shared_gaussian_projections,"duplicate cannot recondition via reusable workspace");++permutations;
    }while(std::next_permutation(order.begin(),order.end()));
    for(double probability:{0.,1.}){auto options=approximateSettings();options.faults.probability=probability;auto old=options;old.reuse_approximate_workspace=false;cl::ConditionalTrajectory fast(options),reference(old);
        check(fast.start(knot(0),nodes())&&reference.start(knot(0),nodes()),"single noise-branch setup");const auto data=historyRecords(12,763041);
        check(feedHistory(fast,data)==12&&feedHistory(reference,data)==12,"single noise branch does not leave stale spare components");workspaceStateEqual(fast.audit(),reference.audit());}
    {auto options=settings(4);cl::ConditionalTrajectory strict(options);check(strict.start(knot(0),nodes())&&feedHistory(strict,historyRecords(4,763041))==4&&strict.workspaceStorageBytes()==0&&strict.diagnostics().shared_gaussian_projections==0,"optimization cannot leak into strict/certified path");}
    std::cout<<"{\"case\":\"approximate_workspace_audit\",\"steps_per_profile\":"<<steps<<",\"profiles\":3,\"kernel_dimensions\":[4,6,18,34,102],\"delayed_permutations\":"<<permutations<<",\"peak_numeric_workspace_capacity_bytes\":"<<peak_bytes<<",\"shared_parent_projections\":"<<projections<<",\"full_state_bitwise_oracle\":true,\"qualified\":false}\n";
    mixed=false;maneuver=false;cadence_us=10000;
}
void deadlineAccounting(){namespace dp=cl::deadline_probe;dp::Trace trace;
    for(size_t i=0;i<100;++i)trace.samples[trace.used++]={cl::ShadowEvent::Kind::Observation,100,200,80,350,50,true,true};
    trace.samples[trace.used++]={cl::ShadowEvent::Kind::Plan,10000,10000,10000,30000,10000,true,false};
    const auto raw=dp::summarize(trace,cl::ShadowEvent::Kind::Observation);
    check(raw.samples==100,"deadline summaries cannot mix event kinds or drop their denominator");
    check(raw.queue_p99_us==100&&raw.wall_p99_us==200&&raw.cpu_p99_us==80&&raw.dispatch_p99_us==120,"queue, CPU work and wall-minus-CPU are separate quantities");
    check(raw.response_p99_us==350&&raw.response_max_us==350&&raw.producer_late_max_us==50,"response latency includes producer lateness rather than retimestamping acquisition");
    check(raw.response_p99_us==raw.queue_p99_us+raw.wall_p99_us+raw.producer_late_max_us,"controlled timing components reconcile");
    std::cout<<"{\"case\":\"deadline_accounting\",\"raw_samples\":100,\"qualified\":false}\n";
}
void deadlineProfile(bool enforce_isolation=false){namespace dp=cl::deadline_probe;mixed=false;maneuver=true;cadence_us=20000;bool isolated_passed=true;
    constexpr unsigned steps=256;const auto fixture=streamingFixture(steps,991001);const int cpu=dp::allowedCpu();check(cpu>=0,"deadline profiling requires an allowed Linux CPU, no global priority or affinity changes");
    struct Case {bool optimized;unsigned competitors;bool isolated;};
    const int other_cpu=dp::allowedCpu(cpu);check(other_cpu>=0,"controlled isolation requires two allowed CPUs");
    for(const auto& [optimized,competitors,isolated]:std::array<Case,7>{{{false,0,false},{true,0,false},{false,1,false},{true,1,false},{true,2,false},{true,1,true},{true,2,true}}}){
        std::atomic<unsigned> started{},pin_errors{};std::atomic<double> checksum{};std::vector<std::jthread> burners;
        for(unsigned i=0;i<competitors;++i)burners.emplace_back([&](std::stop_token stop){if(!dp::pinCurrentThread(cpu))++pin_errors;++started;double x=1;
            while(!stop.stop_requested()){for(unsigned n=0;n<4096;++n)x=std::sin(x)+1.000001;}
            checksum.store(x);});
        workerAwait([&]{return started==competitors;});auto options=approximateSettings();options.cache_chronological_updates=optimized;dp::Trace trace;
        const int worker_cpu=isolated?other_cpu:cpu;server_shadow::WorkerSettings worker_options;worker_options.affinity_cpu=worker_cpu;
        dp::Worker worker(std::make_unique<dp::Processor>(options,knot(0),nodes(),trace,worker_cpu),worker_options);
        const auto start=std::chrono::steady_clock::now();const auto start_ns=uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(start.time_since_epoch()).count());
        unsigned attempted_frames=0,ready=0,unavailable=0,previous_ready=0,previous_late=0;bool admission_failed=false;
        auto send=[&](const cl::ShadowEvent& e,uint64_t scheduled){const dp::Event event{e,dp::nanos(),scheduled};const auto host=timeAt(0)+(event.admitted_ns-start_ns)/1000;const auto outcome=worker.submit(event,host);
            if(outcome!=server_shadow::Submission::Accepted&&outcome!=server_shadow::Submission::RetainedUnderPressure)admission_failed=true;};
        for(unsigned i=1;i<=steps&&!admission_failed;++i){++attempted_frames;std::this_thread::sleep_until(start+std::chrono::microseconds(20000*i));
            const auto now=dp::nanos(),scheduled=start_ns+uint64_t(i)*20000000;const uint64_t host=timeAt(0)+(now-start_ns)/1000;
            send(cl::shadowPlan(plan(i,1)),scheduled);if(admission_failed)break;
            send(cl::shadowPrediction(knot(i)),scheduled);if(admission_failed)break;
            auto r=fixture.records[i-1];r.packet.arrival_us=host;send(cl::shadowObservation(r),scheduled);if(admission_failed)break;
            const auto view=worker.trySnapshot();if(view.computed){++ready;check(!view.control_qualified&&!view.confidence_qualified,"profile has no control authority");}else ++unavailable;
            if(i>1){if(view.computed&&view.value.flow_sequence>=i-1)++previous_ready;else ++previous_late;}
        }
        if(!admission_failed)workerAwait([&]{if(worker.statistics().pending_retry)worker.retryPending();const auto d=worker.statistics();return d.terminal!=server_shadow::WorkerReason::NoEstimate||(d.processed==d.admitted&&!d.in_flight);});
        const auto before_stop=worker.statistics();worker.requestStop();worker.join();for(auto& burner:burners)burner.request_stop();for(auto& burner:burners)burner.join();
        check(!trace.overflow&&trace.pinned&&trace.cpu_supported&&before_stop.affinity_applied&&pin_errors==0&&std::isfinite(checksum.load()),"profile records actual per-thread CPU and explicit worker affinity, no missing trace samples");
        const auto raw=dp::summarize(trace,cl::ShadowEvent::Kind::Observation),prediction=dp::summarize(trace,cl::ShadowEvent::Kind::Prediction);
        const bool complete=!admission_failed&&before_stop.terminal==server_shadow::WorkerReason::NoEstimate&&before_stop.admitted==3*steps&&before_stop.processed==before_stop.admitted;
        const bool timely=complete&&previous_late==0&&before_stop.lost==0&&before_stop.overloads==0&&before_stop.stale_completions==0&&raw.response_p99_us<20000;
        if(isolated)isolated_passed&=timely;
        std::cout<<"{\"case\":\"worker_deadline_profile\",\"optimized\":"<<(optimized?"true":"false")<<",\"worker_isolated_from_probe_load\":"<<(isolated?"true":"false")<<",\"load_threads\":"<<competitors<<",\"same_cpu_competitors\":"<<(isolated?0:competitors)<<",\"worker_cpu\":"<<worker_cpu<<",\"load_cpu\":"<<cpu<<",\"planned_frames\":"<<steps<<",\"attempted_frames\":"<<attempted_frames
            <<",\"complete\":"<<(complete?"true":"false")<<",\"ready_polls\":"<<ready<<",\"unavailable_polls\":"<<unavailable<<",\"previous_frame_ready_polls\":"<<previous_ready<<",\"previous_frame_late_polls\":"<<previous_late
            <<",\"processed_events\":"<<before_stop.processed<<",\"peak_queued\":"<<before_stop.peak_queued<<",\"overloads\":"<<before_stop.overloads<<",\"lost\":"<<before_stop.lost<<",\"stale_completions\":"<<before_stop.stale_completions
            <<",\"raw_samples\":"<<raw.samples<<",\"prediction_samples\":"<<prediction.samples<<",\"raw_queue_p99_us\":"<<raw.queue_p99_us<<",\"raw_service_wall_p99_us\":"<<raw.wall_p99_us<<",\"raw_service_cpu_p99_us\":"<<raw.cpu_p99_us<<",\"raw_dispatch_p99_us\":"<<raw.dispatch_p99_us<<",\"raw_response_p99_us\":"<<raw.response_p99_us<<",\"raw_response_max_us\":"<<raw.response_max_us
            <<",\"producer_late_max_us\":"<<raw.producer_late_max_us<<",\"prediction_service_cpu_p99_us\":"<<prediction.cpu_p99_us<<",\"cached_updates\":"<<trace.last_computed.cached_updates<<",\"factor_applications\":"<<trace.last_computed.factor_applications
            <<",\"terminal_status\":"<<int(before_stop.terminal)<<",\"timely_50hz_screen_passed\":"<<(timely?"true":"false")<<",\"qualified\":false}"<<std::endl;
    }
    std::cout<<"{\"case\":\"deadline_isolation_gate\",\"enforced\":"<<(enforce_isolation?"true":"false")<<",\"passed\":"<<(isolated_passed?"true":"false")<<",\"qualified\":false}"<<std::endl;
    if(enforce_isolation)check(isolated_passed,"explicit isolated worker must pass both controlled-load deadline screens; unsupported load must not be relabelled healthy");
    mixed=false;maneuver=false;cadence_us=10000;
}
Score ensemble(unsigned scenario,unsigned seeds){mixed=false;const auto prior=nodes(scenario==1);std::vector<double> weights;for(const auto& n:prior)weights.push_back(n.weight);Score score;
    constexpr unsigned steps=12;std::array<std::vector<double>,4> all,eligible;
    for(unsigned seed=0;seed<seeds;++seed){std::mt19937 random(371000+10000*scenario+seed);std::normal_distribution<double> normal(0,1);std::discrete_distribution<size_t> choose(weights.begin(),weights.end());
        const auto& n=prior[choose(random)];PrimitiveBatch truth_model(steps,n);auto truth=truth_model.mean;std::vector<double> noise(truth_model.basis);for(double& v:noise)v=normal(random);
        for(size_t i=0;i<truth.size();++i)for(size_t u=0;u<noise.size();++u)truth[i]+=truth_model.coefficients[i][u]*noise[u];
        cl::ConditionalTrajectory candidate(settings(4)),wrong(settings(4));check(candidate.start(knot(0),prior)&&wrong.start(knot(0),nodes()),"ensemble persistent priors");
        ExposureFilter guarded(guardSettings());auto first=knot(0);first.sequence--;first.acquisition_us-=10000;
        EpochPrior ep;ep.source=EpochPriorSource::IndependentSyntheticOracle;ep.evidence_id=1;ep.acquisition_us=timeAt(0);ep.gyro_stream=1;ep.gyro_sequence=2;ep.calibration_revision=7;
        ep.mean[2]=.12;ep.mean[3]=-.04;ep.covariance[2][2]=ep.covariance[3][3]=.0016;
        check(guarded.start(first)&&guarded.reacquire(knot(0),ep,timeAt(0)),"ensemble existing guarded reference");
        for(unsigned i=1;i<=steps;++i){if(i%4==1)check(candidate.beginWindow(plan(i))&&wrong.beginWindow(plan(i)),"ensemble fixed windows");auto r=record(i,i);cl::Pair offset{};const auto h=truth_model.h(r,n,offset);
            for(size_t axis=0;axis<2;++axis){r.packet.mean_rate[axis]=offset[axis]+.003*normal(random)+(scenario==2?.2:0);
                for(size_t j=0;j<truth.size();++j)r.packet.mean_rate[axis]+=h[axis][j]*truth[j];}
            check(guarded.predict(knot(i)),"ensemble guard prediction");guarded.update(r.packet);r.guard_rejected=guarded.diagnostics().reason=="innovation_rejected";
            check(candidate.predict(knot(i))&&wrong.predict(knot(i))&&candidate.update(r,timeAt(i))&&wrong.update(r,timeAt(i)),"stochastic changing-motion likelihood updates");}
        const auto p=candidate.posterior(timeAt(steps)),bad=wrong.posterior(timeAt(steps));check(p.computed&&bad.computed&&!p.confidence_qualified&&!p.control_qualified,"offline mixture cannot recover physical authority");
        const bool usable=guarded.health(timeAt(steps)).eligible;bool covered=true,wrong_covered=true;
        for(size_t j=0;j<4;++j){const double probability=p.cdf(j,truth[4*steps+j]),other=bad.cdf(j,truth[4*steps+j]);
            all[j].push_back(probability);if(usable)eligible[j].push_back(probability);
            covered&=probability>=.00625&&probability<=.99375;wrong_covered&=other>=.00625&&other<=.99375;}
        ++score.runs;score.covered+=covered;score.wrong_covered+=wrong_covered;if(usable){++score.eligible;score.eligible_covered+=covered;}
    }
    for(size_t j=0;j<4;++j){score.ks_all=std::max(score.ks_all,ks(all[j]));if(score.eligible)score.ks_eligible=std::max(score.ks_eligible,ks(eligible[j]));}
    return score;
}
}
int main(int argc,char** argv){try{const bool algebra_only=argc==2&&std::string(argv[1])=="--algebra-only",fault_only=argc==2&&std::string(argv[1])=="--fault-budget-only",family_only=argc==2&&std::string(argv[1])=="--state-aware-screen",global_only=argc==2&&std::string(argv[1])=="--state-aware-global-screen",history_only=argc==2&&std::string(argv[1])=="--history-feasibility",history_audit=argc==2&&std::string(argv[1])=="--history-search-audit",history_screen=argc==2&&std::string(argv[1])=="--history-screen";
    const bool selector_audit=argc==2&&std::string(argv[1])=="--certificate-selector-audit",selector_cases=argc==2&&std::string(argv[1])=="--certificate-selector-cases",selector_screen=argc==2&&std::string(argv[1])=="--certificate-selector-screen";
    const bool approximate_audit=argc==2&&std::string(argv[1])=="--approximate-audit",approximate_screen=argc==2&&std::string(argv[1])=="--approximate-screen",approximate_continuous=argc==2&&std::string(argv[1])=="--approximate-continuous",approximate_calibration=argc==2&&std::string(argv[1])=="--approximate-calibration";
    const bool shadow_integration=argc==2&&std::string(argv[1])=="--shadow-worker-integration",shadow_pressure=argc==2&&std::string(argv[1])=="--shadow-worker-pressure",shadow_async=argc==2&&std::string(argv[1])=="--shadow-worker-asynchronous";
    const bool shadow_cadence=argc==2&&std::string(argv[1])=="--shadow-worker-cadence",shadow_streaming=argc==2&&std::string(argv[1])=="--shadow-worker-streaming";
    if(argc==2&&std::string(argv[1])=="--shadow-worker-cache-audit"){std::cout<<std::setprecision(12);chronologicalCacheAudit();std::cout<<"{\"scope\":\"observation_only_worker\",\"checks\":"<<checks<<",\"qualified\":false}\n";return 0;}
    if(argc==2&&std::string(argv[1])=="--shadow-session-recovery"){std::cout<<std::setprecision(12);shadowSessionRecovery();std::cout<<"{\"scope\":\"observation_only_session\",\"checks\":"<<checks<<",\"qualified\":false}\n";return 0;}
    if(argc==2&&std::string(argv[1])=="--approximate-workspace-audit"){std::cout<<std::setprecision(12);workspaceAudit();std::cout<<"{\"scope\":\"observation_only_worker\",\"checks\":"<<checks<<",\"qualified\":false}\n";return 0;}
    if(argc==2&&std::string(argv[1])=="--shadow-worker-deadline-profile"){std::cout<<std::setprecision(12);deadlineProfile();std::cout<<"{\"scope\":\"observation_only_deadline_profile\",\"checks\":"<<checks<<",\"qualified\":false}\n";return 0;}
    if(argc==2&&std::string(argv[1])=="--shadow-worker-deadline-isolation"){std::cout<<std::setprecision(12);deadlineProfile(true);std::cout<<"{\"scope\":\"observation_only_deadline_profile\",\"checks\":"<<checks<<",\"qualified\":false}\n";return 0;}
    if(argc==2&&std::string(argv[1])=="--shadow-worker-deadline-accounting"){deadlineAccounting();return 0;}
    if(argc==2&&std::string(argv[1])=="--shadow-worker-streaming-isolated"){std::cout<<std::setprecision(12);shadowAsynchronous(true,true);std::cout<<"{\"scope\":\"observation_only_worker\",\"checks\":"<<checks<<",\"qualified\":false}\n";return 0;}
    if(argc==2&&std::string(argv[1])=="--shadow-worker-streaming-isolated-allocating"){std::cout<<std::setprecision(12);shadowAsynchronous(true,true,false);std::cout<<"{\"scope\":\"observation_only_worker\",\"checks\":"<<checks<<",\"qualified\":false}\n";return 0;}
    const bool shadow_outage=argc==2&&std::string(argv[1])=="--shadow-worker-outage",shadow_sustained=argc==2&&std::string(argv[1])=="--shadow-worker-sustained-pressure";
    if(shadow_outage||shadow_sustained){std::cout<<std::setprecision(12);if(shadow_outage)shadowOutage();if(shadow_sustained)shadowSustainedPressure();std::cout<<"{\"scope\":\"observation_only_worker\",\"checks\":"<<checks<<",\"qualified\":false}\n";return 0;}
    if(shadow_cadence||shadow_streaming){std::cout<<std::setprecision(12);if(shadow_cadence)shadowCadenceAudit();if(shadow_streaming)shadowAsynchronous(true);std::cout<<"{\"scope\":\"observation_only_worker\",\"checks\":"<<checks<<",\"qualified\":false}\n";return 0;}
    if(shadow_integration||shadow_pressure||shadow_async){std::cout<<std::setprecision(12);if(shadow_integration)shadowIntegration();if(shadow_pressure)shadowPressure();if(shadow_async)shadowAsynchronous();std::cout<<"{\"scope\":\"observation_only_worker\",\"checks\":"<<checks<<",\"qualified\":false}\n";return 0;}
    check(argc==1||algebra_only||fault_only||family_only||global_only||history_only||history_audit||history_screen||selector_audit||selector_cases||selector_screen||approximate_audit||approximate_screen||approximate_continuous||approximate_calibration,"usage: test_relative_navigation_conditional_trajectory [--algebra-only|--fault-budget-only|--state-aware-screen|--state-aware-global-screen|--history-search-audit|--history-feasibility|--history-screen|--certificate-selector-audit|--certificate-selector-cases|--certificate-selector-screen|--approximate-audit|--approximate-screen|--approximate-continuous|--approximate-calibration]");std::cout<<std::setprecision(12);
    if(approximate_audit||approximate_screen||approximate_continuous||approximate_calibration){approximateAudit();if(approximate_screen)approximateScreen();if(approximate_continuous)approximateContinuous();if(approximate_calibration)approximateCalibration();std::cout<<"{\"scope\":\"approximate_fixed_lag_test_only\",\"checks\":"<<checks<<",\"qualified\":false}\n";return 0;}
    if(selector_audit||selector_cases||selector_screen){certificateAudit();if(!selector_audit)certificateScreen(selector_screen);std::cout<<"{\"scope\":\"offline_certificate_selection_only\",\"checks\":"<<checks<<",\"qualified\":false}\n";return 0;}
    if(history_only||history_audit||history_screen){historyAudit();if(history_only)historyCensus();if(history_only||history_screen)historyFeasibility(history_screen);std::cout<<"{\"scope\":\"history_feasibility_diagnostic_only\",\"checks\":"<<checks<<",\"qualified\":false}\n";return 0;}
    if(fault_only){faultBudget(true);std::cout<<"{\"scope\":\"fault_budget_diagnostic_only\",\"checks\":"<<checks<<",\"ensembles_run\":false}\n";return 0;}
    if(family_only||global_only){familyScreen(family_only);std::cout<<"{\"scope\":\"state_aware_fault_history_diagnostic_only\",\"checks\":"<<checks<<",\"qualified\":false}\n";return 0;}
    algebra();retirement();changingMotion();fences();reacquisition();gaussianLimit();familyAudit();familyOrderAndFences();faultBudget(!algebra_only);std::array<Score,3> scores{};
    if(!algebra_only){for(unsigned scenario=0;scenario<3;++scenario)scores[scenario]=ensemble(scenario,512);
        for(size_t k=0;k<2;++k){const auto& s=scores[k];check(double(s.covered)/s.runs>.90&&s.eligible>100,"matched joint coverage and eligible counts");
            check(s.ks_all<std::sqrt(std::log(32/1e-6)/(2*s.runs))&&s.ks_eligible<std::sqrt(std::log(32/1e-6)/(2*s.eligible)),"matched all/selected posterior PIT calibration");}
        check(scores[1].covered>scores[1].wrong_covered,"persistent-fault prior versus iid-only omission");
        check(double(scores[2].covered)/scores[2].runs<.90,"unmodelled persistent bias remains a negative qualification control");}
    std::cout<<std::setprecision(12)<<"{\"status\":\"passed\",\"checks\":"<<checks<<",\"scope\":\"conditional_stochastic_cloned_trajectory\",\"maximum_audit_error\":"<<maximum_error
        <<",\"maximum_mean_error\":"<<maximum_mean_error<<",\"maximum_covariance_error\":"<<maximum_covariance_error<<",\"maximum_log_evidence_error\":"<<maximum_evidence_error
        <<",\"delivery_permutations\":48,\"retirement_steps\":24,\"finite_prior_nodes\":9,\"ensembles_run\":"<<(algebra_only?"false":"true")<<",\"ensembles\":[";
    for(size_t k=0;k<3;++k){if(k)std::cout<<',';const auto& s=scores[k];std::cout<<"{\"name\":\""<<std::array<const char*,3>{"matched_stochastic_inlier","matched_epoch_persistent_fault","unmodelled_persistent_bias"}[k]
        <<"\",\"runs\":"<<s.runs<<",\"covered\":"<<s.covered<<",\"eligible\":"<<s.eligible<<",\"eligible_covered\":"<<s.eligible_covered<<",\"wrong_prior_covered\":"<<s.wrong_covered<<",\"ks_all\":";
        if(s.runs)std::cout<<s.ks_all;else std::cout<<"null";std::cout<<",\"ks_eligible\":";
        if(s.eligible)std::cout<<s.ks_eligible;else std::cout<<"null";std::cout<<'}';}
    std::cout<<"],\"continuous_prior_confidence_qualified\":false,\"control_qualified\":false}\n";
}catch(const std::exception& e){std::cerr<<e.what()<<" after "<<checks<<" checks\n";return 1;}}
