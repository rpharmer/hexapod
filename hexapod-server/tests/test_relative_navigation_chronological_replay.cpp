#include "support/relative_navigation_exposure.hpp"
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace test_local::relative_navigation;
namespace {
unsigned checks=0;size_t maximum_anchor=0,maximum_workspace=0;double maximum_error=0;
void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
void near(double a,double b,const char* why){
    check(std::isfinite(a)&&std::isfinite(b),why);maximum_error=std::max(maximum_error,std::abs(a-b));
    check(std::abs(a-b)<1e-10,why);
}
bool mixed=false;
uint64_t timeAt(unsigned i){uint64_t t=1000000;for(unsigned j=1;j<=i;++j)t+=mixed?std::array<uint64_t,3>{5000,20000,10000}[(j-1)%3]:10000;return t;}
ExposureSettings settings(size_t cap=6){
    ExposureSettings s;s.exact_known_geometry_products=s.gaussian_consistency_oracle=true;
    s.flow_error_model_qualified=s.gyro_error_model_qualified=true;s.prior.calibration_revision=7;
    s.maximum_knots=cap;s.history_us=200000;s.gyro_error_std=0;
    s.prior.initial_velocity_std=.04;s.prior.initial_bias_std=s.prior.gyro_density=s.prior.bias_walk_density=0;
    s.prior.acceleration_density=.05;
    s.flow_error_covariance[0][0]=s.flow_error_covariance[1][1]=.000225;
    s.flow_error_covariance[2][2]=.0064;s.flow_error_covariance[3][3]=.004;
    s.flow_error_covariance[2][3]=s.flow_error_covariance[3][2]=.0016;
    return s;
}
ExposureKnot knot(unsigned i){
    ExposureKnot k;k.stream=1;k.sequence=i+1;k.acquisition_us=timeAt(i);k.calibration_revision=7;
    k.acquisition_qualified=k.mount.configured=true;k.mount.position_m={.03,-.015,.01};
    const double t=(timeAt(i)-timeAt(0))*1e-6;k.body_gyro={0,0,.12+.02*std::sin(t)};
    k.height_m=.17+.003*std::sin(3*t);k.known_world_acceleration={.02*std::cos(3*t),-.01*std::sin(2*t),0};return k;
}
FlowExposure exposure(unsigned i,unsigned arrival){
    FlowExposure e;e.stream=2;e.sequence=i;e.start_us=timeAt(i>1?i-2:0);e.end_us=timeAt(i);e.arrival_us=timeAt(arrival);
    e.calibration_revision=7;e.interval_qualified=e.independent_camera_noise=true;
    e.mean_rate={.65+.01*std::sin(i*.1),.21-.01*std::cos(i*.1)};return e;
}
void compare(const ExposureFilter& a,const ExposureFilter& b,bool bitwise){
    const auto x=a.state(),y=b.state();
    for(size_t i=0;i<6;++i){near(x.x[i],y.x[i],"canonical mean vs causal/retained reference");
        for(size_t j=0;j<6;++j)near(x.covariance[i][j],y.covariance[i][j],"canonical covariance vs causal/retained reference");}
    const auto u=a.momentAudit(),v=b.momentAudit();
    for(size_t i=0;i<4;++i){const auto& m=u.marginals[i];const auto& n=v.marginals[i];near(m.v0,n.v0,"retired base coefficient");
        for(size_t j=0;j<2;++j){near(m.c[j],n.c[j],"retired mean coefficient");near(m.cross[j],n.cross[j],"retired linear coefficient");
            for(size_t k=0;k<2;++k)near(m.gram[j][k],n.gram[j][k],"retired quadratic coefficient");}}
    if(bitwise)check(x.x==y.x&&u.covariance==v.covariance&&x.last_nis==y.last_nis,"identical admitted set/schedule gives bitwise canonical result");
    check(a.parameters().covariance==b.parameters().covariance,"consider prior cannot be averaged away");
}
void bounded(const ExposureFilter& f,size_t cap){
    const auto& d=f.diagnostics();check(d.chronological_replay,"canonical path explicit in diagnostics");
    check(d.knots<=cap&&d.anchor_knots<=2*cap&&d.peak_replay_knots<=2*cap+1,"live/anchor/temporary knot limits");
    check(d.pending_factors<=128&&d.replayed_factors<=128*d.replay_passes,"bounded work per replay, not whole epoch");
    check(d.accepted==d.folded_factors+d.pending_factors,"each accepted factor is pending OR folded exactly once");
    maximum_anchor=std::max(maximum_anchor,d.anchor_knots);maximum_workspace=std::max(maximum_workspace,d.peak_replay_knots);
}
void retirementOrders(const std::array<unsigned,3>& order){
    ExposureFilter chronological(settings()),delayed(settings()),causal(settings(12));
    check(chronological.start(knot(0))&&delayed.start(knot(0))&&causal.start(knot(0)),"retirement epoch starts");
    for(unsigned group=0;group<8;++group){const unsigned base=3*group;
        for(unsigned j=1;j<=3;++j){const auto k=knot(base+j);
            check(chronological.predict(k)&&delayed.predict(k)&&causal.predict(k),"interleaved prediction");
            check(causal.update(exposure(base+j,base+j)),"on-time reference update");}
        for(unsigned j=1;j<=3;++j)check(chronological.update(exposure(base+j,base+3)),"chronological batch update");
        for(unsigned j:order)check(delayed.update(exposure(base+j+1,base+3)),"out-of-order batch update");
        compare(chronological,delayed,true);compare(chronological,causal,false);
        bounded(chronological,6);bounded(delayed,6);bounded(causal,12);
        check(delayed.fullCovarianceValid(),"retirement covariance PSD");
        const auto before=delayed.momentAudit();const auto count=delayed.diagnostics().accepted,passes=delayed.diagnostics().replay_passes;
        check(delayed.update(exposure(base+2,base+3))&&delayed.momentAudit().covariance==before.covariance&&
              delayed.diagnostics().accepted==count&&delayed.diagnostics().replay_passes==passes,"duplicate neither replayed nor counted");
    }
    check(delayed.diagnostics().folded_factors>0,"retirement actually crossed commit horizon");
    const auto before=delayed.momentAudit();const auto count=delayed.diagnostics().accepted;
    check(!delayed.update(exposure(1,24))&&delayed.diagnostics().reason=="expired_exposure","retired identity cannot be replayed");
    check(before.covariance==delayed.momentAudit().covariance&&count==delayed.diagnostics().accepted,"expired evidence changes no numerical state");
}
void overlapBoundary(){
    mixed=false;ExposureFilter small(settings(4)),large(settings(12));
    check(small.start(knot(0))&&large.start(knot(0)),"boundary starts");
    for(unsigned i=1;i<=6;++i){check(small.predict(knot(i))&&large.predict(knot(i)),"boundary predict");
        if(i==3){auto e=exposure(3,3);e.start_us=timeAt(0);check(small.update(e)&&large.update(e),"long overlapping factor accepted");}}
    // At live front==end the factor cannot fold: its start is already retired
    // publicly, but must survive privately for reconstruction.
    check(small.diagnostics().anchor_knots==7&&small.diagnostics().pending_factors==1,"overlap keeps older endpoints without exposing them for admission");
    check(!small.update(exposure(2,6))&&small.diagnostics().reason=="expired_exposure","private endpoints cannot resurrect public history");
    compare(small,large,false);
    check(small.predict(knot(7))&&large.predict(knot(7)),"advance beyond factor end");
    check(small.diagnostics().folded_factors==1&&small.diagnostics().pending_factors==0&&small.diagnostics().anchor_knots==4,
          "fold prefix once, release obsolete endpoints");
    compare(small,large,false);bounded(small,4);
}
void freshnessAndFences(){
    mixed=false;ExposureFilter f(settings());check(f.start(knot(0)),"fence epoch");
    for(unsigned i=1;i<=4;++i)check(f.predict(knot(i)),"fence prediction");
    check(f.update(exposure(4,4)),"latest first");const auto cache=f.bounds(timeAt(4));check(cache.computed,"cache available");
    check(f.update(exposure(2,4))&&!f.boundSnapshotMatches(cache,timeAt(4)),"late factor invalidates cache without refreshing newest identity");
    check(f.bounds(timeAt(4)).flow_sequence==4&&f.bounds(timeAt(4)).last_flow_acquisition_us==timeAt(4),"replay cannot move evidence timestamps backward/forward");
    const auto before=f.momentAudit();const auto before_mean=f.state().x;const auto count=f.diagnostics().accepted;
    auto invalid=exposure(3,4);invalid.mean_rate[0]=std::numeric_limits<double>::quiet_NaN();
    check(!f.update(invalid)&&f.momentAudit().covariance==before.covariance&&f.diagnostics().accepted==count,"malformed factor never enters replay log");
    auto unsafe=exposure(3,4);unsafe.mean_rate={1000,1000};
    check(!f.update(unsafe)&&f.diagnostics().reason=="chronological_replay_failed","unsafe reconstructed candidate rejected");
    check(f.momentAudit().covariance==before.covariance&&f.state().x==before_mean&&f.diagnostics().accepted==count&&!f.health(timeAt(4)).eligible,"replay rejection transactional and quarantined");
    const auto passes=f.diagnostics().replay_passes;
    check(f.update(unsafe)&&f.diagnostics().reason=="duplicate_exposure"&&f.diagnostics().accepted==count&&f.diagnostics().replay_passes==passes,
          "unsafe factor consumed once without replay or acceptance");
    check(f.update(exposure(1,4))&&!f.health(timeAt(4)).eligible,"successful later replay cannot clear quarantine");
    auto altered=exposure(4,4);altered.mean_rate[0]+=.01;
    check(!f.update(altered)&&!f.health(timeAt(4)).model_valid,"altered duplicate fences model");
    EpochPrior p;p.source=EpochPriorSource::IndependentSyntheticOracle;p.evidence_id=1;p.acquisition_us=timeAt(5);
    p.gyro_stream=1;p.gyro_sequence=6;p.calibration_revision=7;p.covariance[2][2]=p.covariance[3][3]=.0016;
    check(f.reacquire(knot(5),p,timeAt(5))&&f.diagnostics().accepted==0&&f.diagnostics().folded_factors==0&&
          f.diagnostics().pending_factors==0&&!f.bounds(timeAt(5)).computed,"independent epoch resets anchor, not authority");
    check(!f.update(exposure(4,5))&&f.diagnostics().reason=="expired_exposure","no cross-origin replay");
    check(f.predict(knot(6))&&f.update(exposure(6,6))==false,"cross-origin exposure start also rejected");
    auto fresh=exposure(7,7);check(f.predict(knot(7))&&f.update(fresh),"entirely new epoch factor");
    const auto newest=f.bounds(timeAt(7));check(newest.computed&&newest.epoch==2,"new epoch gets new provenance");
    auto changed=knot(8);changed.stream=9;check(!f.predict(changed)&&!f.boundSnapshotMatches(newest,timeAt(8)),"source fence cannot be repaired by old replay");
    ExposureFilter revision(settings());check(revision.start(knot(0))&&revision.predict(knot(1)),"revision setup");
    auto e=exposure(1,1);e.calibration_revision=8;check(!revision.update(e)&&!revision.health(timeAt(1)).model_valid,"calibration fence precedes replay");
    ExposureFilter sequence(settings());check(sequence.start(knot(0))&&sequence.predict(knot(1))&&sequence.predict(knot(2)),"sequence setup");
    check(sequence.update(exposure(2,2)),"sequence known");e=exposure(1,2);e.sequence=3;
    check(!sequence.update(e)&&sequence.diagnostics().reason=="sequence_time_mismatch","end-time order has no ambiguous ties");
    ExposureFilter ties(settings());check(ties.start(knot(0))&&ties.predict(knot(1))&&ties.update(exposure(1,1)),"tie setup");
    e=exposure(1,1);e.sequence=2;
    check(!ties.update(e)&&ties.diagnostics().reason=="sequence_time_mismatch","different identities with equal end time cannot enter canonical order");
    ExposureFilter noise(settings());check(noise.start(knot(0))&&noise.predict(knot(1))&&noise.update(exposure(1,1)),"noise identity setup");
    e=exposure(1,1);e.camera_noise[0][0]*=2;
    check(!noise.update(e)&&noise.diagnostics().reason=="reused_exposure_identity","same identity with changed R fences model");
    ExposureFilter stream(settings());check(stream.start(knot(0))&&stream.predict(knot(1))&&stream.update(exposure(1,1))&&stream.predict(knot(2)),"flow stream setup");
    e=exposure(2,2);e.stream=3;
    check(!stream.update(e)&&!stream.health(timeAt(2)).model_valid,"flow source change never reuses old anchor");
}
void historyClockAndGuard(){
    mixed=false;auto s=settings(12);s.history_us=40000;ExposureFilter f(s);
    check(f.start(knot(0)),"history limit start");
    for(unsigned i=1;i<=32;++i){check(f.predict(knot(i))&&f.update(exposure(i,i)),"time-bounded repeated updates");bounded(f,12);}
    check(f.diagnostics().knots<12&&f.diagnostics().folded_factors>20,"time horizon retires before count limit");
    const auto cache=f.bounds(timeAt(32));check(cache.computed,"current bound");
    check(f.predict(knot(33))&&!f.boundSnapshotMatches(cache,timeAt(33)),"new prediction invalidates old bound");
    auto future=exposure(34,34);check(!f.update(future,timeAt(33))&&f.diagnostics().reason=="invalid_exposure","future receipt cannot enter log");
    const auto count=f.diagnostics().accepted;
    check(!f.update(future,timeAt(34))&&f.diagnostics().reason=="awaiting_gyro_history"&&f.diagnostics().accepted==count,"valid future interval waits, not consumed");
    check(f.predict(knot(34))&&f.update(future)&&f.diagnostics().accepted==count+1,"pending interval can be retried when history arrives");
    check(!f.bounds(timeAt(34)-1).computed&&!f.bounds(timeAt(34)+50001).computed,"host reversal and age cannot create confidence");
    s=settings();s.gaussian_consistency_oracle=false;ExposureFilter guarded(s);
    check(guarded.start(knot(0))&&guarded.predict(knot(1)),"guard setup");auto outlier=exposure(1,1);outlier.mean_rate={1000,1000};
    check(!guarded.update(outlier)&&guarded.diagnostics().reason=="innovation_rejected"&&!guarded.diagnostics().chronological_replay,
          "9.21 selection unchanged, not silently replayed as uncensored");
    check(guarded.predict(knot(2))&&guarded.update(exposure(2,2))&&!guarded.health(timeAt(2)).eligible,"quarantine sticky after later inlier");
    check(!guarded.bounds(timeAt(2)).computed,"no bounds for selected population");
}
}
int main(){try{
    for(unsigned profile=0;profile<2;++profile){mixed=profile;std::array<unsigned,3> order{0,1,2};
        do{retirementOrders(order);}while(std::next_permutation(order.begin(),order.end()));}
    overlapBoundary();freshnessAndFences();historyClockAndGuard();
    std::cout<<std::setprecision(12)<<"{\"status\":\"passed\",\"checks\":"<<checks
        <<",\"scope\":\"test_local_uncensored_exact_products\",\"retirement_order_cases\":12,\"updates_per_case\":24"
        <<",\"maximum_reference_error\":"<<maximum_error<<",\"maximum_anchor_knots\":"<<maximum_anchor
        <<",\"maximum_workspace_knots\":"<<maximum_workspace
        <<",\"factor_cap\":128,\"maximum_retained_knots\":12,\"maximum_temporary_knots\":25"
        <<",\"guarded_selection_replay\":false,\"posterior_confidence_qualified\":false,\"control_qualified\":false}\n";
}catch(const std::exception& e){std::cerr<<e.what()<<" after "<<checks<<" checks\n";return 1;}}
