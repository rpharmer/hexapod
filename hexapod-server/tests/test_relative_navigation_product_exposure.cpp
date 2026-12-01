#include "support/relative_navigation_exposure.hpp"
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace test_local::relative_navigation;
namespace {
unsigned checks=0;
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
void near(double a,double b,double tolerance,const char* why){check(std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=tolerance,why);}
using Row=std::vector<double>;
using Pair=std::array<double,2>;
constexpr size_t width=17,steps=5,knots=steps+1,active=width*knots,n=active+kExposureParameterSize;
constexpr size_t motion_noise=2+4*steps,base_noise=4+3*motion_noise,dimension=base_noise+8;
constexpr std::array<size_t,4> order{2,3,0,1};
uint64_t fixture_cadence_us=20000;bool fixture_mixed_cadence=false;
uint64_t intervalUs(unsigned i){return fixture_mixed_cadence?std::array<uint64_t,3>{5000,20000,10000}[(i-1)%3]:fixture_cadence_us;}
std::array<std::array<double,4>,4> loading(){return {{{.08,0,0,0},{.02,.06,0,0},{.003,0,.015,0},{0,-.002,0,.012}}};}
ExposureSettings settings(){
    ExposureSettings s;s.exact_known_geometry_products=true;s.gaussian_consistency_oracle=true;
    s.flow_error_model_qualified=s.gyro_error_model_qualified=true;s.prior.calibration_revision=7;
    s.maximum_knots=8;s.history_us=200000;s.gyro_error_std=0;
    s.prior.initial_velocity_std=.04;s.prior.initial_bias_std=s.prior.gyro_density=s.prior.bias_walk_density=0;
    s.prior.acceleration_density=.05;const auto l=loading();
    for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)for(size_t k=0;k<4;++k)s.flow_error_covariance[order[i]][order[j]]+=l[i][k]*l[j][k];
    return s;
}
ExposureKnot knot(unsigned i){
    ExposureKnot k;k.stream=1;k.sequence=i+2;k.acquisition_us=1020000;k.calibration_revision=7;
    for(unsigned j=1;j<=i;++j)k.acquisition_us+=intervalUs(j);
    k.acquisition_qualified=k.mount.configured=true;k.mount.position_m={.03,-.015,.01};
    const double t=(k.acquisition_us-1020000)*1e-6;k.height_m=.17+.003*std::sin(3*t);k.body_gyro={0,0,.12+.02*std::sin(2*t)};
    k.known_world_acceleration={.15*std::cos(3*t),-.1*std::sin(2*t),0};return k;
}
EpochPrior prior(const ExposureKnot& k,uint64_t id=1){
    EpochPrior p;p.source=EpochPriorSource::IndependentSyntheticOracle;p.evidence_id=id;
    p.acquisition_us=k.acquisition_us;p.gyro_stream=k.stream;p.gyro_sequence=k.sequence;p.calibration_revision=7;
    p.mean[2]=.12;p.mean[3]=-.04;p.covariance[2][2]=p.covariance[3][3]=.04*.04;return p;
}
bool initialize(ExposureFilter& f){auto first=knot(0);first.sequence--;first.acquisition_us-=20000;
    return f.start(first)&&f.reacquire(knot(0),prior(knot(0)),knot(0).acquisition_us);}
FlowExposure exposure(unsigned sequence,unsigned begin,unsigned end,unsigned arrival=steps){
    FlowExposure e;e.stream=2;e.sequence=sequence;e.start_us=knot(begin).acquisition_us;e.end_us=knot(end).acquisition_us;
    e.arrival_us=knot(arrival).acquisition_us;e.calibration_revision=7;
    e.interval_qualified=e.independent_camera_noise=true;e.mean_rate={.65+.004*sequence,.21-.003*sequence};return e;
}
// Entire trajectory + static parameters in an original independent polynomial
// basis. No cloned F/Q/Joseph recursion, and no gains taken from ExposureFilter.
struct DenseOracle {
    std::vector<Row> error=std::vector<Row>(n,Row(dimension));Row estimate=Row(n);
    std::array<std::array<double,4>,knots> mean{};
    std::array<std::array<Row,4>,knots> motion;
    std::array<double,knots> yaw{};
    unsigned fused=0;
    DenseOracle(){
        for(auto& frame:motion)for(auto& row:frame)row.resize(motion_noise);
        mean[0]={0,0,.12,-.04};motion[0][2][0]=motion[0][3][1]=.04;
        for(size_t frame=1;frame<knots;++frame){const auto k=knot(frame);const double dt=intervalUs(frame)*1e-6,sigma=.05*std::sqrt(dt);
            mean[frame]=mean[frame-1];motion[frame]=motion[frame-1];yaw[frame]=yaw[frame-1]+dt*k.body_gyro.z;
            for(size_t axis=0;axis<2;++axis){const double acceleration=axis?k.known_world_acceleration.y:k.known_world_acceleration.x;
                mean[frame][axis]+=dt*mean[frame-1][axis+2]+.5*acceleration*dt*dt;mean[frame][axis+2]+=dt*acceleration;
                for(size_t u=0;u<motion_noise;++u)motion[frame][axis][u]+=dt*motion[frame-1][axis+2][u];
                const size_t w=2+4*(frame-1)+2*axis;motion[frame][axis][w]+=.5*sigma*dt;
                motion[frame][axis][w+1]+=sigma*dt/std::sqrt(12.0);motion[frame][axis+2][w]+=sigma;
            }
        }
        const auto l=loading();
        for(size_t frame=0;frame<knots;++frame){estimate[frame*width+4]=yaw[frame];
            for(size_t i=0;i<4;++i){estimate[frame*width+i]=mean[frame][i];
                for(size_t u=0;u<motion_noise;++u)error[frame*width+i][4+u]=motion[frame][i][u];
                for(size_t axis=0;axis<2;++axis)for(size_t z=0;z<2;++z){const size_t row=frame*width+9+4*axis+i;
                    error[row][z]=l[axis][z]*mean[frame][i];
                    for(size_t u=0;u<motion_noise;++u)error[row][4+motion_noise+z*motion_noise+u]=l[axis][z]*motion[frame][i][u];}
            }
        }
        for(size_t i=0;i<4;++i)for(size_t u=0;u<4;++u)error[active+kCalibrationSize+order[i]][u]=l[i][u];
    }
    double covariance(size_t i,size_t j)const{double v=0;for(size_t u=0;u<dimension;++u)v+=error[i][u]*error[j][u];return v;}
    void update(unsigned begin,unsigned end,const FlowExposure& packet){
        std::vector<Pair> h(n),gain(n);Pair offset{};
        for(size_t frame=begin+1;frame<=end;++frame){const auto a=knot(frame-1),b=knot(frame);
            const double dt=intervalUs(frame)*1e-6,weight=dt/((knot(end).acquisition_us-knot(begin).acquisition_us)*1e-6),angle=.5*(yaw[frame-1]+yaw[frame]);
            const double range=.5*(a.height_m+b.height_m)+.01,c=std::cos(angle),s=std::sin(angle);
            const std::array<Pair,2> t{{{c/range,s/range},{s/range,-c/range}}};
            const Pair d{.015*b.body_gyro.z/range,-.03*b.body_gyro.z/range};
            for(size_t axis=0;axis<2;++axis){offset[axis]+=weight*d[axis];
                h[active+kCalibrationSize+axis][axis]=-1;h[active+kCalibrationSize+2+axis][axis]-=weight*d[axis];
                for(size_t j=0;j<2;++j){const double v=weight*t[axis][j]/dt;
                    h[frame*width+j][axis]+=v;h[(frame-1)*width+j][axis]-=v;
                    h[frame*width+9+4*axis+j][axis]-=v;h[(frame-1)*width+9+4*axis+j][axis]+=v;}}
        }
        std::array<Row,2> observation{Row(dimension),Row(dimension)};Pair prediction=offset;
        for(size_t i=0;i<n;++i)for(size_t a=0;a<2;++a){prediction[a]+=h[i][a]*estimate[i];
            for(size_t u=0;u<dimension;++u)observation[a][u]+=h[i][a]*error[i][u];}
        for(size_t a=0;a<2;++a)observation[a][base_noise+2*fused+a]=.003;
        Noise innovation{};
        for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t u=0;u<dimension;++u)innovation[a][b]+=observation[a][u]*observation[b][u];
        const auto& s=innovation;const double det=s[0][0]*s[1][1]-s[0][1]*s[1][0];check(det>0,"oracle innovation positive");
        for(size_t i=0;i<active;++i)if(i%width<9){Pair ph{};
            for(size_t a=0;a<2;++a)for(size_t u=0;u<dimension;++u)ph[a]+=error[i][u]*observation[a][u];
            gain[i]={(ph[0]*s[1][1]-ph[1]*s[0][1])/det,(ph[1]*s[0][0]-ph[0]*s[1][0])/det};}
        for(size_t i=0;i<n;++i)for(size_t a=0;a<2;++a){estimate[i]+=gain[i][a]*(packet.mean_rate[a]-prediction[a]);
            for(size_t u=0;u<dimension;++u)error[i][u]-=gain[i][a]*observation[a][u];}
        ++fused;
    }
    double compare(const ExposureFilter& filter)const{
        const auto snapshot=filter.momentAudit();const size_t retained=(snapshot.dimension-kExposureParameterSize)/width,live_active=retained*width;
        check(snapshot.stride==width&&retained>0&&retained<=knots&&snapshot.dimension==live_active+kExposureParameterSize,"full clone/product/parameter dimensions");
        const auto original=[&](size_t i){return i<live_active?i+(knots-retained)*width:active+i-live_active;};
        double worst=0;for(size_t i=0;i<snapshot.dimension;++i)for(size_t j=0;j<snapshot.dimension;++j)
            worst=std::max(worst,std::abs(covariance(original(i),original(j))-snapshot.covariance[i*snapshot.dimension+j]));
        check(worst<1e-10,"full covariance vs original primitive oracle");const auto state=filter.state();
        for(size_t i=0;i<6;++i)near(state.x[i],estimate[(knots-1)*width+i],1e-10,"mean vs independent raw-image/Schmidt update");
        for(size_t i=0;i<4;++i){const size_t row=(knots-1)*width+i;const auto& m=snapshot.marginals[i];
            for(size_t z=0;z<2;++z)near(m.c[z],error[row][z],1e-10,"conditional mean coefficients retained");
            double v0=error[row][2]*error[row][2]+error[row][3]*error[row][3];Pair cross{};Noise gram{};
            for(size_t u=0;u<motion_noise;++u){const double v=error[row][4+u];v0+=v*v;
                for(size_t a=0;a<2;++a){const double p=error[row][4+motion_noise+a*motion_noise+u];cross[a]+=v*p;
                    for(size_t b=0;b<2;++b)gram[a][b]+=p*error[row][4+motion_noise+b*motion_noise+u];}}
            for(size_t u=base_noise;u<dimension;++u)v0+=error[row][u]*error[row][u];
            near(m.v0,v0,1e-10,"conditional base variance");
            for(size_t a=0;a<2;++a){near(m.cross[a],cross[a],1e-10,"conditional linear variance");
                for(size_t b=0;b<2;++b)near(m.gram[a][b],gram[a][b],1e-10,"conditional quadratic variance");}
        }
        return worst;
    }
};
struct Result {State state;ExposureBounds bounds;ExposureMomentAudit audit;double error=0;};
Result replay(const std::array<unsigned,4>& ordering){
    ExposureFilter f(settings());check(initialize(f),"product initialization");
    const auto parameters=f.parameters().covariance;
    for(size_t i=1;i<=steps;++i)check(f.predict(knot(i)),"product prediction");
    DenseOracle oracle;Result result;result.error=oracle.compare(f);std::vector<unsigned> accepted;
    for(unsigned index:ordering){const auto e=exposure(index+1,index,index+2);
        check(f.update(e,knot(steps).acquisition_us),"delayed/overlapping product factor accepted");
        accepted.push_back(index);std::sort(accepted.begin(),accepted.end());
        // Rebuild independently from the original primitive trajectory, NOT
        // from the corrected oracle or any filter replay checkpoint.
        DenseOracle canonical;for(unsigned item:accepted)canonical.update(item,item+2,exposure(item+1,item,item+2));
        result.error=std::max(result.error,canonical.compare(f));check(f.fullCovarianceValid(),"product full PSD");
        check(f.parameters().mean==ExposureParameterVector{}&&f.parameters().covariance==parameters,"gain/bias are not calibrated or averaged away");}
    result.state=f.state();result.audit=f.momentAudit();
    const auto bounds=f.bounds(knot(steps).acquisition_us);check(bounds.computed&&!bounds.confidence_qualified,"diagnostic-only non-Gaussian bounds");
    result.bounds=bounds;
    check(f.boundSnapshotMatches(bounds,knot(steps).acquisition_us),"fresh bound snapshot matches source/data revision");
    check(bounds.epoch==2&&bounds.calibration_revision==7&&bounds.gyro_stream==1&&bounds.flow_stream==2&&bounds.flow_sequence==4,
          "bounds bind actual epoch/calibration/source/last accepted identity");
    check(bounds.acquisition_us==knot(steps).acquisition_us&&bounds.last_flow_acquisition_us==knot(steps).acquisition_us&&bounds.accepted_exposures==4,
          "old arrivals cannot masquerade as new evidence");
    const auto snapshot=f.momentAudit();auto duplicate=exposure(1,0,2);duplicate.arrival_us=knot(steps).acquisition_us;
    check(f.update(duplicate)&&f.momentAudit().covariance==snapshot.covariance&&f.bounds(duplicate.arrival_us).accepted_exposures==4,
          "duplicate adds neither information nor freshness/accepted count");
    const auto expired=f.bounds(knot(steps).acquisition_us+50001);check(!expired.computed&&expired.acquisition_us==bounds.acquisition_us,"host age expires bound without changing acquisition");
    check(!f.boundSnapshotMatches(bounds,knot(steps).acquisition_us+50001),"cached bounds expire without any new packet");
    check(!f.bounds(knot(steps).acquisition_us-1).computed,"host time reversal cannot label bounds fresh");
    check(!f.bounds(knot(steps).acquisition_us,.05,3).computed&&!f.bounds(knot(steps).acquisition_us,0).computed,"invalid family risk rejected");
    duplicate.mean_rate[0]+=.01;check(!f.update(duplicate)&&!f.bounds(knot(steps).acquisition_us).computed,"altered duplicate fences model and bound");
    return result;
}
void fences(){
    const auto good=settings();auto s=good;s.prior.calibration_covariance[0][0]=1e-6;
    check(!ExposureFilter(s).start(knot(0)),"uncertain geometry unsupported, not silently first-order");
    s=good;s.gyro_error_std=.01;check(!ExposureFilter(s).start(knot(0)),"uncertain gyro unsupported");
    s=good;s.prior.initial_bias_std=.01;check(!ExposureFilter(s).start(knot(0)),"uncertain heading dynamics unsupported");
    s=good;s.maximum_knots=13;check(!ExposureFilter(s).start(knot(0)),"exact history allocation bounded");
    ExposureFilter f(good);check(initialize(f)&&f.predict(knot(1)),"fence initialization");
    check(!f.bounds(knot(1).acquisition_us).computed,"prior without flow is not usable bound evidence");
    auto e=exposure(1,0,1,1);e.independent_camera_noise=false;check(!f.update(e),"overlap requires explicitly independent image noise");
    e=exposure(1,0,1,1);e.start_us++;check(!f.update(e),"off-grid interval rejected");
    e=exposure(1,0,1,1);check(f.update(e)&&f.bounds(knot(1).acquisition_us).computed,"fresh exact factor permits diagnostic bound");
    const auto before=f.state();auto p=prior(knot(2),2);p.flow_error_cross[2][2]=1e-6;
    check(!f.reacquire(knot(2),p,knot(2).acquisition_us)&&f.state().epoch==before.epoch,"correlated restart rejected transactionally");
    check(f.reacquire(knot(2),prior(knot(2),2),knot(2).acquisition_us)&&!f.bounds(knot(2).acquisition_us).computed,"new origin requires new flow evidence");
    check(!f.update(e,knot(2).acquisition_us),"prior-epoch exposure cannot cross new origin");
    auto k=knot(3);k.calibration_revision++;check(!f.predict(k)&&!f.bounds(k.acquisition_us).computed,"revision change fences bounds");
    s=good;s.gaussian_consistency_oracle=false;ExposureFilter guarded(s);check(initialize(guarded)&&guarded.predict(knot(1)),"guard remains independent");
    e=exposure(1,0,1,1);e.mean_rate={1000,1000};check(!guarded.update(e)&&guarded.diagnostics().reason=="innovation_rejected","unchanged 9.21 guard");
    check(!guarded.bounds(knot(1).acquisition_us).computed&&!guarded.health(knot(1).acquisition_us).uncertainty_qualified,"guarded/rejected confidence not implicitly qualified");
    auto legacy=good;legacy.exact_known_geometry_products=false;ExposureFilter original(legacy);auto no_input=knot(0);no_input.known_world_acceleration={};
    check(original.start(no_input)&&!original.bounds(no_input.acquisition_us).computed,"old path cannot claim product bounds");
    ExposureFilter delayed(good);check(initialize(delayed),"delayed freshness setup");
    for(unsigned i=1;i<=4;++i)check(delayed.predict(knot(i)),"fresh gyro without fresh flow");
    e=exposure(1,0,1,4);check(delayed.update(e,knot(4).acquisition_us)&&!delayed.bounds(knot(4).acquisition_us).computed,
        "receipt of old factor cannot renew acquisition freshness");
    e=exposure(3,2,4,4);check(delayed.update(e,knot(4).acquisition_us),"newer factor accepted");
    const auto cache=delayed.bounds(knot(4).acquisition_us);check(cache.computed,"new factor creates diagnostic snapshot");
    e=exposure(2,1,2,4);check(delayed.update(e,knot(4).acquisition_us)&&!delayed.boundSnapshotMatches(cache,knot(4).acquisition_us),
        "older newly accepted factor invalidates cache despite unchanged newest acquisition/flow ID");
    const auto current=delayed.bounds(knot(4).acquisition_us);auto forged=current;forged.epoch++;
    check(!delayed.boundSnapshotMatches(forged,knot(4).acquisition_us),"epoch mismatch rejected");
    forged=current;forged.calibration_revision++;check(!delayed.boundSnapshotMatches(forged,knot(4).acquisition_us),"calibration mismatch rejected");
    auto changed=knot(5);changed.stream=99;check(!delayed.predict(changed)&&!delayed.boundSnapshotMatches(current,changed.acquisition_us),"source change invalidates existing bounds");
}
void boundedHistory(){
    auto small=settings(),large=small;small.maximum_knots=4;large.maximum_knots=10;
    ExposureFilter a(small),b(large);check(initialize(a)&&initialize(b),"bounded clone initialization");
    for(unsigned i=1;i<=24;++i){check(a.predict(knot(i))&&b.predict(knot(i)),"bounded clone prediction");
        auto e=exposure(i,i-1,i,i);check(a.update(e)&&b.update(e),"bounded clone correction");
        const auto sa=a.state(),sb=b.state();for(size_t j=0;j<6;++j){near(sa.x[j],sb.x[j],1e-9,"retirement retains current mean");
            for(size_t k=0;k<6;++k)near(sa.covariance[j][k],sb.covariance[j][k],1e-9,"retirement retains current covariance");}
        const auto ma=a.momentAudit(),mb=b.momentAudit();check(ma.dimension<=17*4+kExposureParameterSize,"coefficient memory bounded by clone count, not run length");
        for(size_t j=0;j<4;++j){near(ma.marginals[j].v0,mb.marginals[j].v0,1e-9,"retirement retains mixture base variance");
            for(size_t u=0;u<2;++u){near(ma.marginals[j].c[u],mb.marginals[j].c[u],1e-9,"retirement retains mixture mean");
                near(ma.marginals[j].cross[u],mb.marginals[j].cross[u],1e-9,"retirement retains conditional linear variance");
                for(size_t v=0;v<2;++v)near(ma.marginals[j].gram[u][v],mb.marginals[j].gram[u][v],1e-9,"retirement retains gain product correlation");}}
    }
    check(!a.update(exposure(1,0,1,24)),"retired factor cannot reappear as fresh");
}
double retiredPrimitiveOracle(){
    auto s=settings();s.maximum_knots=4;ExposureFilter f(s);check(initialize(f),"primitive retirement initialization");
    DenseOracle oracle;
    for(unsigned i=1;i<=steps;++i){check(f.predict(knot(i)),"primitive retirement prediction");
        if(i==1){const auto e=exposure(1,0,1,1);check(f.update(e),"early factor to be folded");oracle.update(0,1,e);}
        if(i>=3){const auto e=exposure(i-1,i-2,i,i);check(f.update(e),"overlapping factor across retirement");oracle.update(i-2,i,e);}}
    check(f.diagnostics().folded_factors==1&&f.diagnostics().pending_factors==3,"oracle actually tests prefix commit plus retained overlap");
    return oracle.compare(f);
}
}
int main(){try{
    fences();boundedHistory();double position_delta=0,velocity_delta=0,error=0;ExposureBounds sample;
    for(unsigned profile=0;profile<4;++profile){fixture_mixed_cadence=profile==3;
        fixture_cadence_us=std::array<uint64_t,4>{5000,10000,20000,20000}[profile];
        error=std::max(error,retiredPrimitiveOracle());
        const auto forward=replay({0,1,2,3});std::array<unsigned,4> ordering{0,1,2,3};
        if(profile==2)sample=forward.bounds;
        do{const auto candidate=replay(ordering);error=std::max({error,forward.error,candidate.error});
            position_delta=std::max(position_delta,std::hypot(forward.state.x[0]-candidate.state.x[0],forward.state.x[1]-candidate.state.x[1]));
            velocity_delta=std::max(velocity_delta,std::hypot(forward.state.x[2]-candidate.state.x[2],forward.state.x[3]-candidate.state.x[3]));
            check(candidate.state.x==forward.state.x&&candidate.audit.covariance==forward.audit.covariance,"bitwise arrival-order invariant state and full covariance");
            for(size_t j=0;j<4;++j){const auto& a=forward.audit.marginals[j];const auto& b=candidate.audit.marginals[j];
                check(a.c==b.c&&a.v0==b.v0&&a.cross==b.cross&&a.gram==b.gram,"bitwise arrival-order invariant conditional coefficients");
                check(candidate.bounds.intervals[j].lower==forward.bounds.intervals[j].lower&&candidate.bounds.intervals[j].upper==forward.bounds.intervals[j].upper,
                      "bitwise arrival-order invariant bound intervals");}
        }while(std::next_permutation(ordering.begin(),ordering.end()));}
    std::cout<<std::setprecision(12)<<"{\"status\":\"passed\",\"checks\":"<<checks<<",\"scope\":\"test_local_known_geometry_cloned_products\",\"dense_original_basis_max_error\":"
        <<error<<",\"arrival_order_position_difference_m\":"<<position_delta<<",\"arrival_order_velocity_difference_mps\":"<<velocity_delta
        <<",\"ordering_assumption\":\"bounded_canonical_end_time_replay\",\"cadence_profiles\":4,\"delayed_orders_audited\":96"
        <<",\"arrival_order_independence_qualified\":true,\"chronological_replay_required\":false"
        <<",\"bounded_history_updates\":24,\"posterior_confidence_qualified\":false,\"guarded_uncertainty_qualified\":false,\"control_qualified\":false"
        <<",\"sample_bounds\":{\"epoch\":"<<sample.epoch<<",\"calibration_revision\":"<<sample.calibration_revision
        <<",\"gyro_stream\":"<<sample.gyro_stream<<",\"gyro_sequence\":"<<sample.gyro_sequence<<",\"flow_stream\":"<<sample.flow_stream<<",\"flow_sequence\":"<<sample.flow_sequence
        <<",\"acquisition_us\":"<<sample.acquisition_us<<",\"last_flow_acquisition_us\":"<<sample.last_flow_acquisition_us
        <<",\"evaluated_host_us\":"<<sample.evaluated_host_us<<",\"accepted_exposures\":"<<sample.accepted_exposures<<",\"joint_risk\":"<<sample.joint_risk
        <<",\"family_coordinates\":"<<sample.family_coordinates<<",\"computed\":true,\"confidence_qualified\":false,\"intervals_px_py_vx_vy\":[";
    for(size_t i=0;i<4;++i){if(i)std::cout<<',';std::cout<<'['<<sample.intervals[i].lower<<','<<sample.intervals[i].upper<<']';}
    std::cout<<"]}}\n";
}catch(const std::exception& e){std::cerr<<e.what()<<" after "<<checks<<" checks\n";return 1;}}
