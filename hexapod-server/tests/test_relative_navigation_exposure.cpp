#include "support/relative_navigation_exposure.hpp"
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
using namespace test_local::relative_navigation;
namespace {
unsigned checks=0;
void check(bool v,const char* label){++checks;if(!v)throw std::runtime_error(label);}
void near(double a,double b,double tolerance,const char* label){check(std::abs(a-b)<=tolerance,label);}
ExposureSettings settings(){
    ExposureSettings s;s.prior.initial_velocity_std=.04;s.prior.initial_bias_std=0;
    s.gyro_error_model_qualified=true;
    s.prior.acceleration_density=.05;s.prior.gyro_density=0;s.prior.bias_walk_density=0;
    return s;
}
ExposureKnot knot(unsigned i,uint64_t step=20000){
    ExposureKnot k;k.stream=1;k.sequence=i+1;k.acquisition_us=1000000+i*step;
    k.mount.configured=true;k.acquisition_qualified=true;return k;
}
FlowExposure exposure(unsigned sequence,unsigned begin,unsigned end,unsigned arrival,uint64_t step=20000){
    FlowExposure e;e.stream=2;e.sequence=sequence;e.start_us=knot(begin,step).acquisition_us;
    e.end_us=knot(end,step).acquisition_us;e.arrival_us=knot(arrival,step).acquisition_us;
    e.interval_qualified=true;e.independent_camera_noise=true;return e;
}
EpochPrior epochPrior(const ExposureKnot& k,const ExposureSettings& s,uint64_t id=1){
    EpochPrior p;p.source=EpochPriorSource::IndependentSyntheticOracle;p.evidence_id=id;
    p.acquisition_us=k.acquisition_us;p.gyro_stream=k.stream;p.gyro_sequence=k.sequence;
    p.calibration_revision=k.calibration_revision;
    p.covariance[2][2]=p.covariance[3][3]=s.prior.initial_velocity_std*s.prior.initial_velocity_std;
    p.covariance[5][5]=s.prior.initial_bias_std*s.prior.initial_bias_std;
    for(size_t i=6;i<9;++i)p.covariance[i][i]=s.gyro_error_std*s.gyro_error_std;
    return p;
}
double positionCovariance(double t,double u,double velocity_variance,double acceleration_variance){
    const double m=std::min(t,u);
    return velocity_variance*t*u+acceleration_variance*(t*u*m-(t+u)*m*m/2+m*m*m/3);
}
void overlapOracle(){
    const auto s=settings();ExposureFilter ordered(s),reverse(s);
    check(ordered.start(knot(0))&&reverse.start(knot(0)),"overlap start");
    for(unsigned i=1;i<=3;++i)check(ordered.predict(knot(i))&&reverse.predict(knot(i)),"overlap predict");
    const auto a=exposure(1,0,2,3),b=exposure(2,1,3,3);
    check(ordered.update(a)&&ordered.update(b)&&reverse.update(b)&&reverse.update(a),"overlap updates");
    // Independent dense Gaussian oracle for [p0,p1,p2,p3,v3,g1,g2,g3].
    constexpr size_t n=8;std::array<std::array<double,n>,n> prior{};
    const double dt=.02,vv=.04*.04,aa=.05*.05,gg=.015*.015,tau=.04;
    for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)prior[i][j]=positionCovariance(i*dt,j*dt,vv,aa);
    for(size_t i=0;i<4;++i)prior[4][i]=prior[i][4]=vv*i*dt+aa*i*i*dt*dt/2;
    prior[4][4]=vv+aa*3*dt;
    for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)prior[i+5][j+5]=gg*std::exp(-std::abs(double(i)-double(j))*dt/tau);
    std::array<std::array<double,n>,2> h{};
    h[0][0]=-1/(.17*2*dt);h[0][2]=-h[0][0];h[0][5]=h[0][6]=.5;
    h[1][1]=h[0][0];h[1][3]=-h[0][0];h[1][6]=h[1][7]=.5;
    std::array<std::array<double,2>,n> ph{};Noise innovation{{{.000009,0},{0,.000009}}};
    for(size_t i=0;i<n;++i)for(size_t j=0;j<2;++j)for(size_t k=0;k<n;++k)ph[i][j]+=prior[i][k]*h[j][k];
    for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)for(size_t k=0;k<n;++k)innovation[i][j]+=h[i][k]*ph[k][j];
    const double determinant=innovation[0][0]*innovation[1][1]-innovation[0][1]*innovation[1][0];
    const Noise inverse{{{innovation[1][1]/determinant,-innovation[0][1]/determinant},
                         {-innovation[1][0]/determinant,innovation[0][0]/determinant}}};
    const auto result=ordered.state(),backward=reverse.state();
    for(const auto& [i,si]:{std::pair<size_t,size_t>{3,0},{4,2}})for(const auto& [j,sj]:{std::pair<size_t,size_t>{3,0},{4,2}}){
        double expected=prior[i][j];for(size_t u=0;u<2;++u)for(size_t v=0;v<2;++v)expected-=ph[i][u]*inverse[u][v]*ph[j][v];
        near(result.covariance[si][sj],expected,1e-10,"closed-form overlapping correlated-gyro oracle");
    }
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)
        near(result.covariance[i][j],backward.covariance[i][j],1e-12,"linear delayed/reverse-arrival covariance");
    check(ordered.fullCovarianceValid()&&reverse.fullCovarianceValid(),"overlap full PSD");
    const auto saved=ordered.state();check(ordered.update(b),"duplicate exposure");
    near(saved.covariance[2][2],ordered.state().covariance[2][2],0,"duplicate cannot add information");
    auto bad=b;bad.mean_rate[0]=.01;check(!ordered.update(bad)&&ordered.diagnostics().reason=="reused_exposure_identity","changed duplicate rejected");
}
void fences(){
    auto s=settings();s.maximum_knots=4;s.history_us=40000;ExposureFilter f(s);
    auto unknown=s;unknown.gyro_error_model_qualified=false;
    check(!ExposureFilter(unknown).start(knot(0)),"unknown gyro filtering model rejected");
    check(f.start(knot(0)),"fence start");check(f.predict(knot(1)),"fence predict");
    auto e=exposure(1,0,1,1);e.interval_qualified=false;check(!f.update(e),"receipt alias rejected");
    e=exposure(1,0,1,1);e.independent_camera_noise=false;check(!f.update(e),"unknown shared photon noise rejected");
    e=exposure(1,0,1,1);e.start_us+=1;check(!f.update(e)&&f.diagnostics().reason=="unsupported_acquisition_grid","off-grid exposure rejected");
    e=exposure(1,0,1,1);e.camera_noise[0][0]=-1;check(!f.update(e),"negative camera covariance");
    e=exposure(1,0,1,1);e.mean_rate[0]=std::numeric_limits<double>::quiet_NaN();check(!f.update(e),"NaN exposure");
    e=exposure(1,0,1,1);e.mean_rate[0]=1000;const auto prior=f.state();
    check(!f.update(e)&&f.diagnostics().reason=="innovation_rejected","outlier consumed without correction");
    check(!f.state().valid&&!f.diagnostics().confidence_usable,"outlier quarantines candidate confidence");
    near(prior.covariance[2][2],f.state().covariance[2][2],0,"outlier preserves motion covariance");
    check(f.update(e)&&f.diagnostics().innovation_rejected==1,"outlier cannot be re-fused");
    for(unsigned i=2;i<=20;++i)check(f.predict(knot(i)),"bounded prediction");
    check(!f.state().valid&&!f.diagnostics().confidence_usable,"prediction cannot clear confidence quarantine");
    check(f.diagnostics().knots<=4,"bounded trajectory");
    check(!f.update(exposure(1,0,1,20)),"expired interval rejected");
    auto gap=knot(24);check(!f.predict(gap)&&!f.state().valid,"gyro gap fences continuity");
    check(!f.start(knot(24))&&!f.state().valid,"plain start cannot clear quarantine");
    check(f.reacquire(knot(24),epochPrior(knot(24),s),knot(24).acquisition_us)&&f.state().x[0]==0,"independent relative restart");
    check(!f.state().valid&&f.diagnostics().confidence_usable&&f.health(knot(24).acquisition_us).reason=="awaiting_flow_evidence",
          "new prior still needs new-epoch flow evidence");
    auto changed=knot(25);changed.stream=9;check(!f.predict(changed)&&!f.state().valid,"gyro source change");
    f=ExposureFilter(s);check(f.start(knot(0))&&f.predict(knot(1)),"separate source fixture");
    auto unqualified=knot(2);unqualified.acquisition_qualified=false;
    check(!f.predict(unqualified)&&!f.state().valid,"unqualified gyro timing rejected");
}
void recoveryContract(){
    auto s=settings();s.gyro_error_std=0;s.maximum_knots=6;s.history_us=60000;
    ExposureFilter f(s);check(f.start(knot(0)),"recovery start");
    check(!f.state().valid&&f.health(knot(0).acquisition_us).reason=="awaiting_flow_evidence","prior is not a flow reading");
    check(f.predict(knot(1))&&f.update(exposure(1,0,1,1)),"recovery initial evidence");
    const auto measurement_time=f.health(knot(1).acquisition_us).last_flow_acquisition_us;
    check(f.health(measurement_time).eligible&&!f.health(measurement_time).coasting,"fresh tracking health");
    check(!f.health(measurement_time).uncertainty_qualified,"availability cannot promote statistical qualification");
    check(f.health(measurement_time+50000).eligible&&f.health(measurement_time+50000).coasting,"inclusive coast boundary");
    check(!f.health(measurement_time+50001).eligible&&!f.state(measurement_time+50001).valid,
          "expired gyro cannot publish fresh state");
    check(f.predict(knot(2))&&f.update(exposure(1,0,1,1)),"duplicate during coast");
    check(f.health(knot(2).acquisition_us).last_flow_acquisition_us==measurement_time&&f.state().accepted_updates==1,
          "duplicate cannot renew flow evidence");
    for(unsigned i=3;i<=4;++i)check(f.predict(knot(i)),"dropout gyro prediction");
    check(f.fullCovarianceValid()&&!f.state().valid&&f.health(knot(4).acquisition_us).reason=="flow_unavailable",
          "gyro prediction cannot renew missing flow");
    check(f.health(knot(4).acquisition_us).last_flow_acquisition_us==measurement_time,"dropout keeps evidence timestamp");
    check(!f.health(knot(4).acquisition_us-1).eligible,"past host cannot publish newer acquisition");
    check(f.update(exposure(4,3,4,4))&&f.state().valid,"exogenous dropout can recover with actual evidence");
    const auto before=f.state();auto bad=exposure(5,3,4,4);bad.mean_rate[0]=1000;
    // Use a new time/identity for rejection, not a conflicting interval order.
    check(f.predict(knot(5)),"outlier gyro");bad=exposure(5,4,5,5);bad.mean_rate[0]=1000;
    check(!f.update(bad)&&!f.state().valid,"fault quarantines trajectory");
    const auto sticky=f.diagnostics().quarantine_reason;
    check(sticky=="innovation_rejected","quarantine cause preserved");
    for(unsigned i=6;i<=8;++i){
        check(f.predict(knot(i))&&f.update(exposure(i,i-1,i,i)),"diagnostic inliers continue after fault");
        check(!f.state().valid&&f.diagnostics().quarantine_reason==sticky,"three later inliers cannot recover confidence");
    }
    const auto quarantined=f.state();const auto next=knot(9);const auto prior=epochPrior(next,s);
    auto rejected_prior=[&](EpochPrior p,uint64_t now){
        check(!f.reacquire(next,p,now),"invalid reacquisition proof accepted");
        const auto after=f.state();
        check(after.epoch==quarantined.epoch&&after.x==quarantined.x&&after.covariance==quarantined.covariance&&
              !after.valid&&!f.diagnostics().confidence_usable,"invalid restart changed diagnostic epoch");
    };
    auto p=prior;p.source=EpochPriorSource::Unknown;rejected_prior(p,next.acquisition_us);
    p=prior;p.source=EpochPriorSource::ReusedFlowHistory;rejected_prior(p,next.acquisition_us);
    p=prior;p.evidence_id=0;rejected_prior(p,next.acquisition_us);
    p=prior;p.acquisition_us--;rejected_prior(p,next.acquisition_us);
    p=prior;p.gyro_stream++;rejected_prior(p,next.acquisition_us);
    p=prior;p.gyro_sequence++;rejected_prior(p,next.acquisition_us);
    p=prior;p.calibration_revision++;rejected_prior(p,next.acquisition_us);
    rejected_prior(prior,next.acquisition_us-1);rejected_prior(prior,next.acquisition_us+50001);
    p=prior;p.mean[2]=std::numeric_limits<double>::quiet_NaN();rejected_prior(p,next.acquisition_us);
    p=prior;p.covariance[2][2]=-1;rejected_prior(p,next.acquisition_us);
    p=prior;p.covariance[2][3]=.001;rejected_prior(p,next.acquisition_us);
    p=prior;p.mean[0]=before.x[0]+.1;rejected_prior(p,next.acquisition_us);
    p=prior;p.calibration_cross[2][0]=.01;rejected_prior(p,next.acquisition_us);
    auto old_prior=epochPrior(knot(8),s);
    check(!f.reacquire(knot(8),old_prior,next.acquisition_us),"same/old acquisition cannot reset epoch");
    check(!f.start(next)&&!f.state().valid,"start cannot relabel quarantined origin");
    check(f.reacquire(next,prior,next.acquisition_us),"declared independent prior can create a new epoch");
    check(f.state().epoch==quarantined.epoch+1&&f.state().x[0]==0&&f.state().x[1]==0&&
          f.state().accepted_updates==0&&!f.state().valid&&f.diagnostics().quarantine_reason.empty(),"new origin clears no blind displacement");
    check(!f.update(exposure(8,7,8,9)),"old-origin exposure cannot enter new epoch");
    check(f.predict(knot(10))&&f.update(exposure(10,9,10,10))&&f.state().valid,"new-origin flow eligible");
    p=epochPrior(knot(11),s);check(!f.reacquire(knot(11),p,knot(11).acquisition_us),"independent proof cannot be replayed");
    const auto stable=f.state();auto duplicate=exposure(10,9,10,10);duplicate.mean_rate[0]=.1;
    check(!f.update(duplicate)&&!f.state().valid&&!f.health(knot(10).acquisition_us).model_valid,
          "mutated identity fences model instead of merely skipping an outlier");
    check(f.state().x==stable.x,"identity fault did not alter diagnostic trajectory");
    p=epochPrior(knot(11),s,2);check(f.reacquire(knot(11),p,knot(11).acquisition_us),"new proof after identity fence");
    auto source=knot(12);source.stream=3;
    check(!f.predict(source)&&!f.state().valid,"source change requires epoch");
    source=knot(13);source.stream=3;p=epochPrior(source,s,3);
    check(f.reacquire(source,p,source.acquisition_us),"new source can bind independent epoch");
    auto ref=knot(14);ref.stream=3;ref.calibration_revision++;
    check(!f.predict(ref)&&!f.state().valid,"reference change requires separately qualified settings");

    // An unsafe correction is consumed exactly once too; new predictions may
    // change the candidate, but cannot give the same rejected factor a retry.
    auto oracle=s;oracle.gaussian_consistency_oracle=true;ExposureFilter unsafe(oracle);
    check(unsafe.start(knot(0))&&unsafe.predict(knot(1)),"unsafe-candidate fixture");
    auto extreme=exposure(1,0,1,1);extreme.mean_rate[0]=1000;
    check(!unsafe.update(extreme)&&unsafe.diagnostics().reason=="unsafe_candidate","unsafe correction rejected");
    check(unsafe.predict(knot(2))&&unsafe.update(extreme)&&unsafe.state().accepted_updates==0&&
          !unsafe.state().valid&&unsafe.diagnostics().quarantine_reason=="unsafe_candidate","unsafe factor consumed without retry/renewal");

    auto correlated=s;correlated.prior.calibration_revision=7;correlated.prior.calibration_covariance[0][0]=.002*.002;
    auto k0=knot(0);k0.calibration_revision=7;ExposureFilter joint(correlated);
    check(joint.start(k0),"joint prior initialization");
    auto k1=knot(1);k1.calibration_revision=7;auto full=epochPrior(k1,correlated);
    full.covariance[2][3]=full.covariance[3][2]=.0002;full.calibration_cross[2][0]=.00001;
    check(joint.reacquire(k1,full,k1.acquisition_us)&&joint.fullCovarianceValid(),"qualified full joint prior accepted");
    near(joint.state().covariance[2][3],.0002,0,"independent velocity cross covariance retained");
    near(joint.state().calibration_cross[2][0],.00001,0,"independent parameter cross covariance retained");
    check(joint.state().calibration_covariance==correlated.prior.calibration_covariance,"recovery cannot relearn calibration prior");
    for(uint64_t step:{5000ULL,10000ULL,20000ULL}){
        ExposureFilter cadence(s);check(cadence.start(knot(0,step))&&cadence.predict(knot(1,step))&&
            cadence.update(exposure(1,0,1,1,step)),"cadence lifecycle initialization");
        const unsigned last=1+50000/step;
        for(unsigned i=2;i<=last;++i)check(cadence.predict(knot(i,step)),"cadence coast prediction");
        const uint64_t deadline=knot(1,step).acquisition_us+50000;
        check(cadence.state(deadline).valid&&!cadence.state(deadline+1).valid,"flow freshness is elapsed time, not callback count");
    }
}
template<size_t N>double nees(const State& state,const std::array<double,N>& truth,const std::array<size_t,N>& index){
    std::array<std::array<double,N+1>,N> a{};std::array<double,N> error{};
    for(size_t i=0;i<N;++i){error[i]=truth[i]-state.x[index[i]];for(size_t j=0;j<N;++j)a[i][j]=state.covariance[index[i]][index[j]];a[i][N]=error[i];}
    for(size_t k=0;k<N;++k){
        size_t pivot=k;for(size_t i=k+1;i<N;++i)if(std::abs(a[i][k])>std::abs(a[pivot][k]))pivot=i;
        check(std::abs(a[pivot][k])>1e-18,"NEES invertible");std::swap(a[k],a[pivot]);
        const double scale=a[k][k];for(size_t j=k;j<=N;++j)a[k][j]/=scale;
        for(size_t i=0;i<N;++i)if(i!=k){const double factor=a[i][k];for(size_t j=k;j<=N;++j)a[i][j]-=factor*a[k][j];}
    }
    double result=0;for(size_t i=0;i<N;++i)result+=error[i]*a[i][N];
    check(std::isfinite(result)&&result>=0,"NEES finite");return result;
}
struct Score {
    double nis{},nees{},coverage{},position_error{},usable_fraction{};
    double eligible_nees{},eligible_coverage{},eligible_position_error{};
    uint64_t eligible_count{},rejections{},reacquisitions{},flow_unavailable_steps{};
};
enum class Fault { None, Spike, Burst, SmallBias, Dropout };
Score matchedAcceleration(unsigned seeds,bool instantaneous,bool gaussian_oracle=true,
                          Fault fault=Fault::None,bool independent_recovery=false){
    Score score;constexpr double dt=.02;constexpr unsigned steps=50;
    for(unsigned seed=0;seed<seeds;++seed){
        std::mt19937 random(11000+seed);std::normal_distribution<double> normal(0,1);
        auto s=settings();s.gyro_error_std=0;s.maximum_knots=4;s.history_us=40000;
        s.gaussian_consistency_oracle=gaussian_oracle;
        ExposureFilter f(s);check(f.start(knot(0)),"matched acceleration start");
        auto point_settings=s.prior;point_settings.initial_bias_std=point_settings.bias_walk_density=point_settings.gyro_density=1e-7;
        Filter point(point_settings);check(point.start({1,1,1000000,0}),"instantaneous negative start");
        Vec3 position{},origin{},velocity{.04*normal(random),.04*normal(random),0};double nis_sum=0;unsigned nis_count=0;
        std::mt19937 prior_random(73000+seed);std::normal_distribution<double> prior_normal(0,1);
        bool confidence_before_dropout=true;
        for(unsigned i=1;i<=steps;++i){
            const Vec3 before=position;const double sigma=s.prior.acceleration_density*std::sqrt(dt);
            for(unsigned axis=0;axis<2;++axis){
                const double w=normal(random),bridge=normal(random);
                double& p=axis?position.y:position.x;double& v=axis?velocity.y:velocity.x;
                p+=v*dt+sigma*dt*(.5*w+bridge/std::sqrt(12));v+=sigma*w;
            }
            auto e=exposure(i,i-1,i,i);
            e.mean_rate={(position.x-before.x)/(.17*dt)+.003*normal(random),
                        -(position.y-before.y)/(.17*dt)+.003*normal(random)};
            if(independent_recovery&&i==31){
                auto prior=epochPrior(knot(i),s);prior.covariance[2][2]=prior.covariance[3][3]=.02*.02;
                prior.mean[2]=velocity.x+.02*prior_normal(prior_random);
                prior.mean[3]=velocity.y+.02*prior_normal(prior_random);
                const auto old_epoch=f.state().epoch;
                check(f.reacquire(knot(i),prior,knot(i).acquisition_us),"synthetic independent reacquisition");
                check(f.state().epoch==old_epoch+1&&f.state().x[0]==0&&!f.state().valid,"recovery starts a new relative segment");
                origin=position;++score.reacquisitions;continue; // The crossing exposure belongs to the old origin.
            }
            check(f.predict(knot(i)),"matched acceleration prediction");
            if(fault==Fault::Dropout&&i==20)confidence_before_dropout=f.diagnostics().confidence_usable;
            if(fault==Fault::Dropout&&i>=20&&i<=25){
                if(i>=22){
                    check(!f.state().valid&&!f.health(knot(i).acquisition_us).flow_fresh,"missing flow never renewed by gyro");
                    ++score.flow_unavailable_steps;
                }
                check(f.diagnostics().confidence_usable==confidence_before_dropout,"exogenous missing data cannot invent a rejection event");
                continue;
            }
            const bool gross_fault=(fault==Fault::Spike&&i==20)||(fault==Fault::Burst&&i>=20&&i<=24);
            if(gross_fault)e.mean_rate[0]+=4;
            if(fault==Fault::SmallBias&&i>=20)e.mean_rate[0]+=.02; // Deliberately inside ordinary innovation noise.
            const auto rejections_before=f.diagnostics().innovation_rejected;
            const bool accepted=f.update(e);check(accepted||f.diagnostics().reason=="innovation_rejected","matched finite exposure");
            score.rejections+=f.diagnostics().innovation_rejected-rejections_before;
            if(gross_fault)check(!accepted&&!f.state().valid,"gross contamination was not quarantined");
            if(instantaneous){
                check(point.predict({1,i+1,knot(i).acquisition_us,0}),"negative endpoint prediction");
                Flow z;z.stream=2;z.sequence=i;z.acquisition_us=knot(i).acquisition_us;
                z.level_body_velocity_mps={e.mean_rate[0]*.17,-e.mean_rate[1]*.17};
                z.noise={{{.000009*.17*.17,0},{0,.000009*.17*.17}}};
                const bool point_ok=point.update(z);check(point_ok||point.reason()=="innovation_rejected","negative endpoint finite");
                check(point.lastUpdateNis().has_value(),"negative endpoint NIS available");
            }
            nis_sum+=instantaneous?*point.lastUpdateNis():f.diagnostics().nis;++nis_count;
        }
        const auto state=instantaneous?point.state():f.state();
        score.usable_fraction+=state.valid?1:0;
        const double value=nees<4>(state,{position.x-origin.x,position.y-origin.y,velocity.x,velocity.y},{0,1,2,3});
        const double coverage=value<=9.4877?1:0,error=std::hypot(state.x[0]-(position.x-origin.x),state.x[1]-(position.y-origin.y));
        score.nees+=value;score.coverage+=coverage;score.nis+=nis_sum/nis_count;
        score.position_error+=error;
        if(state.valid){++score.eligible_count;score.eligible_nees+=value;score.eligible_coverage+=coverage;score.eligible_position_error+=error;}
        check(f.fullCovarianceValid(),"matched full PSD");
    }
    score.nis/=seeds;score.nees/=seeds;score.coverage/=seeds;score.position_error/=seeds;score.usable_fraction/=seeds;
    if(score.eligible_count){score.eligible_nees/=score.eligible_count;score.eligible_coverage/=score.eligible_count;
        score.eligible_position_error/=score.eligible_count;}
    return score;
}
void print(const char* label,const Score& s){
    std::cout<<",\""<<label<<"\":{\"mean_nis_2d\":"<<s.nis<<",\"joint_nees_4d\":"<<s.nees
             <<",\"joint_95_coverage\":"<<s.coverage<<",\"mean_position_error_m\":"<<s.position_error
             <<",\"candidate_usable_fraction\":"<<s.usable_fraction
             <<",\"innovation_rejections\":"<<s.rejections<<",\"independent_reacquisitions\":"<<s.reacquisitions
             <<",\"flow_unavailable_steps\":"<<s.flow_unavailable_steps<<",\"eligible_population\":{\"count\":"<<s.eligible_count
             <<",\"joint_nees_4d\":";
    if(s.eligible_count)std::cout<<s.eligible_nees;else std::cout<<"null";
    std::cout<<",\"joint_95_coverage\":";if(s.eligible_count)std::cout<<s.eligible_coverage;else std::cout<<"null";
    std::cout<<",\"mean_position_error_m\":";if(s.eligible_count)std::cout<<s.eligible_position_error;else std::cout<<"null";
    std::cout<<"}}";
}
struct Scene {Vec3 p,v,angles,rates;};
Scene scene(double t){
    return {{.08*t+.004*std::sin(3*t),.04*t+.003*(1-std::cos(2*t)),.17+.003*std::sin(3*t)},
            {.08+.012*std::cos(3*t),.04+.006*std::sin(2*t),.009*std::cos(3*t)},
            {.04*std::sin(3*t),.035*std::cos(2*t),.16*t+.02*(1-std::cos(3*t))},
            {.12*std::cos(3*t),-.07*std::sin(2*t),.16+.06*std::sin(3*t)}};
}
std::array<double,2> independentImage(double start,double end,const hexapod_bridge::flow::Mount& mount){
    std::array<double,2> result{};
    // Independent world-frame ray/image quadrature, not the filter's midpoint model.
    constexpr unsigned n=32;
    const auto vector=[](const std::array<double,3>& a){return Vec3{a[0],a[1],a[2]};};
    const auto dot=[](const Vec3& a,const Vec3& b){return a.x*b.x+a.y*b.y+a.z*b.z;};
    for(unsigned i=0;i<n;++i){
        const auto s=scene(start+(i+.5)*(end-start)/n);
        const auto r=Mat3::rotZ(s.angles.z)*Mat3::rotY(s.angles.y)*Mat3::rotX(s.angles.x);
        const auto omega=r*eulerRatesToBodyAngularRate({s.angles.x,s.angles.y,s.angles.z},s.rates).raw();
        const auto beam=r*vector(hexapod_bridge::flow::beam(mount)),offset=r*vector(mount.position_m);
        const double range=(s.p.z+offset.z)/(-beam.z);
        const auto velocity=s.v+cross(omega,offset)+cross(omega,beam)*range;
        result[0]+=dot(velocity,r*vector(mount.x))/range/n;result[1]+=dot(velocity,r*vector(mount.y))/range/n;
    }
    return result;
}
std::array<double,3> changingMotion(){
    double worst_error=0,worst_delayed=0,worst_yaw=0;
    for(uint64_t step:{5000ULL,10000ULL,20000ULL}){
        auto s=settings();s.prior.initial_velocity_std=.2;s.prior.acceleration_density=.08;
        s.prior.calibration_revision=7;s.prior.calibration_covariance[0][0]=.002*.002;
        s.prior.calibration_covariance[7][7]=s.prior.calibration_covariance[8][8]=.002*.002;
        std::vector<ExposureKnot> knots;std::vector<FlowExposure> packets;
        const unsigned count=2000000/step;
        for(unsigned i=0;i<=count;++i){
            auto k=knot(i,step);const double end=i*step*1e-6,begin=i?(i-1)*step*1e-6:0;
            const auto actual=scene(end);k.roll=actual.angles.x;k.pitch=actual.angles.y;k.height_m=actual.p.z;
            k.vertical_velocity_mps=actual.v.z;k.calibration_revision=7;k.mount.position_m={.032,-.021,.015};
            if(i)for(unsigned q=0;q<16;++q){
                const auto value=scene(begin+(q+.5)*(end-begin)/16);
                const auto omega=eulerRatesToBodyAngularRate({value.angles.x,value.angles.y,value.angles.z},value.rates).raw();
                k.body_gyro=k.body_gyro+omega*(1./16);
            }
            knots.push_back(k);
            if(i*step>=40000&&i*step%20000==0){
                auto e=exposure(unsigned(packets.size()+1),i-40000/step,i,i,step);
                e.calibration_revision=7;e.mean_rate=independentImage(end-.04,end,k.mount);packets.push_back(e);
            }
        }
        ExposureFilter ordered(s),delayed(s);check(ordered.start(knots[0])&&delayed.start(knots[0]),"changing-motion start");
        size_t immediate=0,queued=0;
        for(unsigned host=1;host<=count+2;++host){
            if(host<=count)check(ordered.predict(knots[host]),"changing-motion prediction");
            // Known one-knot gyro latency; original acquisition stamps retained.
            if(host>1&&host-1<=count)check(delayed.predict(knots[host-1]),"delayed gyro acquisition");
            const uint64_t now=knot(host,step).acquisition_us;
            while(immediate<packets.size()&&packets[immediate].end_us<=now){
                auto e=packets[immediate++];check(ordered.update(e,now),"changing-motion exposure");
            }
            while(queued<packets.size()&&packets[queued].end_us+2*step<=now){
                auto e=packets[queued++];e.arrival_us=e.end_us+2*step;
                check(delayed.update(e,now),"known delayed gyro/flow exposure");
            }
        }
        check(queued==packets.size(),"delayed exposure queue drained");
        const auto a=ordered.state(),b=delayed.state();const auto truth=scene(2);
        worst_error=std::max(worst_error,std::hypot(a.x[0]-truth.p.x,a.x[1]-truth.p.y));
        worst_delayed=std::max(worst_delayed,std::hypot(a.x[0]-b.x[0],a.x[1]-b.x[1]));
        worst_yaw=std::max(worst_yaw,std::abs(shortestAngleDeltaRad(truth.angles.z,a.x[4])));
        check(a.acquisition_us==knot(count,step).acquisition_us&&b.acquisition_us==a.acquisition_us,"receipt cannot freshen motion epoch");
        check(a.calibration_covariance==s.prior.calibration_covariance&&b.calibration_covariance==s.prior.calibration_covariance,"changing-motion consider prior stays fixed");
        check(ordered.fullCovarianceValid()&&delayed.fullCovarianceValid(),"changing-motion full PSD");
    }
    check(worst_error<.008,"changing-motion position envelope");
    check(worst_delayed<.001,"changing-motion delayed EKF envelope");
    check(worst_yaw<.01,"changing-motion heading envelope");
    return {worst_error,worst_delayed,worst_yaw};
}
std::array<double,2> coloredGyro(unsigned seeds,bool incorrect_iid){
    double heading_nees=0,coverage=0;constexpr double dt=.02,tau=.08,stddev=.015;
    for(unsigned seed=0;seed<seeds;++seed){
        std::mt19937 random(45000+seed);std::normal_distribution<double> normal(0,1);
        auto s=settings();s.history_us=60000;s.maximum_knots=6;s.gyro_correlation_s=incorrect_iid?0:tau;
        s.gaussian_consistency_oracle=true;
        ExposureFilter f(s);Vec3 error{stddev*normal(random),stddev*normal(random),stddev*normal(random)};
        auto first=knot(0);first.body_gyro=error;check(f.start(first),"colored source start");
        Vec3 position{},velocity{.04*normal(random),.04*normal(random),0};
        std::vector<Vec3> positions{position};
        for(unsigned i=1;i<=50;++i){
            const double rho=std::exp(-dt/tau),sigma=stddev*std::sqrt(1-rho*rho);
            error=error*rho+Vec3{sigma*normal(random),sigma*normal(random),sigma*normal(random)};
            for(unsigned axis=0;axis<2;++axis){
                const double w=normal(random),bridge=normal(random),a=s.prior.acceleration_density*std::sqrt(dt);
                double& p=axis?position.y:position.x;double& v=axis?velocity.y:velocity.x;
                p+=v*dt+a*dt*(.5*w+bridge/std::sqrt(12));v+=a*w;
            }
            positions.push_back(position);auto input=knot(i);input.body_gyro=error;
            check(f.predict(input),"colored source prediction");
            if(i>=2){
                auto e=exposure(i-1,i-2,i,i);
                e.mean_rate={(position.x-positions[i-2].x)/(.17*2*dt)+.003*normal(random),
                            -(position.y-positions[i-2].y)/(.17*2*dt)+.003*normal(random)};
                check(f.update(e),"overlapping colored exposure finite");
            }
        }
        const auto state=f.state();const double value=state.x[4]*state.x[4]/state.covariance[4][4];
        check(std::isfinite(value),"colored heading NEES finite");heading_nees+=value;coverage+=value<=3.8415?1:0;
    }
    return {heading_nees/seeds,coverage/seeds};
}
}
int main(){try{
    overlapOracle();fences();recoveryContract();
    const auto changing=changingMotion();
    const auto colored=coloredGyro(128,false),iid=coloredGyro(128,true);
    constexpr unsigned seeds=256;
    const auto matched=matchedAcceleration(seeds,false),incorrect=matchedAcceleration(seeds,true),guarded=matchedAcceleration(seeds,false,false);
    constexpr unsigned fault_seeds=128;
    const auto spike=matchedAcceleration(fault_seeds,false,false,Fault::Spike);
    const auto burst=matchedAcceleration(fault_seeds,false,false,Fault::Burst);
    const auto biased=matchedAcceleration(fault_seeds,false,false,Fault::SmallBias);
    const auto dropout=matchedAcceleration(fault_seeds,false,false,Fault::Dropout);
    const auto recovered=matchedAcceleration(fault_seeds,false,false,Fault::Spike,true);
    const auto still_biased=matchedAcceleration(fault_seeds,false,false,Fault::SmallBias,true);
    check(matched.nees>3.2&&matched.nees<4.8,"matched stochastic acceleration covariance");
    check(std::abs(matched.coverage-.95)<3*std::sqrt(.95*.05/seeds),"matched stochastic 95 coverage");
    check(incorrect.nees>guarded.nees*2,"same-guard instantaneous exposure negative control");
    check(colored[0]<2&&iid[0]>colored[0]*1.5,"colored gyro correlation is not independent sample noise");
    check(spike.usable_fraction==0&&spike.rejections>=fault_seeds,"spikes remain quarantined");
    check(burst.usable_fraction==0&&burst.rejections>=5*fault_seeds,"burst remains quarantined");
    check(dropout.flow_unavailable_steps==4*fault_seeds&&dropout.usable_fraction>0,"dropout availability truthfully recovered");
    check(recovered.reacquisitions==fault_seeds&&recovered.usable_fraction>0,"independent new epochs restore availability");
    check(biased.nees>4*guarded.nees&&biased.eligible_count>0,"small persistent bias is a required undetected-fault negative control");
    check(still_biased.nees>4*recovered.nees&&still_biased.eligible_count>0,"epoch reset cannot cure an ongoing in-band bias");
    std::cout<<std::setprecision(12)<<"{\"status\":\"passed\",\"scope\":\"test_local_raw_exposure_cloned_trajectory\","
             <<"\"control_qualified\":false,\"shadow_integrated\":false,\"seeds_per_case\":"<<seeds<<",\"checks\":"<<checks;
    std::cout<<",\"recovery_contract\":{\"flow_age_limit_us\":50000,\"gyro_age_limit_us\":50000,\"innovation_gate\":9.21,"
             <<"\"plain_restart_allowed\":false,\"independent_prior_source\":\"generated_test_oracle_only\","
             <<"\"physical_prior_available\":false,\"persistent_flow_bias_qualified\":false}";
    print("matched_acceleration_gaussian_oracle",matched);print("incorrect_instantaneous",incorrect);print("guarded_gaussian_tails",guarded);
    std::cout<<",\"contamination\":{\"seeds_per_case\":"<<fault_seeds;
    print("isolated_spike",spike);print("fault_burst",burst);print("small_persistent_bias",biased);
    print("exogenous_dropout",dropout);print("independent_new_epoch",recovered);
    print("ongoing_bias_after_new_epoch",still_biased);std::cout<<'}';
    std::cout<<",\"changing_motion\":{\"worst_position_error_m\":"<<changing[0]<<",\"worst_delayed_difference_m\":"<<changing[1]
             <<",\"worst_heading_error_rad\":"<<changing[2]<<"},\"colored_gyro\":{\"seeds\":128,\"heading_nees\":"<<colored[0]
             <<",\"heading_95_coverage\":"<<colored[1]<<"},\"incorrect_iid_gyro\":{\"heading_nees\":"<<iid[0]
             <<",\"heading_95_coverage\":"<<iid[1]<<"},\"guarded_uncertainty_qualified\":false}\n";
}catch(const std::exception& e){std::cerr<<e.what()<<" after "<<checks<<" checks\n";return 1;}}
