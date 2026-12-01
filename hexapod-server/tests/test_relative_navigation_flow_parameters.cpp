#include "support/relative_navigation_exposure.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <utility>
using namespace test_local::relative_navigation;
namespace {
unsigned checks=0;
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
void near(double a,double b,double tolerance,const char* why){check(std::abs(a-b)<=tolerance,why);}
ExposureSettings settings(const FlowErrorCovariance& covariance={}){
    ExposureSettings s;s.prior.initial_velocity_std=.02;s.prior.initial_bias_std=0;
    s.prior.acceleration_density=s.prior.gyro_density=s.prior.bias_walk_density=0;
    s.gyro_error_std=0;s.gyro_error_model_qualified=true;s.gaussian_consistency_oracle=true;
    s.maximum_knots=4;s.history_us=40000;s.prior.calibration_revision=7;
    s.flow_error_model_qualified=true;s.flow_error_covariance=covariance;return s;
}
ExposureKnot knot(unsigned i,uint64_t step=20000){
    ExposureKnot k;k.stream=1;k.sequence=i+1;k.acquisition_us=1000000+i*step;
    k.calibration_revision=7;k.acquisition_qualified=true;k.mount.configured=true;return k;
}
FlowExposure exposure(unsigned i,uint64_t step=20000){
    FlowExposure e;e.stream=2;e.sequence=i;e.start_us=knot(i-1,step).acquisition_us;
    e.end_us=e.arrival_us=knot(i,step).acquisition_us;e.calibration_revision=7;
    e.interval_qualified=e.independent_camera_noise=true;return e;
}
EpochPrior prior(const ExposureKnot& k,double velocity_std,uint64_t id){
    EpochPrior p;p.source=EpochPriorSource::IndependentSyntheticOracle;p.evidence_id=id;
    p.acquisition_us=k.acquisition_us;p.gyro_stream=k.stream;p.gyro_sequence=k.sequence;p.calibration_revision=7;
    p.covariance[2][2]=p.covariance[3][3]=velocity_std*velocity_std;return p;
}
ExposureParameterCovariance parameterPrior(const ExposureSettings& s){
    ExposureParameterCovariance p{};
    for(size_t i=0;i<kCalibrationSize;++i){
        for(size_t j=0;j<kCalibrationSize;++j)p[i][j]=s.prior.calibration_covariance[i][j];
        for(size_t j=0;j<4;++j)p[i][kCalibrationSize+j]=p[kCalibrationSize+j][i]=s.geometry_flow_cross[i][j];
    }
    for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)p[kCalibrationSize+i][kCalibrationSize+j]=s.flow_error_covariance[i][j];
    return p;
}
FlowErrorCovariance covarianceFrom(const FlowErrorCovariance& l){
    FlowErrorCovariance p{};
    for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)for(size_t u=0;u<4;++u)p[i][j]+=l[i][u]*l[j][u];
    return p;
}
void validation(){
    FlowErrorCovariance p{};p[0][0]=.02*.02;
    auto s=settings(p),bad=s;bad.flow_error_model_qualified=false;
    check(!ExposureFilter(bad).start(knot(0)),"nonzero flow prior needs declared model");
    bad=s;bad.prior.calibration_revision=0;auto no_revision=knot(0);no_revision.calibration_revision=0;
    check(!ExposureFilter(bad).start(no_revision),"persistent flow prior needs revision");
    bad=s;bad.flow_error_covariance[1][1]=-1;check(!ExposureFilter(bad).start(knot(0)),"negative flow variance");
    bad=s;bad.flow_error_covariance[0][1]=.0001;check(!ExposureFilter(bad).start(knot(0)),"asymmetric flow covariance");
    bad=s;bad.flow_error_covariance[0][0]=std::numeric_limits<double>::quiet_NaN();
    check(!ExposureFilter(bad).start(knot(0)),"nonfinite flow prior");
    bad=s;bad.flow_error_covariance[0][0]=.1*.1;
    check(ExposureFilter(bad).start(knot(0)),"declared std boundary uses consistent squared units");
    bad.flow_error_covariance[0][0]+=1e-10;check(!ExposureFilter(bad).start(knot(0)),"flow prior outside declared test domain");
    s.prior.calibration_covariance[0][0]=.002*.002;s.geometry_flow_cross[0][0]=.00001;
    ExposureFilter f(s);check(f.start(knot(0)),"valid correlated geometry/flow prior");
    check(f.parameters().covariance==parameterPrior(s)&&f.fullCovarianceValid(),"full 13-parameter prior preserved");
    bad=s;bad.geometry_flow_cross[0][0]=.001;
    check(!ExposureFilter(bad).start(knot(0)),"marginal PSD does not excuse invalid geometry/flow joint covariance");
    auto next=knot(1);auto init=prior(next,.02,1);init.flow_error_cross[2][0]=.000001;
    check(f.reacquire(next,init,next.acquisition_us)&&f.fullCovarianceValid(),"valid motion/flow cross prior");
    near(f.parameters().motion_cross[2][kCalibrationSize],.000001,0,"motion/flow cross retained");
    next=knot(2);init=prior(next,.02,2);init.flow_error_cross[2][0]=.1;
    const auto saved=f.state();check(!f.reacquire(next,init,next.acquisition_us),"invalid motion/flow joint prior");
    check(f.state().epoch==saved.epoch&&f.state().covariance==saved.covariance,"invalid prior did not replace epoch");
    auto changed=knot(2);changed.calibration_revision++;
    check(!f.predict(changed)&&!f.state().valid,"flow-prior revision cannot silently change");
}

// Independent dense oracle built from original error basis + every white-noise
// coefficient, NOT the cloned filter's recursive covariance update. Bias-only
// is exact linear Gaussian; scale compares the same local linearization only.
struct Oracle {
    static constexpr size_t n=8,latent=6; // px,py,vx,vy,bias xy,gain xy.
    using Matrix=std::array<std::array<double,n>,n>;
    using Basis=std::array<std::array<double,latent>,n>;
    using Weight=std::array<std::array<double,2>,n>;
    Basis basis{};std::vector<Weight> noise;std::array<std::array<double,latent>,latent> initial{};
    std::array<double,n> mean{};
    explicit Oracle(const ExposureSettings& s){
        basis[2][0]=basis[3][1]=1;initial[0][0]=initial[1][1]=s.prior.initial_velocity_std*s.prior.initial_velocity_std;
        for(size_t i=0;i<4;++i){basis[4+i][2+i]=1;for(size_t j=0;j<4;++j)initial[2+i][2+j]=s.flow_error_covariance[i][j];}
    }
    Matrix covariance()const{
        Matrix p{};
        for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j){
            for(size_t a=0;a<latent;++a)for(size_t b=0;b<latent;++b)p[i][j]+=basis[i][a]*initial[a][b]*basis[j][b];
            for(const auto& w:noise)for(size_t a=0;a<2;++a)p[i][j]+=.000009*w[i][a]*w[j][a];
        }
        return p;
    }
    void step(double dt,const std::array<double,2>& observation){
        for(size_t i=0;i<2;++i){
            mean[i]+=mean[i+2]*dt;
            for(size_t j=0;j<latent;++j)basis[i][j]+=basis[i+2][j]*dt;
            for(auto& w:noise)for(size_t j=0;j<2;++j)w[i][j]+=w[i+2][j]*dt;
        }
        const auto p=covariance();std::array<std::array<double,n>,2> h{};
        h[0][2]=1/.17;h[1][3]=-1/.17;h[0][4]=h[1][5]=-1;
        h[0][6]=-mean[2]/.17;h[1][7]=mean[3]/.17;
        Weight ph{},gain{};Noise innovation{{{.000009,0},{0,.000009}}};
        for(size_t i=0;i<n;++i)for(size_t a=0;a<2;++a)for(size_t j=0;j<n;++j)ph[i][a]+=p[i][j]*h[a][j];
        for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<n;++i)innovation[a][b]+=h[a][i]*ph[i][b];
        const double det=innovation[0][0]*innovation[1][1]-innovation[0][1]*innovation[1][0];
        for(size_t i=0;i<4;++i){
            gain[i][0]=(ph[i][0]*innovation[1][1]-ph[i][1]*innovation[1][0])/det;
            gain[i][1]=(-ph[i][0]*innovation[0][1]+ph[i][1]*innovation[0][0])/det;
        }
        const std::array<double,2> residual{observation[0]-mean[2]/.17,observation[1]+mean[3]/.17};
        Matrix a{};for(size_t i=0;i<n;++i){a[i][i]=1;for(size_t j=0;j<n;++j)for(size_t k=0;k<2;++k)a[i][j]-=gain[i][k]*h[k][j];}
        auto before=basis;basis={};
        for(size_t i=0;i<n;++i)for(size_t j=0;j<latent;++j)for(size_t k=0;k<n;++k)basis[i][j]+=a[i][k]*before[k][j];
        for(auto& w:noise){auto previous=w;w={};for(size_t i=0;i<n;++i)for(size_t j=0;j<2;++j)for(size_t k=0;k<n;++k)w[i][j]+=a[i][k]*previous[k][j];}
        Weight newest{};for(size_t i=0;i<n;++i)for(size_t j=0;j<2;++j)newest[i][j]=-gain[i][j];noise.push_back(newest);
        for(size_t i=0;i<n;++i)for(size_t j=0;j<2;++j)mean[i]+=gain[i][j]*residual[j];
    }
};
double denseOracle(){
    double worst=0;
    for(bool scale:{false,true})for(uint64_t cadence:{5000ULL,10000ULL,20000ULL}){
        FlowErrorCovariance l{};l[0][0]=.02;l[1][1]=.025;l[1][0]=.005;
        if(scale){l[2][2]=.03;l[3][3]=.02;l[2][0]=.006;}
        const auto s=settings(covarianceFrom(l));ExposureFilter f(s);Oracle oracle(s);
        check(f.start(knot(0,cadence)),"oracle start");
        for(unsigned i=1;i<=24;++i){
            auto e=exposure(i,cadence);e.mean_rate={.35+.02*std::sin(i*.3),-.25+.01*std::cos(i*.2)};
            check(f.predict(knot(i,cadence))&&f.update(e),"oracle exposure");oracle.step(cadence*1e-6,e.mean_rate);
            const auto state=f.state();const auto parameters=f.parameters();const auto p=oracle.covariance();
            for(size_t a=0;a<4;++a){
                worst=std::max(worst,std::abs(state.x[a]-oracle.mean[a]));
                for(size_t b=0;b<4;++b)worst=std::max(worst,std::abs(state.covariance[a][b]-p[a][b]));
                for(size_t b=0;b<4;++b)worst=std::max(worst,std::abs(parameters.motion_cross[a][kCalibrationSize+b]-p[a][4+b]));
            }
            check(parameters.mean==ExposureParameterVector{}&&parameters.covariance==parameterPrior(s),"parameter means/gains stay zero, priors immutable");
            check(f.fullCovarianceValid(),"full clone/parameter covariance PSD");
        }
    }
    check(worst<1e-9,"dense original-error/white-noise oracle disagreement");return worst;
}
void correlatedGeometryFlowOracle(){
    FlowErrorCovariance flow{};flow[0][0]=flow[1][1]=.02*.02;flow[2][2]=flow[3][3]=.03*.03;
    auto s=settings(flow);s.prior.calibration_covariance[0][0]=.002*.002;s.geometry_flow_cross[0][0]=.00001;
    ExposureFilter f(s);check(f.start(knot(0)),"correlated one-step start");
    auto initial=prior(knot(1),.02,1);initial.mean[2]=.1;initial.mean[3]=.04;initial.flow_error_cross[2][0]=.000001;
    check(f.reacquire(knot(1),initial,knot(1).acquisition_us)&&f.predict(knot(2)),"correlated one-step prior");
    constexpr size_t n=6+kExposureParameterSize;using Matrix=std::array<std::array<double,n>,n>;
    Matrix p{},a{},gain_outer{};const auto calibration=parameterPrior(s);
    for(size_t i=0;i<6;++i){for(size_t j=0;j<6;++j)p[i][j]=initial.covariance[i][j];
        for(size_t j=0;j<kExposureParameterSize;++j){
            const double cross=j<kCalibrationSize?initial.calibration_cross[i][j]:initial.flow_error_cross[i][j-kCalibrationSize];
            p[i][6+j]=p[6+j][i]=cross;}}
    for(size_t i=0;i<kExposureParameterSize;++i)for(size_t j=0;j<kExposureParameterSize;++j)p[6+i][6+j]=calibration[i][j];
    // Propagate directly from the original joint prior to the one-step marginal.
    Matrix transition{};for(size_t i=0;i<n;++i)transition[i][i]=1;transition[0][2]=transition[1][3]=.02;
    Matrix propagated{};
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)for(size_t u=0;u<n;++u)for(size_t v=0;v<n;++v)
        propagated[i][j]+=transition[i][u]*p[u][v]*transition[j][v];
    p=propagated;std::array<std::array<double,n>,2> h{};h[0][2]=1/.17;h[1][3]=-1/.17;
    h[0][6]=.1/(.17*.17);h[1][6]=-.04/(.17*.17); // Nominal-minus-true height.
    h[0][6+kCalibrationSize]=h[1][7+kCalibrationSize]=-1;
    h[0][8+kCalibrationSize]=-.1/.17;h[1][9+kCalibrationSize]=.04/.17;
    std::array<std::array<double,2>,n> ph{},gain{};Noise innovation{{{.000009,0},{0,.000009}}};
    for(size_t i=0;i<n;++i)for(size_t j=0;j<2;++j)for(size_t u=0;u<n;++u)ph[i][j]+=p[i][u]*h[j][u];
    for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)for(size_t u=0;u<n;++u)innovation[i][j]+=h[i][u]*ph[u][j];
    const double det=innovation[0][0]*innovation[1][1]-innovation[0][1]*innovation[1][0];
    for(size_t i=0;i<6;++i){gain[i][0]=(ph[i][0]*innovation[1][1]-ph[i][1]*innovation[1][0])/det;
        gain[i][1]=(-ph[i][0]*innovation[0][1]+ph[i][1]*innovation[0][0])/det;}
    for(size_t i=0;i<n;++i){a[i][i]=1;for(size_t j=0;j<n;++j)for(size_t u=0;u<2;++u){
        a[i][j]-=gain[i][u]*h[u][j];gain_outer[i][j]+=.000009*gain[i][u]*gain[j][u];}}
    Matrix posterior=gain_outer;
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)for(size_t u=0;u<n;++u)for(size_t v=0;v<n;++v)
        posterior[i][j]+=a[i][u]*p[u][v]*a[j][v];
    auto e=exposure(2);e.mean_rate={.1/.17+.01,-.04/.17-.008};check(f.update(e),"correlated joint factor");
    const auto state=f.state();const auto parameters=f.parameters();
    for(size_t i=0;i<6;++i){
        near(state.x[i],initial.mean[i]+(i<2?.02*initial.mean[i+2]:0)+gain[i][0]*.01-gain[i][1]*.008,
             1e-10,"correlated mean oracle");
        for(size_t j=0;j<6;++j)near(state.covariance[i][j],posterior[i][j],1e-10,"correlated motion oracle");
        for(size_t j=0;j<kExposureParameterSize;++j)near(parameters.motion_cross[i][j],posterior[i][6+j],1e-10,"correlated full cross oracle");
    }
    check(parameters.covariance==calibration&&f.fullCovarianceValid(),"joint oracle retains immutable prior");
}
void persistenceAndDelay(){
    FlowErrorCovariance covariance{};covariance[0][0]=covariance[1][1]=.02*.02;
    auto s=settings(covariance);s.maximum_knots=40;s.history_us=200000;
    ExposureFilter ordered(s),delayed(s),reverse(s);
    check(ordered.start(knot(0))&&delayed.start(knot(0))&&reverse.start(knot(0)),"persistent delay start");
    for(unsigned i=1;i<=10;++i){
        check(ordered.predict(knot(i))&&delayed.predict(knot(i))&&reverse.predict(knot(i)),"persistent delay prediction");
        if(i<=6){auto e=exposure(i);e.mean_rate={.2,-.15};check(ordered.update(e),"ordered bias factor");}
        if(i>4){auto e=exposure(i-4);e.mean_rate={.2,-.15};e.arrival_us=knot(i).acquisition_us;
            check(delayed.update(e,knot(i).acquisition_us),"delayed bias factor");}
    }
    for(unsigned i=6;i>0;--i){auto e=exposure(i);e.mean_rate={.2,-.15};e.arrival_us=knot(10).acquisition_us;
        check(reverse.update(e,knot(10).acquisition_us),"reverse-order constant bias factor");}
    const auto reference=ordered.state();
    for(const auto* f:{&delayed,&reverse}){
        const auto result=f->state();
        for(size_t i=0;i<6;++i){near(result.x[i],reference.x[i],1e-9,"constant linear delayed mean");
            for(size_t j=0;j<6;++j)near(result.covariance[i][j],reference.covariance[i][j],1e-9,"constant linear delayed covariance");}
        check(f->parameters().covariance==parameterPrior(s)&&f->fullCovarianceValid(),"delayed persistent prior unchanged");
        check(!result.valid&&f->health(knot(10).acquisition_us).last_flow_acquisition_us==knot(6).acquisition_us,
              "late arrival cannot freshen acquisition evidence");
    }
    auto short_s=settings(covariance);ExposureFilter persistent(short_s),white(settings());
    check(persistent.start(knot(0,5000))&&white.start(knot(0,5000)),"uncertainty floor start");
    for(unsigned i=1;i<=500;++i){
        auto e=exposure(i,5000);check(persistent.predict(knot(i,5000))&&persistent.update(e),"repeated persistent observation");
        e.camera_noise[0][0]+=covariance[0][0];e.camera_noise[1][1]+=covariance[1][1];
        check(white.predict(knot(i,5000))&&white.update(e),"wrong white negative control");
    }
    check(persistent.state().covariance[2][2]>.25*.17*.17*covariance[0][0],"persistent velocity uncertainty floor");
    check(persistent.state().covariance[2][2]>100*white.state().covariance[2][2],"white uncertainty incorrectly averages away");
    check(persistent.parameters().mean==ExposureParameterVector{}&&persistent.parameters().covariance==parameterPrior(short_s),
          "500 updates did not calibrate away persistent error");
}

// Exact second moments of a *constant-velocity, one-axis* product. This is an
// oracle for the missing shared term, NOT a nonlinear navigation implementation.
// v~N(mu,pv), s~N(0,ps), independent. p=s*v has Var(p)=ps*(pv+mu^2).
// Keep p as a persistent nuisance with zero gain rather than adding it to R.
std::array<double,5> productMomentOracle(){
    constexpr double mu=.1,pv=.01,ps=.01,range=.17,white=.000009;
    constexpr unsigned steps=12,seeds=4096;
    const double missing=ps*pv/(range*range);
    const double exact_shared=(pv+ps*(pv+mu*mu))/(range*range);
    const double first_order_shared=(pv+ps*mu*mu)/(range*range);
    near(exact_shared-first_order_shared,missing,1e-14,"gain/motion product shared covariance");
    // Diagonal inflation cannot fix the off-diagonal covariance of two
    // different exposures which share the same realized gain and velocity.
    check(missing>white,"product missing covariance is not white camera noise");
    std::array<std::array<double,steps>,3> gains{};std::array<double,3> variance{};
    for(size_t model=0;model<3;++model){
        double vv=pv,vp=0;const double pp=ps*(mu*mu+(model==0?pv:0));
        const double r=white+(model==2?missing:0);
        for(unsigned i=0;i<steps;++i){
            const double ph=(vv-vp)/range,innovation=(vv-2*vp+pp)/(range*range)+r;
            const double k=ph/innovation;gains[model][i]=k;
            vv+=-2*k*ph+k*k*innovation;vp-=k*(vp-pp)/range;
        }
        variance[model]=vv;
    }
    std::array<double,3> sum{},square{};
    for(unsigned seed=0;seed<seeds;++seed){
        std::mt19937 random(251000+seed);std::normal_distribution<double> normal(0,1);
        const double v=mu+std::sqrt(pv)*normal(random),scale=std::sqrt(ps)*normal(random);
        std::array<double,3> estimate{mu,mu,mu};
        for(unsigned i=0;i<steps;++i){
            const double z=(1-scale)*v/range+std::sqrt(white)*normal(random);
            for(size_t model=0;model<3;++model)estimate[model]+=gains[model][i]*(z-estimate[model]/range);
        }
        for(size_t model=0;model<3;++model){const double value=std::pow(estimate[model]-v,2)/variance[model];
            sum[model]+=value;square[model]+=value*value;}
    }
    const double exact=sum[0]/seeds,standard_error=std::sqrt((square[0]/seeds-exact*exact)/seeds);
    check(std::abs(exact-1)<3*standard_error,"exact product moment normalized error across independent trials");
    check(sum[1]/sum[0]>1.4&&sum[2]/sum[0]>1.4,"neither dropping the product nor whitening it is correct");
    return {exact,sum[1]/seeds,sum[2]/seeds,missing,standard_error};
}

double nees(const State& s,const std::array<double,4>& truth){
    std::array<std::array<double,5>,4> a{};std::array<double,4> error{};
    for(size_t i=0;i<4;++i){error[i]=truth[i]-s.x[i];for(size_t j=0;j<4;++j)a[i][j]=s.covariance[i][j];a[i][4]=error[i];}
    for(size_t k=0;k<4;++k){
        size_t pivot=k;for(size_t i=k+1;i<4;++i)if(std::abs(a[i][k])>std::abs(a[pivot][k]))pivot=i;
        check(std::abs(a[pivot][k])>1e-18,"NEES nonsingular");std::swap(a[k],a[pivot]);
        const double diagonal=a[k][k];for(size_t j=k;j<=4;++j)a[k][j]/=diagonal;
        for(size_t i=0;i<4;++i)if(i!=k){const double factor=a[i][k];for(size_t j=k;j<=4;++j)a[i][j]-=factor*a[k][j];}
    }
    double value=0;for(size_t i=0;i<4;++i)value+=error[i]*a[i][4];check(std::isfinite(value)&&value>=0,"finite NEES");return value;
}
struct Score {
    double nis{},nees{},coverage{},error{},velocity_variance{},eligible_nees{},eligible_coverage{};
    unsigned seeds{},eligible{},rejections{},restarts{},unavailable{};
};
enum class Model { Consider,Ignore,WrongWhite,IgnoreGain };
Score ensemble(unsigned count,const FlowErrorCovariance& l,Model model,bool turning=false,bool restart=false,bool guarded=false){
    Score score;score.seeds=count;const auto actual_covariance=covarianceFrom(l);
    for(unsigned seed=0;seed<count;++seed){
        std::mt19937 motion_random(81000+seed),parameter_random(151000+seed),independent_random(181000+seed);
        std::normal_distribution<double> normal(0,1),parameter_normal(0,1),independent_normal(0,1);
        FlowErrorVector independent{},error{};for(double& v:independent)v=parameter_normal(parameter_random);
        for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)error[i]+=l[i][j]*independent[j];
        const auto persistent_error=error; // Never redrawn at dropout/restart.
        auto declared=(model==Model::Consider||model==Model::IgnoreGain)?actual_covariance:FlowErrorCovariance{};
        if(model==Model::IgnoreGain)for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)
            if(i>=2||j>=2)declared[i][j]=0;
        auto s=settings(declared);
        s.prior.acceleration_density=.03;s.gaussian_consistency_oracle=!guarded;
        ExposureFilter f(s);check(f.start(knot(0)),"ensemble start");
        auto initial=prior(knot(1),s.prior.initial_velocity_std,1);initial.mean[2]=.1;initial.mean[3]=.04;
        check(f.reacquire(knot(1),initial,knot(1).acquisition_us),"declared matched initial mean");
        Vec3 position{},origin{},velocity{.1+.02*normal(motion_random),.04+.02*normal(motion_random),0};
        auto previous=knot(1);if(turning){previous.mount.position_m={.03,0,.01};previous.body_gyro={0,0,.12};
            // First source knot must already carry the declared mount.
            f=ExposureFilter(s);auto start=previous;start.acquisition_us-=20000;start.sequence--;
            check(f.start(start),"turning mount initialization");initial=prior(previous,.02,1);initial.mean[2]=.1;initial.mean[3]=.04;
            check(f.reacquire(previous,initial,previous.acquisition_us),"turning initial epoch");}
        double nis_sum=0;unsigned updates=0;
        for(unsigned i=1;i<=50;++i){
            constexpr double dt=.02;const Vec3 before=position;const double sigma=s.prior.acceleration_density*std::sqrt(dt);
            for(size_t axis=0;axis<2;++axis){
                const double w=normal(motion_random),bridge=normal(motion_random);
                double& p=axis?position.y:position.x;double& v=axis?velocity.y:velocity.x;
                p+=v*dt+sigma*dt*(.5*w+bridge/std::sqrt(12));v+=sigma*w;
            }
            auto input=knot(i+1);input.mount=previous.mount;input.body_gyro=previous.body_gyro;
            if(turning){input.height_m=.17+.005*std::sin(3*i*dt);input.vertical_velocity_mps=.015*std::cos(3*i*dt);}
            auto e=exposure(i+1);const double yaw=turning?.12*(i-.5)*dt:0;
            const Vec3 average=(position-before)*(1/dt);
            const double bx=std::cos(yaw)*average.x+std::sin(yaw)*average.y;
            const double by=-std::sin(yaw)*average.x+std::cos(yaw)*average.y+(turning?.12*.03:0);
            const double range=.5*(input.height_m+previous.height_m)+(turning?.01:0);
            const std::array<double,2> ideal{bx/range,-by/range};
            for(size_t axis=0;axis<2;++axis)e.mean_rate[axis]=(1-persistent_error[2+axis])*ideal[axis]-persistent_error[axis]+.003*normal(motion_random);
            if(model==Model::WrongWhite)for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)e.camera_noise[a][b]+=actual_covariance[a][b];
            if(restart&&i==31){
                check(!turning,"reset fixture uses a fixed relative heading");
                auto p=prior(input,.02,2);p.mean[2]=velocity.x+.02*independent_normal(independent_random);
                p.mean[3]=velocity.y+.02*independent_normal(independent_random);
                check(f.reacquire(input,p,input.acquisition_us),"fixed-time independent reset");origin=position;++score.restarts;
                check(f.parameters().covariance==parameterPrior(s)&&error==persistent_error,"same realized error and prior across reset");
                previous=input;continue;
            }
            check(f.predict(input),"matched stochastic prediction");previous=input;
            if(restart&&i>=14&&i<=18){if(i>=16){check(!f.state().valid,"flow dropout unavailable");++score.unavailable;}continue;}
            const auto rejected=f.diagnostics().innovation_rejected;
            const bool accepted=f.update(e);check(accepted||f.diagnostics().reason=="innovation_rejected","finite model update");
            score.rejections+=f.diagnostics().innovation_rejected-rejected;nis_sum+=f.diagnostics().nis;++updates;
            check(f.parameters().covariance==parameterPrior(s)&&f.parameters().mean==ExposureParameterVector{},"flow is not self-calibrated");
        }
        const auto state=f.state();const double value=nees(state,{position.x-origin.x,position.y-origin.y,velocity.x,velocity.y});
        score.nees+=value;score.coverage+=value<=9.4877?1:0;score.nis+=nis_sum/updates;
        score.error+=std::hypot(state.x[0]-(position.x-origin.x),state.x[1]-(position.y-origin.y));
        score.velocity_variance+=state.covariance[2][2]+state.covariance[3][3];
        if(state.valid){++score.eligible;score.eligible_nees+=value;score.eligible_coverage+=value<=9.4877?1:0;}
        check(f.fullCovarianceValid(),"final full joint PSD");
    }
    score.nis/=count;score.nees/=count;score.coverage/=count;score.error/=count;score.velocity_variance/=count;
    if(score.eligible){score.eligible_nees/=score.eligible;score.eligible_coverage/=score.eligible;}
    return score;
}
bool gaussianMomentScreen(const Score& score){
    // Independent trials: nominal mean chi-square(4), variance 8/N; coverage
    // indicator variance .95*.05/N. Not the count of correlated frames.
    return std::abs(score.coverage-.95)<3*std::sqrt(.95*.05/score.seeds)&&
        std::abs(score.nees-4)<3*std::sqrt(8.0/score.seeds);
}
void coverage(const Score& score){
    if(!gaussianMomentScreen(score))std::cerr<<"consistency diagnostic: NEES="<<score.nees<<" coverage="<<score.coverage<<'\n';
    check(gaussianMomentScreen(score),"nominal mean NEES and 95% coverage +/-3SE across independent trials");
}
void print(const char* name,const Score& s){
    std::cout<<",\""<<name<<"\":{\"seeds\":"<<s.seeds<<",\"mean_nis_2d\":"<<s.nis<<",\"joint_nees_4d\":"<<s.nees
        <<",\"joint_95_coverage\":"<<s.coverage<<",\"mean_position_error_m\":"<<s.error<<",\"mean_velocity_variance_trace\":"<<s.velocity_variance
        <<",\"gaussian_moment_screen\":"<<(gaussianMomentScreen(s)?"true":"false")
        <<",\"eligible\":"<<s.eligible<<",\"rejections\":"<<s.rejections<<",\"independent_restarts\":"<<s.restarts
        <<",\"unavailable_steps\":"<<s.unavailable<<",\"eligible_population\":{\"joint_nees_4d\":";
    if(s.eligible)std::cout<<s.eligible_nees;else std::cout<<"null";
    std::cout<<",\"joint_95_coverage\":";if(s.eligible)std::cout<<s.eligible_coverage;else std::cout<<"null";
    std::cout<<"}}";
}
}
int main(){try{
    validation();const double oracle=denseOracle();correlatedGeometryFlowOracle();persistenceAndDelay();
    const auto product=productMomentOracle();constexpr unsigned seeds=512;
    FlowErrorCovariance bias{};bias[0][0]=bias[1][1]=.02;bias[1][0]=.005;
    const auto ignored=ensemble(seeds,bias,Model::Ignore),white=ensemble(seeds,bias,Model::WrongWhite);
    const auto considered=ensemble(seeds,bias,Model::Consider),reset=ensemble(seeds,bias,Model::Consider,false,true);
    const auto guarded=ensemble(seeds,bias,Model::Consider,false,true,true);
    coverage(considered);coverage(reset);
    check(ignored.nees>4*considered.nees&&white.nees>2*considered.nees,"wrong persistent/white models must be detected");
    check(considered.velocity_variance>ignored.velocity_variance,"persistent uncertainty cannot be averaged away");
    check(reset.restarts==seeds&&reset.unavailable==3*seeds,"reset/dropout episode count");
    std::array<Score,3> scale{};size_t index=0;
    for(double stddev:{.01,.03,.06}){
        FlowErrorCovariance l=bias;l[2][2]=l[3][3]=stddev;
        scale[index]=ensemble(seeds,l,Model::Consider,true);if(index<2)coverage(scale[index]);++index;
    }
    FlowErrorCovariance gain_only{};gain_only[2][2]=gain_only[3][3]=.03;
    const auto gain=ensemble(seeds,gain_only,Model::Consider,true);
    auto larger=bias;larger[2][2]=larger[3][3]=.10;
    const auto stress=ensemble(seeds,larger,Model::Consider,true);
    const auto ignored_gain=ensemble(seeds,larger,Model::IgnoreGain,true);
    check(ignored_gain.nees>2*stress.nees,"gain uncertainty cannot be hidden by bias uncertainty alone");
    check(!gaussianMomentScreen(stress),"large-gain first-order approximation remains an explicit failing-model stress case");
    std::cout<<std::setprecision(12)<<"{\"status\":\"passed\",\"scope\":\"test_local_persistent_flow_bias_scale\",\"checks\":"<<checks
        <<",\"dense_oracle_max_error\":"<<oracle<<",\"parameter_count\":"<<kExposureParameterSize
        <<",\"control_qualified\":false,\"guarded_uncertainty_qualified\":false,\"shadow_integrated\":false"
        <<",\"scale_model\":\"first_order_about_predicted_motion\",\"arbitrary_gain_uncertainty_qualified\":false";
    std::cout<<",\"scale_candidate_decision\":\"reject_as_general_gain_solution\",\"first_order_gain_qualification_failures\":[";
    bool first_failure=true;
    const std::array<std::pair<const char*,const Score*>,3> candidates{{{"turning_gain_std_0_06",&scale[2]},
        {"gain_only_std_0_03",&gain},{"large_gain_std_0_10_stress",&stress}}};
    for(const auto& [name,score]:candidates){
        if(!gaussianMomentScreen(*score)){if(!first_failure)std::cout<<',';std::cout<<'"'<<name<<'"';first_failure=false;}
    }
    std::cout<<']';
    std::cout<<",\"constant_velocity_product_oracle\":{\"seeds\":4096,\"exact_mean_nees_1d\":"<<product[0]
        <<",\"wrong_first_order_mean_nees_1d\":"<<product[1]<<",\"wrong_white_product_mean_nees_1d\":"<<product[2]
        <<",\"missing_shared_image_rate_covariance\":"<<product[3]<<",\"exact_nees_standard_error\":"<<product[4]<<'}';
    print("ignored_bias",ignored);print("wrong_white_bias",white);print("considered_bias",considered);
    print("same_bias_across_dropout_reset",reset);print("guarded_reset",guarded);
    print("turning_gain_std_0_01",scale[0]);print("turning_gain_std_0_03",scale[1]);print("turning_gain_std_0_06",scale[2]);
    print("gain_only_std_0_03",gain);print("large_gain_std_0_10_stress",stress);print("wrong_ignored_gain",ignored_gain);
    std::cout<<"}\n";
}catch(const std::exception& error){std::cerr<<error.what()<<" after "<<checks<<" checks\n";return 1;}}
