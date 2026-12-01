#pragma once
#include "relative_navigation_shared_trajectory.hpp"
#include <algorithm>
#include <array>
#include <bit>
#include <string>
#include <vector>

namespace test_local::relative_navigation::shared_coverage {
namespace cl=conditional_likelihood;
inline constexpr double pi=3.1415926535897932384626433832795;
inline constexpr std::array<const char*,15> names{"px","py","vx","vy","flow_bias_x","flow_bias_y","relative_yaw",
    "gyro_error_x","gyro_error_y","gyro_error_z","height_error","roll_error","pitch_error","gain_x","gain_y"};
// Fixed SplitMix/Box-Muller recipe. Streams for truth, camera and PIT are separate;
// changing a diagnostic cannot change generated observations or latent errors.
struct Random {
    uint64_t state;
    uint64_t bits(){uint64_t z=(state+=0x9e3779b97f4a7c15ULL);z=(z^(z>>30))*0xbf58476d1ce4e5b9ULL;z=(z^(z>>27))*0x94d049bb133111ebULL;return z^(z>>31);}
    double uniform(){return double(bits()>>11)*0x1.0p-53;}
    double normal(){const double radius=std::sqrt(-2*std::log1p(-uniform()));return radius*std::cos(2*pi*uniform());}
};
enum class Profile { Matched, GapsDelayed, ContinuousPrior, VaryingInputs, WrongHeight, NonlinearExposure, ContinuousGaps, StochasticDrift, StochasticDriftGaps };
inline const char* name(Profile p){switch(p){case Profile::Matched:return "matched_persistent";case Profile::GapsDelayed:return "matched_missing_delayed";
    case Profile::ContinuousPrior:return "continuous_prior_challenge";case Profile::VaryingInputs:return "varying_input_challenge";
    case Profile::WrongHeight:return "wrong_height_prior_35mm";case Profile::NonlinearExposure:return "nonlinear_exposure_challenge";
    case Profile::ContinuousGaps:return "continuous_missing_delayed";case Profile::StochasticDrift:return "stochastic_input_drift";
    case Profile::StochasticDriftGaps:return "stochastic_input_drift_missing_delayed";}return "invalid";}
inline bool delayed(Profile p){return p==Profile::GapsDelayed||p==Profile::ContinuousGaps||p==Profile::StochasticDriftGaps;}
inline bool continuous(Profile p){return p==Profile::ContinuousPrior||p==Profile::ContinuousGaps||p==Profile::StochasticDrift||p==Profile::StochasticDriftGaps;}
inline bool drifting(Profile p){return p==Profile::StochasticDrift||p==Profile::StochasticDriftGaps;}
inline std::array<std::array<double,2>,6> continuousLoading(){return {{{.003,0},{-.004,0},{.012,0},{0,.004},{.004,0},{0,-.003}}};}
inline std::array<std::array<double,2>,6> driftLoading(){return {{{.01,0},{-.008,0},{.04,0},{0,.02},{.015,0},{0,-.012}}};}
inline uint64_t time(unsigned i){return 1000000+uint64_t(i)*20000;}
inline ExposureKnot nominal(unsigned i){const double t=.02*i;ExposureKnot k;k.stream=1;k.sequence=i+1;k.acquisition_us=time(i);k.calibration_revision=7;
    k.acquisition_qualified=k.mount.configured=true;k.mount.position_m={.03,-.015,.01};
    k.roll=.035*std::sin(2.3*t);k.pitch=-.025*std::cos(1.7*t);k.height_m=.17+.005*std::sin(2.7*t);
    k.body_gyro={.025*std::cos(2*t),.03*std::sin(1.8*t),.13+.04*std::sin(3*t)};
    k.known_world_acceleration={.15*std::sin(6*t),.12*std::cos(4*t),0};return k;}
inline cl::TrajectorySettings settings(){cl::TrajectorySettings s;s.known_geometry_model_declared=s.approximate_fixed_lag=s.cache_chronological_updates=true;
    s.maximum_knots=4;s.maximum_components=32;s.faults.declared=true;s.faults.probability=.15;return s;}
inline std::array<std::array<double,4>,4> loading(){return {{{.025,0,.008,0},{0,.025,0,.006},{0,0,.003,0},{0,0,0,.003}}};}
inline std::vector<cl::SharedInputScenario> prior(){std::vector<cl::SharedInputScenario> out;const auto l=loading();
    for(int i=-1;i<=1;++i){cl::SharedInputScenario s;s.id=uint64_t(i+2);s.weight=i==0?.5:.25;
        s.error={.007*i,-.009*i,.035*i,.012*i,.012*i,-.01*i};
        for(int g:{-1,1}){cl::Node n;n.weight=.5;n.gain={.08*g+.03*i,-.04*g+.02*i};
            n.mean={.12+.01*i+.012*g,-.04+.008*i,.003*i+.002*g,-.002*i+.002*g};
            for(size_t a=0;a<4;++a)for(size_t b=0;b<4;++b)for(size_t c=0;c<4;++c)n.covariance[a][b]+=l[a][c]*l[b][c];
            s.conditional_prior.push_back(n);}out.push_back(s);}return out;}
inline cl::CapturePlan plan(unsigned end){cl::CapturePlan p;p.epoch=1;p.stream=2;p.calibration_revision=7;
    for(unsigned i=end-1;i<=end;++i)p.slots.push_back({i,time(i>1?i-2:0),time(i)});
    return p;}
using Triple=std::array<double,3>;
inline Triple cross(const Triple& a,const Triple& b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
inline double dot(const Triple& a,const Triple& b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
inline Triple rotate(const Triple& v,double roll,double pitch,double yaw){
    // Independent explicit Rz Ry Rx rendering; no imageSlice, projection rows,
    // estimator sensor model or posterior samples generate the observations.
    const double sr=std::sin(roll),cr=std::cos(roll),sp=std::sin(pitch),cp=std::cos(pitch),sy=std::sin(yaw),cy=std::cos(yaw);
    return {cy*cp*v[0]+(cy*sp*sr-sy*cr)*v[1]+(cy*sp*cr+sy*sr)*v[2],
            sy*cp*v[0]+(sy*sp*sr+cy*cr)*v[1]+(sy*sp*cr-cy*sr)*v[2],-sp*v[0]+cp*sr*v[1]+cp*cr*v[2]};
}
struct Fixture {
    std::vector<ExposureKnot> true_knots;
    std::vector<std::array<double,15>> truth;
    std::vector<cl::TrajectoryRecord> records;
};
inline void hashWord(uint64_t& hash,uint64_t word){for(unsigned i=0;i<8;++i){hash^=(word>>(8*i))&255;hash*=1099511628211ULL;}}
inline void hashFixture(uint64_t& hash,const Fixture& f){for(const auto& x:f.truth)for(double v:x)hashWord(hash,std::bit_cast<uint64_t>(v));
    for(const auto& r:f.records){const auto& p=r.packet;for(uint64_t v:{p.sequence,p.start_us,p.end_us,p.arrival_us,uint64_t(r.evidence)})hashWord(hash,v);
        for(double v:p.mean_rate)hashWord(hash,std::bit_cast<uint64_t>(v));}}
inline Fixture generate(unsigned steps,uint64_t seed,Profile profile){
    Random truth_rng{seed},camera_rng{seed^0x189235783A672C11ULL};const auto nodes=prior();
    const double choose=truth_rng.uniform();const auto& scenario=nodes[choose<.25?0:choose<.75?1:2];
    const auto& gain=scenario.conditional_prior[truth_rng.uniform()<.5?0:1];const auto l=loading();
    std::array<double,4> z{};for(double& value:z)value=truth_rng.normal();auto initial=gain.mean;
    for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)initial[i]+=l[i][j]*z[j];
    auto persistent=scenario.error;
    if(continuous(profile)){const double a=truth_rng.normal(),b=truth_rng.normal();persistent[0]+=.003*a;persistent[1]-=.004*a;
        persistent[2]+=.012*a;persistent[3]+=.004*b;persistent[4]+=.004*a;persistent[5]-=.003*b;}
    Fixture out;Random drift_rng{seed^0x47A25F1951296721ULL};std::array<double,6> walk{};
    for(unsigned i=0;i<=steps;++i){auto errors=persistent;const double fraction=double(i)/steps;
        if(drifting(profile)&&i){const double a=drift_rng.normal(),b=drift_rng.normal(),sd=std::sqrt(double(time(i)-time(i-1))*1e-6);const auto l0=driftLoading();
            for(size_t j=0;j<6;++j)walk[j]+=sd*(l0[j][0]*a+l0[j][1]*b);}
        if(drifting(profile))for(size_t j=0;j<6;++j)errors[j]+=walk[j];
        if(profile==Profile::WrongHeight)errors[3]+=.035;
        if(profile==Profile::VaryingInputs){errors[2]+=.045*fraction;errors[3]+=.025*fraction;errors[4]+=.012*std::sin(pi*fraction);errors[5]+=.012*fraction;}
        auto k=nominal(i);k.body_gyro.x-=errors[0];k.body_gyro.y-=errors[1];k.body_gyro.z-=errors[2];k.height_m-=errors[3];k.roll-=errors[4];k.pitch-=errors[5];
        std::array<double,15> x{};
        if(!i){x[2]=initial[0];x[3]=initial[1];x[4]=initial[2];x[5]=initial[3];x[13]=gain.gain[0];x[14]=gain.gain[1];}
        else{x=out.truth.back();const double dt=double(time(i)-time(i-1))*1e-6;const double sd=settings().acceleration_density*std::sqrt(dt);
            for(size_t axis=0;axis<2;++axis){const double a=axis?k.known_world_acceleration.y:k.known_world_acceleration.x;
                const double n=truth_rng.normal(),m=truth_rng.normal();x[axis]+=x[2+axis]*dt+.5*a*dt*dt+sd*dt*(.5*n+m/std::sqrt(12.));x[2+axis]+=a*dt+sd*n;}
            const auto& previous=out.true_knots.back();const double roll=.5*(previous.roll+k.roll),pitch=.5*(previous.pitch+k.pitch);
            // Same canonical relative-angle convention, not a learned yaw or
            // posterior draw. Exact atom identity matters for randomized PIT.
            x[6]=principalAngleRad(x[6]+dt*(std::sin(roll)*k.body_gyro.y+std::cos(roll)*k.body_gyro.z)/std::cos(pitch));}
        for(size_t j=0;j<6;++j)x[7+j]=errors[j];
        out.true_knots.push_back(k);out.truth.push_back(x);
    }
    for(unsigned i=1;i<=steps;++i){cl::TrajectoryRecord r;auto& p=r.packet;p.stream=2;p.sequence=i;p.calibration_revision=7;
        const unsigned begin=i>1?i-2:0;p.start_us=time(begin);p.end_us=time(i);p.arrival_us=time(delayed(profile)?(i%2?i+1:i):i);
        p.interval_qualified=p.independent_camera_noise=true;const double fault=camera_rng.uniform()<.15?.15:.003;
        for(size_t axis=0;axis<2;++axis)p.mean_rate[axis]=-out.truth[i][4+axis]+fault*camera_rng.normal();
        const double span=double(i-begin)*.02;
        for(unsigned j=begin+1;j<=i;++j){const auto& a=out.true_knots[j-1];const auto& b=out.true_knots[j];const auto& xa=out.truth[j-1];const auto& xb=out.truth[j];
            const unsigned slices=profile==Profile::NonlinearExposure?8:1;
            for(unsigned s=0;s<slices;++s){const double u=(s+.5)/slices,roll=(1-u)*a.roll+u*b.roll,pitch=(1-u)*a.pitch+u*b.pitch,yaw=(1-u)*xa[6]+u*xb[6];
                const Triple beam{0,0,-1},mount{.03,-.015,.01},omega{b.body_gyro.x,b.body_gyro.y,b.body_gyro.z};
                const double range=((1-u)*a.height_m+u*b.height_m+rotate(mount,roll,pitch,yaw)[2])/(-rotate(beam,roll,pitch,yaw)[2]);
                Triple velocity{(xb[0]-xa[0])/.02,(xb[1]-xa[1])/.02,0};
                if(slices>1)for(size_t axis=0;axis<2;++axis)velocity[axis]=(1-u)*xa[2+axis]+u*xb[2+axis]+
                    6*u*(1-u)*((xb[axis]-xa[axis])/.02-.5*(xa[2+axis]+xb[2+axis]));
                const auto lever=cross(omega,mount),spin=cross(omega,beam);
                const std::array<Triple,2> axes{{{1,0,0},{0,-1,0}}};
                for(size_t axis=0;axis<2;++axis){const double raw=(dot(velocity,rotate(axes[axis],roll,pitch,yaw))+dot(lever,axes[axis]))/range+dot(spin,axes[axis]);
                    p.mean_rate[axis]+=.02/(span*slices)*(1-gain.gain[axis])*raw;}
            }
        }
        if(delayed(profile)&&i>=7&&i<=12){r.evidence=cl::Evidence::ExogenousMissing;r.exogenous_missing_qualified=true;}
        out.records.push_back(r);
    }return out;
}
inline double ks(std::vector<double> values){if(values.empty())return NAN;std::sort(values.begin(),values.end());double d=0;
    for(size_t i=0;i<values.size();++i)d=std::max({d,std::abs(values[i]-double(i)/values.size()),std::abs(double(i+1)/values.size()-values[i])});
    return d;}
inline std::array<double,2> wilson(unsigned successes,unsigned total){if(!total)return {NAN,NAN};constexpr double z=1.959963984540054;const double p=double(successes)/total,d=1+z*z/total;
    const double center=(p+z*z/(2*total))/d,radius=z*std::sqrt(p*(1-p)/total+z*z/(4.*total*total))/d;return {center-radius,center+radius};}
// One-sided exact binomial P(K <= observed | coverage=.95). Log-sum avoids
// underflow at the allowed 1024 histories. This tests coverage, whereas DKW
// tests the whole randomized PIT distribution; neither certifies the model.
inline double binomialLower(unsigned successes,unsigned total,double probability=.95){
    if(!total||successes>total||probability<=0||probability>=1)return NAN;
    if(successes==total)return 1;
    std::vector<double> terms;double maximum=-INFINITY;
    for(unsigned k=0;k<=successes;++k){const double value=std::lgamma(double(total)+1)-std::lgamma(double(k)+1)-std::lgamma(double(total-k)+1)+
        k*std::log(probability)+(total-k)*std::log1p(-probability);terms.push_back(value);maximum=std::max(maximum,value);}
    double sum=0;for(double value:terms)sum+=std::exp(value-maximum);return std::min(1.,std::exp(maximum)*sum);
}
template<class Posterior>inline bool momentNees(const Posterior& p,const std::array<double,15>& truth,double& value){
    constexpr std::array<size_t,5> axes{0,1,2,3,6};std::array<double,5> scale{},error{};std::array<std::array<double,5>,5> lower{};
    for(size_t i=0;i<5;++i){const double v=p.covariance[axes[i]][axes[i]];if(!std::isfinite(v)||v<=0)return false;scale[i]=std::sqrt(v);error[i]=(truth[axes[i]]-p.mean[axes[i]])/scale[i];}
    // No jitter/pseudoinverse: singular moments are explicitly unavailable.
    for(size_t i=0;i<5;++i)for(size_t j=0;j<=i;++j){double v=p.covariance[axes[i]][axes[j]]/(scale[i]*scale[j]);
        for(size_t k=0;k<j;++k)v-=lower[i][k]*lower[j][k];
        if(i==j){if(!std::isfinite(v)||v<=1e-12)return false;lower[i][j]=std::sqrt(v);}else lower[i][j]=v/lower[j][j];}
    value=0;for(size_t i=0;i<5;++i){for(size_t j=0;j<i;++j)error[i]-=lower[i][j]*error[j];error[i]/=lower[i][i];value+=error[i]*error[i];}return std::isfinite(value);
}
inline double chiSquare5(double x){const double t=x/2;return std::erf(std::sqrt(t))-2/std::sqrt(pi)*std::sqrt(t)*std::exp(-t)*(1+2*t/3);}
inline double ellipsoidThreshold(){double lo=0,hi=50;for(unsigned i=0;i<80;++i){const double mid=(lo+hi)/2;if(chiSquare5(mid)<.95)lo=mid;else hi=mid;}return hi;}
struct Score {
    unsigned attempted{},available{},joint_covered{},moment_covered{},moment_available{};
    std::array<unsigned,15> covered{},standardized_available{};std::array<double,15> squared{},width{},error_sum{},variance{},standardized_squared{};std::array<std::vector<double>,15> pit;
    std::vector<uint64_t> unavailable_seeds;
    std::vector<std::string> unavailable_reasons;
    template<class Posterior>void add(const Posterior& p,const std::array<double,15>& truth,uint64_t seed){++attempted;
        if(!p.computed){unavailable_seeds.push_back(seed);unavailable_reasons.push_back(p.reason);return;}++available;Random random{seed^0x733A02F99C1421ULL};bool joint=true;
        for(size_t axis=0;axis<15;++axis){const double left=p.cdf(axis,truth[axis],false),right=p.cdf(axis,truth[axis]);
            if(!std::isfinite(left)||!std::isfinite(right)||left<0||right>1+1e-12||right<left)throw std::runtime_error("invalid posterior CDF");
            pit[axis].push_back(left+random.uniform()*(right-left));
            const double lo=p.quantile(axis,.025),hi=p.quantile(axis,.975);
            if(!std::isfinite(lo)||!std::isfinite(hi)||hi<lo)throw std::runtime_error("invalid posterior credible interval");
            covered[axis]+=truth[axis]>=lo&&truth[axis]<=hi;squared[axis]+=std::pow(p.mean[axis]-truth[axis],2);width[axis]+=hi-lo;
            error_sum[axis]+=p.mean[axis]-truth[axis];variance[axis]+=p.covariance[axis][axis];
            if(p.covariance[axis][axis]>0){++standardized_available[axis];standardized_squared[axis]+=std::pow(p.mean[axis]-truth[axis],2)/p.covariance[axis][axis];}
            if(axis<4||axis==6){const double a=p.quantile(axis,.005),b=p.quantile(axis,.995);joint&=truth[axis]>=a&&truth[axis]<=b;}
        }joint_covered+=joint;double nees=0;if(momentNees(p,truth,nees)){++moment_available;moment_covered+=nees<=ellipsoidThreshold();}
    }
};
} // namespace test_local::relative_navigation::shared_coverage
