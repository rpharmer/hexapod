#pragma once
#include "relative_navigation_conditional_likelihood.hpp"
#include <random>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE, TEST-ONLY reference. Independent rejection draws, NOT particles,
// MCMC, resampling, a Gaussian confidence ellipse or a runtime recovery path.
// Conditional on two persistent standard-normal calibration primitives, this
// bounded linear Gaussian program integrates motion analytically. A fresh iid
// packet-fault history is proposed for each draw; no exponential branch list.
struct SamplingStep {
    uint64_t sequence{},start_us{},end_us{};
    Evidence evidence{Evidence::RawRetained};
    bool exogenous_missing_qualified{},guard_rejected{};
    bool interval_qualified{},independent_camera_noise{};
    // Empty transition/process/input mean identity/zero/zero, respectively.
    std::vector<std::vector<double>> transition,process;
    std::vector<double> input;
    // H(z)=rows[0]+z0*rows[1]+z1*rows[2], d(z) likewise.
    std::array<std::array<std::vector<double>,2>,3> rows;
    std::array<Pair,3> offset{};
    Pair value{};Noise noise{{{.000009,0},{0,.000009}}};
};
struct SamplingProgram {
    bool fixed_schedule_declared{},known_geometry_model_declared{};
    uint64_t epoch{},stream{},calibration_revision{};
    std::vector<double> mean;
    std::array<std::vector<double>,2> mean_slope;
    std::vector<std::vector<double>> covariance;
    std::array<size_t,4> output{};
    FaultModel faults;
    std::vector<SamplingStep> steps;
};
struct SamplingSettings {
    // Fixed BEFORE draws. Do not repeatedly extend until a favorable bound.
    uint64_t proposals{100000},seed{1};size_t maximum_samples{262144};
    double calibration_box{6},numerical_failure_probability{1e-6};
    double maximum_cdf_error{.02};
};
struct SamplingResult {
    bool numerical_bound_available{},confidence_qualified{},control_qualified{};
    std::string reason{"uncomputed"};
    uint64_t proposals{},accepted{},factor_evaluations{};
    double sampling_cdf_error{1},outside_posterior_mass_upper{1},cdf_error{1};
    double acceptance_lower{},log_box_envelope{},log_global_envelope{};
    std::vector<Vector> samples;
    double empiricalCdf(size_t coordinate,double x)const{
        if(coordinate>=4||samples.empty()||!std::isfinite(x))return NAN;
        size_t count=0;for(const auto& s:samples)if(s[coordinate]<=x)++count;
        return double(count)/samples.size();
    }
    Pair cdfBounds(size_t coordinate,double x)const{
        if(!numerical_bound_available)return {NAN,NAN};
        const double f=empiricalCdf(coordinate,x);if(!std::isfinite(f))return {NAN,NAN};
        return {std::max(0.,f-cdf_error),std::min(1.,f+cdf_error)};
    }
    // Simultaneous posterior intervals, with the numerical integration risk
    // reported separately. Refuse finite tails smaller than the CDF error.
    Pair interval(size_t coordinate,double joint_risk=.05)const{
        const double p=joint_risk/8-cdf_error;
        if(!numerical_bound_available||coordinate>=4||!std::isfinite(joint_risk)||joint_risk<=0||joint_risk>=1||p<=0)return {NAN,NAN};
        std::vector<double> values;values.reserve(samples.size());for(const auto& s:samples)values.push_back(s[coordinate]);
        std::sort(values.begin(),values.end());
        const size_t lo=size_t(std::floor(p*values.size()));
        const size_t hi=size_t(std::ceil((1-p)*values.size()))-1;
        return {values.at(lo),values.at(hi)};
    }
};
namespace bounded_sampling_detail {
using Square=std::vector<std::vector<double>>;
inline bool finite(const std::vector<double>& v,size_t n){
    return v.size()==n&&std::all_of(v.begin(),v.end(),[](double x){return std::isfinite(x);});
}
inline bool square(const Square& p,size_t n){
    if(p.size()!=n)return false;
    for(const auto& row:p)if(!finite(row,n))return false;
    return true;
}
inline bool inputCovariance(const Square& p,size_t n){
    if(!square(p,n)||!detail::covariancePsd(p,n))return false;
    for(size_t i=0;i<n;++i){if(p[i][i]<0)return false;for(size_t j=0;j<n;++j)if(p[i][j]!=p[j][i])return false;}
    return true;
}
inline Square propagate(const Square& p,const SamplingStep& s){
    if(s.transition.empty()){auto out=p;if(!s.process.empty())for(size_t i=0;i<p.size();++i)for(size_t j=0;j<p.size();++j)out[i][j]+=s.process[i][j];return out;}
    const size_t n=p.size();Square fp(n,std::vector<double>(n)),out=fp;
    for(size_t i=0;i<n;++i)for(size_t k=0;k<n;++k)for(size_t j=0;j<n;++j)fp[i][j]+=s.transition[i][k]*p[k][j];
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j){for(size_t k=0;k<n;++k)out[i][j]+=fp[i][k]*s.transition[j][k];if(!s.process.empty())out[i][j]+=s.process[i][j];}
    return out;
}
inline Noise project(const std::array<std::vector<double>,2>& h,const Square& p){
    Noise out{};for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<p.size();++i)for(size_t j=0;j<p.size();++j)out[a][b]+=h[a][i]*p[i][j]*h[b][j];return out;
}
inline double determinant(const Noise& s){return s[0][0]*s[1][1]-s[0][1]*s[1][0];}
inline double logPeak(const Noise& r){return -std::log(2*std::acos(-1.))-.5*std::log(determinant(r));}
// P_pred >= floor in Loewner order, so det innovation >= det(R+H floor H').
// On each calibration cell, whiten at its centre. ||A||<=1 and
// ||D|| <= sum radius_j sqrt(tr(S^-1 H_j floor H_j')) imply
// ||S^-1/2 deltaS S^-1/2|| <= 2||D||+||D||^2. No fitted envelope.
// Ordinary floating point is audited, not a formal interval-arithmetic proof.
inline double boxLogPeak(const SamplingStep& step,const Square& floor,const Noise& r,double box){
    const double base=std::log(determinant(r));double minimum=std::numeric_limits<double>::infinity();
    constexpr unsigned cells=24;const double radius=box/cells;
    const Noise d0=project(step.rows[1],floor),d1=project(step.rows[2],floor);
    for(unsigned x=0;x<cells;++x)for(unsigned y=0;y<cells;++y){
        const Pair z{-box+(2*x+1)*radius,-box+(2*y+1)*radius};auto h=step.rows[0];
        for(size_t a=0;a<2;++a)for(size_t i=0;i<h[a].size();++i)h[a][i]+=z[0]*step.rows[1][a][i]+z[1]*step.rows[2][a][i];
        auto s=project(h,floor);for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)s[a][b]+=r[a][b];
        const double det=determinant(s);if(!positiveNoise(s)||!std::isfinite(det))return logPeak(r);
        const auto trace=[&](const Noise& d){return (s[1][1]*d[0][0]+s[0][0]*d[1][1]-s[0][1]*d[1][0]-s[1][0]*d[0][1])/det;};
        const double t0=trace(d0),t1=trace(d1);if(t0<0||t1<0)return logPeak(r);
        const double delta=radius*(std::sqrt(t0)+std::sqrt(t1));const double rho=2*delta+delta*delta;
        const double lower=rho<1?std::max(base,std::log(det)+2*std::log1p(-rho)):base;
        minimum=std::min(minimum,lower);
    }
    // Outward margin is a numerical guard, not a machine-checked libm bound.
    return -std::log(2*std::acos(-1.))-.5*minimum+1e-10;
}
inline double logAdd(double a,double b){
    if(a==-INFINITY)return b;
    if(b==-INFINITY)return a;
    const double m=std::max(a,b);return m+std::log(std::exp(a-m)+std::exp(b-m));
}
// Invert the one-sided Bernoulli Chernoff bound at a FIXED proposal count.
// Unlike an absolute Hoeffding margin, this remains useful at low acceptance.
inline double acceptanceLower(uint64_t successes,uint64_t trials,double failure_probability){
    if(!successes)return 0;
    const double a=double(successes)/trials,target=std::log(1/failure_probability)/trials;
    if(successes==trials)return std::nextafter(std::exp(-target),0.);
    double lo=0,hi=a;
    for(unsigned i=0;i<80;++i){const double mid=.5*(lo+hi);
        const double kl=a*std::log(a/mid)+(1-a)*(std::log1p(-a)-std::log1p(-mid));
        if(kl>=target)lo=mid;else hi=mid;}
    return std::nextafter(lo,0.);
}
inline bool drawMarginal(const std::vector<double>& mean,const Square& covariance,const std::array<size_t,4>& index,
                         std::mt19937_64& random,std::normal_distribution<double>& normal,Vector& out){
    Matrix l{};Vector z{};for(double& v:z)v=normal(random);
    for(size_t i=0;i<4;++i)for(size_t j=0;j<=i;++j){double v=covariance[index[i]][index[j]];for(size_t k=0;k<j;++k)v-=l[i][k]*l[j][k];
        if(i==j){if(v<0||!std::isfinite(v))return false;l[i][j]=std::sqrt(v);}else if(l[j][j]>0)l[i][j]=v/l[j][j];else if(v!=0)return false;}
    for(size_t i=0;i<4;++i){out[i]=mean[index[i]];for(size_t j=0;j<=i;++j)out[i]+=l[i][j]*z[j];if(!std::isfinite(out[i]))return false;}
    return true;
}
} // namespace bounded_sampling_detail

inline SamplingResult samplePosterior(const SamplingProgram& program,const SamplingSettings& settings){
    using namespace bounded_sampling_detail;
    SamplingResult out;const auto fail=[&](const char* why){out.reason=why;out.numerical_bound_available=false;return out;};
    const size_t n=program.mean.size();const auto& model=program.faults;
    if(n<4||n>14||program.steps.empty()||program.steps.size()>128||!program.fixed_schedule_declared||!program.known_geometry_model_declared||
       !program.epoch||!program.stream||!program.calibration_revision)return fail("program_bound_or_model_required");
    if(settings.proposals<1||settings.proposals>32000000||settings.maximum_samples<32||settings.maximum_samples>262144||
       !std::isfinite(settings.calibration_box)||settings.calibration_box<3||settings.calibration_box>8||
       !std::isfinite(settings.numerical_failure_probability)||settings.numerical_failure_probability<1e-12||settings.numerical_failure_probability>=.1||
       !std::isfinite(settings.maximum_cdf_error)||settings.maximum_cdf_error<=0||settings.maximum_cdf_error>=.25)return fail("sampling_settings_bound");
    if(!finite(program.mean,n)||!inputCovariance(program.covariance,n)||
       !finite(program.mean_slope[0],n)||!finite(program.mean_slope[1],n))return fail("invalid_joint_prior");
    for(size_t i=0;i<4;++i){if(program.output[i]>=n)return fail("invalid_output_mapping");for(size_t j=0;j<i;++j)if(program.output[i]==program.output[j])return fail("duplicate_output_mapping");}
    if(!model.declared||!std::isfinite(model.probability)||model.probability<0||model.probability>1||!positiveNoise(model.covariance))return fail("fault_model_required");
    std::vector<Pair> peaks(program.steps.size()),proposal_fault(program.steps.size());
    auto first_covariance=program.covariance;bool first=true,any_raw=false;
    for(size_t k=0;k<program.steps.size();++k){const auto& s=program.steps[k];
        if(!s.sequence||!s.start_us||s.end_us<=s.start_us||s.end_us-s.start_us>40000||
           (k&&(s.sequence<=program.steps[k-1].sequence||s.end_us<=program.steps[k-1].end_us)))return fail("invalid_capture_schedule");
        if((!s.transition.empty()&&!square(s.transition,n))||(!s.process.empty()&&!inputCovariance(s.process,n))||
           (!s.input.empty()&&!finite(s.input,n)))return fail("invalid_motion_program");
        if(s.evidence==Evidence::GateOnlyCensored||(s.evidence==Evidence::ExogenousMissing&&s.guard_rejected))return fail("censored_likelihood_required");
        if(s.evidence==Evidence::ExogenousMissing&&!s.exogenous_missing_qualified)return fail("missingness_model_required");
        if(s.evidence!=Evidence::RawRetained&&s.evidence!=Evidence::ExogenousMissing)return fail("unknown_evidence_kind");
        if(s.evidence==Evidence::RawRetained&&(!s.interval_qualified||!s.independent_camera_noise))return fail("raw_noise_or_interval_unqualified");
        if(first){first_covariance=propagate(first_covariance,s);if(!detail::covariancePsd(first_covariance,n))return fail("invalid_prediction");}
        if(s.evidence==Evidence::ExogenousMissing)continue;
        for(size_t a=0;a<3;++a){for(size_t b=0;b<2;++b)if(!finite(s.rows[a][b],n))return fail("invalid_projection");for(double v:s.offset[a])if(!std::isfinite(v))return fail("invalid_projection");}
        if(!positiveNoise(s.noise)||!std::isfinite(s.value[0])||!std::isfinite(s.value[1]))return fail("invalid_raw_noise_or_value");
        any_raw=true;const Square floor=first?first_covariance:(s.process.empty()?Square(n,std::vector<double>(n)):s.process);first=false;
        Pair box_terms{},global_terms{};
        for(unsigned fault=0;fault<2;++fault){const auto& r=fault?model.covariance:s.noise;const double probability=fault?model.probability:1-model.probability;
            peaks[k][fault]=boxLogPeak(s,floor,r,settings.calibration_box);
            box_terms[fault]=probability?std::log(probability)+peaks[k][fault]:-INFINITY;
            global_terms[fault]=probability?std::log(probability)+logPeak(r):-INFINITY;
        }
        const double box_sum=logAdd(box_terms[0],box_terms[1]);out.log_box_envelope+=box_sum;
        out.log_global_envelope+=logAdd(global_terms[0],global_terms[1]);proposal_fault[k]={std::exp(box_terms[0]-box_sum),std::exp(box_terms[1]-box_sum)};
        if((model.probability>0&&proposal_fault[k][1]==0)||(model.probability<1&&proposal_fault[k][0]==0))return fail("fault_proposal_underflow");
    }
    if(!any_raw)return fail("raw_evidence_required");
    if(!std::isfinite(out.log_box_envelope)||!std::isfinite(out.log_global_envelope))return fail("nonfinite_envelope");
    std::mt19937_64 random(settings.seed);std::normal_distribution<double> normal;
    // 52 bits keep the half-unit exactly representable: strictly 0<U<1.
    const auto uniform=[&](){return (double(random()>>12)+.5)/4503599627370496.;};
    out.samples.reserve(settings.maximum_samples);
    for(uint64_t trial=0;trial<settings.proposals;++trial){++out.proposals;Pair z{};
        for(double& v:z){bool found=false;for(unsigned tries=0;tries<64;++tries){v=normal(random);if(std::abs(v)<=settings.calibration_box){found=true;break;}}if(!found)return fail("calibration_proposal_budget");}
        auto mean=program.mean;auto covariance=program.covariance;
        for(size_t i=0;i<n;++i)mean[i]+=z[0]*program.mean_slope[0][i]+z[1]*program.mean_slope[1][i];
        bool accepted=true;
        for(size_t k=0;k<program.steps.size();++k){const auto& s=program.steps[k];
            if(!s.transition.empty()){std::vector<double> next(n);for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)next[i]+=s.transition[i][j]*mean[j];mean=std::move(next);}
            if(!s.input.empty())for(size_t i=0;i<n;++i)mean[i]+=s.input[i];
            if(!s.transition.empty()||!s.process.empty())covariance=propagate(covariance,s);
            if(s.evidence==Evidence::ExogenousMissing)continue;
            const unsigned fault=uniform()<proposal_fault[k][1];auto h=s.rows[0];Pair residual{};
            for(size_t a=0;a<2;++a){residual[a]=s.value[a]-s.offset[0][a]-z[0]*s.offset[1][a]-z[1]*s.offset[2][a];
                for(size_t i=0;i<n;++i){h[a][i]+=z[0]*s.rows[1][a][i]+z[1]*s.rows[2][a][i];residual[a]-=h[a][i]*mean[i];}}
            ++out.factor_evaluations;const auto update=conditionGaussian(mean,covariance,h,residual,fault?model.covariance:s.noise,n);
            if(!update.valid)return fail("invalid_conditional_update");
            const double log_accept=update.log_likelihood-peaks[k][fault];
            if(!std::isfinite(log_accept)||log_accept>0)return fail("likelihood_envelope_violation");
            if(std::log(uniform())>log_accept){accepted=false;break;}
        }
        if(!accepted)continue;
        ++out.accepted;if(out.samples.size()<settings.maximum_samples){Vector draw{};if(!drawMarginal(mean,covariance,program.output,random,normal,draw))return fail("invalid_conditional_draw");out.samples.push_back(draw);}
    }
    // Fixed-proposal Bernoulli Chernoff lower bound on acceptance. DKW is
    // conditional on the accepted count: accepted values are iid and independent
    // of that count. Keeping the FIRST storage-cap draws does not select values.
    const double delta=settings.numerical_failure_probability;
    out.acceptance_lower=acceptanceLower(out.accepted,out.proposals,delta/2);
    if(out.samples.size()<32||out.acceptance_lower<=0)return fail("posterior_sampling_budget");
    const double outside_axis=std::erfc(settings.calibration_box/std::sqrt(2.));const double outside=2*outside_axis-outside_axis*outside_axis;
    const double log_odds=std::log(outside)-std::log1p(-outside)+out.log_global_envelope-out.log_box_envelope-std::log(out.acceptance_lower);
    out.outside_posterior_mass_upper=log_odds>=0?1/(1+std::exp(-log_odds)):std::exp(log_odds)/(1+std::exp(log_odds));
    out.sampling_cdf_error=std::sqrt(std::log(16/delta)/(2*out.samples.size()));
    out.cdf_error=std::min(1.,out.sampling_cdf_error+out.outside_posterior_mass_upper);
    if(out.cdf_error>settings.maximum_cdf_error)return fail("cdf_error_budget");
    out.numerical_bound_available=true;out.reason="offline_randomized_cdf_bound_only";return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood
