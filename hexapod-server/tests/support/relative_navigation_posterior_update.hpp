#pragma once
#include "relative_navigation_gaussian_moments.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE ONLY. A fixed whitened prior z~N(0,I), never replaced by an
// intermediate posterior. Statistical-linearization error is separate from R.
// The normalized surrogate likelihood is NOT the DPLF optimization score.
struct PosteriorUpdateAudit {
    unsigned outer{},inner{},backtracks{},evaluations{};
    double root_error{},proxy_score{-INFINITY},last_mean_change{},last_covariance_change{};
    const char* reason{"not_started"};bool fixed_point{};
};
// Deliberately not GaussianUpdate: an observation-dependent SLR surrogate
// normalizer must NOT be wired into mixture branch probabilities as evidence.
struct PosteriorUpdateResult {
    bool valid{};double surrogate_log_normalizer{},nis{};bool nonlinear_evidence_available{};
    std::vector<double> latent_mean{};TrajectorySquare latent_covariance{};
};
struct PosteriorRegression {bool valid{};Pair expected{},offset{};Noise omega{};std::array<std::vector<double>,2> h;};
inline bool positiveSolve(const TrajectorySquare& a,const std::vector<double>& rhs,std::vector<double>& result){
    const size_t n=a.n;if(rhs.size()!=n)return false;TrajectorySquare lower(n);
    for(size_t i=0;i<n;++i)for(size_t j=0;j<=i;++j){double value=a[i][j];for(size_t k=0;k<j;++k)value-=lower[i][k]*lower[j][k];
        if(i==j){if(!std::isfinite(value)||value<=0)return false;lower[i][j]=std::sqrt(value);}else lower[i][j]=value/lower[j][j];}
    result=rhs;for(size_t i=0;i<n;++i){for(size_t k=0;k<i;++k)result[i]-=lower[i][k]*result[k];result[i]/=lower[i][i];}
    for(size_t i=n;i-->0;){for(size_t k=i+1;k<n;++k)result[i]-=lower[k][i]*result[k];result[i]/=lower[i][i];}
    for(double value:result)if(!std::isfinite(value))return false;
    return true;
}
template<class Predict>PosteriorRegression posteriorRegression(const std::vector<double>& mean,const TrajectorySquare& covariance,Predict predict,PosteriorUpdateAudit& audit){
    PosteriorRegression out;const size_t n=mean.size();if(covariance.n!=n||!n)return out;
    std::vector<std::vector<double>> root;double error=0;if(!momentRoot(covariance,root,error)||root.size()!=n)return out;
    const double radius=std::sqrt(double(n)),weight=1./(2*n);std::vector<std::vector<double>> points;std::vector<Pair> values;
    for(const auto& column:root)for(double sign:{-1.,1.}){auto x=mean;for(size_t i=0;i<n;++i)x[i]+=sign*radius*column[i];Pair value{};++audit.evaluations;
        if(!predict(x,value)||!std::isfinite(value[0])||!std::isfinite(value[1]))return out;
        for(size_t axis=0;axis<2;++axis)out.expected[axis]+=weight*value[axis];
        points.push_back(std::move(x));values.push_back(value);}
    out.offset=out.expected;
    for(size_t axis=0;axis<2;++axis){std::vector<double> cross(n);for(size_t s=0;s<points.size();++s)for(size_t i=0;i<n;++i)cross[i]+=weight*(points[s][i]-mean[i])*(values[s][axis]-out.expected[axis]);
        if(!positiveSolve(covariance,cross,out.h[axis]))return out;
        for(size_t i=0;i<n;++i)out.offset[axis]-=out.h[axis][i]*mean[i];}
    // Positive weighted regression residuals avoid subtractive PSD repair.
    for(size_t s=0;s<points.size();++s){Pair residual=values[s];for(size_t a=0;a<2;++a){residual[a]-=out.expected[a];for(size_t i=0;i<n;++i)residual[a]-=out.h[a][i]*(points[s][i]-mean[i]);}
        for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)out.omega[a][b]+=weight*residual[a]*residual[b];}
    out.valid=detail::covariancePsd(out.omega,2);return out;
}
inline Noise posteriorNoise(const Noise& camera,const Noise& omega){Noise out=camera;for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)out[a][b]+=omega[a][b];return out;}
inline double posteriorQuadratic(Pair value,const Noise& p){const double det=p[0][0]*p[1][1]-p[0][1]*p[1][0];
    return (p[1][1]*value[0]*value[0]-(p[0][1]+p[1][0])*value[0]*value[1]+p[0][0]*value[1]*value[1])/det;}
// Damped posterior SLR (nested mean/covariance loops), in a fixed latent prior.
// Nonlinear moment integrals use positive third-degree cubature, not exact SLR.
// Proxy-based outer stopping is reported honestly, not called convergence.
template<class Predict>PosteriorUpdateResult conditionPosteriorLinearized(const std::vector<double>& prior,const TrajectorySquare& covariance,Pair observation,const Noise& camera,
    Predict physical_predict,std::vector<double>& mean,TrajectorySquare& next,PosteriorUpdateAudit& audit,bool differentiated_mean=false){
    audit={};const size_t n=prior.size();if(covariance.n!=n||!positiveNoise(camera)){audit.reason="invalid_posterior_prior_or_noise";return {};}
    for(double value:prior)if(!std::isfinite(value)){audit.reason="nonfinite_posterior_prior";return {};}
    if(!std::isfinite(observation[0])||!std::isfinite(observation[1])){audit.reason="nonfinite_posterior_observation";return {};}
    std::vector<std::vector<double>> root;if(!momentRoot(covariance,root,audit.root_error)){audit.reason="invalid_posterior_prior_root";return {};}
    const size_t r=root.size();const auto predict=[&](const std::vector<double>& z,Pair& value){auto x=prior;for(size_t k=0;k<r;++k)for(size_t i=0;i<n;++i)x[i]+=root[k][i]*z[k];return physical_predict(x,value);};
    if(!r){Pair value{};if(!predict({},value)){audit.reason="invalid_posterior_atom";return {};}
        const double nis=posteriorQuadratic({observation[0]-value[0],observation[1]-value[1]},camera),det=camera[0][0]*camera[1][1]-camera[0][1]*camera[1][0];
        const double evidence=-std::log(2*std::acos(-1.))-.5*(std::log(det)+nis);if(!std::isfinite(evidence)){audit.reason="invalid_posterior_atom_evidence";return {};}
        mean=prior;next=covariance;audit.fixed_point=true;audit.reason="posterior_atom";return {true,evidence,nis,true};}
    const std::vector<double> zero(r);TrajectorySquare identity(r);for(size_t i=0;i<r;++i)identity[i][i]=1;
    auto current=zero;auto current_covariance=identity;auto best_mean=current;auto best_covariance=current_covariance;
    GaussianUpdate best_update;double best_proxy=-INFINITY;
    const auto linear=[&](const PosteriorRegression& regression,const Noise& omega,auto& m,auto& p){m=zero;p=identity;
        return conditionGaussian(m,p,regression.h,Pair{observation[0]-regression.offset[0],observation[1]-regression.offset[1]},posteriorNoise(camera,omega),r);};
    const auto cost=[&](const std::vector<double>& m,const PosteriorRegression& regression,const Noise& omega){double value=posteriorQuadratic({regression.expected[0]-observation[0],regression.expected[1]-observation[1]},posteriorNoise(camera,omega));for(double x:m)value+=x*x;return .5*value;};
    const auto commit=[&](const auto& m,const auto& p,const GaussianUpdate& update){auto output=prior;TrajectorySquare result(n);
        for(size_t i=0;i<n;++i)for(size_t k=0;k<r;++k)output[i]+=root[k][i]*m[k];
        TrajectorySquare cross(n+r);for(size_t i=0;i<n;++i)for(size_t k=0;k<r;++k)for(size_t j=0;j<r;++j)cross[i][k]+=root[j][i]*p[j][k];
        for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j){double value=0;for(size_t k=0;k<r;++k)value+=cross[i][k]*root[k][j];result[i][j]=result[j][i]=value;}
        if(!detail::covariancePsd(result,n))return PosteriorUpdateResult{};
        mean=std::move(output);next=std::move(result);return PosteriorUpdateResult{update.valid,update.log_likelihood,update.nis,false,m,p};};
    constexpr unsigned max_outer=20,max_inner=30,max_backtracks=24;constexpr double mean_tolerance=1e-7,covariance_tolerance=1e-7;
    for(unsigned outer=0;outer<max_outer;++outer){audit.outer=outer+1;
        auto regression=posteriorRegression(current,current_covariance,predict,audit);if(!regression.valid){audit.reason="invalid_posterior_regression";return {};}
        const Noise omega=regression.omega;
        for(unsigned inner=0;inner<max_inner;++inner){++audit.inner;std::vector<double> proposal;TrajectorySquare proposal_covariance;
            auto direction_regression=regression;
            if(differentiated_mean){
                // Differentiate the SAME fixed-covariance cubature objective
                // used by line search. Finite cubature does not satisfy the
                // exact Gaussian Stein identity underlying SLR's Jacobian.
                for(size_t j=0;j<r;++j){auto lo=current,hi=current;lo[j]-=1e-5;hi[j]+=1e-5;
                    const auto a=posteriorRegression(lo,current_covariance,predict,audit),b=posteriorRegression(hi,current_covariance,predict,audit);
                    if(!a.valid||!b.valid){audit.reason="invalid_expected_measurement_derivative";return {};}
                    for(size_t axis=0;axis<2;++axis)direction_regression.h[axis][j]=(b.expected[axis]-a.expected[axis])/2e-5;}
                direction_regression.offset=regression.expected;for(size_t axis=0;axis<2;++axis)for(size_t j=0;j<r;++j)direction_regression.offset[axis]-=direction_regression.h[axis][j]*current[j];
            }
            const auto update=linear(direction_regression,omega,proposal,proposal_covariance);if(!update.valid){audit.reason="invalid_posterior_linear_update";return {};}
            double change=0,norm=0;for(size_t i=0;i<r;++i){change+=std::pow(proposal[i]-current[i],2);norm+=current[i]*current[i];}
            audit.last_mean_change=std::sqrt(change)/(1+std::sqrt(norm));if(audit.last_mean_change<=mean_tolerance)break;
            const double before=cost(current,regression,omega);bool accepted=false;double alpha=1,accepted_cost=INFINITY;
            for(unsigned backtrack=0;backtrack<max_backtracks;++backtrack,alpha*=.5){auto trial=current;for(size_t i=0;i<r;++i)trial[i]+=alpha*(proposal[i]-current[i]);
                auto trial_regression=posteriorRegression(trial,current_covariance,predict,audit);
                const double after=trial_regression.valid?cost(trial,trial_regression,omega):INFINITY;
                if(std::isfinite(after)&&after<before){current=std::move(trial);regression=std::move(trial_regression);accepted_cost=after;accepted=true;break;}++audit.backtracks;}
            if(!accepted){audit.reason="posterior_mean_line_search_failed";return {};}
            // Published DPLF significant-decrease stop, NOT a claim of
            // numerical stationarity. Outer proxy/fixed-point status is separate.
            if(accepted_cost>=.9*before)break;
            if(inner+1==max_inner){audit.reason="posterior_inner_limit";return {};}
        }
        regression=posteriorRegression(current,current_covariance,predict,audit);if(!regression.valid){audit.reason="invalid_posterior_final_regression";return {};}
        std::vector<double> proposed_mean;TrajectorySquare proposed_covariance;const auto update=linear(regression,omega,proposed_mean,proposed_covariance);
        if(!update.valid){audit.reason="invalid_posterior_covariance_update";return {};}
        double dc=0,dm=0;for(size_t i=0;i<r;++i){dm=std::max(dm,std::abs(proposed_mean[i]-current[i]));for(size_t j=0;j<r;++j)dc=std::max(dc,std::abs(proposed_covariance[i][j]-current_covariance[i][j]));}
        audit.last_covariance_change=dc;
        const Noise effective=posteriorNoise(camera,omega);const double det=effective[0][0]*effective[1][1]-effective[0][1]*effective[1][0];
        const double proxy=-cost(current,regression,omega)-.5*std::log(det); // NOT marginal evidence.
        if(!std::isfinite(proxy)){audit.reason="invalid_posterior_proxy";return {};}
        if(dm<=mean_tolerance&&dc<=covariance_tolerance){audit.fixed_point=true;audit.reason="posterior_fixed_point";return commit(proposed_mean,proposed_covariance,update);}
        if(best_update.valid&&proxy<=best_proxy+std::log(1/.999)){
            audit.proxy_score=best_proxy;audit.reason="posterior_proxy_stopped_not_fixed_point";return commit(best_mean,best_covariance,best_update);}
        best_proxy=proxy;best_mean=current;best_covariance=proposed_covariance;best_update=update;audit.proxy_score=proxy;
        current_covariance=std::move(proposed_covariance);
    }
    audit.reason="posterior_outer_limit";return {};
}
}
