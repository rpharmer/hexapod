#pragma once
#include "relative_navigation_conditional_likelihood.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// TEST ONLY: line-search IEKF / Gauss-Newton Laplace approximation. The prior
// and observation noise remain FIXED throughout a solve. Iterations are not
// additional observations. No covariance inverse, jitter or rank truncation.
// Represent x=m+P*u, so the prior quadratic is u'P*u even when P is singular.
struct NonlinearUpdateAudit {
    unsigned iterations{},backtracks{},evaluations{};
    double initial_objective{},final_objective{},decrement{},likelihood_fraction{};
    const char* reason{"not_started"};
};
template<class Mean,class Covariance,class Domain,class Prediction,class Linearization>
GaussianUpdate conditionIteratedMode(const Mean& prior,const Covariance& covariance,Pair observation,const Noise& noise,size_t n,
                                  Domain domain,Prediction predict,Linearization linearize,Mean& mean,Covariance& next,NonlinearUpdateAudit& audit){
    audit={};
    if(!positiveNoise(noise)||!domain(prior)){audit.reason="invalid_nonlinear_prior_or_noise";return {};}
    const double det=noise[0][0]*noise[1][1]-noise[0][1]*noise[1][0];
    const Noise inverse{{{noise[1][1]/det,-noise[0][1]/det},{-noise[1][0]/det,noise[0][0]/det}}};
    const auto quadratic=[&](Pair v){return v[0]*(inverse[0][0]*v[0]+inverse[0][1]*v[1])+v[1]*(inverse[1][0]*v[0]+inverse[1][1]*v[1]);};
    std::vector<double> u(n),x=prior;
    const auto evaluate=[&](const auto& precision,const auto& state,double& value,Pair& predicted){
        ++audit.evaluations;if(!domain(state)||!predict(state,predicted))return false;
        double penalty=0;for(size_t i=0;i<n;++i)penalty+=precision[i]*(state[i]-prior[i]);
        const Pair residual{observation[0]-predicted[0],observation[1]-predicted[1]};
        value=.5*(penalty+quadratic(residual));return std::isfinite(value)&&penalty>=0&&value>=0;
    };
    double objective{};Pair predicted{};
    if(!evaluate(u,x,objective,predicted)){audit.reason="invalid_nonlinear_initial_objective";return {};}
    audit.initial_objective=objective;
    constexpr unsigned max_iterations=40,max_backtracks=32;
    for(unsigned iteration=0;iteration<max_iterations;++iteration){
        audit.iterations=iteration+1;
        std::array<std::vector<double>,2> h{std::vector<double>(n),std::vector<double>(n)};
        if(!linearize(x,predicted,h)){audit.reason="unsupported_nonlinear_linearization";return {};}
        Pair corrected{observation[0]-predicted[0],observation[1]-predicted[1]};
        std::vector<Pair> ph(n),gain(n);Noise innovation=noise;
        for(size_t a=0;a<2;++a)for(size_t i=0;i<n;++i){corrected[a]+=h[a][i]*(x[i]-prior[i]);
            for(size_t j=0;j<n;++j)ph[i][a]+=covariance[i][j]*h[a][j];}
        for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<n;++i)innovation[a][b]+=h[a][i]*ph[i][b];
        const double determinant=innovation[0][0]*innovation[1][1]-innovation[0][1]*innovation[1][0];
        if(!positiveNoise(innovation)||!std::isfinite(determinant)){audit.reason="invalid_nonlinear_innovation";return {};}
        const Pair solved{(innovation[1][1]*corrected[0]-innovation[0][1]*corrected[1])/determinant,
                          (innovation[0][0]*corrected[1]-innovation[1][0]*corrected[0])/determinant};
        std::vector<double> direction(n),dx(n);
        for(size_t i=0;i<n;++i)direction[i]=h[0][i]*solved[0]+h[1][i]*solved[1]-u[i];
        for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)dx[i]+=covariance[i][j]*direction[j];
        Pair image_direction{};double prior_decrement=0;
        for(size_t i=0;i<n;++i){prior_decrement+=direction[i]*dx[i];for(size_t a=0;a<2;++a)image_direction[a]+=h[a][i]*dx[i];}
        const double decrement=prior_decrement+quadratic(image_direction);
        if(!std::isfinite(decrement)||decrement<0){audit.reason="invalid_nonlinear_decrement";return {};}
        audit.decrement=std::sqrt(decrement);audit.final_objective=objective;
        // Dimensionless Gauss-Newton decrement, not a geometry/innovation gate.
        if(audit.decrement<=1e-6*(1+std::sqrt(2*objective))){
            auto unused_mean=prior;auto candidate_covariance=covariance;
            const auto update=conditionGaussianPrepared(prior,covariance,h,corrected,noise,n,ph,gain,unused_mean,candidate_covariance,true);
            if(!update.valid||!detail::covariancePsd(candidate_covariance,n)){audit.reason="invalid_nonlinear_final_covariance";return {};}
            // Gauss-Newton Laplace evidence at the accepted mode. Account for
            // prior displacement AND actual nonlinear residual exactly once;
            // do not multiply per-iteration pseudo-observation likelihoods.
            const double log_evidence=-std::log(2*std::acos(-1.0))-.5*std::log(determinant)-objective;
            if(!std::isfinite(log_evidence)){audit.reason="invalid_nonlinear_evidence";return {};}
            mean=x;next=std::move(candidate_covariance);audit.reason="converged";
            return {true,log_evidence,2*objective};
        }
        bool accepted=false;double alpha=1;
        for(unsigned trial=0;trial<max_backtracks;++trial,alpha*=.5){
            auto proposed_u=u,proposed_x=prior;
            for(size_t i=0;i<n;++i)proposed_u[i]+=alpha*direction[i];
            for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)proposed_x[i]+=covariance[i][j]*proposed_u[j];
            double proposed_objective{};Pair proposed_image{};
            if(evaluate(proposed_u,proposed_x,proposed_objective,proposed_image)&&proposed_objective<=objective-1e-4*alpha*decrement){
                u=std::move(proposed_u);x=std::move(proposed_x);objective=proposed_objective;predicted=proposed_image;accepted=true;break;
            }++audit.backtracks;
        }
        if(!accepted){audit.reason="nonlinear_line_search_failed";return {};}
    }
    audit.reason="nonlinear_iteration_limit";return {};
}
// Progressive likelihood: process L(x)^delta, with deltas summing to exactly
// ONE. R/delta is an algebraic representation of the fractional likelihood,
// not new noise. Include its normalization constant in every evidence term.
// Means/covariances are Gaussian moment approximations; no exact posterior or
// calibration claim. Reject the entire solve if the full likelihood cannot be
// consumed inside the original domain. Never clamp a mean or drop a branch.
template<class Mean,class Covariance,class Domain,class Prediction,class Linearization>
GaussianUpdate conditionDomainSafe(const Mean& prior,const Covariance& covariance,Pair observation,const Noise& noise,size_t n,
                                  Domain domain,Prediction predict,Linearization linearize,Mean& mean,Covariance& next,NonlinearUpdateAudit& audit,double maximum_fraction=1){
    audit={};if(!positiveNoise(noise)||!domain(prior)||!std::isfinite(maximum_fraction)||maximum_fraction<=0||maximum_fraction>1){audit.reason="invalid_nonlinear_prior_or_noise";return {};}
    auto current=prior;auto current_covariance=covariance;double fraction=0,log_evidence=0;
    const double logdet=std::log(noise[0][0]*noise[1][1]-noise[0][1]*noise[1][0]),log2pi=std::log(2*std::acos(-1.0));
    constexpr unsigned maximum_steps=128,maximum_backtracks=32;
    for(unsigned step=0;step<maximum_steps;++step){
        ++audit.iterations;Pair predicted{};++audit.evaluations;
        if(!predict(current,predicted)){audit.reason="unsupported_progressive_prediction";return {};}
        std::array<std::vector<double>,2> h{std::vector<double>(n),std::vector<double>(n)};
        if(!linearize(current,predicted,h)){audit.reason="unsupported_progressive_linearization";return {};}
        std::vector<Pair> ph(n),gain(n);for(size_t i=0;i<n;++i)for(size_t a=0;a<2;++a)for(size_t j=0;j<n;++j)ph[i][a]+=current_covariance[i][j]*h[a][j];
        const Pair residual{observation[0]-predicted[0],observation[1]-predicted[1]};
        double delta=std::min(maximum_fraction,1-fraction);bool accepted=false;
        for(unsigned trial=0;trial<maximum_backtracks;++trial,delta*=.5){
            Noise fractional=noise;for(auto& row:fractional)for(auto& v:row)v/=delta;
            auto proposed=current;auto proposed_covariance=current_covariance;
            const auto u=conditionGaussianPrepared(current,current_covariance,h,residual,fractional,n,ph,gain,proposed,proposed_covariance,true);
            if(u.valid&&domain(proposed)){
                if(!detail::covariancePsd(proposed_covariance,n)){audit.reason="invalid_progressive_covariance";return {};}
                const double log_constant=(1-delta)*log2pi+.5*(1-delta)*logdet-std::log(delta);
                log_evidence+=u.log_likelihood+log_constant;
                if(!std::isfinite(log_evidence)){audit.reason="invalid_progressive_evidence";return {};}
                current=std::move(proposed);current_covariance=std::move(proposed_covariance);fraction+=delta;audit.likelihood_fraction=fraction;accepted=true;break;
            }++audit.backtracks;
        }
        if(!accepted){audit.reason="progressive_domain_step_failed";return {};}
        if(fraction==1){mean=std::move(current);next=std::move(current_covariance);audit.reason="completed_likelihood";return {true,log_evidence,0};}
    }
    audit.reason="progressive_step_limit";return {};
}
} // namespace test_local::relative_navigation::conditional_likelihood
