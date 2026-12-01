#pragma once
#include "relative_navigation_posterior_update.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
struct QuadraticPredictiveCorrection {
    bool valid{};Pair mean_shift{};Noise residual{};size_t evaluations{};
};
// Gaussian second-order identities: E[f]-f(mu)=tr(H P)/2;
// Cov(quadratic remainder_a,remainder_b)=tr(H_a P H_b P)/2.
// This residual is numerical-model approximation uncertainty, not camera R.
// The exact identities hold for quadratic maps. A general renderer retains
// Taylor approximation error; no confidence certificate is implied.
template<class Renderer>QuadraticPredictiveCorrection quadraticPredictiveCorrection(
        const std::vector<double>& mean,const TrajectorySquare& covariance,const std::vector<size_t>& active,Renderer render){
    QuadraticPredictiveCorrection out;const size_t n=mean.size(),d=active.size();
    if(!n||n>128||covariance.n!=n||covariance.values.size()!=n*n||d>n||!detail::covariancePsd(covariance,n))return out;
    for(size_t i=0;i<d;++i)if(active[i]>=n||(i&&active[i]<=active[i-1]))return out;
    Pair centre{};++out.evaluations;if(!render(mean,centre))return out;
    std::array<TrajectorySquare,2> hessian{TrajectorySquare(d),TrajectorySquare(d)};
    std::vector<double> step(d);for(size_t i=0;i<d;++i)step[i]=std::pow(std::numeric_limits<double>::epsilon(),.25)*(1+std::abs(mean[active[i]]));
    for(size_t i=0;i<d;++i){auto lo=mean,hi=mean;lo[active[i]]-=step[i];hi[active[i]]+=step[i];Pair a{},b{};out.evaluations+=2;
        if(!render(lo,a)||!render(hi,b))return out;
        for(size_t axis=0;axis<2;++axis)hessian[axis][i][i]=(a[axis]-2*centre[axis]+b[axis])/(step[i]*step[i]);
        for(size_t j=0;j<i;++j){Pair pp{},pm{},mp{},mm{};auto x=mean;x[active[i]]+=step[i];x[active[j]]+=step[j];
            out.evaluations+=4;if(!render(x,pp))return out;x[active[j]]-=2*step[j];if(!render(x,pm))return out;
            x[active[i]]-=2*step[i];if(!render(x,mm))return out;x[active[j]]+=2*step[j];if(!render(x,mp))return out;
            for(size_t axis=0;axis<2;++axis)hessian[axis][i][j]=hessian[axis][j][i]=(pp[axis]-pm[axis]-mp[axis]+mm[axis])/(4*step[i]*step[j]);}}
    std::array<TrajectorySquare,2> hp{TrajectorySquare(d),TrajectorySquare(d)};
    for(size_t axis=0;axis<2;++axis)for(size_t i=0;i<d;++i)for(size_t j=0;j<d;++j){
        if(!std::isfinite(hessian[axis][i][j]))return out;
        out.mean_shift[axis]+=.5*hessian[axis][i][j]*covariance[active[i]][active[j]];
        for(size_t k=0;k<d;++k)hp[axis][i][k]+=hessian[axis][i][j]*covariance[active[j]][active[k]];}
    for(size_t a=0;a<2;++a)for(size_t b=0;b<=a;++b){long double value=0;
        for(size_t i=0;i<d;++i)for(size_t j=0;j<d;++j)value+=.5L*hp[a][i][j]*hp[b][j][i];
        out.residual[a][b]=out.residual[b][a]=double(value);}
    out.valid=std::isfinite(out.mean_shift[0])&&std::isfinite(out.mean_shift[1])&&out.residual[0][0]>=0&&out.residual[1][1]>=0&&detail::covariancePsd(out.residual,2);
    return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood
