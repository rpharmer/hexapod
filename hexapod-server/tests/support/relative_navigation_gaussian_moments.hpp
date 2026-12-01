#pragma once
#include "relative_navigation_conditional_trajectory.hpp"
#include <limits>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE comparator: positive spherical-radial cubature. This approximates
// Gaussian integrals; it is not an exact posterior or a confidence certificate.
struct GaussianMoments {
    bool valid{};size_t rank{};double reconstruction_error{};
    std::vector<double> mean;TrajectorySquare covariance,cross;
};
// Pivoted square root with an explicit reconstruction audit. Only residuals
// within floating-point roundoff may be null; no jitter or tuned rank cutoff.
inline bool momentRoot(const TrajectorySquare& p,std::vector<std::vector<double>>& columns,double& error){
    const size_t n=p.n;if(!n||!detail::covariancePsd(p,n))return false;
    auto residual=p;double scale=0;for(size_t i=0;i<n;++i)scale=std::max(scale,std::abs(p[i][i]));
    const double tolerance=64*n*std::numeric_limits<double>::epsilon()*scale;
    columns.clear();
    for(size_t k=0;k<n;++k){size_t pivot=0;for(size_t i=1;i<n;++i)if(residual[i][i]>residual[pivot][pivot])pivot=i;
        if(residual[pivot][pivot]<=tolerance)break;
        std::vector<double> column(n);const double root=std::sqrt(residual[pivot][pivot]);
        for(size_t i=0;i<n;++i)column[i]=residual[i][pivot]/root;
        for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j)residual[i][j]=residual[j][i]=residual[i][j]-column[i]*column[j];
        columns.push_back(std::move(column));
    }
    error=0;for(double value:residual.values)error=std::max(error,std::abs(value));
    return error<=tolerance;
}
template<class Function>GaussianMoments gaussianMoments(const std::vector<double>& mean,const TrajectorySquare& covariance,size_t output,Function function){
    GaussianMoments out;const size_t n=mean.size();if(covariance.n!=n||!output)return out;
    for(double value:mean)if(!std::isfinite(value))return out;
    std::vector<std::vector<double>> columns;if(!momentRoot(covariance,columns,out.reconstruction_error))return out;
    out.rank=columns.size();out.mean.resize(output);out.covariance=TrajectorySquare(output);out.cross=TrajectorySquare(n+output);
    if(columns.empty()){out.valid=function(mean,out.mean)&&out.mean.size()==output;
        for(double value:out.mean)out.valid=out.valid&&std::isfinite(value);
        return out;}
    const double radius=std::sqrt(double(columns.size())),weight=1./(2*columns.size());
    std::vector<std::vector<double>> inputs,values;
    for(const auto& column:columns)for(double sign:{-1.,1.}){auto x=mean;for(size_t i=0;i<n;++i)x[i]+=sign*radius*column[i];
        std::vector<double> y(output);if(!function(x,y)||y.size()!=output)return out;
        for(size_t i=0;i<output;++i){if(!std::isfinite(y[i]))return out;out.mean[i]+=weight*y[i];}
        inputs.push_back(std::move(x));values.push_back(std::move(y));}
    for(size_t s=0;s<values.size();++s){for(size_t i=0;i<output;++i)for(size_t j=i;j<output;++j)
            out.covariance[i][j]=out.covariance[j][i]=out.covariance[i][j]+weight*(values[s][i]-out.mean[i])*(values[s][j]-out.mean[j]);
        for(size_t i=0;i<n;++i)for(size_t j=0;j<output;++j)out.cross[i][j]+=weight*(inputs[s][i]-mean[i])*(values[s][j]-out.mean[j]);}
    out.valid=detail::covariancePsd(out.covariance,output);return out;
}
// Joint-Gaussian conditioning with nonlinear statistical moments. The
// measurement covariance includes the unchanged original camera noise once.
inline GaussianUpdate conditionMoments(const std::vector<double>& mean,const TrajectorySquare& covariance,const GaussianMoments& moments,Pair observed,const Noise& noise,std::vector<double>& next,TrajectorySquare& p){
    const size_t n=mean.size();
    if(!moments.valid||moments.mean.size()!=2||moments.covariance.n!=2||moments.cross.n!=n+2||covariance.n!=n||!positiveNoise(noise))return {};
    Noise s=noise;for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)s[a][b]+=moments.covariance[a][b];
    const double det=s[0][0]*s[1][1]-s[0][1]*s[1][0];if(!positiveNoise(s)||!std::isfinite(det))return {};
    const Pair r{observed[0]-moments.mean[0],observed[1]-moments.mean[1]};
    const double nis=(s[1][1]*r[0]*r[0]-(s[0][1]+s[1][0])*r[0]*r[1]+s[0][0]*r[1]*r[1])/det;
    const double evidence=-std::log(2*std::acos(-1.))-.5*(std::log(det)+nis);if(!std::isfinite(evidence)||nis<0)return {};
    next=mean;p=covariance;std::vector<Pair> gain(n);
    for(size_t i=0;i<n;++i){const Pair c{moments.cross[i][0],moments.cross[i][1]};
        gain[i]={(c[0]*s[1][1]-c[1]*s[0][1])/det,(c[1]*s[0][0]-c[0]*s[1][0])/det};next[i]+=gain[i][0]*r[0]+gain[i][1]*r[1];if(!std::isfinite(next[i]))return {};}
    for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j){double value=covariance[i][j];
        for(size_t a=0;a<2;++a){value-=gain[i][a]*moments.cross[j][a]+moments.cross[i][a]*gain[j][a];
            for(size_t b=0;b<2;++b)value+=gain[i][a]*s[a][b]*gain[j][b];}p[i][j]=p[j][i]=value;}
    if(!detail::covariancePsd(p,n))return {};
    return {true,evidence,nis};
}
}
