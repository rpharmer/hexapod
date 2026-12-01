#pragma once
#include "relative_navigation_gaussian_moments.hpp"
#include <numeric>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE fixed-local-prior quadrature. See DLMF 3.5(vi): eigenvalues of
// the probabilists' Hermite Jacobi matrix; squared first eigenvector entries
// integrate a NORMALIZED standard normal, not exp(-x*x) without its constant.
struct NormalQuadrature {bool valid{};std::vector<double> nodes,weights;};
inline NormalQuadrature normalQuadrature(unsigned order) {
    NormalQuadrature out;if(!order||order>33)return out;
    TrajectorySquare a(order),v(order);
    for(unsigned i=0;i<order;++i){v[i][i]=1;if(i)a[i-1][i]=a[i][i-1]=std::sqrt(double(i));}
    bool converged=order==1;
    for(unsigned iteration=0;iteration<100*order*order&&!converged;++iteration) {
        unsigned p=0,q=1;double maximum=0,scale=1;
        for(unsigned i=0;i<order;++i){scale=std::max(scale,std::abs(a[i][i]));for(unsigned j=i+1;j<order;++j)
            if(std::abs(a[i][j])>maximum){maximum=std::abs(a[i][j]);p=i;q=j;}}
        if(maximum<=8*std::numeric_limits<double>::epsilon()*scale){converged=true;break;}
        const double theta=.5*std::atan2(2*a[p][q],a[q][q]-a[p][p]),c=std::cos(theta),s=std::sin(theta);
        const double x=a[p][p],y=a[q][q],z=a[p][q];
        a[p][p]=c*c*x-2*c*s*z+s*s*y;a[q][q]=s*s*x+2*c*s*z+c*c*y;a[p][q]=a[q][p]=0;
        for(unsigned k=0;k<order;++k)if(k!=p&&k!=q){const double b=a[k][p],d=a[k][q];a[k][p]=a[p][k]=c*b-s*d;a[k][q]=a[q][k]=s*b+c*d;}
        for(unsigned k=0;k<order;++k){const double b=v[k][p],d=v[k][q];v[k][p]=c*b-s*d;v[k][q]=s*b+c*d;}
    }
    if(!converged)return out;
    std::vector<unsigned> index(order);std::iota(index.begin(),index.end(),0);
    std::sort(index.begin(),index.end(),[&](unsigned i,unsigned j){return a[i][i]<a[j][j];});
    for(unsigned i:index){out.nodes.push_back(a[i][i]);out.weights.push_back(v[0][i]*v[0][i]);}
    out.valid=true;return out;
}
struct LocalGaussianSplit {
    bool valid{};double root_error{},reconstruction_error{},nonlinear_null_error{};
    std::vector<std::vector<double>> nonlinear,affine;
};
inline LocalGaussianSplit splitLocalGaussian(const TrajectorySquare& covariance,const std::vector<size_t>& nonlinear_rows) {
    LocalGaussianSplit out;if(!covariance.n||covariance.n>64)return out;
    std::vector<std::vector<double>> root;
    if(!momentRoot(covariance,root,out.root_error))return out;
    const size_t n=covariance.n,r=root.size();std::vector<std::vector<double>> basis;
    std::vector<bool> seen(n);
    const auto add=[&](std::vector<double> row){
        double original=0;for(double x:row)original+=x*x;if(!original)return false;
        for(unsigned pass=0;pass<2;++pass)for(const auto& b:basis){double dot=0;for(size_t k=0;k<r;++k)dot+=row[k]*b[k];for(size_t k=0;k<r;++k)row[k]-=dot*b[k];}
        double norm=0;for(double x:row)norm+=x*x;
        if(norm<=std::pow(64*r*std::numeric_limits<double>::epsilon(),2)*original)return false;
        for(double& x:row)x/=std::sqrt(norm);
        basis.push_back(std::move(row));return true;
    };
    for(size_t i:nonlinear_rows){if(i>=n||seen[i])return out;seen[i]=true;std::vector<double> row(r);for(size_t k=0;k<r;++k)row[k]=root[k][i];add(std::move(row));}
    const size_t inputs=basis.size();
    for(size_t k=0;k<r;++k){std::vector<double> unit(r);unit[k]=1;add(std::move(unit));}
    if(basis.size()!=r)return out;
    for(size_t k=0;k<r;++k){std::vector<double> direction(n);for(size_t i=0;i<n;++i)for(size_t j=0;j<r;++j)direction[i]+=root[j][i]*basis[k][j];
        (k<inputs?out.nonlinear:out.affine).push_back(std::move(direction));}
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j){double value=0;for(const auto& d:out.nonlinear)value+=d[i]*d[j];for(const auto& d:out.affine)value+=d[i]*d[j];
        out.reconstruction_error=std::max(out.reconstruction_error,std::abs(value-covariance[i][j]));}
    for(size_t i:nonlinear_rows)for(const auto& d:out.affine)out.nonlinear_null_error=std::max(out.nonlinear_null_error,std::abs(d[i]));
    double scale=0;for(size_t i=0;i<n;++i)scale=std::max(scale,std::abs(covariance[i][i]));
    out.valid=out.reconstruction_error<=256*n*std::numeric_limits<double>::epsilon()*scale;
    return out;
}
struct LocalWindowIntegral {
    bool valid{};const char* reason{"not_integrated"};size_t points{},domain_zero_points{},input_rank{},affine_rank{};
    double prior_mass{},domain_zero_prior_mass{},log_evidence{-INFINITY},maximum_affine_probe_error{};
    std::vector<double> mean;TrajectorySquare covariance;
};
template<class Domain,class Predict>LocalWindowIntegral integrateLocalWindow(const std::vector<double>& prior,const LocalGaussianSplit& split,
        Pair observed,const Noise& noise,unsigned order,Domain domain,Predict predict) {
    LocalWindowIntegral out;const size_t n=prior.size(),r=split.nonlinear.size(),m=split.affine.size();
    if(!split.valid||!n||n>64||r>4||!positiveNoise(noise)){out.reason="invalid_local_integral_contract";return out;}
    for(double x:prior)if(!std::isfinite(x)){out.reason="nonfinite_local_prior";return out;}
    for(double x:observed)if(!std::isfinite(x)){out.reason="nonfinite_local_observation";return out;}
    for(const auto& family:{split.nonlinear,split.affine})for(const auto& d:family){
        if(d.size()!=n){out.reason="invalid_local_direction";return out;}
        for(double x:d)if(!std::isfinite(x)){out.reason="nonfinite_local_direction";return out;}
    }
    const auto rule=normalQuadrature(order);if(!rule.valid){out.reason="invalid_normal_rule";return out;}
    size_t count=1;for(size_t k=0;k<r;++k){if(count>10000/order){out.reason="local_point_budget";return out;}count*=order;}
    out.input_rank=r;out.affine_rank=m;out.mean.resize(n);out.covariance=TrajectorySquare(n);
    for(size_t point=0;point<count;++point) {
        ++out.points;size_t index=point;double mass=1;auto mean=prior;
        for(const auto& direction:split.nonlinear){const size_t at=index%order;index/=order;mass*=rule.weights[at];for(size_t i=0;i<n;++i)mean[i]+=direction[i]*rule.nodes[at];}
        out.prior_mass+=mass;
        if(!domain(mean)){++out.domain_zero_points;out.domain_zero_prior_mass+=mass;continue;}
        Pair value{};if(!predict(mean,value)){out.reason="local_prediction_failed";return out;}
        for(double x:value)if(!std::isfinite(x)){out.reason="nonfinite_local_prediction";return out;}
        std::array<std::vector<double>,2> h{std::vector<double>(m),std::vector<double>(m)};
        for(size_t k=0;k<m;++k){auto lo=mean,hi=mean;for(size_t i=0;i<n;++i){lo[i]-=split.affine[k][i];hi[i]+=split.affine[k][i];}
            Pair a{},b{};if(!domain(lo)||!domain(hi)||!predict(lo,a)||!predict(hi,b)){out.reason="invalid_affine_domain_or_probe";return out;}
            for(size_t axis=0;axis<2;++axis){const double error=std::abs(.5*(a[axis]+b[axis])-value[axis]);
                out.maximum_affine_probe_error=std::max(out.maximum_affine_probe_error,error);
                if(!std::isfinite(error)||error>1e-10*(1+std::abs(value[axis]))){out.reason="non_affine_motion_complement";return out;}
                h[axis][k]=.5*(b[axis]-a[axis]);}
        }
        // Axis midpoints alone miss cross terms and odd nonlinearities. These
        // are rejection probes, not a proof: callers still owe an affine model.
        if(m)for(double scale:{1.,.5}) {
            auto probe=mean;Pair expected=value;
            for(size_t k=0;k<m;++k){for(size_t i=0;i<n;++i)probe[i]+=scale*split.affine[k][i];for(size_t a=0;a<2;++a)expected[a]+=scale*h[a][k];}
            Pair actual{};if(!domain(probe)||!predict(probe,actual)){out.reason="invalid_affine_domain_or_probe";return out;}
            for(size_t a=0;a<2;++a){const double error=std::abs(actual[a]-expected[a]);out.maximum_affine_probe_error=std::max(out.maximum_affine_probe_error,error);
                if(!std::isfinite(error)||error>1e-10*(1+std::abs(value[a]))){out.reason="non_affine_motion_complement";return out;}}
        }
        std::vector<double> z(m);TrajectorySquare p(m);for(size_t k=0;k<m;++k)p[k][k]=1;
        const auto update=conditionGaussian(z,p,h,Pair{observed[0]-value[0],observed[1]-value[1]},noise,m);
        if(!update.valid){out.reason="local_affine_conditioning_failed";return out;}
        for(size_t i=0;i<n;++i)for(size_t k=0;k<m;++k)mean[i]+=split.affine[k][i]*z[k];
        std::vector<std::vector<double>> cross(n,std::vector<double>(m));TrajectorySquare covariance(n);
        for(size_t i=0;i<n;++i)for(size_t k=0;k<m;++k)for(size_t j=0;j<m;++j)cross[i][k]+=split.affine[j][i]*p[j][k];
        for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)for(size_t k=0;k<m;++k)covariance[i][j]+=cross[i][k]*split.affine[k][j];
        const double log_weight=std::log(mass)+update.log_likelihood;
        if(!std::isfinite(log_weight)){out.reason="nonfinite_local_weight";return out;}
        if(!std::isfinite(out.log_evidence)){out.mean=std::move(mean);out.covariance=std::move(covariance);out.log_evidence=log_weight;continue;}
        const double maximum=std::max(out.log_evidence,log_weight),sum=maximum+std::log(std::exp(out.log_evidence-maximum)+std::exp(log_weight-maximum));
        const double a=std::exp(out.log_evidence-sum),b=std::exp(log_weight-sum);auto delta=mean;for(size_t i=0;i<n;++i)delta[i]-=out.mean[i];
        for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)out.covariance[i][j]=a*out.covariance[i][j]+b*covariance[i][j]+a*b*delta[i]*delta[j];
        for(size_t i=0;i<n;++i)out.mean[i]+=b*delta[i];
        out.log_evidence=sum;
    }
    if(!std::isfinite(out.log_evidence)){out.reason="all_local_target_zero";return out;}
    out.valid=detail::covariancePsd(out.covariance,n);out.reason=out.valid?"fixed_local_prior_quadrature_not_certified":"invalid_local_integral_covariance";return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood
