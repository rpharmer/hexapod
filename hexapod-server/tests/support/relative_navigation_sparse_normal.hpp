#pragma once
#include "relative_navigation_local_window_oracle.hpp"
#include <functional>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE integration only. Smolyak combination of normalized Gaussian rules
// Q_i with 2*i+1 points. ALL d original coordinates remain. Signed weights are
// not mixture probabilities and must never be fed to a Gaussian-sum filter.
struct SparseNormalAudit {
    bool valid{};const char* reason{"not_integrated"};size_t points{},planned_points{};
    long double mass{},absolute_mass{};
};
inline long double sparseChoose(unsigned n,unsigned k) {
    if(k>n)return 0;
    long double value=1;for(unsigned j=1;j<=k;++j)value=value*(n+1-j)/j;return value;
}
template<class Visitor>SparseNormalAudit sparseNormal(unsigned dimension,unsigned level,Visitor visitor) {
    SparseNormalAudit out;
    if(!dimension||dimension>14||level>5){out.reason="sparse_rule_contract";return out;}
    constexpr size_t budget=300000;
    std::vector<unsigned> indices(dimension);std::vector<double> point(dimension);
    const auto compositions=[&](auto&& self,unsigned at,unsigned left,auto& visit)->void {
        if(at+1==dimension){indices[at]=left;visit();return;}
        for(unsigned i=0;i<=left;++i){indices[at]=i;self(self,at+1,left-i,visit);}
    };
    const unsigned lower=level>=dimension?level-dimension+1:0;
    auto count=[&](){size_t n=1;for(unsigned i:indices)n*=2*i+1;out.planned_points+=n;};
    for(unsigned sum=lower;sum<=level;++sum)compositions(compositions,0,sum,count);
    if(out.planned_points>budget){out.reason="sparse_point_budget";return out;}
    std::vector<NormalQuadrature> rules;
    for(unsigned i=0;i<=level;++i){rules.push_back(normalQuadrature(2*i+1));if(!rules.back().valid){out.reason="invalid_sparse_normal_rule";return out;}}
    bool ok=true;
    const auto tensor=[&](auto&& self,unsigned at,long double weight)->void {
        if(!ok)return;
        if(at==dimension){++out.points;out.mass+=weight;out.absolute_mass+=std::abs(weight);ok=visitor(point,weight);return;}
        const auto& rule=rules[indices[at]];
        for(size_t i=0;i<rule.nodes.size();++i){point[at]=rule.nodes[i];self(self,at+1,weight*rule.weights[i]);if(!ok)return;}
    };
    for(unsigned sum=lower;sum<=level&&ok;++sum) {
        const unsigned gap=level-sum;const long double coefficient=(gap%2?-1:1)*sparseChoose(dimension-1,gap);
        auto integrate=[&](){tensor(tensor,0,coefficient);};compositions(compositions,0,sum,integrate);
    }
    out.valid=ok&&out.points==out.planned_points&&std::abs(out.mass-1)<1e-11L;
    out.reason=out.valid?"signed_sparse_quadrature_not_certified":ok?"invalid_sparse_prior_mass":"sparse_integrand_failed";return out;
}
struct SignedMomentResult {
    bool valid{};double log_evidence{},cancellation_ratio{};
    std::array<double,15> mean{};std::array<std::array<double,15>,15> covariance{};
};
class SignedMoments {
    std::array<double,15> anchor_{};long double scale_{-INFINITY},mass_{},absolute_mass_{};
    std::array<long double,15> first_{};std::array<std::array<long double,15>,15> second_{};
public:
    explicit SignedMoments(std::array<double,15> anchor={}):anchor_(anchor){}
    template<size_t N>bool add(long double weight,double log_likelihood,const std::array<double,15>& mean,
             const std::array<std::array<double,N>,N>& covariance) {
        static_assert(N==6||N==15);
        if(!std::isfinite(weight)||!std::isfinite(log_likelihood))return false;
        if(!weight)return true;
        for(double x:mean)if(!std::isfinite(x))return false;
        for(const auto& row:covariance)for(double x:row)if(!std::isfinite(x))return false;
        const long double log=std::log(std::abs(weight))+log_likelihood;
        if(log>scale_){const long double factor=std::isfinite(scale_)?std::exp(scale_-log):0;
            mass_*=factor;absolute_mass_*=factor;
            for(size_t i=0;i<15;++i){first_[i]*=factor;for(size_t j=0;j<15;++j)second_[i][j]*=factor;}scale_=log;}
        const long double w=(weight<0?-1:1)*std::exp(log-scale_);mass_+=w;absolute_mass_+=std::abs(w);
        for(size_t i=0;i<15;++i){const long double a=static_cast<long double>(mean[i])-anchor_[i];first_[i]+=w*a;
            for(size_t j=0;j<15;++j){const long double b=static_cast<long double>(mean[j])-anchor_[j];second_[i][j]+=w*(a*b+(i<N&&j<N?covariance[i][j]:0));}}
        return true;
    }
    SignedMomentResult finish()const {
        SignedMomentResult out;if(!(mass_>0)||!std::isfinite(mass_)||!std::isfinite(scale_))return out;
        out.log_evidence=double(scale_+std::log(mass_));out.cancellation_ratio=double(absolute_mass_/mass_);
        for(size_t i=0;i<15;++i){out.mean[i]=double(anchor_[i]+first_[i]/mass_);
            for(size_t j=0;j<15;++j)out.covariance[i][j]=double(second_[i][j]/mass_-(first_[i]/mass_)*(first_[j]/mass_));}
        out.valid=std::isfinite(out.log_evidence)&&std::isfinite(out.cancellation_ratio)&&detail::covariancePsd(out.covariance,15);
        for(double x:out.mean)out.valid=out.valid&&std::isfinite(x);
        return out;
    }
};
} // namespace test_local::relative_navigation::conditional_likelihood
