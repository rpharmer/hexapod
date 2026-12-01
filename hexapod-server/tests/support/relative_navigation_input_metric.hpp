#pragma once
#include "relative_navigation_retrospective_faults.hpp"
#include <bit>
#include <limits>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE proposal geometry only. Neither the pilot moments nor K below are
// a replacement prior or an exported physical/posterior covariance.
inline bool inputMetricPriorAudit(const TrajectorySquare& a,const TrajectorySquare& b,double& symmetry,double& stationary) {
    const size_t n=a.n;if(!n||n>256||b.n!=n||a.values.size()!=n*n||b.values.size()!=n*n)return false;
    for(double x:a.values)if(!std::isfinite(x))return false;
    for(double x:b.values)if(!std::isfinite(x))return false;
    symmetry=stationary=0;TrajectorySquare noise(n);
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j) {
        symmetry=std::max(symmetry,std::abs(a[i][j]-a[j][i]));double value=0;
        for(size_t k=0;k<n;++k){value+=a[i][k]*a[j][k]+b[i][k]*b[j][k];noise[i][j]+=b[i][k]*b[j][k];}
        stationary=std::max(stationary,std::abs(value-double(i==j)));
    }
    const double roundoff=512*n*std::numeric_limits<double>::epsilon();
    return symmetry<=roundoff&&stationary<=roundoff&&FaultBlockFactor(noise).valid;
}
class FrozenInputMetric {
    bool valid_{};double step_{NAN},delta_{NAN},symmetry_{NAN},stationary_{NAN};
    TrajectorySquare metric_{0},a_{0},b_{0};
public:
    FrozenInputMetric(const TrajectorySquare& metric,double step):step_(step),metric_(metric),a_(metric.n),b_(metric.n) {
        const size_t n=metric.n;if(!n||n>256||!std::isfinite(step)||step<=0||step>1)return;
        const FaultBlockFactor k(metric);if(!k.valid)return;
        const double rho=std::sqrt(1-step*step);delta_=step*step/((1+rho)*(1+rho));
        if(!std::isfinite(delta_)||delta_<=0)return;
        TrajectorySquare system(n);for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)system[i][j]=double(i==j)+delta_*metric[i][j];
        const FaultBlockFactor factor(system);if(!factor.valid)return;
        // CN for du=-K u dt+sqrt(2K)dW, ALWAYS centred on original prior zero:
        // A=(I+dK)^-1(I-dK), B=2sqrt(d)(I+dK)^-1 chol(K).
        // A=A', AA'+BB'=I. Thus q is reversible for ORIGINAL N(0,I).
        for(size_t j=0;j<n;++j) {
            std::vector<double> left(n),right(n);
            for(size_t i=0;i<n;++i){left[i]=double(i==j)-delta_*metric[i][j];right[i]=2*std::sqrt(delta_)*k.lower[i][j];}
            left=factor.solve(left);right=factor.solve(right);if(left.size()!=n||right.size()!=n)return;
            for(size_t i=0;i<n;++i){a_[i][j]=left[i];b_[i][j]=right[i];}
        }
        valid_=inputMetricPriorAudit(a_,b_,symmetry_,stationary_);
    }
    bool valid()const{return valid_;}double step()const{return step_;}double delta()const{return delta_;}
    double symmetryError()const{return symmetry_;}double stationaryError()const{return stationary_;}
    const auto& metric()const{return metric_;}const auto& a()const{return a_;}const auto& b()const{return b_;}
    bool propose(const std::vector<double>& old,shared_coverage::Random& random,std::vector<double>& result)const {
        if(!valid_||old.size()!=a_.n)return false;
        for(double x:old)if(!std::isfinite(x))return false;
        std::vector<double> z(old.size()),next(old.size());for(double& x:z)x=random.normal();
        for(size_t i=0;i<old.size();++i){for(size_t j=0;j<old.size();++j)next[i]+=a_[i][j]*old[j]+b_[i][j]*z[j];if(!std::isfinite(next[i]))return false;}
        result=std::move(next);return true;
    }
};
class InputPilotMoments {
    uint64_t count_{},fingerprint_{14695981039346656037ULL};std::vector<double> mean_;TrajectorySquare m2_{0};
public:
    uint64_t count()const{return count_;}uint64_t fingerprint()const{return fingerprint_;}const auto& mean()const{return mean_;}
    bool add(const std::vector<double>& x) {
        if(x.empty()||x.size()>256||(count_&&x.size()!=mean_.size())||count_==UINT64_MAX)return false;
        for(double v:x)if(!std::isfinite(v))return false;
        auto mean=count_?mean_:std::vector<double>(x.size());auto m2=count_?m2_:TrajectorySquare(x.size());std::vector<double> delta(x.size());
        for(size_t i=0;i<x.size();++i){delta[i]=x[i]-mean[i];mean[i]+=delta[i]/double(count_+1);if(!std::isfinite(mean[i]))return false;}
        const double weight=double(count_)/double(count_+1);
        for(size_t i=0;i<x.size();++i)for(size_t j=0;j<=i;++j){m2[i][j]=m2[j][i]=m2[i][j]+weight*delta[i]*delta[j];if(!std::isfinite(m2[i][j]))return false;}
        uint64_t hash=fingerprint_;for(double v:x){const uint64_t bits=std::bit_cast<uint64_t>(v);for(unsigned byte=0;byte<8;++byte){hash^=(bits>>(8*byte))&255;hash*=1099511628211ULL;}}
        mean_=std::move(mean);m2_=std::move(m2);fingerprint_=hash;++count_;return true;
    }
    TrajectorySquare metric(double prior_weight=.05)const {
        if(count_<2||!std::isfinite(prior_weight)||prior_weight<=0||prior_weight>1)return TrajectorySquare(0);
        TrajectorySquare k(mean_.size());
        for(size_t i=0;i<k.n;++i)for(size_t j=0;j<k.n;++j)k[i][j]=(1-prior_weight)*m2_[i][j]/double(count_-1)+prior_weight*double(i==j);
        return k;
    }
};
} // namespace test_local::relative_navigation::conditional_likelihood
