#pragma once
#include "practical_joint_geometry.hpp"
#include <bit>
#include <limits>
#include <optional>
#include <vector>

// Offline, bounded, single-exposure reference only. This is NOT a replacement
// for the frozen Gaussian region or a production uncertainty certificate.
namespace practical_local::tail {
using Vector=joint::Vector;
using Matrix=joint::Covariance;
inline constexpr size_t kMaxFactors=15,kMaxCalibration=2048;
struct AffineLaw {
    std::array<Vector,kMaxFactors> columns{};
    size_t count{};
    double small_variance{.25},large_variance{15.25},large_probability{.05};
};
class Density {
    struct Component {std::array<double,6> whitening{};double log_coefficient{};};
public:
    explicit Density(const AffineLaw& law):law_(law){build();}
    bool valid()const{return valid_;}
    const char* reason()const{return reason_;}
    uint64_t signature()const{return signature_;}
    size_t logicalBranches()const{return logical_;}
    size_t storedComponents()const{return components_.size();}
    size_t storageBytes()const{return sizeof(*this)+components_.capacity()*sizeof(Component);}
    double weightSum()const{return weight_sum_;}
    const Matrix& covariance()const{return covariance_;}
    const AffineLaw& law()const{return law_;}
    // Conditional covariance is exposed for independent algebra audits, not a
    // component selection/pruning API. Every positive-weight mask participates.
    std::optional<Matrix> conditionalCovariance(size_t mask)const{
        if(!valid_||mask>=logical_)return std::nullopt;return conditional(mask);
    }
    std::optional<double> logDensity(const Vector& error)const{
        if(!valid_)return std::nullopt;
        for(double x:error)if(!std::isfinite(x))return std::nullopt;
        double maximum=-std::numeric_limits<double>::infinity();
        for(const auto& c:components_){const double q=quadratic(c,error);if(!std::isfinite(q))return std::nullopt;maximum=std::max(maximum,c.log_coefficient-.5*q);}
        if(!std::isfinite(maximum))return std::nullopt;
        double sum=0;
        for(const auto& c:components_)sum+=std::exp(c.log_coefficient-.5*quadratic(c,error)-maximum);
        const double result=maximum+std::log(sum);return std::isfinite(result)?std::optional<double>(result):std::nullopt;
    }
private:
    static double quadratic(const Component& c,const Vector& x){
        // ||L^-1 x||^2 cannot become negative through cancellation of large
        // off-diagonal precision terms. No clipping or covariance ridge.
        const auto& w=c.whitening;
        const double a=w[0]*x[0],b=w[1]*x[0]+w[2]*x[1],d=w[3]*x[0]+w[4]*x[1]+w[5]*x[2];
        return a*a+b*b+d*d;
    }
    Matrix conditional(size_t mask)const{
        Matrix c{};
        for(size_t k=0;k<law_.count;++k){const double variance=(mask&(size_t(1)<<k))?law_.large_variance:law_.small_variance;
            for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)c[i][j]+=variance*law_.columns[k][i]*law_.columns[k][j];}
        return c;
    }
    static std::optional<Component> component(const Matrix& c,double log_weight){
        Matrix l{},w{};
        double log_det=0;
        for(size_t i=0;i<3;++i)for(size_t j=0;j<=i;++j){double x=c[i][j];for(size_t k=0;k<j;++k)x-=l[i][k]*l[j][k];
            if(i==j){if(!(x>0)||!std::isfinite(x))return std::nullopt;l[i][j]=std::sqrt(x);log_det+=std::log(x);}else l[i][j]=x/l[j][j];}
        for(size_t column=0;column<3;++column)for(size_t i=column;i<3;++i){
            double value=i==column?1:0;
            for(size_t k=column;k<i;++k)value-=l[i][k]*w[k][column];
            w[i][column]=value/l[i][i];if(!std::isfinite(w[i][column]))return std::nullopt;
        }
        Component out;out.whitening={w[0][0],w[1][0],w[1][1],w[2][0],w[2][1],w[2][2]};
        out.log_coefficient=log_weight-1.5*std::log(2*3.14159265358979323846)-.5*log_det;
        if(!std::isfinite(out.log_coefficient))return std::nullopt;return out;
    }
    void build(){
        if(!law_.count||law_.count>kMaxFactors){reason_="factor_budget_or_empty";return;}
        if(!std::isfinite(law_.small_variance)||!std::isfinite(law_.large_variance)||!std::isfinite(law_.large_probability)||
           !(law_.small_variance>0)||law_.large_variance<law_.small_variance||!(law_.large_probability>0&&law_.large_probability<1)){
            reason_="invalid_scale_mixture_law";return;}
        signature_=14695981039346656037ULL;
        const auto hash=[&](uint64_t value){for(size_t k=0;k<8;++k){signature_^=(value>>(8*k))&255;signature_*=1099511628211ULL;}};
        hash(law_.count);hash(std::bit_cast<uint64_t>(law_.small_variance));hash(std::bit_cast<uint64_t>(law_.large_variance));hash(std::bit_cast<uint64_t>(law_.large_probability));
        for(size_t k=0;k<law_.count;++k)for(double x:law_.columns[k]){if(!std::isfinite(x)){reason_="nonfinite_factor";return;}hash(std::bit_cast<uint64_t>(x));}
        const double variance=(1-law_.large_probability)*law_.small_variance+law_.large_probability*law_.large_variance;
        for(size_t k=0;k<law_.count;++k)for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)covariance_[i][j]+=variance*law_.columns[k][i]*law_.columns[k][j];
        Matrix unused{};if(!joint::inverse(covariance_,unused)){reason_="singular_output";return;}
        logical_=size_t(1)<<law_.count;
        // Equal variances give identical conditional Gaussians. Their weights
        // sum analytically to one; this is exact marginalisation, not pruning.
        const bool identical=law_.small_variance==law_.large_variance;
        components_.reserve(identical?1:logical_);
        Matrix weighted{};double correction=0;
        for(size_t mask=0;mask<(identical?1:logical_);++mask){
            const unsigned large=std::popcount(mask);
            const double log_weight=identical?0:double(large)*std::log(law_.large_probability)+double(law_.count-large)*std::log1p(-law_.large_probability);
            const double weight=std::exp(log_weight);const auto c=conditional(mask);const auto term=component(c,log_weight);
            if(!term||!(weight>0)){reason_="conditional_component_invalid";components_.clear();return;}
            components_.push_back(*term);
            const double adjusted=weight-correction,updated=weight_sum_+adjusted;correction=(updated-weight_sum_)-adjusted;weight_sum_=updated;
            for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)weighted[i][j]+=weight*c[i][j];
        }
        if(std::abs(weight_sum_-1)>2e-12){reason_="mixture_mass_invalid";return;}
        for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j){const double scale=std::sqrt(covariance_[i][i]*covariance_[j][j]);
            if(!std::isfinite(weighted[i][j])||std::abs(weighted[i][j]-covariance_[i][j])>1e-10*scale){reason_="mixture_moment_invalid";return;}}
        valid_=true;reason_="offline_complete_scale_mixture";
    }
    AffineLaw law_;std::vector<Component> components_;Matrix covariance_{};
    uint64_t signature_{};size_t logical_{};double weight_sum_{};bool valid_{};const char* reason_{"uninitialized"};
};

struct CalibrationContext {
    uint64_t geometry{},noise_law{},source_epoch{};
    bool synthetic_exchangeable{};
    bool operator==(const CalibrationContext&)const=default;
};
struct LevelSet {
    double score_threshold{};size_t samples{},rank{};uint64_t density_signature{};
    CalibrationContext context{};
    bool available{},control_authority{false},uncertainty_qualified{false};
    const char* reason{"uninitialized"};
    std::optional<bool> contains(const Density& density,const Vector& error,const CalibrationContext& current)const{
        if(!available||!density.valid()||density.signature()!=density_signature||!(current==context))return std::nullopt;
        const auto log_density=density.logDensity(error);if(!log_density)return std::nullopt;return -*log_density<=score_threshold;
    }
};
// Fixed alpha=0.05 finite-sample rank. Insufficient calibration cannot silently
// request an infinite/all-space set. Scope is exchangeable synthetic splits,
// not arbitrary temporal sensor histories or conditional/native coverage.
inline LevelSet calibrate(const Density& density,const std::vector<double>& scores,CalibrationContext context){
    LevelSet out;out.context=context;
    if(!density.valid()||!context.geometry||!context.noise_law||!context.source_epoch||!context.synthetic_exchangeable||
       scores.empty()||scores.size()>kMaxCalibration){out.reason="calibration_contract_invalid";return out;}
    out.samples=scores.size();out.rank=(95*(scores.size()+1)+99)/100;
    if(out.rank>scores.size()){out.reason="finite_95_percent_rank_unavailable";return out;}
    for(double x:scores)if(!std::isfinite(x)){out.reason="nonfinite_calibration_score";return out;}
    auto sorted=scores;std::sort(sorted.begin(),sorted.end());out.score_threshold=sorted[out.rank-1];
    out.density_signature=density.signature();out.available=true;out.reason="offline_split_density_level_set";return out;
}
} // namespace practical_local::tail
