#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace test_local::relative_navigation {
// TEST ONLY. Six separately sampled original conditional targets. These are
// log kernels with a COMMON base measure; root priors do not belong here.
struct ConditionalNormalizerRow {
    size_t origin{};
    std::array<double,6> log_kernel{};
};
struct ConditionalNormalizerSettings {
    size_t maximum_iterations{100},maximum_backtracks{32};
    double score_tolerance{1e-11},log_ratio_step_tolerance{1e-9},minimum_relative_pivot{1e-14},minimum_information_pivot{1e-12};
};
enum class ConditionalNormalizerStatus {Valid,Invalid,Unresolved};
struct ConditionalNormalizerResult {
    std::array<double,6> log_ratios{};
    std::array<size_t,6> counts{};
    size_t iterations{};
    double score_residual{},newton_step_residual{},cholesky_pivot_ratio{};
};
namespace conditional_normalizer_detail {
using Vector=std::array<double,6>;
using Matrix=std::array<Vector,6>;
struct Evaluation {double loss{};Vector gradient{};Matrix hessian{};};
inline bool evaluate(const std::vector<ConditionalNormalizerRow>& rows,const Vector& log_counts,
        const Vector& eta,Evaluation& result){
    Evaluation next;
    for(const auto& row:rows){Vector logits{},mass{};double peak=-INFINITY;
        for(size_t i=0;i<6;++i){logits[i]=log_counts[i]+row.log_kernel[i]-eta[i];peak=std::max(peak,logits[i]);}
        if(!std::isfinite(peak))return false;
        double total=0;for(size_t i=0;i<6;++i){mass[i]=std::exp(logits[i]-peak);total+=mass[i];}
        const double log_total=peak+std::log(total);
        next.loss+=log_total-logits[row.origin];
        for(double& x:mass)x/=total;
        for(size_t i=0;i<6;++i){double complement=0;for(size_t j=0;j<6;++j)if(i!=j)complement+=mass[j];
            next.gradient[i]+=i==row.origin?complement:-mass[i];
            for(size_t j=0;j<6;++j)next.hessian[i][j]+=i==j?mass[i]*complement:-mass[i]*mass[j];
        }
    }
    const double scale=1./double(rows.size());next.loss*=scale;
    for(size_t i=0;i<6;++i){next.gradient[i]*=scale;for(double& x:next.hessian[i])x*=scale;}
    if(!std::isfinite(next.loss))return false;
    for(size_t i=0;i<6;++i){if(!std::isfinite(next.gradient[i]))return false;for(double x:next.hessian[i])if(!std::isfinite(x))return false;}
    result=next;return true;
}
// Gauge eta[0]=0. The 5x5 Hessian must resolve ALL remaining models; a
// disconnected or numerically singular target cannot be repaired by pruning.
inline bool direction(const Evaluation& value,double relative_pivot,double information_pivot,Vector& step,double& ratio){
    Matrix lower{};double scale=0,small=INFINITY,large=0;
    for(size_t i=1;i<6;++i)scale=std::max(scale,value.hessian[i][i]);
    if(!(scale>0))return false;
    for(size_t i=1;i<6;++i)for(size_t j=1;j<=i;++j){double sum=value.hessian[i][j];
        for(size_t k=1;k<j;++k)sum-=lower[i][k]*lower[j][k];
        if(i==j){if(!std::isfinite(sum)||sum<=std::max(relative_pivot*scale,information_pivot))return false;
            small=std::min(small,sum);large=std::max(large,sum);lower[i][j]=std::sqrt(sum);}
        else lower[i][j]=sum/lower[j][j];
    }
    Vector temporary{};step={};
    for(size_t i=1;i<6;++i){double sum=-value.gradient[i];for(size_t j=1;j<i;++j)sum-=lower[i][j]*temporary[j];temporary[i]=sum/lower[i][i];}
    for(size_t i=6;i-->1;){double sum=temporary[i];for(size_t j=i+1;j<6;++j)sum-=lower[j][i]*step[j];step[i]=sum/lower[i][i];}
    for(double x:step)if(!std::isfinite(x))return false;
    ratio=large/small;return std::isfinite(ratio);
}
} // namespace conditional_normalizer_detail

inline ConditionalNormalizerStatus solveConditionalNormalizers(const std::vector<ConditionalNormalizerRow>& input,
        const ConditionalNormalizerSettings& settings,ConditionalNormalizerResult& result){
    using namespace conditional_normalizer_detail;
    if(input.empty()||!settings.maximum_iterations||settings.maximum_iterations>10000||!settings.maximum_backtracks||settings.maximum_backtracks>64||
       !std::isfinite(settings.score_tolerance)||settings.score_tolerance<=0||!std::isfinite(settings.minimum_relative_pivot)||
       !std::isfinite(settings.log_ratio_step_tolerance)||settings.log_ratio_step_tolerance<=0||
       settings.minimum_relative_pivot<=0||settings.minimum_relative_pivot>=1||!std::isfinite(settings.minimum_information_pivot)||
       settings.minimum_information_pivot<=0||settings.minimum_information_pivot>=1)return ConditionalNormalizerStatus::Invalid;
    std::array<size_t,6> counts{};Matrix connected{};auto rows=input;Vector column_peak;column_peak.fill(-INFINITY);
    for(auto& row:rows){
        if(row.origin>=6||!std::isfinite(row.log_kernel[row.origin]))return ConditionalNormalizerStatus::Invalid;
        double peak=-INFINITY;
        for(double x:row.log_kernel){if(!std::isfinite(x)&&x!=-INFINITY)return ConditionalNormalizerStatus::Invalid;peak=std::max(peak,x);}
        ++counts[row.origin];
        // Row-common constants cancel in classification; column constants
        // precondition the solve and MUST be restored in the returned ratios.
        for(size_t i=0;i<6;++i)if(std::isfinite(row.log_kernel[i])){
            row.log_kernel[i]-=peak;if(!std::isfinite(row.log_kernel[i]))return ConditionalNormalizerStatus::Invalid;
            column_peak[i]=std::max(column_peak[i],row.log_kernel[i]);
            for(size_t j=0;j<6;++j)if(std::isfinite(row.log_kernel[j]))connected[i][j]=1;
        }
    }
    for(size_t n:counts)if(!n)return ConditionalNormalizerStatus::Unresolved;
    std::array<bool,6> seen{};seen[0]=true;
    for(size_t pass=0;pass<6;++pass)for(size_t i=0;i<6;++i)if(seen[i])for(size_t j=0;j<6;++j)if(connected[i][j])seen[j]=true;
    if(!std::all_of(seen.begin(),seen.end(),[](bool x){return x;}))return ConditionalNormalizerStatus::Unresolved;
    Vector log_counts{},eta{};
    for(size_t i=0;i<6;++i){if(!std::isfinite(column_peak[i]))return ConditionalNormalizerStatus::Unresolved;log_counts[i]=std::log(double(counts[i]));}
    for(auto& row:rows)for(size_t i=0;i<6;++i)if(std::isfinite(row.log_kernel[i])){
        row.log_kernel[i]-=column_peak[i];if(!std::isfinite(row.log_kernel[i]))return ConditionalNormalizerStatus::Invalid;
    }
    // A finite shared-support row supplies a NUMERICAL initial scale, not an
    // estimated normalizer or selected contact/model basis. This avoids a
    // falsely singular starting Hessian after huge column rescalings when
    // support overlaps through a chain rather than one common point. Every
    // row and all six targets remain in every subsequent score/Hessian.
    seen={};seen[0]=true;
    for(size_t pass=0;pass<6;++pass)for(const auto& row:rows)for(size_t i=0;i<6;++i)if(seen[i]&&std::isfinite(row.log_kernel[i]))
        for(size_t j=0;j<6;++j)if(!seen[j]&&std::isfinite(row.log_kernel[j])){
            eta[j]=eta[i]+row.log_kernel[j]-row.log_kernel[i];
            if(!std::isfinite(eta[j]))return ConditionalNormalizerStatus::Invalid;
            seen[j]=true;
        }
    for(size_t iteration=0;iteration<settings.maximum_iterations;++iteration){
        Evaluation value;if(!evaluate(rows,log_counts,eta,value))return ConditionalNormalizerStatus::Invalid;
        Vector step{};double pivots=0;if(!direction(value,settings.minimum_relative_pivot,settings.minimum_information_pivot,step,pivots))return ConditionalNormalizerStatus::Unresolved;
        double residual=0;for(double x:value.gradient)residual=std::max(residual,std::abs(x));
        double step_residual=0;for(double x:step)step_residual=std::max(step_residual,std::abs(x));
        // A tiny score on a flat/disconnected likelihood is not convergence:
        // its inferred log-normalizers can still move by O(1) per Newton step.
        if(residual<=settings.score_tolerance&&step_residual<=settings.log_ratio_step_tolerance){
            ConditionalNormalizerResult next;next.counts=counts;next.iterations=iteration;next.score_residual=residual;next.newton_step_residual=step_residual;next.cholesky_pivot_ratio=pivots;
            for(size_t i=0;i<6;++i){next.log_ratios[i]=eta[i]+column_peak[i]-column_peak[0];if(!std::isfinite(next.log_ratios[i]))return ConditionalNormalizerStatus::Invalid;}
            result=next;return ConditionalNormalizerStatus::Valid;
        }
        double slope=0;for(size_t i=1;i<6;++i)slope+=value.gradient[i]*step[i];
        if(!std::isfinite(slope)||slope>=0)return ConditionalNormalizerStatus::Unresolved;
        bool accepted=false;double scale=1;
        for(size_t backtrack=0;backtrack<settings.maximum_backtracks;++backtrack){Vector trial=eta;
            for(size_t i=1;i<6;++i)trial[i]+=scale*step[i];
            Evaluation candidate;
            if(evaluate(rows,log_counts,trial,candidate)){
                double next_residual=0;for(double x:candidate.gradient)next_residual=std::max(next_residual,std::abs(x));
                // Near a root, the quadratic loss reduction can be below
                // floating-point resolution although the score improves.
                // The final score tolerance stays unchanged; never call a
                // stalled/rounded objective value itself a converged solve.
                const double roundoff=16*std::numeric_limits<double>::epsilon()*(1+std::abs(value.loss));
                if(candidate.loss<=value.loss+1e-4*scale*slope||
                   (candidate.loss<=value.loss+roundoff&&next_residual<residual)){
                    eta=trial;accepted=true;break;
                }
            }
            scale*=.5;
        }
        if(!accepted)return ConditionalNormalizerStatus::Unresolved;
    }
    return ConditionalNormalizerStatus::Unresolved;
}
// Priors enter ONCE, after normalization. This is not equal model averaging.
inline bool conditionalNormalizerModelMass(const ConditionalNormalizerResult& normalized,
        const std::array<double,6>& prior,std::array<double,6>& result){
    double total_prior=0,peak=-INFINITY;std::array<double,6> log{};
    for(size_t i=0;i<6;++i){if(!normalized.counts[i]||!std::isfinite(prior[i])||prior[i]<=0||!std::isfinite(normalized.log_ratios[i]))return false;
        total_prior+=prior[i];log[i]=std::log(prior[i])+normalized.log_ratios[i];peak=std::max(peak,log[i]);}
    if(std::abs(total_prior-1)>1e-12||!std::isfinite(peak))return false;
    std::array<double,6> next{};double total=0;for(size_t i=0;i<6;++i){next[i]=std::exp(log[i]-peak);total+=next[i];}
    for(double& x:next)x/=total;
    result=next;return true;
}
} // namespace test_local::relative_navigation
