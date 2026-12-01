#pragma once
#include "relative_navigation_fixed_node_history_pg.hpp"
#include "relative_navigation_conditional_reference.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// Test-only functional map. Include all 120 upper-triangle second moments,
// all 15 means, both limits of all 15 CDFs, and all six model indicators.
// Gaussian uncertainty belongs to the OWN model's six-motion separator.
inline constexpr size_t conditional_reference_second_begin=15;
inline constexpr size_t conditional_reference_left_begin=135;
inline constexpr size_t conditional_reference_right_begin=150;
inline constexpr size_t conditional_reference_model_begin=165;
inline constexpr size_t conditional_reference_functions=171;
inline bool fixedNodeReferenceRow(const FixedNodeHistoryPgAudit& audit,size_t chain,size_t sequence,
        const std::array<double,15>& probe,ConditionalReferenceRow& result){
    if(audit.conditioned_model>=6)return false;
    for(double x:probe)if(!std::isfinite(x))return false;
    ConditionalReferenceRow next;next.chain=chain;next.sequence=sequence;next.density.origin=audit.conditioned_model;
    for(size_t n=0;n<6;++n){const auto& point=audit.density[n];
        if(point.status==FixedNodeDensityStatus::PriorZero||point.status==FixedNodeDensityStatus::OutsideDomain){next.density.log_kernel[n]=-INFINITY;continue;}
        if(point.status!=FixedNodeDensityStatus::Valid||!std::isfinite(point.log_kernel)||!std::isfinite(point.log_label_prior)||
            !std::isfinite(point.log_likelihood)||point.log_kernel!=point.log_label_prior+point.log_likelihood||point.conditional.node!=n)return false;
        const auto& mean=point.conditional.mean;const auto& covariance=point.conditional.covariance;
        for(double x:mean)if(!std::isfinite(x))return false;
        // Positive-semidefinite Cholesky, allowing exact deterministic axes.
        // Do not hide a negative variance or wrong model covariance by a clamp.
        std::array<std::array<double,6>,6> lower{};
        for(size_t i=0;i<6;++i)for(size_t j=0;j<=i;++j){if(!std::isfinite(covariance[i][j])||!std::isfinite(covariance[j][i])||
                std::abs(covariance[i][j]-covariance[j][i])>1e-12)return false;
            double value=covariance[i][j];for(size_t k=0;k<j;++k)value-=lower[i][k]*lower[j][k];
            if(i==j){if(value<0)return false;lower[i][j]=std::sqrt(value);}
            else if(lower[j][j]>0)lower[i][j]=value/lower[j][j];else if(value!=0)return false;
        }
        next.density.log_kernel[n]=point.log_kernel;auto& f=next.value[n];f.resize(conditional_reference_functions);
        std::copy(mean.begin(),mean.end(),f.begin());size_t at=conditional_reference_second_begin;
        for(size_t i=0;i<15;++i)for(size_t j=i;j<15;++j)f[at++]=mean[i]*mean[j]+(i<6&&j<6?covariance[i][j]:0.);
        for(size_t i=0;i<15;++i){const double variance=i<6?covariance[i][i]:0.;double left=0,right=0;
            if(variance>0)left=right=.5*std::erfc((mean[i]-probe[i])/std::sqrt(2*variance));
            else {left=double(mean[i]<probe[i]);right=double(mean[i]<=probe[i]);}
            f[conditional_reference_left_begin+i]=left;f[conditional_reference_right_begin+i]=right;
        }
        for(size_t k=0;k<6;++k)f[conditional_reference_model_begin+k]=double(k==n);
        for(double x:f)if(!std::isfinite(x))return false;
    }
    if(audit.density[audit.conditioned_model].status!=FixedNodeDensityStatus::Valid)return false;
    result=std::move(next);return true;
}
} // namespace test_local::relative_navigation::conditional_likelihood
