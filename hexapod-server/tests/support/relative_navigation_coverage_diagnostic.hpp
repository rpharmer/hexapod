#pragma once
#include "relative_navigation_block_summary.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE numerical diagnostics, not a convergence bound or physical coverage
// certificate. The auxiliary PIT uniform is shared by same-history repeats.
struct BlockCoverageAxis {
    double truth{},lower{},upper{},left{},right{},randomizer{},pit{};
    bool covered{};
    BlockMetric left_metric,right_metric,pit_metric;
    const char* tail_screen{"unavailable"};
};
struct BlockCoverageDiagnostic {
    bool computed{},joint_bonferroni_covered{};
    const char* reason{"posterior_unavailable"};
    std::array<BlockCoverageAxis,15> axes{};
};
inline BlockCoverageDiagnostic blockCoverageDiagnostic(const BlockPosterior& p,const std::array<double,15>& truth,uint64_t seed) {
    BlockCoverageDiagnostic out;if(!p.computed)return out;
    for(double x:truth)if(!std::isfinite(x)){out.reason="nonfinite_truth";return out;}
    BlockCoverageDiagnostic next;shared_coverage::Random random{seed^0x733A02F99C1421ULL};
    next.joint_bonferroni_covered=true;
    for(size_t i=0;i<15;++i) {
        auto& a=next.axes[i];a.truth=truth[i];a.randomizer=random.uniform();
        a.left=p.cdf(i,truth[i],false);a.right=p.cdf(i,truth[i]);
        a.lower=p.quantile(i,.025);a.upper=p.quantile(i,.975);
        if(!std::isfinite(a.left)||!std::isfinite(a.right)||a.left<0||a.right>1||a.right<a.left||
           !std::isfinite(a.lower)||!std::isfinite(a.upper)||a.upper<a.lower){out.reason="invalid_coverage_distribution";return out;}
        a.covered=truth[i]>=a.lower&&truth[i]<=a.upper;a.pit=a.left+a.randomizer*(a.right-a.left);
        a.left_metric=p.cdfDiagnostic(i,truth[i],false);a.right_metric=p.cdfDiagnostic(i,truth[i]);
        std::vector<std::vector<double>> pit(p.chains.size());
        for(size_t c=0;c<p.chains.size();++c)for(const auto& r:p.chains[c]) {
            const double left=BlockPosterior::recordCdf(r,i,truth[i],false),right=BlockPosterior::recordCdf(r,i,truth[i]);
            pit[c].push_back(left+a.randomizer*(right-left));
        }
        // Compute the shared-randomizer functional per record; summing left/
        // right MC errors would omit their correlation (especially at atoms).
        a.pit_metric=blockMetric(pit);
        const double ls=a.left_metric.batch_mc_se,rs=a.right_metric.batch_mc_se;
        if(!std::isfinite(ls)||!std::isfinite(rs))a.tail_screen="mc_error_unavailable";
        else if(a.left_metric.constant||a.right_metric.constant)a.tail_screen="constant_cdf_unassessed";
        else if(a.right+3*rs<.025||a.left-3*ls>.975)a.tail_screen="outside_3_batch_SE";
        else if(a.right-3*rs>.025&&a.left+3*ls<.975)a.tail_screen="inside_3_batch_SE";
        else a.tail_screen="boundary_within_3_batch_SE";
        if(i<4||i==6) {
            const double lo=p.quantile(i,.005),hi=p.quantile(i,.995);
            if(!std::isfinite(lo)||!std::isfinite(hi)||hi<lo){out.reason="invalid_joint_interval";return out;}
            next.joint_bonferroni_covered=next.joint_bonferroni_covered&&truth[i]>=lo&&truth[i]<=hi;
        }
    }
    next.computed=true;next.reason="point_estimate_and_MC_diagnostics_not_qualified";return next;
}
} // namespace test_local::relative_navigation::conditional_likelihood
