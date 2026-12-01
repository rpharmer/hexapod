#pragma once
#include "relative_navigation_bounded_nonlinear_rbpf.hpp"
namespace test_local::relative_navigation::conditional_likelihood {
template<class Posterior>inline nlohmann::json rbpfPosteriorScore(const nlohmann::json& source,const Posterior& posterior,
                                       const std::vector<BoundedNonlinearNode>& populations){
    const auto reference=validatedCollapsedRecords(source);using json=nlohmann::json;
    json axes=json::array(),nodes=json::array();double max_mean=0,max_cdf=0;bool finite=posterior.computed;
    double normalizer=-INFINITY;for(const auto& node:populations)normalizer=LatentTrajectory::logAdd(normalizer,node.logPrior()+node.logEvidence());
    for(const auto& node:populations)nodes.push_back({{"weight",std::exp(node.logPrior()+node.logEvidence()-normalizer)},
        {"log_prior",node.logPrior()},
        {"log_evidence",node.logEvidence()},{"ESS",node.ess()},{"minimum_ESS",node.minimumEss()},
        {"resamplings",node.resamplings()},{"initial_ancestors",node.ancestors()},{"largest_ancestor_mass",node.largestAncestorMass()},
        {"auxiliary_resamplings",node.auxiliaryResamplings()},
        {"domain_zeros",node.domainZeros()},{"sampled_faults",node.sampledFaults()},{"raw_updates",node.rawUpdates()},{"missing_updates",node.missingUpdates()}});
    for(size_t i=0;i<15&&posterior.computed;++i){const double mean_error=std::abs(posterior.mean[i]-reference.posterior.mean[i])/std::sqrt(reference.posterior.covariance[i][i]);
        const double left=posterior.cdf(i,reference.truth[i],false),right=posterior.cdf(i,reference.truth[i]);
        const double cdf_error=std::max(std::abs(left-reference.posterior.cdf(i,reference.truth[i],false)),std::abs(right-reference.posterior.cdf(i,reference.truth[i])));
        finite=finite&&std::isfinite(mean_error)&&std::isfinite(cdf_error);max_mean=std::max(max_mean,mean_error);max_cdf=std::max(max_cdf,cdf_error);
        axes.push_back({{"axis",shared_coverage::names[i]},{"candidate_mean",posterior.mean[i]},{"candidate_variance",posterior.covariance[i][i]},
            {"mean_difference_over_reference_SD",mean_error},{"candidate_cdf_left_at_truth",left},{"candidate_cdf_at_truth",right},{"CDF_difference",cdf_error}});}
    return {{"computed",posterior.computed},{"axes",axes},{"nodes",nodes},
        {"log_joint_evidence",normalizer},
        {"maximum_mean_difference_over_reference_SD",finite?json(max_mean):json(nullptr)},
        {"maximum_truth_CDF_difference",finite?json(max_cdf):json(nullptr)},
        {"unchanged_mean_CDF_screen_pass",finite&&max_mean<=.25&&max_cdf<=.05},
        {"confidence_qualified",false},{"control_qualified",false},{"deadline_qualified",false},{"held_out_opened",false}};
}
} // namespace test_local::relative_navigation::conditional_likelihood
