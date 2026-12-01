#pragma once
#include "relative_navigation_physical_boundary.hpp"
#include <map>

namespace test_local::relative_navigation::conditional_likelihood {
struct PhysicalGaussianSumContract {
    static constexpr const char* name="physical_separator_gaussian_sum_v1";
    static constexpr const char* second_order_name="physical_separator_second_order_v1";
    static constexpr unsigned recent_fault_bits=4;
    static constexpr unsigned node_components=1U<<recent_fault_bits;
};
struct PhysicalGaussianPart {PhysicalBoundary state;unsigned recent_mask{};double log_weight{};unsigned nuisance_cell{};};
// Test-only positive Gaussian-sum density approximation, NOT an exact rewrite
// of a normal prior. A fixed GH3 rule for half the height variance plus a
// Gaussian residual preserves moments through degree five (not degree six).
// Full cross-covariance follows the conditional Gaussian height direction.
// Cells remain distinct through all fault-history closures; none is dropped.
inline bool splitPhysicalHeight(const PhysicalGaussianPart& source,std::vector<PhysicalGaussianPart>& result){
    const size_t n=source.state.mean.size();
    if(!source.state.valid||n<13||source.state.covariance.n!=n||!detail::covariancePsd(source.state.covariance,n))return false;
    const size_t axis=n-13+8;const double variance=source.state.covariance[axis][axis];
    if(variance==0){result={source};return true;}if(!(variance>0)||!std::isfinite(variance))return false;
    std::vector<double> direction(n);for(size_t i=0;i<n;++i)direction[i]=source.state.covariance[i][axis]/std::sqrt(variance);
    constexpr std::array<double,3> weights{1./6,2./3,1./6};const std::array<double,3> offsets{-std::sqrt(1.5),0,std::sqrt(1.5)};
    std::vector<PhysicalGaussianPart> cells;
    for(unsigned cell=0;cell<3;++cell){auto part=source;part.nuisance_cell=cell;part.log_weight+=std::log(weights[cell]);
        for(size_t i=0;i<n;++i){part.state.mean[i]+=offsets[cell]*direction[i];
            for(size_t j=0;j<n;++j)part.state.covariance[i][j]-=.5*direction[i]*direction[j];}
        if(!detail::covariancePsd(part.state.covariance,n))return false;
        part.state.reason="explicit_half_variance_GH3_height_density_approximation";cells.push_back(std::move(part));}
    result=std::move(cells);return true;
}
// Explicit moment closure within one node/recent-mask group. No component is
// omitted; the group mass, physical mean and full cross-covariance are retained.
// This does not preserve the group's non-Gaussian CDF or make closure exact.
inline bool mergePhysicalParts(const std::vector<PhysicalGaussianPart>& parts,PhysicalGaussianPart& result){
    if(parts.empty())return false;
    if(parts.size()==1){result=parts.front();return true;}
    const size_t n=parts.front().state.mean.size();double peak=-INFINITY;
    for(const auto& p:parts){if(!p.state.valid||p.state.mean.size()!=n||p.state.covariance.n!=n||
        p.state.covariance.values.size()!=n*n||p.state.identity!=parts.front().state.identity||
        p.state.acquisition_stamps!=parts.front().state.acquisition_stamps||p.recent_mask!=parts.front().recent_mask||
        p.nuisance_cell!=parts.front().nuisance_cell||!std::isfinite(p.log_weight))return false;
        peak=std::max(peak,p.log_weight);}
    long double mass=0;for(const auto& p:parts)mass+=std::exp(p.log_weight-peak);
    auto out=parts.front();out.state.mean.assign(n,0);out.state.covariance=TrajectorySquare(n);out.log_weight=peak+std::log(double(mass));
    for(const auto& p:parts){const double w=std::exp(p.log_weight-out.log_weight);for(size_t i=0;i<n;++i)out.state.mean[i]+=w*p.state.mean[i];}
    for(const auto& p:parts){const double w=std::exp(p.log_weight-out.log_weight);
        for(size_t i=0;i<n;++i)for(size_t j=0;j<=i;++j)out.state.covariance[i][j]+=w*(p.state.covariance[i][j]+
            (p.state.mean[i]-out.state.mean[i])*(p.state.mean[j]-out.state.mean[j]));}
    for(size_t i=0;i<n;++i)for(size_t j=0;j<i;++j)out.state.covariance[j][i]=out.state.covariance[i][j];
    if(!detail::covariancePsd(out.state.covariance,n))return false;
    for(size_t k=4;k<n;k+=13)for(const auto& p:parts)if(std::abs(p.state.mean[k]-out.state.mean[k])>shared_coverage::pi)return false;
    out.state.reason="explicit_recent_mask_Gaussian_moment_closure";result=std::move(out);return true;
}
struct PhysicalNodeResult {
    bool valid{};std::string reason;Node node;double log_prior{},log_evidence{};
    size_t predictions{},raw_updates{},missing_updates{},merges{},maximum_components{},maximum_dimension{};
    std::vector<PhysicalGaussianPart> parts;
};
inline PhysicalNodeResult estimatePhysicalGaussianNode(const shared_coverage::Fixture& fixture,
        const SharedInputScenario& scenario,const Node& node,bool second_order=false,const ContinuousInputSettings* contract_settings=nullptr,bool split_height=false){
    PhysicalNodeResult out;out.node=node;out.log_prior=std::log(scenario.weight*node.weight);
    const auto settings=contract_settings?*contract_settings:matchedCandidateSettings(false);const auto plan=shared_coverage::plan(2);
    const BoundaryIdentity identity{plan.epoch,plan.stream,plan.calibration_revision};
    const LatentTrajectory initial(settings,scenario,node,shared_coverage::nominal(0));
    const std::vector<double> zero(initial.dimension());BatchEvaluation prior;prior.gradient.resize(zero.size());prior.curvature=TrajectorySquare(zero.size());
    for(size_t j=0;j<zero.size();++j)prior.curvature[j][j]=1;
    prior.cost=.5*zero.size()*std::log(2*shared_coverage::pi);
    const auto boundary=projectPhysicalBoundary(initial,zero,prior,identity);
    if(!boundary.valid){out.reason=boundary.reason;return out;}
    out.parts.push_back({boundary,0,0});
    if(split_height&&!splitPhysicalHeight(out.parts.front(),out.parts)){out.reason="invalid_height_density_split";return out;}
    for(unsigned end=2;end<=fixture.records.size();end+=2){
        for(unsigned frame=end-1;frame<=end;++frame){
            for(auto& part:out.parts){PhysicalBoundary predicted;
                if(!advancePhysicalBoundary(part.state,shared_coverage::nominal(frame),settings,predicted)){
                    out.reason="physical_prediction_domain_or_covariance_failure";return out;}
                part.state=std::move(predicted);out.maximum_dimension=std::max(out.maximum_dimension,part.state.mean.size());}++out.predictions;}
        for(unsigned index=end-1;index<=end;++index){const auto& record=fixture.records[index-1];const auto& packet=record.packet;
            if(packet.arrival_us>shared_coverage::time(end)||packet.end_us>shared_coverage::time(end)||
               shared_coverage::time(end)-packet.end_us>BoundedHistoryContract::admitted_freshness_us){out.reason="packet_not_fresh_at_admission";return out;}
            if(record.evidence==Evidence::ExogenousMissing){
                if(!record.exogenous_missing_qualified||record.guard_rejected){out.reason="unqualified_missingness";return out;}
                for(auto& part:out.parts){if(packet.sequence<=part.state.last_folded_sequence){out.reason="duplicate_missing_capture";return out;}
                    part.state.last_folded_sequence=packet.sequence;}++out.missing_updates;continue;}
            if(record.evidence!=Evidence::RawRetained){out.reason="unsupported_censored_evidence";return out;}
            std::vector<PhysicalGaussianPart> next;
            for(const auto& part:out.parts){AffineBoundaryExposure factor;
                if(!linearizePhysicalExposure(part.state,node,packet,settings.faults,factor,second_order)){
                    out.reason="physical_exposure_linearization_domain_failure";return out;}
                const auto conditioned=conditionPhysicalExposure(part.state,factor);
                if(!conditioned.valid){out.reason=conditioned.reason;return out;}
                for(const auto& branch:conditioned.branches)next.push_back({branch.state,
                    ((part.recent_mask<<1)|unsigned(branch.fault))&(PhysicalGaussianSumContract::node_components-1),part.log_weight+branch.log_mass,part.nuisance_cell});}
            std::map<std::pair<unsigned,unsigned>,std::vector<PhysicalGaussianPart>> groups;
            for(auto& part:next)groups[{part.nuisance_cell,part.recent_mask}].push_back(std::move(part));
            std::vector<PhysicalGaussianPart> merged;
            for(const auto& [mask,parts]:groups){(void)mask;PhysicalGaussianPart part;
                if(!mergePhysicalParts(parts,part)){out.reason="physical_moment_closure_failure";return out;}
                out.merges+=parts.size()-1;merged.push_back(std::move(part));}
            if(merged.empty()||merged.size()>PhysicalGaussianSumContract::node_components*(split_height?3:1)){out.reason="physical_component_budget_failure";return out;}
            double normalizer=-INFINITY;for(const auto& part:merged)normalizer=LatentTrajectory::logAdd(normalizer,part.log_weight);
            if(!std::isfinite(normalizer)){out.reason="physical_predictive_mass_failure";return out;}
            for(auto& part:merged)part.log_weight-=normalizer;
            out.log_evidence+=normalizer;out.parts=std::move(merged);++out.raw_updates;out.maximum_components=std::max(out.maximum_components,out.parts.size());}}
    out.valid=true;out.reason="approximate_physical_separator_Gaussian_sum";return out;
}
struct PhysicalGaussianSumResult {
    bool computed{};std::string reason;double seconds{};SharedTrajectoryPosterior posterior;
    std::vector<PhysicalNodeResult> nodes;
};
inline PhysicalGaussianSumResult estimatePhysicalGaussianSum(const shared_coverage::Fixture& fixture,bool second_order=false,bool split_height=false){
    PhysicalGaussianSumResult out;const auto start=std::chrono::steady_clock::now();std::vector<std::future<PhysicalNodeResult>> jobs;
    for(const auto& scenario:shared_coverage::prior())for(const auto& node:scenario.conditional_prior)
        jobs.push_back(std::async(std::launch::async,[&fixture,scenario,node,second_order,split_height]{return estimatePhysicalGaussianNode(fixture,scenario,node,second_order,nullptr,split_height);}));
    bool valid=true;for(auto& job:jobs){out.nodes.push_back(job.get());valid=valid&&out.nodes.back().valid;}
    out.seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    if(!valid){out.reason="physical_node_failed_no_alternative_dropped";return out;}
    double normalizer=-INFINITY;for(const auto& node:out.nodes)normalizer=LatentTrajectory::logAdd(normalizer,node.log_prior+node.log_evidence);
    constexpr std::array<size_t,13> axes{0,1,2,3,11,12,4,5,6,7,8,9,10};
    for(const auto& node:out.nodes)for(const auto& part:node.parts){SharedTrajectoryPart output;const size_t last=part.state.mean.size()-13;
        output.weight=std::exp(node.log_prior+node.log_evidence+part.log_weight-normalizer);
        for(size_t i=0;i<13;++i){output.mean[i]=part.state.mean[last+axes[i]];
            for(size_t j=0;j<13;++j)output.covariance[i][j]=part.state.covariance[last+axes[i]][last+axes[j]];}
        output.mean[13]=node.node.gain[0];output.mean[14]=node.node.gain[1];out.posterior.parts.push_back(std::move(output));}
    for(const auto& part:out.posterior.parts)for(size_t i=0;i<15;++i)out.posterior.mean[i]+=part.weight*part.mean[i];
    for(const auto& part:out.posterior.parts)for(size_t i=0;i<15;++i)for(size_t j=0;j<15;++j)
        out.posterior.covariance[i][j]+=part.weight*(part.covariance[i][j]+(part.mean[i]-out.posterior.mean[i])*(part.mean[j]-out.posterior.mean[j]));
    out.posterior.computed=detail::covariancePsd(out.posterior.covariance,15);out.posterior.approximate_uncertified=true;
    out.posterior.reason="recursive_physical_Gaussian_sum_approximation";out.posterior.conditional_components=out.posterior.parts.size();
    out.computed=out.posterior.computed;out.reason=out.computed?"computed_approximate_physical_recursion":"invalid_physical_output_covariance";
    out.seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood
