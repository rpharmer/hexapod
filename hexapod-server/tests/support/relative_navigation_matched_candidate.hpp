#pragma once
#include "relative_navigation_chain_comparison.hpp"
#include "relative_navigation_continuous_inputs.hpp"
#include <map>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE diagnostics only. No reference samples become a chronological prior.
inline ContinuousInputSettings matchedCandidateSettings(bool adaptive=false) {
    ContinuousInputSettings s;s.declared=true;s.faults=shared_coverage::settings().faults;
    const auto a=shared_coverage::continuousLoading(),b=shared_coverage::driftLoading();
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<2;++k) {
        s.initial_covariance[i][j]+=a[i][k]*a[j][k];
        s.walk_density_covariance[i][j]+=b[i][k]*b[j][k];
    }
    s.domain_safe_nonlinear_update=adaptive;return s;
}
inline shared_coverage::Fixture matchedCandidateFixture(const nlohmann::json& raw) {
    namespace sc=shared_coverage;
    const size_t steps=contextUnsigned(raw.at("steps"));const uint64_t seed=contextUnsigned(raw.at("seed"));
    contextRequire(steps>=4&&steps<=64&&steps%2==0,"matched fixture horizon out of contract");
    contextRequire(raw.at("profile")=="drift"||raw.at("profile")=="missing","matched fixture profile invalid");
    contextRequire(raw.at("state_names")==nlohmann::json(sc::names),"matched fixture state order differs");
    auto fixture=sc::generate(unsigned(steps),seed,raw.at("profile")=="missing"?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);
    uint64_t fingerprint=14695981039346656037ULL;sc::hashFixture(fingerprint,fixture);
    contextRequire(raw.at("stimulus_fnv1a64")==std::to_string(fingerprint),"matched fixture fingerprint differs");
    std::vector<uint64_t> ids;for(const auto& r:fixture.records)if(r.evidence==Evidence::RawRetained)ids.push_back(r.packet.sequence);
    contextRequire(raw.at("packet_ids")==nlohmann::json(ids),"matched fixture raw IDs differ");
    contextRequire(raw.at("coverage_diagnostic").at("axes").size()==15,"matched fixture truth dimension differs");
    for(size_t i=0;i<15;++i)contextRequire(raw.at("coverage_diagnostic").at("axes")[i].at("truth")==fixture.truth.back()[i],"matched fixture final truth differs");
    return fixture;
}
inline SharedTrajectoryPosterior projectMatchedRecords(const BlockPosterior& source,unsigned recent) {
    contextRequire(source.computed&&(recent==0||recent==4),"projection requires complete posterior and declared grouping");
    const unsigned width=std::min<unsigned>(recent,unsigned(source.label_probability.size()));
    const size_t shift=source.label_probability.size()-width;
    const uint64_t mask=width?(uint64_t(1)<<width)-1:0;
    using Key=std::pair<size_t,uint64_t>;
    std::map<Key,std::vector<const BlockRecord*>> groups;
    size_t total=0;
    for(const auto& chain:source.chains)for(const auto& r:chain) {
        // shift can equal 64 when width=0: do not shift in that case.
        groups[{r.node,width?(r.labels>>shift)&mask:0}].push_back(&r);++total;
    }
    contextRequire(total>0,"projection has no original records");
    SharedTrajectoryPosterior out;out.computed=true;out.reason="offline_reference_moment_projection_not_an_estimator";
    for(const auto& [key,records]:groups) {
        (void)key;SharedTrajectoryPart part;part.weight=double(records.size())/total;
        for(const auto* r:records)for(size_t i=0;i<15;++i)part.mean[i]+=r->mean[i]/records.size();
        for(const auto* r:records)for(size_t i=0;i<15;++i)for(size_t j=0;j<15;++j)
            part.covariance[i][j]+=((r->mean[i]-part.mean[i])*(r->mean[j]-part.mean[j])+
                (i<6&&j<6?r->covariance[i][j]:0))/records.size();
        // Gain is an exact atom within each original node. Do not manufacture
        // tiny Gaussian gain variance from mean-accumulation roundoff.
        for(size_t i=13;i<15;++i){part.mean[i]=records.front()->mean[i];
            for(const auto* r:records)contextRequire(r->mean[i]==part.mean[i],"projection node has inconsistent gain atoms");
            for(size_t j=0;j<15;++j)part.covariance[i][j]=part.covariance[j][i]=0;}
        for(size_t i=0;i<15;++i)out.mean[i]+=part.weight*part.mean[i];
        out.parts.push_back(std::move(part));
    }
    for(const auto& part:out.parts)for(size_t i=0;i<15;++i)for(size_t j=0;j<15;++j)
        out.covariance[i][j]+=part.weight*(part.covariance[i][j]+(part.mean[i]-out.mean[i])*(part.mean[j]-out.mean[j]));
    out.conditional_components=out.parts.size();
    contextRequire(detail::covariancePsd(out.covariance,15),"projection summary covariance invalid");
    return out;
}
inline nlohmann::json matchedFunctionalComparison(const BlockPosterior& reference,const SharedTrajectoryPosterior& candidate,
                                                  const std::array<double,15>& truth) {
    using json=nlohmann::json;
    // No stale/last-good substitution. Null is an unavailable score, not zero.
    if(!candidate.computed)return {{"computed",false},{"reason",candidate.reason},{"axes",nullptr},{"covariance",nullptr}};
    contextRequire(reference.computed,"comparison reference unavailable");
    const auto scaled=[](double delta,double variance){return variance>0?json(delta/std::sqrt(variance)):(delta==0?json(0):json(nullptr));};
    json axes=json::array(),covariance=json::array();
    for(size_t i=0;i<15;++i) {
        const double delta=candidate.mean[i]-reference.mean[i];
        json quantiles=json::array();
        for(double probability:{.025,.5,.975}) {
            const double q=reference.quantile(i,probability),c=candidate.quantile(i,probability);
            quantiles.push_back({{"probability",probability},{"reference",q},{"candidate",c},
                {"difference_over_reference_SD",scaled(c-q,reference.covariance[i][i])},
                {"candidate_cdf_at_reference_quantile",candidate.cdf(i,q)},
                {"reference_cdf_at_reference_quantile",reference.cdf(i,q)},
                {"reference_cdf_metric",contextMetric(reference.cdfDiagnostic(i,q))}});
        }
        axes.push_back({{"name",shared_coverage::names[i]},{"reference_mean",reference.mean[i]},{"candidate_mean",candidate.mean[i]},
            {"mean_difference_over_reference_SD",scaled(delta,reference.covariance[i][i])},
            {"reference_mean_metric",contextMetric(reference.mean_diagnostics[i])},
            {"reference_variance",reference.covariance[i][i]},{"candidate_variance",candidate.covariance[i][i]},
            {"reference_cdf_at_truth",reference.cdf(i,truth[i])},{"candidate_cdf_at_truth",candidate.cdf(i,truth[i])},
            {"reference_left_cdf_at_truth",reference.cdf(i,truth[i],false)},{"candidate_left_cdf_at_truth",candidate.cdf(i,truth[i],false)},
            {"reference_truth_cdf_metric",contextMetric(reference.cdfDiagnostic(i,truth[i]))},{"quantiles",quantiles}});
        for(size_t j=0;j<=i;++j) {
            const double d=candidate.covariance[i][j]-reference.covariance[i][j];
            const double scale=std::sqrt(reference.covariance[i][i]*reference.covariance[j][j]);
            covariance.push_back({{"axes",{i,j}},{"difference",d},{"difference_over_reference_SD_product",scale>0?json(d/scale):(d==0?json(0):json(nullptr))}});
        }
    }
    return {{"computed",true},{"axes",axes},{"covariance",covariance},{"confidence_qualified",false},
        {"MC_diagnostics_are_not_bounds",true},{"numerical_acceptance_inferred",false}};
}
struct MatchedCandidateRun {nlohmann::json report;SharedTrajectoryPosterior posterior;};
inline MatchedCandidateRun runMatchedCandidate(const shared_coverage::Fixture& fixture,bool adaptive) {
    using json=nlohmann::json;namespace sc=shared_coverage;
    ContinuousInputTrajectory bank(matchedCandidateSettings(adaptive));
    bool ok=bank.start(sc::nominal(0),sc::prior(),true);unsigned first_failure=ok?0:1;std::string operation=ok?"":"start";
    json timeline=json::array();const unsigned steps=unsigned(fixture.records.size());
    for(unsigned end=2;end<=steps;++end) {
        if(end%2)continue;
        const bool already_failed=!ok;
        const auto perform=[&](bool value,const char* name){if(!value){ok=false;if(!first_failure){first_failure=end;operation=name;}}};
        if(ok)perform(bank.beginWindow(sc::plan(end)),"begin_window");
        for(unsigned i=end-1;i<=end&&ok;++i)perform(bank.predict(sc::nominal(i)),"predict");
        // Actual pair delivery: odd packet arrives at even host time. Do not
        // invent per-odd-frame freshness or feed a raw packet twice.
        for(unsigned i:{end,end-1})if(ok)perform(bank.update(fixture.records[i-1],sc::time(end)),"update");
        const auto p=bank.posterior(sc::time(end));
        timeline.push_back({{"frame",end},{"model_valid",ok},{"computed",p.computed},
            {"reason",already_failed?"earlier_model_failure":p.reason},{"components",bank.audit().components.size()},
            {"mean",p.computed?json(p.mean):json(nullptr)},{"covariance",p.computed?json(p.covariance):json(nullptr)}});
    }
    const auto final=bank.posterior(sc::time(steps));const auto& a=bank.audit();const auto& f=bank.predictionFailure();
    const auto& n=a.last_nonlinear;
    json failure=nullptr;
    if(first_failure)failure={{"frame",first_failure},{"operation",operation},{"reason",final.reason},
        {"rejected_prediction_component",f.recorded?json{{"node",f.node},{"recent_fault_mask",f.recent},{"log_weight",f.log_weight},
            {"acquisition_us",f.acquisition_us},{"height_m",f.height_m},{"roll_rad",f.roll},{"pitch_rad",f.pitch},{"gyro_norm_rad_s",f.gyro_norm}}:json(nullptr)},
        {"last_nonlinear_audit",{{"iterations",n.iterations},{"backtracks",n.backtracks},{"reason",n.reason},
            {"likelihood_fraction",n.likelihood_fraction},{"initial_objective",n.initial_objective},{"final_objective",n.final_objective}}}};
    json report={{"update",adaptive?"adaptive-fractions":"single-linearization"},{"model_survived",ok},{"computed",final.computed},
        {"failure",failure},{"timeline",timeline},{"raw_updates",a.raw_updates},{"moment_merges",a.merges},
        {"nonlinear_solves",a.nonlinear_solves},{"final_reason",final.reason}};
    return {std::move(report),final};
}
} // namespace test_local::relative_navigation::conditional_likelihood
