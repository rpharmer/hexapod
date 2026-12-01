#pragma once
#include "relative_navigation_matched_candidate.hpp"
#include "relative_navigation_collapsed_motion.hpp"
#include "relative_navigation_shape_rules.hpp"
#include <chrono>
#include <string>
#include <stop_token>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE/test-local Stage-4 host kernel: the Stage-3 cost-qualified
// sobol2048 shape-preserving estimator, evaluable from a short chronological
// prefix. Not production, not a resampling filter, not confidence/control
// authority. Used by ShadowShapePreservingProcessor.
inline constexpr const char* kSobol2048ShapePreservingMethod="sobol2048_shape_preserving";
inline constexpr const char* kShapeSobolGridSha256=
    "cdc7cd0564f4df0112b0242a131e1d69fe0c87a7799b7ba3767e86f661e2e11d";

struct ShapePreservingHostResult {
    bool valid{};
    bool approximate_uncertified{true};
    bool confidence_qualified{false};
    bool control_qualified{false};
    std::string method_id{kSobol2048ShapePreservingMethod};
    std::string reason{"not_run"};
    std::array<double,15> mean{};
    std::array<std::array<double,15>,15> covariance{};
    double log_evidence{};
    double integration_seconds{};
    double total_seconds{};
    unsigned steps{};
    size_t points_per_node{};
    size_t component_groups{};
    std::array<double,9> node_probability{};
};

// Evaluate sobol2048 original-innovation shape moments on a short prefix
// (4/8 frames with ≤8 raw retained), matching the Stage-2/3 method family.
inline ShapePreservingHostResult evaluateSobol2048OriginalModels(
        const std::vector<LatentTrajectory>& originals,const std::vector<double>& priors,
        const ShapeSobolGrid& grid,std::stop_token stop={}){
    ShapePreservingHostResult out;
    const auto wall0=std::chrono::steady_clock::now();
    if(originals.size()!=6||priors.size()!=originals.size()){out.reason="invalid_original_model_bank";return out;}
    const unsigned steps=unsigned(originals.front().grid().size()-1);
    if(!(steps==4||steps==8)||!grid.valid){out.reason="unsupported_prefix_or_invalid_grid";return out;}
    double prior_mass=0;
    for(size_t i=0;i<originals.size();++i){
        if(!originals[i].valid()||!originals[i].complete()||originals[i].grid().size()!=steps+1||
           !std::isfinite(priors[i])||priors[i]<=0){out.reason="incomplete_original_model_bank";return out;}
        prior_mass+=priors[i];
    }
    if(std::abs(prior_mass-1)>1e-12){out.reason="unnormalized_original_node_prior";return out;}
    unsigned retained=0;for(const auto& r:originals.front().records())retained+=r.evidence==Evidence::RawRetained;
    const unsigned dimension=2+2*steps;
    const size_t points=shapePointCount(dimension,"sobol2048");
    out.steps=steps;out.points_per_node=points;
    constexpr uint64_t budget=300000;
    const uint64_t states=6*uint64_t(points)*(uint64_t(1)<<retained);
    if(retained>8||states>budget){out.reason="capacity_refused";return out;}
    const auto quadrature=shapeRule(dimension,"sobol2048",&grid);
    if(quadrature.size()!=points){out.reason="quadrature_unavailable";return out;}

    struct Branch {double node_prior{};SignedMomentResult result;size_t node{};};
    std::vector<Branch> branches;
    const auto integ0=std::chrono::steady_clock::now();
    bool complete=true;
    for(size_t node=0;node<originals.size();++node){
        if(stop.stop_requested()){out.reason="shape_host_cancelled";return out;}
        const auto& original=originals[node];
        const CollapsedMotionModel model(original);
        if(!model.valid()||model.inputDimension()!=dimension){complete=false;break;}
        const auto center=model.point(std::vector<double>(dimension),false,true);
        if(!center.valid){complete=false;break;}
        const size_t alternatives=size_t(1)<<retained;
        std::vector<SignedMoments> moments(alternatives,SignedMoments(center.baseline));
        size_t visited=0;long double mass=0;bool valid=true;
        for(const auto& q:quadrature){
            if(stop.stop_requested()){out.reason="shape_host_cancelled";return out;}
            ++visited;mass+=q.weight;
            const auto p=model.point(q.input,false,true);
            if(!p.valid){
                std::vector<double> full;LatentTrajectory::Evaluation evaluation;LatentTrajectory::Failure failure;
                if(!model.expand(q.input,full)||original.evaluate(full,evaluation,false,&failure)){valid=false;break;}
                const std::string reason=failure.reason;
                if(reason!="initial_input_out_of_domain"&&reason!="predicted_input_out_of_domain"&&
                   reason!="exposure_projection_out_of_domain"){valid=false;break;}
                continue;
            }
            const auto all=enumerateMotionFaults(p,original.faultModel(),8);
            if(!all.valid||all.components.size()!=alternatives){valid=false;break;}
            std::vector<bool> seen(alternatives);
            for(const auto& c:all.components){
                if(c.fault_mask>=alternatives||seen[c.fault_mask]){valid=false;break;}
                seen[c.fault_mask]=true;
                if(!moments[c.fault_mask].add(q.weight,c.log_weight,c.mean,c.covariance)){valid=false;break;}
            }
            if(!valid)break;
        }
        valid=valid&&visited==points&&std::abs(mass-1)<1e-11L;complete=complete&&valid;
        for(size_t mask=0;mask<alternatives;++mask){
            auto value=moments[mask].finish();value.valid=value.valid&&valid;complete=complete&&value.valid;
            branches.push_back({priors[node],value,node});
        }
    }
    out.integration_seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-integ0).count();
    if(!complete){out.reason="numerically_unresolved";out.total_seconds=
        std::chrono::duration<double>(std::chrono::steady_clock::now()-wall0).count();return out;}
    double evidence=-INFINITY;
    for(const auto& b:branches)if(b.result.valid)
        evidence=LatentTrajectory::logAdd(evidence,std::log(b.node_prior)+b.result.log_evidence);
    for(const auto& b:branches){
        const double w=std::exp(std::log(b.node_prior)+b.result.log_evidence-evidence);
        out.node_probability[b.node]+=w;
        for(size_t i=0;i<15;++i)out.mean[i]+=w*b.result.mean[i];
    }
    for(const auto& b:branches){
        const double w=std::exp(std::log(b.node_prior)+b.result.log_evidence-evidence);
        for(size_t i=0;i<15;++i)for(size_t j=0;j<15;++j)
            out.covariance[i][j]+=w*(b.result.covariance[i][j]+
                (b.result.mean[i]-out.mean[i])*(b.result.mean[j]-out.mean[j]));
    }
    if(!detail::covariancePsd(out.covariance,15)){out.reason="mixture_covariance_invalid";
        out.total_seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-wall0).count();return out;}
    out.component_groups=branches.size();
    out.log_evidence=evidence;out.valid=true;out.reason="sobol2048_shape_preserving_hosted";
    out.total_seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-wall0).count();
    // Authority isolation is structural: this host never flips these.
    out.approximate_uncertified=true;out.confidence_qualified=false;out.control_qualified=false;
    return out;
}
// Explicit synthetic-fixture convenience only. The worker uses its admitted
// originals above; it MUST NOT silently regenerate nominal sensor predictions.
inline ShapePreservingHostResult evaluateSobol2048ShapePreserving(
        const shared_coverage::Fixture& fixture,const ShapeSobolGrid& grid){
    namespace sc=shared_coverage;
    std::vector<LatentTrajectory> originals;std::vector<double> priors;
    for(const auto& scenario:sc::prior())for(const auto& prior:scenario.conditional_prior){
        LatentTrajectory original(matchedCandidateSettings(false),scenario,prior,sc::nominal(0));bool valid=true;
        for(unsigned end=2;end<=fixture.records.size()&&valid;end+=2){auto plan=sc::plan(end);
            for(size_t k=0;k<plan.slots.size();++k)plan.slots[k].start_us=fixture.records[end-2+k].packet.start_us;
            valid=original.declare(plan);
            for(unsigned i=end-1;i<=end&&valid;++i)valid=original.predict(sc::nominal(i));
            for(unsigned i=end-1;i<=end&&valid;++i)valid=original.update(fixture.records[i-1],sc::time(end));
        }
        if(!valid){ShapePreservingHostResult out;out.reason="invalid_synthetic_fixture_admission";return out;}
        originals.push_back(std::move(original));priors.push_back(scenario.weight*prior.weight);
    }
    return evaluateSobol2048OriginalModels(originals,priors,grid);
}
}
