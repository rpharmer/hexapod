#pragma once
#include "relative_navigation_sparse_batch.hpp"
#include "relative_navigation_matched_candidate.hpp"
#include "relative_navigation_shared_trajectory.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE D1 slice. Named approximate estimator: bounded_knot_summary.
// This is not a production filter and not a development-screen pass.
//
// Frozen before any score (do not grow the lag to chase a fixture):
//   acquisition interval = 20 ms (synthetic fixture)
//   exposure span        = 40 ms (capture plan integrates two intervals)
//   admitted freshness   = 50 ms (existing observation-worker contract)
//   lag_intervals        = 2 + ceil(50 ms / 20 ms) = 5
//   deadline             = 50 ms; a miss withholds the fresh boundary
// The lag is a memory window, not evidence that the estimator finishes in 50 ms.
//
// A single Gaussian boundary is the exact marginal of a declared affine
// single-component information matrix, and only of that quadratic model.
// It is not the fault-mixture posterior. exact_mixture stays false.
// Optimizer damping is not an argument and is not added to R, Q, or this
// information matrix. Authority flags stay off.
struct BoundedHistoryContract {
    static constexpr const char* name="bounded_knot_summary";
    static constexpr uint64_t acquisition_interval_us=20000;
    static constexpr uint64_t exposure_span_us=40000;
    static constexpr uint64_t admitted_freshness_us=50000;
    static constexpr size_t exposure_span_intervals=exposure_span_us/acquisition_interval_us;
    static constexpr size_t latency_intervals=(admitted_freshness_us+acquisition_interval_us-1)/acquisition_interval_us;
    static constexpr size_t lag_intervals=exposure_span_intervals+latency_intervals;
    static constexpr uint64_t deadline_us=admitted_freshness_us;
    static_assert(exposure_span_intervals==2);
    static_assert(latency_intervals==3);
    static_assert(lag_intervals==5);
    static_assert(deadline_us==50000);
};
struct BoundaryIdentity {
    uint64_t epoch{},stream{},calibration_revision{};
    bool operator==(const BoundaryIdentity&)const=default;
};
struct MarginalGaussian {
    bool valid{};
    bool exact_linear_gaussian{};
    bool exact_mixture{};
    bool approximate_uncertified{true};
    bool confidence_qualified{};
    bool control_qualified{};
    std::string reason{"not_marginalized"};
    std::vector<double> anchor,mean;
    std::vector<size_t> kept,retired;
    TrajectorySquare covariance;
    double schur_versus_joint_abs{},conditional_versus_marginal_abs{},inverse_residual{};
};
struct BoundedPublication {
    bool valid{};
    bool fresh{};
    bool withheld_deadline{};
    bool withheld_identity{};
    bool history_reset{};
    bool confidence_qualified{};
    bool control_qualified{};
    bool locomotion_blocked{};
    bool approximate_uncertified{true};
    bool exact_mixture{};
    std::string reason{"not_published"};
    MarginalGaussian state;
};
struct NodeMixtureWeight {
    double prior{},normalized_prior{},map_cost{};
    bool map_cost_used_as_weight{};
};
struct NodeMixtureAccounting {
    bool valid{};
    bool exact_mixture{};
    std::string reason{"not_normalized"};
    std::vector<NodeMixtureWeight> nodes;
    double normalized_sum{};
};
struct MixtureGaussianGap {
    bool valid{};
    bool exact_mixture{};
    double quadrature_mean{},grid_mode{},abs_gap{};
    std::string reason{"not_compared"};
};
struct RetentionDecision {
    bool valid{};
    std::string reason{"not_retained"};
    std::vector<size_t> kept,retired;
    size_t kept_blocks{},retired_blocks{};
};
inline bool acceptExposureFold(std::vector<uint64_t>& folded,uint64_t id){
    if(!id||std::find(folded.begin(),folded.end(),id)!=folded.end())return false;
    folded.push_back(id);return true;
}
inline RetentionDecision retainBoundedHistory(const SparseBatchGraph& graph,const std::vector<size_t>& unfolded_exposures){
    RetentionDecision out;
    if(!graph.valid||graph.blocks.empty()||!graph.dense.dimension){out.reason="invalid_sparse_graph";return out;}
    const size_t knots=graph.blocks.size(),n=graph.dense.dimension,lag=BoundedHistoryContract::lag_intervals;
    size_t cursor=0;
    for(size_t knot=0;knot<knots;++knot){
        const auto& block=graph.blocks[knot];
        if(block.knot!=knot||block.begin!=cursor||block.end<=block.begin||block.end>n){out.reason="process_blocks_reordered_or_gapped";return out;}
        cursor=block.end;
    }
    if(cursor!=n){out.reason="process_blocks_do_not_cover_z";return out;}
    std::vector<char> keep_block(knots,0),keep_var(n,0);
    for(size_t knot=0;knot<knots;++knot){
        const bool recent=knot+lag>=knots;
        keep_block[knot]=knot==0||recent;
        if(!keep_block[knot])continue;
        for(size_t j=graph.blocks[knot].begin;j<graph.blocks[knot].end;++j)keep_var[j]=1;
        ++out.kept_blocks;
    }
    out.retired_blocks=knots-out.kept_blocks;
    for(size_t index:unfolded_exposures){
        if(index>=graph.exposures.size()){out.reason="unfolded_exposure_unknown";return out;}
        for(size_t j:graph.exposures[index].variables)if(!keep_var[j]){out.reason="active_exposure_outside_frozen_lag";return out;}
    }
    for(size_t j=0;j<n;++j)(keep_var[j]?out.kept:out.retired).push_back(j);
    if(out.kept.empty()){out.reason="empty_boundary";return out;}
    out.valid=true;out.reason="frozen_lag_keeps_static_block_and_recent_knots";return out;
}
inline MarginalGaussian marginalizeQuadratic(const std::vector<double>& anchor,const std::vector<double>& gradient,
        const TrajectorySquare& precision,std::vector<size_t> kept,bool declare_affine_single_component){
    MarginalGaussian out;
    const size_t n=precision.n;
    if(!n||n>512||anchor.size()!=n||gradient.size()!=n||precision.values.size()!=n*n||kept.empty()||kept.size()>n){
        out.reason="invalid_quadratic_contract";return out;}
    std::sort(kept.begin(),kept.end());
    for(size_t i=0;i<kept.size();++i){
        if(kept[i]>=n||(i&&kept[i]==kept[i-1])){out.reason="invalid_kept_indices";return out;}
        if(!std::isfinite(anchor[kept[i]])||!std::isfinite(gradient[kept[i]])){out.reason="nonfinite_quadratic";return out;}
    }
    for(double x:anchor)if(!std::isfinite(x)){out.reason="nonfinite_quadratic";return out;}
    for(double x:gradient)if(!std::isfinite(x)){out.reason="nonfinite_quadratic";return out;}
    for(double x:precision.values)if(!std::isfinite(x)){out.reason="nonfinite_quadratic";return out;}
    std::vector<char> marked(n,0);for(size_t j:kept)marked[j]=1;
    std::vector<size_t> retired;retired.reserve(n-kept.size());
    for(size_t j=0;j<n;++j)if(!marked[j])retired.push_back(j);
    std::vector<double> rhs(n),delta;
    for(size_t i=0;i<n;++i)rhs[i]=-gradient[i];
    if(!positiveSolve(precision,rhs,delta)){out.reason="precision_not_positive_definite";return out;}
    TrajectorySquare joint(n);
    for(size_t col=0;col<n;++col){
        std::vector<double> probe(n),column;probe[col]=1;
        if(!positiveSolve(precision,probe,column)){out.reason="precision_not_positive_definite";return out;}
        for(size_t row=0;row<n;++row)joint[row][col]=column[row];
    }
    out.inverse_residual=0;
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j){
        long double value=i==j?-1:0;for(size_t k=0;k<n;++k)value+=static_cast<long double>(precision[i][k])*joint[k][j];
        out.inverse_residual=std::max(out.inverse_residual,std::abs(double(value)));
    }
    const size_t nk=kept.size();
    out.covariance=TrajectorySquare(nk);out.mean.resize(nk);out.anchor.resize(nk);
    auto finish=[&](const std::vector<double>& mean,const TrajectorySquare& covariance){
        for(size_t i=0;i<nk;++i){
            out.anchor[i]=anchor[kept[i]];out.mean[i]=mean[i];
            for(size_t j=0;j<nk;++j)out.covariance[i][j]=covariance[i][j];
        }
        out.kept=kept;out.retired=retired;
        out.exact_linear_gaussian=declare_affine_single_component;
        out.exact_mixture=false;out.approximate_uncertified=true;
        out.confidence_qualified=false;out.control_qualified=false;
        out.valid=std::isfinite(out.inverse_residual)&&detail::covariancePsd(out.covariance,nk);
        out.reason=out.valid?"quadratic_boundary_not_mixture_posterior":"boundary_covariance_not_psd";
        return out;
    };
    if(retired.empty()){
        TrajectorySquare marginal(nk);
        std::vector<double> mean(nk);
        for(size_t i=0;i<nk;++i){mean[i]=anchor[kept[i]]+delta[kept[i]];for(size_t j=0;j<nk;++j)marginal[i][j]=joint[kept[i]][kept[j]];}
        return finish(mean,marginal);
    }
    const size_t nr=retired.size();
    TrajectorySquare retired_precision(nr),kept_precision(nk);
    for(size_t i=0;i<nr;++i)for(size_t j=0;j<nr;++j)retired_precision[i][j]=precision[retired[i]][retired[j]];
    for(size_t i=0;i<nk;++i)for(size_t j=0;j<nk;++j)kept_precision[i][j]=precision[kept[i]][kept[j]];
    std::vector<double> retired_gradient(nr),retired_shift;
    for(size_t i=0;i<nr;++i)retired_gradient[i]=gradient[retired[i]];
    if(!positiveSolve(retired_precision,retired_gradient,retired_shift)){out.reason="retired_block_not_positive_definite";return out;}
    std::vector<double> cross_solve(nr*nk);
    for(size_t col=0;col<nk;++col){
        std::vector<double> probe(nr),column;
        for(size_t row=0;row<nr;++row)probe[row]=precision[retired[row]][kept[col]];
        if(!positiveSolve(retired_precision,probe,column)){out.reason="retired_block_not_positive_definite";return out;}
        for(size_t row=0;row<nr;++row)cross_solve[row*nk+col]=column[row];
    }
    TrajectorySquare schur(nk);
    for(size_t i=0;i<nk;++i)for(size_t j=0;j<nk;++j){
        long double value=precision[kept[i]][kept[j]];
        for(size_t row=0;row<nr;++row)value-=static_cast<long double>(precision[kept[i]][retired[row]])*cross_solve[row*nk+j];
        schur[i][j]=double(value);
    }
    std::vector<double> schur_rhs(nk),schur_delta;
    for(size_t i=0;i<nk;++i){
        long double value=-gradient[kept[i]];
        for(size_t row=0;row<nr;++row)value+=static_cast<long double>(precision[kept[i]][retired[row]])*retired_shift[row];
        schur_rhs[i]=double(value);
    }
    if(!positiveSolve(schur,schur_rhs,schur_delta)){out.reason="schur_complement_not_positive_definite";return out;}
    TrajectorySquare schur_covariance(nk);
    for(size_t col=0;col<nk;++col){
        std::vector<double> probe(nk),column;probe[col]=1;
        if(!positiveSolve(schur,probe,column)){out.reason="schur_complement_not_positive_definite";return out;}
        for(size_t row=0;row<nk;++row)schur_covariance[row][col]=column[row];
    }
    std::vector<double> mean(nk);
    for(size_t i=0;i<nk;++i){
        mean[i]=anchor[kept[i]]+schur_delta[i];
        out.schur_versus_joint_abs=std::max(out.schur_versus_joint_abs,std::abs(mean[i]-(anchor[kept[i]]+delta[kept[i]])));
        for(size_t j=0;j<nk;++j)out.schur_versus_joint_abs=std::max(out.schur_versus_joint_abs,std::abs(schur_covariance[i][j]-joint[kept[i]][kept[j]]));
    }
    TrajectorySquare conditional(nk);
    for(size_t col=0;col<nk;++col){
        std::vector<double> probe(nk),column;probe[col]=1;
        if(!positiveSolve(kept_precision,probe,column)){out.reason="kept_block_not_positive_definite";return out;}
        for(size_t row=0;row<nk;++row)conditional[row][col]=column[row];
    }
    for(size_t i=0;i<nk;++i)for(size_t j=0;j<nk;++j)
        out.conditional_versus_marginal_abs=std::max(out.conditional_versus_marginal_abs,std::abs(conditional[i][j]-schur_covariance[i][j]));
    return finish(mean,schur_covariance);
}
inline BoundedPublication publishBoundedHistory(const MarginalGaussian& previous,const BoundaryIdentity& previous_id,
        const MarginalGaussian& candidate,const BoundaryIdentity& candidate_id,uint64_t elapsed_us){
    BoundedPublication out;
    out.approximate_uncertified=true;out.exact_mixture=false;
    out.confidence_qualified=false;out.control_qualified=false;out.locomotion_blocked=false;out.history_reset=false;
    const auto keep=[&](const char* why,bool deadline,bool identity){
        out.valid=previous.valid;out.fresh=false;out.withheld_deadline=deadline;out.withheld_identity=identity;
        out.state=previous;out.state.exact_mixture=false;out.state.approximate_uncertified=true;
        out.state.confidence_qualified=false;out.state.control_qualified=false;out.reason=why;return out;
    };
    if(elapsed_us>=BoundedHistoryContract::deadline_us)return keep("deadline_miss_withholds_fresh_result",true,false);
    if(previous.valid&&candidate_id!=previous_id)return keep("identity_change_does_not_reset_history",false,true);
    if(!candidate.valid)return keep("invalid_candidate_keeps_previous_boundary",false,false);
    out.valid=true;out.fresh=true;out.state=candidate;
    out.state.exact_mixture=false;out.state.approximate_uncertified=true;
    out.state.confidence_qualified=false;out.state.control_qualified=false;
    out.reason="published_approximate_boundary_not_authority";return out;
}
inline NodeMixtureAccounting normalizePriorWeights(const std::vector<double>& priors,const std::vector<double>& map_costs){
    NodeMixtureAccounting out;
    if(priors.empty()||priors.size()!=map_costs.size()||priors.size()>64){out.reason="invalid_node_weight_contract";return out;}
    long double sum=0;
    for(size_t i=0;i<priors.size();++i){
        if(!(priors[i]>0)||!std::isfinite(priors[i])||!std::isfinite(map_costs[i])){out.reason="invalid_node_prior_or_cost";return out;}
        sum+=priors[i];
    }
    if(!(sum>0)||!std::isfinite(double(sum))){out.reason="invalid_node_prior_mass";return out;}
    out.nodes.resize(priors.size());
    for(size_t i=0;i<priors.size();++i){
        out.nodes[i].prior=priors[i];
        out.nodes[i].normalized_prior=double(static_cast<long double>(priors[i])/sum);
        out.nodes[i].map_cost=map_costs[i];
        out.nodes[i].map_cost_used_as_weight=false;
        out.normalized_sum+=out.nodes[i].normalized_prior;
    }
    out.exact_mixture=false;out.valid=std::abs(out.normalized_sum-1)<=1e-12;
    out.reason=out.valid?"normalized_priors_map_cost_stored_not_used":"node_weight_normalization_failed";
    return out;
}
// Development-screen gates (frozen; do not retune to chase a fixture).
// Named successor after v1 one-shot Laplace failed 0/24.
struct BoundedKnotSummaryScreen {
    static constexpr const char* name="bounded_knot_summary_ieks_fault_v1";
    static constexpr const char* predecessor=BoundedHistoryContract::name;
    static constexpr double mean_over_reference_SD=.25;
    static constexpr double truth_CDF=.05;
    static constexpr double deadline_seconds=.05;
    static constexpr size_t max_newton_steps=4;
    static constexpr double newton_step_tol=1e-5;
    static constexpr bool refine_supports=false; // causal supports: f16 cost cut
};
struct BoundedScreenResult {
    bool computed{};
    bool unchanged_mean_CDF_screen_pass{};
    bool deadline_wall_clock_achieved{};
    bool confidence_qualified{};
    bool control_qualified{};
    bool exact_mixture{};
    bool approximate_uncertified{true};
    bool held_out_opened{};
    std::string reason{"not_scored"};
    std::string estimator{BoundedKnotSummaryScreen::name};
    double maximum_mean_difference_over_reference_SD{NAN};
    double maximum_truth_CDF_difference{NAN};
    double seconds{NAN};
    size_t nodes{};
    size_t kept{};
    size_t retired{};
    size_t newton_steps{};
    size_t fault_components{};
    SharedTrajectoryPosterior posterior{};
};
inline void latentStateToAxes(const LatentTrajectory::State& x,const Node& node,std::array<double,15>& y){
    y[0]=x[0];y[1]=x[1];y[2]=x[2];y[3]=x[3];
    y[4]=x[11];y[5]=x[12];y[6]=x[4];
    for(size_t i=0;i<6;++i)y[7+i]=x[5+i];
    y[13]=node.gain[0];y[14]=node.gain[1];
}
// Numerical damping for the Newton *solve only*. Never written into physical R/Q;
// exported boundary covariance prefers the undamped Hessian when it is PD.
inline bool dampedPositiveSolve(const TrajectorySquare& precision,const std::vector<double>& rhs,std::vector<double>& delta){
    const size_t n=precision.n;if(!n||rhs.size()!=n)return false;
    double lambda=0;
    for(unsigned attempt=0;attempt<16;++attempt){
        TrajectorySquare damped=precision;
        if(lambda>0)for(size_t i=0;i<n;++i)damped[i][i]+=lambda;
        if(positiveSolve(damped,rhs,delta))return true;
        lambda=lambda==0?1e-8:lambda*10;
        if(lambda>1e8)break;
    }
    return false;
}
inline bool physicalCovFromBoundary(const LatentTrajectory& model,const Node& node,const std::vector<double>& mode,
        const MarginalGaussian& boundary,std::array<double,15>& mean,std::array<std::array<double,15>,15>& cov,std::string& reason){
    LatentTrajectory::Evaluation at_mode;
    if(!model.evaluate(mode,at_mode,false)||at_mode.path.empty()){reason="mode_evaluate_failed";return false;}
    latentStateToAxes(at_mode.path.back(),node,mean);
    const size_t nk=boundary.kept.size();
    std::vector<std::array<double,15>> jac(nk);
    // One-sided FD through kept coordinates (cost cut vs central).
    for(size_t k=0;k<nk;++k){
        const size_t j=boundary.kept[k];
        const double h=std::cbrt(std::numeric_limits<double>::epsilon())*(1+std::abs(mode[j]));
        auto hi=mode;hi[j]+=h;
        LatentTrajectory::Evaluation b;
        if(!model.evaluate(hi,b,false)||b.path.empty()){reason="jacobian_evaluate_failed";return false;}
        std::array<double,15> yb{};latentStateToAxes(b.path.back(),node,yb);
        for(size_t axis=0;axis<15;++axis){
            jac[k][axis]=(yb[axis]-mean[axis])/h;
            if(!std::isfinite(jac[k][axis])){reason="nonfinite_physical_jacobian";return false;}
        }
    }
    cov={};
    for(size_t a=0;a<15;++a)for(size_t b=0;b<=a;++b){
        if(a>=13||b>=13){cov[a][b]=cov[b][a]=0;continue;}
        long double value=0;
        for(size_t i=0;i<nk;++i)for(size_t j=0;j<nk;++j)
            value+=static_cast<long double>(jac[i][a])*boundary.covariance[i][j]*jac[j][b];
        cov[a][b]=cov[b][a]=double(value);
        if(!std::isfinite(cov[a][b])){reason="nonfinite_physical_covariance";return false;}
    }
    return true;
}
struct NodeWork {
    bool ok{};
    std::string reason;
    size_t kept{},retired{},newton_steps{},fault_components{};
    double prior_weight{};
    std::vector<SharedTrajectoryPart> parts;
};
inline NodeWork estimateOneNodeV2(const shared_coverage::Fixture& fixture,const SharedInputScenario& scenario,const Node& node){
    NodeWork out;out.prior_weight=scenario.weight*node.weight;
    auto settings=matchedCandidateSettings(false);
    LatentTrajectory model(settings,scenario,node,shared_coverage::nominal(0));
    for(unsigned end=2;end<=fixture.records.size();end+=2){
        if(!model.declare(shared_coverage::plan(end))){out.reason="plan_rejected";return out;}
        for(unsigned i=end-1;i<=end;++i)if(!model.predict(shared_coverage::nominal(i))){out.reason="predict_rejected";return out;}
        for(unsigned i=end-1;i<=end;++i)if(!model.update(fixture.records[i-1],shared_coverage::time(end))){out.reason="update_rejected";return out;}
    }
    if(!model.complete()){out.reason="model_incomplete";return out;}
    const auto graph=sparseTrajectoryBatch(model,1e-10,BoundedKnotSummaryScreen::refine_supports);
    if(!graph.valid){out.reason=graph.reason;return out;}
    const auto retained=retainBoundedHistory(graph,{});
    if(!retained.valid){out.reason=retained.reason;return out;}
    out.kept=retained.kept.size();out.retired=retained.retired.size();
    std::vector<double> z(graph.dense.dimension,0);
    size_t evaluations=0;
    for(size_t step=0;step<BoundedKnotSummaryScreen::max_newton_steps;++step){
        BatchEvaluation lin;
        if(!linearizeSparseBatch(graph,z,lin,evaluations)){out.reason="newton_linearize_failed";return out;}
        std::vector<double> rhs(z.size()),delta;
        for(size_t i=0;i<rhs.size();++i)rhs[i]=-lin.gradient[i];
        if(!dampedPositiveSolve(lin.curvature,rhs,delta)){out.reason="newton_solve_failed";return out;}
        double norm=0;for(double d:delta)norm=std::max(norm,std::abs(d));
        for(size_t i=0;i<z.size();++i)z[i]+=delta[i];
        ++out.newton_steps;
        if(norm<=BoundedKnotSummaryScreen::newton_step_tol)break;
    }
    // Local good/fault components inside the lag: forced-label Laplace about the
    // iterated mixture MAP. Weights use forced-label likelihood × node prior.
    // Still approximate — not an exact fault-mixture posterior.
    for(double label:{0.,1.}){
        BatchEvaluation lin;size_t ev=0;
        if(!linearizeSparseBatch(graph,z,lin,ev,label)){out.reason="label_linearize_failed";return out;}
        // Prefer undamped Schur; if not PD, damp the information for the export
        // solve only (still labeled approximate_uncertified).
        MarginalGaussian boundary=marginalizeQuadratic(z,lin.gradient,lin.curvature,retained.kept,true);
        if(!boundary.valid){
            TrajectorySquare damped=lin.curvature;
            for(size_t i=0;i<damped.n;++i)damped[i][i]+=1e-6;
            boundary=marginalizeQuadratic(z,lin.gradient,damped,retained.kept,true);
        }
        if(!boundary.valid){out.reason=boundary.reason;return out;}
        std::vector<double> rhs(z.size()),delta,mode=z;
        for(size_t i=0;i<rhs.size();++i)rhs[i]=-lin.gradient[i];
        if(!dampedPositiveSolve(lin.curvature,rhs,delta)){out.reason="label_mode_failed";return out;}
        for(size_t i=0;i<mode.size();++i)mode[i]+=delta[i];
        SharedTrajectoryPart part;
        std::string why;
        if(!physicalCovFromBoundary(model,node,mode,boundary,part.mean,part.covariance,why)){out.reason=why;return out;}
        BatchEvaluation at;size_t ignore=0;
        if(!linearizeSparseBatch(graph,mode,at,ignore,label)){out.reason="label_evidence_failed";return out;}
        if(!std::isfinite(at.log_likelihood)||!(out.prior_weight>0)){out.reason="nonfinite_label_weight";return out;}
        // Log-weight; convert with log-sum-exp in the mixer.
        part.weight=std::log(out.prior_weight)+at.log_likelihood;
        out.parts.push_back(std::move(part));
        ++out.fault_components;
    }
    out.ok=true;return out;
}
// Six-node × {good,fault} bounded IEKS-style export. Causal supports for cost.
// exact_mixture stays false. Gates unchanged.
inline BoundedScreenResult estimateBoundedKnotSummary(const shared_coverage::Fixture& fixture){
    BoundedScreenResult out;
    out.estimator=BoundedKnotSummaryScreen::name;
    const auto started=std::chrono::steady_clock::now();
    const auto priors=shared_coverage::prior();
    const auto shared_fixture=std::make_shared<const shared_coverage::Fixture>(fixture);
    std::vector<std::future<NodeWork>> jobs;
    for(const auto& scenario:priors)for(const auto& node:scenario.conditional_prior)
        jobs.push_back(std::async(std::launch::async,[shared_fixture,scenario,node]{return estimateOneNodeV2(*shared_fixture,scenario,node);}));
    std::vector<SharedTrajectoryPart> parts;
    size_t kept=0,retired=0,newton=0,fault_components=0;
    for(auto& job:jobs){
        auto node=job.get();
        if(!node.ok){out.reason=node.reason;return out;}
        kept=node.kept;retired=node.retired;newton=std::max(newton,node.newton_steps);
        fault_components+=node.fault_components;
        for(auto& p:node.parts)parts.push_back(std::move(p));
    }
    if(parts.empty()){out.reason="empty_component_mass";return out;}
    double peak=-INFINITY;for(const auto& p:parts)peak=std::max(peak,p.weight);
    long double mass=0;for(auto& p:parts){p.weight=std::exp(p.weight-peak);mass+=p.weight;}
    if(!(mass>0)||!std::isfinite(double(mass))){out.reason="empty_component_mass";return out;}
    for(auto& p:parts)p.weight=double(p.weight/mass);
    out.posterior.parts=std::move(parts);
    for(const auto& part:out.posterior.parts)for(size_t a=0;a<15;++a)out.posterior.mean[a]+=part.weight*part.mean[a];
    for(const auto& part:out.posterior.parts)for(size_t a=0;a<15;++a)for(size_t b=0;b<15;++b)
        out.posterior.covariance[a][b]+=part.weight*(part.covariance[a][b]+(part.mean[a]-out.posterior.mean[a])*(part.mean[b]-out.posterior.mean[b]));
    out.posterior.computed=true;out.posterior.approximate_uncertified=true;
    out.posterior.confidence_qualified=false;out.posterior.control_qualified=false;
    out.posterior.reason="bounded_knot_summary_ieks_fault_v1_not_exact_mixture";
    out.posterior.conditional_components=out.posterior.parts.size();
    out.nodes=out.posterior.parts.size()/2;out.kept=kept;out.retired=retired;
    out.newton_steps=newton;out.fault_components=fault_components;
    out.seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
    out.deadline_wall_clock_achieved=std::isfinite(out.seconds)&&out.seconds<=BoundedKnotSummaryScreen::deadline_seconds;
    out.computed=true;out.exact_mixture=false;out.reason="scored_ieks_fault_boundary";
    return out;
}
inline BoundedScreenResult scoreBoundedKnotSummary(const shared_coverage::Fixture& fixture,const BlockPosterior& reference,
        const std::array<double,15>& truth){
    auto out=estimateBoundedKnotSummary(fixture);
    if(!out.computed||!out.posterior.computed||!reference.computed){out.unchanged_mean_CDF_screen_pass=false;return out;}
    double maxmean=0,maxcdf=0;bool finite=true;
    for(size_t a=0;a<15;++a){
        const double delta=out.posterior.mean[a]-reference.mean[a],variance=reference.covariance[a][a];
        const double scaled=variance>0?std::abs(delta)/std::sqrt(variance):(delta==0?0:INFINITY);
        const double left=out.posterior.cdf(a,truth[a],false),right=out.posterior.cdf(a,truth[a]);
        const double err=std::max(std::abs(left-reference.cdf(a,truth[a],false)),std::abs(right-reference.cdf(a,truth[a])));
        finite=finite&&std::isfinite(scaled)&&std::isfinite(err)&&std::isfinite(left)&&std::isfinite(right);
        maxmean=std::max(maxmean,scaled);maxcdf=std::max(maxcdf,err);
    }
    out.maximum_mean_difference_over_reference_SD=maxmean;
    out.maximum_truth_CDF_difference=maxcdf;
    out.unchanged_mean_CDF_screen_pass=finite&&maxmean<=BoundedKnotSummaryScreen::mean_over_reference_SD
        &&maxcdf<=BoundedKnotSummaryScreen::truth_CDF;
    out.reason=out.unchanged_mean_CDF_screen_pass?"development_screen_pass":"development_screen_fail";
    return out;
}
// Fixed counterexample, not a scored fusion gate. Prior N(0,1), prediction z,
// observation 2.5, good sd 0.3, fault sd 2, fault probability 0.45.
// The grid mean and the grid mode differ; a Gaussian at the mode is not the mixture.
inline MixtureGaussianGap oneDimensionalMixtureGap(){
    MixtureGaussianGap out;
    constexpr double y=2.5,good=0.3,bad=2,fault=0.45;
    const auto log_normal=[&](double z,double sd){
        const double r=z-y;return -0.5*std::log(2*std::acos(-1.)*sd*sd)-0.5*(r/sd)*(r/sd);
    };
    const auto log_posterior=[&](double z){
        const double lg=std::log1p(-fault)+log_normal(z,good),lb=std::log(fault)+log_normal(z,bad);
        return -0.5*z*z-0.5*std::log(2*std::acos(-1.))+LatentTrajectory::logAdd(lg,lb);
    };
    constexpr int n=16001;long double scale=-INFINITY,mass=0,moment=0;double mode_z=0,mode_log=-INFINITY;
    std::vector<long double> logp(n);
    for(int i=0;i<n;++i){
        const double z=-8+0.001*i;logp[i]=log_posterior(z);
        if(!std::isfinite(double(logp[i])))return out;
        if(double(logp[i])>mode_log){mode_log=double(logp[i]);mode_z=z;}
        scale=std::max(scale,logp[i]);
    }
    for(int i=0;i<n;++i){const long double w=std::exp(logp[i]-scale);mass+=w;moment+=w*static_cast<long double>(-8+0.001*i);}
    if(!(mass>0))return out;
    out.quadrature_mean=double(moment/mass);out.grid_mode=mode_z;out.abs_gap=std::abs(out.quadrature_mean-out.grid_mode);
    out.exact_mixture=false;out.valid=std::isfinite(out.abs_gap);
    out.reason="gaussian_mode_is_not_mixture_mean";return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood
