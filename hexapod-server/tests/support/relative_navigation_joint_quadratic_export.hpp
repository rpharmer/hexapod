#pragma once
#include "relative_navigation_bounded_history.hpp"
#include "relative_navigation_retrospective_faults.hpp"
#include "relative_navigation_joint_trajectory_solver.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// Diagnostic repair of the D1 export. The kept process innovations are NOT a
// Markov boundary state: retired innovations still drive current outputs.
// Push J H^-1 J' through the COMPLETE quadratic before retiring anything.
struct JointQuadraticExport {
    bool valid{};
    std::string reason{"uncomputed"};
    std::vector<double> mean;
    TrajectorySquare covariance;
    double log_normalizer{NAN},logdet_precision{NAN};
};
inline JointQuadraticExport exportJointQuadratic(const std::vector<double>& anchor,
        const std::vector<double>& gradient,const TrajectorySquare& precision,double cost,
        const std::vector<double>& output_at_anchor,const std::vector<std::vector<double>>& jacobian){
    JointQuadraticExport out;const size_t n=anchor.size(),m=output_at_anchor.size();
    if(!n||n>512||!m||m>128||precision.n!=n||gradient.size()!=n||jacobian.size()!=m||!std::isfinite(cost)){
        out.reason="invalid_joint_export_dimensions";return out;}
    for(double x:anchor)if(!std::isfinite(x)){out.reason="nonfinite_joint_export";return out;}
    for(double x:gradient)if(!std::isfinite(x)){out.reason="nonfinite_joint_export";return out;}
    for(double x:output_at_anchor)if(!std::isfinite(x)){out.reason="nonfinite_joint_export";return out;}
    for(const auto& row:jacobian){if(row.size()!=n){out.reason="invalid_joint_export_jacobian";return out;}
        for(double x:row)if(!std::isfinite(x)){out.reason="nonfinite_joint_export";return out;}}
    const FaultBlockFactor factor(precision);if(!factor.valid){out.reason="joint_export_precision_not_PD";return out;}
    const auto shift=factor.solve(gradient);if(shift.size()!=n){out.reason="joint_export_solve_failed";return out;}
    out.mean=output_at_anchor;out.covariance=TrajectorySquare(m);std::vector<std::vector<double>> solved;
    long double correction=0;for(size_t j=0;j<n;++j)correction+=static_cast<long double>(gradient[j])*shift[j];
    for(size_t a=0;a<m;++a){solved.push_back(factor.solve(jacobian[a]));if(solved.back().size()!=n){out.reason="joint_export_solve_failed";return out;}
        for(size_t j=0;j<n;++j)out.mean[a]-=jacobian[a][j]*shift[j];}
    for(size_t a=0;a<m;++a)for(size_t b=0;b<=a;++b){long double value=0;
        for(size_t j=0;j<n;++j)value+=static_cast<long double>(jacobian[a][j])*solved[b][j];
        out.covariance[a][b]=out.covariance[b][a]=double(value);}
    out.logdet_precision=factor.logdet;
    out.log_normalizer=-cost+.5*double(correction)+.5*n*std::log(2*shared_coverage::pi)-.5*factor.logdet;
    out.valid=std::isfinite(out.log_normalizer)&&detail::covariancePsd(out.covariance,m);
    for(double x:out.mean)out.valid=out.valid&&std::isfinite(x);
    out.reason=out.valid?"complete_quadratic_pushforward_with_prior_and_volume":"invalid_joint_export";return out;
}
struct JointLaplaceContract {
    static constexpr const char* name="full_joint_mixture_quadratic_v1";
    static constexpr const char* seeded_name="full_joint_mixture_quadratic_good_seed_v1";
    static constexpr unsigned iterations=12,backtracks=16,direction_attempts=16;
    static constexpr double gradient_tolerance=1e-5;
    // This uses mixture-aware Gauss-Newton curvature, not the omitted second
    // derivative of the renderer. The evidence/uncertainty remain approximate.
};
struct JointLaplaceNode {
    bool valid{},converged{};std::string reason;
    double log_weight{NAN},gradient{NAN},logdet_precision{NAN};
    size_t iterations{},evaluations{},initialization_evaluations{};SharedTrajectoryPart part;
};
inline JointLaplaceNode estimateJointLaplaceNode(const shared_coverage::Fixture& fixture,
        const SharedInputScenario& scenario,const Node& node,bool good_seed=false){
    JointLaplaceNode out;LatentTrajectory model(matchedCandidateSettings(false),scenario,node,shared_coverage::nominal(0));
    for(unsigned end=2;end<=fixture.records.size();end+=2){
        if(!model.declare(shared_coverage::plan(end))){out.reason="plan_rejected";return out;}
        for(unsigned i=end-1;i<=end;++i)if(!model.predict(shared_coverage::nominal(i))){out.reason="predict_rejected";return out;}
        for(unsigned i=end-1;i<=end;++i)if(!model.update(fixture.records[i-1],shared_coverage::time(end))){out.reason="update_rejected";return out;}}
    const auto problem=trajectoryBatchProblem(model);
    std::vector<double> initial(model.dimension());
    if(good_seed){const OriginalJointTrajectoryProblem seed_problem(model,0);
        const auto seed=solveOriginalJointTrajectory(seed_problem,std::vector<double>(seed_problem.dimension()));
        out.initialization_evaluations=seed.evaluations;
        if(!seed.valid||!seed.converged||!seed_problem.expand(seed.innovation,initial)){
            out.reason="good_branch_initialization_failed";return out;}}
    const auto fit=fitBatch(problem,std::move(initial),
        {JointLaplaceContract::iterations,JointLaplaceContract::direction_attempts,JointLaplaceContract::backtracks,JointLaplaceContract::gradient_tolerance});
    out.converged=fit.converged;out.gradient=fit.gradient_inf;out.iterations=fit.iterations;out.evaluations=fit.evaluations;
    if(!fit.converged){out.reason=fit.reason;return out;}
    LatentTrajectory::Evaluation at;
    if(!model.evaluate(fit.mode,at,false)){out.reason="output_projection_failed";return out;}
    std::array<double,15> output{};latentStateToAxes(at.path.back(),node,output);
    std::vector<std::vector<double>> jacobian(15,std::vector<double>(model.dimension()));
    for(size_t j=0;j<model.dimension();++j){const double step=std::cbrt(std::numeric_limits<double>::epsilon())*(1+std::abs(fit.mode[j]));
        auto lo=fit.mode,hi=fit.mode;lo[j]-=step;hi[j]+=step;LatentTrajectory::Evaluation a,b;out.evaluations+=2;
        if(!model.evaluate(lo,a,false)||!model.evaluate(hi,b,false)){out.reason="output_jacobian_domain_failure";return out;}
        std::array<double,15> ya{},yb{};latentStateToAxes(a.path.back(),node,ya);latentStateToAxes(b.path.back(),node,yb);
        for(size_t axis=0;axis<15;++axis)jacobian[axis][j]=(yb[axis]-ya[axis])/(2*step);}
    const auto projected=exportJointQuadratic(fit.mode,fit.at_mode.gradient,fit.at_mode.curvature,fit.at_mode.cost,
        {output.begin(),output.end()},jacobian);
    if(!projected.valid){out.reason=projected.reason;return out;}
    for(size_t a=0;a<15;++a){out.part.mean[a]=projected.mean[a];for(size_t b=0;b<15;++b)out.part.covariance[a][b]=projected.covariance[a][b];}
    out.log_weight=std::log(scenario.weight*node.weight)+projected.log_normalizer;
    out.logdet_precision=projected.logdet_precision;out.valid=std::isfinite(out.log_weight);out.reason="approximate_full_joint_mixture_quadratic";return out;
}
struct JointLaplaceResult {
    bool computed{};std::string reason;double seconds{};
    SharedTrajectoryPosterior posterior;std::vector<JointLaplaceNode> nodes;
};
inline JointLaplaceResult estimateJointLaplace(const shared_coverage::Fixture& fixture,bool good_seed=false){
    JointLaplaceResult out;const auto start=std::chrono::steady_clock::now();
    std::vector<std::future<JointLaplaceNode>> jobs;
    for(const auto& scenario:shared_coverage::prior())for(const auto& node:scenario.conditional_prior)
        jobs.push_back(std::async(std::launch::async,[&fixture,scenario,node,good_seed]{return estimateJointLaplaceNode(fixture,scenario,node,good_seed);}));
    bool valid=true;for(auto& job:jobs){out.nodes.push_back(job.get());valid=valid&&out.nodes.back().valid;}
    out.seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    if(!valid){out.reason="at_least_one_node_failed_no_node_dropped";return out;}
    double peak=-INFINITY;for(const auto& node:out.nodes)peak=std::max(peak,node.log_weight);
    long double mass=0;for(auto& node:out.nodes){node.part.weight=std::exp(node.log_weight-peak);mass+=node.part.weight;}
    for(auto& node:out.nodes){node.part.weight/=double(mass);out.posterior.parts.push_back(node.part);}
    for(const auto& p:out.posterior.parts)for(size_t a=0;a<15;++a)out.posterior.mean[a]+=p.weight*p.mean[a];
    for(const auto& p:out.posterior.parts)for(size_t a=0;a<15;++a)for(size_t b=0;b<15;++b)
        out.posterior.covariance[a][b]+=p.weight*(p.covariance[a][b]+(p.mean[a]-out.posterior.mean[a])*(p.mean[b]-out.posterior.mean[b]));
    out.posterior.computed=detail::covariancePsd(out.posterior.covariance,15);out.posterior.approximate_uncertified=true;
    out.posterior.reason="full_joint_mixture_quadratic_approximation";out.posterior.conditional_components=out.posterior.parts.size();
    out.computed=out.posterior.computed;out.reason=out.computed?"computed_approximate_not_bounded_history":"invalid_output_covariance";
    out.seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood
