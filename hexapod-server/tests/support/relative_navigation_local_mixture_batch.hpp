#pragma once
#include "relative_navigation_latent_trajectory.hpp"
#include <functional>
#include <set>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE comparator only. Sum the two ORIGINAL normalized packet densities,
// retaining the one shared fault indicator for both camera axes. The Hessian
// below includes the negative responsibility/score covariance; J' W J alone
// would omit this term and overstate local information near mixture overlap.
struct LocalMixture {
    bool valid{};
    double log_density{}, good_probability{}, bad_probability{};
    Pair gradient{}; // derivative of negative log density w.r.t. prediction
    Noise curvature{};
};
inline LocalMixture localMixture(Pair residual, const Noise& good, const Noise& bad, double fault_probability) {
    LocalMixture out;
    if (!positiveNoise(good) || !positiveNoise(bad) || !std::isfinite(fault_probability) ||
        fault_probability < 0 || fault_probability > 1) return out;
    for (double x : residual) if (!std::isfinite(x)) return out;
    const auto inverse = [](const Noise& r) {
        const double d = r[0][0]*r[1][1]-r[0][1]*r[1][0];
        return Noise{{{r[1][1]/d,-r[0][1]/d},{-r[1][0]/d,r[0][0]/d}}};
    };
    const Noise a = inverse(good), b = inverse(bad);
    const double lg = fault_probability < 1 ? std::log1p(-fault_probability)+LatentTrajectory::gaussianLog(residual,good) : -INFINITY;
    const double lb = fault_probability > 0 ? std::log(fault_probability)+LatentTrajectory::gaussianLog(residual,bad) : -INFINITY;
    out.log_density = LatentTrajectory::logAdd(lg,lb);
    if (!std::isfinite(out.log_density)) return out;
    out.good_probability = std::exp(lg-out.log_density);
    out.bad_probability = std::exp(lb-out.log_density);
    const double pg = out.good_probability, pb = out.bad_probability;
    Pair ag{}, bg{};
    for (size_t i=0;i<2;++i) for (size_t j=0;j<2;++j) {
        ag[i] += a[i][j]*residual[j]; bg[i] += b[i][j]*residual[j];
    }
    for (size_t i=0;i<2;++i) {
        out.gradient[i] = pg*ag[i]+pb*bg[i];
        for (size_t j=0;j<2;++j)
            out.curvature[i][j] = pg*a[i][j]+pb*b[i][j]-pg*pb*(ag[i]-bg[i])*(ag[j]-bg[j]);
    }
    out.valid = true;
    for (double x : out.gradient) out.valid = out.valid && std::isfinite(x);
    for (const auto& row : out.curvature) for (double x : row) out.valid = out.valid && std::isfinite(x);
    return out;
}

struct BatchFactor {
    uint64_t id{};
    Pair observation{};
    Noise good{}, bad{};
    double fault_probability{};
    bool active{true}; // qualified exogenous missingness contributes NO factor
};
struct BatchProblem {
    using Vector = std::vector<double>;
    using Predict = std::function<bool(const Vector&,std::vector<Pair>&)>;
    size_t dimension{};
    std::vector<BatchFactor> factors;
    Predict predict;
    bool valid() const {
        if (!dimension || dimension > 512 || factors.size() > 64 || !predict) return false;
        std::set<uint64_t> ids;
        for (const auto& f : factors) {
            if (!f.id || !ids.insert(f.id).second || !positiveNoise(f.good) || !positiveNoise(f.bad) ||
                !std::isfinite(f.fault_probability) || f.fault_probability < 0 || f.fault_probability > 1) return false;
            for (double x : f.observation) if (!std::isfinite(x)) return false;
        }
        return true;
    }
};
inline BatchProblem trajectoryBatchProblem(const LatentTrajectory& model) {
    BatchProblem problem;
    if (!model.valid() || !model.complete()) return problem;
    problem.dimension = model.dimension();
    for (const auto& record : model.records())
        problem.factors.push_back({record.packet.sequence,record.packet.mean_rate,record.packet.camera_noise,
            model.faultModel().covariance,model.faultModel().probability,record.evidence==Evidence::RawRetained});
    problem.predict = [model](const auto& z,auto& values) {
        LatentTrajectory::Evaluation evaluation;LatentTrajectory::Failure failure;
        if (!model.evaluate(z,evaluation,false,&failure)) {
            const std::string reason=failure.reason;
            if(reason=="initial_input_out_of_domain"||reason=="predicted_input_out_of_domain"||reason=="exposure_projection_out_of_domain")return false;
            // A renderer/program failure is NOT a probability-zero physical
            // domain event. Preserve it as a nonfinite-target error.
            values.assign(model.records().size(),Pair{NAN,NAN});return true;
        }
        values = std::move(evaluation.predicted);
        return true;
    };
    return problem;
}

struct BatchEvaluation {
    double cost{}, log_likelihood{};
    std::vector<Pair> predicted;
    std::vector<LocalMixture> packets;
    std::vector<double> gradient;
    TrajectorySquare curvature;
};
enum class BatchTargetStatus { InvalidContract, OutsideDomain, Nonfinite, Valid };
// Original independent Gaussian coordinates, with no transport or Jacobian:
// optimize p(z)L(y|z)1_D DIRECTLY in z. Invalid physical states reject the
// entire trial. Constants of the normalized prior are retained for auditing.
inline bool evaluateBatch(const BatchProblem& problem,const std::vector<double>& z,BatchEvaluation& result,BatchTargetStatus* status=nullptr) {
    const auto report=[&](BatchTargetStatus value){if(status)*status=value;};
    report(BatchTargetStatus::InvalidContract);
    if (!problem.valid() || z.size()!=problem.dimension) return false;
    BatchEvaluation next;
    next.cost = .5*z.size()*std::log(2*std::acos(-1.));
    for (double x : z) { if (!std::isfinite(x)) {report(BatchTargetStatus::Nonfinite);return false;} next.cost += .5*x*x; }
    if (!std::isfinite(next.cost)) {report(BatchTargetStatus::Nonfinite);return false;}
    // Predict's false return denotes the declared physical domain only.
    // Malformed output, nonfinite arithmetic and invalid contracts are errors,
    // not probability-zero physical-domain events in the integral.
    if (!problem.predict(z,next.predicted)) {report(BatchTargetStatus::OutsideDomain);return false;}
    if (next.predicted.size()!=problem.factors.size()) return false;
    next.packets.resize(problem.factors.size());
    for (size_t i=0;i<problem.factors.size();++i) {
        for (double x : next.predicted[i]) if (!std::isfinite(x)) {report(BatchTargetStatus::Nonfinite);return false;}
        const auto& f=problem.factors[i];
        if (!f.active) continue;
        auto packet=localMixture({next.predicted[i][0]-f.observation[0],next.predicted[i][1]-f.observation[1]},f.good,f.bad,f.fault_probability);
        if (!packet.valid) {report(BatchTargetStatus::Nonfinite);return false;}
        next.log_likelihood += packet.log_density;
        next.packets[i]=packet;
    }
    next.cost -= next.log_likelihood;
    if (!std::isfinite(next.cost)) {report(BatchTargetStatus::Nonfinite);return false;}
    result=std::move(next);
    report(BatchTargetStatus::Valid);
    return true;
}
// Central differences of the unchanged physical renderer; analytic derivatives
// of the full normalized sum-mixture. For nonlinear prediction this curvature
// omits sum_a gradient_r[a] * Hessian(prediction[a]). It is NOT a full posterior
// covariance or an exact observed Hessian. For affine renderers it IS exact.
inline bool linearizeBatch(const BatchProblem& problem,const std::vector<double>& z,BatchEvaluation& result,size_t& evaluations) {
    BatchEvaluation next;
    ++evaluations;
    if (!evaluateBatch(problem,z,next)) return false;
    const size_t n=z.size();
    std::vector<std::vector<Pair>> jacobian(n,std::vector<Pair>(problem.factors.size()));
    for (size_t j=0;j<n;++j) {
        const double h=std::cbrt(std::numeric_limits<double>::epsilon())*(1+std::abs(z[j]));
        auto lo=z,hi=z; lo[j]-=h; hi[j]+=h;
        std::vector<Pair> a,b; evaluations+=2;
        if (!problem.predict(lo,a) || !problem.predict(hi,b) || a.size()!=problem.factors.size() || b.size()!=a.size()) return false;
        for (size_t k=0;k<a.size();++k) for (size_t axis=0;axis<2;++axis) {
            const double d=(b[k][axis]-a[k][axis])/(2*h);
            if (!std::isfinite(d)) return false;
            jacobian[j][k][axis]=d;
        }
    }
    next.gradient=z; next.curvature=TrajectorySquare(n);
    for (size_t i=0;i<n;++i) next.curvature[i][i]=1;
    for (size_t k=0;k<problem.factors.size();++k) {
        if (!problem.factors[k].active) continue;
        const auto& packet=next.packets[k];
        for (size_t i=0;i<n;++i) {
            const auto& a=jacobian[i][k];
            next.gradient[i]+=a[0]*packet.gradient[0]+a[1]*packet.gradient[1];
            const Pair weighted{a[0]*packet.curvature[0][0]+a[1]*packet.curvature[1][0],
                                a[0]*packet.curvature[0][1]+a[1]*packet.curvature[1][1]};
            for (size_t j=0;j<=i;++j) {
                const auto& b=jacobian[j][k];
                next.curvature[i][j]+=weighted[0]*b[0]+weighted[1]*b[1];
            }
        }
    }
    for (size_t i=0;i<n;++i) {
        if (!std::isfinite(next.gradient[i])) return false;
        for (size_t j=0;j<=i;++j) {
            if (!std::isfinite(next.curvature[i][j])) return false;
            next.curvature[j][i]=next.curvature[i][j];
        }
    }
    result=std::move(next);
    return true;
}
struct BatchSettings {
    unsigned iterations{80}, direction_attempts{20}, backtracks{30};
    double gradient_tolerance{1e-5};
};
struct BatchFit {
    bool converged{};
    const char* reason{"not_started"};
    unsigned iterations{}, rejected_domain_trials{};
    size_t evaluations{};
    double gradient_inf{INFINITY};
    std::vector<double> mode, accepted_costs;
    BatchEvaluation at_mode;
};
// Damped Newton with an Armijo search on the ORIGINAL sum-mixture objective.
// Damping is an optimizer device only: never retained as prior information,
// used as evidence, or inverted into a reported uncertainty.
inline BatchFit fitBatch(const BatchProblem& problem,std::vector<double> initial,BatchSettings settings={}) {
    BatchFit out; out.mode=std::move(initial);
    if (!problem.valid() || !settings.iterations || !settings.direction_attempts || !settings.backtracks ||
        !std::isfinite(settings.gradient_tolerance) || settings.gradient_tolerance<=0) {out.reason="invalid_batch_contract";return out;}
    double damping=0;
    for (unsigned iteration=0;iteration<=settings.iterations;++iteration) {
        if (!linearizeBatch(problem,out.mode,out.at_mode,out.evaluations)) {out.reason="invalid_state_or_derivative_domain";return out;}
        out.iterations=iteration; out.gradient_inf=0;
        for (double g : out.at_mode.gradient) out.gradient_inf=std::max(out.gradient_inf,std::abs(g));
        if (out.accepted_costs.empty()) out.accepted_costs.push_back(out.at_mode.cost);
        if (out.gradient_inf<=settings.gradient_tolerance) {out.converged=true;out.reason="stationary_point_not_posterior";return out;}
        if (iteration==settings.iterations) break;
        bool accepted=false;
        double scale=1; for (size_t i=0;i<problem.dimension;++i) scale=std::max(scale,std::abs(out.at_mode.curvature[i][i]));
        for (unsigned attempt=0;attempt<settings.direction_attempts && !accepted;++attempt) {
            auto matrix=out.at_mode.curvature;
            for (size_t i=0;i<problem.dimension;++i) matrix[i][i]+=damping;
            std::vector<double> rhs=out.at_mode.gradient,direction;
            for (double& x : rhs) x=-x;
            if (positiveSolve(matrix,rhs,direction)) {
                double slope=0; for (size_t i=0;i<direction.size();++i) slope+=direction[i]*out.at_mode.gradient[i];
                if (std::isfinite(slope) && slope<0) {
                    double alpha=1;
                    for (unsigned backtrack=0;backtrack<settings.backtracks;++backtrack,alpha*=.5) {
                        auto trial=out.mode;
                        for (size_t i=0;i<trial.size();++i) trial[i]+=alpha*direction[i];
                        BatchEvaluation evaluated; ++out.evaluations;
                        if (!evaluateBatch(problem,trial,evaluated)) {++out.rejected_domain_trials;continue;}
                        if (evaluated.cost<=out.at_mode.cost+1e-4*alpha*slope) {
                            out.mode=std::move(trial); out.accepted_costs.push_back(evaluated.cost); accepted=true; break;
                        }
                    }
                }
            }
            if (!accepted) damping=damping==0 ? 1e-6*scale : 10*damping;
        }
        if (!accepted) {out.reason="line_search_stalled";return out;}
        damping*=.25;
    }
    out.reason="iteration_limit";
    return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood
