#pragma once
#include "relative_navigation_collapsed_motion.hpp"
#include <stop_token>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE fixed-node, fixed-FULL-fault-history solver. Original independent
// Gaussian coordinates retain all static bias, process/exposure correlations.
// A nonlinear MAP/local Gaussian is NOT a posterior-mixture/CDF substitute.
struct JointTrajectoryResidual {
    bool valid{},domain_zero{};
    std::string reason{"not_evaluated"};
    std::vector<double> value; // first dimension entries are ORIGINAL N(0,I) prior
    double log_normalizer{}; // label prior and physical camera normalization
};
class OriginalJointTrajectoryProblem {
    LatentTrajectory model_;CollapsedMotionModel collapsed_;uint64_t mask_{};std::vector<uint64_t> ids_;bool valid_{};
public:
    OriginalJointTrajectoryProblem(LatentTrajectory model,uint64_t mask):model_(std::move(model)),collapsed_(model_),mask_(mask){
        if(!model_.valid()||!model_.complete()||!collapsed_.valid())return;
        for(const auto& record:model_.records())if(record.evidence==Evidence::RawRetained)
            ids_.push_back(record.packet.sequence);
        if(ids_.size()>64||(ids_.size()<64&&(mask_>>ids_.size())))return;
        const auto& f=model_.faultModel();
        if(!f.declared||!positiveNoise(f.covariance))return;
        for(size_t at=0;at<ids_.size();++at){const double p=(mask_>>at)&1?f.probability:1-f.probability;if(!(p>0&&p<=1))return;}
        valid_=true;
    }
    bool valid()const{return valid_;}
    size_t dimension()const{return collapsed_.inputDimension()+collapsed_.motionDimension();}
    const auto& model()const{return model_;}
    const auto& packetIds()const{return ids_;}
    bool expand(const std::vector<double>& z,std::vector<double>& full)const{
        if(!valid_||z.size()!=dimension())return false;
        const size_t inputs=collapsed_.inputDimension();
        if(!collapsed_.expand(std::vector<double>(z.begin(),z.begin()+inputs),full))return false;
        for(size_t j=inputs;j<z.size();++j){if(!std::isfinite(z[j]))return false;
            for(size_t k=0;k<full.size();++k)full[k]+=z[j]*collapsed_.split().motion[j-inputs][k];}
        return true;
    }
    bool faultFor(uint64_t sequence,bool& fault)const{
        const auto at=std::find(ids_.begin(),ids_.end(),sequence);if(at==ids_.end())return false;
        fault=(mask_>>size_t(at-ids_.begin()))&1;return true;
    }
    JointTrajectoryResidual evaluate(const std::vector<double>& z)const{
        JointTrajectoryResidual out;
        if(!valid_||z.size()!=dimension()){out.reason="invalid_original_joint_problem";return out;}
        for(double x:z)if(!std::isfinite(x)){out.reason="nonfinite_joint_innovation";return out;}
        const size_t inputs=collapsed_.inputDimension();
        const auto point=collapsed_.point(std::vector<double>(z.begin(),z.begin()+inputs),false,true);
        if(!point.valid){
            LatentTrajectory::Evaluation path;LatentTrajectory::Failure failure;std::vector<double> full;
            if(!expand(z,full)){out.reason="invalid_original_joint_coordinates";return out;}
            model_.evaluate(full,path,false,&failure);
            out.reason=failure.reason;
            out.domain_zero=out.reason=="initial_input_out_of_domain"||out.reason=="predicted_input_out_of_domain"||out.reason=="exposure_projection_out_of_domain";
            return out;
        }
        out.value=z;size_t raw=0;
        for(const auto& packet:point.packets){
            const bool fault=(mask_>>raw++)&1;
            const auto& f=model_.faultModel();const auto& r=fault?f.covariance:packet.camera;
            if(!positiveNoise(r)){out.reason="invalid_joint_camera_noise";return out;}
            const double l00=std::sqrt(r[0][0]),l10=r[1][0]/l00,l11=std::sqrt(r[1][1]-l10*l10);
            Pair predicted=packet.offset;
            for(size_t a=0;a<2;++a)for(size_t j=inputs;j<z.size();++j)predicted[a]+=packet.h[a][j-inputs]*z[j];
            const double a=(packet.observed[0]-predicted[0])/l00;
            const double b=(packet.observed[1]-predicted[1]-l10*a)/l11;
            out.value.push_back(a);out.value.push_back(b);
            out.log_normalizer+=std::log(fault?f.probability:1-f.probability)-std::log(2*std::acos(-1.))-std::log(l00)-std::log(l11);
        }
        for(double x:out.value)if(!std::isfinite(x)){out.reason="nonfinite_joint_residual";return out;}
        out.valid=std::isfinite(out.log_normalizer);out.reason="original_prior_and_each_camera_factor_once";return out;
    }
    bool analyticJacobian(const std::vector<double>& z,const JointTrajectoryResidual& residual,
            std::vector<double>& jacobian,std::vector<bool>& known)const{
        const size_t n=dimension(),inputs=collapsed_.inputDimension();
        if(z.size()!=n||jacobian.size()!=residual.value.size()*n||known.size()!=n)return false;
        const auto point=collapsed_.point(std::vector<double>(z.begin(),z.begin()+inputs),false,true);
        if(!point.valid)return false;
        for(size_t at=0;at<point.packets.size();++at){
            const auto& p=point.packets[at];const auto& r=(mask_>>at)&1?model_.faultModel().covariance:p.camera;
            const double l00=std::sqrt(r[0][0]),l10=r[1][0]/l00,l11=std::sqrt(r[1][1]-l10*l10);
            for(size_t j=inputs;j<n;++j){
                const double a=-p.h[0][j-inputs]/l00;
                jacobian[(n+2*at)*n+j]=a;
                jacobian[(n+2*at+1)*n+j]=(-p.h[1][j-inputs]-l10*a)/l11;
                known[j]=true;
            }
        }
        if(point.packets.empty())for(size_t j=inputs;j<n;++j)known[j]=true;
        return true;
    }
};
struct JointTrajectorySolverSettings {
    unsigned maximum_iterations{24},maximum_trials{10};
    // Five-point stencil: epsilon^(1/5) balances cancellation/truncation.
    // This is derivative precision, not an inference/noise/gate parameter.
    double initial_damping{1e-3},gradient_tolerance{1e-8},difference_step{std::pow(std::numeric_limits<double>::epsilon(),.2)};
};
struct JointTrajectorySolve {
    bool valid{},converged{},original_noise_unchanged{true};
    bool posterior_mixture_qualified{},confidence_qualified{},control_qualified{};
    std::string reason{"not_run"};std::vector<double> innovation,accepted_objectives;
    TrajectorySquare local_covariance;
    double gradient_max{},log_local_gaussian_evidence{};
    size_t evaluations{},linearizations{},accepted_steps{},rejected_steps{};
};
// Strict SPD solve. Identity prior makes the normal matrix SPD in original
// coordinates, even when the PHYSICAL covariance is rank deficient. No ridge
// repairs to a physical prior, and no inverse of a singular physical Q.
struct JointTrajectoryCholesky {
    size_t n{};std::vector<double> lower;double logdet{};bool valid{};
    explicit JointTrajectoryCholesky(const TrajectorySquare& matrix):n(matrix.n),lower(n*n){
        if(!n||matrix.values.size()!=n*n)return;
        for(size_t i=0;i<n;++i)for(size_t j=0;j<=i;++j){
            double x=matrix[i][j];for(size_t k=0;k<j;++k)x-=lower[i*n+k]*lower[j*n+k];
            if(!std::isfinite(x))return;
            if(i==j){if(!(x>0))return;lower[i*n+j]=std::sqrt(x);logdet+=std::log(x);}
            else lower[i*n+j]=x/lower[j*n+j];
        }valid=true;
    }
    bool solve(const std::vector<double>& b,std::vector<double>& x)const{
        if(!valid||b.size()!=n)return false;
        x=b;
        for(size_t i=0;i<n;++i){for(size_t j=0;j<i;++j)x[i]-=lower[i*n+j]*x[j];x[i]/=lower[i*n+i];}
        for(size_t i=n;i--;){for(size_t j=i+1;j<n;++j)x[i]-=lower[j*n+i]*x[j];x[i]/=lower[i*n+i];}
        return std::all_of(x.begin(),x.end(),[](double a){return std::isfinite(a);});
    }
};
template<class Problem>
JointTrajectorySolve solveOriginalJointTrajectory(const Problem& problem,std::vector<double> z,
        JointTrajectorySolverSettings settings={},std::stop_token stop={}){
    JointTrajectorySolve out;const size_t n=problem.dimension();
    if(!problem.valid()||!n||n>512||z.size()!=n||!settings.maximum_iterations||settings.maximum_iterations>64||
       !settings.maximum_trials||settings.maximum_trials>16||!std::isfinite(settings.initial_damping)||settings.initial_damping<0||
       !std::isfinite(settings.gradient_tolerance)||settings.gradient_tolerance<=0||
       !std::isfinite(settings.difference_step)||settings.difference_step<=0){out.reason="invalid_joint_solver_contract";return out;}
    if(stop.stop_requested()){out.reason="joint_solver_cancelled";return out;}
    const auto evaluate=[&](const auto& value){++out.evaluations;return problem.evaluate(value);};
    const auto objective=[](const auto& r){double v=0;for(double x:r.value)v+=.5*x*x;return v;};
    auto current=evaluate(z);if(!current.valid){out.reason=current.reason;return out;}
    if(!std::isfinite(current.log_normalizer)){out.reason="nonfinite_joint_normalizer";return out;}
    if(current.value.size()<n||current.value.size()>640){out.reason="joint_residual_capacity";return out;}
    double cost=objective(current),damping=settings.initial_damping;
    if(!std::isfinite(cost)){out.reason="nonfinite_joint_objective";return out;}
    out.accepted_objectives.push_back(cost);
    for(unsigned iteration=0;iteration<=settings.maximum_iterations;++iteration){
        if(stop.stop_requested()){out.reason="joint_solver_cancelled";return out;}
        ++out.linearizations;const size_t m=current.value.size();std::vector<double> jacobian(m*n);
        // Exact original-prior Jacobian, not numerical differentiation of I.
        for(size_t i=0;i<n;++i){if(current.value[i]!=z[i]){out.reason="joint_prior_not_original_standard_normal";return out;}jacobian[i*n+i]=1;}
        std::vector<bool> known(n,false);
        if constexpr(requires{problem.analyticJacobian(z,current,jacobian,known);}){
            if(!problem.analyticJacobian(z,current,jacobian,known)){out.reason="joint_analytic_jacobian_failed";return out;}
        }
        for(size_t j=0;j<n;++j){
            if(known[j])continue;
            if(stop.stop_requested()){out.reason="joint_solver_cancelled";return out;}
            const double h=settings.difference_step*(1+std::abs(z[j]));auto lo=z,hi=z;lo[j]-=h;hi[j]+=h;
            const auto a=evaluate(lo),b=evaluate(hi);
            if((!a.valid&&!a.domain_zero)||(!b.valid&&!b.domain_zero)){out.reason="joint_jacobian_numerical_failure";return out;}
            if((!a.valid&&!b.valid)||(a.valid&&a.value.size()!=m)||(b.valid&&b.value.size()!=m)){out.reason="joint_jacobian_domain_or_dimensions";return out;}
            lo[j]=z[j]-2*h;hi[j]=z[j]+2*h;const auto aa=evaluate(lo),bb=evaluate(hi);
            if((!aa.valid&&!aa.domain_zero)||(!bb.valid&&!bb.domain_zero)||
               (aa.valid&&aa.value.size()!=m)||(bb.valid&&bb.value.size()!=m)){
                out.reason="joint_jacobian_numerical_failure";return out;
            }
            for(size_t i=n;i<m;++i){
                if(a.valid&&b.valid&&aa.valid&&bb.valid)
                    jacobian[i*n+j]=double((static_cast<long double>(aa.value[i])-8.L*a.value[i]+8.L*b.value[i]-bb.value[i])/(12*h));
                else jacobian[i*n+j]=a.valid&&b.valid?(b.value[i]-a.value[i])/(2*h):
                    a.valid?(current.value[i]-a.value[i])/h:(b.value[i]-current.value[i])/h;
            }
        }
        TrajectorySquare hessian(n);std::vector<double> gradient(n);
        for(size_t j=0;j<n;++j){
            long double g=0;for(size_t i=0;i<m;++i)g+=static_cast<long double>(jacobian[i*n+j])*current.value[i];gradient[j]=double(g);
            for(size_t k=0;k<=j;++k){long double x=0;for(size_t i=0;i<m;++i)x+=static_cast<long double>(jacobian[i*n+j])*jacobian[i*n+k];hessian[j][k]=hessian[k][j]=double(x);}
        }
        out.gradient_max=0;for(double x:gradient){if(!std::isfinite(x)){out.reason="nonfinite_joint_gradient";return out;}out.gradient_max=std::max(out.gradient_max,std::abs(x));}
        if(out.gradient_max<=settings.gradient_tolerance){
            const JointTrajectoryCholesky original(hessian);if(!original.valid){out.reason="invalid_joint_original_precision";return out;}
            out.local_covariance=TrajectorySquare(n);
            for(size_t j=0;j<n;++j){std::vector<double> e(n),column;e[j]=1;if(!original.solve(e,column)){out.reason="invalid_joint_local_covariance";return out;}
                for(size_t i=0;i<n;++i)out.local_covariance[i][j]=column[i];}
            if(!detail::covariancePsd(out.local_covariance,n)){out.reason="invalid_joint_local_covariance";return out;}
            out.innovation=z;out.log_local_gaussian_evidence=current.log_normalizer-cost-.5*original.logdet;
            out.valid=out.converged=std::isfinite(out.log_local_gaussian_evidence);
            out.reason="fixed_branch_joint_MAP_local_Gaussian_NOT_mixture_or_CDF";return out;
        }
        if(iteration==settings.maximum_iterations){out.reason="joint_solver_iteration_limit";return out;}
        bool accepted=false;
        for(unsigned trial=0;trial<settings.maximum_trials;++trial){
            if(stop.stop_requested()){out.reason="joint_solver_cancelled";return out;}
            // LM step penalty on ORIGINAL coordinates; physical R unchanged.
            auto damped=hessian;for(size_t i=0;i<n;++i)damped[i][i]+=damping*std::max(1.,hessian[i][i]);
            const JointTrajectoryCholesky factor(damped);std::vector<double> rhs=gradient,delta;
            for(double& x:rhs)x=-x;
            if(!factor.solve(rhs,delta)){out.reason="invalid_joint_damped_precision";return out;}
            auto proposal=z;for(size_t i=0;i<n;++i)proposal[i]+=delta[i];
            auto next=evaluate(proposal);
            if(!next.valid&&!next.domain_zero){out.reason="joint_trial_numerical_failure";return out;}
            const double next_cost=next.valid&&next.value.size()==m?objective(next):INFINITY;
            if(std::isfinite(next_cost)&&next_cost<cost){
                z=std::move(proposal);current=std::move(next);cost=next_cost;out.accepted_objectives.push_back(cost);
                ++out.accepted_steps;damping/=3;accepted=true;break;
            }
            ++out.rejected_steps;damping=damping==0?1e-3:damping*10;
            if(!std::isfinite(damping)){out.reason="joint_damping_overflow";return out;}
        }
        if(!accepted){out.reason="joint_step_not_decreasing_original_objective";return out;}
    }
    out.reason="joint_solver_unreachable";return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood
