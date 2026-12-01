#pragma once
#include "relative_navigation_conditional_trajectory.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE finite persistent-input hypothesis bank. Conditional on each joint
// input-error node, reuse the existing bounded approximate trajectory. No iid
// redraw of shared geometry/gyro errors, no covariance inflation or node pruning.
// This is NOT continuous-input marginalization or a physical confidence model.
struct SharedInputScenario {
    uint64_t id{};double weight{};
    // Nominal-minus-true gyro xyz [rad/s], height [m], roll/pitch [rad].
    std::array<double,6> error{};
    // Conditional prior permits correlation of input errors with flow bias/gain
    // and initial velocity; it is NOT silently factored into independent priors.
    std::vector<Node> conditional_prior;
};
struct SharedTrajectoryPart {
    double weight{};std::array<double,15> mean{};
    std::array<std::array<double,15>,15> covariance{};
    bool operator==(const SharedTrajectoryPart&)const=default;
};
struct SharedTrajectoryPosterior {
    bool computed{},confidence_qualified{},control_qualified{},approximate_uncertified{true};
    std::string reason{"declared_joint_input_prior_required"};
    // [p xy, v xy, flow bias xy, relative yaw, input error(6), flow gain xy].
    std::array<double,15> mean{};std::array<std::array<double,15>,15> covariance{};
    std::vector<uint64_t> scenario_ids;std::vector<double> scenario_probability;
    uint64_t last_raw_us{};size_t conditional_components{};
    // Offline distribution audit, not a Gaussian confidence claim from moments.
    // Finite-bank coordinates >=6 have zero within-node variance. Continuous
    // prototypes can populate those covariance blocks without inventing atoms.
    std::vector<SharedTrajectoryPart> parts;
    double cdf(size_t coordinate,double value,bool inclusive=true)const{
        if(!computed||parts.empty()||coordinate>=15||std::isnan(value))return NAN;
        double result=0,mass=0;
        for(const auto& c:parts){const double variance=c.covariance[coordinate][coordinate];
            const double f=variance>0?.5*std::erfc((c.mean[coordinate]-value)/std::sqrt(2*variance)):
                (value>c.mean[coordinate]||(inclusive&&value==c.mean[coordinate])?1.:0.);
            result+=c.weight*f;mass+=c.weight;}
        return mass>0?result/mass:NAN;
    }
    double quantile(size_t coordinate,double probability)const{
        if(!computed||parts.empty()||coordinate>=15||!std::isfinite(probability)||probability<=0||probability>=1)return NAN;
        double lo=INFINITY,hi=-INFINITY;
        for(const auto& c:parts){const double radius=12*std::sqrt(c.covariance[coordinate][coordinate]);
            lo=std::min(lo,c.mean[coordinate]-radius);hi=std::max(hi,c.mean[coordinate]+radius);}
        if(cdf(coordinate,lo)>=probability&&cdf(coordinate,lo,false)<=probability)return lo;
        if(cdf(coordinate,lo)>probability||cdf(coordinate,hi)<probability)return NAN;
        for(unsigned i=0;i<64;++i){const double mid=lo+.5*(hi-lo);if(cdf(coordinate,mid)<probability)lo=mid;else hi=mid;}
        return hi;
    }
};
class SharedTrajectoryBank {
    TrajectorySettings settings_;std::vector<SharedInputScenario> prior_;std::vector<ConditionalTrajectory> models_;
    bool valid_{},started_{};std::string failure_{"declared_joint_input_prior_required"};
    static ExposureKnot corrected(ExposureKnot k,const SharedInputScenario& s){
        k.body_gyro.x-=s.error[0];k.body_gyro.y-=s.error[1];k.body_gyro.z-=s.error[2];k.height_m-=s.error[3];k.roll-=s.error[4];k.pitch-=s.error[5];return k;
    }
    bool failed(const char* reason){valid_=false;failure_=reason;return false;}
public:
    explicit SharedTrajectoryBank(TrajectorySettings settings):settings_(settings){}
    bool start(const ExposureKnot& initial,std::vector<SharedInputScenario> prior,bool persistent_joint_model_declared){
        if(started_)return failed("independent_joint_reacquisition_required");
        if(!persistent_joint_model_declared||!settings_.approximate_fixed_lag||prior.empty()||prior.size()>9)return failed("declared_joint_input_prior_required");
        std::sort(prior.begin(),prior.end(),[](const auto& a,const auto& b){return a.id<b.id;});double mass=0;
        std::vector<ConditionalTrajectory> next;
        for(size_t i=0;i<prior.size();++i){const auto& node=prior[i];
            if(!node.id||(i&&node.id==prior[i-1].id)||!std::isfinite(node.weight)||node.weight<=0||node.conditional_prior.empty()||node.conditional_prior.size()>9)return failed("invalid_joint_input_prior");
            for(double value:node.error)if(!std::isfinite(value))return failed("invalid_joint_input_prior");
            mass+=node.weight;next.emplace_back(settings_);if(!next.back().start(corrected(initial,node),node.conditional_prior))return failed("invalid_conditional_shared_model");}
        if(!std::isfinite(mass)||std::abs(mass-1)>1e-12)return failed("unnormalized_joint_input_prior");
        models_=std::move(next);prior_=std::move(prior);started_=valid_=true;failure_.clear();return true;
    }
    bool beginWindow(const CapturePlan& p){if(!valid_)return false;for(auto& m:models_)if(!m.beginWindow(p))return failed("shared_capture_rejected");return true;}
    bool predict(const ExposureKnot& k){if(!valid_)return false;for(size_t i=0;i<models_.size();++i)if(!models_[i].predict(corrected(k,prior_[i])))return failed("shared_prediction_rejected");return true;}
    bool update(const TrajectoryRecord& r,uint64_t host){if(!valid_)return false;for(auto& m:models_)if(!m.update(r,host))return failed("shared_likelihood_rejected");return true;}
    SharedTrajectoryPosterior posterior(uint64_t host)const{
        SharedTrajectoryPosterior out;if(!valid_){out.reason=failure_;return out;}
        std::vector<double> log_weights;double maximum=-INFINITY;
        for(size_t i=0;i<models_.size();++i){const auto p=models_[i].posterior(host);if(!p.computed){out.reason=p.reason;return out;}
            const double value=std::log(prior_[i].weight)+models_[i].audit().log_evidence;
            if(!std::isfinite(value)){out.reason="invalid_shared_evidence";return out;}log_weights.push_back(value);maximum=std::max(maximum,value);out.last_raw_us=p.last_acquisition_us;}
        double sum=0;for(double w:log_weights)sum+=std::exp(w-maximum);const double normalizer=maximum+std::log(sum);
        if(!std::isfinite(normalizer)){out.reason="invalid_shared_normalizer";return out;}
        struct Part {double weight{};std::array<double,15> mean{};const TrajectoryComponent* gaussian{};};std::vector<Part> parts;
        for(size_t i=0;i<models_.size();++i){const auto& state=models_[i].audit();out.scenario_ids.push_back(prior_[i].id);out.scenario_probability.push_back(std::exp(log_weights[i]-normalizer));
            for(const auto& c:state.components){Part part;part.weight=std::exp(log_weights[i]-normalizer+c.log_weight);part.gaussian=&c;
                for(size_t j=0;j<6;++j)part.mean[j]=c.mean[c.mean.size()-6+j];
                part.mean[6]=state.knots.back().yaw;
                for(size_t j=0;j<6;++j)part.mean[7+j]=prior_[i].error[j];
                part.mean[13]=c.gain[0];part.mean[14]=c.gain[1];
                for(size_t j=0;j<15;++j)out.mean[j]+=part.weight*part.mean[j];
                parts.push_back(part);}}
        for(const auto& part:parts)for(size_t i=0;i<15;++i)for(size_t j=0;j<15;++j){const auto& c=*part.gaussian;
            const double within=i<6&&j<6?c.covariance[c.mean.size()-6+i][c.mean.size()-6+j]:0;
            out.covariance[i][j]+=part.weight*(within+(part.mean[i]-out.mean[i])*(part.mean[j]-out.mean[j]));}
        if(!detail::covariancePsd(out.covariance,15)){out={};out.reason="invalid_shared_mixture_covariance";return out;}
        for(double value:out.mean)if(!std::isfinite(value)){out={};out.reason="invalid_shared_mixture_mean";return out;}
        out.parts.reserve(parts.size());
        for(const auto& part:parts){SharedTrajectoryPart audit;audit.weight=part.weight;audit.mean=part.mean;const auto& c=*part.gaussian;
            for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)audit.covariance[i][j]=c.covariance[c.mean.size()-6+i][c.mean.size()-6+j];
            out.parts.push_back(audit);}
        out.conditional_components=parts.size();out.computed=true;out.reason="test_only_finite_persistent_shared_input_bank";return out;
    }
};
} // namespace test_local::relative_navigation::conditional_likelihood
