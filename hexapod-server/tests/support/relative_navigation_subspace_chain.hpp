#pragma once
#include "relative_navigation_measurement_subspace.hpp"
#include "relative_navigation_joint_marginal.hpp"
#include "relative_navigation_joint_annealing.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
struct SubspaceChainBudget {size_t evaluations{},basis_builds{},cached_bases{},maximum{300000};};
// Conditional chart m=Q(u,n)[z,t] has |det Q|=1. The complete (u,m)->(u,z,t)
// Jacobian is block triangular even when Q depends on u. Integrating t gives
// phi(u)phi(z)*product(local mixtures)*1_D with NO fit/evidence normalizer.
// Width is fixed for all nodes of the same record set, not a thresholded rank.
//
// Either Gibbs in the common (u,z) parameterization or an augmented shared-m
// bridge can target this law. This implementation uses the latter: draw each
// null coordinate once, then project the SAME m into every target chart.
inline bool buildSubspaceJointNodes(const std::vector<LatentTrajectory>& originals,
        const std::vector<double>& probabilities,const std::shared_ptr<SubspaceChainBudget>& budget,
        std::vector<JointMarginalNode>& nodes){
    nodes.clear();
    if(!budget||originals.size()!=probabilities.size()||originals.empty()||originals.size()>64)return false;
    struct ModelCache {
        CollapsedMotionModel model;
        explicit ModelCache(const LatentTrajectory& original):model(original){}
    };
    auto models=std::make_shared<std::vector<ModelCache>>();
    models->reserve(originals.size());
    size_t input=0,width=0,motion=0;
    std::vector<uint64_t> ids;
    for(size_t n=0;n<originals.size();++n){
        if(!(probabilities[n]>0)||!std::isfinite(probabilities[n]))return false;
        models->emplace_back(originals[n]);
        if(!models->back().model.valid())return false;
        const auto zero=models->back().model.point(std::vector<double>(models->back().model.inputDimension()),false,true);
        const auto initial=measurementSubspace(zero);if(!initial.valid)return false;
        if(!n){input=models->back().model.inputDimension();width=initial.retained_dimension;motion=initial.motion_dimension;ids=initial.packet_ids;}
        else if(models->back().model.inputDimension()!=input||initial.retained_dimension!=width||
                initial.motion_dimension!=motion||initial.packet_ids!=ids)return false;
    }
    const size_t dimension=input+width;
    if(!dimension||motion<width)return false;
    // One physical m per heat-bath: draw null t once from the source chart, then
    // project into every target chart. Independent t-per-target would not be Gibbs.
    struct Bridge {bool valid{};size_t from{};uint64_t rng_after_draw{};std::vector<double> source;std::vector<double> m;};
    auto bridge=std::make_shared<Bridge>();
    auto rechart=[models,budget,bridge,input,width,motion,ids](size_t from,size_t to,std::vector<double>& coordinates,shared_coverage::Random& random)->bool{
        if(from>=models->size()||to>=models->size()||coordinates.size()!=input+width)return false;
        if(from==to)return true;
        if(!bridge->valid||bridge->from!=from||bridge->source!=coordinates||bridge->rng_after_draw!=random.state){
            const std::vector<double> u(coordinates.begin(),coordinates.begin()+input),z(coordinates.begin()+input,coordinates.end());
            const auto point=originalJointMotionPoint((*models)[from].model,u);
            if(!point.valid||point.domain_zero)return false;
            auto basis=measurementSubspace(point.point);
            if(!basis.valid||basis.packet_ids!=ids||basis.retained_dimension!=width||basis.motion_dimension!=motion||
               point.point.log_input_density_correction!=0)return false;
            bridge->m.assign(motion,0);
            std::vector<double> null(motion-width);for(double& x:null)x=random.normal();
            for(size_t j=0;j<motion;++j){
                for(size_t k=0;k<width;++k)bridge->m[j]+=basis.rotation[j][k]*z[k];
                for(size_t k=width;k<motion;++k)bridge->m[j]+=basis.rotation[j][k]*null[k-width];
            }
            bridge->source=coordinates;bridge->from=from;bridge->rng_after_draw=random.state;bridge->valid=true;++budget->basis_builds;
        }
        const std::vector<double> u(bridge->source.begin(),bridge->source.begin()+input);
        const auto target_point=originalJointMotionPoint((*models)[to].model,u);
        if(!target_point.valid)return false;
        if(target_point.domain_zero)return true; // evaluate reports OutsideDomain
        auto target=measurementSubspace(target_point.point);
        if(!target.valid||target.packet_ids!=ids||target.retained_dimension!=width||target.motion_dimension!=motion||
           target_point.point.log_input_density_correction!=0)return false;
        for(size_t k=0;k<width;++k){long double v=0;for(size_t j=0;j<motion;++j)v+=static_cast<long double>(target.rotation[j][k])*bridge->m[j];
            coordinates[input+k]=double(v);}
        ++budget->basis_builds;return true;
    };
    for(size_t n=0;n<originals.size();++n){
        JointMarginalNode node;const auto& model=(*models)[n].model;const auto& original=originals[n];
        node.probability=probabilities[n];node.problem.dimension=dimension;node.rechart=rechart;
        for(const auto& p:model.point(std::vector<double>(input),false,true).packets)
            node.problem.factors.push_back({p.sequence,p.observed,p.camera,original.faultModel().covariance,original.faultModel().probability,true});
        node.problem.predict=[](const auto&,auto& values){values={{NAN,NAN}};return true;};
        struct Cache {bool valid{};std::vector<double> u,coordinates;MeasurementSubspace basis;MeasurementSubspaceEvaluation value;};
        auto cache=std::make_shared<Cache>();
        node.auxiliary_target=[models,n,law=original.faultModel(),ids,input,width,dimension,budget,cache](const auto& coordinates,auto& result,auto& status){
            status=BatchTargetStatus::InvalidContract;
            if(coordinates.size()!=dimension||budget->evaluations>=budget->maximum)return false;
            ++budget->evaluations;
            for(double x:coordinates)if(!std::isfinite(x)){status=BatchTargetStatus::Nonfinite;return false;}
            const std::vector<double> u(coordinates.begin(),coordinates.begin()+input),z(coordinates.begin()+input,coordinates.end());
            if(!cache->valid||cache->u!=u){++budget->basis_builds;const auto point=originalJointMotionPoint((*models)[n].model,u);
                if(!point.valid)return false;
                if(point.domain_zero){status=BatchTargetStatus::OutsideDomain;return false;}
                auto basis=measurementSubspace(point.point);
                if(!basis.valid||basis.packet_ids!=ids||basis.retained_dimension!=width||point.point.log_input_density_correction!=0)return false;
                cache->basis=std::move(basis);cache->u=u;cache->valid=true;
            }else ++budget->cached_bases;
            const auto value=evaluateMeasurementSubspace(cache->basis,law,z);if(!value.valid){status=BatchTargetStatus::Nonfinite;return false;}
            BatchEvaluation e;e.predicted=value.predictions;e.log_likelihood=value.log_likelihood;
            for(size_t i=0;i<value.predictions.size();++i){const auto& p=cache->basis.original.packets[i];
                const auto mixture=localMixture({value.predictions[i][0]-p.observed[0],value.predictions[i][1]-p.observed[1]},p.camera,law.covariance,law.probability);
                if(!mixture.valid)return false;
                e.packets.push_back(mixture);}
            e.cost=.5*dimension*std::log(2*shared_coverage::pi)-e.log_likelihood;for(double x:coordinates)e.cost+=.5*x*x;
            if(!std::isfinite(e.cost))return false;
            cache->coordinates=coordinates;cache->value=value;result=std::move(e);status=BatchTargetStatus::Valid;return true;
        };
        node.output=[cache](const auto& z,auto& mean){if(!cache->valid||cache->coordinates!=z)return false;mean=cache->value.mean;return true;};
        node.output_covariance=[cache](const auto& z,auto& covariance){if(!cache->valid||cache->coordinates!=z)return false;covariance=cache->value.covariance;return true;};
        nodes.push_back(std::move(node));
    }
    return true;
}
// Back-compat single-node helper (no cross-node rechart). Prefer buildSubspaceJointNodes.
inline JointMarginalNode subspaceJointNode(const LatentTrajectory& original,double probability,
        const std::shared_ptr<SubspaceChainBudget>& budget){
    std::vector<JointMarginalNode> nodes;
    if(!buildSubspaceJointNodes({original},{probability},budget,nodes)||nodes.size()!=1)return {};
    nodes[0].rechart=nullptr;return std::move(nodes[0]);
}
} // namespace test_local::relative_navigation::conditional_likelihood
