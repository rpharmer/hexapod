#pragma once
#include "relative_navigation_collapsed_integral.hpp"
#include "relative_navigation_joint_trajectory_solver.hpp"
#include "relative_navigation_joint_annealing.hpp"
#include <chrono>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE proposal only. Marginal covariance is the principal block of H^-1,
// NOT (H_uu)^-1, which would condition on fitted motion and lose uncertainty.
inline CollapsedInputProposal jointInputMarginal(const JointTrajectorySolve& fit,size_t rank){
    CollapsedInputProposal p;
    if(!fit.valid||!fit.converged||rank>fit.innovation.size()||
       fit.local_covariance.n!=fit.innovation.size())return p;
    p.mean.assign(fit.innovation.begin(),fit.innovation.begin()+rank);p.lower=TrajectorySquare(rank);
    for(size_t i=0;i<rank;++i){if(!std::isfinite(p.mean[i]))return p;
        for(size_t j=0;j<=i;++j){double x=fit.local_covariance[i][j];
            for(size_t k=0;k<j;++k)x-=p.lower[i][k]*p.lower[j][k];
            if(!std::isfinite(x))return p;
            if(i==j){if(x<=0)return p;p.lower[i][j]=std::sqrt(x);p.logdet+=std::log(x);}
            else p.lower[i][j]=x/p.lower[j][j];}}
    p.valid=true;return p;
}
inline CollapsedInputProposal originalInputGaussian(size_t rank){
    CollapsedInputProposal p;p.mean.resize(rank);p.lower=TrajectorySquare(rank);
    for(size_t i=0;i<rank;++i)p.lower[i][i]=1;
    p.valid=true;return p;
}
struct JointProposalFitAudit {uint64_t mask{};bool fitted{};std::string reason;size_t evaluations{};double gradient{};};
struct JointProposalHistoryBank {
    bool valid{true};std::vector<uint64_t> ids,masks{0};size_t nodes{};
    bool add(const std::vector<uint64_t>& raw_ids,uint64_t mode){
        if(!valid||raw_ids.size()>64||(raw_ids.size()<64&&(mode>>raw_ids.size())))return valid=false;
        for(size_t i=0;i<raw_ids.size();++i)if(!raw_ids[i]||(i&&raw_ids[i]<=raw_ids[i-1]))return valid=false;
        if(nodes&&ids!=raw_ids)return valid=false;
        ids=raw_ids;++nodes;masks.push_back(mode);std::sort(masks.begin(),masks.end());
        masks.erase(std::unique(masks.begin(),masks.end()),masks.end());return true;
    }
};
struct JointInputMixture {
    bool valid{};std::vector<CollapsedInputProposal> components;
    std::vector<uint64_t> masks,ids;std::vector<JointProposalFitAudit> fits;
    double logDensity(const std::vector<double>& u,const std::vector<unsigned>* allocation=nullptr)const{
        if(!valid||components.empty())return NAN;
        if(allocation){
            if(allocation->size()!=2*components.size())return NAN;
            const unsigned total=std::accumulate(allocation->begin(),allocation->end(),0U);if(!total)return NAN;
            double sum=-INFINITY;
            for(size_t i=0;i<allocation->size();++i)if((*allocation)[i]){const auto& p=components[i/2];
                if(!p.valid||p.mean.size()!=u.size())return NAN;
                const double log=i%2?LatentProposal::studentLog(u.size(),p.quadratic(u),p.logdet):p.gaussianLog(u);
                sum=LatentTrajectory::logAdd(sum,log+std::log(double((*allocation)[i])/total));}
            return sum;
        }
        double sum=-INFINITY;
        for(const auto& p:components){if(!p.valid||p.mean.size()!=u.size())return NAN;
            sum=LatentTrajectory::logAdd(sum,p.gaussianLog(u));
            sum=LatentTrajectory::logAdd(sum,LatentProposal::studentLog(u.size(),p.quadratic(u),p.logdet));}
        return sum-std::log(2*components.size());
    }
    template<class Random>std::vector<double> sample(Random& random,size_t* component=nullptr,size_t fixed=SIZE_MAX)const{
        if(!valid||components.empty())return {};
        const size_t at=fixed==SIZE_MAX?std::min(2*components.size()-1,size_t(random.uniform()*(2*components.size()))):fixed;
        if(at>=2*components.size())return {};
        if(component)*component=at;
        const auto& p=components[at/2];auto u=p.sample(random,false);
        if(at%2){const double scale=1/std::sqrt(-std::log(std::ldexp(double(random.bits()>>12)+.5,-52)));
            for(size_t j=0;j<u.size();++j)u[j]=p.mean[j]+scale*(u[j]-p.mean[j]);}
        return u;
    }
};
inline JointInputMixture prepareJointInputMixture(const CollapsedMotionModel& model,std::stop_token stop={},
        const JointProposalHistoryBank* pooled=nullptr){
    JointInputMixture out;if(!model.valid()||stop.stop_requested())return out;
    const auto zero=model.point(std::vector<double>(model.inputDimension()),false,true);
    if(!zero.valid)return out;
    const auto mode=fitFaultLabelProposal(zero,model.model().faultModel());if(!mode.valid)return out;
    out.masks={0};if(mode.mode)out.masks.push_back(mode.mode);
    for(const auto& p:zero.packets)out.ids.push_back(p.sequence);
    if(pooled){if(!pooled->valid||pooled->ids!=out.ids||!pooled->nodes||pooled->masks.empty())return out;
        out.masks=pooled->masks;}
    out.components.push_back(originalInputGaussian(model.inputDimension()));
    for(uint64_t mask:out.masks){
        if(stop.stop_requested())return out;
        const OriginalJointTrajectoryProblem problem(model.model(),mask);
        const auto fit=solveOriginalJointTrajectory(problem,std::vector<double>(problem.dimension()),{},stop);
        if(stop.stop_requested())return out;
        auto p=jointInputMarginal(fit,model.inputDimension());
        out.fits.push_back({mask,p.valid,fit.reason,fit.evaluations,fit.gradient_max});
        // Failure changes efficiency only: retain that component's mass as an
        // original-prior proposal. Never export a nonconverged fit or prune.
        if(!p.valid)p=originalInputGaussian(model.inputDimension());
        out.components.push_back(std::move(p));
    }
    out.valid=true;return out;
}
struct JointProposalIntegral {
    CollapsedPosterior posterior;std::vector<std::vector<JointProposalFitAudit>> fits;
    std::vector<size_t> domain_zeros;size_t conditional_states{};
    struct Group {size_t node{},input_component{},first{},count{};uint64_t sampled_mask{};};
    std::vector<Group> groups;std::vector<std::vector<unsigned>> allocations;
    size_t reserved_conditional_states{};bool stratified{},antithetic{},correlated_net{},node_marginalized{};
    double preparation_seconds{},integration_seconds{},summary_seconds{};
};
inline std::vector<unsigned> jointProposalAllocation(size_t components,unsigned draws){
    if(!components||components>draws/2)return {};
    std::vector<unsigned> allocation(components,draws/components);
    for(size_t i=0;i<draws%components;++i)++allocation[i];
    return allocation;
}
inline std::vector<double> reflectJointProposalInput(const CollapsedInputProposal& proposal,const std::vector<double>& input){
    if(!proposal.valid||proposal.mean.size()!=input.size())return {};
    auto reflected=input;for(size_t j=0;j<input.size();++j)reflected[j]=2*proposal.mean[j]-input[j];
    return reflected;
}
struct JointFaultBundle {bool valid{};std::string reason;std::vector<CollapsedGaussian> components;double log_complement_probability{};};
inline JointFaultBundle marginalizeJointProposalBlock(const CollapsedMotionPoint& point,const FaultModel& law,
        const StructuredFaultProposal& proposal,const SampledMotionPath& sample,unsigned stage){
    JointFaultBundle out;if(!sample.valid||!proposal.valid){out.reason="invalid_fault_bundle_proposal";return out;}
    const auto blocks=canonicalFaultBlocks(point,4,stage);
    const std::vector<size_t> indices=blocks.empty()?std::vector<size_t>{}:blocks.front();
    uint64_t bits=0;for(size_t i:indices)bits|=uint64_t(1)<<i;
    std::vector<uint64_t> masks;double margin=-INFINITY;
    for(unsigned labels=0;labels<(1U<<indices.size());++labels){uint64_t mask=sample.component.fault_mask&~bits;
        for(size_t i=0;i<indices.size();++i)if((labels>>i)&1)mask|=uint64_t(1)<<indices[i];
        const double log=proposal.logDensity(point,law,mask);
        if(std::isnan(log)||log==INFINITY){out.reason="invalid_full_fault_proposal_density";return out;}
        margin=LatentTrajectory::logAdd(margin,log);masks.push_back(mask);}
    if(!std::isfinite(margin)){out.reason="zero_fault_complement_probability";return out;}
    out.log_complement_probability=margin;
    for(uint64_t mask:masks){const double prior=proposal.prior.priorLog(mask);
        if(prior==-INFINITY)continue; // exactly zero original probability, not pruning
        CollapsedGaussian c;
        if(mask==sample.component.fault_mask){c=sample.component;c.log_weight+=sample.log_proposal_probability-margin;}
        else {MotionBranch state{point.joint_mean,point.joint_covariance,0,mask};
            for(size_t at=0;at<point.packets.size();++at){MotionBranch next;
                if(!conditionMotionPacket(point,state,at,(mask>>at)&1?law.covariance:point.packets[at].camera,next)){
                    out.reason="fault_bundle_original_conditioning_failed";return out;}
                state=std::move(next);}
            state.log_weight+=prior-margin;
            if(!extractMotionGaussian(point,state,c)){out.reason="fault_bundle_invalid_motion";return out;}}
        if(!std::isfinite(c.log_weight)){out.reason="fault_bundle_nonfinite_weight";return out;}
        out.components.push_back(std::move(c));}
    out.valid=!out.components.empty();out.reason="full_proposal_complement_marginal_no_block_size_divisor";return out;
}
struct JointFunctionalAudit {
    struct Component {size_t node{},component{},groups{};double mass{},variance{};};
    struct History {uint64_t mask{};double mass{},signed_variance{};};
    bool valid{},standard_error_available{true};double mean{},standard_error{},influence_scatter{};
    std::vector<Component> inputs;std::vector<History> histories;
};
// Delta-method integration diagnostic ONLY, not an error/coverage bound.
// Exact block descendants share one parent. Center within actual independent
// node/component strata, never treat descendants or unlike strata as IID.
template<class Function>JointFunctionalAudit auditJointFunctional(const JointProposalIntegral& result,Function function){
    JointFunctionalAudit out;const auto& p=result.posterior;
    if(!p.computed||result.groups.empty())return out;
    using Key=std::pair<size_t,size_t>;
    std::map<Key,std::pair<size_t,double>> centers;
    std::vector<double> weights(result.groups.size()),values(result.groups.size());
    for(size_t g=0;g<result.groups.size();++g){const auto& group=result.groups[g];
        if(group.first+group.count>p.components.size())return out;
        for(size_t j=group.first;j<group.first+group.count;++j){const auto& c=p.components[j];const double v=function(c.component);
            if(!std::isfinite(v))return out;
            weights[g]+=c.weight;values[g]+=c.weight*v;}
        out.mean+=values[g];}
    for(size_t g=0;g<result.groups.size();++g){const auto& group=result.groups[g];
        auto& center=centers[{group.node,result.stratified?group.input_component:SIZE_MAX}];
        ++center.first;center.second+=values[g]-out.mean*weights[g];}
    std::map<Key,JointFunctionalAudit::Component> components;std::map<uint64_t,JointFunctionalAudit::History> histories;
    double variance=0;
    for(size_t g=0;g<result.groups.size();++g){const auto& group=result.groups[g];
        const auto center=centers.at({group.node,result.stratified?group.input_component:SIZE_MAX});
        if(center.first<2)return out;
        const double influence=values[g]-out.mean*weights[g],centered=influence-center.second/center.first;
        const double correction=double(center.first)/(center.first-1),v=correction*centered*centered;
        variance+=v;auto& input=components[{group.node,group.input_component}];
        input.node=group.node;input.component=group.input_component;++input.groups;input.mass+=weights[g];input.variance+=v;
        for(size_t j=group.first;j<group.first+group.count;++j){const auto& c=p.components[j];auto& history=histories[c.component.fault_mask];
            history.mask=c.component.fault_mask;history.mass+=c.weight;
            // Signed, additive covariance contribution; not a standalone
            // history variance. Sum over histories equals total variance.
            history.signed_variance+=correction*c.weight*(function(c.component)-out.mean)*centered;}}
    for(const auto& [key,value]:components){(void)key;out.inputs.push_back(value);}
    for(const auto& [key,value]:histories){(void)key;out.histories.push_back(value);}
    out.influence_scatter=std::sqrt(variance);out.standard_error_available=!result.correlated_net;
    out.standard_error=out.standard_error_available?out.influence_scatter:NAN;
    out.valid=std::isfinite(out.mean)&&std::isfinite(out.influence_scatter);return out;
}
inline void finishJointProposal(JointProposalIntegral& out,std::vector<CollapsedGaussian> samples,
        size_t evidence_divisor,unsigned legacy_draws=0){
    auto& p=out.posterior;double maximum=-INFINITY;
    for(const auto& c:samples)maximum=std::max(maximum,c.log_weight);
    if(!std::isfinite(maximum)){p.reason="joint_proposal_zero_mass_not_redrawn";return;}
    const size_t nodes=out.domain_zeros.size();
    long double mass=0;std::vector<long double> node_mass(nodes);
    for(auto& c:samples){const double w=std::exp(c.log_weight-maximum);mass+=w;
        node_mass[c.node]+=w;p.components.push_back({std::move(c),w,{}});}
    if(!(mass>0)||!std::isfinite(mass)||!evidence_divisor){p.reason="joint_proposal_invalid_mass";return;}
    for(auto& c:p.components){c.weight/=double(mass);
        for(size_t a=0;a<15;++a)p.mean[a]+=c.weight*c.component.mean[a];
        for(size_t a=0;a<6;++a){c.deviation[a]=std::sqrt(c.component.covariance[a][a]);
            p.within_motion_variance[a]+=c.weight*c.component.covariance[a][a];}}
    for(const auto& c:p.components)for(size_t a=0;a<15;++a){
        p.distributions[a].push_back({c.component.mean[a],c.weight});
        for(size_t b=0;b<15;++b)p.covariance[a][b]+=c.weight*((a<6&&b<6?c.component.covariance[a][b]:0)+
            (c.component.mean[a]-p.mean[a])*(c.component.mean[b]-p.mean[b]));}
    for(auto& d:p.distributions){std::sort(d.begin(),d.end());double sum=0;for(auto& v:d){sum+=v.second;v.second=sum;}}
    long double group_squares=0;std::vector<long double> node_square(nodes);
    for(const auto& group:out.groups){long double w=0;std::vector<long double> target_mass(nodes);
        for(size_t j=group.first;j<group.first+group.count;++j){const auto& c=p.components[j];
            w+=c.weight;target_mass[c.component.node]+=c.weight;}
        group_squares+=w*w;for(size_t n=0;n<nodes;++n)node_square[n]+=target_mass[n]*target_mass[n];
        p.maximum_weight=std::max(p.maximum_weight,double(w));}
    for(size_t n=0;n<nodes;++n){p.node_probability.push_back(double(node_mass[n]/mass));
        p.node_ess.push_back(node_square[n]>0?double(std::pow(node_mass[n]/mass,2)/node_square[n]):0);}
    p.log_evidence=maximum+std::log(double(mass)/evidence_divisor);p.ess=double(1/group_squares);
    if((!out.stratified&&!collapsedMomentErrors(p,nodes,legacy_draws))||!detail::covariancePsd(p.covariance,15)){
        p.reason="joint_proposal_invalid_moments";return;}
    p.computed=true;
    if(out.stratified){for(auto& row:p.covariance_se_diagnostic)row.fill(NAN);
        for(size_t a=0;a<15;++a){const auto audit=auditJointFunctional(out,[&](const auto& c){return c.mean[a];});
            if(!audit.valid){p.computed=false;p.reason="joint_proposal_invalid_group_diagnostics";return;}p.mean_se_diagnostic[a]=audit.standard_error;}}
    p.reason="original_target_full_fault_law_joint_proposal_importance_NOT_qualified";
}
// Every attempted input contributes one slot, INCLUDING domain zeros. Exact
// original phi(u), full label-prior and likelihood are applied once. Finite
// self-normalized importance results have no accuracy/coverage certificate.
template<class Random>
JointProposalIntegral integrateJointProposal(const std::vector<LatentTrajectory>& models,
        const std::vector<double>& prior,unsigned draws,std::vector<Random>& random,std::stop_token stop={},
        bool pool_node_histories=false,bool variance_reduced=false,bool antithetic=false){
    JointProposalIntegral out;auto& p=out.posterior;
    out.stratified=variance_reduced;out.antithetic=antithetic;p.log_evidence_se=NAN;
    if constexpr(requires{Random::correlated_net;})out.correlated_net=Random::correlated_net;
    if(antithetic&&(!variance_reduced||draws%2)){p.reason="invalid_joint_proposal_antithetic_contract";return out;}
    if(!normalizedLatentWeights(prior,models.size())||random.size()!=models.size()||draws<2||
       models.size()>300000/draws){p.reason="invalid_joint_proposal_integration_contract";return out;}
    for(const auto& model:models){const size_t raw=std::count_if(model.records().begin(),model.records().end(),[](const auto& r){return r.evidence==Evidence::RawRetained;});
        out.reserved_conditional_states+=size_t(draws)*(variance_reduced?(size_t(1)<<std::min<size_t>(4,raw)):1);}
    if(out.reserved_conditional_states>300000){p.reason="joint_proposal_conditional_state_budget";return out;}
    std::vector<CollapsedGaussian> samples;double maximum=-INFINITY;
    out.domain_zeros.resize(models.size());
    JointProposalHistoryBank pooled;
    if(pool_node_histories)for(const auto& original:models){
        if(stop.stop_requested()){p.reason="joint_proposal_cancelled";return out;}
        const CollapsedMotionModel model(original);
        const auto zero=model.point(std::vector<double>(model.inputDimension()),false,true);
        const auto mode=zero.valid?fitFaultLabelProposal(zero,original.faultModel()):FaultLabelProposal{};
        std::vector<uint64_t> ids;for(const auto& packet:zero.packets)ids.push_back(packet.sequence);
        if(!mode.valid||!pooled.add(ids,mode.mode)){p.reason="joint_proposal_pooled_history_identity_failed";return out;}
    }
    for(size_t node=0;node<models.size();++node){
        if(stop.stop_requested()){p.reason="joint_proposal_cancelled";return out;}
        const CollapsedMotionModel model(models[node]);const auto mixture=prepareJointInputMixture(model,stop,pool_node_histories?&pooled:nullptr);
        out.fits.push_back(mixture.fits);
        if(!mixture.valid){p.reason=stop.stop_requested()?"joint_proposal_cancelled":"joint_proposal_preparation_failed";return out;}
        auto allocation=variance_reduced?jointProposalAllocation(2*mixture.components.size(),antithetic?draws/2:draws):std::vector<unsigned>{};
        if(variance_reduced&&allocation.empty()){p.reason="joint_proposal_stratum_capacity";return out;}
        if(antithetic)for(auto& count:allocation)count*=2;
        out.allocations.push_back(allocation);
        p.input_dimension=model.inputDimension();p.motion_dimension=model.motionDimension();
        std::vector<double> pair_input;
        for(unsigned i=0;i<draws;++i){
            if(stop.stop_requested()){p.reason="joint_proposal_cancelled";return out;}
            size_t selected=variance_reduced?(antithetic?i/2:i)%allocation.size():0;
            if constexpr(requires{random[node].beginPair(selected);}){
                if(!antithetic||i%2==0)random[node].beginPair(selected);}
            auto u=antithetic&&i%2?reflectJointProposalInput(mixture.components[selected/2],pair_input):
                mixture.sample(random[node],&selected,variance_reduced?selected:SIZE_MAX);
            if(antithetic&&i%2==0)pair_input=u;
            const double logq=mixture.logDensity(u,variance_reduced?&allocation:nullptr);
            if(!std::isfinite(logq)){p.reason="joint_proposal_invalid_input_density";return out;}
            auto evaluated=originalJointMotionPoint(model,u);++p.attempted;
            if(!evaluated.valid){p.reason=evaluated.reason;return out;}
            const size_t parent_group=node*(antithetic?draws/2:draws)+(antithetic?i/2:i);
            CollapsedGaussian c;c.node=node;c.group=parent_group;c.log_weight=-INFINITY;
            JointProposalIntegral::Group group{node,selected,samples.size(),0,0};std::vector<CollapsedGaussian> descendants;
            if(evaluated.domain_zero)++out.domain_zeros[node];
            else {
                const auto& point=evaluated.point;
                const StructuredFaultProposal faults(point,models[node].faultModel(),mixture.masks,&mixture.ids);
                const auto path=faults.sample(point,models[node].faultModel(),random[node]);
                if(!path.valid){p.reason=path.reason;return out;}
                group.sampled_mask=path.component.fault_mask;
                if(variance_reduced){const auto bundle=marginalizeJointProposalBlock(point,models[node].faultModel(),faults,path,i);
                    if(!bundle.valid){p.reason=bundle.reason;return out;}descendants=bundle.components;}
                else descendants.push_back(path.component);
                long double norm=0;for(double x:u)norm+=static_cast<long double>(x)*x;
                for(auto& d:descendants){d.node=node;d.group=parent_group;
                    d.log_weight+=std::log(prior[node])-.5*(u.size()*std::log(2*shared_coverage::pi)+double(norm))-logq;
                    if(!std::isfinite(d.log_weight)){p.reason="joint_proposal_invalid_weight";return out;}}
                out.conditional_states+=descendants.size();
            }
            if(descendants.empty())descendants.push_back(std::move(c));
            group.count=descendants.size();
            if(antithetic&&i%2)out.groups.back().count+=group.count;
            else out.groups.push_back(group);
            for(auto& d:descendants){maximum=std::max(maximum,d.log_weight);samples.push_back(std::move(d));}
        }
    }
    finishJointProposal(out,std::move(samples),draws,draws);return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood
