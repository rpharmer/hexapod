#pragma once
#include "relative_navigation_joint_smc.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// The discrete node is SUMMED OUT at every transition, not sampled and not
// replaced by a fitted Gaussian. Each node keeps its own original u->x map.
inline double nodeMarginalFactor(const std::vector<double>& log_likelihood,const std::vector<double>& prior,double beta) {
    if(log_likelihood.size()!=prior.size()||prior.empty()||beta<0||beta>1||!std::isfinite(beta))return NAN;
    double sum=0,log=-INFINITY;
    for(size_t n=0;n<prior.size();++n){if(!std::isfinite(prior[n])||prior[n]<=0||std::isnan(log_likelihood[n])||log_likelihood[n]==INFINITY)return NAN;
        sum+=prior[n];if(beta>0&&std::isfinite(log_likelihood[n]))log=LatentTrajectory::logAdd(log,std::log(prior[n])+beta*log_likelihood[n]);}
    if(std::abs(sum-1)>1e-12)return NAN;
    return beta==0?0:log;
}
struct NodeMarginalParticle {
    std::vector<double> input;std::vector<std::shared_ptr<const CollapsedMotionPoint>> points;
    std::vector<MotionPrecision> precision;uint64_t mask{};size_t ancestor{};
    std::vector<double> likelihood()const{std::vector<double> out;for(size_t n=0;n<points.size();++n)out.push_back(points[n]?precision[n].log_likelihood:-INFINITY);return out;}
};
struct NodeMarginalResult {
    bool valid{};std::string reason;double log_evidence{};size_t initial_domain_zero{},component_domain_zero{},label_proposals{},label_accepts{};
    std::vector<CollapsedGaussian> components;std::vector<JointSMCStage> stages;std::vector<size_t> stage_input_accepts,stage_label_accepts;JointAnnealingAudit audit;
};
inline bool evaluateNodeMarginal(const std::vector<CollapsedMotionModel>& models,const std::vector<double>& input,uint64_t mask,
        NodeMarginalParticle& out,NodeMarginalResult& audit) {
    NodeMarginalParticle next;next.input=input;next.mask=mask;
    for(const auto& model:models){auto value=originalJointMotionPoint(model,input);++audit.audit.model_points;
        if(!value.valid){audit.reason=value.reason;return false;}
        MotionPrecision precision;
        if(value.domain_zero){next.points.push_back(nullptr);++audit.component_domain_zero;}
        else {if(!precision.rebuild(value.point,model.model().faultModel(),mask)){audit.reason="node_marginal_precision_failed";return false;}
            next.points.push_back(std::make_shared<const CollapsedMotionPoint>(std::move(value.point)));}
        next.precision.push_back(std::move(precision));}
    out=std::move(next);return true;
}
template<class Random>NodeMarginalResult nodeMarginalSMC(const std::vector<CollapsedMotionModel>& models,const std::vector<double>& prior,
        Random& random,unsigned count=32,unsigned temperatures=32,double step=.25) {
    NodeMarginalResult out;
    if(models.size()!=6||prior.size()!=6||!count||count>256||!temperatures||temperatures>64||!std::isfinite(step)||step<=0||step>1){out.reason="invalid_node_marginal_contract";return out;}
    const auto& reference=models.front();const auto& faults=reference.model().faultModel();
    if(!reference.valid()||!faults.declared||!std::isfinite(faults.probability)||faults.probability<0||faults.probability>1||!positiveNoise(faults.covariance)||
       !std::isfinite(nodeMarginalFactor(std::vector<double>(6,0),prior,0))){out.reason="invalid_node_marginal_prior";return out;}
    std::vector<uint64_t> identities;for(const auto& r:reference.model().records())if(r.evidence==Evidence::RawRetained)identities.push_back(r.packet.sequence);
    if(identities.size()>64){out.reason="node_marginal_label_capacity";return out;}
    for(const auto& m:models){std::vector<uint64_t> ids;for(const auto& r:m.model().records())if(r.evidence==Evidence::RawRetained)ids.push_back(r.packet.sequence);
        const auto& f=m.model().faultModel();if(!m.valid()||m.inputDimension()!=reference.inputDimension()||ids!=identities||f.probability!=faults.probability||f.covariance!=faults.covariance){out.reason="inconsistent_node_marginal_mapping_or_fault_law";return out;}}
    std::vector<NodeMarginalParticle> population;std::vector<double> carried(count,0);
    for(size_t i=0;i<count;++i){std::vector<double> input(reference.inputDimension());for(double& x:input)x=random.normal();uint64_t mask=0;
        for(size_t at=0;at<identities.size();++at)if(random.uniform()<faults.probability)mask|=uint64_t(1)<<at;
        NodeMarginalParticle p;if(!evaluateNodeMarginal(models,input,mask,p,out))return out;p.ancestor=i;
        if(!std::isfinite(nodeMarginalFactor(p.likelihood(),prior,1)))++out.initial_domain_zero;
        population.push_back(std::move(p));}
    const double retain=std::sqrt(1-step*step);double previous=0;
    for(unsigned stage=1;stage<=temperatures;++stage){const double beta=jointAnnealingBeta(stage,temperatures);std::vector<double> logs;double maximum=-INFINITY;bool zero=false;
        for(size_t i=0;i<count;++i){const auto likelihood=population[i].likelihood();const double now=nodeMarginalFactor(likelihood,prior,beta),old=nodeMarginalFactor(likelihood,prior,previous);
            const double value=now==-INFINITY?-INFINITY:carried[i]+now-old;
            if(std::isnan(value)||value==INFINITY){out.reason="invalid_node_marginal_increment";return out;}
            zero=zero||value==-INFINITY;logs.push_back(value);maximum=std::max(maximum,value);}
        if(!std::isfinite(maximum)){out.reason="node_marginal_zero_population_not_redrawn";return out;}
        std::vector<long double> weights;long double sum=0,squares=0;
        for(double log:logs){const long double w=std::exp(static_cast<long double>(log)-maximum);weights.push_back(w);sum+=w;squares+=w*w;}
        const double increment=maximum+double(std::log(sum/count));if(!std::isfinite(increment)){out.reason="invalid_node_marginal_normalizer";return out;}out.log_evidence+=increment;
        const double offset=random.uniform();const bool resample=zero||sum*sum/squares<count*.5L;std::vector<size_t> parents;
        if(resample)parents=systematicJointParents(weights,offset);else for(size_t i=0;i<count;++i)parents.push_back(i);
        if(parents.size()!=count){out.reason="node_marginal_parent_map_failed";return out;}
        std::set<size_t> selected(parents.begin(),parents.end()),ancestors;std::vector<NodeMarginalParticle> next;
        for(size_t p:parents){next.push_back(population[p]);ancestors.insert(population[p].ancestor);}
        out.stages.push_back({beta,double(sum*sum/squares),double(*std::max_element(weights.begin(),weights.end())/sum),selected.size(),ancestors.size(),resample});population=std::move(next);
        for(size_t i=0;i<count;++i)carried[i]=resample?0:logs[i]-increment;
        const size_t input_before=out.audit.input_accepts,labels_before=out.label_accepts;
        for(auto& p:population){auto input=p.input;for(size_t j=0;j<input.size();++j)input[j]=retain*p.input[j]+step*random.normal();NodeMarginalParticle candidate;
            if(!evaluateNodeMarginal(models,input,p.mask,candidate,out))return out;
            ++out.audit.input_proposals;const double log_u=std::log(std::ldexp(double(random.bits()>>12)+.5,-52));
            const double proposed=nodeMarginalFactor(candidate.likelihood(),prior,beta),current=nodeMarginalFactor(p.likelihood(),prior,beta);
            if(proposed==-INFINITY)++out.audit.domain_rejections;
            else if(log_u<proposed-current){candidate.ancestor=p.ancestor;p=std::move(candidate);++out.audit.input_accepts;}
            // Every packet label is revisable under the exact six-node marginal.
            std::vector<size_t> order(identities.size());std::iota(order.begin(),order.end(),0);
            std::sort(order.begin(),order.end(),[&](size_t a,size_t b){return identities[a]<identities[b];});
            if(!order.empty())std::rotate(order.begin(),order.begin()+(stage-1)%order.size(),order.end());
            for(size_t at:order){const double u=std::log(std::ldexp(double(random.bits()>>12)+.5,-52));++out.label_proposals;
                if(faults.probability==0||faults.probability==1)continue;
                auto changed=p.likelihood();
                const double before=nodeMarginalFactor(changed,prior,beta);
                for(size_t n=0;n<models.size();++n)if(p.points[n]){const auto flip=p.precision[n].inspect(*p.points[n],faults,at);
                    if(!flip.valid){out.reason="node_marginal_label_conditional_failed";return out;}changed[n]+=flip.log_likelihood_ratio;}
                const bool old=(p.mask>>at)&1;const double odds=(old?-1:1)*(std::log(faults.probability)-std::log1p(-faults.probability))+nodeMarginalFactor(changed,prior,beta)-before;
                if(u<-LatentTrajectory::logAdd(0,-odds)){for(size_t n=0;n<models.size();++n)if(p.points[n]){const auto flip=p.precision[n].inspect(*p.points[n],faults,at);
                        if(!p.precision[n].flip(flip,at)){out.reason="node_marginal_label_flip_failed";return out;}++out.audit.label_flips;}
                    p.mask^=uint64_t(1)<<at;++out.label_accepts;}
                out.audit.label_updates+=models.size();}
            for(size_t n=0;n<models.size();++n)if(p.points[n]&&!p.precision[n].rebuild(*p.points[n],faults,p.mask)){out.reason="node_marginal_stage_rebuild_failed";return out;}}
        out.stage_input_accepts.push_back(out.audit.input_accepts-input_before);out.stage_label_accepts.push_back(out.label_accepts-labels_before);previous=beta;}
    unsigned represented=0;
    for(size_t i=0;i<count;++i){const auto& p=population[i];const double denominator=nodeMarginalFactor(p.likelihood(),prior,1);
        for(size_t n=0;n<models.size();++n)if(p.points[n]){const auto& point=*p.points[n];MotionBranch state{point.joint_mean,point.joint_covariance,0,p.mask};
            for(size_t at=0;at<point.packets.size();++at){MotionBranch next;if(!conditionMotionPacket(point,state,at,(p.mask>>at)&1?faults.covariance:point.packets[at].camera,next)){out.reason="node_marginal_final_conditional_failed";return out;}state=std::move(next);}
            state.log_weight=out.log_evidence+carried[i]+std::log(prior[n])+p.precision[n].log_likelihood-denominator;
            CollapsedGaussian c;if(!extractMotionGaussian(point,state,c)){out.reason="node_marginal_final_state_invalid";return out;}c.node=n;out.components.push_back(std::move(c));represented|=1U<<n;}}
    out.valid=represented==63&&std::isfinite(out.log_evidence);out.reason=out.valid?"all_six_nodes_exactly_marginalized":"unrepresented_node_not_declared_zero_probability";return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood
