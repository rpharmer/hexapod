#pragma once
#include "relative_navigation_collapsed_temperature.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE design candidate. Original-law path-space conditional SMC followed
// by an exact six-model Gibbs update. No runtime bank or past PF normalizer is
// read or overwritten. Ordinary PG is default; optional ancestor sampling
// uses the complete non-Markov future density, never a local shortcut.
struct HistoryPgFixedEvaluation {
    BlockPointStatus status{BlockPointStatus::Invalid};double log_likelihood{-INFINITY};BlockRecord record{};
};
struct HistoryPgStage {
    std::vector<BlockNode> nodes;std::vector<uint64_t> ids;
    // Explicit TEST-LOCAL hook. Empty preserves the original dense path.
    std::vector<std::function<HistoryPgFixedEvaluation(const std::vector<double>&,uint64_t,const std::vector<uint64_t>&)>> fixed_evaluate{};
};
struct HistoryPgFamily {std::vector<HistoryPgStage> stages;};
struct HistoryPgState {size_t model{};std::vector<double> input;uint64_t labels{};double log_likelihood{};};
struct HistoryPgAudit {
    size_t candidates{},domain_zeros{},reference_retained{},ancestors_sampled{};
    size_t ancestor_sampling_evaluations{},ancestor_domain_zeros{},reference_ancestor_changes{};
    bool input_changed{},initial_input_changed{},labels_changed{},model_changed{};
    std::vector<double> reference_log_increments,model_probability;
};
inline uint64_t historyPgMask(uint64_t labels,size_t count){return count==64?labels:labels&((uint64_t(1)<<count)-1);}
inline bool validHistoryPgFamily(const HistoryPgFamily& family){
    if(family.stages.empty()||family.stages.size()>32)return false;
    size_t previous_dimension=0;std::vector<uint64_t> previous_ids;
    for(const auto& stage:family.stages){
        if(stage.nodes.size()!=6||stage.ids.size()>64||stage.ids.size()<previous_ids.size()||
           !std::equal(previous_ids.begin(),previous_ids.end(),stage.ids.begin()))return false;
        if(stage.fixed_evaluate.empty()!=family.stages.front().fixed_evaluate.empty()||
           (!stage.fixed_evaluate.empty()&&stage.fixed_evaluate.size()!=6))return false;
        for(const auto& evaluate:stage.fixed_evaluate)if(!evaluate)return false;
        for(size_t i=0;i<stage.ids.size();++i)if(!stage.ids[i]||(i&&stage.ids[i]<=stage.ids[i-1]))return false;
        const size_t dimension=stage.nodes.front().input_dimension;if(dimension<previous_dimension||dimension>256)return false;
        double prior=0;
        for(size_t n=0;n<stage.nodes.size();++n){const auto& node=stage.nodes[n];const auto& first=family.stages.front().nodes[n];
            if(node.input_dimension!=dimension||!node.build||!std::isfinite(node.probability)||node.probability<=0||
               !node.faults.declared||!std::isfinite(node.faults.probability)||node.faults.probability<0||node.faults.probability>1||
               node.probability!=first.probability||node.faults.probability!=first.faults.probability||node.faults.covariance!=first.faults.covariance||
               node.input_innovations!=stage.nodes.front().input_innovations||node.input_innovations.empty())return false;
            size_t end=0;
            for(size_t i=0;i<node.input_innovations.size();++i){const auto& block=node.input_innovations[i];
                if(block.frame!=i||block.begin!=end||block.end<end||block.end>dimension)return false;
                end=block.end;}
            if(end!=dimension)return false;
            prior+=node.probability;
        }
        if(&stage!=&family.stages.front()){
            const auto& previous=family.stages[&stage-family.stages.data()-1].nodes.front().input_innovations;
            const auto& current=stage.nodes.front().input_innovations;
            if(current.size()<previous.size()||!std::equal(previous.begin(),previous.end(),current.begin()))return false;
        }
        if(std::abs(prior-1)>1e-12)return false;
        previous_dimension=dimension;previous_ids=stage.ids;
    }
    return true;
}
inline bool historyPgEvidence(const HistoryPgStage& stage,size_t model,const std::vector<double>& input,
                              uint64_t labels,double& result,bool& domain_zero){
    domain_zero=false;if(model>=stage.nodes.size())return false;
    const auto& node=stage.nodes[model];
    if(input.size()!=node.input_dimension||!std::isfinite(blockLabelPrior(labels,stage.ids.size(),node.faults)))return false;
    for(double x:input)if(!std::isfinite(x))return false;
    if(!stage.fixed_evaluate.empty()){
        if(stage.fixed_evaluate.size()!=stage.nodes.size()||!stage.fixed_evaluate[model])return false;
        const auto evaluated=stage.fixed_evaluate[model](input,labels,stage.ids);
        if(evaluated.status==BlockPointStatus::OutsideDomain){
            if(evaluated.log_likelihood!=-INFINITY)return false;
            domain_zero=true;result=-INFINITY;return true;
        }
        if(evaluated.status!=BlockPointStatus::Valid||!std::isfinite(evaluated.log_likelihood))return false;
        result=evaluated.log_likelihood;return true;
    }
    auto built=node.build(input);
    if(built.status==BlockPointStatus::OutsideDomain){domain_zero=true;result=-INFINITY;return true;}
    if(built.status!=BlockPointStatus::Valid||!canonicalBlockPoint(built.point,stage.ids)||built.point.log_input_density_correction!=0)return false;
    return collapsedTemperatureEvidence(built.point,node.faults,labels,result);
}
inline bool makeHistoryPgState(const HistoryPgFamily& family,size_t model,std::vector<double> input,
                               uint64_t labels,HistoryPgState& state){
    if(!validHistoryPgFamily(family))return false;
    double log=0;bool outside=false;
    if(!historyPgEvidence(family.stages.back(),model,input,labels,log,outside)||outside)return false;
    state={model,std::move(input),labels,log};return true;
}
inline bool historyPgCategorical(const std::vector<double>& log,shared_coverage::Random& random,size_t& selected){
    double maximum=-INFINITY;for(double x:log){if(std::isnan(x)||x==INFINITY)return false;maximum=std::max(maximum,x);}
    if(!std::isfinite(maximum))return false;
    std::vector<double> mass;double total=0;for(double x:log){mass.push_back(std::exp(x-maximum));total+=mass.back();}
    if(!std::isfinite(total)||total<=0)return false;
    const double choice=blockOpenUniform(random)*total;double cumulative=0;
    for(size_t i=0;i<mass.size();++i)if(mass[i]>0){selected=i;cumulative+=mass[i];if(choice<cumulative)break;}
    return true;
}
inline bool historyPgModelConditional(const HistoryPgStage& stage,const std::vector<double>& input,uint64_t labels,
                                      std::vector<double>& logs,std::vector<double>& probability){
    if(stage.nodes.size()!=6)return false;
    std::vector<double> next(6,-INFINITY);double normalizer=-INFINITY;
    for(size_t model=0;model<6;++model){const auto& node=stage.nodes[model];
        if(!std::isfinite(node.probability)||node.probability<=0)return false;
        const double prior=blockLabelPrior(labels,stage.ids.size(),node.faults);
        if(!std::isfinite(prior))continue;
        double evidence=0;bool outside=false;if(!historyPgEvidence(stage,model,input,labels,evidence,outside))return false;
        if(outside)continue;
        next[model]=std::log(node.probability)+prior+evidence;normalizer=LatentTrajectory::logAdd(normalizer,next[model]);
    }
    if(!std::isfinite(normalizer))return false;
    std::vector<double> weights;double sum=0;for(double x:next){weights.push_back(std::exp(x-normalizer));sum+=weights.back();}
    if(std::abs(sum-1)>1e-12)return false;
    logs=std::move(next);probability=std::move(weights);return true;
}
// Bootstrap proposal: append independent original N(0,1) innovations and raw
// Bernoulli labels. Their priors cancel in gamma_t/(gamma_{t-1}*proposal),
// leaving log Z_t-log Z_{t-1}. Keep all zero-weight particles in the array.
// Ordinary PG keeps reference ancestry fixed. The separate optional ancestor
// step below evaluates the full future under analytically marginalized motion.
inline bool scanHistoryPg(const HistoryPgFamily& family,size_t particles,const HistoryPgState& before,
                          shared_coverage::Random& random,HistoryPgState& after,HistoryPgAudit& audit,bool ancestor_sampling=false){
    if(!validHistoryPgFamily(family)||particles<1||particles>256)return false;
    HistoryPgState checked;if(!makeHistoryPgState(family,before.model,before.input,before.labels,checked)||
        !std::isfinite(before.log_likelihood)||std::abs(checked.log_likelihood-before.log_likelihood)>1e-10*(1+std::abs(checked.log_likelihood)))return false;
    auto rng=random;HistoryPgAudit next_audit;
    struct Particle {std::vector<double> input;uint64_t labels{};double log{},weight{};};
    std::vector<Particle> bank;std::vector<double> weights;size_t old_ids=0;double reference_log=0;
    for(const auto& stage:family.stages){std::vector<Particle> next;next.reserve(particles);std::vector<double> next_weights;
        const size_t dimension=stage.nodes[before.model].input_dimension;
        for(size_t i=0;i<particles;++i){Particle p;double previous=0;
            if(i==0){
                if(ancestor_sampling&&!bank.empty()){
                    // General non-Markov ancestor density: w_(t-1)^j times
                    // gamma_T(prefix_j,reference_suffix)/gamma_(t-1)(prefix_j).
                    // Future independent innovation/label priors are common;
                    // ALL future marginalized-motion factors remain in Z_T.
                    std::vector<double> ancestor_log(bank.size(),-INFINITY);
                    for(size_t j=0;j<bank.size();++j)if(std::isfinite(weights[j])){
                        auto joined=bank[j].input;joined.insert(joined.end(),before.input.begin()+joined.size(),before.input.end());
                        const uint64_t labels=bank[j].labels|(before.labels&~historyPgMask(UINT64_MAX,old_ids));
                        double future=0;bool outside=false;
                        if(!historyPgEvidence(family.stages.back(),before.model,joined,labels,future,outside))return false;
                        ++next_audit.ancestor_sampling_evaluations;
                        if(outside){++next_audit.ancestor_domain_zeros;continue;}
                        ancestor_log[j]=weights[j]+future-bank[j].log;
                    }
                    size_t parent=0;if(!historyPgCategorical(ancestor_log,rng,parent))return false;
                    next_audit.reference_ancestor_changes+=parent!=0;p=bank[parent];previous=p.log;
                    p.input.insert(p.input.end(),before.input.begin()+p.input.size(),before.input.begin()+dimension);
                    p.labels|=historyPgMask(before.labels,stage.ids.size())&~historyPgMask(UINT64_MAX,old_ids);
                }else{
                    p.input.assign(before.input.begin(),before.input.begin()+dimension);p.labels=historyPgMask(before.labels,stage.ids.size());
                    previous=reference_log;
                }
                ++next_audit.reference_retained;
            }else{
                if(!bank.empty()){size_t parent=0;if(!historyPgCategorical(weights,rng,parent))return false;
                    p=bank[parent];previous=p.log;++next_audit.ancestors_sampled;}
                const size_t begin=p.input.size();p.input.resize(dimension);
                for(size_t at=begin;at<dimension;++at)p.input[at]=rng.normal();
                for(size_t bit=old_ids;bit<stage.ids.size();++bit)
                    if(blockOpenUniform(rng)<stage.nodes[before.model].faults.probability)p.labels|=uint64_t(1)<<bit;
            }
            bool outside=false;if(!historyPgEvidence(stage,before.model,p.input,p.labels,p.log,outside))return false;
            ++next_audit.candidates;
            if(outside){++next_audit.domain_zeros;p.weight=-INFINITY;if(i==0)return false;}
            else {if(!std::isfinite(previous))return false;p.weight=p.log-previous;}
            if(i==0){reference_log=p.log;next_audit.reference_log_increments.push_back(p.weight);}
            next_weights.push_back(p.weight);next.push_back(std::move(p));
        }
        bank=std::move(next);weights=std::move(next_weights);old_ids=stage.ids.size();
    }
    size_t selected=0;if(!historyPgCategorical(weights,rng,selected))return false;
    auto& path=bank[selected];std::vector<double> model_logs;
    if(!historyPgModelConditional(family.stages.back(),path.input,path.labels,model_logs,next_audit.model_probability))return false;
    size_t model=0;if(!historyPgCategorical(model_logs,rng,model))return false;
    HistoryPgState next;if(!makeHistoryPgState(family,model,std::move(path.input),path.labels,next))return false;
    next_audit.input_changed=next.input!=before.input;
    const size_t initial=family.stages.front().nodes.front().input_innovations.empty()?0:
        family.stages.front().nodes.front().input_innovations.front().end;
    next_audit.initial_input_changed=initial&& !std::equal(before.input.begin(),before.input.begin()+initial,next.input.begin());
    next_audit.labels_changed=next.labels!=before.labels;next_audit.model_changed=model!=before.model;
    after=std::move(next);audit=std::move(next_audit);random=rng;return true;
}
inline bool historyPgRecord(const HistoryPgFamily& family,const HistoryPgState& state,BlockRecord& record){
    if(!validHistoryPgFamily(family)||!std::isfinite(state.log_likelihood))return false;
    const auto& stage=family.stages.back();if(state.model>=stage.nodes.size())return false;
    if(!stage.fixed_evaluate.empty()){
        const auto value=stage.fixed_evaluate[state.model](state.input,state.labels,stage.ids);
        if(value.status!=BlockPointStatus::Valid||!std::isfinite(value.log_likelihood)||
           std::abs(value.log_likelihood-state.log_likelihood)>1e-8*(1+std::abs(state.log_likelihood))||
           !detail::covariancePsd(value.record.covariance,6))return false;
        for(double x:value.record.mean)if(!std::isfinite(x))return false;
        auto next=value.record;next.node=state.model;next.labels=state.labels;record=std::move(next);return true;
    }
    auto built=stage.nodes[state.model].build(state.input);BlockMotionConditional conditional;
    if(built.status!=BlockPointStatus::Valid||!canonicalBlockPoint(built.point,stage.ids)||
       !conditional.prepare(std::move(built.point),state.labels,stage.nodes[state.model].faults)||
       std::abs(conditional.log_likelihood-state.log_likelihood)>1e-8*(1+std::abs(state.log_likelihood)))return false;
    BlockRecord next;next.mean=conditional.point.baseline;next.covariance=conditional.covariance;next.node=state.model;next.labels=state.labels;
    for(size_t i=0;i<6;++i)next.mean[i]=conditional.mean[i];
    record=std::move(next);return true;
}
} // namespace test_local::relative_navigation::conditional_likelihood
