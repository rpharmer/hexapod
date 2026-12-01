#pragma once
#include "relative_navigation_wide_prefix_replay.hpp"
#include "relative_navigation_full_history_pg.hpp"
#include "relative_navigation_ancestor_mh.hpp"
#include "relative_navigation_innovation_bridge_move.hpp"
#include "relative_navigation_innovation_bridge_sweep_schedule.hpp"
#include "relative_navigation_full_path_memo.hpp"
#include <optional>

namespace test_local::relative_navigation::conditional_likelihood {
// TEST ONLY. One immutable fixture/settings family constructs ALL six nodes;
// callers cannot accidentally give different observations to different models.
class WideHistoryPgFamily {
public:
    struct Model {double probability{};std::shared_ptr<const WidePrefixReplay> replay;};
private:
    std::array<Model,6> models_{};bool valid_{};size_t frames_{};
public:
    WideHistoryPgFamily(const ContinuousInputSettings& settings,const shared_coverage::Fixture& fixture):frames_(fixture.records.size()){
        size_t n=0;double sum=0;
        for(const auto& scenario:shared_coverage::prior())for(const auto& node:scenario.conditional_prior){
            if(n>=6)return;
            auto& model=models_[n++];model.probability=scenario.weight*node.weight;
            model.replay=std::make_shared<const WidePrefixReplay>(settings,scenario,node,fixture);
            if(!model.replay->valid()||!std::isfinite(model.probability)||model.probability<=0)return;
            sum+=model.probability;
            if(model.replay->fixed().schedule().blocks()!=models_[0].replay->fixed().schedule().blocks()||
               model.replay->fixed().ids()!=models_[0].replay->fixed().ids())return;
        }
        valid_=n==6&&std::abs(sum-1)<=1e-12;
    }
    bool valid()const{return valid_;}size_t frames()const{return frames_;}
    const auto& model(size_t n)const{return models_.at(n);}
    const FaultModel& faults(size_t n)const{return model(n).replay->fixed().initial().model().faultModel();}
};
struct WideHistoryPgState {size_t model{};std::vector<double> input;OriginalFaultHistory labels;double log_likelihood{};};
struct JointRootFutureAudit {
    size_t frame{},reference_model{},parent_model{};
    double prefix_log_likelihood{},full_log_likelihood{},suffix_log_prior{},log_ratio{};
    std::vector<double> joined_input;
    OriginalFaultHistory joined_labels;
};
struct WideHistoryPgAudit {
    HistoryPgAudit common;
    size_t requested_prefix_frames{},requested_future_frames{};
    size_t mh_proposals{},mh_accepts{},mh_zero_weight_proposals{},mh_outside_domain_proposals{};
    size_t mh_full_replay_oracle_checks{};
    InnovationBridgeMoveAudit bridge;
    size_t bridge_full_replay_oracle_checks{};
    size_t bridge_sweep_offset{},bridge_prefix_frames{},bridge_future_frames{};
    std::vector<InnovationBridgeMoveAudit> bridge_sweep_moves;
    std::vector<size_t> root_models;
    size_t selected_root_model{},cross_model_future_evaluations{},cross_model_ancestor_changes{};
    std::array<size_t,6> future_evaluations_by_model{};
    std::vector<JointRootFutureAudit> joint_root_future_oracles;
    size_t full_path_memo_hits{},full_path_memo_misses{},executed_future_frames{};
};
// The model prior is drawn ONCE at the root. A future reference fixes raw
// labels, not another copy of the old model. Only their suffix density belongs
// in the cross-model ancestor factor; common standard Gaussian factors cancel.
inline bool wideHistorySuffixLogPrior(const OriginalFaultHistory& prefix,const OriginalFaultHistory& full,
        double probability,double& result){
    OriginalFaultHistory joined;
    if(!OriginalFaultHistory::splice(prefix,full,joined)||joined!=full)return false;
    double a=0,b=0;
    if(!prefix.logPrior(probability,a)||!full.logPrior(probability,b)||!std::isfinite(a))return false;
    result=b-a;return std::isfinite(result)||result==-INFINITY;
}
struct WideHistoryPgRecord {
    std::array<double,15> mean{};std::array<std::array<double,6>,6> covariance{};
    size_t node{};OriginalFaultHistory labels;
};
inline bool makeWideHistoryPgState(const WideHistoryPgFamily& family,size_t model,std::vector<double> input,
        OriginalFaultHistory labels,WideHistoryPgState& result){
    if(!family.valid()||model>=6)return false;
    double prior=0;if(!labels.logPrior(family.faults(model).probability,prior)||!std::isfinite(prior))return false;
    WidePrefixSnapshot state;const auto& replay=*family.model(model).replay;
    if(replay.restart(family.frames(),input,labels,state)!=BlockPointStatus::Valid)return false;
    result={model,std::move(input),std::move(labels),state.logLikelihood()};return true;
}
inline bool wideHistoryModelConditional(const WideHistoryPgFamily& family,const std::vector<double>& input,
        const OriginalFaultHistory& labels,std::vector<double>& logs,std::vector<double>& probabilities){
    if(!family.valid())return false;
    std::vector<double> next(6,-INFINITY);double normalizer=-INFINITY;
    for(size_t n=0;n<6;++n){double prior=0;if(!labels.logPrior(family.faults(n).probability,prior))return false;
        if(!std::isfinite(prior))continue;
        WidePrefixSnapshot state;const auto status=family.model(n).replay->restart(family.frames(),input,labels,state);
        if(status==BlockPointStatus::OutsideDomain)continue;
        if(status!=BlockPointStatus::Valid)return false;
        next[n]=std::log(family.model(n).probability)+prior+state.logLikelihood();normalizer=LatentTrajectory::logAdd(normalizer,next[n]);
    }
    if(!std::isfinite(normalizer))return false;
    std::vector<double> mass;double sum=0;for(double value:next){mass.push_back(std::exp(value-normalizer));sum+=mass.back();}
    if(std::abs(sum-1)>1e-12)return false;
    logs=std::move(next);probabilities=std::move(mass);return true;
}
// Same original-law conditional SMC and exact terminal model Gibbs draw as
// the <=64 oracle. Only representation/cache changes; no new resampling law.
// Full-future AS is explicit; never truncate its likelihood ratio.
inline bool scanWideHistoryPg(const WideHistoryPgFamily& family,size_t count,const WideHistoryPgState& before,
        shared_coverage::Random& random,WideHistoryPgState& after,WideHistoryPgAudit& audit,bool ancestor_sampling=false,bool mh_ancestor=false,bool audit_mh_replay=false,
        bool innovation_bridge=false,bool audit_bridge_replay=false,bool bridge_sweep=false,bool joint_root=false,bool memo_full_path=false){
    if(!family.valid()||count<1||count>256||(mh_ancestor&&(!ancestor_sampling||count<2))||(audit_mh_replay&&!mh_ancestor&&!(joint_root&&ancestor_sampling))||
       (audit_bridge_replay&&!innovation_bridge)||(bridge_sweep&&!innovation_bridge)||(memo_full_path&&!mh_ancestor))return false;
    WideHistoryPgState checked;if(!makeWideHistoryPgState(family,before.model,before.input,before.labels,checked)||
       !std::isfinite(before.log_likelihood)||std::abs(checked.log_likelihood-before.log_likelihood)>1e-10*(1+std::abs(checked.log_likelihood)))return false;
    auto rng=random;WideHistoryPgAudit out;const auto& replay=*family.model(before.model).replay;
    // Scan-local ownership binds all six immutable models/settings/observations.
    // Seed from the freshly checked target, never a tolerance-accepted caller L.
    std::optional<FullPathLikelihoodMemo> memo;
    if(memo_full_path){
        memo.emplace(&family,replay.dimensionAt(family.frames()),replay.fixed().ids());
        if(!memo->valid()||!memo->remember(&family,checked.model,checked.input,checked.labels,
                {FullPathMemoStatus::Valid,checked.log_likelihood}))return false;
    }
    struct Particle {size_t model{};std::vector<double> input;OriginalFaultHistory labels;WidePrefixSnapshot state;double log{},weight{};};
    std::vector<double> root_logs;
    if(joint_root)for(size_t n=0;n<6;++n)root_logs.push_back(std::log(family.model(n).probability));
    std::vector<Particle> bank;std::vector<double> weights;size_t old_ids=0;
    for(size_t end=2;end<=family.frames();end+=2){
        const auto ids=replay.idsAt(end);const size_t dimension=replay.dimensionAt(end);
        std::vector<Particle> next;std::vector<double> next_weights;next.reserve(count);
        for(size_t i=0;i<count;++i){Particle p;p.model=before.model;double previous=0;
            if(i==0){
                if(ancestor_sampling&&!bank.empty()){
                    size_t parent=0;
                    if(mh_ancestor){
                        const auto future=[&](size_t j,double& ratio){
                            const auto& provider=*family.model(bank[j].model).replay;
                            auto joined=bank[j].input;joined.insert(joined.end(),before.input.begin()+joined.size(),before.input.end());
                            OriginalFaultHistory labels;
                            if(!OriginalFaultHistory::splice(bank[j].labels,before.labels,labels))return BlockPointStatus::Invalid;
                            const size_t future_frames=family.frames()-bank[j].state.frame();out.requested_future_frames+=future_frames;
                            FullPathMemoValue cached;double complete_log=0;BlockPointStatus status=BlockPointStatus::Invalid;
                            if(memo&&memo->find(&family,bank[j].model,joined,labels,cached)){
                                ++out.full_path_memo_hits;complete_log=cached.log_likelihood;
                                status=cached.status==FullPathMemoStatus::Valid?BlockPointStatus::Valid:BlockPointStatus::OutsideDomain;
                            }else{
                                if(memo)++out.full_path_memo_misses;
                                WidePrefixSnapshot value;out.executed_future_frames+=future_frames;
                                status=provider.extend(bank[j].state,family.frames(),joined,labels,value);
                                if(status==BlockPointStatus::Valid)complete_log=value.logLikelihood();
                                if(memo&&status!=BlockPointStatus::Invalid&&!memo->remember(&family,bank[j].model,joined,labels,
                                        {status==BlockPointStatus::Valid?FullPathMemoStatus::Valid:FullPathMemoStatus::OutsideDomain,complete_log}))return BlockPointStatus::Invalid;
                            }
                            ++out.common.ancestor_sampling_evaluations;
                            if(audit_mh_replay){
                                WidePrefixSnapshot oracle;const auto full=provider.restart(family.frames(),joined,labels,oracle);
                                ++out.mh_full_replay_oracle_checks;
                                if(full!=status||(full==BlockPointStatus::Valid&&std::bit_cast<uint64_t>(oracle.logLikelihood())!=std::bit_cast<uint64_t>(complete_log)))return BlockPointStatus::Invalid;
                            }
                            if(status==BlockPointStatus::OutsideDomain)++out.common.ancestor_domain_zeros;
                            if(status==BlockPointStatus::Valid){ratio=complete_log-bank[j].log;
                                if(joint_root){double suffix=0;
                                    if(!wideHistorySuffixLogPrior(bank[j].labels,labels,family.faults(bank[j].model).probability,suffix))return BlockPointStatus::Invalid;
                                    if(suffix==-INFINITY)return BlockPointStatus::OutsideDomain;
                                    ratio+=suffix;
                                    if(audit_mh_replay)out.joint_root_future_oracles.push_back({bank[j].state.frame(),bank[0].model,bank[j].model,bank[j].log,complete_log,suffix,ratio,joined,labels});
                                }
                            }
                            if(joint_root){++out.future_evaluations_by_model[bank[j].model];out.cross_model_future_evaluations+=bank[j].model!=bank[0].model;}
                            return status;
                        };
                        AncestorMhAudit step;
                        if(!ancestorUniformForcedMh(weights,0,rng,future,parent,step))return false;
                        out.mh_proposals+=step.proposals;out.mh_accepts+=step.accepted;
                        out.mh_zero_weight_proposals+=step.zero_weight_proposals;out.mh_outside_domain_proposals+=step.outside_domain_proposals;
                    }else{
                    std::vector<double> ancestor_log(bank.size(),-INFINITY);
                    for(size_t j=0;j<bank.size();++j)if(std::isfinite(weights[j])){
                        const auto& provider=*family.model(bank[j].model).replay;
                        auto joined=bank[j].input;joined.insert(joined.end(),before.input.begin()+joined.size(),before.input.end());
                        OriginalFaultHistory labels;
                        if(!OriginalFaultHistory::splice(bank[j].labels,before.labels,labels))return false;
                        WidePrefixSnapshot future;out.requested_future_frames+=family.frames()-bank[j].state.frame();
                        out.executed_future_frames+=family.frames()-bank[j].state.frame();
                        const auto status=provider.extend(bank[j].state,family.frames(),joined,labels,future);
                        ++out.common.ancestor_sampling_evaluations;
                        if(joint_root){++out.future_evaluations_by_model[bank[j].model];out.cross_model_future_evaluations+=bank[j].model!=bank[0].model;}
                        if(audit_mh_replay){WidePrefixSnapshot oracle;const auto full=provider.restart(family.frames(),joined,labels,oracle);
                            ++out.mh_full_replay_oracle_checks;
                            if(full!=status||(full==BlockPointStatus::Valid&&oracle.logLikelihood()!=future.logLikelihood()))return false;}
                        if(status==BlockPointStatus::OutsideDomain){++out.common.ancestor_domain_zeros;continue;}
                        if(status!=BlockPointStatus::Valid)return false;
                        ancestor_log[j]=weights[j]+future.logLikelihood()-bank[j].log;
                        if(joint_root){double suffix=0;
                            if(!wideHistorySuffixLogPrior(bank[j].labels,labels,family.faults(bank[j].model).probability,suffix))return false;
                            ancestor_log[j]+=suffix;
                            if(audit_mh_replay&&std::isfinite(suffix))out.joint_root_future_oracles.push_back({bank[j].state.frame(),bank[0].model,bank[j].model,bank[j].log,future.logLikelihood(),suffix,future.logLikelihood()-bank[j].log+suffix,joined,labels});
                        }
                    }
                    if(!historyPgCategorical(ancestor_log,rng,parent))return false;
                    }
                    out.common.reference_ancestor_changes+=parent!=0;
                    if(joint_root)out.cross_model_ancestor_changes+=bank[parent].model!=bank[0].model;
                    p=bank[parent];previous=p.log;
                    p.input.insert(p.input.end(),before.input.begin()+p.input.size(),before.input.begin()+dimension);
                    OriginalFaultHistory reference;
                    if(!before.labels.prefix(ids.size(),reference)||!OriginalFaultHistory::splice(p.labels,reference,p.labels))return false;
                }else{
                    if(!bank.empty()){p=bank[0];previous=p.log;}
                    p.input.assign(before.input.begin(),before.input.begin()+dimension);
                    if(!before.labels.prefix(ids.size(),p.labels))return false;
                }
                ++out.common.reference_retained;
            }else{
                if(!bank.empty()){size_t parent=0;if(!historyPgCategorical(weights,rng,parent))return false;
                    p=bank[parent];previous=p.log;++out.common.ancestors_sampled;}
                else if(joint_root&&!historyPgCategorical(root_logs,rng,p.model))return false;
                const size_t begin=p.input.size();p.input.resize(dimension);for(size_t at=begin;at<dimension;++at)p.input[at]=rng.normal();
                auto values=p.labels.values();values.resize(ids.size());
                for(size_t bit=old_ids;bit<ids.size();++bit)if(blockOpenUniform(rng)<family.faults(p.model).probability)values[bit]=1;
                if(!OriginalFaultHistory::make(ids,std::move(values),p.labels))return false;
            }
            const size_t start=bank.empty()?0:p.state.frame();out.requested_prefix_frames+=end-start;
            if(joint_root&&bank.empty())out.root_models.push_back(p.model);
            const auto& provider=*family.model(p.model).replay;
            WidePrefixSnapshot state;
            const auto status=bank.empty()?provider.restart(end,p.input,p.labels,state):provider.extend(p.state,end,p.input,p.labels,state);
            ++out.common.candidates;
            if(status==BlockPointStatus::OutsideDomain){++out.common.domain_zeros;p.log=p.weight=-INFINITY;if(i==0)return false;}
            else {
                if(status!=BlockPointStatus::Valid||!std::isfinite(previous))return false;
                p.state=std::move(state);p.log=p.state.logLikelihood();p.weight=p.log-previous;
            }
            if(i==0)out.common.reference_log_increments.push_back(p.weight);
            next_weights.push_back(p.weight);next.push_back(std::move(p));
        }
        bank=std::move(next);weights=std::move(next_weights);old_ids=ids.size();
    }
    size_t selected=0;if(!historyPgCategorical(weights,rng,selected))return false;
    auto& path=bank[selected];std::vector<double> model_logs;
    out.selected_root_model=path.model;
    if(innovation_bridge){
        const auto& replay=*family.model(path.model).replay;
        WidePrefixSnapshot bridge_prefix;bool have_prefix=false;
        const auto likelihood=[&](size_t begin,const std::vector<double>& candidate,double& log){
            WidePrefixSnapshot prefix,value;
            const auto dimension=replay.dimensionAt(begin-1);
            std::vector<double> prefix_input(path.input.begin(),path.input.begin()+dimension);
            OriginalFaultHistory labels;
            if(!path.labels.prefix(replay.idsAt(begin-1).size(),labels))return BlockPointStatus::Invalid;
            const auto started=have_prefix?replay.extend(bridge_prefix,begin-1,prefix_input,labels,prefix):
                (begin==1?replay.start(prefix_input,prefix):replay.restart(begin-1,prefix_input,labels,prefix));
            if(started!=BlockPointStatus::Valid)return BlockPointStatus::Invalid;
            out.bridge_prefix_frames+=begin-1-(have_prefix?bridge_prefix.frame():0);
            bridge_prefix=prefix;have_prefix=true;out.bridge_future_frames+=family.frames()-prefix.frame();
            const auto status=replay.extend(prefix,family.frames(),candidate,path.labels,value);
            if(audit_bridge_replay){
                WidePrefixSnapshot oracle;const auto full=replay.restart(family.frames(),candidate,path.labels,oracle);
                ++out.bridge_full_replay_oracle_checks;
                if(full!=status||(full==BlockPointStatus::Valid&&oracle.logLikelihood()!=value.logLikelihood()))return BlockPointStatus::Invalid;
            }
            if(status==BlockPointStatus::Valid)log=value.logLikelihood();
            return status;
        };
        std::vector<size_t> starts{0};
        if(bridge_sweep){
            const size_t offsets=innovationBridgeSweepOffsets(family.frames());if(!offsets)return false;
            out.bridge_sweep_offset=size_t(blockOpenUniform(rng)*double(offsets));
            if(!innovationBridgeSweepStarts(family.frames(),out.bridge_sweep_offset,starts))return false;
        }
        for(size_t begin:starts){std::vector<double> moved;InnovationBridgeMoveAudit move;
            if(!innovationBridgeMove(replay.fixed().schedule(),path.input,path.log,rng,likelihood,moved,move,begin))return false;
            path.input=std::move(moved);if(move.accepted)path.log=move.proposed_log_likelihood;
            if(!bridge_sweep)out.bridge=move;
            else{
                out.bridge.proposals+=move.proposals;out.bridge.accepted+=move.accepted;out.bridge.outside_domain+=move.outside_domain;
                out.bridge.likelihood_calls+=move.likelihood_calls;out.bridge.proposed_squared_jump+=move.proposed_squared_jump;
                out.bridge.accepted_squared_jump+=move.accepted_squared_jump;out.bridge_sweep_moves.push_back(move);
            }
        }
    }
    if(!wideHistoryModelConditional(family,path.input,path.labels,model_logs,out.common.model_probability))return false;
    size_t model=0;if(!historyPgCategorical(model_logs,rng,model))return false;
    WideHistoryPgState next;if(!makeWideHistoryPgState(family,model,std::move(path.input),std::move(path.labels),next))return false;
    out.common.input_changed=next.input!=before.input;
    const size_t initial=replay.dimensionAt(0);out.common.initial_input_changed=initial&&!std::equal(before.input.begin(),before.input.begin()+initial,next.input.begin());
    out.common.labels_changed=next.labels!=before.labels;out.common.model_changed=model!=before.model;
    after=std::move(next);audit=std::move(out);random=rng;return true;
}
inline bool wideHistoryPgRecord(const WideHistoryPgFamily& family,const WideHistoryPgState& state,WideHistoryPgRecord& result){
    if(!family.valid()||state.model>=6||!std::isfinite(state.log_likelihood))return false;
    const auto& replay=*family.model(state.model).replay;WidePrefixSnapshot snapshot;
    if(replay.restart(family.frames(),state.input,state.labels,snapshot)!=BlockPointStatus::Valid||
       std::abs(snapshot.logLikelihood()-state.log_likelihood)>1e-8*(1+std::abs(state.log_likelihood)))return false;
    const auto value=replay.output(snapshot);if(value.status!=BlockPointStatus::Valid)return false;
    result={value.mean,value.covariance,state.model,state.labels};return true;
}
} // namespace test_local::relative_navigation::conditional_likelihood
