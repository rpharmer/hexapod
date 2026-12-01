#include "support/relative_navigation_wide_history_pg.hpp"
#include "support/relative_navigation_wide_history_summary.hpp"
#include "support/relative_navigation_chain_comparison.hpp"
#include "support/relative_navigation_independent_chain_executor.hpp"
#include <charconv>
#include <chrono>
#include <fstream>
#include <iostream>
#include <map>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
thread_local size_t checks{};void require(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
uint64_t sourceFingerprint(const json& raw,bool long_context){
    // Established long contexts use unsigned JSON integers; original short
    // cold traces use decimal strings. Keep each input format's strict law.
    return long_context?cl::contextUnsigned(raw.at("fixture_fnv64")):cl::contextMask(raw.at("stimulus_fnv1a64"));
}
uint64_t fingerprintBasis(bool long_context){return long_context?1469598103934665603ULL:14695981039346656037ULL;}
cl::ContinuousInputSettings settings(){cl::ContinuousInputSettings s;s.declared=true;s.faults=sc::settings().faults;
    const auto a=sc::continuousLoading(),b=sc::driftLoading();
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<2;++k){s.initial_covariance[i][j]+=a[i][k]*a[j][k];s.walk_density_covariance[i][j]+=b[i][k]*b[j][k];}
    return s;}
cl::HistoryPgFamily legacy(const sc::Fixture& fixture){cl::HistoryPgFamily family;family.stages.resize(fixture.records.size()/2);size_t n=0;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){const auto s=settings();cl::LatentTrajectory model(s,scenario,node,sc::nominal(0));const auto initial=model;
        for(unsigned end=2;end<=fixture.records.size();end+=2){require(model.declare(sc::plan(end)),"legacy plan invalid");
            for(unsigned i=end-1;i<=end;++i)require(model.predict(sc::nominal(i)),"legacy prediction invalid");
            for(unsigned i:{end,end-1})require(model.update(fixture.records[i-1],sc::time(end)),"legacy record invalid");
            auto& stage=family.stages[end/2-1];stage.nodes.push_back(cl::originalBlockNode(model,scenario.weight*node.weight,true));
            const auto replay=std::make_shared<const cl::ChronologicalLikelihood>(model,initial,s);require(replay->valid(),"legacy adapter invalid");
            if(n==0)stage.ids=replay->ids();else require(stage.ids==replay->ids(),"legacy IDs disagree");
            stage.fixed_evaluate.push_back([replay](const auto& input,uint64_t labels,const auto& ids){const auto value=replay->evaluate(input,labels,ids);
                return cl::HistoryPgFixedEvaluation{value.status,value.log_likelihood,value.record};});
        }++n;
    }
    require(cl::validHistoryPgFamily(family),"legacy family invalid");return family;
}
cl::OriginalFaultHistory labelHistory(const cl::WideHistoryPgFamily& family,uint64_t bits){cl::OriginalFaultHistory result;
    require(cl::OriginalFaultHistory::fromBits(family.model(0).replay->fixed().ids(),bits,result),"legacy label conversion failed");return result;}
void mhContracts(){
    for(uint64_t seed=1;seed<=80;++seed){
        std::vector<double> weights{-.2,-1.4,.3,-.8,.1};const size_t anchor=seed%weights.size();
        sc::Random actual{seed},expected{seed};auto q=std::vector<double>(weights.size(),0);q[anchor]=-INFINITY;size_t candidate=0;
        require(cl::historyPgCategorical(q,expected,candidate),"MH independent proposal failed");
        const double log_acceptance=std::min(0.,weights[candidate]+.4*double(candidate)-weights[anchor]-.4*double(anchor));
        const bool accept=std::log(cl::blockOpenUniform(expected))<log_acceptance;
        size_t selected=99,calls=0;cl::AncestorMhAudit audit;
        require(cl::ancestorUniformForcedMh(weights,anchor,actual,[&](size_t j,double& future){++calls;future=.4*double(j);return cl::BlockPointStatus::Valid;},selected,audit),"MH helper failed");
        require(selected==(accept?candidate:anchor)&&actual.state==expected.state,"MH target ratio/proposal/RNG mismatch");
        require(calls==2&&audit.proposals==1&&audit.full_future_evaluations==2&&std::abs(audit.log_acceptance-log_acceptance)<1e-14,"MH work/ratio audit mismatch");
    }
    for(auto status:{cl::BlockPointStatus::Valid,cl::BlockPointStatus::OutsideDomain,cl::BlockPointStatus::Invalid}){
        sc::Random rng{29111};const auto old=rng.state;size_t selected=991,calls=0;cl::AncestorMhAudit audit;audit.proposals=771;
        const bool ok=cl::ancestorUniformForcedMh(std::vector<double>{0,0},0,rng,[&](size_t j,double& future){++calls;future=j?-10000:0;return j?status:cl::BlockPointStatus::Valid;},selected,audit);
        if(status==cl::BlockPointStatus::Invalid)require(!ok&&rng.state==old&&selected==991&&audit.proposals==771,"invalid MH must roll back state/RNG/audit");
        else require(ok&&selected==0&&calls==2&&audit.accepted==0&&audit.outside_domain_proposals==size_t(status==cl::BlockPointStatus::OutsideDomain),"MH rejection must not redraw");
    }
    sc::Random rng{39012};size_t selected=99,calls=0;cl::AncestorMhAudit audit;
    require(cl::ancestorUniformForcedMh(std::vector<double>{0,-INFINITY},0,rng,[&](size_t j,double& future){++calls;require(j==0,"zero-weight ancestor was evaluated");future=0;return cl::BlockPointStatus::Valid;},selected,audit)&&selected==0&&calls==1&&audit.zero_weight_proposals==1,"zero-weight MH proposal must reject without redraw");
    const auto old=rng.state;selected=99;audit.proposals=77;
    require(!cl::ancestorUniformForcedMh(std::vector<double>{0,0},0,rng,[](size_t,double& future){future=NAN;return cl::BlockPointStatus::Valid;},selected,audit)&&rng.state==old&&selected==99&&audit.proposals==77,"NaN MH likelihood must reject transactionally");
}
void bridgeContracts(){
    const auto fixture=sc::generate(16,991123,sc::Profile::StochasticDrift);
    const cl::WideHistoryPgFamily family(settings(),fixture);const auto dense=legacy(fixture);
    size_t nonlinear_changes=0,accepted=0;std::array<size_t,13> blocks{};
    for(size_t model=0;model<6;++model){const auto& replay=*family.model(model).replay;
        auto labels=labelHistory(family,0x5555);std::vector<double> input(replay.dimensionAt(16));
        for(size_t j=0;j<input.size();++j)input[j]=.2*std::sin(double(j+1));
        cl::WideHistoryPgState state;require(cl::makeWideHistoryPgState(family,model,input,labels,state),"bridge reference invalid");
        for(size_t trial=0;trial<32;++trial){sc::Random rng{177133ULL^((trial+32*model)*0x9e3779b97f4a7c15ULL)};auto expected=rng;cl::InnovationBridgeMoveAudit audit;std::vector<double> moved;
            const auto begin=1+size_t(cl::blockOpenUniform(expected)*13.);cl::InnovationBridgeAuxiliary auxiliary{};
            for(double& x:auxiliary)x=expected.normal();
            double proposed=0;std::vector<double> candidate;
            require(cl::innovationBridgeMove(replay.fixed().schedule(),input,state.log_likelihood,rng,
                [&](size_t first,const auto& path,double& log){require(first==begin,"bridge schedule depends on likelihood");candidate=path;
                    cl::WidePrefixSnapshot full;const auto status=replay.restart(16,path,labels,full);
                    const auto oracle=dense.stages.back().fixed_evaluate[model](path,0x5555,dense.stages.back().ids);
                    require(oracle.status==status,"bridge original dense status mismatch");
                    if(status==cl::BlockPointStatus::Valid){log=proposed=full.logLikelihood();require(std::abs(log-oracle.log_likelihood)<1e-9,"bridge original dense likelihood mismatch");}
                    return status;},moved,audit),"bridge original target move failed");
            const bool accept=std::log(cl::blockOpenUniform(expected))<(audit.outside_domain?-INFINITY:std::min(0.,proposed-state.log_likelihood));
            require(rng.state==expected.state&&audit.begin_frame==begin&&audit.end_frame==begin+3&&audit.accepted==size_t(accept),"bridge likelihood MH/RNG mismatch");
            require(audit.likelihood_calls==1&&audit.proposals==1&&audit.proposed_coefficients==auxiliary,"bridge proposal audit mismatch");
            require(moved==(accept?candidate:input),"bridge rejection/acceptance changed wrong path");
            double prior_old=0,prior_new=0,forward=0,reverse=0;
            for(double x:input)prior_old-=.5*x*x;
            for(double x:candidate)prior_new-=.5*x*x;
            for(double x:audit.proposed_coefficients)forward-=.5*x*x;
            for(double x:audit.before_coefficients)reverse-=.5*x*x;
            require(std::abs((prior_new+state.log_likelihood+reverse)-(prior_old+state.log_likelihood+forward))<1e-12,"bridge original Gaussian cancellation invalid");
            for(size_t j=0;j<input.size();++j)if(j<audit.begin_coordinate||j>=audit.begin_coordinate+8)require(candidate[j]==input[j],"bridge changed original complement/initial input");
            nonlinear_changes+=std::abs(proposed-state.log_likelihood)>1e-6;accepted+=accept;++blocks.at(begin-1);
        }
        for(auto status:{cl::BlockPointStatus::OutsideDomain,cl::BlockPointStatus::Invalid,cl::BlockPointStatus::Valid}){
            sc::Random rng{819};const auto old=rng.state;std::vector<double> out{771};cl::InnovationBridgeMoveAudit audit;audit.proposals=991;size_t calls=0;
            const bool ok=cl::innovationBridgeMove(replay.fixed().schedule(),input,state.log_likelihood,rng,[&](size_t,const auto&,double& log){++calls;log=NAN;return status;},out,audit);
            if(status==cl::BlockPointStatus::OutsideDomain)require(ok&&out==input&&audit.outside_domain==1&&audit.accepted==0&&calls==1&&rng.state!=old,"bridge domain zero redrawn or misclassified");
            else require(!ok&&out==std::vector<double>{771}&&audit.proposals==991&&rng.state==old&&calls==1,"bridge numerical failure not transactional");
        }
        for(bool mh:{false,true}){sc::Random rng{18931+model};cl::WideHistoryPgState next;cl::WideHistoryPgAudit audit;
            require(cl::scanWideHistoryPg(family,8,state,rng,next,audit,true,mh,mh,true,true),"integrated bridge scan failed");
            require(audit.bridge.proposals==1&&audit.bridge_full_replay_oracle_checks==1,"bridge skipped complete continuation oracle");
            std::vector<double> logs,probability;
            require(cl::wideHistoryModelConditional(family,next.input,next.labels,logs,probability)&&probability==audit.common.model_probability,"bridge used stale pre-move model Gibbs diagnostics");
            cl::WideHistoryPgRecord record;require(cl::wideHistoryPgRecord(family,next,record),"bridge stale output likelihood/moments");
            require(cl::scanWideHistoryPg(family,8,state,rng,next,audit,true,mh,mh,true,true,true),"integrated bridge sweep failed");
            std::vector<size_t> starts;require(cl::innovationBridgeSweepStarts(16,audit.bridge_sweep_offset,starts),"sweep offset invalid");
            require(audit.bridge_sweep_moves.size()==starts.size()&&audit.bridge_full_replay_oracle_checks==starts.size()&&audit.bridge.proposals==starts.size(),"sweep lost local correction/oracle");
            size_t accepts=0;
            for(size_t j=0;j<starts.size();++j){const auto& move=audit.bridge_sweep_moves[j];accepts+=move.accepted;
                require(move.begin_frame==starts[j]&&move.begin_coordinate==2*starts[j],"sweep changed original coordinate mapping");
                if(j){const auto& previous=audit.bridge_sweep_moves[j-1];
                    require(move.old_log_likelihood==(previous.accepted?previous.proposed_log_likelihood:previous.old_log_likelihood),"sweep reused stale pre-move likelihood");}
            }
            require(audit.bridge.accepted==accepts&&audit.bridge_prefix_frames==starts.back()-1,"sweep did not reuse only current valid original prefix");
            require(cl::wideHistoryModelConditional(family,next.input,next.labels,logs,probability)&&probability==audit.common.model_probability&&cl::wideHistoryPgRecord(family,next,record),"sweep stale model conditional/output");
        }
    }
    require(nonlinear_changes>0&&accepted>0,"bridge fixture failed to exercise nonlinear change/acceptance");
    require(std::all_of(blocks.begin(),blocks.end(),[](size_t n){return n>0;}),"bridge schedule did not exercise every sliding block");
    auto unsupported=settings();unsupported.walk_density_covariance={};
    const cl::WideHistoryPgFamily no_process(unsupported,fixture);require(no_process.valid(),"zero-rank original model unexpectedly invalid");
    const auto& replay=*no_process.model(0).replay;cl::WideHistoryPgState state,next;
    require(cl::makeWideHistoryPgState(no_process,0,std::vector<double>(replay.dimensionAt(16)),labelHistory(no_process,0),state),"zero-rank reference invalid");
    sc::Random rng{8113};const auto previous=rng.state;next.input={771};cl::WideHistoryPgAudit audit;audit.bridge.proposals=991;
    require(!cl::scanWideHistoryPg(no_process,4,state,rng,next,audit,true,false,false,true)&&rng.state==previous&&next.input==std::vector<double>{771}&&audit.bridge.proposals==991,"unsupported bridge shape must roll back whole scan");
}
void jointRootContracts(){
    size_t cross_futures=0,cross_changes=0;std::array<size_t,6> proposed{};
    for(unsigned frames:{4U,16U})for(auto profile:{sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps}){
        const auto fixture=sc::generate(frames,991123,profile);const cl::WideHistoryPgFamily family(settings(),fixture);const auto dense=legacy(fixture);
        const auto& schedule=*family.model(0).replay;
        for(size_t model=0;model<6;++model)for(bool mh:{false,true})for(bool bridge:{false,true}){
            cl::WideHistoryPgState state,next;const uint64_t bits=cl::historyPgMask(0x5555,schedule.fixed().ids().size());
            require(cl::makeWideHistoryPgState(family,model,std::vector<double>(schedule.dimensionAt(frames)),labelHistory(family,bits),state),"joint-root reference invalid");
            sc::Random rng{91731ULL^((model+6*size_t(mh)+12*size_t(bridge))*0x9e3779b97f4a7c15ULL)};auto cached_rng=rng;cl::WideHistoryPgAudit audit;
            require(cl::scanWideHistoryPg(family,4,state,rng,next,audit,true,mh,true,bridge,bridge,bridge,true),"joint-root complete scan failed");
            if(mh){
                cl::WideHistoryPgState cached;cl::WideHistoryPgAudit cached_audit;
                // An accepted caller-roundoff perturbation must not seed the memo.
                auto rounded=state;rounded.log_likelihood=std::nextafter(state.log_likelihood,INFINITY);
                require(cl::scanWideHistoryPg(family,4,rounded,cached_rng,cached,cached_audit,true,true,true,bridge,bridge,bridge,true,true),"memoized joint-root scan failed");
                require(cached_rng.state==rng.state&&cached.model==next.model&&cached.input==next.input&&cached.labels==next.labels&&cached.log_likelihood==next.log_likelihood,"complete memo changed original target/output/RNG");
                require(cached_audit.common.reference_log_increments==audit.common.reference_log_increments&&cached_audit.common.model_probability==audit.common.model_probability&&
                    cached_audit.requested_future_frames==audit.requested_future_frames&&cached_audit.common.ancestor_sampling_evaluations==audit.common.ancestor_sampling_evaluations,"memo changed logical work/weights");
                require(cached_audit.full_path_memo_hits>0&&cached_audit.full_path_memo_hits+cached_audit.full_path_memo_misses==cached_audit.common.ancestor_sampling_evaluations&&
                    cached_audit.executed_future_frames<audit.executed_future_frames&&cached_audit.mh_full_replay_oracle_checks==cached_audit.common.ancestor_sampling_evaluations,"memo skipped hit/miss restart oracle or did not reduce execution");
            }
            require(audit.root_models.size()==4&&audit.root_models.front()==model,"joint-root lost conditioned root or forced six-node quota");
            for(size_t n:audit.root_models){require(n<6,"joint-root invalid proposed model");++proposed[n];}
            cross_futures+=audit.cross_model_future_evaluations;cross_changes+=audit.cross_model_ancestor_changes;
            require(audit.mh_full_replay_oracle_checks==audit.common.ancestor_sampling_evaluations,"joint-root skipped provider restart oracle");
            require(std::accumulate(audit.future_evaluations_by_model.begin(),audit.future_evaluations_by_model.end(),size_t{})==audit.common.ancestor_sampling_evaluations,"joint-root future model accounting");
            for(const auto& a:audit.joint_root_future_oracles){
                require(a.parent_model<6&&a.reference_model<6,"joint-root future mapping invalid");
                uint64_t labels=0;require(a.joined_labels.toBits(labels),"joint-root dense label conversion failed");
                const auto full=dense.stages.back().fixed_evaluate[a.parent_model](a.joined_input,labels,dense.stages.back().ids);
                require(full.status==cl::BlockPointStatus::Valid&&std::abs(full.log_likelihood-a.full_log_likelihood)<1e-9,"joint-root future disagrees with independent dense all-model oracle");
                const auto& provider=*family.model(a.parent_model).replay;const auto& stage=dense.stages.at(a.frame/2-1);
                auto input=a.joined_input;input.resize(provider.dimensionAt(a.frame));
                const auto prefix=stage.fixed_evaluate[a.parent_model](input,cl::historyPgMask(labels,stage.ids.size()),stage.ids);
                require(prefix.status==cl::BlockPointStatus::Valid&&std::abs(prefix.log_likelihood-a.prefix_log_likelihood)<1e-9,"joint-root prefix model/cache mismatch");
                double suffix=0;const auto p=family.faults(a.parent_model).probability;
                for(size_t j=stage.ids.size();j<a.joined_labels.size();++j)suffix+=std::log(a.joined_labels.values()[j]?p:1-p);
                require(std::abs(suffix-a.suffix_log_prior)<1e-12&&std::abs(a.log_ratio-(full.log_likelihood-prefix.log_likelihood+suffix))<1e-9,"joint-root full future density/prior mismatch");
            }
            uint64_t labels=0;require(next.labels.toBits(labels),"joint-root output labels truncated");
            std::vector<double> logs,masses;require(cl::wideHistoryModelConditional(family,next.input,next.labels,logs,masses)&&masses==audit.common.model_probability,"joint-root terminal model Gibbs stale after bridge");
            for(size_t n=0;n<6;++n){const auto original=dense.stages.back().fixed_evaluate[n](next.input,labels,dense.stages.back().ids);double prior=0;
                require(next.labels.logPrior(family.faults(n).probability,prior),"joint-root prior invalid");
                require(original.status==cl::BlockPointStatus::Valid&&std::abs(logs[n]-(std::log(family.model(n).probability)+prior+original.log_likelihood))<1e-9,"joint-root all-six terminal conditional mismatch");}
            cl::WideHistoryPgRecord record;require(cl::wideHistoryPgRecord(family,next,record),"joint-root output stale");
        }
        cl::WidePrefixSnapshot prefix,sentinel;
        auto labels=labelHistory(family,0);auto input=std::vector<double>(schedule.dimensionAt(2));cl::OriginalFaultHistory first;
        require(labels.prefix(schedule.idsAt(2).size(),first)&&schedule.restart(2,input,first,prefix)==cl::BlockPointStatus::Valid,"wrong-model control prefix invalid");
        require(family.model(1).replay->extend(prefix,frames,std::vector<double>(schedule.dimensionAt(frames)),labels,sentinel)==cl::BlockPointStatus::Invalid,"joint-root wrong-owner cache must be invalid, not zero");
    }
    require(cross_futures>0&&cross_changes>0&&std::all_of(proposed.begin(),proposed.end(),[](size_t n){return n>0;}),"joint-root contracts did not exercise all models/cross-model joins");
    cl::OriginalFaultHistory prefix,full,bad;
    require(cl::OriginalFaultHistory::make({1},{1},prefix)&&cl::OriginalFaultHistory::make({1,2,3},{1,0,1},full),"suffix prior control invalid");
    for(double p:{.01,.15,.8}){double value=771;require(cl::wideHistorySuffixLogPrior(prefix,full,p,value)&&std::abs(value-std::log((1-p)*p))<1e-12,"model-dependent suffix helper incorrect");}
    require(cl::OriginalFaultHistory::make({1},{0},bad),"mismatch control invalid");double value=771;
    require(!cl::wideHistorySuffixLogPrior(bad,full,.15,value)&&value==771,"suffix helper accepted mismatched prefix");
}
void contracts(){size_t paired_scans=0,initial_changes=0;mhContracts();bridgeContracts();jointRootContracts();
    require(fingerprintBasis(true)==1469598103934665603ULL&&fingerprintBasis(false)==14695981039346656037ULL,"established fingerprint bases changed");
    auto long_fixture=sc::generate(512,771263,sc::Profile::StochasticDrift);uint64_t old_hash=fingerprintBasis(true);sc::hashFixture(old_hash,long_fixture);
    require(old_hash==8136043053570179591ULL,"established long fixture fingerprint mismatch");
    require(sourceFingerprint(json{{"fixture_fnv64",uint64_t(8136043053570179591ULL)}},true)==8136043053570179591ULL,"long numeric fingerprint rejected");
    require(sourceFingerprint(json{{"stimulus_fnv1a64","8136043053570179591"}},false)==8136043053570179591ULL,"short string fingerprint changed");
    for(const json& value:{json("8136043053570179591"),json(-1),json(1.25),json(true)}){
        bool rejected=false;try{(void)sourceFingerprint(json{{"fixture_fnv64",value}},true);}catch(const std::exception&){rejected=true;}
        require(rejected,"malformed long fingerprint accepted");
    }
    for(unsigned frames:{4U,16U})for(auto profile:{sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps})for(bool ancestor_sampling:{false,true}){
        const auto fixture=sc::generate(frames,991123,profile);const auto old=legacy(fixture);const cl::WideHistoryPgFamily wide(settings(),fixture);require(wide.valid(),"wide family invalid");
        const size_t dimension=wide.model(0).replay->dimensionAt(frames);const uint64_t bits=cl::historyPgMask(0x55,old.stages.back().ids.size());
        cl::HistoryPgState a;cl::WideHistoryPgState b;
        require(cl::makeHistoryPgState(old,3,std::vector<double>(dimension),bits,a)&&cl::makeWideHistoryPgState(wide,3,std::vector<double>(dimension),labelHistory(wide,bits),b),"paired start invalid");
        sc::Random x{719929+frames+uint64_t(ancestor_sampling)},y=x;
        for(size_t i=0;i<(frames==4?24:8);++i){cl::HistoryPgState an;cl::WideHistoryPgState bn;cl::HistoryPgAudit aa;cl::WideHistoryPgAudit ba;
            require(cl::scanHistoryPg(old,8,a,x,an,aa,ancestor_sampling)&&cl::scanWideHistoryPg(wide,8,b,y,bn,ba,ancestor_sampling),"paired scan failed");
            uint64_t converted=0;require(bn.labels.toBits(converted)&&converted==an.labels,"wide scan changed legacy labels");
            require(an.model==bn.model&&an.input==bn.input&&an.log_likelihood==bn.log_likelihood&&x.state==y.state,"wide scan changed same-stream legacy path/model/RNG");
            require(aa.model_probability==ba.common.model_probability&&aa.reference_log_increments==ba.common.reference_log_increments,"wide scan changed conditional weights");
            require(aa.candidates==ba.common.candidates&&aa.domain_zeros==ba.common.domain_zeros&&aa.ancestor_sampling_evaluations==ba.common.ancestor_sampling_evaluations,"wide scan changed candidate accounting");
            cl::BlockRecord ar;cl::WideHistoryPgRecord br;require(cl::historyPgRecord(old,an,ar)&&cl::wideHistoryPgRecord(wide,bn,br),"paired current-state export failed");
            require(ar.mean==br.mean&&ar.covariance==br.covariance&&ar.node==br.node,"wide current Gaussian export changed");
            initial_changes+=ba.common.initial_input_changed;++paired_scans;a=std::move(an);b=std::move(bn);
        }
        auto invalid=b;invalid.log_likelihood=NAN;const auto rng=y.state;auto sentinel=b;cl::WideHistoryPgAudit audit;audit.common.candidates=991;
        require(!cl::scanWideHistoryPg(wide,8,invalid,y,sentinel,audit,true)&&y.state==rng&&sentinel.input==b.input&&audit.common.candidates==991,"invalid cache did not reject transactionally");
    }
    require(initial_changes>0,"wide sampler never refreshed old initial uncertainty");
    // Long-law plumbing only. These are NOT a mixing or posterior screen.
    for(auto profile:{sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps}){
        const auto fixture=sc::generate(512,991123,profile);const cl::WideHistoryPgFamily family(settings(),fixture);require(family.valid(),"long family invalid");
        const auto& replay=*family.model(0).replay;cl::OriginalFaultHistory labels;
        require(cl::OriginalFaultHistory::make(replay.fixed().ids(),std::vector<uint8_t>(replay.fixed().ids().size()),labels),"long labels invalid");
        cl::WideHistoryPgState state;require(cl::makeWideHistoryPgState(family,0,std::vector<double>(replay.dimensionAt(512)),labels,state),"long reference invalid");
        for(bool ancestor_sampling:{false,true}){sc::Random rng{819931+uint64_t(ancestor_sampling)};cl::WideHistoryPgState next;cl::WideHistoryPgAudit audit;
            require(cl::scanWideHistoryPg(family,2,state,rng,next,audit,ancestor_sampling),"long conditional SMC/model scan failed");
            require(next.input.size()==replay.dimensionAt(512)&&next.labels.ids()==replay.fixed().ids()&&next.labels.size()>64,"long scan truncated input/labels");
            require(audit.common.reference_retained==256&&audit.common.candidates==512&&audit.requested_prefix_frames==1024,"incremental scan did not honor per-frame work budget");
            require(!ancestor_sampling||audit.common.ancestor_sampling_evaluations>0,"full-future AS omitted on long scan");
            cl::WideHistoryPgRecord record;require(cl::wideHistoryPgRecord(family,next,record)&&record.labels==next.labels,"long conditional export lost labels");
        }
        sc::Random rng{992111};cl::WideHistoryPgState next;cl::WideHistoryPgAudit audit;
        require(cl::scanWideHistoryPg(family,8,state,rng,next,audit,true,true,true),"long exact MH-AS scan failed");
        require(audit.mh_proposals==255&&audit.mh_accepts==audit.common.reference_ancestor_changes&&audit.common.ancestor_sampling_evaluations<=510,"MH-AS full-future work bound or acceptance audit changed");
        require(audit.mh_full_replay_oracle_checks==audit.common.ancestor_sampling_evaluations,"MH-AS skipped full original replay oracle checks");
        cl::WideHistoryPgRecord record;require(cl::wideHistoryPgRecord(family,next,record)&&record.labels.size()>64,"MH-AS long export lost original history");
        const auto old=rng.state;auto sentinel=next;audit.mh_proposals=771;
        require(!cl::scanWideHistoryPg(family,8,next,rng,sentinel,audit,false,true)&&rng.state==old&&audit.mh_proposals==771,"MH-AS without AS must reject transactionally");
        require(!cl::scanWideHistoryPg(family,8,next,rng,sentinel,audit,true,false,false,false,false,false,false,true)&&rng.state==old&&audit.mh_proposals==771&&sentinel.input==next.input,"memo without MH-AS must reject transactionally");
        auto invalid=next;invalid.input.back()=NAN;
        require(!cl::scanWideHistoryPg(family,8,invalid,rng,sentinel,audit,true,true,false,false,false,false,true,true)&&rng.state==old&&audit.mh_proposals==771&&sentinel.input==next.input,"memoized invalid initial state must roll back RNG/state/audit");
        require(cl::scanWideHistoryPg(family,4,state,rng,next,audit,true,true,false,true,true)&&audit.bridge_full_replay_oracle_checks==1&&audit.bridge.proposals==1,"long bridge full continuation failed");
        require(next.input.size()==1026&&next.labels.size()>64,"long bridge truncated original history");
        require(cl::scanWideHistoryPg(family,4,state,rng,next,audit,true,true,false,true,true,true)&&
            audit.bridge_full_replay_oracle_checks==audit.bridge.proposals&&audit.bridge.proposals>=127&&audit.bridge.proposals<=128,"long sweep full continuation failed");
        require(audit.bridge_prefix_frames==audit.bridge_sweep_moves.back().begin_frame-1&&next.input.size()==1026&&next.labels.size()>64,"long sweep dropped current prefix/original history");
        struct ParallelResult {bool ok{};cl::WideHistoryPgState state;cl::WideHistoryPgRecord record;cl::WideHistoryPgAudit audit;uint64_t rng{};};
        for(bool joint:{false,true}){const auto run=[&](size_t index,bool memo){sc::Random local{817219ULL^(index*0x9e3779b97f4a7c15ULL)};ParallelResult value;
            value.ok=cl::scanWideHistoryPg(family,4,state,local,value.state,value.audit,true,true,joint,true,true,true,joint,memo)&&
                cl::wideHistoryPgRecord(family,value.state,value.record);value.rng=local.state;return value;};
        std::array<ParallelResult,4> serial,parallel;for(size_t c=0;c<4;++c)serial[c]=run(c,false);
        cl::runIndependentFourChains<ParallelResult>([&](size_t c){return run(c,true);},parallel);
        for(size_t c=0;c<4;++c){const auto& a=serial[c];const auto& b=parallel[c];
            require(a.ok&&b.ok&&a.rng==b.rng,"parallel original long scan failed/changed RNG");
            require(a.state.model==b.state.model&&a.state.input==b.state.input&&a.state.labels==b.state.labels&&a.state.log_likelihood==b.state.log_likelihood,"parallel original long history/model changed");
            require(a.record.mean==b.record.mean&&a.record.covariance==b.record.covariance&&a.audit.common.model_probability==b.audit.common.model_probability,"parallel original Gaussian/model output changed");
            require(a.audit.bridge_full_replay_oracle_checks==b.audit.bridge_full_replay_oracle_checks&&b.audit.bridge_full_replay_oracle_checks==b.audit.bridge.proposals,"parallel skipped original continuation oracle");
            require(b.audit.full_path_memo_hits>0&&b.audit.full_path_memo_hits+b.audit.full_path_memo_misses==b.audit.common.ancestor_sampling_evaluations&&
                a.audit.common.ancestor_sampling_evaluations==b.audit.common.ancestor_sampling_evaluations&&a.audit.requested_future_frames==b.audit.requested_future_frames&&
                a.audit.executed_future_frames>b.audit.executed_future_frames,"parallel long memo changed logical work or did not reuse exact paths");
            if(joint)require(a.audit.root_models==b.audit.root_models&&a.audit.cross_model_ancestor_changes==b.audit.cross_model_ancestor_changes&&a.audit.future_evaluations_by_model==b.audit.future_evaluations_by_model,"parallel joint-root model ownership changed");
        }
        }
    }
    std::vector<uint64_t> ids(512);for(size_t i=0;i<ids.size();++i)ids[i]=i+1;
    std::vector<std::vector<cl::WideHistoryPgRecord>> records(4);
    for(size_t c=0;c<4;++c)for(size_t i=0;i<64;++i){cl::WideHistoryPgRecord record;record.node=c;
        auto bits=std::vector<uint8_t>(ids.size());bits.at(511)=c%2;
        require(cl::OriginalFaultHistory::make(ids,bits,record.labels),"wide summary labels");records[c].push_back(record);}
    const auto summary=cl::summarizeWideHistory(records,ids);require(summary.computed&&summary.label_probability.size()==512&&summary.label_probability.back()==.5,"wide summary truncated a late label");
    require(summary.state.label_probability.empty(),"wide state-only pack unexpectedly encoded a truncated bitmask");
    std::cout<<json{{"passed",true},{"checks",checks},{"paired_same_stream_scans",paired_scans},{"initial_input_changes",initial_changes},
        {"long_frames",512},{"long_plumbing_scans",4},{"mh_long_plumbing_scans",2},{"bridge_long_plumbing_scans",2},{"bridge_sweep_long_plumbing_scans",2},{"parallel_original_long_scan_pairs",8},{"joint_root_original_long_scan_pairs",8},{"joint_root_dense_oracles_verified",true},{"full_path_memo_original_long_pairs",16},{"mixing_qualified",false},{"production_connected",false}}.dump()<<'\n';
}
uint64_t number(const std::string& text){uint64_t value=0;const auto parsed=std::from_chars(text.data(),text.data()+text.size(),value);
    require(!text.empty()&&parsed.ec==std::errc{}&&parsed.ptr==text.data()+text.size()&&std::to_string(value)==text,"canonical unsigned decimal required");return value;}
json encodedLabels(const cl::OriginalFaultHistory& history){json out=json::array();for(uint8_t value:history.values())out.push_back(value!=0);return out;}
json metric(const cl::BlockMetric& m){return {{"classical_split_rhat",m.split_rhat},{"batch_MCSE_diagnostic",m.batch_mc_se},{"batch_ESS_diagnostic",m.batch_ess},{"constant",m.constant}};}
json encodedBridge(const cl::InnovationBridgeMoveAudit& b){return {{"begin_frame",b.begin_frame},{"end_frame",b.end_frame},{"begin_coordinate",b.begin_coordinate},
    {"before_coefficients",b.before_coefficients},{"proposed_coefficients",b.proposed_coefficients},{"accepted",b.accepted!=0},{"outside_domain",b.outside_domain!=0},
    {"old_log_likelihood",b.old_log_likelihood},{"proposed_log_likelihood",b.outside_domain?json(nullptr):json(b.proposed_log_likelihood)},
    {"log_acceptance",b.outside_domain?json(nullptr):json(b.log_acceptance)},{"proposed_squared_jump",b.proposed_squared_jump},{"accepted_squared_jump",b.accepted_squared_jump}};}
void experiment(const std::map<std::string,std::string>& args){
    const auto began=std::chrono::steady_clock::now();const bool long_context=args.contains("--history");const auto source=args.at(long_context?"--history":"--source");
    std::ifstream stream(source);require(bool(stream),"input unavailable");const json raw=json::parse(stream);
    const uint64_t steps=cl::contextUnsigned(raw.at(long_context?"frames":"steps")),data_seed=cl::contextUnsigned(raw.at(long_context?"truth_seed":"seed"));
    const std::string source_profile=raw.at("profile").get<std::string>();
    require(long_context?(steps==512&&raw.at("case")=="rbpf_long_history_computational_repeats_v1"&&
            (source_profile=="stochastic_drift"||source_profile=="stochastic_drift_gaps")):
            (steps>=4&&steps<=64&&steps%2==0&&(source_profile=="drift"||source_profile=="missing")),"unsupported original context");
    const bool missing=source_profile=="missing"||source_profile=="stochastic_drift_gaps";
    const auto fixture=sc::generate(unsigned(steps),data_seed,missing?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);
    uint64_t fingerprint=fingerprintBasis(long_context);sc::hashFixture(fingerprint,fixture);
    uint64_t canonical_fingerprint=fingerprintBasis(false);sc::hashFixture(canonical_fingerprint,fixture);
    require(sourceFingerprint(raw,long_context)==fingerprint,"source stimulus mismatch");
    cl::CollapsedRunRecords reference;
    if(!long_context)reference=cl::validatedCollapsedRecords(raw);
    else require(raw.at("checkpoints").back().at("truth")==json(fixture.truth.back()),"long diagnostic truth mismatch");
    const cl::WideHistoryPgFamily family(settings(),fixture);require(family.valid(),"wide family invalid");
    const auto& replay=*family.model(0).replay;const auto& ids=replay.fixed().ids();
    if(!long_context)require(raw.at("packet_ids")==json(ids),"raw packet identity mismatch");
    const json provenance{{"context_fingerprint_basis",std::to_string(fingerprintBasis(long_context))},
        {"stimulus_fnv1a64",std::to_string(fingerprint)},{"canonical_stimulus_fnv1a64",std::to_string(canonical_fingerprint)}};
    if(args.contains("--validate-context")){
        auto out=provenance;out.update(json{{"context_valid",true},{"sampling_performed",false},{"steps",steps},
            {"complete_labels",ids.size()},{"input_dimension",replay.dimensionAt(steps)},
            {"held_out_opened",false},{"production_connected",false}});
        std::cout<<out.dump()<<'\n';return;
    }
    const size_t particles=number(args.at("--particles")),draws=number(args.at("--draws")),warmup=number(args.at("--warmup"));const uint64_t root=number(args.at("--root"));
    require(particles>=2&&particles<=256&&draws>=64&&draws<=8192&&warmup<=8192,"offline budget outside contract");
    const bool ancestor_sampling=args.contains("--ancestor-sampling"),mh_ancestor=args.contains("--mh-ancestor"),innovation_bridge=args.contains("--innovation-bridge"),bridge_sweep=args.contains("--bridge-sweep"),parallel_chains=args.contains("--parallel-chains"),joint_root=args.contains("--joint-root"),full_path_memo=args.contains("--full-path-memo");uint64_t gap=0;
    require(cl::temperatureStreamAudit(root,4,2,data_seed,gap),"role reservation collision; do not seed-search");
    const std::array<size_t,4> starts{0,2,3,5};std::vector<std::vector<cl::WideHistoryPgRecord>> records(4);json traces=json::array(),chain_audit=json::array();
    struct ChainResult {std::vector<cl::WideHistoryPgRecord> records;json trace,audit;};
    const auto run=[&](size_t c){ChainResult result;const uint64_t seed=cl::temperatureRoleSeed(root,unsigned(c),0);sc::Random rng{seed};cl::OriginalFaultHistory initial_labels;
        require(cl::OriginalFaultHistory::make(ids,std::vector<uint8_t>(ids.size(),c%2?1:0),initial_labels),"dispersed labels invalid");cl::WideHistoryPgState state;
        require(cl::makeWideHistoryPgState(family,starts[c],std::vector<double>(replay.dimensionAt(steps)),initial_labels,state),"dispersed start invalid");
        size_t initial_changes=0,input_changes=0,label_changes=0,model_changes=0,zeros=0,as_calls=0,as_changes=0,prefix_frames=0,future_frames=0,mh_proposals=0,mh_accepts=0,mh_zero=0,mh_domain=0,bridge_proposals=0,bridge_accepts=0,bridge_domain=0,bridge_calls=0,memo_hits=0,memo_misses=0,executed_future_frames=0;json rows=json::array();
        for(size_t iteration=0;iteration<warmup+draws;++iteration){cl::WideHistoryPgState next;cl::WideHistoryPgAudit audit;
            require(cl::scanWideHistoryPg(family,particles,state,rng,next,audit,ancestor_sampling,mh_ancestor,false,innovation_bridge,false,bridge_sweep,joint_root,full_path_memo),"wide conditional-SMC/Gibbs scan failed");
            cl::WideHistoryPgRecord record;require(cl::wideHistoryPgRecord(family,next,record),"wide conditional output invalid");
            const auto& a=audit.common;initial_changes+=a.initial_input_changed;input_changes+=a.input_changed;label_changes+=a.labels_changed;model_changes+=a.model_changed;zeros+=a.domain_zeros;
            as_calls+=a.ancestor_sampling_evaluations;as_changes+=a.reference_ancestor_changes;prefix_frames+=audit.requested_prefix_frames;future_frames+=audit.requested_future_frames;
            memo_hits+=audit.full_path_memo_hits;memo_misses+=audit.full_path_memo_misses;executed_future_frames+=audit.executed_future_frames;
            mh_proposals+=audit.mh_proposals;mh_accepts+=audit.mh_accepts;mh_zero+=audit.mh_zero_weight_proposals;mh_domain+=audit.mh_outside_domain_proposals;
            const auto& b=audit.bridge;bridge_proposals+=b.proposals;bridge_accepts+=b.accepted;bridge_domain+=b.outside_domain;bridge_calls+=b.likelihood_calls;
            json labels=encodedLabels(next.labels);if(ids.size()<=64){uint64_t bits=0;require(next.labels.toBits(bits),"legacy label export failed");labels=std::to_string(bits);}
            rows.push_back({{"iteration",iteration},{"retained",iteration>=warmup},{"model",next.model},{"labels",labels},{"all_raw_fault_labels",encodedLabels(next.labels)},
                {"input_innovations",next.input},{"mean",record.mean},{"motion_covariance",record.covariance},{"log_likelihood",next.log_likelihood},
                {"initial_input_changed",a.initial_input_changed},{"model_probability",a.model_probability}});
            if(innovation_bridge&&!bridge_sweep)rows.back()["innovation_bridge_move"]=encodedBridge(b);
            if(bridge_sweep){auto moves=json::array();for(const auto& move:audit.bridge_sweep_moves)moves.push_back(encodedBridge(move));
                rows.back()["innovation_bridge_sweep_moves"]=std::move(moves);rows.back()["innovation_bridge_sweep_offset"]=audit.bridge_sweep_offset;
                rows.back()["bridge_prefix_frames"]=audit.bridge_prefix_frames;rows.back()["bridge_future_frames"]=audit.bridge_future_frames;}
            if(joint_root)rows.back()["joint_root_audit"]={{"reference_model",state.model},{"proposed_root_models",audit.root_models},
                {"selected_path_model_before_bridge_and_terminal_Gibbs",audit.selected_root_model},{"cross_model_future_evaluations",audit.cross_model_future_evaluations},
                {"cross_model_ancestor_changes",audit.cross_model_ancestor_changes},{"future_evaluations_by_model",audit.future_evaluations_by_model}};
            if(full_path_memo)rows.back()["full_path_memo_audit"]={{"hits",audit.full_path_memo_hits},{"misses",audit.full_path_memo_misses},
                {"executed_future_frames",audit.executed_future_frames},{"requested_future_frames",audit.requested_future_frames},
                {"requested_evaluations",audit.common.ancestor_sampling_evaluations}};
            if(iteration>=warmup)result.records.push_back(record);
            state=std::move(next);
        }
        json initial=encodedLabels(initial_labels);if(ids.size()<=64){uint64_t bits=0;require(initial_labels.toBits(bits),"initial legacy labels invalid");initial=std::to_string(bits);}
        result.trace={{"chain",c},{"rows",std::move(rows)}};result.audit={{"chain",c},{"sampling_seed",std::to_string(seed)},{"initial_model",starts[c]},{"initial_labels",initial},
            {"initial_input_changes",initial_changes},{"input_changes",input_changes},{"label_changes",label_changes},{"model_changes",model_changes},{"domain_zeros",zeros},
            {"full_future_ancestor_evaluations",as_calls},{"reference_ancestor_changes",as_changes},{"requested_prefix_frames",prefix_frames},{"requested_future_frames",future_frames},
            {"mh_proposals",mh_proposals},{"mh_accepts",mh_accepts},{"mh_zero_weight_proposals",mh_zero},{"mh_outside_domain_proposals",mh_domain},
            {"bridge_proposals",bridge_proposals},{"bridge_accepts",bridge_accepts},{"bridge_domain_zeros",bridge_domain},{"bridge_likelihood_calls",bridge_calls}};
        if(full_path_memo)result.audit["full_path_memo_audit"]={{"hits",memo_hits},{"misses",memo_misses},{"executed_future_frames",executed_future_frames},
            {"requested_future_frames",future_frames},{"requested_evaluations",as_calls}};
        return result;
    };
    std::array<ChainResult,4> completed;
    if(parallel_chains)cl::runIndependentFourChains<ChainResult>(run,completed);
    else for(size_t c=0;c<4;++c)completed[c]=run(c);
    for(size_t c=0;c<4;++c){records[c]=std::move(completed[c].records);traces.push_back(std::move(completed[c].trace));chain_audit.push_back(std::move(completed[c].audit));}
    const auto summary=cl::summarizeWideHistory(records,ids);require(summary.computed,"wide summary invalid");const auto& posterior=summary.state;
    const auto& truth=fixture.truth.back();json axes=json::array(),label_diagnostics=json::array();double mean_error=0,cdf_error=0;
    for(size_t i=0;i<15;++i){const double left=posterior.cdf(i,truth[i],false),right=posterior.cdf(i,truth[i]);json normalized=nullptr,error=nullptr;
        if(!long_context){const double delta=std::abs(posterior.mean[i]-reference.posterior.mean[i]),scale=std::sqrt(reference.posterior.covariance[i][i]);
            require(scale>0||delta==0,"undefined reference scale");const double n=scale>0?delta/scale:0;
            const double e=std::max(std::abs(left-reference.posterior.cdf(i,truth[i],false)),std::abs(right-reference.posterior.cdf(i,truth[i])));
            normalized=n;error=e;mean_error=std::max(mean_error,n);cdf_error=std::max(cdf_error,e);}
        axes.push_back({{"axis",sc::names[i]},{"truth",truth[i]},{"mean",posterior.mean[i]},{"variance",posterior.covariance[i][i]},
            {"mean_difference_over_frozen_reference_SD",normalized},{"CDF_difference",error},{"cdf_left_at_truth",left},{"cdf_at_truth",right},
            {"mean_diagnostic",metric(posterior.mean_diagnostics[i])},{"cdf_left_diagnostic",metric(posterior.cdfDiagnostic(i,truth[i],false))},{"cdf_diagnostic",metric(posterior.cdfDiagnostic(i,truth[i]))}});
    }
    for(const auto& m:summary.label_diagnostics)label_diagnostics.push_back(metric(m));
    json innovations=json::array();
    for(const auto& b:replay.fixed().schedule().blocks())innovations.push_back({{"frame",b.frame},{"begin",b.begin},{"end",b.end}});
    json output{{"schema_version",1},{"case","full_history_particle_gibbs_original_law"},{"computed",true},{"source_path",source},
        {"input_context_kind",long_context?"previous_open_RBPF_history_not_reference_target":"original_frozen_cold_trace"},
        {"root",std::to_string(root)},{"steps",steps},{"profile",missing?"missing":"drift"},{"seed",data_seed},{"stimulus_fnv1a64",std::to_string(fingerprint)},
        {"context_fingerprint_basis",provenance.at("context_fingerprint_basis")},{"canonical_stimulus_fnv1a64",provenance.at("canonical_stimulus_fnv1a64")},
        {"packet_ids",ids},{"input_innovation_blocks",innovations},{"label_encoding",ids.size()>64?"complete_boolean_array":"decimal_uint64_with_complete_array"},
        {"particles",particles},{"chains",4},{"draws_per_chain",draws},{"warmup_per_chain",warmup},{"mean",posterior.mean},{"covariance",posterior.covariance},
        {"parallel_chains",parallel_chains},{"maximum_chain_workers",parallel_chains?4:1},
        {"node_probability",posterior.node_probability},{"label_probability",summary.label_probability},{"label_diagnostics",label_diagnostics},
        {"axes",axes},{"traces",traces},{"chain_audit",chain_audit},{"minimum_reserved_cycle_gap",std::to_string(gap)},
        {"maximum_mean_difference_over_frozen_reference_SD",long_context?json(nullptr):json(mean_error)},
        {"maximum_truth_CDF_difference",long_context?json(nullptr):json(cdf_error)},
        {"unchanged_short_point_screen_pass",long_context?json(nullptr):json(mean_error<=.25&&cdf_error<=.05)},
        {"target","original_Gaussian_input_prior_and_all_original_revisable_labels_with_original_domain_indicator"},
        {"ancestor_sampling",ancestor_sampling},{"chronological_likelihood",true},{"wide_history",true},{"incremental_prefix",true},
        {"mh_ancestor",mh_ancestor},{"ancestor_strategy",mh_ancestor?"full_future_uniform_forced_MH1":(ancestor_sampling?"full_future_categorical":"conditioned_reference")},
        {"innovation_bridge",innovation_bridge},{"bridge_sweep",bridge_sweep},{"bridge_strategy",bridge_sweep?"random_offset_full_tiling_original_prior_refresh_full_likelihood_MH":(innovation_bridge?"uniform_sliding_four_frame_original_prior_refresh_full_likelihood_MH":"disabled")},
        {"historical_PF_normalizers_reused",false},{"reference_qualified",false},{"mixing_qualified",false},{"confidence_qualified",false},
        {"control_qualified",false},{"deadline_qualified",false},{"held_out_opened",false},{"production_connected",false},
        {"elapsed_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count()}};
    if(joint_root)output["joint_root"]=true;
    if(full_path_memo)output["full_path_memo"]=true;
    std::cout<<output.dump()<<'\n';
}
}
int main(int argc,char** argv){try{if(argc==1){contracts();return 0;}
    std::map<std::string,std::string> args;
    for(int i=1;i<argc;++i){const std::string key=argv[i];require(key=="--source"||key=="--history"||key=="--particles"||key=="--draws"||key=="--warmup"||key=="--root"||key=="--ancestor-sampling"||key=="--validate-context"||key=="--mh-ancestor"||key=="--innovation-bridge"||key=="--bridge-sweep"||key=="--parallel-chains"||key=="--joint-root"||key=="--full-path-memo","unknown argument");
        require(!args.contains(key),"duplicate argument");if(key=="--ancestor-sampling"||key=="--validate-context"||key=="--mh-ancestor"||key=="--innovation-bridge"||key=="--bridge-sweep"||key=="--parallel-chains"||key=="--joint-root"||key=="--full-path-memo")args[key]="true";else {require(i+1<argc,"missing argument");args[key]=argv[++i];}}
    require(args.contains("--source")!=args.contains("--history"),"exactly one original source/context required");
    require(!args.contains("--mh-ancestor")||args.contains("--ancestor-sampling"),"MH ancestor option requires explicit ancestor sampling");
    require(!args.contains("--bridge-sweep")||args.contains("--innovation-bridge"),"bridge sweep requires explicit bridge option");
    require(!args.contains("--full-path-memo")||args.contains("--mh-ancestor"),"full-path memo requires explicit MH ancestor option");
    require(args.contains("--validate-context")?args.size()==2:args.size()==5+size_t(args.contains("--ancestor-sampling"))+size_t(args.contains("--mh-ancestor"))+size_t(args.contains("--innovation-bridge"))+size_t(args.contains("--bridge-sweep"))+size_t(args.contains("--parallel-chains"))+size_t(args.contains("--joint-root"))+size_t(args.contains("--full-path-memo")),"context-only check or source/history, particles, draws, warmup, root required");experiment(args);return 0;
}catch(const std::exception& e){std::cerr<<"wide history PG: "<<e.what()<<'\n';return 1;}}
