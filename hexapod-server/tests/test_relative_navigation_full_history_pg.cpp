#include "support/relative_navigation_full_history_pg.hpp"
#include "support/relative_navigation_chronological_likelihood.hpp"
#include "support/relative_navigation_chain_comparison.hpp"
#include <charconv>
#include <chrono>
#include <fstream>
#include <iostream>
#include <map>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
size_t checks{};void require(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
cl::ContinuousInputSettings settings(){cl::ContinuousInputSettings s;s.declared=true;s.faults=sc::settings().faults;
    const auto a=sc::continuousLoading(),b=sc::driftLoading();
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<2;++k){s.initial_covariance[i][j]+=a[i][k]*a[j][k];s.walk_density_covariance[i][j]+=b[i][k]*b[j][k];}
    return s;}
cl::HistoryPgFamily family(const sc::Fixture& fixture,unsigned steps,bool chronological=false){
    cl::HistoryPgFamily out;out.stages.resize(steps/2);size_t index=0;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
        cl::LatentTrajectory model(settings(),scenario,node,sc::nominal(0));const auto initial=model;auto old=model.gaussianSplit();
        require(old.valid,"initial original Gaussian split invalid");
        for(unsigned end=2;end<=steps;end+=2){require(model.declare(sc::plan(end)),"original capture plan invalid");
            for(unsigned i=end-1;i<=end;++i)require(model.predict(sc::nominal(i)),"original chronological prediction invalid");
            for(unsigned i:{end,end-1})require(model.update(fixture.records[i-1],sc::time(end)),"original reordered admission invalid");
            const auto next=model.gaussianSplit();require(next.valid&&next.inputs.size()>=old.inputs.size(),"invalid Gaussian prefix split");
            for(size_t i=0;i<old.inputs.size();++i){require(next.inputs[i].size()>=old.inputs[i].size(),"Gaussian prefix dimension regressed");
                for(size_t j=0;j<next.inputs[i].size();++j)require(next.inputs[i][j]==(j<old.inputs[i].size()?old.inputs[i][j]:0.),"original innovation prefix basis changed");}
            old=next;auto& stage=out.stages[end/2-1];stage.nodes.push_back(cl::originalBlockNode(model,scenario.weight*node.weight,true));
            std::vector<uint64_t> ids;for(const auto& record:model.records())if(record.evidence==cl::Evidence::RawRetained)ids.push_back(record.packet.sequence);
            if(index==0)stage.ids=std::move(ids);else require(stage.ids==ids,"models disagree about persistent raw packet IDs");
            if(chronological){
                const auto replay=std::make_shared<const cl::ChronologicalLikelihood>(model,initial,settings());
                require(replay->valid()&&replay->ids()==stage.ids,"chronological PG adapter invalid");
                stage.fixed_evaluate.push_back([replay](const auto& input,uint64_t labels,const auto& expected){
                    const auto result=replay->evaluate(input,labels,expected);
                    return cl::HistoryPgFixedEvaluation{result.status,result.log_likelihood,result.record};
                });
            }
        }++index;
    }
    require(cl::validHistoryPgFamily(out),"invalid original-law prefix family");return out;
}
double auditPrefix(const cl::HistoryPgFamily& f,const cl::HistoryPgState& state){
    const auto& full=f.stages.back();auto built=full.nodes[state.model].build(state.input);
    require(built.status==cl::BlockPointStatus::Valid&&cl::canonicalBlockPoint(built.point,full.ids),"invalid full source point");
    double previous=0,total=0,worst=0;
    for(const auto& stage:f.stages){const size_t dimension=stage.nodes[state.model].input_dimension;
        const std::vector<double> input(state.input.begin(),state.input.begin()+dimension);
        const auto mask=cl::historyPgMask(state.labels,stage.ids.size());double prefix=0;bool outside=false;
        require(cl::historyPgEvidence(stage,state.model,input,mask,prefix,outside)&&!outside,"valid full history has invalid prefix");
        const size_t n=2*stage.ids.size();cl::TrajectorySquare covariance(n);std::vector<double> residual(n);
        for(size_t i=0;i<n;++i){const auto& packet=built.point.packets[i/2];residual[i]=packet.observed[i%2]-packet.offset[i%2];
            for(size_t j=0;j<n;++j){covariance[i][j]=built.point.joint_covariance[6+i][6+j];
                if(i/2==j/2)covariance[i][j]+=((mask>>(i/2))&1?stage.nodes[state.model].faults.covariance:packet.camera)[i%2][j%2];}}
        const cl::FaultBlockFactor oracle(covariance);require(oracle.valid,"independent prefix covariance invalid");
        const double error=std::abs(prefix-oracle.logDensity(residual));worst=std::max(worst,error);
        require(error<=1e-9*(1+std::abs(prefix)),"prefix likelihood is not the full-history leading observation marginal");
        total+=prefix-previous;previous=prefix;
    }
    require(std::abs(total-state.log_likelihood)<=1e-10*(1+std::abs(state.log_likelihood)),"prefix likelihood increments do not telescope");return worst;
}
void contracts(){
    const auto fixture=sc::generate(4,990901,sc::Profile::StochasticDrift);const auto f=family(fixture,4);
    const std::vector<double> zero(f.stages.back().nodes[0].input_dimension);cl::HistoryPgState state;
    require(cl::makeHistoryPgState(f,0,zero,0,state),"original reference initialisation failed");auditPrefix(f,state);
    sc::Random rng{719923},one_rng=rng;cl::HistoryPgState one;cl::HistoryPgAudit a;
    require(cl::scanHistoryPg(f,1,state,one_rng,one,a),"one-particle conditional reference scan failed");
    require(one.input==state.input&&one.labels==state.labels,"one-particle conditional SMC must retain the complete reference path");
    require(a.reference_retained==f.stages.size()&&a.ancestors_sampled==0,"conditioned ancestry is not retained");
    std::vector<double> direct,probability;require(cl::historyPgModelConditional(f.stages.back(),state.input,state.labels,direct,probability),"six-model conditional failed");
    require(probability==a.model_probability,"model update did not use the full joint conditional");
    double priorDifference=0;for(size_t n=0;n<6;++n)priorDifference=std::max(priorDifference,std::abs(probability[n]-f.stages.back().nodes[n].probability));
    require(priorDifference>1e-4,"negative control must distinguish full evidence from frozen prior model weights");
    auto twin_rng=rng;cl::HistoryPgState left=state,right=state;size_t old_changes=0;
    for(size_t i=0;i<24;++i){cl::HistoryPgState l,r;cl::HistoryPgAudit la,ra;
        require(cl::scanHistoryPg(f,8,left,rng,l,la)&&cl::scanHistoryPg(f,8,right,twin_rng,r,ra),"deterministic whole-history scan failed");
        require(l.model==r.model&&l.input==r.input&&l.labels==r.labels&&l.log_likelihood==r.log_likelihood&&rng.state==twin_rng.state,"same stream must reproduce full path/model state");
        require(la.reference_retained==f.stages.size()&&la.candidates==8*f.stages.size(),"conditional particle was pruned or candidate budget changed");
        cl::BlockRecord record;require(cl::historyPgRecord(f,l,record),"selected full conditional record failed");
        old_changes+=la.initial_input_changed;left=std::move(l);right=std::move(r);
    }
    require(old_changes>0,"full-history proposals never refreshed the initial nuisance input");
    auto as_rng=sc::Random{719925},as_twin_rng=as_rng;auto as_state=state,as_twin=state;size_t ancestor_changes=0;
    for(size_t i=0;i<16;++i){cl::HistoryPgState l,r;cl::HistoryPgAudit la,ra;
        require(cl::scanHistoryPg(f,8,as_state,as_rng,l,la,true)&&cl::scanHistoryPg(f,8,as_twin,as_twin_rng,r,ra,true),"full-future ancestor scan failed");
        require(l.input==r.input&&l.labels==r.labels&&l.model==r.model&&as_rng.state==as_twin_rng.state,"ancestor sampling must reproduce the entire path and model");
        require(la.ancestor_sampling_evaluations>0&&la.reference_retained==f.stages.size(),"full future density was not evaluated for conditioned ancestry");
        ancestor_changes+=la.reference_ancestor_changes;as_state=std::move(l);as_twin=std::move(r);
    }
    require(ancestor_changes>0,"ancestor sampling did not exercise changed reference genealogy");
    auto bad=state;bad.log_likelihood=NAN;const auto old_rng=rng.state;cl::HistoryPgState sentinel=state;cl::HistoryPgAudit sentinel_a;sentinel_a.candidates=991;
    require(!cl::scanHistoryPg(f,8,bad,rng,sentinel,sentinel_a)&&rng.state==old_rng&&sentinel.input==state.input&&sentinel_a.candidates==991,"invalid-state rejection must preserve output and RNG transaction");
    auto changed=f;changed.stages[1].nodes[0].faults.probability=.3;
    require(!cl::validHistoryPgFamily(changed),"changing historical fault priors must not silently cancel out");
    changed=f;changed.stages[1].ids[0]=99;require(!cl::validHistoryPgFamily(changed),"stale packet identities must reject");
    changed=f;changed.stages[1].nodes[0].probability=0;require(!cl::validHistoryPgFamily(changed),"original model cannot be pruned");
    const auto gaps=family(sc::generate(16,990901,sc::Profile::StochasticDriftGaps),16);
    bool gap=false;double old_log=0;size_t previous_count=0;
    for(const auto& stage:gaps.stages){double log=0;bool outside=false;
        require(cl::historyPgEvidence(stage,0,std::vector<double>(stage.nodes[0].input_dimension),0,log,outside)&&!outside,"missing-data prefix failed");
        if(stage.ids.size()==previous_count){require(std::abs(log-old_log)<1e-10,"no-observation prefix invented evidence");gap=true;}
        old_log=log;previous_count=stage.ids.size();}
    require(gap,"missing-data control did not exercise an empty evidence window");
    const auto fast=family(fixture,4,true);cl::HistoryPgState fast_state;
    require(cl::makeHistoryPgState(fast,0,zero,0,fast_state),"chronological PG start failed");
    auto slow_state=state;auto slow_rng=sc::Random{719929},fast_rng=slow_rng;
    for(size_t i=0;i<24;++i){cl::HistoryPgState s,t;cl::HistoryPgAudit sa,ta;
        require(cl::scanHistoryPg(f,8,slow_state,slow_rng,s,sa,true)&&cl::scanHistoryPg(fast,8,fast_state,fast_rng,t,ta,true),"chronological full-future scan failed");
        require(s.input==t.input&&s.labels==t.labels&&s.model==t.model&&slow_rng.state==fast_rng.state,"chronological same-stream path decisions differ");
        require(std::abs(s.log_likelihood-t.log_likelihood)<1e-8,"chronological full likelihood drift");
        cl::BlockRecord a,b;require(cl::historyPgRecord(f,s,a)&&cl::historyPgRecord(fast,t,b),"chronological Gaussian export failed");
        for(size_t j=0;j<15;++j)require(std::abs(a.mean[j]-b.mean[j])<1e-9,"chronological PG output mean mismatch");
        slow_state=std::move(s);fast_state=std::move(t);
    }
    auto bad_fast=fast;bad_fast.stages.back().fixed_evaluate.pop_back();
    require(!cl::validHistoryPgFamily(bad_fast),"partial direct-evaluator bank accepted");
    bad_fast=fast;bad_fast.stages.back().fixed_evaluate[0]=[](const auto&,uint64_t,const auto&){return cl::HistoryPgFixedEvaluation{cl::BlockPointStatus::Valid,NAN,{}};};
    double invalid_log=71;bool invalid_domain=false;
    require(!cl::historyPgEvidence(bad_fast.stages.back(),0,zero,0,invalid_log,invalid_domain)&&!invalid_domain&&invalid_log==71,"nonfinite hook likelihood became zero evidence");
    std::cout<<json{{"passed",true},{"checks",checks},{"full_history_support_moved",true},{"six_model_conditional",true},{"production_connected",false}}.dump()<<'\n';
}
uint64_t unsignedArg(const std::string& text){uint64_t value=0;const auto p=std::from_chars(text.data(),text.data()+text.size(),value);
    require(!text.empty()&&p.ec==std::errc{}&&p.ptr==text.data()+text.size()&&std::to_string(value)==text,"canonical unsigned decimal argument required");return value;}
json metric(const cl::BlockMetric& m){return {{"classical_split_rhat",m.split_rhat},{"batch_MCSE_diagnostic",m.batch_mc_se},{"batch_ESS_diagnostic",m.batch_ess},{"constant",m.constant}};}
void experiment(const std::map<std::string,std::string>& args){
    const auto began=std::chrono::steady_clock::now();std::ifstream stream(args.at("--source"));require(bool(stream),"source unavailable");const json raw=json::parse(stream);
    const auto reference=cl::validatedCollapsedRecords(raw);const auto steps=cl::contextUnsigned(raw.at("steps")),data_seed=cl::contextUnsigned(raw.at("seed"));
    require(steps>=4&&steps<=64&&steps%2==0&&(raw.at("profile")=="drift"||raw.at("profile")=="missing"),"unsupported original source");
    const auto fixture=sc::generate(unsigned(steps),data_seed,raw.at("profile")=="missing"?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);
    uint64_t fingerprint=14695981039346656037ULL;sc::hashFixture(fingerprint,fixture);
    const bool chronological=args.contains("--chronological-likelihood");
    require(cl::contextMask(raw.at("stimulus_fnv1a64"))==fingerprint,"source stimulus mismatch");const auto f=family(fixture,unsigned(steps),chronological);
    require(raw.at("packet_ids")==json(f.stages.back().ids),"source raw identity mismatch");
    const bool audit_only=args.contains("--audit-only"),ancestor_sampling=args.contains("--ancestor-sampling");double prefix_error=0;size_t audited=0;
    if(audit_only){for(const auto& chain:raw.at("temperature_traces"))for(const auto& row:chain.at("rows"))if(row.at("retained").get<bool>()){
        cl::HistoryPgState state;require(cl::makeHistoryPgState(f,cl::contextUnsigned(row.at("cold_node")),row.at("cold_input_innovations").get<std::vector<double>>(),cl::contextMask(row.at("cold_labels")),state),"captured full path is invalid");
        const double captured=row.at("untempered_log_evidence_by_replica")[0].get<double>();
        require(std::abs(captured-state.log_likelihood)<=1e-8*(1+std::abs(captured)),"captured original likelihood mismatch");
        prefix_error=std::max(prefix_error,auditPrefix(f,state));++audited;}
        std::cout<<json{{"case","full_history_pg_prefix_audit"},{"computed",true},{"audited_retained_rows",audited},{"prefixes_per_row",f.stages.size()},
            {"maximum_leading_marginal_error",prefix_error},{"new_random_draws",0},{"source_path",args.at("--source")},{"production_connected",false}}.dump()<<'\n';return;
    }
    const size_t particles=unsignedArg(args.at("--particles")),draws=unsignedArg(args.at("--draws")),warmup=unsignedArg(args.at("--warmup"));const uint64_t root=unsignedArg(args.at("--root"));
    require(particles>=2&&particles<=256&&draws>=64&&draws<=8192&&warmup<=8192,"offline particle/draw budget out of contract");
    uint64_t stream_gap=0;require(cl::temperatureStreamAudit(root,4,2,data_seed,stream_gap),"computational role reservations overlap; do not seed-search");
    std::vector<std::vector<cl::BlockRecord>> records(4);json traces=json::array(),chain_audit=json::array();
    const std::array<size_t,4> start_models{0,2,3,5};
    for(size_t c=0;c<4;++c){const auto seed=cl::temperatureRoleSeed(root,unsigned(c),0);sc::Random random{seed};cl::HistoryPgState state;
        const uint64_t initial_labels=c%2?cl::historyPgMask(UINT64_MAX,f.stages.back().ids.size()):0;
        require(cl::makeHistoryPgState(f,start_models[c],std::vector<double>(f.stages.back().nodes[0].input_dimension),initial_labels,state),"dispersed zero-input model/label start invalid");
        json rows=json::array();size_t initial_changes=0,input_changes=0,label_changes=0,model_changes=0,domain_zeros=0,ancestor_evaluations=0,ancestor_changes=0;
        for(size_t iteration=0;iteration<warmup+draws;++iteration){cl::HistoryPgState next;cl::HistoryPgAudit audit;
            require(cl::scanHistoryPg(f,particles,state,random,next,audit,ancestor_sampling),"whole-history conditional-SMC/Gibbs scan failed");
            cl::BlockRecord record;require(cl::historyPgRecord(f,next,record),"current conditional-motion export failed");
            initial_changes+=audit.initial_input_changed;input_changes+=audit.input_changed;label_changes+=audit.labels_changed;model_changes+=audit.model_changed;domain_zeros+=audit.domain_zeros;
            ancestor_evaluations+=audit.ancestor_sampling_evaluations;ancestor_changes+=audit.reference_ancestor_changes;
            rows.push_back({{"iteration",iteration},{"retained",iteration>=warmup},{"model",next.model},{"labels",std::to_string(next.labels)},
                {"input_innovations",next.input},{"mean",record.mean},{"motion_covariance",record.covariance},{"log_likelihood",next.log_likelihood},
                {"initial_input_changed",audit.initial_input_changed},{"model_probability",audit.model_probability}});
            if(iteration>=warmup)records[c].push_back(record);
            state=std::move(next);
        }
        traces.push_back({{"chain",c},{"rows",rows}});chain_audit.push_back({{"chain",c},{"sampling_seed",std::to_string(seed)},{"initial_model",start_models[c]},
            {"initial_labels",std::to_string(initial_labels)},{"initial_input_changes",initial_changes},{"input_changes",input_changes},
            {"label_changes",label_changes},{"model_changes",model_changes},{"domain_zeros",domain_zeros},
            {"full_future_ancestor_evaluations",ancestor_evaluations},{"reference_ancestor_changes",ancestor_changes}});
    }
    const auto posterior=cl::summarizeBlocks(std::move(records),6,f.stages.back().ids.size());require(posterior.computed,"full posterior export invalid");
    json axes=json::array();double mean_error=0,cdf_error=0;
    for(size_t i=0;i<15;++i){const double delta=std::abs(posterior.mean[i]-reference.posterior.mean[i]),scale=std::sqrt(reference.posterior.covariance[i][i]);
        require(scale>0||delta==0,"undefined zero-reference-SD comparison");const double normalized=scale>0?delta/scale:0;
        const double left=posterior.cdf(i,reference.truth[i],false),right=posterior.cdf(i,reference.truth[i]);
        const double error=std::max(std::abs(left-reference.posterior.cdf(i,reference.truth[i],false)),std::abs(right-reference.posterior.cdf(i,reference.truth[i])));
        mean_error=std::max(mean_error,normalized);cdf_error=std::max(cdf_error,error);
        axes.push_back({{"axis",sc::names[i]},{"mean",posterior.mean[i]},{"variance",posterior.covariance[i][i]},
            {"mean_difference_over_frozen_reference_SD",normalized},{"cdf_left_at_truth",left},{"cdf_at_truth",right},{"CDF_difference",error},
            {"mean_diagnostic",metric(posterior.mean_diagnostics[i])},{"cdf_left_diagnostic",metric(posterior.cdfDiagnostic(i,reference.truth[i],false))},
            {"cdf_diagnostic",metric(posterior.cdfDiagnostic(i,reference.truth[i]))}});
    }
    std::cout<<json{{"schema_version",1},{"case","full_history_particle_gibbs_original_law"},{"computed",true},{"source_path",args.at("--source")},
        {"root",std::to_string(root)},{"steps",steps},{"profile",raw.at("profile")},{"seed",data_seed},{"stimulus_fnv1a64",std::to_string(fingerprint)},
        {"packet_ids",f.stages.back().ids},{"particles",particles},{"chains",4},{"draws_per_chain",draws},{"warmup_per_chain",warmup},
        {"mean",posterior.mean},{"covariance",posterior.covariance},{"node_probability",posterior.node_probability},{"label_probability",posterior.label_probability},
        {"axes",axes},{"traces",traces},{"chain_audit",chain_audit},{"minimum_reserved_cycle_gap",std::to_string(stream_gap)},
        {"maximum_mean_difference_over_frozen_reference_SD",mean_error},{"maximum_truth_CDF_difference",cdf_error},
        {"unchanged_short_point_screen_pass",mean_error<=.25&&cdf_error<=.05},
        {"target","original_Gaussian_input_prior_and_all_original_revisable_labels_with_original_domain_indicator"},
        {"ancestor_sampling",ancestor_sampling},{"chronological_likelihood",chronological},{"historical_PF_normalizers_reused",false},{"mixing_qualified",false},{"confidence_qualified",false},
        {"control_qualified",false},{"deadline_qualified",false},{"held_out_opened",false},{"production_connected",false},
        {"elapsed_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count()}}.dump()<<'\n';
}
}
int main(int argc,char** argv){try{if(argc==1){contracts();return 0;}
    std::map<std::string,std::string> args;
    for(int i=1;i<argc;++i){const std::string key=argv[i];require(key=="--source"||key=="--particles"||key=="--draws"||key=="--warmup"||key=="--root"||key=="--audit-only"||key=="--ancestor-sampling"||key=="--chronological-likelihood","unknown argument");
        require(!args.contains(key),"duplicate argument");if(key=="--audit-only"||key=="--ancestor-sampling"||key=="--chronological-likelihood")args[key]="true";else {require(i+1<argc,"missing argument value");args[key]=argv[++i];}}
    require(args.contains("--source"),"source required");
    if(args.contains("--audit-only"))require(args.size()==2+size_t(args.contains("--chronological-likelihood")),"audit-only does not accept sampling arguments");
    else require(args.size()==5+size_t(args.contains("--ancestor-sampling"))+size_t(args.contains("--chronological-likelihood")),"source/particles/draws/warmup/root all required");
    experiment(args);return 0;
}catch(const std::exception& error){std::cerr<<"full-history particle Gibbs: "<<error.what()<<'\n';return 1;}}
