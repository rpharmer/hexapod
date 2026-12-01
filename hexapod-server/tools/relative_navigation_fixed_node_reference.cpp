// OFFLINE TEST TOOL ONLY. Twenty-four conditional chains, not posterior node
// quotas. Original root priors enter once in the all-six normalizer estimator.
#include "../tests/support/relative_navigation_fixed_node_reference.hpp"
#include "../tests/support/relative_navigation_chain_comparison.hpp"
#include "../tests/support/relative_navigation_independent_chain_executor.hpp"
#include <charconv>
#include <chrono>
#include <fstream>
#include <iostream>
#include <map>
namespace rn=test_local::relative_navigation;
namespace cl=rn::conditional_likelihood;
namespace sc=rn::shared_coverage;
using json=nlohmann::json;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
uint64_t number(const std::string& s){uint64_t value=0;const auto parsed=std::from_chars(s.data(),s.data()+s.size(),value);
    require(!s.empty()&&parsed.ec==std::errc{}&&parsed.ptr==s.data()+s.size()&&std::to_string(value)==s,"canonical unsigned decimal required");return value;}
cl::ContinuousInputSettings settings(){cl::ContinuousInputSettings s;s.declared=true;s.faults=sc::settings().faults;
    const auto a=sc::continuousLoading(),b=sc::driftLoading();
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<2;++k){s.initial_covariance[i][j]+=a[i][k]*a[j][k];s.walk_density_covariance[i][j]+=b[i][k]*b[j][k];}
    return s;}
const char* densityStatus(cl::FixedNodeDensityStatus status){switch(status){case cl::FixedNodeDensityStatus::Valid:return "valid";
    case cl::FixedNodeDensityStatus::PriorZero:return "prior_zero";case cl::FixedNodeDensityStatus::OutsideDomain:return "outside_domain";
    case cl::FixedNodeDensityStatus::Invalid:return "invalid";}return "invalid";}
json encodedDensity(const cl::FixedNodeHistoryPgAudit& audit){json out=json::array();for(size_t n=0;n<6;++n){const auto& d=audit.density[n];
    json value{{"model",n},{"status",densityStatus(d.status)},{"log_kernel",nullptr},{"log_label_prior",nullptr},{"log_likelihood",nullptr},{"mean",nullptr},{"motion_covariance",nullptr}};
    if(d.status==cl::FixedNodeDensityStatus::Valid)value.update(json{{"log_kernel",d.log_kernel},{"log_label_prior",d.log_label_prior},{"log_likelihood",d.log_likelihood},
        {"mean",d.conditional.mean},{"motion_covariance",d.conditional.covariance}});out.push_back(std::move(value));}return out;}
json booleans(const cl::OriginalFaultHistory& h){json out=json::array();for(uint8_t b:h.values())out.push_back(bool(b));return out;}
void verifyExport(const std::string& file,const cl::WideHistoryPgFamily& family,const sc::Fixture& fixture,const json& context){
    std::ifstream input(file);require(bool(input),"export unavailable");const json raw=json::parse(input);
    require(raw.at("schema_version")==1&&raw.at("case")=="six_conditional_original_law_reference_v1"&&raw.at("context")==context,"export schema/context mismatch");
    const auto& provider=*family.model(0).replay;const auto& ids=provider.fixed().ids();
    require(raw.at("packet_ids")==json(ids)&&raw.at("models")==6&&raw.at("chains_per_model")==4,"export model/ID map mismatch");
    const size_t draws=cl::contextUnsigned(raw.at("draws_per_chain")),warmup=cl::contextUnsigned(raw.at("warmup_per_chain"));
    const auto root=cl::contextMask(raw.at("root"));std::vector<rn::ConditionalReferenceChain> roles;std::vector<rn::ConditionalReferenceRow> retained;std::array<double,6> priors{};
    require(raw.at("traces").size()==24&&raw.at("chain_audit").size()==24,"incomplete conditional chain map");size_t replays=0;
    for(size_t chain=0;chain<24;++chain){const size_t model=chain/4;const auto& trace=raw.at("traces")[chain];const auto& audit=raw.at("chain_audit")[chain];
        const auto seed=cl::temperatureRoleSeed(root,unsigned(model),unsigned(chain%4));roles.push_back({model,model*128+chain%4,seed});priors[model]=family.model(model).probability;
        require(trace.at("chain")==chain&&trace.at("model")==model&&trace.at("rows").size()==draws+warmup&&audit.at("chain")==chain&&audit.at("model")==model&&
            audit.at("sampling_seed")==std::to_string(seed)&&audit.at("role")==std::to_string(roles.back().role),"export chain role mismatch");
        for(size_t iteration=0;iteration<draws+warmup;++iteration){const auto& row=trace.at("rows")[iteration];
            require(row.at("iteration")==iteration&&row.at("retained")==json(iteration>=warmup)&&row.at("conditioned_model")==model,"export conditional chronology mismatch");
            const auto input_vector=row.at("input_innovations").get<std::vector<double>>();require(input_vector.size()==provider.dimensionAt(family.frames()),"export innovation dimension mismatch");
            const auto& bits=row.at("all_raw_fault_labels");require(bits.size()==ids.size(),"export label frontier truncated");std::vector<uint8_t> values;
            for(const auto& b:bits){require(b.is_boolean(),"export labels must be booleans");values.push_back(b.get<bool>());}
            cl::OriginalFaultHistory labels;require(cl::OriginalFaultHistory::make(ids,values,labels),"export label identity invalid");
            cl::FixedNodeHistoryPgAudit cross;cross.conditioned_model=model;
            for(size_t n=0;n<6;++n){auto& d=cross.density[n];double prior=0;require(labels.logPrior(family.faults(n).probability,prior),"export label prior invalid");
                if(prior==-INFINITY){d.status=cl::FixedNodeDensityStatus::PriorZero;continue;}
                cl::WidePrefixSnapshot snapshot;const auto& replay=*family.model(n).replay;
                const auto status=replay.restart(family.frames(),input_vector,labels,snapshot);++replays;
                if(status==cl::BlockPointStatus::OutsideDomain){d.status=cl::FixedNodeDensityStatus::OutsideDomain;continue;}
                require(status==cl::BlockPointStatus::Valid,"export full restart invalid");const auto output=replay.output(snapshot);
                require(output.status==cl::BlockPointStatus::Valid,"export conditional output invalid");d.status=cl::FixedNodeDensityStatus::Valid;
                d.log_label_prior=prior;d.log_likelihood=output.log_likelihood;d.log_kernel=prior+output.log_likelihood;d.conditional={output.mean,output.covariance,n,labels};
            }
            require(row.at("cross_density")==encodedDensity(cross),"export cross-density/own-model output differs from full original restart");
            if(iteration>=warmup){rn::ConditionalReferenceRow mapped;require(cl::fixedNodeReferenceRow(cross,chain,iteration-warmup,fixture.truth.back(),mapped),"export functional map invalid");retained.push_back(std::move(mapped));}
        }
    }
    rn::ConditionalReferenceSettings settings;settings.batch_length=cl::contextUnsigned(raw.at("batch_length"));rn::ConditionalReferenceResult fit;
    const auto status=rn::estimateConditionalReference(retained,roles,priors,settings,fit);
    const auto expected=status==rn::ConditionalNormalizerStatus::Valid?"valid":status==rn::ConditionalNormalizerStatus::Unresolved?"unresolved":"invalid";
    require(raw.at("normalizer_status")==expected&&raw.at("original_model_priors")==json(priors),"export normalization status/priors mismatch");
    if(status==rn::ConditionalNormalizerStatus::Valid){const auto& summary=raw.at("summary");
        require(summary.at("log_normalizer_ratios")==json(fit.normalizer.log_ratios)&&summary.at("origin_counts")==json(fit.normalizer.counts)&&
            summary.at("all_functional_estimates")==json(fit.estimate)&&summary.at("joint_batch_covariance")==json(fit.covariance)&&
            summary.at("model_probability")==json(fit.model_mass),"export estimator differs from replayed all-six rows");
    }else require(raw.at("summary").is_null(),"failed normalizer published partial summary");
    std::cout<<json{{"export_valid",true},{"sampling_performed",false},{"original_full_restart_evaluations",replays},
        {"conditional_rows",retained.size()},{"normalizer_status",expected},{"production_connected",false},{"reference_qualified",false}}.dump()<<'\n';
}
void experiment(const std::map<std::string,std::string>& args){const auto began=std::chrono::steady_clock::now();
    const bool long_context=args.contains("--history");const auto path=args.at(long_context?"--history":"--source");std::ifstream source(path);require(bool(source),"source unavailable");
    const auto raw=json::parse(source);const auto frames=cl::contextUnsigned(raw.at(long_context?"frames":"steps")),truth_seed=cl::contextUnsigned(raw.at(long_context?"truth_seed":"seed"));
    const auto profile=raw.at("profile").get<std::string>();const bool missing=profile=="missing"||profile=="stochastic_drift_gaps";
    require(long_context?(frames==512&&raw.at("case")=="rbpf_long_history_computational_repeats_v1"&&(profile=="stochastic_drift"||profile=="stochastic_drift_gaps")):
        (frames>=4&&frames<=64&&frames%2==0&&(profile=="drift"||profile=="missing")),"unsupported already-open original context");
    const auto fixture=sc::generate(unsigned(frames),truth_seed,missing?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);
    uint64_t fingerprint=long_context?1469598103934665603ULL:14695981039346656037ULL,canonical=14695981039346656037ULL;
    sc::hashFixture(fingerprint,fixture);sc::hashFixture(canonical,fixture);
    require((long_context?cl::contextUnsigned(raw.at("fixture_fnv64")):cl::contextMask(raw.at("stimulus_fnv1a64")))==fingerprint,"stimulus fingerprint mismatch");
    cl::CollapsedRunRecords reference;if(!long_context)reference=cl::validatedCollapsedRecords(raw);
    else require(raw.at("checkpoints").back().at("truth")==json(fixture.truth.back()),"long context truth mismatch");
    const cl::WideHistoryPgFamily family(settings(),fixture);require(family.valid(),"original six-model family invalid");
    const auto& provider=*family.model(0).replay;const auto& ids=provider.fixed().ids();if(!long_context)require(raw.at("packet_ids")==json(ids),"source IDs mismatch");
    json context{{"context_valid",true},{"sampling_performed",false},{"steps",frames},{"input_dimension",provider.dimensionAt(frames)},
        {"stimulus_fnv1a64",std::to_string(fingerprint)},{"canonical_stimulus_fnv1a64",std::to_string(canonical)},
        {"context_fingerprint_basis",std::to_string(long_context?1469598103934665603ULL:14695981039346656037ULL)},
        {"complete_labels",ids.size()},{"production_connected",false},{"held_out_opened",false}};
    if(args.contains("--validate-context")){std::cout<<context.dump()<<'\n';return;}
    if(args.contains("--verify-export")){verifyExport(args.at("--verify-export"),family,fixture,context);return;}
    const size_t particles=number(args.at("--particles")),draws=number(args.at("--draws")),warmup=number(args.at("--warmup")),batch=number(args.at("--batch-length"));
    const auto root=number(args.at("--root"));require(particles>=2&&particles<=256&&draws>=128&&draws<=8192&&warmup<=8192&&batch>=2&&draws%batch==0&&draws/batch>=8,"budget outside fixed contract");
    uint64_t gap=0;require(cl::temperatureStreamAudit(root,6,4,truth_seed,gap),"stream reservation collision; do not seed-search");
    std::vector<rn::ConditionalReferenceChain> roles;std::array<double,6> priors{};json model_priors=json::array();
    for(size_t n=0;n<6;++n){priors[n]=family.model(n).probability;model_priors.push_back(priors[n]);
        for(size_t c=0;c<4;++c)roles.push_back({n,n*128+c,cl::temperatureRoleSeed(root,unsigned(n),unsigned(c))});}
    struct Completed {std::vector<rn::ConditionalReferenceRow> rows;json trace,audit;};
    std::vector<rn::ConditionalReferenceRow> retained;json traces=json::array(),chain_audit=json::array();
    for(size_t n=0;n<6;++n){const auto run=[&,n](size_t c){const size_t chain=n*4+c;Completed out;sc::Random random{roles[chain].seed};
        std::vector<double> initial(provider.dimensionAt(frames));const std::array<std::array<double,2>,4> dispersion{{{{-.5,-.5}},{{-.5,.5}},{{.5,-.5}},{{.5,.5}}}};
        initial[0]=dispersion[c][0];initial[1]=dispersion[c][1];cl::OriginalFaultHistory labels;
        require(cl::OriginalFaultHistory::make(ids,std::vector<uint8_t>(ids.size(),c%2),labels),"initial complete labels invalid");cl::WideHistoryPgState state;
        // Predeclared starts only: failure WITHHOLDS; no redraw or seed search.
        require(cl::makeWideHistoryPgState(family,n,initial,labels,state),"predeclared dispersed initial state outside original support");
        json trace=json::array();size_t changes=0,label_changes=0,initial_changes=0,ancillary_changes=0,memo_hits=0,memo_misses=0;
        for(size_t iteration=0;iteration<warmup+draws;++iteration){cl::WideHistoryPgState next;cl::FixedNodeHistoryPgAudit audit;
            require(cl::scanFixedNodeHistoryPg(family,particles,state,random,next,audit,true,true,true,true,true,false),"conditional original-law transition failed");
            require(next.model==n&&audit.conditioned_model==n,"conditional target changed model");
            changes+=next.input!=state.input;label_changes+=next.labels!=state.labels;initial_changes+=audit.underlying.common.initial_input_changed;
            ancillary_changes+=audit.unused_terminal_model!=n;memo_hits+=audit.underlying.full_path_memo_hits;memo_misses+=audit.underlying.full_path_memo_misses;
            trace.push_back({{"iteration",iteration},{"retained",iteration>=warmup},{"conditioned_model",n},{"unused_ancillary_terminal_model",audit.unused_terminal_model},
                {"input_innovations",next.input},{"all_raw_fault_labels",booleans(next.labels)},{"cross_density",encodedDensity(audit)}});
            if(iteration>=warmup){rn::ConditionalReferenceRow row;require(cl::fixedNodeReferenceRow(audit,chain,iteration-warmup,fixture.truth.back(),row),"all-six functional map invalid");out.rows.push_back(std::move(row));}
            state=std::move(next);
        }
        out.trace={{"chain",chain},{"model",n},{"rows",std::move(trace)}};
        out.audit={{"chain",chain},{"model",n},{"role",std::to_string(roles[chain].role)},{"sampling_seed",std::to_string(roles[chain].seed)},
            {"initial_input",initial},{"initial_labels",booleans(labels)},{"input_changes",changes},{"label_changes",label_changes},{"initial_input_changes",initial_changes},
            {"discarded_ancillary_model_changes",ancillary_changes},{"full_path_memo_hits",memo_hits},{"full_path_memo_misses",memo_misses}};
        return out;
    };
        std::array<Completed,4> completed;cl::runIndependentFourChains<Completed>(run,completed);
        for(auto& c:completed){for(auto& r:c.rows)retained.push_back(std::move(r));traces.push_back(std::move(c.trace));chain_audit.push_back(std::move(c.audit));}
    }
    rn::ConditionalReferenceSettings estimator;estimator.batch_length=batch;rn::ConditionalReferenceResult fit;
    const auto status=rn::estimateConditionalReference(retained,roles,priors,estimator,fit);
    json summary=nullptr,axes=json::array();double mean_error=0,cdf_error=0;
    if(status==rn::ConditionalNormalizerStatus::Valid){std::array<std::array<double,15>,15> covariance{};size_t at=cl::conditional_reference_second_begin;
        for(size_t i=0;i<15;++i)for(size_t j=i;j<15;++j)covariance[i][j]=covariance[j][i]=fit.estimate[at++]-fit.estimate[i]*fit.estimate[j];
        for(size_t i=0;i<15;++i){const size_t l=cl::conditional_reference_left_begin+i,r=cl::conditional_reference_right_begin+i;json me=nullptr,ce=nullptr;
            if(!long_context){const double difference=std::abs(fit.estimate[i]-reference.posterior.mean[i]),sd=std::sqrt(reference.posterior.covariance[i][i]);
                require(sd>0||difference==0,"undefined frozen mean scale");const double normalized=sd>0?difference/sd:0;
                const double e=std::max(std::abs(fit.estimate[l]-reference.posterior.cdf(i,fixture.truth.back()[i],false)),std::abs(fit.estimate[r]-reference.posterior.cdf(i,fixture.truth.back()[i])));
                me=normalized;ce=e;mean_error=std::max(mean_error,normalized);cdf_error=std::max(cdf_error,e);}
            axes.push_back({{"axis",sc::names[i]},{"mean",fit.estimate[i]},{"variance",covariance[i][i]},{"cdf_left_at_truth",fit.estimate[l]},{"cdf_at_truth",fit.estimate[r]},
                {"mean_batch_SE",std::sqrt(fit.covariance[5+i][5+i])},{"cdf_left_batch_SE",std::sqrt(fit.covariance[5+l][5+l])},{"cdf_batch_SE",std::sqrt(fit.covariance[5+r][5+r])},
                {"mean_difference_over_frozen_reference_SD",me},{"CDF_difference",ce}});}
        summary={{"log_normalizer_ratios",fit.normalizer.log_ratios},{"origin_counts",fit.normalizer.counts},{"model_probability",fit.model_mass},
            {"normalizer_iterations",fit.normalizer.iterations},{"score_residual",fit.normalizer.score_residual},{"newton_step_residual",fit.normalizer.newton_step_residual},
            {"cholesky_pivot_ratio",fit.normalizer.cholesky_pivot_ratio},{"all_functional_estimates",fit.estimate},{"joint_batch_covariance",fit.covariance},
            {"mean",std::vector<double>(fit.estimate.begin(),fit.estimate.begin()+15)},{"covariance",covariance}};
    }
    json out{{"schema_version",1},{"case","six_conditional_original_law_reference_v1"},{"steps",frames},{"seed",truth_seed},{"profile",missing?"missing":"drift"},
        {"source_path",path},{"root",std::to_string(root)},{"context",context},{"packet_ids",ids},{"input_dimension",provider.dimensionAt(frames)},
        {"particles",particles},{"models",6},{"chains_per_model",4},{"draws_per_chain",draws},{"warmup_per_chain",warmup},{"batch_length",batch},
        {"minimum_reserved_cycle_gap",std::to_string(gap)},{"maximum_chain_workers",4},{"original_model_priors",model_priors},{"chain_audit",chain_audit},{"traces",traces},
        {"normalizer_status",status==rn::ConditionalNormalizerStatus::Valid?"valid":status==rn::ConditionalNormalizerStatus::Unresolved?"unresolved":"invalid"},
        {"summary",summary},{"axes",axes},{"maximum_mean_difference_over_frozen_reference_SD",long_context||summary.is_null()?json(nullptr):json(mean_error)},
        {"maximum_truth_CDF_difference",long_context||summary.is_null()?json(nullptr):json(cdf_error)},
        {"unchanged_short_point_screen_pass",long_context||summary.is_null()?json(nullptr):json(mean_error<=.25&&cdf_error<=.05)},
        {"target","six_original_model_conditionals_with_original_Gaussian_measure_raw_labels_and_domain"},
        {"kernel","MH1_ancestor_bridge_sweep_exact_memo_conditional_target"},{"uncertainty_method","same_sample_joint_score_ratio_influence_independent_chain_batch_means"},
        {"conditional_allocation_is_posterior_quota",false},{"historical_PF_normalizers_reused",false},{"reference_qualified",false},{"mixing_qualified",false},
        {"confidence_qualified",false},{"deadline_qualified",false},{"production_connected",false},{"held_out_opened",false},
        {"elapsed_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count()}};
    std::cout<<out.dump()<<'\n';
}
}
int main(int argc,char** argv){try{std::map<std::string,std::string> args;
    for(int i=1;i<argc;++i){const std::string key=argv[i];require(key=="--source"||key=="--history"||key=="--particles"||key=="--draws"||key=="--warmup"||key=="--root"||key=="--batch-length"||key=="--validate-context"||key=="--verify-export","unknown argument");
        require(!args.contains(key),"duplicate argument");if(key=="--validate-context")args[key]="true";else {require(i+1<argc,"missing argument");args[key]=argv[++i];}}
    require(args.contains("--source")!=args.contains("--history"),"one original source/history required");
    require(args.contains("--validate-context")||args.contains("--verify-export")?args.size()==2:args.size()==6,"context check, export check, or complete fixed sampling budget required");
    experiment(args);return 0;
}catch(const std::exception& e){std::cerr<<"fixed-node reference: "<<e.what()<<'\n';return 1;}}
