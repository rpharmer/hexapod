#include "support/relative_navigation_matched_candidate.hpp"
#include "support/relative_navigation_joint_annealing.hpp"
#include "support/relative_navigation_joint_context_annealing.hpp"
#include "support/relative_navigation_joint_smc.hpp"
#include "support/relative_navigation_shape_rules.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <set>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
namespace rn=test_local::relative_navigation;
using json=nlohmann::json;
namespace {
unsigned checks{};
void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
struct Query {size_t axis{};double value{};bool inclusive{};std::string kind;};
double cdf(const cl::CollapsedGaussian& c,const Query& q) {
    const double variance=q.axis<6?c.covariance[q.axis][q.axis]:0;
    return variance>0?.5*std::erfc((c.mean[q.axis]-q.value)/std::sqrt(2*variance)):
        double(q.inclusive?q.value>=c.mean[q.axis]:q.value>c.mean[q.axis]);
}
bool validCdfs(const std::vector<Query>& queries,const std::vector<double>& values) {
    if(queries.size()!=values.size())return false;
    for(double value:values)if(!std::isfinite(value)||value<0||value>1)return false;
    for(size_t a=0;a<queries.size();++a)for(size_t b=0;b<queries.size();++b)
        if(queries[a].axis==queries[b].axis&&(queries[a].value<queries[b].value||
           (queries[a].value==queries[b].value&&!queries[a].inclusive&&queries[b].inclusive))&&values[a]>values[b])return false;
    return true;
}
json experiment(const json& raw,const json& streams,const std::string& input_move,const std::string& method,const std::string& resample_rule) {
    constexpr unsigned paths=32,temperatures=32;constexpr double input_step=.25;
    check(input_move=="pcn"||input_move=="marginal-slice","declared joint AIS input move required");const bool context=input_move=="marginal-slice";
    check(method=="ais"||method=="smc","declared joint integration method required");const bool smc=method=="smc";
    check(resample_rule=="always"||(smc&&resample_rule=="ess-half"),"declared SMC resampling rule required");
    const auto start=std::chrono::steady_clock::now();const auto fixture=cl::matchedCandidateFixture(raw);
    const unsigned steps=unsigned(fixture.records.size());check(steps==4||steps==8||steps==16||steps==64,"declared joint AIS horizon required");
    check(streams.at("schema_version")==1&&streams.at("node_seeds").is_array()&&streams.at("node_seeds").size()==6,"six joint AIS streams required");
    std::set<uint64_t> roots;for(const auto& value:streams.at("node_seeds")){check(value.is_number_unsigned(),"uint64 node stream required");roots.insert(value.get<uint64_t>());}
    check(roots.size()==6,"distinct node streams required");unsigned retained=0;for(const auto& r:fixture.records)retained+=r.evidence==cl::Evidence::RawRetained;
    std::vector<Query> queries;for(size_t axis=0;axis<15;++axis){const auto& a=raw.at("coverage_diagnostic").at("axes")[axis];
        queries.push_back({axis,a.at("lower_025"),true,"reference_lower_025"});queries.push_back({axis,a.at("upper_975"),true,"reference_upper_975"});
        queries.push_back({axis,a.at("truth"),false,"truth_left"});queries.push_back({axis,a.at("truth"),true,"truth_right"});}
    cl::SignedMoments moments;cl::ShapeQueries functions(queries.size());cl::FaultWeightAudit total_weights;json nodes=json::array();
    bool complete=true;size_t node=0,total_attempted=0,total_zero=0,total_points=0;const auto kernel_start=std::chrono::steady_clock::now();
    for(const auto& scenario:sc::prior())for(const auto& prior:scenario.conditional_prior){
        cl::LatentTrajectory original(cl::matchedCandidateSettings(false),scenario,prior,sc::nominal(0));
        for(unsigned end=2;end<=steps;end+=2){check(original.declare(sc::plan(end)),"original AIS plan");
            for(unsigned i=end-1;i<=end;++i)check(original.predict(sc::nominal(i)),"original AIS process");
            for(unsigned i=end-1;i<=end;++i)check(original.update(fixture.records[i-1],sc::time(end)),"original AIS factors");}
        const cl::CollapsedMotionModel model(original);check(model.valid()&&model.inputDimension()==2+2*steps,"every original AIS input retained");
        const uint64_t d=model.inputDimension(),bits=paths*(2*d+retained+temperatures*(2*d+(context?34:1)+retained))+(smc?temperatures:0);
        cl::JointAnnealingRandom random{{streams.at("node_seeds")[node].get<uint64_t>(),0,bits}};
        cl::JointAnnealingAudit audit;cl::FaultWeightAudit weights;bool valid=true;size_t attempted=0,zero=0;std::string failure;
        json stages=json::array();double node_log_evidence=NAN;
        if(smc){const auto population=cl::jointMotionSMC(model,random,paths,temperatures,input_step,context,resample_rule=="ess-half");audit=population.audit;valid=population.valid;failure=valid?"":population.reason;zero=population.initial_domain_zero;total_zero+=zero;node_log_evidence=population.log_evidence;
            attempted=paths;total_attempted+=paths;
            for(const auto& stage:population.stages)stages.push_back({{"beta",stage.beta},{"pre_resampling_ESS",stage.pre_resampling_ESS},{"maximum_weight",stage.maximum_weight},{"selected_parents",stage.selected_parents},{"initial_ancestors",stage.initial_ancestors},{"resampled",stage.resampled}});
            if(valid)for(const auto& c:population.particles){const double log=c.log_weight+std::log(scenario.weight*prior.weight);std::vector<double> probabilities;
                for(const auto& q:queries)probabilities.push_back(cdf(c,q));
                if(!moments.add(1.L/paths,log,c.mean,c.covariance)||!functions.add(1.L/paths,log,probabilities)){valid=false;failure="invalid_joint_SMC_integral";break;}}
        }
        else for(unsigned draw=0;draw<paths;++draw){const auto path=context?cl::jointContextAnnealedMotionPath(model,random,temperatures,audit):cl::jointAnnealedMotionPath(model,random,temperatures,input_step,audit);++attempted;++total_attempted;
            if(!path.valid){valid=false;failure=path.reason;break;}
            if(path.zero_weight){++zero;++total_zero;continue;}
            const auto& c=path.component;const double log=path.log_weight+std::log(scenario.weight*prior.weight);std::vector<double> probabilities;
            for(const auto& q:queries)probabilities.push_back(cdf(c,q));
            if(!moments.add(1.L/paths,log,c.mean,c.covariance)||!functions.add(1.L/paths,log,probabilities)||
               !weights.add(path.log_weight)||!total_weights.add(log)){valid=false;failure="invalid_joint_AIS_integral";break;}}
        complete=complete&&valid&&attempted==paths;total_points+=audit.model_points;
        nodes.push_back({{"node",node},{"computed",valid},{"failure",failure},{"attempted_paths",attempted},{"domain_zero_paths_not_redrawn",zero},
            {"stream_seed",streams.at("node_seeds")[node]},{"bit_draws",random.draws},{"maximum_bit_draws",bits},
            {"model_points",audit.model_points},{"input_proposals",audit.input_proposals},{"input_accepts",audit.input_accepts},
            {"domain_rejections",audit.domain_rejections},{"label_updates",audit.label_updates},{"label_flips",audit.label_flips},
            {"path_weight_concentration_ESS",smc?json(nullptr):json(weights.ess())},{"SMC_stages",stages},
            {"original_node_prior_mass",scenario.weight*prior.weight},{"island_log_evidence_estimate",smc&&valid?json(node_log_evidence):json(nullptr)}});++node;
    }
    const double kernel_seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-kernel_start).count();
    const auto value=moments.finish();const auto probabilities=functions.finish();complete=complete&&value.valid&&total_attempted==6*paths;
    const bool sane=complete&&validCdfs(queries,probabilities);
    if(smc&&complete){double mass=0;for(auto& n:nodes){const double p=std::exp(n.at("original_node_prior_mass").get<double>()>0?std::log(n.at("original_node_prior_mass").get<double>())+n.at("island_log_evidence_estimate").get<double>()-value.log_evidence:-INFINITY);n["posterior_node_mass"]=p;mass+=p;}
        check(std::abs(mass-1)<1e-10,"all six evidence-weighted prior islands normalized together");}
    const auto reference=cl::validatedCollapsedRecords(raw).posterior;const auto fast=cl::runMatchedCandidate(fixture,false).posterior;
    check(fast.computed,"unchanged chronological AIS comparator available");json probes=json::array();double max_cdf=0,max_mean=0;
    for(size_t i=0;i<queries.size();++i){const auto& q=queries[i];const double ref=reference.cdf(q.axis,q.value,q.inclusive);
        const double probability=complete&&probabilities.size()==queries.size()?probabilities[i]:NAN;
        if(std::isfinite(probability))max_cdf=std::max(max_cdf,std::abs(probability-ref));
        probes.push_back({{"axis",sc::names[q.axis]},{"kind",q.kind},{"value",q.value},{"inclusive",q.inclusive},
            {"candidate_cdf_raw",std::isfinite(probability)?json(probability):json(nullptr)},{"reference_cdf",ref},
            {"chronological_cdf",fast.cdf(q.axis,q.value,q.inclusive)},{"reference_metric",cl::contextMetric(reference.cdfDiagnostic(q.axis,q.value,q.inclusive))}});}
    if(complete){check(std::abs(value.log_evidence-double(functions.scale+std::log(functions.mass)))<1e-10,"AIS CDF/moment normalizing mass agrees");
        for(size_t axis=0;axis<15;++axis)if(reference.covariance[axis][axis]>0)max_mean=std::max(max_mean,std::abs(value.mean[axis]-reference.mean[axis])/std::sqrt(reference.covariance[axis][axis]));}
    std::vector<double> beta;for(unsigned stage=0;stage<=temperatures;++stage)beta.push_back(cl::jointAnnealingBeta(stage,temperatures));
    return {{"schema_version",1},{"case",smc?"bounded_joint_input_fault_SMC":"bounded_joint_input_fault_annealing"},{"method",method},{"status",complete?"completed":"numerically_unresolved"},{"computed",complete},
        {"steps",steps},{"seed",raw.at("seed")},{"profile",raw.at("profile")},{"stimulus_fnv1a64",raw.at("stimulus_fnv1a64")},
        {"paths_per_node",paths},{"temperatures",temperatures},{"beta",beta},{"input_move",input_move},{"resample_rule",resample_rule},{"input_pcn_step",context?json(nullptr):json(input_step)},
        {"context_block_width",context?4:0},{"slice_trial_limit",context?32:0},{"raw_count",retained},{"input_dimension",2+2*steps},
        {"attempted_paths",total_attempted},{"domain_zero_paths_not_redrawn",total_zero},{"model_points",total_points},{"maximum_model_points",6*paths*(temperatures*(context?32:1)+1)},
        {"mean",complete?json(value.mean):json(nullptr)},{"covariance",complete?json(value.covariance):json(nullptr)},{"log_evidence_estimate",complete?json(value.log_evidence):json(nullptr)},
        {"nodes",nodes},{"CDF_probes",probes},{"CDF_probes_valid",sane},{"maximum_raw_CDF_difference",complete?json(max_cdf):json(nullptr)},
        {"maximum_mean_difference_over_reference_SD",complete?json(max_mean):json(nullptr)},{"path_weight_concentration_ESS",smc?json(nullptr):json(total_weights.ess())},
        {"integration_seconds",kernel_seconds},{"total_seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()},
        {"hypotheses_pruned",0},{"resampling",smc},{"all_prior_nodes_preserved",true},{"resampling_only_computational_samples",smc},{"fitted_input_proposal",false},{"new_truth_histories",0},{"unseen_histories_not_zero_probability",true},
        {"weights_accumulated_before_each_invariant_move",true},{"self_normalized_ratios_not_unbiased",true},
        {"numerical_error_bound_available",false},{"confidence_qualified",false},{"control_qualified",false},{"deadline_qualified",false}};
}
void contracts() {
    const std::array<double,4> prior{.1,.2,.3,.4},log_likelihood{-3,-.2,1,2};double z=0,moment=0;
    for(size_t i=0;i<4;++i){z+=prior[i]*std::exp(log_likelihood[i]);moment+=prior[i]*std::exp(log_likelihood[i])*(i+1);}
    const auto enumerate=[&](bool wrong_after){std::array<double,2> result{};
        const auto walk=[&](auto&& self,unsigned stage,size_t state,double probability,double weight)->void {
            if(stage==4){result[0]+=probability*std::exp(weight);result[1]+=probability*std::exp(weight)*(state+1);return;}
            const double beta=cl::jointAnnealingBeta(stage,3),old=cl::jointAnnealingBeta(stage-1,3);double norm=0;
            for(size_t i=0;i<4;++i)norm+=prior[i]*std::exp(beta*log_likelihood[i]);
            for(size_t next=0;next<4;++next){const double transition=prior[next]*std::exp(beta*log_likelihood[next])/norm;
                self(self,stage+1,next,probability*transition,weight+cl::jointAnnealingIncrement(log_likelihood[wrong_after?next:state],old,beta));}};
        for(size_t state=0;state<4;++state)walk(walk,1,state,prior[state],0);
        return result;};
    const auto correct=enumerate(false),wrong=enumerate(true);
    check(std::abs(correct[0]-z)<1e-12&&std::abs(correct[1]-moment)<1e-11,"exhaustive finite-state AIS recovers full evidence and endpoint moment");
    check(std::abs(wrong[0]-z)>1e-3,"weight-after-transition negative control fails evidence identity");
    for(unsigned count:{1U,16U,32U,64U}){double previous=0;for(unsigned stage=1;stage<=count;++stage){const double beta=cl::jointAnnealingBeta(stage,count);check(beta>previous&&beta<=1,"predeclared beta bridge monotone");previous=beta;}check(previous==1,"endpoint beta exactly one");}
    check(std::isnan(cl::jointAnnealingBeta(2,1))&&std::isnan(cl::jointAnnealingIncrement(1,.5,.4)),"invalid bridge requests refused");
    const double step=.25,retain=std::sqrt(1-step*step);const std::array<double,2> x{.7,-.2},y{-.4,.9};double left=0,right=0;
    for(size_t i=0;i<2;++i){left-=.5*x[i]*x[i]+.5*std::pow((y[i]-retain*x[i])/step,2);right-=.5*y[i]*y[i]+.5*std::pow((x[i]-retain*y[i])/step,2);}
    check(std::abs(left-right)<1e-12,"original Gaussian pCN prior/proposal factors cancel exactly");
    cl::JointAnnealingRandom random{{927401,0,4096}};sc::Random original{927401};for(unsigned i=0;i<256;++i)check(random.normal()==original.normal(),"joint initializer retains original Gaussian bit recipe");
    check(random.draws==512,"bounded original Gaussian bit count");
    check(cl::jointAnnealingIncrement(-INFINITY,0,.5)==-INFINITY,"original zero-domain contribution is zero weight, not a redraw");
    const auto fixture=sc::generate(4,990901,sc::Profile::StochasticDrift);const auto prior_nodes=sc::prior();
    cl::LatentTrajectory original_model(cl::matchedCandidateSettings(false),prior_nodes[1],prior_nodes[1].conditional_prior[0],sc::nominal(0));
    for(unsigned end=2;end<=4;end+=2){check(original_model.declare(sc::plan(end)),"domain contract original plan");
        for(unsigned i=end-1;i<=end;++i)check(original_model.predict(sc::nominal(i)),"domain contract original process");
        for(unsigned i=end-1;i<=end;++i)check(original_model.update(fixture.records[i-1],sc::time(end)),"domain contract original factors");}
    const cl::CollapsedMotionModel model(original_model);check(model.valid(),"domain contract original model");
    struct FixedNormal {double value;size_t normals{};double normal(){++normals;return value;}double uniform(){return .5;}uint64_t bits(){return uint64_t(1)<<63;}};
    FixedNormal outside{1000};cl::JointAnnealingAudit outside_audit;const auto zero=cl::jointAnnealedMotionPath(model,outside,32,.25,outside_audit);
    check(zero.valid&&zero.zero_weight&&outside_audit.model_points==1&&outside_audit.input_proposals==0&&outside.normals==model.inputDimension(),"out-of-domain original draw retained once with zero weight, not redrawn");
    FixedNormal invalid{NAN};cl::JointAnnealingAudit invalid_audit;const auto bad=cl::jointAnnealedMotionPath(model,invalid,32,.25,invalid_audit);
    check(!bad.valid&&!bad.zero_weight,"nonfinite/arithmetic model failure is not a zero-domain observation");
    for(double beta:{.01,.3,1.}) {
        const std::array<double,2> px{.6,.4},pf{.85,.15};const std::array<std::array<double,2>,2> logL{{{{-2,-.1}},{{.4,1.1}}}};
        std::array<std::array<double,2>,2> target{},incoming{},stale{};std::array<double,2> marginal{};double mass=0;
        for(size_t x=0;x<2;++x)for(size_t f=0;f<2;++f){target[x][f]=px[x]*pf[f]*std::exp(beta*logL[x][f]);mass+=target[x][f];marginal[x]+=pf[f]*std::exp(beta*logL[x][f]);}
        for(size_t x=0;x<2;++x)for(size_t f=0;f<2;++f)for(size_t next=0;next<2;++next) {
            const double other=px[1-x]*std::min(1.,marginal[1-x]/marginal[x]);const double transition=next==x?1-other:other;
            for(size_t label=0;label<2;++label)incoming[next][label]+=target[x][f]/mass*transition*pf[label]*std::exp(beta*logL[next][label])/marginal[next];
            stale[next][f]+=target[x][f]/mass*transition;
        }
        double error=0,wrong_error=0;for(size_t x=0;x<2;++x)for(size_t f=0;f<2;++f){error=std::max(error,std::abs(incoming[x][f]-target[x][f]/mass));wrong_error=std::max(wrong_error,std::abs(stale[x][f]-target[x][f]/mass));}
        check(error<1e-14,"complete marginal-input then refreshed-label transition preserves each beta target");
        check(wrong_error>1e-7,"stale label after marginal input is a detected wrong-law negative control");
    }
    // Integrate the systematic offset exactly on every interval with a fixed
    // ancestor map. Offspring means must equal N*w/sum(w), including zero rows.
    for(const std::vector<long double>& w: {std::vector<long double>{1,2,3,2},std::vector<long double>{0,1,0,3}}){
        std::vector<double> edges{0,1};long double sum=0,cumulative=0;for(auto x:w)sum+=x;
        for(auto x:w){cumulative+=x;const double at=double(w.size()*cumulative/sum);edges.push_back(at-std::floor(at));}
        std::sort(edges.begin(),edges.end());std::vector<double> means(w.size());
        for(size_t i=1;i<edges.size();++i)if(edges[i]>edges[i-1]){const auto parents=cl::systematicJointParents(w,(edges[i]+edges[i-1])/2);check(parents.size()==w.size(),"complete systematic ancestry map");
            for(size_t parent:parents){check(w[parent]>0,"zero mass never selected");means[parent]+=edges[i]-edges[i-1];}}
        for(size_t i=0;i<w.size();++i)check(std::abs(means[i]-double(w.size()*w[i]/sum))<1e-14,"systematic offspring expectation preserves original weighted measure");}
    check(cl::systematicJointParents({0,0},.5).empty()&&cl::systematicJointParents({1,-1},.5).empty()&&cl::systematicJointParents({1,NAN},.5).empty()&&cl::systematicJointParents({1,2},1).empty(),"zero/invalid mass and offset fail closed");
    // Exhaustive two-particle, two-temperature evidence/moment proof. Enumerate
    // initial populations, every systematic-parent interval, and a beta-target
    // independent invariant move. A missing accumulated normalizer must fail.
    const std::array<double,2> finite_prior{.4,.6},likelihood{.5,2};
    const auto smc_enumerate=[&](bool omit_first){std::array<double,2> integral{};
        const auto advance=[&](auto&& self,unsigned stage,std::array<size_t,2> state,double probability,double evidence)->void{
            if(stage==3){integral[0]+=probability*evidence;integral[1]+=probability*evidence*(state[0]+state[1])/2;return;}
            const double beta=stage*.5;std::vector<long double> w{std::sqrt(likelihood[state[0]]),std::sqrt(likelihood[state[1]])};const double average=double((w[0]+w[1])/2);
            const double edge=std::fmod(double(2*w[0]/(w[0]+w[1])),1.);const std::array<double,3> edges{0,edge,1};double norm=0;
            for(size_t i=0;i<2;++i)norm+=finite_prior[i]*std::pow(likelihood[i],beta);
            for(size_t e=1;e<3;++e)if(edges[e]>edges[e-1]){const auto parents=cl::systematicJointParents(w,(edges[e]+edges[e-1])/2);check(parents.size()==2,"finite-state resampling map exists");
                for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b){const double transition=finite_prior[a]*std::pow(likelihood[a],beta)/norm*finite_prior[b]*std::pow(likelihood[b],beta)/norm;
                    self(self,stage+1,{a,b},probability*(edges[e]-edges[e-1])*transition,evidence*(omit_first&&stage==1?1:average));}}};
        for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)advance(advance,1,{a,b},finite_prior[a]*finite_prior[b],1);
        return integral;};
    const auto smc_exact=smc_enumerate(false),smc_wrong=smc_enumerate(true);const double finite_z=.4*.5+.6*2;
    check(std::abs(smc_exact[0]-finite_z)<1e-13&&std::abs(smc_exact[1]-.6*2)<1e-13,"joint SMC evidence and unnormalized endpoint moment identity");
    check(std::abs(smc_wrong[0]-finite_z)>1e-3,"omitted earlier island normalizer negative control detected");
    const auto weighted_smc=[&](double threshold,bool reset_skipped){std::array<double,2> integral{};
        const auto advance=[&](auto&& self,unsigned stage,std::array<size_t,2> state,std::array<double,2> previous,double probability,double evidence)->void{
            if(stage==3){integral[0]+=probability*evidence;integral[1]+=probability*evidence*(previous[0]*state[0]+previous[1]*state[1]);return;}
            const double beta=stage*.5;std::vector<long double> w{previous[0]*std::sqrt(likelihood[state[0]]),previous[1]*std::sqrt(likelihood[state[1]])};const double mass=double(w[0]+w[1]);
            const bool resample=double((w[0]+w[1])*(w[0]+w[1])/(w[0]*w[0]+w[1]*w[1]))<threshold;
            const double edge=resample?std::fmod(double(2*w[0]/(w[0]+w[1])),1.):0;const std::array<double,3> edges{0,edge,1};double target_mass=0;
            for(size_t i=0;i<2;++i)target_mass+=finite_prior[i]*std::pow(likelihood[i],beta);
            for(size_t e=1;e<3;++e)if(edges[e]>edges[e-1]){const auto parents=resample?cl::systematicJointParents(w,(edges[e]+edges[e-1])/2):std::vector<size_t>{0,1};
                const std::array<double,2> carried=resample||reset_skipped?std::array<double,2>{.5,.5}:std::array<double,2>{double(w[0])/mass,double(w[1])/mass};
                for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b){const double ka=.5*(a==state[parents[0]])+.5*finite_prior[a]*std::pow(likelihood[a],beta)/target_mass;
                    const double kb=.5*(b==state[parents[1]])+.5*finite_prior[b]*std::pow(likelihood[b],beta)/target_mass;
                    self(self,stage+1,{a,b},carried,probability*(edges[e]-edges[e-1])*ka*kb,evidence*mass);}}};
        for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)advance(advance,1,{a,b},{.5,.5},finite_prior[a]*finite_prior[b],1);
        return integral;};
    for(double threshold:{0.,1.5,2.01}){const auto exact=weighted_smc(threshold,false);check(std::abs(exact[0]-finite_z)<1e-13&&std::abs(exact[1]-.6*2)<1e-13,"carried-weight SMC evidence/moment identity with never/adaptive/always resampling");}
    const auto reset_wrong=weighted_smc(1.5,true);check(std::abs(reset_wrong[0]-finite_z)>1e-3||std::abs(reset_wrong[1]-.6*2)>1e-3,"resetting unequal weights on a skipped resampling step is a detected wrong-law control");
    FixedNormal outside_smc{1000};const auto no_mass=cl::jointMotionSMC(model,outside_smc,2,2);
    check(!no_mass.valid&&no_mass.initial_domain_zero==2&&no_mass.reason=="SMC_zero_mass_node_not_redrawn_or_dropped"&&outside_smc.normals==2*model.inputDimension(),"all-zero island withheld, no redraw or node deletion");
    std::cout<<json{{"case","joint_input_fault_AIS_contracts"},{"checks",checks},{"passed",true},{"confidence_qualified",false}}.dump()<<'\n';
}
}
int main(int argc,char** argv) {
    try{if(argc==1){contracts();return 0;}
        check((argc==5||argc==7||argc==9||argc==11)&&std::string(argv[1])=="--source"&&std::string(argv[3])=="--streams","usage: test_relative_navigation_joint_annealing --source original-reference.json --streams streams.json [--input-move pcn|marginal-slice] [--method ais|smc] [--resample-rule always|ess-half]");
        std::string input_move="pcn",method="ais",rule="always";std::set<std::string> options;
        for(int i=5;i<argc;i+=2){const std::string option=argv[i];check(options.insert(option).second,"duplicate joint option");
            if(option=="--input-move")input_move=argv[i+1];else if(option=="--method")method=argv[i+1];else if(option=="--resample-rule")rule=argv[i+1];else check(false,"unexpected joint integration argument");}
        std::ifstream source(argv[2]),streams(argv[4]);check(bool(source)&&bool(streams),"joint AIS source/streams unavailable");
        std::cout<<experiment(json::parse(source),json::parse(streams),input_move,method,rule).dump()<<'\n';return 0;
    }catch(const std::exception& e){std::cerr<<"joint AIS failed: "<<e.what()<<'\n';return 1;}
}
