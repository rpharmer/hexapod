#include "support/relative_navigation_matched_candidate.hpp"
#include "support/relative_navigation_node_marginal_smc.hpp"
#include "support/relative_navigation_shape_rules.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
unsigned checks{};void check(bool value,const char* message){++checks;if(!value)throw std::runtime_error(message);}
struct Models {std::vector<cl::CollapsedMotionModel> models;std::vector<double> prior;};
Models models(const sc::Fixture& fixture) {
    Models out;const unsigned steps=fixture.records.size();
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
        cl::LatentTrajectory original(cl::matchedCandidateSettings(false),scenario,node,sc::nominal(0));
        for(unsigned end=2;end<=steps;end+=2){check(original.declare(sc::plan(end)),"node marginal original plan");
            for(unsigned i=end-1;i<=end;++i)check(original.predict(sc::nominal(i)),"node marginal original process");
            for(unsigned i=end-1;i<=end;++i)check(original.update(fixture.records[i-1],sc::time(end)),"node marginal original factors");}
        out.models.emplace_back(original);out.prior.push_back(scenario.weight*node.weight);}
    check(out.models.size()==6,"six original nodes required");return out;
}
struct Query {size_t axis{};double value{};bool inclusive{};std::string kind;};
double cdf(const cl::CollapsedGaussian& c,const Query& q){const double v=q.axis<6?c.covariance[q.axis][q.axis]:0;return v>0?.5*std::erfc((c.mean[q.axis]-q.value)/std::sqrt(2*v)):double(q.inclusive?q.value>=c.mean[q.axis]:q.value>c.mean[q.axis]);}
json experiment(const json& raw,const json& stream,double input_step) {
    check(input_step==.25||input_step==.8,"declared node-marginal pCN comparison only");
    const auto start=std::chrono::steady_clock::now();const auto fixture=cl::matchedCandidateFixture(raw);const size_t steps=fixture.records.size();
    check(steps==4||steps==8||steps==16||steps==64,"declared node marginal horizon");
    check(stream.at("schema_version")==2&&stream.at("population_seed").is_number_unsigned(),"one explicit uint64 population stream required");
    size_t m=0;for(const auto& r:fixture.records)m+=r.evidence==cl::Evidence::RawRetained;
    const auto bank=models(fixture);const size_t d=2+2*steps,bits=32*(2*d+m)+32*(1+32*(2*d+1+m));
    cl::JointAnnealingRandom random{{stream.at("population_seed").get<uint64_t>(),0,bits}};
    const auto kernel=std::chrono::steady_clock::now();const auto result=cl::nodeMarginalSMC(bank.models,bank.prior,random,32,32,input_step);
    const double seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-kernel).count();
    std::vector<Query> queries;for(size_t a=0;a<15;++a){const auto& q=raw.at("coverage_diagnostic").at("axes")[a];
        queries.push_back({a,q.at("lower_025"),true,"reference_lower_025"});queries.push_back({a,q.at("upper_975"),true,"reference_upper_975"});
        queries.push_back({a,q.at("truth"),false,"truth_left"});queries.push_back({a,q.at("truth"),true,"truth_right"});}
    cl::SignedMoments moments;cl::ShapeQueries functions(queries.size());std::array<cl::FaultWeightAudit,6> node_mass;bool computed=result.valid;
    for(const auto& c:result.components){std::vector<double> p;for(const auto& q:queries)p.push_back(cdf(c,q));
        if(!moments.add(1.L/32,c.log_weight,c.mean,c.covariance)||!functions.add(1.L/32,c.log_weight,p)||!node_mass[c.node].add(c.log_weight))computed=false;}
    const auto value=moments.finish();const auto probabilities=functions.finish();computed=computed&&value.valid&&probabilities.size()==60;
    bool sane=computed;for(double p:probabilities)sane=sane&&std::isfinite(p)&&p>=0&&p<=1;
    if(computed)for(size_t a=0;a<queries.size();++a)for(size_t b=0;b<queries.size();++b)if(queries[a].axis==queries[b].axis&&(queries[a].value<queries[b].value||(queries[a].value==queries[b].value&&!queries[a].inclusive&&queries[b].inclusive)))sane=sane&&probabilities[a]<=probabilities[b];
    const auto reference=cl::validatedCollapsedRecords(raw).posterior;json probes=json::array(),nodes=json::array(),stages=json::array();double max_cdf=0,max_mean=0,mass=0;
    for(size_t i=0;i<queries.size();++i){const auto& q=queries[i];const double ref=reference.cdf(q.axis,q.value,q.inclusive),p=computed?probabilities[i]:NAN;
        if(computed)max_cdf=std::max(max_cdf,std::abs(p-ref));
        probes.push_back({{"axis",sc::names[q.axis]},{"kind",q.kind},{"value",q.value},{"inclusive",q.inclusive},{"candidate_cdf_raw",computed?json(p):json(nullptr)},{"reference_cdf",ref},{"reference_metric",cl::contextMetric(reference.cdfDiagnostic(q.axis,q.value,q.inclusive))}});}
    if(computed){check(std::abs(value.log_evidence-result.log_evidence)<1e-9,"global mixture posterior and SMC normalizer agree");
        for(size_t a=0;a<15;++a)if(reference.covariance[a][a]>0)max_mean=std::max(max_mean,std::abs(value.mean[a]-reference.mean[a])/std::sqrt(reference.covariance[a][a]));}
    for(size_t n=0;n<6;++n){const auto& w=node_mass[n];const double p=computed?double(std::exp(w.scale-value.log_evidence)*w.sum/32):NAN;
        mass+=p;nodes.push_back({{"node",n},{"original_prior_mass",bank.prior[n]},{"posterior_mass",computed?json(p):json(nullptr)}});}
    if(computed)check(std::abs(mass-1)<1e-10,"six exact conditional node contributions sum to one");
    for(size_t i=0;i<result.stages.size();++i){const auto& s=result.stages[i];stages.push_back({{"beta",s.beta},{"pre_resampling_ESS",s.pre_resampling_ESS},{"maximum_weight",s.maximum_weight},{"selected_parents",s.selected_parents},{"initial_ancestors",s.initial_ancestors},{"resampled",s.resampled},
        {"input_accepts",i<result.stage_input_accepts.size()?json(result.stage_input_accepts[i]):json(nullptr)},{"label_accepts",i<result.stage_label_accepts.size()?json(result.stage_label_accepts[i]):json(nullptr)}});}
    return {{"schema_version",1},{"case","bounded_exact_node_marginal_SMC"},{"status",computed?"completed":"numerically_unresolved"},{"computed",computed},{"failure",computed?"":result.reason},
        {"steps",steps},{"seed",raw.at("seed")},{"profile",raw.at("profile")},{"stimulus_fnv1a64",raw.at("stimulus_fnv1a64")},{"particles",32},{"temperatures",32},{"input_pcn_step",input_step},{"resample_rule","ess-half"},
        {"raw_count",m},{"input_dimension",d},{"population_seed",stream.at("population_seed")},{"bit_draws",random.draws},{"maximum_bit_draws",bits},{"model_points",result.audit.model_points},{"maximum_model_points",6336},
        {"input_proposals",result.audit.input_proposals},{"input_accepts",result.audit.input_accepts},{"domain_rejections",result.audit.domain_rejections},{"label_proposals",result.label_proposals},{"label_accepts",result.label_accepts},
        {"initial_domain_zero_not_redrawn",result.initial_domain_zero},{"component_domain_zero",result.component_domain_zero},{"final_components",result.components.size()},{"nodes",nodes},{"stages",stages},
        {"mean",computed?json(value.mean):json(nullptr)},{"covariance",computed?json(value.covariance):json(nullptr)},{"log_evidence_estimate",computed?json(value.log_evidence):json(nullptr)},
        {"CDF_probes",probes},{"CDF_probes_valid",sane},{"maximum_raw_CDF_difference",computed?json(max_cdf):json(nullptr)},{"maximum_mean_difference_over_reference_SD",computed?json(max_mean):json(nullptr)},
        {"integration_seconds",seconds},{"total_seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()},
        {"exact_all_six_node_marginalization",true},{"resampling",true},{"hypotheses_pruned",0},{"fault_law_unchanged",true},{"fitted_input_proposal",false},{"new_truth_histories",0},
        {"confidence_qualified",false},{"control_qualified",false},{"deadline_qualified",false},{"numerical_error_bound_available",false}};
}
void contracts(){
    const std::vector<double> p{.1,.2,.1,.15,.25,.2};const std::vector<double> l{-2,-.4,.2,.8,1.2,2};
    for(double beta:{0.,.01,.3,1.}){double exact=0;for(size_t n=0;n<6;++n)exact+=p[n]*std::exp(beta*l[n]);check(std::abs(cl::nodeMarginalFactor(l,p,beta)-std::log(exact))<1e-14,"all six node factors summed without evidence estimates");}
    const std::vector<double> zero(6,-INFINITY);check(cl::nodeMarginalFactor(zero,p,0)==0&&cl::nodeMarginalFactor(zero,p,.1)==-INFINITY,"unrestricted original prior at beta zero, zero-domain mass afterwards");
    auto bad=p;bad[0]=0;check(std::isnan(cl::nodeMarginalFactor(l,bad,1)),"missing node prior refuses instead of renormalizing a subset");
    check(std::isnan(cl::nodeMarginalFactor({NAN}, {1},1)),"arithmetic failure is not a domain zero");
    // Full discrete node/input/fault enumeration. Input proposal preserves its
    // original prior; the marginalized MH move and Gibbs label odds must each
    // preserve the exact beta target, including nonseparable node effects.
    const std::array<double,2> pu{.4,.6},pf{.85,.15};
    const auto likelihood=[&](size_t u,size_t f){std::vector<double> out;for(size_t n=0;n<6;++n)out.push_back(l[n]+.3*double(n+1)*u-.7*f+.2*double(n%2)*u*f);return out;};
    for(double beta:{.01,.3,1.}){std::array<std::array<double,2>,2> target{},input_flow{},label_flow{};double total=0;
        for(size_t u=0;u<2;++u)for(size_t f=0;f<2;++f){target[u][f]=pu[u]*pf[f]*std::exp(cl::nodeMarginalFactor(likelihood(u,f),p,beta));total+=target[u][f];}
        for(size_t u=0;u<2;++u)for(size_t f=0;f<2;++f){const double mass=target[u][f]/total,current=cl::nodeMarginalFactor(likelihood(u,f),p,beta),other=cl::nodeMarginalFactor(likelihood(1-u,f),p,beta);
            const double move=pu[1-u]*std::min(1.,std::exp(other-current));input_flow[1-u][f]+=mass*move;input_flow[u][f]+=mass*(1-move);
            const double normal=target[u][0]+target[u][1];for(size_t g=0;g<2;++g)label_flow[u][g]+=mass*target[u][g]/normal;}
        for(size_t u=0;u<2;++u)for(size_t f=0;f<2;++f){check(std::abs(input_flow[u][f]-target[u][f]/total)<1e-14,"node-marginal input MH stationarity");check(std::abs(label_flow[u][f]-target[u][f]/total)<1e-14,"node-marginal all-label Gibbs stationarity");}}
    double full=0,collapsed=0,full_moment=0,collapsed_moment=0;
    for(size_t u=0;u<2;++u)for(size_t f=0;f<2;++f){const auto logs=likelihood(u,f);const double factor=cl::nodeMarginalFactor(logs,p,1);collapsed+=pu[u]*pf[f]*std::exp(factor);
        for(size_t n=0;n<6;++n){const double w=pu[u]*pf[f]*p[n]*std::exp(logs[n]);full+=w;full_moment+=w*(n+u+f);collapsed_moment+=pu[u]*pf[f]*std::exp(factor)*std::exp(std::log(p[n])+logs[n]-factor)*(n+u+f);}}
    check(std::abs(full-collapsed)<1e-13&&std::abs(full_moment-collapsed_moment)<1e-13,"endpoint conditional node/state moments equal full enumeration");
    const auto bridge=[&](bool wrong_increment){std::array<double,2> result{};
        const auto advance=[&](auto&& self,unsigned stage,size_t u,size_t f,double probability,double weight)->void{
            if(stage==3){const auto logs=likelihood(u,f);const double factor=cl::nodeMarginalFactor(logs,p,1);double moment=0;
                for(size_t n=0;n<6;++n)moment+=std::exp(std::log(p[n])+logs[n]-factor)*(n+u+f);
                result[0]+=probability*std::exp(weight);result[1]+=probability*std::exp(weight)*moment;return;}
            const double beta=stage*.5,previous=(stage-1)*.5;const auto current=likelihood(u,f);
            const double increment=wrong_increment?.5*cl::nodeMarginalFactor(current,p,1):cl::nodeMarginalFactor(current,p,beta)-cl::nodeMarginalFactor(current,p,previous);double mass=0;
            for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)mass+=pu[a]*pf[b]*std::exp(cl::nodeMarginalFactor(likelihood(a,b),p,beta));
            for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)self(self,stage+1,a,b,probability*pu[a]*pf[b]*std::exp(cl::nodeMarginalFactor(likelihood(a,b),p,beta))/mass,weight+increment);};
        for(size_t u=0;u<2;++u)for(size_t f=0;f<2;++f)advance(advance,1,u,f,pu[u]*pf[f],0);
        return result;};
    const auto correct=bridge(false),wrong=bridge(true);
    check(std::abs(correct[0]-full)<1e-12&&std::abs(correct[1]-full_moment)<1e-11,"marginal-node bridge increments recover full evidence and state moments");
    check(std::abs(wrong[0]-full)>1e-3,"reusing fixed-likelihood AIS increments with a node-marginal beta target is detected");
    auto bank=models(sc::generate(4,990901,sc::Profile::StochasticDrift));
    struct Outside {size_t normals{};double normal(){++normals;return 1000;}double uniform(){return .5;}uint64_t bits(){return uint64_t(1)<<63;}} outside;
    const auto failed=cl::nodeMarginalSMC(bank.models,bank.prior,outside,2,2);
    check(!failed.valid&&failed.initial_domain_zero==2&&failed.reason=="node_marginal_zero_population_not_redrawn"&&outside.normals==2*bank.models.front().inputDimension(),"zero whole population withheld without conditioned-prior redraw");
    cl::JointAnnealingRandom rng{{780021,0,100000}};const auto positive=cl::nodeMarginalSMC(bank.models,bank.prior,rng,2,2);
    check(positive.valid&&positive.components.size()==12&&positive.audit.model_points==36,"actual original six-node model marginal SMC retains every component");
    check(positive.stage_input_accepts.size()==2&&std::accumulate(positive.stage_input_accepts.begin(),positive.stage_input_accepts.end(),size_t(0))==positive.audit.input_accepts,"stage acceptance counts preserve full totals");
    for(double step:{.25,.8}){const double retain=std::sqrt(1-step*step),x=.7,y=-.4;
        const double left=-.5*x*x-.5*std::pow((y-retain*x)/step,2),right=-.5*y*y-.5*std::pow((x-retain*y)/step,2);
        check(std::abs(left-right)<1e-14,"both pCN scales preserve the original Gaussian prior without changed physical uncertainty");}
    std::cout<<json{{"case","node_marginal_SMC_contracts"},{"passed",true},{"checks",checks},{"confidence_qualified",false}}.dump()<<'\n';
}
}
int main(int argc,char** argv){try{if(argc==1){contracts();return 0;}check((argc==5||argc==7)&&std::string(argv[1])=="--source"&&std::string(argv[3])=="--streams","usage: test_relative_navigation_node_marginal_smc --source original-reference.json --streams population.json [--input-pcn-step 0.25|0.8]");
    if(argc==7)check(std::string(argv[5])=="--input-pcn-step"&&(std::string(argv[6])=="0.25"||std::string(argv[6])=="0.8"||std::string(argv[6])==".25"||std::string(argv[6])==".8"),"declared pCN step argument required");
    std::ifstream source(argv[2]),stream(argv[4]);check(bool(source)&&bool(stream),"node marginal source/stream unavailable");std::cout<<experiment(json::parse(source),json::parse(stream),argc==7?std::stod(argv[6]):.25).dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<"node marginal SMC failed: "<<e.what()<<'\n';return 1;}}
