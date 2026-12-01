#include "support/relative_navigation_matched_candidate.hpp"
#include "support/relative_navigation_collapsed_motion.hpp"
#include "support/relative_navigation_shape_rules.hpp"
#include <chrono>
#include <fstream>
#include <iostream>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
namespace rn=test_local::relative_navigation;
using json=nlohmann::json;
namespace {
unsigned checks{};
void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
struct Query {size_t axis{};double value{};bool inclusive{};std::string kind;};
bool validCdfQueries(const std::vector<Query>& queries,const std::vector<double>& values) {
    if(queries.size()!=values.size())return false;
    for(double x:values)if(!std::isfinite(x)||x<0||x>1)return false;
    for(size_t a=0;a<queries.size();++a)for(size_t b=0;b<queries.size();++b)if(queries[a].axis==queries[b].axis) {
        const bool ordered=queries[a].value<queries[b].value||
            (queries[a].value==queries[b].value&&!queries[a].inclusive&&queries[b].inclusive);
        if(ordered&&values[a]>values[b])return false;
    }
    return true;
}
double conditionalCdf(const cl::CollapsedGaussian& c,const Query& q) {
    const double variance=q.axis<6?c.covariance[q.axis][q.axis]:0;
    if(variance<0)return NAN;
    return variance>0?.5*std::erfc((c.mean[q.axis]-q.value)/std::sqrt(2*variance)):
        double(q.inclusive?q.value>=c.mean[q.axis]:q.value>c.mean[q.axis]);
}
struct Branch {size_t node{};unsigned mask{};double node_prior{};cl::SignedMomentResult result;};
json experiment(const json& raw,const std::string& rule,const cl::ShapeSobolGrid* grid) {
    const auto start=std::chrono::steady_clock::now();const auto fixture=cl::matchedCandidateFixture(raw);
    const unsigned steps=unsigned(fixture.records.size());check(steps==4||steps==8||steps==16,"only declared prefix horizons supported");
    unsigned retained=0;for(const auto& record:fixture.records)retained+=record.evidence==cl::Evidence::RawRetained;
    const unsigned dimension=2+2*steps;const size_t points=cl::shapePointCount(dimension,rule);check(points>0,"unknown rule or unsupported innovation dimension");
    json base={{"schema_version",1},{"case","bounded_original_innovation_shape_candidate"},{"rule",rule},{"steps",steps},
        {"seed",raw.at("seed")},{"profile",raw.at("profile")},{"stimulus_fnv1a64",raw.at("stimulus_fnv1a64")},
        {"input_dimension",dimension},{"raw_count",retained},{"points_per_node",points},{"new_random_streams",0},
        {"new_truth_histories",0},{"hypotheses_pruned",0},{"confidence_qualified",false},{"control_qualified",false},
        {"CDF_probes_not_full_distribution_validation",true},{"finite_rule_does_not_bound_missed_tail_mass",true}};
    // Refuse before model construction. Exhaustive labels are an explicit
    // bounded short-prefix comparator, not an exponential runtime algorithm.
    constexpr uint64_t budget=300000;
    const uint64_t states=6*uint64_t(points)*(uint64_t(1)<<retained);
    base["planned_conditional_output_states"]=states;base["maximum_conditional_output_states"]=budget;
    if(retained>8||states>budget){base["status"]="capacity_refused";base["computed"]=false;base["CDF_probes_valid"]=false;
        base["reason"]=retained>8?"exhaustive_fault_capacity":"conditional_output_state_budget";return base;}
    const auto quadrature=cl::shapeRule(dimension,rule,grid);check(quadrature.size()==points,"declared original-coordinate quadrature available");
    std::vector<Query> queries;
    for(size_t axis=0;axis<15;++axis){const auto& a=raw.at("coverage_diagnostic").at("axes")[axis];
        queries.push_back({axis,a.at("lower_025"),true,"reference_lower_025"});queries.push_back({axis,a.at("upper_975"),true,"reference_upper_975"});
        queries.push_back({axis,a.at("truth"),false,"truth_left"});queries.push_back({axis,a.at("truth"),true,"truth_right"});}
    cl::ShapeQueries functions(queries.size());std::vector<Branch> branches;json nodes=json::array();size_t node_index=0;
    const auto integration_start=std::chrono::steady_clock::now();bool complete=true;
    for(const auto& scenario:sc::prior())for(const auto& prior:scenario.conditional_prior) {
        cl::LatentTrajectory original(cl::matchedCandidateSettings(false),scenario,prior,sc::nominal(0));
        for(unsigned end=2;end<=steps;end+=2){check(original.declare(sc::plan(end)),"original shape capture plan");
            for(unsigned i=end-1;i<=end;++i)check(original.predict(sc::nominal(i)),"original shape process innovations");
            for(unsigned i=end-1;i<=end;++i)check(original.update(fixture.records[i-1],sc::time(end)),"original shape raw factors");}
        const cl::CollapsedMotionModel model(original);check(model.valid()&&model.inputDimension()==dimension,"every original input direction retained");
        const auto center=model.point(std::vector<double>(dimension),false,true);check(center.valid,"original node anchor");
        const size_t alternatives=size_t(1)<<retained;std::vector<cl::SignedMoments> moments(alternatives,cl::SignedMoments(center.baseline));
        size_t visited=0,zero=0;long double mass=0,absolute_mass=0,zero_mass=0,zero_absolute=0;bool valid=true;
        for(const auto& q:quadrature){++visited;mass+=q.weight;absolute_mass+=std::abs(q.weight);const auto p=model.point(q.input,false,true);
            if(!p.valid){std::vector<double> full;cl::LatentTrajectory::Evaluation evaluation;cl::LatentTrajectory::Failure failure;
                if(!model.expand(q.input,full)||original.evaluate(full,evaluation,false,&failure)){valid=false;break;}
                const std::string reason=failure.reason;if(reason!="initial_input_out_of_domain"&&reason!="predicted_input_out_of_domain"&&reason!="exposure_projection_out_of_domain"){valid=false;break;}
                ++zero;zero_mass+=q.weight;zero_absolute+=std::abs(q.weight);continue;}
            const auto all=cl::enumerateMotionFaults(p,original.faultModel(),8);if(!all.valid||all.components.size()!=alternatives){valid=false;break;}
            std::vector<bool> seen(alternatives);
            for(const auto& c:all.components){if(c.fault_mask>=alternatives||seen[c.fault_mask]){valid=false;break;}seen[c.fault_mask]=true;
                std::vector<double> values;for(const auto& query:queries)values.push_back(conditionalCdf(c,query));
                if(!moments[c.fault_mask].add(q.weight,c.log_weight,c.mean,c.covariance)||
                   !functions.add(q.weight,c.log_weight+std::log(scenario.weight*prior.weight),values)){valid=false;break;}}
            if(!valid)break;
        }
        valid=valid&&visited==points&&std::abs(mass-1)<1e-11L;complete=complete&&valid;
        nodes.push_back({{"node",node_index},{"points",visited},{"rule_complete",valid},{"signed_prior_mass",double(mass)},{"absolute_prior_mass",double(absolute_mass)},
            {"domain_zero_points",zero},{"signed_domain_zero_mass",double(zero_mass)},{"absolute_domain_zero_mass",double(zero_absolute)}});
        for(size_t mask=0;mask<alternatives;++mask){auto value=moments[mask].finish();value.valid=value.valid&&valid;complete=complete&&value.valid;
            branches.push_back({node_index,unsigned(mask),scenario.weight*prior.weight,value});}
        ++node_index;
    }
    const double integration_seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-integration_start).count();
    double evidence=-INFINITY;for(const auto& b:branches)if(b.result.valid)evidence=cl::LatentTrajectory::logAdd(evidence,std::log(b.node_prior)+b.result.log_evidence);
    std::array<double,15> mean{};std::array<std::array<double,15>,15> covariance{};json parts=json::array();
    if(complete){for(const auto& b:branches){const double w=std::exp(std::log(b.node_prior)+b.result.log_evidence-evidence);
            for(size_t i=0;i<15;++i)mean[i]+=w*b.result.mean[i];}
        for(const auto& b:branches){const double w=std::exp(std::log(b.node_prior)+b.result.log_evidence-evidence);
            for(size_t i=0;i<15;++i)for(size_t j=0;j<15;++j)covariance[i][j]+=w*(b.result.covariance[i][j]+(b.result.mean[i]-mean[i])*(b.result.mean[j]-mean[j]));}
        complete=rn::detail::covariancePsd(covariance,15);}
    for(const auto& b:branches)parts.push_back({{"node",b.node},{"original_raw_fault_mask",b.mask},{"computed",b.result.valid},
        {"log_evidence_including_fault_prior",b.result.valid?json(b.result.log_evidence):json(nullptr)},
        {"node_prior",b.node_prior},{"absolute_over_signed_evidence",b.result.cancellation_ratio},
        {"mean",b.result.valid?json(b.result.mean):json(nullptr)},{"covariance",b.result.valid?json(b.result.covariance):json(nullptr)},
        {"posterior_probability",complete?json(std::exp(std::log(b.node_prior)+b.result.log_evidence-evidence)):json(nullptr)}});
    const auto reference=cl::validatedCollapsedRecords(raw).posterior;const auto fast=cl::runMatchedCandidate(fixture,false).posterior;
    check(fast.computed,"unchanged chronological comparison available");const auto values=functions.finish();bool probabilities_valid=complete&&values.size()==queries.size();
    json probes=json::array();double maximum_cdf_difference=0,maximum_fast_cdf_difference=0;
    for(size_t i=0;i<queries.size();++i){const auto& q=queries[i];const double ref=reference.cdf(q.axis,q.value,q.inclusive),prior=fast.cdf(q.axis,q.value,q.inclusive);
        const double value=values.size()==queries.size()?values[i]:NAN;probabilities_valid=probabilities_valid&&std::isfinite(value)&&value>=0&&value<=1;
        if(std::isfinite(value))maximum_cdf_difference=std::max(maximum_cdf_difference,std::abs(value-ref));
        maximum_fast_cdf_difference=std::max(maximum_fast_cdf_difference,std::abs(prior-ref));
        probes.push_back({{"axis",sc::names[q.axis]},{"kind",q.kind},{"value",q.value},{"inclusive",q.inclusive},
            {"candidate_cdf_raw",std::isfinite(value)?json(value):json(nullptr)},{"reference_cdf",ref},{"chronological_cdf",prior},
            {"reference_metric",cl::contextMetric(reference.cdfDiagnostic(q.axis,q.value,q.inclusive))}});}
    probabilities_valid=probabilities_valid&&validCdfQueries(queries,values);
    if(complete){const double functional_evidence=double(functions.scale+std::log(functions.mass));check(std::abs(functional_evidence-evidence)<1e-10,"functional and full-mixture evidence normalization agree");}
    base.update({{"status",complete?"completed":"numerically_unresolved"},{"computed",complete},{"CDF_probes_valid",probabilities_valid},{"CDF_validation_revision",2},
        {"mean",complete?json(mean):json(nullptr)},{"covariance",complete?json(covariance):json(nullptr)},{"log_evidence",complete?json(evidence):json(nullptr)},
        {"nodes",nodes},{"branches",parts},{"CDF_probes",probes},{"maximum_raw_CDF_difference",maximum_cdf_difference},
        {"maximum_chronological_CDF_difference",maximum_fast_cdf_difference},{"reference_mean",reference.mean},{"reference_covariance",reference.covariance},
        {"chronological_mean",fast.mean},{"chronological_covariance",fast.covariance},{"integration_seconds",integration_seconds},
        {"total_seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()},
        {"CDFs_use_conditional_motion_and_actual_input_points_not_fitted_branch_Gaussians",true},
        {"invalid_probability_probes_are_not_clipped",true},{"quantiles_computed",false}});
    return base;
}
void contracts() {
    for(unsigned d:{1U,2U,10U,18U,34U})for(const std::string rule:{"spherical","sparse1","sparse2"}) {
        const auto points=cl::shapeRule(d,rule);check(points.size()==cl::shapePointCount(d,rule),"declared point count");long double mass=0,first=0,second=0,fourth=0,cross=0;
        for(const auto& p:points){mass+=p.weight;first+=p.weight*p.input[0];second+=p.weight*p.input[0]*p.input[0];fourth+=p.weight*std::pow(p.input[0],4);if(d>1)cross+=p.weight*p.input[0]*p.input[0]*p.input[1]*p.input[1];}
        check(std::abs(mass-1)<1e-11L&&std::abs(first)<1e-12&&std::abs(second-1)<1e-11L,"independent normalized Gaussian moments");
        if(rule!="spherical")check(std::abs(fourth-3)<1e-10,"univariate fourth moment");
        if(rule=="sparse2"&&d>1)check(std::abs(cross-1)<1e-10,"independent cross fourth moment");
    }
    for(double p:{1e-8,.001,.025,.5,.975,.999,1-1e-8}){const double x=cl::shapeNormalQuantile(p);check(std::abs(.5*std::erfc(-x/std::sqrt(2.))-p)<1e-14,"independent inverse-normal CDF roundtrip");}
    check(!std::isfinite(cl::shapeNormalQuantile(0))&&!std::isfinite(cl::shapeNormalQuantile(1)),"no endpoint clipping");
    cl::ShapeQueries signed_rule(2);check(signed_rule.add(2,0,{1,0})&&signed_rule.add(-1,0,{0,1}),"signed functional terms retained");
    const auto invalid=signed_rule.finish();check(invalid==std::vector<double>({2,-1}),"negative/out-of-range CDF not clipped into a probability");
    check(!signed_rule.add(1,0,{NAN,0}),"invalid conditional CDF is an arithmetic failure");
    cl::CollapsedGaussian c;c.mean[0]=.2;c.covariance[0][0]=.04;c.mean[10]=.1;
    check(std::abs(conditionalCdf(c,{0,.2,true,""})-.5)<1e-14,"conditional affine-motion Gaussian CDF");
    check(conditionalCdf(c,{10,.1,false,""})==0&&conditionalCdf(c,{10,.1,true,""})==1,"nonlinear input is an actual point, never a fitted Gaussian");
    const std::vector<Query> atoms{{10,.1,false,"left"},{10,.1,true,"right"},{10,.2,true,"upper"}};
    check(validCdfQueries(atoms,{.2,.3,.4}),"ordered inclusive and exclusive atom probabilities");
    check(!validCdfQueries(atoms,{.3,.2,.4}),"same-point left CDF cannot exceed right CDF");
    check(!validCdfQueries(atoms,{.2,.4,.3}),"different-point monotonicity checked");
    check(!validCdfQueries(atoms,{.2,.3,1.01})&&!validCdfQueries(atoms,{.2,.3}),"probe bounds and dimensions checked without clipping");
    check(cl::shapeRule(35,"spherical").empty()&&cl::shapeRule(10,"unknown").empty()&&cl::shapeRule(10,"sobol128").empty(),"capacity, rule and missing-grid refusals");
    json grid={{"schema_version",1},{"dimensions",34},{"base_points",1024},{"bits",30},{"kind","fixed_digital_shift_Sobol_words"},{"random_scramble",false},{"shift_multiplier",2654435769ULL}};
    grid["words"]=std::vector<std::vector<uint64_t>>(1024,std::vector<uint64_t>(34,1234567));const cl::ShapeSobolGrid valid_grid(grid);check(valid_grid.valid,"grid dimensions and word schema");
    const auto antithetic=cl::shapeRule(10,"sobol128",&valid_grid);check(antithetic.size()==128,"declared deterministic antithetic grid");
    for(size_t k=0;k<antithetic.size();k+=2)for(size_t j=0;j<10;++j)check(antithetic[k].input[j]==-antithetic[k+1].input[j],"all Gaussian directions paired without randomness");
    grid["words"][0][0]=uint64_t(1)<<30;check(!cl::ShapeSobolGrid(grid).valid,"grid word overflow rejected");grid["words"][0][0]=0;grid["words"][0].erase(0);check(!cl::ShapeSobolGrid(grid).valid,"grid dimension mismatch rejected");
    std::cout<<json{{"case","bounded_shape_candidate_contracts"},{"checks",checks},{"passed",true},{"qualified",false}}.dump()<<'\n';
}
}
int main(int argc,char** argv) {
    try {if(argc==1){contracts();return 0;}
        check(argc==7&&std::string(argv[1])=="--source"&&std::string(argv[3])=="--rule"&&std::string(argv[5])=="--grid","usage: test_relative_navigation_shape_candidate --source reference.json --rule spherical|sparse1|sparse2|sobol128|sobol512|sobol2048 --grid grid.json");
        std::ifstream source(argv[2]),data(argv[6]);check(bool(source)&&bool(data),"source or grid unavailable");const cl::ShapeSobolGrid grid(json::parse(data));check(grid.valid,"invalid Sobol grid schema");
        std::cout<<experiment(json::parse(source),argv[4],&grid).dump()<<'\n';return 0;
    }catch(const std::exception& e){std::cerr<<"shape candidate failed: "<<e.what()<<'\n';return 1;}
}
