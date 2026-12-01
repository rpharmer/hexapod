#include "support/relative_navigation_chronological_likelihood.hpp"
#include "support/relative_navigation_chain_comparison.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
size_t checks{};
void require(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
cl::ContinuousInputSettings settings(){cl::ContinuousInputSettings s;s.declared=true;s.faults=sc::settings().faults;
    const auto a=sc::continuousLoading(),b=sc::driftLoading();
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<2;++k){s.initial_covariance[i][j]+=a[i][k]*a[j][k];s.walk_density_covariance[i][j]+=b[i][k]*b[j][k];}
    return s;}
struct Errors {double likelihood{},mean{},covariance{};size_t evaluations{},outside{};};
void compare(const cl::ChronologicalLikelihood& chronological,const cl::CollapsedMotionPoint& point,
        const cl::FaultModel& faults,const std::vector<double>& input,uint64_t labels,Errors& errors){
    const auto value=chronological.evaluate(input,labels,chronological.ids());++errors.evaluations;
    if(!point.valid){require(value.status==cl::BlockPointStatus::OutsideDomain,"domain decisions disagree");++errors.outside;return;}
    require(value.status==cl::BlockPointStatus::Valid,"valid dense path rejected by chronological replay");
    cl::BlockMotionConditional oracle;require(oracle.prepare(point,labels,faults),"original H oracle failed");
    const double e=std::abs(value.log_likelihood-oracle.log_likelihood);errors.likelihood=std::max(errors.likelihood,e);
    require(e<=1e-8*(1+std::abs(oracle.log_likelihood)),"selected-label likelihood differs from original H oracle");
    require(value.predictions+1>=value.observations&&value.maximum_knots<=4,"unplanned Gaussian clone retention");
    for(size_t i=0;i<15;++i){const double expected=i<6?oracle.mean[i]:point.baseline[i];
        const double error=std::abs(value.record.mean[i]-expected);errors.mean=std::max(errors.mean,error);
        require(error<1e-9,"current conditional mean differs from dense batch");}
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j){const double error=std::abs(value.record.covariance[i][j]-oracle.covariance[i][j]);
        errors.covariance=std::max(errors.covariance,error);require(error<1e-10,"current conditional covariance differs from dense batch");}
}
cl::LatentTrajectory complete(const sc::Fixture& fixture,const cl::ContinuousInputSettings& s,
        const cl::SharedInputScenario& scenario,const cl::Node& node,bool bad_gap=false){
    cl::LatentTrajectory model(s,scenario,node,sc::nominal(0));
    for(unsigned end=2;end<=fixture.records.size();end+=2){require(model.declare(sc::plan(end)),"original schedule invalid");
        for(unsigned i=end-1;i<=end;++i){auto k=sc::nominal(i);if(bad_gap&&(i==7||i==8))k.roll=k.pitch=.299;
            require(model.predict(k),"original nominal prediction invalid");}
        for(unsigned i:{end,end-1})require(model.update(fixture.records[i-1],sc::time(end)),"reordered raw admission invalid");}
    return model;
}
json report(const Errors& e){return {{"evaluations",e.evaluations},{"outside_domain",e.outside},
    {"maximum_log_likelihood_error",e.likelihood},{"maximum_current_mean_error",e.mean},
    {"maximum_current_covariance_error",e.covariance}};}
void contracts(){Errors errors;
    for(unsigned frames:{4U,8U,16U,64U})for(auto profile:{sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps}){
        const auto fixture=sc::generate(frames,991123,profile);
        for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
            auto s=settings();
            // Nonzero initial motion/input correlation is not a new prior in
            // a scored experiment; this is a separate algebra contract.
            for(size_t k=0;k<6;++k)s.initial_motion_input_cross[0][k]=.002*sc::continuousLoading()[k][0];
            const cl::LatentTrajectory initial(s,scenario,node,sc::nominal(0));const auto model=complete(fixture,s,scenario,node);
            const cl::CollapsedMotionModel dense(model);const cl::ChronologicalLikelihood replay(model,initial,s);
            require(dense.valid()&&replay.valid()&&dense.inputDimension()==replay.inputDimension(),"original-coordinate adapter invalid");
            sc::Random rng{891123+frames};
            for(size_t trial=0;trial<3;++trial){std::vector<double> input(dense.inputDimension());for(double& u:input)u=.4*rng.normal();
                const auto point=dense.point(input,false,true);
                const uint64_t all=replay.ids().size()==64?UINT64_MAX:(uint64_t(1)<<replay.ids().size())-1;
                for(uint64_t labels:std::array<uint64_t,4>{0,all,all&0x5555555555555555ULL,all&0xaaaaaaaaaaaaaaaaULL})compare(replay,point,s.faults,input,labels,errors);
            }
            std::vector<double> input(dense.inputDimension());auto ids=replay.ids();ids.front()=999;
            require(replay.evaluate(input,0,ids).status==cl::BlockPointStatus::Invalid,"stale packet identity accepted");
            ids=replay.ids();ids[1]=ids[0];require(replay.evaluate(input,0,ids).status==cl::BlockPointStatus::Invalid,"duplicate packet identity accepted");
            input.push_back(0);require(replay.evaluate(input,0,replay.ids()).status==cl::BlockPointStatus::Invalid,"wrong input dimension accepted");input.pop_back();
            input.front()=NAN;require(replay.evaluate(input,0,replay.ids()).status==cl::BlockPointStatus::Invalid,"NaN became a domain-zero weight");
            if(replay.ids().size()<64){input.front()=0;require(replay.evaluate(input,uint64_t(1)<<replay.ids().size(),replay.ids()).status==cl::BlockPointStatus::Invalid,"old label bits silently discarded");}
        }
    }
    const auto fixture=sc::generate(16,991123,sc::Profile::StochasticDriftGaps);const auto scenario=sc::prior()[1];const auto node=scenario.conditional_prior[0];const auto s=settings();
    const cl::LatentTrajectory initial(s,scenario,node,sc::nominal(0));const auto gap=complete(fixture,s,scenario,node,true);
    const cl::CollapsedMotionModel batch(gap);const cl::ChronologicalLikelihood replay(gap,initial,s);require(replay.valid(),"gap geometry test setup invalid");
    std::vector<double> zero(batch.inputDimension());require(!batch.point(zero,false,true).valid,"gap must violate combined beam angle");
    require(replay.evaluate(zero,0,replay.ids()).status==cl::BlockPointStatus::OutsideDomain,"geometry during missing observations was skipped");
    auto invalid=s;invalid.walk_density_covariance[0][0]=-1;
    require(!cl::ChronologicalLikelihood(gap,initial,invalid).valid(),"indefinite process covariance accepted");
    auto out=report(errors);out.update({{"passed",true},{"checks",checks},{"case","chronological_fixed_history_likelihood_contracts"},
        {"initial_cross_correlation_tested",true},{"missing_frame_geometry_tested",true},{"production_connected",false}});
    std::cout<<out.dump()<<'\n';
}
void audit(const std::string& path){
    const auto began=std::chrono::steady_clock::now();std::ifstream stream(path);require(bool(stream),"source unavailable");const json raw=json::parse(stream);
    const auto validated=cl::validatedCollapsedRecords(raw);(void)validated;
    const auto frames=cl::contextUnsigned(raw.at("steps")),seed=cl::contextUnsigned(raw.at("seed"));
    require(frames>=4&&frames<=64&&frames%2==0&&(raw.at("profile")=="drift"||raw.at("profile")=="missing"),"unsupported source history");
    const auto fixture=sc::generate(unsigned(frames),seed,raw.at("profile")=="missing"?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);
    uint64_t fingerprint=14695981039346656037ULL;sc::hashFixture(fingerprint,fixture);
    require(cl::contextMask(raw.at("stimulus_fnv1a64"))==fingerprint,"stimulus mismatch");
    std::vector<cl::CollapsedMotionModel> dense;std::vector<cl::ChronologicalLikelihood> replay;
    const auto s=settings();for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
        const cl::LatentTrajectory initial(s,scenario,node,sc::nominal(0));const auto model=complete(fixture,s,scenario,node);
        dense.emplace_back(model);replay.emplace_back(model,initial,s);require(dense.back().valid()&&replay.back().valid(),"source replay adapter invalid");
        require(raw.at("packet_ids")==json(replay.back().ids()),"original raw IDs differ");}
    Errors errors;size_t rows=0;
    for(const auto& chain:raw.at("temperature_traces"))for(const auto& row:chain.at("rows"))if(row.at("retained").get<bool>()){
        const auto input=row.at("cold_input_innovations").get<std::vector<double>>();const auto labels=cl::contextMask(row.at("cold_labels"));
        for(size_t n=0;n<6;++n){const auto point=dense[n].point(input,false,true);compare(replay[n],point,s.faults,input,labels,errors);}
        ++rows;
    }
    auto out=report(errors);out.update({{"case","chronological_original_source_audit"},{"computed",true},{"source_path",path},
        {"steps",frames},{"audited_retained_rows",rows},{"models_per_row",6},{"all_source_labels_retained",true},
        {"production_connected",false},{"elapsed_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count()}});
    std::cout<<out.dump()<<'\n';
}
}
int main(int argc,char** argv){try{
    if(argc==1)contracts();else {require(argc==3&&std::string(argv[1])=="--source","expected --source ORIGINAL_TRACE.json");audit(argv[2]);}return 0;
}catch(const std::exception& e){std::cerr<<"chronological likelihood: "<<e.what()<<'\n';return 1;}}
