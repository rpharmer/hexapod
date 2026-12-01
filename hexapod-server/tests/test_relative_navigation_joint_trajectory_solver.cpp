#include "support/relative_navigation_joint_trajectory_solver.hpp"
#include "support/relative_navigation_matched_candidate.hpp"
#include "support/relative_navigation_chronological_recursion.hpp"
#include <iostream>
#include <charconv>
#include <set>
#include <fstream>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
namespace {
size_t checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
struct ScalarOriginalPrior {
    bool valid()const{return true;}size_t dimension()const{return 1;}
    cl::JointTrajectoryResidual evaluate(const std::vector<double>& z)const{
        cl::JointTrajectoryResidual r;r.valid=z.size()==1;
        if(r.valid){r.value={z[0],z[0]-1};r.log_normalizer=-.5*std::log(2*sc::pi);}
        return r;
    }
};
struct NonlinearOriginalPrior {
    bool valid()const{return true;}size_t dimension()const{return 1;}
    cl::JointTrajectoryResidual evaluate(const std::vector<double>& z)const{
        cl::JointTrajectoryResidual r;r.valid=z.size()==1;
        if(r.valid){r.value={z[0],2*(z[0]*z[0]-1)};r.log_normalizer=-.5*std::log(2*sc::pi*.25);}
        return r;
    }
};
void scalarContracts(){
    for(double damping:{0.,.001,1.,100.}){
        cl::JointTrajectorySolverSettings s;s.initial_damping=damping;
        const auto fit=cl::solveOriginalJointTrajectory(ScalarOriginalPrior{},std::vector<double>{-2},s);
        check(fit.valid&&fit.converged,"linear original-prior solve converges for every damping");
        check(std::abs(fit.innovation[0]-.5)<1e-8,"one measurement applied exactly once: mean 1/2, not 2/3");
        check(std::abs(fit.local_covariance[0][0]-.5)<1e-10,"final covariance excludes numerical damping");
        check(std::abs(fit.log_local_gaussian_evidence-(-.5*std::log(4*sc::pi)-.25))<1e-8,"linear evidence uses original physical noise");
        for(size_t i=1;i<fit.accepted_objectives.size();++i)
            check(fit.accepted_objectives[i]<fit.accepted_objectives[i-1],"accepted LM steps decrease original objective");
        check(!fit.confidence_qualified&&!fit.control_qualified&&!fit.posterior_mixture_qualified,"MAP does not qualify mixture fusion");
    }
    std::stop_source cancellation;cancellation.request_stop();
    const auto cancelled=cl::solveOriginalJointTrajectory(ScalarOriginalPrior{},std::vector<double>{0},{},cancellation.get_token());
    check(!cancelled.valid&&cancelled.reason=="joint_solver_cancelled","cancel does not publish partial solution");
    const auto nonlinear=cl::solveOriginalJointTrajectory(NonlinearOriginalPrior{},std::vector<double>{2});
    check(nonlinear.valid&&std::abs(nonlinear.innovation[0]-std::sqrt(.875))<1e-7,"LM descends original nonlinear objective, not an inflated-noise model");
}
cl::LatentTrajectory original(const sc::Fixture& fixture,const cl::SharedInputScenario& scenario,const cl::Node& node,bool nonlinear){
    auto s=cl::matchedCandidateSettings(false);
    if(!nonlinear){s.initial_covariance={};s.walk_density_covariance={};}
    cl::LatentTrajectory model(s,scenario,node,sc::nominal(0));
    for(unsigned end=2;end<=fixture.records.size();end+=2){auto p=sc::plan(end);
        for(size_t k=0;k<p.slots.size();++k)p.slots[k].start_us=fixture.records[end-2+k].packet.start_us;
        check(model.declare(p),"joint original plan");
        for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"joint original process");
        for(unsigned i=end-1;i<=end;++i)check(model.update(fixture.records[i-1],sc::time(end)),"joint original evidence");}
    return model;
}
std::array<double,6> motion(const cl::LatentTrajectory::Evaluation& value){
    const auto& x=value.path.back();return {x[0],x[1],x[2],x[3],x[11],x[12]};
}
void originalLinearContracts(){
    for(bool missing:{false,true})for(bool overlap:{false,true}){
        auto fixture=sc::generate(4,991019,missing?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);
        if(overlap)for(size_t i=1;i<fixture.records.size();++i)fixture.records[i].packet.start_us=sc::time(i-1);
        for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
            const auto model=original(fixture,scenario,node,false);const cl::CollapsedMotionModel collapsed(model);
            check(collapsed.valid()&&collapsed.inputDimension()==0,"linear case has no nonlinear nuisance directions");
            const auto point=collapsed.point({},false,true);check(point.valid,"dense conditional linear point");
            const auto bank=cl::enumerateMotionFaults(point,model.faultModel(),8);check(bank.valid,"independent original Gaussian conditioning oracle");
            for(uint64_t mask:{uint64_t(0),(uint64_t(1)<<point.packets.size())-1,
                    ((uint64_t(1)<<point.packets.size())-1)&uint64_t(5)}){
                const cl::OriginalJointTrajectoryProblem problem(model,mask);
                const auto fit=cl::solveOriginalJointTrajectory(problem,std::vector<double>(model.dimension()));
                if(!fit.valid)std::cerr<<"linear reason="<<fit.reason<<" gradient="<<fit.gradient_max<<'\n';
                check(fit.valid,"original chronological linear model solves without covariance ridge");
                const cl::CollapsedGaussian* expected=nullptr;
                for(const auto& c:bank.components)if(c.fault_mask==mask)expected=&c;
                check(expected,"fixed full fault assignment exists in oracle");
                cl::LatentTrajectory::Evaluation final,zero;
                std::vector<double> full;check(problem.expand(fit.innovation,full),"orthogonal original Gaussian coordinates expanded");
                check(model.evaluate(full,final,false)&&model.evaluate(std::vector<double>(model.dimension()),zero,false),"physical path reconstructed");
                const auto fitted=motion(final),baseline=motion(zero);
                std::array<std::vector<double>,6> rows;
                for(auto& row:rows)row.resize(model.dimension());
                for(size_t j=0;j<model.dimension();++j){std::vector<double> unit(model.dimension());unit[j]=1;cl::LatentTrajectory::Evaluation displaced;
                    std::vector<double> expanded;check(problem.expand(unit,expanded)&&model.evaluate(expanded,displaced,false),"original independent physical response");const auto x=motion(displaced);
                    for(size_t i=0;i<6;++i)rows[i][j]=x[i]-baseline[i];}
                for(size_t i=0;i<6;++i){check(std::abs(fitted[i]-expected->mean[i])<1e-10,"linear MAP equals exact Gaussian mean");
                    for(size_t j=0;j<6;++j){double covariance=0;
                        for(size_t a=0;a<model.dimension();++a)for(size_t b=0;b<model.dimension();++b)
                            covariance+=rows[i][a]*fit.local_covariance[a][b]*rows[j][b];
                        check(std::abs(covariance-expected->covariance[i][j])<1e-11,"full physical covariance including static bias agrees");}}
                check(std::abs(fit.log_local_gaussian_evidence-expected->log_weight)<1e-8+1e-11*std::abs(expected->log_weight),"original branch evidence agrees with dense oracle");
            }
        }
    }
}
void retirementContracts(){
    const auto fixture=sc::generate(4,991019,sc::Profile::StochasticDrift);
    const auto make=[&](){cl::ContinuousInputTrajectory filter(cl::matchedCandidateSettings(false));
        check(filter.start(sc::nominal(0),sc::prior(),true),"retirement fixture initial prior");
        for(unsigned end=2;end<=4;end+=2){check(filter.beginWindow(sc::plan(end)),"retirement capture plan");
            for(unsigned i=end-1;i<=end;++i)check(filter.predict(sc::nominal(i)),"retirement predict");
            for(unsigned i=end-1;i<=end;++i)check(filter.update(fixture.records[i-1],sc::time(end)),"retirement raw");}return filter;};
    for(unsigned operation=0;operation<3;++operation){auto f=make();const auto before=f.audit();
        const bool accepted=operation==0?f.refinePrefixBatch(1):operation==1?f.refinePrefixIpls(1):f.smoothPrefixRts();
        check(!accepted&&!f.posterior(sc::time(4)).computed,"unsupported legacy refinement fails closed");
        check(before.log_evidence==f.audit().log_evidence&&before.raw_updates==f.audit().raw_updates,"retirement never applies another likelihood");
        for(size_t i=0;i<before.components.size();++i)
            check(before.components[i].mean==f.audit().components[i].mean&&before.components[i].covariance.values==f.audit().components[i].covariance.values&&before.components[i].log_weight==f.audit().components[i].log_weight,"all branch distributions untouched on rejection");
    }
    auto settings=cl::matchedCandidateSettings(false);settings.ieks_measurement_lambda=.1;
    cl::ContinuousInputTrajectory changed_noise(settings);
    check(!changed_noise.start(sc::nominal(0),sc::prior(),true),"noise inflation cannot masquerade as LM");
    const auto prior=sc::prior();const auto& scenario=prior.front();const auto& node=scenario.conditional_prior.front();
    const auto model=original(fixture,scenario,node,true);const cl::OriginalJointTrajectoryProblem mixed(model,5);
    bool fault=false;check(mixed.faultFor(1,fault)&&fault,"first raw ID uses its own bit");
    check(mixed.faultFor(2,fault)&&!fault,"second raw ID not overwritten by latest fault bit");
    check(mixed.faultFor(3,fault)&&fault&&!mixed.faultFor(999,fault),"fault identity retained, unknown ID rejected");
    check(!cl::OriginalJointTrajectoryProblem(model,16).valid(),"fault bits outside raw history rejected");
}
int replay(int argc,char** argv){
    std::string source;uint64_t node_index=0,mask=0;std::set<std::string> seen;
    for(int i=1;i<argc;++i){const std::string flag=argv[i];
        if((flag!="--source"&&flag!="--node"&&flag!="--fault-mask")||!seen.insert(flag).second||i+1==argc)
            throw std::runtime_error("usage: --source reference.json [--node 0..5] [--fault-mask DECIMAL]");
        const std::string value=argv[++i];if(flag=="--source"){source=value;continue;}
        uint64_t parsed=0;const auto result=std::from_chars(value.data(),value.data()+value.size(),parsed);
        if(result.ec!=std::errc{}||result.ptr!=value.data()+value.size())throw std::runtime_error("invalid unsigned replay option");
        if(flag=="--node")node_index=parsed;else mask=parsed;
    }
    if(source.empty()||node_index>=6)throw std::runtime_error("source and original node 0..5 required");
    std::ifstream file(source);if(!file)throw std::runtime_error("joint replay source unreadable");
    const auto raw=nlohmann::json::parse(file);const auto fixture=cl::matchedCandidateFixture(raw);
    std::vector<cl::LatentTrajectory> models;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior)
        models.push_back(original(fixture,scenario,node,true));
    const cl::OriginalJointTrajectoryProblem problem(models.at(node_index),mask);
    const auto fit=cl::solveOriginalJointTrajectory(problem,std::vector<double>(problem.dimension()));
    std::vector<std::string> ids;for(auto id:problem.packetIds())ids.push_back(std::to_string(id));
    nlohmann::json report={{"case","original_joint_trajectory_fixed_branch_MAP"},{"source",source},
        {"node",node_index},{"fault_mask",std::to_string(mask)},{"raw_ids_in_bit_order",ids},
        {"status",fit.valid?"completed":"numerically_unresolved"},{"reason",fit.reason},
        {"computed",fit.valid},{"dimension",problem.dimension()},{"gradient_max",fit.gradient_max},
        {"evaluations",fit.evaluations},{"linearizations",fit.linearizations},{"accepted_steps",fit.accepted_steps},
        {"rejected_steps",fit.rejected_steps},{"accepted_objectives",fit.accepted_objectives},
        {"original_noise_unchanged",true},{"full_fault_history_fixed_not_latest_bit",true},
        {"posterior_mean_available",false},{"posterior_CDF_available",false},
        {"posterior_mixture_qualified",false},{"confidence_qualified",false},{"control_qualified",false}};
    if(fit.valid){std::vector<double> full;cl::LatentTrajectory::Evaluation path;
        check(problem.expand(fit.innovation,full)&&problem.model().evaluate(full,path,false),"fixed-branch MAP physical reconstruction");
        report["physical_MAP_state"]=path.path.back();
        report["local_Gauss_Newton_log_evidence_NOT_a_mixture_normalizer"]=fit.log_local_gaussian_evidence;
    }
    std::cout<<report.dump()<<'\n';return fit.valid?0:1;
}
}
int main(int argc,char** argv){try{
    if(argc>1)return replay(argc,argv);
    scalarContracts();originalLinearContracts();retirementContracts();
    std::cout<<nlohmann::json{{"case","original_joint_trajectory_solver_contracts"},{"checks",checks},
        {"noise_changed",false},{"likelihood_reapplied",false},{"posterior_mixture_qualified",false},
        {"confidence_qualified",false},{"control_qualified",false}}.dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<"joint solver: "<<e.what()<<'\n';return 1;}}
