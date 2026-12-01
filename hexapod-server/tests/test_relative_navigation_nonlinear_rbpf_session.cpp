#include "support/relative_navigation_nonlinear_rbpf_session.hpp"
#include "support/relative_navigation_rbpf_report.hpp"
#include <fstream>
#include <iostream>
#include <thread>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
using Knot=test_local::relative_navigation::ExposureKnot;
namespace {
size_t checks{};void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
constexpr uint64_t seed=0x76402a13;
void compactDistributionContracts(){cl::SharedTrajectoryPosterior full;cl::CompactRbpfPosterior compact;full.computed=compact.computed=true;
    const std::array<double,3> weights{.2,.5,.3};
    for(size_t i=0;i<3;++i){cl::SharedTrajectoryPart a;cl::CompactRbpfPart b;a.weight=b.weight=weights[i];
        for(size_t axis=0;axis<15;++axis)a.mean[axis]=b.mean[axis]=(double(i)-1)*(axis+1)*.02;
        for(size_t axis=0;axis<6;++axis)a.covariance[axis][axis]=b.covariance[axis][axis]=.001*(axis+1);
        full.parts.push_back(a);compact.parts.push_back(b);}
    for(size_t axis=0;axis<15;++axis){for(double probability:{.0001,.05,.5,.95,.9999})
            check(full.quantile(axis,probability)==compact.quantile(axis,probability),"compact quantiles retain Gaussian and atomic limits");
        check(std::isnan(compact.quantile(axis,0))&&std::isnan(compact.quantile(axis,1)),"compact quantile excludes invalid probabilities");}
    check(std::isnan(compact.quantile(15,.5))&&std::isnan(compact.quantile(0,NAN)),"compact quantile domain refusal");
    cl::CompactRbpfPosterior empty;check(std::isnan(empty.cdf(0,0))&&std::isnan(empty.quantile(0,.5)),"no fabricated prior-only distribution");
}
template<class Session=cl::NonlinearRbpfSession>Session start(uint64_t stream=seed,bool parallel=false,size_t workers=0,unsigned labels=2,bool coupled=false,bool indexed=false,bool coupled_resampling=false,bool rejuvenation=false){Session s(parallel,workers,labels,coupled,indexed,coupled_resampling,rejuvenation);const auto p=sc::plan(2);
    check(s.start(sc::prior(),sc::nominal(0),{p.epoch,p.stream,p.calibration_revision},stream),"session starts all six models and twelve populations");return s;}
std::vector<Knot> knots(unsigned end){return {sc::nominal(end-1),sc::nominal(end)};}
std::vector<cl::TrajectoryRecord> records(const sc::Fixture& f,unsigned end){return {f.records[end-2],f.records[end-1]};}
cl::NonlinearRbpfSession::Frontier frontier(unsigned end){return {true,{sc::plan(end+2)}};}
void equal(const std::vector<cl::BoundedNonlinearNode>& a,const std::vector<cl::BoundedNonlinearNode>& b){
    check(a.size()==b.size()&&a.size()==12,"all model/replica populations retained");
    for(size_t i=0;i<a.size();++i){const auto& x=a[i];const auto& y=b[i];
        check(x.logEvidence()==y.logEvidence()&&x.logPrior()==y.logPrior()&&x.resamplings()==y.resamplings()&&
            x.sampledFaults()==y.sampledFaults()&&x.domainZeros()==y.domainZeros(),"persistent evidence and stream accounting match");
        check(x.particles().size()==256&&y.particles().size()==256,"declared population budget unchanged");
        for(size_t j=0;j<x.particles().size();++j){const auto& p=x.particles()[j];const auto& q=y.particles()[j];
            check(p.log_weight==q.log_weight&&p.initial_ancestor==q.initial_ancestor&&p.recent_fault_bits==q.recent_fault_bits&&p.fault_bank.size()==q.fault_bank.size(),"particle mass, ancestry and pending labels match");
            for(size_t k=0;k<p.fault_bank.size();++k){const auto& u=p.fault_bank[k];const auto& v=q.fault_bank[k];
                check(u.log_weight==v.log_weight&&u.mask==v.mask&&u.motion.mean==v.motion.mean&&u.motion.covariance.values==v.motion.covariance.values,
                      "complete conditional Gaussian bank retained exactly");}}
    }
}
template<class Session=cl::NonlinearRbpfSession>void parity(sc::Profile profile,bool retire){const auto f=sc::generate(4,991031,profile);auto session=start<Session>();
    check(!session.publication().publishable,"prior-only result cannot publish");
    for(unsigned end=2;end<=4;end+=2){const typename Session::Frontier future{true,{sc::plan(end+2)}};const auto update=session.admit(sc::plan(end),knots(end),records(f,end),sc::time(end),retire?&future:nullptr);
        check(update.committed&&update.committed_windows==end/2,"one new window commits persistently");
        const auto publication=session.publication();
        check(!publication.confidence_qualified&&!publication.control_qualified,"timeliness grants no authority");
        check(publication.publishable==(publication.posterior.computed&&publication.acquisition_age_seconds<=.05),"full publication age includes summary work");
        auto prefix=f;prefix.records.resize(end);const auto cold=cl::estimateBoundedNonlinearRbpf(prefix,seed,true,false,false,false,true,2,retire);
        check(cold.computed,"cold same-stream oracle computes");equal(session.nodes(),cold.nodes);
        cl::SharedTrajectoryPosterior numerical;check(cl::summarizeBoundedNonlinearNodes(session.nodes(),numerical),"diagnostic numerical export independent of publication deadline");
        check(numerical.mean==cold.posterior.mean&&numerical.covariance==cold.posterior.covariance,"full output mean/covariance exactly match cold prefix");
        cl::SharedTrajectoryPosterior parallel;check(cl::summarizeBoundedNonlinearNodes(session.nodes(),parallel,true),"fixed six-worker summary computes");
        check(parallel.mean==numerical.mean&&parallel.covariance==numerical.covariance&&parallel.parts.size()==numerical.parts.size(),"parallel summary retains reduction order and complete covariance");
        for(size_t component=0;component<numerical.parts.size();++component){const auto& a=numerical.parts[component];const auto& b=parallel.parts[component];
            check(a.weight==b.weight&&a.mean==b.mean&&a.covariance==b.covariance,"every parallel output component equals serial output exactly");}
        for(bool parallel_output:{false,true}){cl::CompactRbpfPosterior compact;
            check(cl::summarizeBoundedNonlinearNodes(session.nodes(),compact,parallel_output),"compact output computes with full PSD audits");
            check(compact.mean==numerical.mean&&compact.covariance==numerical.covariance&&compact.parts.size()==numerical.parts.size(),"compact output retains full mixture covariance exactly");
            check(compact.covariance[10][10]>0&&compact.covariance[13][13]>0,"sampled height and gain uncertainty are NOT zeroed in the posterior");
            for(size_t component=0;component<numerical.parts.size();++component){const auto& a=numerical.parts[component];const auto& b=compact.parts[component];
                check(a.weight==b.weight&&a.mean==b.mean,"compact component preserves weight, order and all fifteen means");
                for(size_t i=0;i<15;++i)for(size_t j=0;j<15;++j)
                    check(a.covariance[i][j]==(i<6&&j<6?b.covariance[i][j]:0.),"compact component reconstructs all conditional covariance elements");}
            for(size_t axis=0;axis<15;++axis)for(bool inclusive:{false,true})for(double value:std::array<double,4>{.01,numerical.parts.front().mean[axis],-INFINITY,INFINITY})
                check(compact.cdf(axis,value,inclusive)==numerical.cdf(axis,value,inclusive),"compact CDF retains both atom limits and infinite tails");
            check(std::isnan(compact.cdf(15,0))&&std::isnan(compact.cdf(0,NAN)),"compact CDF invalid-domain refusal retained");}
        for(size_t axis=0;axis<15;++axis)for(bool inclusive:{false,true})
            check(numerical.cdf(axis,.01,inclusive)==cold.posterior.cdf(axis,.01,inclusive),"both CDF limits retained");}
    std::this_thread::sleep_for(std::chrono::milliseconds(55));const auto stale=session.publication();
    check(!stale.publishable&&!stale.posterior.computed&&stale.acquisition_age_seconds>.05,"expired output withheld without exposing stale mixture");
}
void admission(){const auto f=sc::generate(6,991031,sc::Profile::StochasticDrift);auto session=start();auto future=frontier(2);
    check(session.admit(sc::plan(2),knots(2),records(f,2),sc::time(2),&future).committed,"admission control initialized");
    const auto before=session.nodes();
    auto reject=[&](const cl::CapturePlan& p,const std::vector<Knot>& k,const std::vector<cl::TrajectoryRecord>& r,uint64_t host,const cl::NonlinearRbpfSession::Frontier* pending=nullptr){
        check(!session.admit(p,k,r,host,pending).committed&&session.committedWindows()==1,"bad window does not commit");
        check(!session.publication().publishable,"failed admission fences previous output");equal(before,session.nodes());};
    reject(sc::plan(2),knots(2),records(f,2),sc::time(2));
    auto p=sc::plan(4);++p.epoch;reject(p,knots(4),records(f,4),sc::time(4));
    p=sc::plan(4);++p.calibration_revision;reject(p,knots(4),records(f,4),sc::time(4));
    p=sc::plan(4);++p.slots.front().start_us;auto altered=records(f,4);++altered.front().packet.start_us;
    reject(p,knots(4),altered,sc::time(4));
    check(session.admit(p,knots(4),altered,sc::time(4)).reason=="changed_predeclared_capture","future acquisition declaration is binding when consumed");
    auto r=records(f,4);r.back().packet.mean_rate[0]=NAN;reject(sc::plan(4),knots(4),r,sc::time(4));
    r=records(f,4);r.back().evidence=cl::Evidence::ExogenousMissing;r.back().exogenous_missing_qualified=false;
    reject(sc::plan(4),knots(4),r,sc::time(4));
    future=frontier(4);future.complete=false;reject(sc::plan(4),knots(4),records(f,4),sc::time(4),&future);
    future=frontier(4);++future.unconsumed.front().stream;reject(sc::plan(4),knots(4),records(f,4),sc::time(4),&future);
    future=frontier(4);++future.unconsumed.front().slots.front().start_us;
    // Full numerical update succeeds before retirement refuses the absent
    // boundary. No partial bank/RNG commit may leak out of the transaction.
    reject(sc::plan(4),knots(4),records(f,4),sc::time(4),&future);
    future=frontier(4);check(session.admit(sc::plan(4),knots(4),records(f,4),sc::time(4),&future).committed,"rejected transaction did not consume random draws or evidence");
    auto prefix=f;prefix.records.resize(4);const auto cold=cl::estimateBoundedNonlinearRbpf(prefix,seed,true,false,false,false,true,2,true);
    check(cold.computed,"recovery oracle valid");equal(session.nodes(),cold.nodes);
    check(!session.admit(sc::plan(6),knots(6),records(f,6),sc::time(6)+51000).committed,"stale capture refused");
    check(!session.admit(sc::plan(6),knots(6),records(f,6),sc::time(6)).committed&&!session.publication().publishable,
          "clock rollback after rejected future time cannot revive stale bank");
    check(session.committedWindows()==2,"deadline failures retain numerical bank but do not consume captures");
}
void poolParity(){const auto f=sc::generate(4,991031,sc::Profile::StochasticDrift);
    for(size_t workers:{1U,6U}){auto serial=start<cl::CompactNonlinearRbpfSession>(seed,true);auto pooled=start<cl::CompactNonlinearRbpfSession>(seed,true,workers);
        check(pooled.nodeWorkers()==workers,"explicit bounded persistent worker count");
        for(unsigned end=2;end<=4;end+=2){const cl::CompactNonlinearRbpfSession::Frontier pending{true,{sc::plan(end+2)}};
            if(end==4){std::stop_source stopped;stopped.request_stop();const auto before=pooled.nodes();
                check(!pooled.admit(sc::plan(end),knots(end),records(f,end),sc::time(end),&pending,stopped.get_token()).committed,"cancelled session cannot partially commit");
                equal(before,pooled.nodes());check(!pooled.publication().publishable,"cancellation fences the old publication");}
            check(serial.admit(sc::plan(end),knots(end),records(f,end),sc::time(end),&pending).committed&&
                  pooled.admit(sc::plan(end),knots(end),records(f,end),sc::time(end),&pending).committed,"both execution paths commit identical windows");
            equal(serial.nodes(),pooled.nodes());cl::CompactRbpfPosterior a,b;
            check(serial.diagnosticPosterior(a)&&pooled.diagnosticPosterior(b),"persistent output worker reuse computes");
            check(a.mean==b.mean&&a.covariance==b.covariance&&a.parts.size()==b.parts.size(),"persistent worker schedule preserves complete posterior");
            for(size_t i=0;i<a.parts.size();++i)check(a.parts[i].weight==b.parts[i].weight&&a.parts[i].mean==b.parts[i].mean&&a.parts[i].covariance==b.parts[i].covariance,"worker count cannot change component order or values");}}
}
void pathRejuvenationLaw(){
    check(cl::priorProposalAccept(0,0,.5),"equal likelihoods accept an open uniform");
    check(!cl::priorProposalAccept(-INFINITY,0,.1)&&!cl::priorProposalAccept(0,-INFINITY,.1),"non-finite likelihoods do not move the particle");
    check(cl::priorProposalAccept(std::log(.5),0,.4)&&!cl::priorProposalAccept(std::log(.5),0,.6),"prior-proposal acceptance is the likelihood ratio");
    check(!cl::priorProposalAccept(1,0,0)&&!cl::priorProposalAccept(1,0,1),"closed uniforms are refused");
    const auto fixture=sc::generate(4,991031,sc::Profile::StochasticDrift);
    auto session=start<cl::CompactNonlinearRbpfSession>(seed,false,0,1,false,false,false,true);
    for(unsigned end=2;end<=4;end+=2){const cl::CompactNonlinearRbpfSession::Frontier future{true,{sc::plan(end+2)}};
        const auto admitted=session.admit(sc::plan(end),knots(end),records(fixture,end),sc::time(end),&future);
        if(!admitted.committed)throw std::runtime_error(admitted.reason);}
    size_t accepts=0,identities=0;for(const auto& node:session.nodes()){accepts+=node.rejuvenationAccepts();identities=std::max(identities,node.pathIdentities());
        for(const auto& particle:node.particles())check(particle.replay_steps.empty()&&particle.replay_start.empty(),"window replay state does not leak into the next admission");}
    check(identities>=1,"path identities stay defined");
    size_t identity_checks=0,identity_failures=0;double identity_gap=0;for(const auto& node:session.nodes()){identity_checks+=node.replayIdentityChecks();identity_failures+=node.replayIdentityFailures();identity_gap=std::max(identity_gap,node.replayIdentityMaxAbsLog());}
    if(identity_checks>0&&identity_failures!=0)throw std::runtime_error("stored-window replay identity failed checks="+std::to_string(identity_checks)+" failures="+std::to_string(identity_failures)+" max_abs_log="+std::to_string(identity_gap));
    check(accepts==0||identities>1,"an accepted equal-weight move receives a distinct path identity");
}
void coupledResamplingLaw(){
    auto indices=[&](std::vector<double> log_weights,std::vector<double> uniforms){std::vector<size_t> out;check(cl::conditionalResamplingIndices(log_weights,uniforms,out),"declared resampling kernel accepts a normalized open-uniform draw");return out;};
    const std::vector<double> grid{0.125,0.375,0.625,0.875};
    const auto unequal=indices({std::log(.01),std::log(.01),std::log(.01),std::log(.97)},grid);
    const auto duplicate=indices({std::log(.25),std::log(.25),std::log(.25),std::log(.25)},grid);
    const auto zero=indices({-INFINITY,std::log(.25),std::log(.25),std::log(.5)},grid);
    check(unequal==indices({std::log(.01),std::log(.01),std::log(.01),std::log(.97)},grid),"same weights and uniforms repeat the ancestor draw");
    check(duplicate==std::vector<size_t>({0,1,2,3}),"equal duplicate masses keep stratified order");
    check(zero==indices({-INFINITY,std::log(.25),std::log(.25),std::log(.5)},grid)&&zero.front()!=0,"a zero-mass ancestor is not selected by an open uniform");
    std::vector<size_t> rejected;
    check(!cl::conditionalResamplingIndices({-INFINITY,-INFINITY},grid,rejected),"all-zero masses are refused rather than repaired");
    check(!cl::conditionalResamplingIndices({0,0},{0,.5},rejected)&&!cl::conditionalResamplingIndices({0,NAN},{.25,.75},rejected),"closed or non-finite draws are refused");
    const auto fixture=sc::generate(4,991031,sc::Profile::StochasticDrift);
    auto coupled=start<cl::CompactNonlinearRbpfSession>(seed,false,0,2,false,false,true);
    for(unsigned end=2;end<=4;end+=2){const cl::CompactNonlinearRbpfSession::Frontier future{true,{sc::plan(end+2)}};
        check(coupled.admit(sc::plan(end),knots(end),records(fixture,end),sc::time(end),&future).committed,"coupled-resampling bank commits without common-start streams");}
    const auto events=coupled.nodes().front().resamplingEvents();
    check(events>0,"logical resampling events advance even when a population skips");
    for(const auto& node:coupled.nodes())check(node.resamplingEvents()==events,"every model sees the same resampling-event index");
    auto scenario=sc::prior().front();auto prior_node=scenario.conditional_prior.front();scenario.weight/=2;
    const uint64_t process=seed^(0x9e3779b97f4a7c15ULL*1);
    cl::BoundedNonlinearNode control;
    const auto plan=sc::plan(2);
    check(control.start(scenario,prior_node,sc::nominal(0),{plan.epoch,plan.stream,plan.calibration_revision},process,nullptr,true,false,false,false,true,2,false,true,seed),"standalone node uses the session resampling base and its own process seed");
    for(unsigned end=2;end<=4;end+=2){const auto future=sc::plan(end+2);
        check(control.window(knots(end),records(fixture,end),sc::time(end))&&control.retireDeclaredFrontier(future.slots.front().start_us),"standalone marginal commits the same windows");}
    const auto& live=coupled.nodes().front();
    check(control.logEvidence()==live.logEvidence()&&control.resamplings()==live.resamplings()&&control.sampledFaults()==live.sampledFaults()&&control.domainZeros()==live.domainZeros()&&control.resamplingEvents()==live.resamplingEvents(),"other models do not change this model's evidence or resampling count");
    for(size_t i=0;i<256;++i){const auto& p=live.particles()[i];const auto& q=control.particles()[i];
        check(p.log_weight==q.log_weight&&p.initial_ancestor==q.initial_ancestor&&p.recent_fault_bits==q.recent_fault_bits&&p.fault_bank.size()==q.fault_bank.size(),"coupled resampling preserves the individual particle marginal");
        for(size_t j=0;j<p.fault_bank.size();++j)check(p.fault_bank[j].log_weight==q.fault_bank[j].log_weight&&p.fault_bank[j].mask==q.fault_bank[j].mask&&p.fault_bank[j].motion.mean==q.fault_bank[j].motion.mean&&cl::sameConditionalInputPath(p.fault_bank[j].motion,q.fault_bank[j].motion),"process path stays model-specific and seed-matched");}
}
void coupledMarginalIdentity(){const auto fixture=sc::generate(4,991031,sc::Profile::StochasticDrift);
    std::set<uint64_t> addresses;
    for(uint64_t stage=1;stage<=4;++stage)for(uint64_t event=0;event<16;++event)for(size_t particle=0;particle<256;++particle)
        check(addresses.insert(cl::indexedRbpfSeed(seed,stage,event,particle)).second,"declared small-stage address grid has no collisions");
    const auto before=cl::indexedRbpfSeed(seed,2,19,7);sc::Random unrelated{cl::indexedRbpfSeed(seed,3,11,0)};
    for(size_t i=0;i<4096;++i)unrelated.bits();
    check(before==cl::indexedRbpfSeed(seed,2,19,7),"optional resampling draws cannot advance an addressed process innovation");
    for(unsigned labels:{1U,2U})for(bool indexed:{false,true}){auto coupled=start<cl::CompactNonlinearRbpfSession>(seed,false,0,labels,true,indexed);
        check(coupled.nodes()[0].particles()[0].state().knots.back().error!=coupled.nodes()[1].particles()[0].state().knots.back().error,"two replicas remain independently seeded");
        for(unsigned end=2;end<=4;end+=2){const cl::CompactNonlinearRbpfSession::Frontier future{true,{sc::plan(end+2)}};
            check(coupled.admit(sc::plan(end),knots(end),records(fixture,end),sc::time(end),&future).committed,"coupled model bank commits");}
        for(size_t model=0;model<6;++model){auto control=start<cl::CompactNonlinearRbpfSession>(seed^(0x9e3779b97f4a7c15ULL*(model+1)),false,0,labels,false,indexed);
            for(unsigned end=2;end<=4;end+=2){const cl::CompactNonlinearRbpfSession::Frontier future{true,{sc::plan(end+2)}};
                check(control.admit(sc::plan(end),knots(end),records(fixture,end),sc::time(end),&future).committed,"algebraically seed-matched independent control commits");}
            for(size_t replica=0;replica<2;++replica){const auto& a=coupled.nodes()[2*model+replica];const auto& b=control.nodes()[2*model+replica];
                check(a.logEvidence()==b.logEvidence()&&a.logPrior()==b.logPrior()&&a.ess()==b.ess()&&a.resamplings()==b.resamplings()&&a.sampledFaults()==b.sampledFaults()&&a.domainZeros()==b.domainZeros(),"coupling preserves each node's marginal evidence and random history");
                for(size_t i=0;i<256;++i){const auto& p=a.particles()[i];const auto& q=b.particles()[i];
                    check(p.log_weight==q.log_weight&&p.initial_ancestor==q.initial_ancestor&&p.recent_fault_bits==q.recent_fault_bits&&p.fault_bank.size()==q.fault_bank.size(),"coupled marginal particle mass and genealogy identical");
                    for(size_t j=0;j<p.fault_bank.size();++j){const auto& x=p.fault_bank[j];const auto& y=q.fault_bank[j];
                        check(x.log_weight==y.log_weight&&x.mask==y.mask&&x.motion.mean==y.motion.mean&&x.motion.covariance.values==y.motion.covariance.values&&cl::sameConditionalInputPath(x.motion,y.motion),"coupled marginal full Gaussian and input path identical");}}}}
    }
}
template<class Session=cl::NonlinearRbpfSession>json benchmark(const json& source,uint64_t stream,bool parallel,size_t workers,unsigned labels,bool coupled,bool indexed,bool coupled_resampling,bool rejuvenation){const auto f=cl::matchedCandidateFixture(source);auto session=start<Session>(stream,parallel,workers,labels,coupled,indexed,coupled_resampling,rejuvenation);json windows=json::array();
    check(f.records.size()>=2&&f.records.size()<=64&&f.records.size()%2==0,"complete bounded development windows");
    const auto began=cl::NonlinearRbpfSession::Clock::now();size_t published=0;
    for(unsigned end=2;end<=f.records.size();end+=2){const typename Session::Frontier pending{true,{sc::plan(end+2)}};
        const auto update=session.admit(sc::plan(end),knots(end),records(f,end),sc::time(end),&pending);
        check(update.committed,"persistent numerical window committed");const auto p=session.publication();published+=p.publishable;
        windows.push_back({{"end_frame",end},{"processing_seconds",update.processing_seconds},{"publication_age_seconds",p.acquisition_age_seconds},
            {"raw_age_seconds",p.raw_age_seconds},{"processing_and_wait_seconds",p.processing_and_wait_seconds},{"summary_seconds",p.summary_seconds},
            {"publishable",p.publishable},{"reason",p.reason}});}
    typename Session::PosteriorType numerical;const auto summary_began=cl::NonlinearRbpfSession::Clock::now();
    check(session.diagnosticPosterior(numerical),"numerical bank diagnostic computed even if publication withheld");
    const double summary_seconds=std::chrono::duration<double>(cl::NonlinearRbpfSession::Clock::now()-summary_began).count();
    const double seconds=std::chrono::duration<double>(cl::NonlinearRbpfSession::Clock::now()-began).count();
    auto report=cl::rbpfPosteriorScore(source,numerical,session.nodes());report.update({{"schema_version",1},{"case","persistent_nonlinear_rbpf_session_v1"},
        {"stream_seed",stream},{"windows",windows},{"seconds",seconds},{"diagnostic_summary_seconds",summary_seconds},
        {"parallel_summary",parallel},{"maximum_summary_workers",parallel?6:1},
        {"compact_output",std::is_same_v<typename Session::PosteriorType,cl::CompactRbpfPosterior>},
        {"node_workers",session.nodeWorkers()},
        {"particle_record_bytes",sizeof(cl::NonlinearRbpfParticle)},
        {"analytic_recent_fault_bits",labels},
        {"coupled_model_streams",coupled},
        {"indexed_random_substreams",indexed},
        {"coupled_resampling",coupled_resampling},
        {"path_rejuvenation",rejuvenation},
        {"component_bytes",sizeof(typename decltype(numerical.parts)::value_type)},{"component_storage_bytes",numerical.parts.size()*sizeof(typename decltype(numerical.parts)::value_type)},
        {"published_windows",published},{"withheld_windows",windows.size()-published},{"numerical_score_is_not_publication",true},
        {"live_worker_qualified",false},{"production_connected",false}});return report;
}
}
int main(int argc,char** argv){try{
    if(argc>=6&&argc<=15&&std::string(argv[1])=="--source"&&std::string(argv[3])=="--stream-seed"&&std::string(argv[5])=="--declared-frontier-twin"){
        bool parallel=false,compact=false,one_label=false,coupled=false,indexed=false,coupled_resampling=false,rejuvenation=false;size_t workers=0;for(int i=6;i<argc;++i){const std::string flag=argv[i];
            if(flag=="--parallel-summary"){check(!parallel,"duplicate parallel flag");parallel=true;}
            else if(flag=="--compact-output"){check(!compact,"duplicate compact flag");compact=true;}
            else if(flag=="--node-workers"){check(!workers&&i+1<argc,"duplicate/missing worker count");workers=std::stoull(argv[++i]);check(workers>=1&&workers<=6,"worker capacity");}
            else if(flag=="--one-label-delay"){check(!one_label,"duplicate one-label flag");one_label=true;}
            else if(flag=="--coupled-model-streams"){check(!coupled,"duplicate coupled-stream flag");coupled=true;}
            else if(flag=="--indexed-random-substreams"){check(!indexed,"duplicate indexed-stream flag");indexed=true;}
            else if(flag=="--coupled-resampling"){check(!coupled_resampling,"duplicate coupled-resampling flag");coupled_resampling=true;}
            else if(flag=="--path-rejuvenation"){check(!rejuvenation,"duplicate rejuvenation flag");rejuvenation=true;}
            else check(false,"unknown session execution flag");}
        check(!indexed||coupled,"indexed-stream trial requires explicit model coupling");
        check(!(indexed&&coupled_resampling),"indexed streams and coupled resampling stay separate experiments");
        check(!(rejuvenation&&(indexed||coupled||coupled_resampling)),"path rejuvenation stays separate from coupling experiments");
        std::ifstream file(argv[2]);check(bool(file),"source readable");const auto source=json::parse(file);
        std::cout<<(compact?benchmark<cl::CompactNonlinearRbpfSession>(source,std::stoull(argv[4]),parallel,workers,one_label?1:2,coupled,indexed,coupled_resampling,rejuvenation):benchmark(source,std::stoull(argv[4]),parallel,workers,one_label?1:2,coupled,indexed,coupled_resampling,rejuvenation)).dump()<<'\n';return 0;}
    check(argc==1,"usage: [--source frozen.json --stream-seed N --declared-frontier-twin [--parallel-summary] [--compact-output] [--node-workers 1..6]]");
    compactDistributionContracts();admission();poolParity();pathRejuvenationLaw();coupledResamplingLaw();coupledMarginalIdentity();for(auto profile:{sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps})for(bool retire:{false,true}){
        parity(profile,retire);parity<cl::CompactNonlinearRbpfSession>(profile,retire);}
    std::cout<<json{{"case","nonlinear_rbpf_session_contracts"},{"checks",checks},{"passed",true},{"production_connected",false},
        {"deadline_qualified",false},{"confidence_qualified",false},{"control_qualified",false},{"held_out_opened",false}}.dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<"nonlinear RBPF session: "<<e.what()<<'\n';return 1;}}
