#include "support/relative_navigation_bounded_nonlinear_rbpf.hpp"
#include "support/relative_navigation_chain_comparison.hpp"
#include "support/relative_navigation_rbpf_report.hpp"
#include <fstream>
#include <iostream>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
size_t checks{};void check(bool value,const char* reason){++checks;if(!value)throw std::runtime_error(reason);}
void labels(){const auto f=sc::generate(4,991124,sc::Profile::StochasticDrift);const auto settings=cl::matchedCandidateSettings(false);
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
        cl::LatentTrajectory law(settings,scenario,node,sc::nominal(0));const cl::CollapsedMotionModel initial(law);
        for(unsigned end=2;end<=4;end+=2){check(law.declare(sc::plan(end)),"label oracle plan");
            for(unsigned i=end-1;i<=end;++i)check(law.predict(sc::nominal(i)),"label oracle process");
            for(unsigned i=end-1;i<=end;++i)check(law.update(f.records[i-1],sc::time(end)),"label oracle record");}
        const cl::CollapsedMotionModel batch(law);const auto point=batch.point(std::vector<double>(batch.inputDimension()),false,true);
        const auto exact=cl::enumerateMotionFaults(point,settings.faults,4);check(exact.valid,"six-node full fault-tree oracle");
        double integrated=-INFINITY;
        for(unsigned mask=0;mask<16;++mask){cl::ConditionalMotionSeparator state;
            check(cl::startConditionalMotion(initial,std::vector<double>(initial.inputDimension()),state),"adapted label initial state");
            double importance=0,proposal=0,label_prior=0;unsigned at=0;
            for(unsigned end=2;end<=4;end+=2){for(unsigned frame=end-1;frame<=end;++frame){cl::ConditionalMotionSeparator predicted;
                    check(cl::advanceConditionalMotion(state,sc::nominal(frame),{},settings,predicted),"adapted label process");state=std::move(predicted);}
                for(unsigned index=end-1;index<=end;++index){cl::ConditionalMotionExposure factor;
                    check(cl::prepareConditionalMotionExposure(state,node,f.records[index-1].packet,settings.faults,factor),"both label predictive masses");
                    const bool bad=(mask>>at)&1;const double q=std::exp(factor.log_mass[1]-factor.log_predictive);
                    const double uniform=bad?.5*q:.5*(1+q);cl::ConditionalMotionSeparator posterior;bool chosen{};double increment{};
                    check(cl::adaptedConditionalLabel(state,node,f.records[index-1].packet,settings.faults,uniform,posterior,chosen,increment)&&chosen==bad,"inverse-CDF draw selects either positive-probability branch");
                    proposal+=factor.log_mass[bad]-factor.log_predictive;importance+=increment;
                    label_prior+=std::log(bad?settings.faults.probability:1-settings.faults.probability);state=std::move(posterior);++at;}}
            const auto oracle=std::find_if(exact.components.begin(),exact.components.end(),[&](const auto& p){return p.fault_mask==mask;});
            check(oracle!=exact.components.end()&&std::abs(importance+proposal-oracle->log_weight)<1e-7,"importance times proposal equals original joint target including label prior once");
            check(std::abs(state.log_likelihood+label_prior-oracle->log_weight)<1e-7,"selected analytic likelihood and label prior equal dense oracle");
            integrated=cl::LatentTrajectory::logAdd(integrated,importance+proposal);}
        check(std::abs(integrated-exact.log_evidence)<1e-7,"adapted-label tree integrates exact evidence");}
}
void resampling(){std::vector<double> u;for(size_t i=0;i<10000;++i)u.push_back((i+.5)/10000.);
    std::vector<size_t> indices;check(cl::conditionalResamplingIndices({-INFINITY,std::log(.1),std::log(.3),std::log(.6)},u,indices),"normalized resampling law");
    std::array<size_t,4> counts{};for(size_t index:indices)++counts[index];
    check(counts==std::array<size_t,4>{0,1000,3000,6000},"inverse-CDF offspring counts match exact quantiles without zero-mass ancestors");
    const auto saved=indices;check(!cl::conditionalResamplingIndices({NAN,0},{.5},indices)&&indices==saved,"invalid law rejected atomically");
    check(!cl::conditionalResamplingIndices({0},{1},indices),"closed endpoint rejected");
    std::array<double,3> average{};const size_t repetitions=4096;
    for(size_t repeat=0;repeat<repetitions;++repeat){std::vector<double> strata;
        for(size_t i=0;i<4;++i)strata.push_back((i+(repeat+.5)/repetitions)/4.);
        check(cl::conditionalResamplingIndices({std::log(.1),std::log(.3),std::log(.6)},strata,indices),"stratified CDF law valid");
        for(size_t index:indices)average[index]+=1./repetitions;}
    for(size_t i=0;i<3;++i)check(std::abs(average[i]-4*std::array<double,3>{.1,.3,.6}[i])<=2./repetitions,"stratified offspring expectation preserves original mass");
    const std::array<double,2> parent_prior{.2,.8};const std::array<std::array<double,2>,2> label_likelihood{{{.7,.1},{.03,.4}}};
    const double fault=.15;std::array<double,2> marginal{};double evidence=0;
    for(size_t parent=0;parent<2;++parent){marginal[parent]=(1-fault)*label_likelihood[parent][0]+fault*label_likelihood[parent][1];evidence+=parent_prior[parent]*marginal[parent];}
    for(size_t parent=0;parent<2;++parent)for(size_t bad=0;bad<2;++bad){
        const double selection=parent_prior[parent]*marginal[parent]/evidence;
        const double conditional=(bad?fault:1-fault)*label_likelihood[parent][bad]/marginal[parent];
        const double target=parent_prior[parent]*(bad?fault:1-fault)*label_likelihood[parent][bad];
        check(std::abs(selection*conditional*evidence-target)<1e-15,"adapted ancestor selection plus independent label draw preserves joint target mass");}
    const std::array<double,2> guide{.5+.5*.7,.5+.5*.03},actual{.6,.4};const double c=parent_prior[0]*guide[0]+parent_prior[1]*guide[1];
    double corrected=0;for(size_t i=0;i<2;++i)corrected+=(parent_prior[i]*guide[i]/c)*(c/guide[i])*actual[i];
    check(std::abs(corrected-(parent_prior[0]*actual[0]+parent_prior[1]*actual[1]))<1e-15,"auxiliary C/a correction removes the defensive guide, not a likelihood floor");
    const std::array<double,2> replica_evidence{2,8},replica_mean{-1,3};double pooled_mass=0,pooled_moment=0;
    for(size_t i=0;i<2;++i){pooled_mass+=.5*replica_evidence[i];pooled_moment+=.5*replica_evidence[i]*replica_mean[i];}
    check(std::abs(pooled_mass-5)<1e-15&&std::abs(pooled_moment/pooled_mass-2.2)<1e-15,"independent populations combine unnormalized evidence before posterior normalization");
    check(std::abs(pooled_moment/pooled_mass-.5*(replica_mean[0]+replica_mean[1]))>1,"equal averaging of normalized replica posteriors is detected as wrong");
}
void initialCoverage(){sc::Random random{991126};std::vector<std::vector<double>> points;
    check(cl::originalGaussianLatinHypercube(256,6,random,points),"original Gaussian stratified draws");
    for(size_t axis=0;axis<6;++axis){std::set<size_t> cells;
        for(const auto& point:points){const double p=.5*std::erfc(-point[axis]/std::sqrt(2.));check(p>0&&p<1,"normal draw without clipped probability endpoint");cells.insert(size_t(p*256));}
        check(cells.size()==256,"every prior CDF stratum represented exactly once");}
    for(double p:{1e-12,.001,.025,.5,.975,.999,1-1e-12}){
        const double x=cl::shapeNormalQuantile(p);check(std::abs(.5*std::erfc(-x/std::sqrt(2.))-p)<1e-14,"inverse Gaussian CDF round trip");}
}
void delayedLabels(){std::vector<cl::ConditionalFaultPart> full;
    for(unsigned mask=0;mask<8;++mask){cl::ConditionalFaultPart p;p.mask=mask;p.log_weight=std::log((mask+1)/36.);full.push_back(std::move(p));}
    std::array<double,8> reconstructed{};
    for(bool old:{false,true}){auto bank=full;bool selected{};double logq{};
        check(cl::selectOldestConditionalLabel(bank,old?.1:.9,selected,logq)&&selected==old&&bank.size()==4,"retired label sampled conditionally, latest two remain analytic");
        for(const auto& part:bank)reconstructed[(unsigned(old)<<2)|part.mask]+=std::exp(logq+part.log_weight);}
    for(size_t i=0;i<8;++i)check(std::abs(reconstructed[i]-(i+1)/36.)<1e-14,"delayed-label proposal times retained conditional bank reconstructs every target history");
    {auto invalid=full;for(auto& part:invalid)part.mask=0;const auto before=invalid;bool selected{};double logq{};
        check(!cl::selectOldestConditionalLabel(invalid,.9,selected,logq)&&invalid.size()==before.size(),"oversized selected group refused before compaction");
        for(size_t i=0;i<invalid.size();++i)check(invalid[i].mask==before[i].mask&&invalid[i].log_weight==before[i].log_weight,"refused compaction cannot mutate bank weights or masks");}
    {std::vector<cl::ConditionalFaultPart> shorter;for(unsigned mask=0;mask<4;++mask){cl::ConditionalFaultPart part;part.mask=mask;part.log_weight=std::log((mask+1)/10.);shorter.push_back(part);}
        std::array<double,4> joint{};
        for(bool old:{false,true}){auto selected_bank=shorter;bool selected{};double logq{};
            check(cl::selectOldestConditionalLabel(selected_bank,old?.1:.9,selected,logq,1)&&selected==old&&selected_bank.size()==2,"one-label delay samples, not prunes, the older alternative");
            for(const auto& part:selected_bank)joint[(unsigned(old)<<1)|part.mask]+=std::exp(logq+part.log_weight);}
        for(size_t i=0;i<4;++i)check(std::abs(joint[i]-(i+1)/10.)<1e-14,"one-label proposal times conditional bank reconstructs every original history");}
    for(unsigned lag:{1U,2U}){
    auto settings=cl::matchedCandidateSettings(false);settings.initial_covariance={};settings.walk_density_covariance={};
    auto f=sc::generate(8,991127,sc::Profile::StochasticDrift);for(auto& record:f.records)record.packet.camera_noise=settings.faults.covariance;
    const auto scenario=sc::prior()[1];const auto node=scenario.conditional_prior[0];cl::BoundedNonlinearNode bank;
    check(bank.start(scenario,node,sc::nominal(0),{1,2,7},902,&settings,true,false,false,false,true,lag),"analytic recent-fault bank starts");
    cl::LatentTrajectory law(settings,scenario,node,sc::nominal(0));
    for(unsigned end=2;end<=8;end+=2){check(law.declare(sc::plan(end)),"delayed oracle plan");
        for(unsigned i=end-1;i<=end;++i)check(law.predict(sc::nominal(i)),"delayed oracle process");
        for(unsigned i=end-1;i<=end;++i)check(law.update(f.records[i-1],sc::time(end)),"delayed oracle record");
        check(bank.window({sc::nominal(end-1),sc::nominal(end)},{f.records[end-2],f.records[end-1]},sc::time(end)),"delayed-label physical recursion");}
    const cl::CollapsedMotionModel oracle(law);check(oracle.inputDimension()==0,"deterministic geometry control");const auto point=oracle.point({},false,true);
    cl::MotionBranch reference{point.joint_mean,point.joint_covariance,0,0};
    for(size_t i=0;i<8;++i){cl::MotionBranch next;check(cl::conditionMotionPacket(point,reference,i,settings.faults.covariance,next),"identical-noise dense Gaussian oracle");reference=std::move(next);}
    check(std::abs(bank.logEvidence()-reference.log_weight)<1e-7,"integrating and then sampling redundant labels does not double-count or lose evidence");
    for(const auto& particle:bank.particles()){check(particle.fault_bank.size()==(1U<<lag),"declared bounded analytic branch budget per nonlinear sample");
        check(particle.single_motion.empty()&&&particle.state()==&particle.fault_bank.front().motion,"analytic bank is sole particle state, without a representative copy");
        auto offspring=particle;const double parent_mean=particle.state().mean[0];offspring.state().mean[0]+=1;
        check(particle.state().mean[0]==parent_mean&&offspring.state().mean[0]!=parent_mean,"copied offspring owns independent analytic Gaussian storage");
        double mass=0;for(const auto& part:particle.fault_bank){mass+=std::exp(part.log_weight);cl::SharedTrajectoryPart output;
            check(cl::conditionalMotionOutput(part.motion,node,output),"delayed-label covariance valid");
            for(size_t axis=0;axis<6;++axis)check(std::abs(output.mean[axis]-reference.mean[axis])<1e-9,"delayed-label mean agrees with exact dense result");}
        check(std::abs(mass-1)<1e-12,"analytic label mixture remains normalized");}
    }
}
void node(){const auto f=sc::generate(4,991125,sc::Profile::StochasticDriftGaps);const auto scenario=sc::prior().front();const auto prior=scenario.conditional_prior.front();
    cl::BoundedNonlinearNode a,b;check(a.start(scenario,prior,sc::nominal(0),{1,2,7},901)&&b.start(scenario,prior,sc::nominal(0),{1,2,7},901),"two identical computational streams");
    for(unsigned end=2;end<=4;end+=2){const std::vector<test_local::relative_navigation::ExposureKnot> knots{sc::nominal(end-1),sc::nominal(end)};
        const std::vector<cl::TrajectoryRecord> records{f.records[end-2],f.records[end-1]};
        check(a.window(knots,records,sc::time(end))&&b.window(knots,records,sc::time(end)),"bounded sampled update");}
    check(a.logEvidence()==b.logEvidence()&&a.ess()==b.ess()&&a.ancestors()==b.ancestors(),"stream replay deterministic");
    check(a.particles().size()==256&&a.rawUpdates()+a.missingUpdates()==4,"fixed computational budget and no unreported missing factors");
    for(size_t i=0;i<256;++i){const auto& x=a.particles()[i];const auto& y=b.particles()[i];check(x.log_weight==y.log_weight&&x.state().mean==y.state().mean,"particle replay identity");
        check(x.single_motion.size()==1&&x.fault_bank.empty()&&&x.state()==&x.single_motion.front(),"legacy sampled-label particle owns only its singleton state");
        check(x.state().mean.size()<=16&&x.state().knots.size()<=6,"no growing innovation history");}
    const auto evidence=a.logEvidence();check(!a.window({sc::nominal(3),sc::nominal(4)},{f.records[2],f.records[3]},sc::time(4))&&a.logEvidence()==evidence,"duplicate window cannot consume likelihood or corrupt state");
    auto near_edge=scenario;near_edge.error[3]=sc::nominal(0).height_m-.083;const auto settings=cl::matchedCandidateSettings(false);
    const cl::LatentTrajectory law(settings,near_edge,prior,sc::nominal(0));const cl::CollapsedMotionModel model(law);sc::Random draws{903};size_t valid=0;
    for(size_t i=0;i<256;++i){std::vector<double> input(model.inputDimension());for(double& x:input)x=draws.normal();cl::ConditionalMotionSeparator state;
        valid+=cl::startConditionalMotion(model,input,state);}
    cl::BoundedNonlinearNode edge;check(edge.start(near_edge,prior,sc::nominal(0),{1,2,7},903),"partial original-domain prior supported");
    check(valid>0&&valid<256&&edge.domainZeros()==256-valid&&std::abs(edge.logEvidence()-std::log(valid/256.))<1e-12,
        "zero-domain prior draws retain their normalization cost, not a truncated replacement prior");
}
json score(const json& source,uint64_t stream,bool stratified,bool adapted,bool initial_lhs,bool auxiliary,bool fault_lag,unsigned replicas,bool frontier){const auto fixture=cl::matchedCandidateFixture(source);
    const auto result=cl::estimateBoundedNonlinearRbpf(fixture,stream,stratified,adapted,initial_lhs,auxiliary,fault_lag,replicas,frontier);json windows=json::array();
    for(const auto& window:result.windows)windows.push_back({{"end_frame",window.end_frame},{"processing_seconds",window.seconds}});
    auto report=cl::rbpfPosteriorScore(source,result.posterior,result.nodes);
    report.update({{"schema_version",1},{"case",cl::BoundedNonlinearRbpfContract::name},{"stream_seed",stream},{"computed",result.computed},
        {"reason",result.reason},{"windows",windows},{"seconds",result.seconds},
        {"particles_per_node",256},{"prior_model_changed",false},{"fault_likelihoods_both_in_increment",true},
        {"resampling",stratified?"stratified":"multinomial"},
        {"ancestor_selection_before_new_label_draw",adapted},
        {"initial_Gaussian_Latin_hypercube",initial_lhs},
        {"defensive_auxiliary_lookahead",auxiliary},{"auxiliary_importance_correction",auxiliary?"C/a_included_once":"not_used"},
        {"analytic_recent_fault_bits",fault_lag?2:0},{"posterior_Gaussian_components",result.posterior.parts.size()},
        {"original_model_nodes",6},{"replicas_per_model_node",replicas},{"particles_per_model_node",256*replicas},
        {"declared_capture_frontier_retirement",frontier},{"frontier_comes_from_observations",false},
        {"confidence_qualified",false},{"control_qualified",false},{"deadline_qualified",false},{"held_out_opened",false}});return report;
}
}
int main(int argc,char** argv){try{
    if((argc==5||argc==6)&&std::string(argv[1])=="--source"&&std::string(argv[3])=="--stream-seed"){
        const bool lhs=argc==6&&std::string(argv[5])=="--stratified-initial-prior";
        const bool auxiliary=argc==6&&std::string(argv[5])=="--auxiliary-lookahead";
        const bool frontier=argc==6&&std::string(argv[5])=="--declared-frontier-twin";
        const bool twin=frontier||(argc==6&&std::string(argv[5])=="--two-population-delayed");
        const bool lag=twin||(argc==6&&std::string(argv[5])=="--delayed-fault-labels");
        const bool adapted=lhs||auxiliary||(argc==6&&std::string(argv[5])=="--adapted-ancestor-resampling");
        check(argc==5||std::string(argv[5])=="--stratified-resampling"||adapted||lag,"unknown replay flag");
        std::ifstream file(argv[2]);check(bool(file),"source readable");std::cout<<score(json::parse(file),std::stoull(argv[4]),argc==6,adapted,lhs,auxiliary,lag,twin?2:1,frontier).dump()<<'\n';return 0;}
    check(argc==1,"usage: [--source frozen-reference.json --stream-seed uint64 [experimental-method-flag]]");labels();resampling();initialCoverage();delayedLabels();node();
    std::cout<<json{{"case","bounded_nonlinear_rbpf_contracts"},{"checks",checks},{"passed",true},{"particles_per_node",256},{"production_connected",false}}.dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<"bounded nonlinear RBPF: "<<e.what()<<'\n';return 1;}}
