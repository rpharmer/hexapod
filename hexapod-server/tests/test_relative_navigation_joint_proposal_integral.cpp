#include "support/relative_navigation_joint_proposal_integral.hpp"
#include "support/relative_navigation_joint_node_integral.hpp"
#include "support/relative_navigation_matched_candidate.hpp"
#include "support/relative_navigation_joint_shifted_net.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <set>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
size_t checks{};void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
struct Random {
    sc::Random random;size_t words{};static constexpr size_t maximum=1<<20;
    uint64_t bits(){if(words==maximum)throw std::runtime_error("joint proposal random budget exhausted");++words;return random.bits();}
    double uniform(){return double(bits()>>11)*0x1.0p-53;}
    double normal(){return std::sqrt(-2*std::log1p(-uniform()))*std::cos(2*sc::pi*uniform());}
};
struct Models {std::vector<cl::LatentTrajectory> values;std::vector<double> prior;};
Models models(const sc::Fixture& fixture,bool nonlinear=true,bool deterministic_labels=false){
    Models out;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
        auto settings=cl::matchedCandidateSettings(false);
        if(!nonlinear){settings.initial_covariance={};settings.walk_density_covariance={};}
        if(deterministic_labels)settings.faults.probability=0;
        cl::LatentTrajectory model(settings,scenario,node,sc::nominal(0));
        for(unsigned end=2;end<=fixture.records.size();end+=2){check(model.declare(sc::plan(end)),"original plan admitted");
            for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"original process admitted");
            for(unsigned i=end-1;i<=end;++i)check(model.update(fixture.records[i-1],sc::time(end)),"original raw/missing record admitted");}
        out.values.push_back(std::move(model));out.prior.push_back(scenario.weight*node.weight);}
    return out;
}
void partialBlockContracts(){
    for(bool missing:{false,true}){
        const auto bank=models(sc::generate(6,991019,missing?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift),false,false);
        const auto& law=bank.values[2].faultModel();const cl::CollapsedMotionModel model(bank.values[2]);const auto point=model.point({},false,true);
        const auto mode=cl::fitFaultLabelProposal(point,law);std::vector<uint64_t> ids;for(const auto& p:point.packets)ids.push_back(p.sequence);
        const cl::StructuredFaultProposal proposal(point,law,{0,mode.mode},&ids);
        const auto exact=cl::enumerateMotionFaults(point,law,8);check(exact.valid&&point.packets.size()>4,"partial block leaves a nonempty complement");
        double peak=-INFINITY;for(const auto& c:exact.components)peak=std::max(peak,c.log_weight);
        long double total=0;std::array<long double,6> means{},cdfs{};
        for(const auto& c:exact.components){const double w=std::exp(c.log_weight-peak);total+=w;
            for(size_t a=0;a<6;++a){means[a]+=w*c.mean[a];cdfs[a]+=w*.5*std::erfc((c.mean[a]-.01)/std::sqrt(2*c.covariance[a][a]));}}
        for(unsigned stage:{0U,1U,5U}){
            long double reproduced=0;std::array<long double,6> reproduced_means{},reproduced_cdfs{};
            for(const auto& base:exact.components){cl::SampledMotionPath sample;sample.valid=true;sample.component=base;
                sample.log_proposal_probability=proposal.logDensity(point,law,base.fault_mask);sample.component.log_weight-=sample.log_proposal_probability;
                const auto bundle=cl::marginalizeJointProposalBlock(point,law,proposal,sample,stage);
                check(bundle.valid&&bundle.components.size()==16,"every canonical block assignment retained");
                double expected_q=-INFINITY;for(const auto& c:bundle.components)expected_q=cl::LatentTrajectory::logAdd(expected_q,proposal.logDensity(point,law,c.fault_mask));
                check(std::abs(expected_q-bundle.log_complement_probability)<1e-12,"denominator is full proposal complement marginal");
                for(const auto& c:bundle.components){const double w=std::exp(sample.log_proposal_probability+c.log_weight-peak);reproduced+=w;
                    for(size_t a=0;a<6;++a){reproduced_means[a]+=w*c.mean[a];reproduced_cdfs[a]+=w*.5*std::erfc((c.mean[a]-.01)/std::sqrt(2*c.covariance[a][a]));}}
            }
            check(std::abs(reproduced/total-1)<1e-8,"proposal-weighted partial-block evidence equals full enumeration");
            for(size_t a=0;a<6;++a){check(std::abs(double((reproduced_means[a]-means[a])/total))<1e-10,"partial-block mean equals exhaustive target");
                check(std::abs(double((reproduced_cdfs[a]-cdfs[a])/total))<1e-8,"partial-block CDF equals exhaustive target");}
        }
        auto reversed=point;const size_t count=point.packets.size();
        const auto index=[&](size_t j){return j<6?j:6+2*(count-1-(j-6)/2)+(j-6)%2;};
        for(size_t j=0;j<count;++j)reversed.packets[j]=point.packets[count-1-j];
        for(size_t j=0;j<point.joint_mean.size();++j){reversed.joint_mean[j]=point.joint_mean[index(j)];
            for(size_t k=0;k<point.joint_mean.size();++k)reversed.joint_covariance[j][k]=point.joint_covariance[index(j)][index(k)];}
        const cl::StructuredFaultProposal reversed_proposal(reversed,law,{0,mode.mode},&ids);
        const auto reverse_exact=cl::enumerateMotionFaults(reversed,law,8);check(reversed_proposal.valid&&reverse_exact.valid,"permuted proposal rebuilds raw-ID mappings");
        cl::SampledMotionPath a,b;a.valid=b.valid=true;a.component=exact.components[0];b.component=reverse_exact.components[0];
        a.log_proposal_probability=proposal.logDensity(point,law,a.component.fault_mask);a.component.log_weight-=a.log_proposal_probability;
        b.log_proposal_probability=reversed_proposal.logDensity(reversed,law,b.component.fault_mask);b.component.log_weight-=b.log_proposal_probability;
        const auto forward=cl::marginalizeJointProposalBlock(point,law,proposal,a,1),back=cl::marginalizeJointProposalBlock(reversed,law,reversed_proposal,b,1);
        check(forward.valid&&back.valid&&std::abs(forward.log_complement_probability-back.log_complement_probability)<1e-8,"canonical block complement invariant to storage permutation");
    }
}
void nodeMixtureContracts(){
    // Independent FINITE quadrature, including unequal source allocations,
    // unequal target priors, input/label dependence and a source-domain zero.
    // No sampler, fitted proposal, shared conditional-motion oracle or seed.
    const std::vector<unsigned> counts{3,7};const double q[2][2]={{.9,.1},{.2,.8}},phi[2]={.4,.6},pi[2]={.25,.75};
    const double f[2][2][4]={{{.1,.2,.3,.4},{.4,.1,.2,.3}},{{.6,.2,.1,.1},{.1,.1,.1,.7}}};
    const double prior[4]={.7,.1,.05,.15};
    const auto target=[&](unsigned n,unsigned u,unsigned mask){return n==0&&u==1?0:pi[n]*phi[u]*prior[mask]*(1+.2*n+u+.7*mask);};
    std::array<double,3> exact{};
    for(unsigned n=0;n<2;++n)for(unsigned u=0;u<2;++u)for(unsigned mask=0;mask<4;++mask){const double t=target(n,u,mask),x=n+u+.1*mask;
        exact[0]+=t;exact[1]+=t*x;exact[2]+=t*(x<=1.1);}
    std::array<std::array<double,3>,3> estimates{};
    for(unsigned variant=0;variant<3;++variant)for(unsigned s=0;s<2;++s)for(unsigned u=0;u<2;++u)for(unsigned sampled=0;sampled<4;++sampled){
        const unsigned bit=variant==2?s:0,keep=sampled&~(1U<<bit);
        std::vector<double> input,complement;
        for(unsigned j=0;j<2;++j){input.push_back(std::log(q[j][u]));complement.push_back(std::log(f[j][u][keep]+f[j][u][keep|(1U<<bit)]));}
        double denominator=cl::jointNodeMixtureLog(input,complement,counts);
        if(variant==1)denominator=cl::jointNodeMixtureLog(input,{0,0},counts)+cl::jointNodeMixtureLog({0,0},complement,counts);
        const double probability=double(counts[s])/10*q[s][u]*f[s][u][sampled];
        for(unsigned n=0;n<2;++n)for(unsigned label=0;label<2;++label){const unsigned mask=keep|(label<<bit);
            const double w=probability*target(n,u,mask)/std::exp(denominator),x=n+u+.1*mask;
            estimates[variant][0]+=w;estimates[variant][1]+=w*x;estimates[variant][2]+=w*(x<=1.1);}}
    for(size_t a=0;a<3;++a)check(std::abs(estimates[0][a]-exact[a])<1e-13,"joint source mixture recovers exact evidence/mean/CDF numerator");
    check(std::abs(estimates[1][0]-exact[0])>1e-3,"separately marginalized input and label densities are wrong");
    check(std::abs(estimates[2][0]-exact[0])>1e-3,"stratum-correlated block cannot use unconditional source allocations");
    check(std::isnan(cl::jointNodeMixtureLog({0},{0},{0})),"empty allocation mass rejected");
    check(std::isnan(cl::jointNodeMixtureLog({0},{0,0},{1})),"joint density dimensions checked");
    check(cl::nodeBlockMasks(31,5)==std::vector<uint64_t>({16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31}),"fixed canonical block preserves its complement");
    for(unsigned frames:{4U,8U,16U}){const auto bank=models(sc::generate(frames,991019,sc::Profile::StochasticDrift));
        const cl::CollapsedMotionModel model(bank.values[0]);const auto point=model.point(std::vector<double>(model.inputDimension()),false,true);
        const auto law=bank.values[0].faultModel();const auto frozen=cl::fitFaultLabelProposal(point,law);
        const uint64_t mask=point.packets.size()>4?uint64_t(1)<<4:0;
        const auto tree=cl::conditionFaultBlockTree(point,law,mask);check(tree.valid&&tree.components.size()==16,"shared block tree complete");
        double complement=-INFINITY;
        for(const auto& c:tree.components){complement=cl::LatentTrajectory::logAdd(complement,frozen.logDensity(c.fault_mask));
            cl::MotionBranch branch{point.joint_mean,point.joint_covariance,0,c.fault_mask};
            for(size_t at=0;at<point.packets.size();++at){cl::MotionBranch next;check(cl::conditionMotionPacket(point,branch,at,(c.fault_mask>>at)&1?law.covariance:point.packets[at].camera,next),"independent sequential oracle");branch=std::move(next);}
            check(std::abs(c.log_weight-branch.log_weight)<1e-8,"tree and sequential Gaussian evidence agree");
            for(size_t a=0;a<6;++a){check(std::abs(c.mean[a]-branch.mean[a])<1e-10,"tree retains output mean");
                for(size_t b=0;b<6;++b)check(std::abs(c.covariance[a][b]-branch.covariance[a][b])<1e-10,"tree retains full output covariance");}}
        check(std::abs(complement-cl::frozenFaultComplementLog(frozen,mask))<1e-10,"closed-form complement equals full proposal enumeration");}
}
void contracts(){
    nodeMixtureContracts();
    partialBlockContracts();
    check(cl::jointProposalAllocation(6,256)==std::vector<unsigned>({43,43,43,43,42,42}),"fixed allocation includes integer remainders");
    check(cl::jointProposalAllocation(6,11).empty(),"too few independent observations per stratum rejected");
    cl::JointProposalHistoryBank histories;
    check(histories.add({7,8,9},2)&&histories.add({7,8,9},1)&&histories.add({7,8,9},2)&&histories.masks==std::vector<uint64_t>({0,1,2}),"cross-node proposal modes union deterministically without choosing dominant node");
    auto stale=histories;check(!stale.add({7,8,10},1),"cross-node stale raw IDs rejected");
    stale=histories;check(!stale.add({7,9,8},1),"reordered bit identities not silently reused");
    stale=histories;check(!stale.add({7,8,9},8),"excess pooled fault bit rejected");
    cl::JointTrajectorySolve fit;fit.valid=fit.converged=true;fit.innovation={.6,-.4};fit.local_covariance=cl::TrajectorySquare(2);
    fit.local_covariance[0][0]=2;fit.local_covariance[1][1]=3;fit.local_covariance[0][1]=fit.local_covariance[1][0]=1;
    const auto marginal=cl::jointInputMarginal(fit,1);
    check(marginal.valid&&std::abs(marginal.lower[0][0]*marginal.lower[0][0]-2)<1e-14,"marginal keeps motion uncertainty; conditional variance would be 5/3");
    fit.valid=false;check(!cl::jointInputMarginal(fit,1).valid,"failed fit is not a Gaussian estimate");
    const auto reflected=cl::reflectJointProposalInput(marginal,{1.7});
    check(reflected.size()==1&&std::abs(reflected[0]+1.7-2*marginal.mean[0])<1e-14&&
        std::abs(marginal.gaussianLog({1.7})-marginal.gaussianLog(reflected))<1e-14&&
        std::abs(cl::LatentProposal::studentLog(1,marginal.quadratic({1.7}),marginal.logdet)-
                 cl::LatentProposal::studentLog(1,marginal.quadratic(reflected),marginal.logdet))<1e-14,
        "Gaussian and Student reflection preserves each full proposal density");
    cl::JointInputMixture prior;prior.valid=true;prior.components={cl::originalInputGaussian(1)};
    cl::JointInputMixture mixed=prior;mixed.components.push_back(marginal);
    // Independent deterministic integration, no fitted truth or random seed:
    // x=tan(pi(t-.5)) covers R, including the Student tails.
    long double mass=0,corrected_mass=0,mean=0,second=0,allocated_mass=0,wrong_allocation_mass=0;
    const std::vector<unsigned> allocation{3,2,2,1};
    constexpr unsigned n=100000;
    for(unsigned i=0;i<n;++i){const double t=(i+.5)/n,x=std::tan(sc::pi*(t-.5)),jac=sc::pi*(1+x*x)/n;
        const double q=mixed.logDensity({x});const double original=-.5*(std::log(2*sc::pi)+x*x);
        mass+=std::exp(q)*jac;corrected_mass+=std::exp(q+original-q)*jac;
        mean+=x*std::exp(q+original-q)*jac;second+=x*x*std::exp(q+original-q)*jac;
        const double allocated=mixed.logDensity({x},&allocation);
        allocated_mass+=std::exp(allocated)*jac;wrong_allocation_mass+=std::exp(allocated+original-q)*jac;
        if(i%997==0){const double exact=cl::LatentTrajectory::logAdd(
                cl::LatentTrajectory::logAdd(prior.components[0].gaussianLog({x}),cl::LatentProposal::studentLog(1,x*x,0)),
                cl::LatentTrajectory::logAdd(marginal.gaussianLog({x}),cl::LatentProposal::studentLog(1,marginal.quadratic({x}),marginal.logdet)))-std::log(4.);
            check(std::abs(q-exact)<1e-12,"density sums all proposal components, not sampled component");}}
    check(std::abs(mass-1)<1e-8,"defensive Gaussian/Student mixture normalized on R");
    check(std::abs(corrected_mass-1)<1e-10&&std::abs(mean)<1e-10&&std::abs(second-1)<1e-10,"constant likelihood recovers original prior, not fitted proposal");
    check(std::abs(allocated_mass-1)<1e-8&&std::abs(wrong_allocation_mass-1)>1e-3,"actual allocation density normalized; ideal equal-weight denominator is detected");
    for(bool missing:{false,true}){
        const auto bank=models(sc::generate(4,991019,missing?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift),false,true);
        std::vector<Random> rng;for(size_t node=0;node<6;++node)rng.push_back({{uint64_t(889001+node*10007)}});
        const auto result=cl::integrateJointProposal(bank.values,bank.prior,4,rng);
        check(result.posterior.computed&&result.posterior.attempted==24,"all six nodes and slots retained");
        double total=-INFINITY;std::vector<cl::CollapsedGaussian> oracle;
        for(size_t node=0;node<6;++node){const cl::CollapsedMotionModel model(bank.values[node]);const auto p=model.point({},false,true);
            const auto exact=cl::enumerateMotionFaults(p,bank.values[node].faultModel(),8);check(exact.valid&&exact.components.size()==1,"independent linear original-fault oracle");
            auto c=exact.components[0];c.log_weight+=std::log(bank.prior[node]);total=cl::LatentTrajectory::logAdd(total,c.log_weight);oracle.push_back(c);}
        check(std::abs(result.posterior.log_evidence-total)<1e-8,"linear full mixture evidence applies original prior and camera once");
        for(size_t a=0;a<15;++a){double expected=0;for(const auto& c:oracle)expected+=std::exp(c.log_weight-total)*c.mean[a];
            check(std::abs(result.posterior.mean[a]-expected)<1e-10,"exact six-node motion mean retained");}
        check(!result.posterior.confidence_qualified&&!result.posterior.control_qualified,"integration completion is not fusion qualification");
        const auto pooled=cl::integrateJointProposal(bank.values,bank.prior,4,rng,{},true);
        check(pooled.posterior.computed&&pooled.posterior.mean==result.posterior.mean&&pooled.posterior.log_evidence==result.posterior.log_evidence,"pooled proposal changes no target factor in exact linear control");
        std::stop_source stop;stop.request_stop();
        check(!cl::integrateJointProposal(bank.values,bank.prior,4,rng,stop.get_token()).posterior.computed,"cancel withholds output");
        check(!cl::integrateJointProposal(bank.values,bank.prior,100000,rng).posterior.computed,"300000 slot budget enforced before work");
        const auto uncertain=models(sc::generate(4,991019,missing?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift),false,false);
        const auto reduced=cl::integrateJointProposal(uncertain.values,uncertain.prior,24,rng,{},true,true);
        check(reduced.posterior.computed&&reduced.groups.size()==144&&reduced.reserved_conditional_states<=2304,"stratified block integrator retains input groups and bounded descendants");
        const auto paired=cl::integrateJointProposal(uncertain.values,uncertain.prior,48,rng,{},true,true,true);
        check(paired.posterior.computed&&paired.posterior.attempted==288&&paired.groups.size()==144,
            "antithetic groups count pairs, not their two correlated inputs");
        for(size_t g=0;g<paired.groups.size();++g){const auto& group=paired.groups[g];
            for(size_t j=group.first;j<group.first+group.count;++j)check(paired.posterior.components[j].component.group==g,
                "exported descendant group IDs preserve antithetic parent identity");}
        for(size_t a=0;a<15;++a)check(std::abs(paired.posterior.mean[a]-reduced.posterior.mean[a])<1e-10,
            "pairing preserves exact linear original six-node/fault target");
        for(const auto& allocation:paired.allocations)for(unsigned count:allocation)check(count%2==0,"whole-pair allocations have no untracked singleton");
        std::vector<cl::CollapsedGaussian> exact_mixture;double mixture_log=-INFINITY;
        for(size_t node=0;node<6;++node){const cl::CollapsedMotionModel model(uncertain.values[node]);
            const auto all=cl::enumerateMotionFaults(model.point({},false,true),uncertain.values[node].faultModel(),8);
            check(all.valid,"independent exhaustive mixture for full block test");
            for(auto c:all.components){c.log_weight+=std::log(uncertain.prior[node]);mixture_log=cl::LatentTrajectory::logAdd(mixture_log,c.log_weight);exact_mixture.push_back(c);}}
        check(std::abs(reduced.posterior.log_evidence-mixture_log)<1e-8,"full four-label block evidence has no 1/16 divisor or repeated prior");
        check(std::abs(reduced.posterior.log_evidence-(mixture_log-std::log(16.)))>1,"wrong block-size divisor detected");
        for(size_t a=0;a<15;++a){double mean=0,cdf=0;const double query=.01;
            for(const auto& c:exact_mixture){const double w=std::exp(c.log_weight-mixture_log),v=a<6?c.covariance[a][a]:0;
                mean+=w*c.mean[a];cdf+=w*(v>0?.5*std::erfc((c.mean[a]-query)/std::sqrt(2*v)):double(c.mean[a]<=query));}
            check(std::abs(reduced.posterior.mean[a]-mean)<1e-10,"Rao-Blackwellised mean agrees with exact six-node/fault mixture");
            check(std::abs(reduced.posterior.cdf(a,query)-cdf)<1e-8,"Rao-Blackwellised CDF agrees with exact mixture");}
        const auto summed=cl::integrateJointNodes(uncertain.values,uncertain.prior,48,rng);
        check(summed.posterior.computed&&summed.posterior.attempted==288&&summed.groups.size()==144&&summed.node_marginalized,
            "node summation retains all attempted inputs and paired source groups");
        check(std::abs(summed.posterior.log_evidence-mixture_log)<1e-8,"six-node evidence divides by TOTAL attempts, not per-source draws");
        check(std::abs(summed.posterior.log_evidence+std::log(6.)-mixture_log)>1,"wrong per-source evidence divisor detected");
        for(size_t a=0;a<15;++a){check(std::abs(summed.posterior.mean[a]-reduced.posterior.mean[a])<1e-10,"node summation preserves exact short-horizon mean");
            check(std::abs(summed.posterior.cdf(a,.01)-reduced.posterior.cdf(a,.01))<1e-8,"node summation preserves exact short-horizon CDF");}
        for(size_t n=0;n<6;++n){check(std::abs(summed.posterior.node_probability[n]-reduced.posterior.node_probability[n])<1e-10,"target node masses not source strata");
            check(std::abs(summed.posterior.node_ess[n]-144)<1e-7,"target node ESS includes every independent pair, not source-node count");}
        for(size_t g=0;g<summed.groups.size();++g){const auto& group=summed.groups[g];std::set<size_t> nodes;
            for(size_t j=group.first;j<group.first+group.count;++j){const auto& c=summed.posterior.components[j].component;
                nodes.insert(c.node);check(c.group==g,"all target-node/block/pair descendants share a group");}
            check(nodes.size()==6,"source group contains all six target nodes");}
        check(!cl::integrateJointNodes(uncertain.values,uncertain.prior,48,rng,stop.get_token()).posterior.computed,"node summation honors cancellation");
        check(!cl::integrateJointNodes(uncertain.values,uncertain.prior,1000,rng).posterior.computed,"node-expanded state budget enforced");
        const auto fast=cl::integrateJointNodes(uncertain.values,uncertain.prior,48,rng,{},true);
        check(fast.posterior.computed&&std::abs(fast.posterior.log_evidence-mixture_log)<1e-8,"frozen-label fast path exact short-history evidence");
        for(size_t a=0;a<15;++a)check(std::abs(fast.posterior.mean[a]-summed.posterior.mean[a])<1e-10&&
            std::abs(fast.posterior.cdf(a,.01)-summed.posterior.cdf(a,.01))<1e-8,"fast path exact short-history mean and CDF");
        for(const auto& original:uncertain.values){
            const cl::CollapsedMotionModel model(original);const auto point=model.point({},false,true);
            const auto mode=cl::fitFaultLabelProposal(point,original.faultModel());
            const cl::StructuredFaultProposal proposal(point,original.faultModel(),{0,mode.mode});
            const auto full=cl::enumerateMotionFaults(point,original.faultModel(),8);
            check(proposal.valid&&full.valid,"complete short fault law and proposal valid");
            long double probability=0,evidence=0,expected_evidence=0;
            std::array<long double,6> numerator{},expected_numerator{};
            for(const auto& c:full.components){const double logq=proposal.logDensity(point,original.faultModel(),c.fault_mask);
                const double q=std::exp(logq),weighted=q*std::exp(c.log_weight-logq);
                probability+=q;evidence+=weighted;expected_evidence+=std::exp(c.log_weight);
                for(size_t a=0;a<6;++a){numerator[a]+=weighted*c.mean[a];expected_numerator[a]+=std::exp(c.log_weight)*c.mean[a];}}
            check(std::abs(probability-1)<1e-8,"full fault-mixture proposal has unit mass over every history");
            check(std::abs(evidence/expected_evidence-1)<1e-12,"fault likelihood and label prior enter weight exactly once");
            for(size_t a=0;a<6;++a)check(std::abs((numerator[a]-expected_numerator[a])/expected_evidence)<1e-10,"fault density correction recovers original motion mixture");
        }
    }
    const auto nonlinear=models(sc::generate(4,991019,sc::Profile::StochasticDrift));
    const cl::CollapsedMotionModel model(nonlinear.values[0]);
    const auto zero=cl::originalJointMotionPoint(model,std::vector<double>(model.inputDimension(),1000));
    check(zero.valid&&zero.domain_zero,"original-domain zero distinguished from arithmetic failure");
    struct Outside {double normal(){return 1000.;}double uniform(){return .5;}uint64_t bits(){return uint64_t(1)<<63;}};
    std::vector<Outside> outside(6);
    const auto withheld=cl::integrateJointProposal(nonlinear.values,nonlinear.prior,2,outside);
    check(!withheld.posterior.computed&&withheld.posterior.attempted==12&&withheld.posterior.reason=="joint_proposal_zero_mass_not_redrawn","all domain-zero slots count; no valid-state redraw or node removal");
    for(size_t n:withheld.domain_zeros)check(n==2,"each original node keeps its domain-zero attempts");
    const auto node_zero=cl::integrateJointNodes(nonlinear.values,nonlinear.prior,48,outside);
    check(!node_zero.posterior.computed&&node_zero.posterior.attempted==288&&node_zero.posterior.reason=="joint_proposal_zero_mass_not_redrawn",
        "node-summed all-domain-zero slots remain attempted without redraw");
    for(size_t n:node_zero.domain_zeros)check(n==288,"all target nodes evaluated at every source draw");
    const auto reduced_zero=cl::integrateJointProposal(nonlinear.values,nonlinear.prior,32,outside,{},true,true);
    check(!reduced_zero.posterior.computed&&reduced_zero.posterior.attempted==192&&reduced_zero.reserved_conditional_states==3072,
        "domain-zero groups reserve every analytic descendant slot without redraw");
    cl::JointProposalIntegral grouped;grouped.posterior.computed=true;
    for(size_t j=0;j<4;++j){cl::CollapsedPosterior::Weighted c;c.weight=.25;c.component.mean[0]=double(j/2)*2;c.component.fault_mask=j%2;
        grouped.posterior.components.push_back(c);}
    grouped.groups={{0,0,0,2,0},{0,1,2,2,0}};
    const auto grouped_audit=cl::auditJointFunctional(grouped,[](const auto& c){return c.mean[0];});
    check(grouped_audit.valid&&grouped_audit.mean==1&&std::abs(grouped_audit.standard_error-1)<1e-14,
        "two paired descendant groups are not four independent samples");
    double signed_variance=0;for(const auto& h:grouped_audit.histories)signed_variance+=h.signed_variance;
    check(std::abs(signed_variance-1)<1e-14,"history covariance contributions add to grouped variance");
    grouped.stratified=true;grouped.groups={{0,0,0,1,0},{0,0,1,1,0},{0,1,2,1,0},{0,1,3,1,0}};
    const std::array<double,4> means{0,2,10,14};for(size_t j=0;j<4;++j)grouped.posterior.components[j].component.mean[0]=means[j];
    const auto stratified=cl::auditJointFunctional(grouped,[](const auto& c){return c.mean[0];});
    check(stratified.valid&&std::abs(stratified.standard_error*stratified.standard_error-1.25)<1e-14,
        "independent strata centered separately instead of inventing between-stratum sampling variance");
    grouped.correlated_net=true;
    const auto dependent=cl::auditJointFunctional(grouped,[](const auto& c){return c.mean[0];});
    check(dependent.valid&&!dependent.standard_error_available&&std::isnan(dependent.standard_error)&&dependent.influence_scatter>0,
        "correlated-net scatter is not reported as IID integration SE");
    json table={{"schema_version",1},{"grid_id","joint-Sobol-103x64-v1"},{"dimensions",103},{"base_points",64},{"bits",30},{"random_scramble",false},{"words",json::array()}};
    for(uint32_t i=0;i<64;++i){std::vector<uint32_t> row(103,0);row[0]=i<<24;table["words"].push_back(row);}
    const cl::JointProposalNet net(table);check(net.valid,"synthetic dimensional/marginal control table valid, not an accuracy grid");
    cl::JointShiftedNetRandom net_random(net,889001);net_random.beginPair(0);
    for(unsigned j=0;j<103;++j){const auto word=net_random.bits();check((word&4095)==2048,"shifted net uses exact 52-bit midpoint cells");}
    bool exhausted=false;try{net_random.bits();}catch(const std::runtime_error&){exhausted=true;}check(exhausted,"net coordinate budget enforced");
    net_random.beginPair(1);net_random.bits();net_random.beginPair(0);net_random.bits();
    check(net_random.words==206,"shifts allocated once per component, not redrawn per point");
    auto malformed=table;malformed["words"][0][0]=uint64_t(1)<<30;check(!cl::JointProposalNet(malformed).valid,"out-of-range net word rejected");
    malformed=table;malformed["words"][1][0]=0;check(!cl::JointProposalNet(malformed).valid,"duplicate first-projection row rejected");
    std::set<unsigned> shifted;for(unsigned s=0;s<256;++s)shifted.insert(37^s);
    check(shifted.size()==256,"XOR shift preserves complete uniform marginal, not point independence");
    std::cout<<json{{"case","joint_proposal_full_posterior_contracts"},{"checks",checks},{"passed",true},{"confidence_qualified",false}}.dump()<<'\n';
}
json experiment(const json& raw,const json& streams,bool pooled,bool variance_reduced,bool antithetic,const cl::JointProposalNet* net,bool sum_nodes,bool fast_labels,bool shared_tree){
    const auto started=std::chrono::steady_clock::now();const auto fixture=cl::matchedCandidateFixture(raw);
    check(fixture.records.size()==4||fixture.records.size()==8||fixture.records.size()==16,"locked proposal screen horizons");
    check(streams.at("schema_version")==1&&streams.at("node_seeds").is_array()&&streams.at("node_seeds").size()==6,"six explicit streams required");
    std::vector<Random> random;std::set<uint64_t> seen;
    for(const auto& seed:streams.at("node_seeds")){const auto s=cl::contextMask(seed);check(seen.insert(s).second,"duplicate node stream rejected");random.push_back({{s}});}
    const auto bank=models(fixture);cl::JointProposalIntegral result;json net_words=json::array(),random_words=json::array();
    if(net){std::vector<cl::JointShiftedNetRandom> shifted;for(const auto& r:random)shifted.emplace_back(*net,r.random.state);
        result=cl::integrateJointProposal(bank.values,bank.prior,256,shifted,{},pooled,variance_reduced,antithetic);
        for(const auto& r:shifted){net_words.push_back(r.net_words);random_words.push_back(r.words);}}
    else {result=sum_nodes?cl::integrateJointNodes(bank.values,bank.prior,256,random,{},fast_labels,shared_tree):cl::integrateJointProposal(bank.values,bank.prior,256,random,{},pooled,variance_reduced,antithetic);
        for(const auto& r:random)random_words.push_back(r.words);}
    const auto& p=result.posterior;
    const auto reference=cl::validatedCollapsedRecords(raw).posterior;
    json axes=json::array(),preparation=json::array(),words=json::array(),functional=json::array();double maxmean=0,maxcdf=0;bool finite=p.computed;
    for(size_t a=0;a<15&&p.computed;++a){const double delta=p.mean[a]-reference.mean[a],variance=reference.covariance[a][a];
        const double scaled=variance>0?std::abs(delta)/std::sqrt(variance):(delta==0?0:INFINITY);
        const double truth=fixture.truth.back()[a],left=p.cdf(a,truth,false),right=p.cdf(a,truth);
        const double err=std::max(std::abs(left-reference.cdf(a,truth,false)),std::abs(right-reference.cdf(a,truth)));
        finite=finite&&std::isfinite(scaled)&&std::isfinite(err)&&std::isfinite(left)&&std::isfinite(right);
        maxmean=std::max(maxmean,scaled);maxcdf=std::max(maxcdf,err);
        axes.push_back({{"axis",sc::names[a]},{"mean_difference_over_reference_SD",scaled},{"candidate_cdf_left_at_truth",left},
            {"candidate_cdf_at_truth",right},{"reference_cdf_left_at_truth",reference.cdf(a,truth,false)},{"reference_cdf_at_truth",reference.cdf(a,truth)}});}
    for(size_t a=0;a<15&&p.computed;++a){const double truth=fixture.truth.back()[a];
        const auto audit=cl::auditJointFunctional(result,[&](const auto& c){const double variance=a<6?c.covariance[a][a]:0;
            return variance>0?.5*std::erfc((c.mean[a]-truth)/std::sqrt(2*variance)):double(c.mean[a]<=truth);});
        check(audit.valid,"grouped CDF influence audit available");json input=json::array(),histories=json::array();
        for(const auto& c:audit.inputs)input.push_back({{"node",c.node},{"component",c.component},{"groups",c.groups},{"posterior_mass",c.mass},
            {net?"influence_scatter_contribution":"variance_contribution",c.variance}});
        for(const auto& h:audit.histories)histories.push_back({{"mask",std::to_string(h.mask)},{"posterior_mass",h.mass},
            {net?"signed_scatter_contribution":"signed_variance_contribution",h.signed_variance}});
        functional.push_back({{"axis",sc::names[a]},{"CDF_at_truth",audit.mean},{"integration_SE_diagnostic_NOT_bound",audit.standard_error},
            {"integration_SE_available",audit.standard_error_available},{"within_stratum_influence_scatter_NOT_SE",audit.influence_scatter},
            {"input_components",input},{"full_fault_histories",histories},{"history_contributions_include_cross_covariance",true}});}
    for(size_t node=0;node<result.fits.size();++node){json fits=json::array();for(const auto& f:result.fits[node])fits.push_back({{"mask",std::to_string(f.mask)},
        {"fitted",f.fitted},{"prior_proposal_substitution",!f.fitted},{"reason",f.reason},{"evaluations",f.evaluations},{"gradient",f.gradient}});
        preparation.push_back({{"node",node},{"fits",fits}});}
    words=random_words;
    return {{"schema_version",1},{"case","original_joint_proposal_full_posterior"},{"computed",p.computed},{"reason",p.reason},
        {"steps",fixture.records.size()},{"seed",raw.at("seed")},{"profile",raw.at("profile")},{"stimulus_fnv1a64",raw.at("stimulus_fnv1a64")},
        {"draws_per_node",256},{"attempted",p.attempted},{"conditional_states",result.conditional_states},{"domain_zeros",result.domain_zeros},
        {"input_groups",result.groups.size()},{"reserved_conditional_states",result.reserved_conditional_states},{"allocations",result.allocations},
        {"node_seeds",streams.at("node_seeds")},{"random_words",words},{"maximum_random_words_per_node",Random::maximum},{"preparation",preparation},
        {"mean",p.computed?json(p.mean):json(nullptr)},{"covariance",p.computed?json(p.covariance):json(nullptr)},
        {"node_probability",p.node_probability},{"node_ESS_diagnostic",p.node_ess},{"ESS_diagnostic",p.ess},{"maximum_weight",p.maximum_weight},
        {"log_evidence_estimate",p.computed?json(p.log_evidence):json(nullptr)},{"exact_evidence_oracle_available",false},{"axes",axes},
        {"pooled_node_history_proposals",pooled},{"exact_node_summation",sum_nodes},
        {"fault_block_schedule",sum_nodes?"fixed_first_four_canonical_IDs":"legacy_draw_index_rotation_not_joint_stratum_corrected"},
        {"evidence_divisor",sum_nodes?1536:256},
        {"frozen_label_proposal_and_shared_tree",fast_labels},
        {"shared_conditioning_tree",fast_labels||shared_tree},
        {"phase_seconds",{{"proposal_preparation",result.preparation_seconds},{"integration",result.integration_seconds},{"posterior_summary",result.summary_seconds}}},
        {"variance_reduced",variance_reduced},{"fault_block_width",variance_reduced?4:0},{"functional_diagnostics",functional},
        {"antithetic_inputs",antithetic},{"statistical_group",antithetic?"input_pair_and_all_descendants":"input_and_all_descendants"},
        {"shifted_net",bool(net)},{"deterministic_net_words",net_words},{"within_run_net_SE_available",false},
        {"ESS_counts_input_groups_not_descendants",true},{"descendants_are_not_IID",true},
        {"maximum_mean_difference_over_reference_SD",finite?json(maxmean):json(nullptr)},{"maximum_truth_CDF_difference",finite?json(maxcdf):json(nullptr)},
        {"unchanged_mean_CDF_screen_pass",finite&&maxmean<=.25&&maxcdf<=.05},{"all_metrics_finite",finite},
        {"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()},
        {"full_fault_law",true},{"hypotheses_pruned",0},{"original_noise_unchanged",true},{"MAP_exported_as_posterior",false},
        {"confidence_qualified",false},{"control_qualified",false},{"deadline_qualified",false}};
}
}
int main(int argc,char** argv){try{
    if(argc==1){contracts();return 0;}
    check(argc>=5&&argc<=13&&std::string(argv[1])=="--source"&&std::string(argv[3])=="--streams",
        "usage: --source original-reference.json --streams six-node-streams.json [--pool-node-histories] [--variance-reduced] [--antithetic-inputs] [--sum-nodes] [--net-grid FILE]");
    bool pooled=false,reduced=false,antithetic=false,sum_nodes=false,fast_labels=false,shared_tree=false;std::set<std::string> flags;std::optional<cl::JointProposalNet> net;
    for(int i=5;i<argc;++i){const std::string flag=argv[i];check(flags.insert(flag).second,"duplicate method flag");
        check(flag=="--pool-node-histories"||flag=="--variance-reduced"||flag=="--antithetic-inputs"||flag=="--net-grid"||flag=="--sum-nodes"||flag=="--fast-labels"||flag=="--shared-tree","unknown method flag");
        if(flag=="--net-grid"){check(i+1<argc,"missing net-grid path");std::ifstream file(argv[++i]);check(bool(file),"net grid unreadable");
            net.emplace(json::parse(file));check(net->valid,"net grid invalid");antithetic=reduced=pooled=true;}
        else if(flag=="--fast-labels")fast_labels=sum_nodes=antithetic=reduced=pooled=true;
        else if(flag=="--shared-tree")shared_tree=sum_nodes=antithetic=reduced=pooled=true;
        else if(flag=="--sum-nodes")sum_nodes=antithetic=reduced=pooled=true;
        else if(flag=="--antithetic-inputs")antithetic=reduced=pooled=true;
        else if(flag=="--variance-reduced")reduced=pooled=true;else pooled=true;}
    check(!sum_nodes||!net,"node summation does not support shifted net");
    std::ifstream source(argv[2]),streams(argv[4]);check(bool(source)&&bool(streams),"source or streams unreadable");
    std::cout<<experiment(json::parse(source),json::parse(streams),pooled,reduced,antithetic,net?&*net:nullptr,sum_nodes,fast_labels,shared_tree).dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<"joint proposal: "<<e.what()<<'\n';return 1;}}
