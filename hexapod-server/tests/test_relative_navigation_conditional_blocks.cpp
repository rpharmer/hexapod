#include "support/relative_navigation_coverage_diagnostic.hpp"
#include "support/relative_navigation_joint_marginal.hpp"
#include "support/relative_navigation_temperature_bridge.hpp"
#include "support/relative_navigation_collapsed_temperature.hpp"
#include "support/relative_navigation_fault_context.hpp"
#include "support/relative_navigation_fault_context_replay.hpp"
#include <nlohmann/json.hpp>
#include <charconv>
#include <chrono>
#include <iostream>
#include <fstream>
#include <optional>
#include <set>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;using Noise=test_local::relative_navigation::Noise;
namespace {
unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
void close(double a,double b,double tolerance,const char* why){if(!std::isfinite(a)||!std::isfinite(b)||std::abs(a-b)>tolerance){std::cerr<<why<<": "<<a<<" vs "<<b<<", tolerance "<<tolerance<<'\n';check(false,why);}++checks;}
const std::vector<uint64_t> tiny_ids{9007199254741101ULL,18446744073709551000ULL};
cl::FaultModel faults(){cl::FaultModel f;f.declared=true;f.probability=.25;f.covariance={{{.64,.08},{.08,.81}}};return f;}
void fillJoint(cl::CollapsedMotionPoint& p) {
    const size_t n=6+2*p.packets.size();std::vector<std::vector<double>> rows(p.output_rows.begin(),p.output_rows.end());
    p.joint_mean.assign(p.baseline.begin(),p.baseline.begin()+6);
    for(const auto& packet:p.packets)for(size_t a=0;a<2;++a){rows.push_back(packet.h[a]);p.joint_mean.push_back(packet.offset[a]);}
    p.joint_covariance=cl::TrajectorySquare(n);
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)for(size_t k=0;k<rows[i].size();++k)p.joint_covariance[i][j]+=rows[i][k]*rows[j][k];
    p.valid=true;
}
cl::BlockPoint tinyPoint(unsigned node,const std::vector<double>& input,bool missing=false,bool reverse=false) {
    cl::BlockPoint out;if(input.size()!=1||!std::isfinite(input[0]))return out;
    const double u=input[0];if(std::abs(u)>4){out.status=cl::BlockPointStatus::OutsideDomain;return out;}
    auto& p=out.point;p.baseline[7]=u;p.baseline[13]=node?.1:-.1;
    for(auto& row:p.output_rows)row={0};
    p.output_rows[0]={1};
    if(!missing)for(size_t i=0;i<2;++i) {
        cl::CollapsedMotionPoint::Packet packet;packet.sequence=tiny_ids[i];packet.observed=i?cl::Pair{.65,.1}:cl::Pair{.9,-.25};
        packet.offset={(node?.2:-.2)+.3*u+.1*i,(node?-.08:.08)+.07*u};
        packet.h={std::vector<double>{(i?.8:1)*std::exp(.5*u)},std::vector<double>{(i?.25:-.4)*std::exp(.2*u)}};
        packet.camera={{{.04,.01},{.01,.0625}}};p.packets.push_back(packet);
    }
    if(reverse)std::reverse(p.packets.begin(),p.packets.end());
    fillJoint(p);out.status=cl::BlockPointStatus::Valid;return out;
}
std::vector<cl::BlockNode> tinyNodes(bool missing=false,bool reverse=false) {
    std::vector<cl::BlockNode> nodes;
    for(unsigned n=0;n<2;++n)nodes.push_back({n?.6:.4,1,faults(),[n,missing,reverse](const auto& u){return tinyPoint(n,u,missing,reverse);}});
    return nodes;
}
cl::ContinuousInputSettings settings();
struct TinyBranch {double mean{},variance{},log_likelihood{};};
// Independent scalar Gaussian integral: no conditional-kernel factorization,
// source joint covariance, decoder, or conditional Gaussian helper is reused.
TinyBranch branch(unsigned node,double u,unsigned mask) {
    double precision=1,dual=0,constant=0;
    for(unsigned i=0;i<2;++i) {
        const bool bad=(mask>>i)&1;const double r00=bad?.64:.04,r01=bad?.08:.01,r11=bad?.81:.0625,det=r00*r11-r01*r01;
        const double a=(i?.8:1)*std::exp(.5*u),b=(i?.25:-.4)*std::exp(.2*u);
        const double x=(i?.65:.9)-((node?.2:-.2)+.3*u+.1*i),y=(i?.1:-.25)-((node?-.08:.08)+.07*u);
        precision+=(r11*a*a-2*r01*a*b+r00*b*b)/det;
        dual+=(r11*a*x-r01*(a*y+b*x)+r00*b*y)/det;
        constant-=std::log(2*sc::pi)+.5*(std::log(det)+(r11*x*x-2*r01*x*y+r00*y*y)/det);
    }
    return {dual/precision,1/precision,constant+.5*(dual*dual/precision-std::log(precision))};
}
struct TinyOracle {std::array<double,3> mean{};std::array<std::array<double,3>,3> covariance{};std::array<double,2> nodes{},labels{},cdf{};double evidence{};};
TinyOracle oracle(unsigned panels,double evidence_power=1) {
    TinyOracle out;std::array<std::array<double,3>,3> second{};const double delta=8./panels;
    const auto simpson=[](unsigned j,unsigned last){return j==0||j==last?1.:j%2?4.:2.;};
    for(unsigned j=0;j<=panels;++j) {
        const double u=-4+j*delta,prior=std::exp(-.5*u*u)/std::sqrt(2*sc::pi),quadrature=delta*simpson(j,panels)/3;
        for(unsigned n=0;n<2;++n)for(unsigned b=0;b<4;++b) {
            const auto c=branch(n,u,b);double logprior=0;for(unsigned i=0;i<2;++i)logprior+=std::log((b>>i)&1?.25:.75);
            const double density=(n?.6:.4)*prior*std::exp(logprior+evidence_power*c.log_likelihood),w=quadrature*density;
            const std::array<double,3> mean{c.mean,u,n?.1:-.1};out.evidence+=w;out.nodes[n]+=w;
            for(unsigned i=0;i<2;++i)out.labels[i]+=w*double((b>>i)&1);
            out.cdf[0]+=w*.5*std::erfc(c.mean/std::sqrt(2*c.variance));
            if(j<=panels/2)out.cdf[1]+=delta*simpson(j,panels/2)/3*density;
            for(size_t i=0;i<3;++i){out.mean[i]+=w*mean[i];for(size_t k=0;k<3;++k)second[i][k]+=w*(mean[i]*mean[k]+(i==0&&k==0?c.variance:0));}
        }
    }
    for(double& v:out.mean)v/=out.evidence;
    for(double& v:out.nodes)v/=out.evidence;
    for(double& v:out.labels)v/=out.evidence;
    for(double& v:out.cdf)v/=out.evidence;
    for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)out.covariance[i][j]=second[i][j]/out.evidence-out.mean[i]*out.mean[j];
    return out;
}
std::vector<cl::JointMarginalNode> tinyJointNodes(bool missing=false,bool reverse=false) {
    std::vector<cl::JointMarginalNode> nodes;
    for(unsigned n=0;n<2;++n) {
        cl::JointMarginalNode node;node.probability=n?.6:.4;node.problem.dimension=3;
        for(unsigned i=0;i<2;++i)node.problem.factors.push_back({tiny_ids[i],i?cl::Pair{.65,.1}:cl::Pair{.9,-.25},{{{.04,.01},{.01,.0625}}},faults().covariance,.25,!missing});
        if(reverse)std::reverse(node.problem.factors.begin(),node.problem.factors.end());
        node.problem.predict=[n,reverse](const auto& z,auto& predictions) {
            const double u=(z[0]+z[1])/std::sqrt(2.);if(std::abs(u)>4)return false;
            for(unsigned i=0;i<2;++i)predictions.push_back({(n?.2:-.2)+.3*u+.1*i+(i?.8:1)*std::exp(.5*u)*z[2],(n?-.08:.08)+.07*u+(i?.25:-.4)*std::exp(.2*u)*z[2]});
            if(reverse)std::reverse(predictions.begin(),predictions.end());
            return true;
        };
        node.output=[n](const auto& z,auto& values) {
            values[0]=z[2];values[7]=(z[0]+z[1])/std::sqrt(2.);values[8]=(z[0]-z[1])/std::sqrt(2.);values[9]=z[0];values[10]=z[1];values[13]=n?.1:-.1;return true;
        };
        nodes.push_back(std::move(node));
    }
    return nodes;
}
void faultContextContracts() {
    for(unsigned node=0;node<2;++node)for(double u:{-3.,-.5,0.,.8,3.})for(uint64_t mask=0;mask<4;++mask)
        for(double beta:{0.,.25,1.}) {
            auto point=tinyPoint(node,{u}).point;std::vector<double> p;
            check(cl::collapsedFaultProbabilities(point,faults(),mask,beta,p)&&p.size()==2,"collapsed singleton probabilities valid");
            for(size_t at=0;at<2;++at) {
                const uint64_t good=mask&~(uint64_t(1)<<at),bad=good|(uint64_t(1)<<at);
                const double a=std::log(.75)+beta*branch(node,u,unsigned(good)).log_likelihood;
                const double b=std::log(.25)+beta*branch(node,u,unsigned(bad)).log_likelihood;
                close(p[at],std::exp(b-cl::LatentTrajectory::logAdd(a,b)),1e-10,"independent scalar original-motion Gaussian integral");
                std::vector<double> flipped;check(cl::collapsedFaultProbabilities(point,faults(),mask^(uint64_t(1)<<at),beta,flipped),"opposite current label supported");
                close(flipped[at],p[at],1e-10,"conditional does not condition on its own label");
            }
            auto reverse=tinyPoint(node,{u},false,true).point;
            check(cl::canonicalBlockPoint(reverse,tiny_ids),"reordered original packet IDs canonicalize");
            std::vector<double> q;check(cl::collapsedFaultProbabilities(reverse,faults(),mask,beta,q)&&p==q,"canonical permutation diagnostic exact identity");
            for(unsigned width:{1U,4U})for(unsigned stage:{0U,2U}) {
                std::vector<double> joint;check(cl::collapsedFaultBlockProbabilities(point,faults(),mask,beta,width,stage,joint),"joint collapsed diagnostic valid");
                if(width==1)for(size_t at=0;at<2;++at)close(joint[at],p[at],1e-10,"width-one block equals singleton diagnostic");
                else {
                    double total=-INFINITY;std::array<double,4> logs;
                    for(unsigned b=0;b<4;++b){logs[b]=cl::blockLabelPrior(b,2,faults())+beta*branch(node,u,b).log_likelihood;total=cl::LatentTrajectory::logAdd(total,logs[b]);}
                    for(size_t at=0;at<2;++at){double probability=0;for(unsigned b=0;b<4;++b)if((b>>at)&1)probability+=std::exp(logs[b]-total);close(joint[at],probability,1e-10,"joint block independent complete label-sum oracle");}
                }
            }
        }
    for(double probability:{0.,1.}) {
        auto f=faults();f.probability=probability;std::vector<double> p;
        check(cl::collapsedFaultProbabilities(tinyPoint(0,{0}).point,f,probability?3:0,1,p)&&p==std::vector<double>(2,probability),"degenerate fault priors exact");
        check(!cl::collapsedFaultProbabilities(tinyPoint(0,{0}).point,f,probability?0:3,1,p),"impossible masks not diagnosed as supported");
    }
    auto missing=tinyPoint(0,{0},true).point;std::vector<double> p{42};
    check(cl::collapsedFaultProbabilities(missing,faults(),0,1,p)&&p.empty(),"missing evidence contributes no synthetic labels");
    auto wide=missing;
    for(unsigned i=0;i<64;++i){cl::CollapsedMotionPoint::Packet packet;packet.sequence=9007199254741101ULL+i;packet.h={std::vector<double>{0},std::vector<double>{0}};packet.camera=faults().covariance;wide.packets.push_back(packet);}
    fillJoint(wide);check(cl::collapsedFaultProbabilities(wide,faults(),uint64_t(1)<<63,1,p)&&p==std::vector<double>(64,.25),"bit63 and identical camera/fault factors preserve prior");
    for(double beta:{-1.,2.,std::numeric_limits<double>::quiet_NaN()}){p={42};check(!cl::collapsedFaultProbabilities(wide,faults(),0,beta,p)&&p==std::vector<double>{42},"invalid beta fails transactionally");}
    for(unsigned kind=0;kind<3;++kind){auto bad=tinyPoint(0,{0}).point;if(kind==0)bad.packets[1].sequence=bad.packets[0].sequence;if(kind==1)bad.joint_covariance[6][6]=NAN;if(kind==2)std::reverse(bad.packets.begin(),bad.packets.end());p={42};check(!cl::collapsedFaultProbabilities(bad,faults(),0,1,p)&&p==std::vector<double>{42},"invalid covariance, duplicate or noncanonical IDs reject transactionally");}
    json source{{"schema_version",1},{"case","original_collapsed_evidence_temperature_bridge"},{"computed",true},
        {"temperature_target","pi(node)*phi(original_inputs)*p(labels|node)*Z_labels^beta*original_input_domain_indicator"},
        {"cold_only_posterior_samples",true},{"failures",json::array()},{"stimulus_fnv1a64","123"},
        {"chains",2U},{"draws_per_chain",64U},{"warmup_per_chain",4U},{"packet_ids",tiny_ids},{"temperature_ladder",{1.,0.}}};
    source["temperature_traces"]=json::array();
    for(size_t c=0;c<2;++c){json rows=json::array();for(size_t i=0;i<68;++i){const size_t n=c;const uint64_t mask=i%4;const double u=.1*double(i%3);auto point=tinyPoint(unsigned(n),{u}).point;cl::MotionPrecision precision;check(precision.rebuild(point,faults(),mask),"synthetic replay evidence");rows.push_back({{"iteration",i},{"retained",i>=4},{"cold_node",n},{"cold_labels",std::to_string(mask)},{"cold_input_innovations",{u}},{"cold_state",point.baseline},{"untempered_log_evidence_by_replica",{precision.log_likelihood,0.}}});}source["temperature_traces"].push_back({{"chain",c},{"rows",rows}});}
    const auto replay=cl::replayFaultContext(source,tinyNodes(),tiny_ids,123);
    check(replay.at("computed")==true&&replay.at("replayed_states")==128&&replay.at("new_random_draws")==0,"complete deterministic replay exact denominator, no RNG");
    for(size_t c=0;c<2;++c)for(const auto& row:replay.at("traces")[c].at("rows")) {
        const auto i=row.at("iteration").get<size_t>();std::vector<double> expected;
        check(cl::collapsedFaultProbabilities(tinyPoint(unsigned(c),{.1*double(i%3)}).point,faults(),i%4,1,expected)&&row.at("conditional_fault_probability")==json(expected),"replay retains every original conditional without thinning");
    }
    for(unsigned kind=0;kind<13;++kind) {
        auto bad=source;auto& row=bad["temperature_traces"][0]["rows"][4];
        if(kind==0)bad["computed"]=false;
        if(kind==1)bad["packet_ids"][1]=tiny_ids[0];
        if(kind==2)bad["stimulus_fnv1a64"]="124";
        if(kind==3)bad["temperature_traces"][0]["rows"].erase(0);
        if(kind==4)row["retained"]=false;
        if(kind==5)row["cold_labels"]="18446744073709551616";
        if(kind==6)row["cold_node"]=-1;
        if(kind==7)row["cold_input_innovations"]={};
        if(kind==8)row["untempered_log_evidence_by_replica"][0]=999.;
        if(kind==9)row["cold_state"][7]=999.;
        if(kind==10)bad["temperature_traces"][1]["chain"]=0U;
        if(kind==11)row["cold_labels"]=4U;
        if(kind==12)bad["temperature_ladder"]={1.,1.,0.};
        bool rejected=false;try{(void)cl::replayFaultContext(bad,tinyNodes(),tiny_ids,123);}catch(const std::exception&){rejected=true;}
        check(rejected,"malformed/incomplete replay invalidates the whole request");
    }
    std::cout<<json{{"case","collapsed_fault_context_contracts"},{"checks",checks},{"mixing_qualified",false}}.dump()<<'\n';
}
void temperatureContracts() {
    const auto nodes=tinyJointNodes();const std::vector<double> beta{1,.5,.25,.125,.0625,.03125,.015625,0};
    check(cl::validTemperatureLadder(beta)&&cl::validTemperatureLadder(cl::defaultTemperatureLadder()),"fixed strictly descending cold-to-prior ladder");
    for(const std::vector<double>& invalid:std::vector<std::vector<double>>{{},{1},{.5,0},{1,.5},{1,.5,.5,0},{1,-.1,0},{1,NAN,0}})check(!cl::validTemperatureLadder(invalid),"malformed temperatures reject without adaptation");
    double sentinel=42;check(!cl::temperatureSwapLogRatio(1,.5,NAN,1,sentinel)&&sentinel==42,"nonfinite swap fails transactionally");
    uint64_t gap=0;check(cl::temperatureStreamAudit(20261018,4,16,990913,gap)&&gap>=(uint64_t(1)<<32),"all replica/initial/swap/output/data/PIT streams separated on SplitMix cycle");
    check(!cl::temperatureStreamAudit(20261018,4,16,cl::temperatureRoleSeed(20261018,0,0),gap),"same seed in data and replica roles explicitly rejects");
    check(cl::temperatureRoleSeed(0,0,0)==0xe220a8397b1dcdafULL,"role seed known SplitMix vector");
    struct Lattice {double prior,likelihood;};std::vector<Lattice> lattice;
    for(unsigned n=0;n<2;++n)for(double u:{-.6,.2,1.})for(double m:{-.4,.9}) {
        const std::vector<double> z{u/std::sqrt(2.),u/std::sqrt(2.),m};cl::BatchEvaluation e;check(cl::evaluateBatch(nodes[n].problem,z,e),"independent finite lattice target");
        double logprior=std::log(n?.6:.4);for(double x:z)logprior-=.5*x*x;
        lattice.push_back({logprior,e.log_likelihood});
    }
    bool wrong_sign_detected=false;
    for(double a:{1.,.5,.1})for(double b:{.5,.1,0.})for(const auto& x:lattice)for(const auto& y:lattice) {
        double ratio=0;check(cl::temperatureSwapLogRatio(a,b,x.likelihood,y.likelihood,ratio),"finite lattice swap ratio");
        const double before=x.prior+a*x.likelihood+y.prior+b*y.likelihood;
        const double after=y.prior+a*y.likelihood+x.prior+b*x.likelihood;
        close(ratio,after-before,1e-12,"full-state swap ratio from independently formed joint log densities");
        close(before+std::min(0.,ratio),after+std::min(0.,-ratio),1e-12,"pairwise detailed balance including unheated node/Gaussian priors");
        wrong_sign_detected=wrong_sign_detected||std::abs(before+std::min(0.,-ratio)-after-std::min(0.,ratio))>.1;
    }
    check(wrong_sign_detected,"wrong-sign swap negative control is detectable");
    const auto& f=nodes[0].problem.factors[0];const cl::Pair residual{-.8,.3};
    const double mixture_power=.5*cl::localMixture(residual,f.good,f.bad,.25).log_density;
    const double powered_components=cl::LatentTrajectory::logAdd(std::log(.75)+.5*cl::LatentTrajectory::gaussianLog(residual,f.good),std::log(.25)+.5*cl::LatentTrajectory::gaussianLog(residual,f.bad));
    check(std::abs(mixture_power-powered_components)>.01,"mixture power is not silently replaced by a mixture of powers");
    cl::JointMarginalChain cold(nodes),explicit_cold(nodes,1),hot(nodes,0);auto changed=nodes;
    for(auto& n:changed)for(auto& f:n.problem.factors)f.observation={3,-2};
    cl::JointMarginalChain other_hot(changed,0);
    check(cold.start(0,{0,0,0})&&explicit_cold.start(0,{0,0,0})&&hot.start(0,{0,0,0})&&other_hot.start(0,{0,0,0}),"cold identity / beta-zero setup");
    sc::Random a{801071},b=a,c{801073},d=c;
    for(unsigned i=0;i<128;++i) {
        cl::JointMarginalRecord x,y,u,v;
        check(cold.scan(a,true,256,x)&&explicit_cold.scan(b,true,256,y)&&x.sample.mean==y.sample.mean&&x.sample.labels==y.sample.labels&&x.sample.node==y.sample.node&&a.state==b.state,"beta=1 preserves existing kernel/RNG exactly");
        check(hot.scan(c,true,256,u)&&other_hot.scan(d,true,256,v)&&hot.innovations()==other_hot.innovations()&&hot.node()==other_hot.node()&&c.state==d.state&&std::abs(u.sample.mean[7])<=4,"beta=0 removes only likelihood, retaining original domain and priors");
    }
    const auto expected=oracle(2048);std::vector<std::vector<cl::BlockRecord>> records(4);
    std::vector<std::vector<std::vector<double>>> rb(2,std::vector<std::vector<double>>(4));uint64_t round_trips=0;
    for(unsigned chain=0;chain<4;++chain) {
        cl::TemperedJointLadder ladder(nodes,beta);check(ladder.start(20261018,chain),"tiny bridged ladder starts");
        for(unsigned i=0;i<2048+16384;++i){cl::JointMarginalRecord r;check(ladder.scan(i%8==0,256,r),"complete replica exchange scan");if(i>=2048){records[chain].push_back(r.sample);for(size_t label=0;label<2;++label)rb[label][chain].push_back(r.fault_probability[label]);}}
        for(size_t edge=0;edge+1<beta.size();++edge)check(ladder.audit.swap_attempts[edge]==9216&&ladder.audit.swap_accepts[edge]>0,"every alternating neighbour edge visited and exchanged");
        for(uint64_t count:ladder.audit.walker_round_trips)round_trips+=count;
    }
    check(round_trips>0,"tiny walker histories actually visit cold-hot-cold");
    const auto p=cl::summarizeBlocks(std::move(records),2,2);check(p.computed,"only cold samples summarized");constexpr std::array<size_t,3> axes{0,7,13};
    for(size_t i=0;i<3;++i){close(p.mean[axes[i]],expected.mean[i],6*p.mean_diagnostics[axes[i]].batch_mc_se+1e-9,"cold joint mean exhaustive oracle");for(size_t j=0;j<3;++j)close(p.covariance[axes[i]][axes[j]],expected.covariance[i][j],6*p.covariance_diagnostics[axes[i]][axes[j]].batch_mc_se+1e-9,"cold full joint covariance exhaustive oracle");}
    for(size_t label=0;label<2;++label){double probability=0;for(const auto& values:rb[label])for(double x:values)probability+=x/(4*16384.);close(probability,expected.labels[label],6*cl::blockMetric(rb[label]).batch_mc_se+1e-9,"cold exact packet fault responsibility oracle");close(p.node_probability[label],expected.nodes[label],6*p.node_diagnostics[label].batch_mc_se+1e-9,"cold node occupancy oracle");}
    close(p.cdf(0,0),expected.cdf[0],6*p.cdfDiagnostic(0,0).batch_mc_se+1e-9,"cold motion CDF oracle");close(p.cdf(7,0),expected.cdf[1],6*p.cdfDiagnostic(7,0).batch_mc_se+1e-9,"cold coupled input CDF oracle");close(p.covariance[8][8],1,6*p.covariance_diagnostics[8][8].batch_mc_se+1e-9,"unobserved orthogonal input retains prior variance");
    cl::TemperedJointLadder control(nodes,beta,false);check(control.start(20261018,0),"no-exchange control starts");cl::JointMarginalChain independent(nodes);check(independent.start(0,{0,0,0}),"matched cold-only kernel starts");sc::Random local{cl::temperatureRoleSeed(20261018,0,0)};
    for(unsigned i=0;i<64;++i){cl::JointMarginalRecord x,y;check(control.scan(true,256,x)&&independent.scan(local,true,256,y)&&control.replicas()[0].innovations()==independent.innovations()&&x.sample.mean==y.sample.mean&&x.sample.node==y.sample.node,"unused hot work and separate cold diagnostics do not alter no-exchange cold kernel");}
    for(uint64_t count:control.audit.swap_attempts)check(count==0,"disabled exchanges never borrow a hot state");
    auto injected=nodes;auto calls=std::make_shared<unsigned>(0);auto fail=std::make_shared<bool>(true);
    for(auto& n:injected){const auto original=n.output;n.output=[original,calls,fail](const auto& z,auto& output){if(++*calls==3&&*fail)return false;return original(z,output);};}
    cl::TemperedJointLadder transaction(injected,beta),clean(nodes,beta);check(transaction.start(20261018,0)&&clean.start(20261018,0),"whole-ladder rollback setup");
    std::vector<std::vector<double>> before;for(const auto& r:transaction.replicas())before.push_back(r.innovations());cl::JointMarginalRecord output;output.sample.mean[0]=42;
    check(!transaction.scan(true,256,output)&&transaction.audit.scans==0&&transaction.audit.failures==1&&output.sample.mean[0]==42,"late hot failure publishes no partial cold sample or exchanges");
    for(size_t r=0;r<before.size();++r)check(transaction.replicas()[r].innovations()==before[r],"every earlier successful replica rolled back");
    *fail=false;*calls=0;cl::JointMarginalRecord wanted;
    check(transaction.scan(true,256,output)&&clean.scan(true,256,wanted)&&output.sample.mean==wanted.sample.mean&&output.sample.node==wanted.sample.node&&output.sample.labels==wanted.sample.labels&&transaction.walkers()==clean.walkers(),"explicit retry after injected failure has identical state and all RNG roles");
    for(size_t r=0;r<before.size();++r)check(transaction.replicas()[r].innovations()==clean.replicas()[r].innovations(),"entire ladder state, not just cold output, restored");
    check(!cl::JointMarginalChain(nodes,NAN).start(0,{0,0,0}),"nonfinite temperature rejects");
    auto invalid_nodes=nodes;invalid_nodes[0].problem.dimension=513;cl::TemperedJointLadder invalid_model(invalid_nodes,beta);
    check(!invalid_model.start(20261018,0),"invalid original-coordinate dimension rejects before allocating replica states");
    cl::TemperedJointLadder reference_model({cl::referenceJointMarginalNode(tinyNodes()[0],tiny_ids,0)},beta);
    check(!reference_model.start(20261018,0),"temperature-dependent reference coordinate maps cannot enter original-coordinate swaps");
    std::cout<<json{{"case","temperature_bridge_contracts"},{"checks",checks},{"round_trips",round_trips},{"oracle_mean",expected.mean},{"sample_mean",{p.mean[0],p.mean[7],p.mean[13]}},{"confidence_qualified",false}}.dump()<<'\n';
}
void collapsedTemperatureContracts() {
    const auto expected=oracle(2048),coarse=oracle(1024);const std::vector<double> beta{1,.5,.25,.125,.0625,.03125,.015625,0};
    for(size_t i=0;i<3;++i)close(expected.mean[i],coarse.mean[i],1e-10,"collapsed bridge independent quadrature refinement");
    bool wrong_prior_detected=false,wrong_hot_labels_detected=false;
    struct Point {double prior,logz;};std::vector<Point> lattice;
    for(unsigned n=0;n<2;++n)for(double u:{-.6,.2,1.})for(unsigned mask=0;mask<4;++mask) {
        const double logz=branch(n,u,mask).log_likelihood;
        cl::CollapsedTemperatureCell cell(tinyNodes(),tiny_ids,.5);check(cell.start(n,{u},mask),"collapsed lattice starts with every original label history");
        close(cell.logEvidence(),logz,1e-11,"exact collapsed evidence matches independent scalar integration");
        double lightweight=42;check(cl::collapsedTemperatureEvidence(cell.state().point,faults(),mask,lightweight)&&lightweight==cell.logEvidence(),"candidate-only evidence matches full precision bit-exactly");
        lattice.push_back({std::log(n?.6:.4)-.5*u*u+cl::blockLabelPrior(mask,2,faults()),logz});
    }
    for(double a:{1.,.5,.1})for(double b:{.5,.1,0.})for(const auto& x:lattice)for(const auto& y:lattice) {
        double ratio=0;check(cl::temperatureSwapLogRatio(a,b,x.logz,y.logz,ratio),"collapsed full-state swap ratio finite");
        const double before=x.prior+a*x.logz+y.prior+b*y.logz,after=y.prior+a*y.logz+x.prior+b*x.logz;
        close(ratio,after-before,1e-12,"collapsed swap from independent joint densities including fault priors");
        close(before+std::min(0.,ratio),after+std::min(0.,-ratio),1e-12,"collapsed exchange detailed balance");
        wrong_prior_detected=wrong_prior_detected||std::abs(ratio-(a-b)*(y.logz+y.prior-x.logz-x.prior))>.1;
    }
    for(double u:{-.6,.2,1.}) {
        const double delta=branch(0,u,1).log_likelihood-branch(0,u,0).log_likelihood;
        const double prior=std::log(.25/.75);
        wrong_hot_labels_detected=wrong_hot_labels_detected||std::abs(prior-(prior+delta))>.1;
    }
    check(wrong_prior_detected&&wrong_hot_labels_detected,"heated-prior and untempered-hot-label negative controls detectable");
    {double sentinel=42;auto malformed=tinyPoint(0,{0}).point;malformed.joint_covariance=cl::TrajectorySquare(1);check(!cl::collapsedTemperatureEvidence(malformed,faults(),0,sentinel)&&sentinel==42,"malformed lightweight evidence fails transactionally before matrix indexing");}
    auto changed=tinyNodes();
    for(size_t n=0;n<changed.size();++n)changed[n].build=[n](const auto& u){auto p=tinyPoint(n,u);for(auto& f:p.point.packets)f.observed={3,-2};return p;};
    cl::CollapsedTemperatureCell prior(tinyNodes(),tiny_ids,0),other(changed,tiny_ids,0);
    check(prior.start(0,{0},0)&&other.start(0,{0},0),"beta-zero changed-data comparison starts");sc::Random ra{70141},rb=ra;
    for(unsigned i=0;i<256;++i)check(prior.scan(ra,.8,true,2)&&other.scan(rb,.8,true,2)&&prior.state().input==other.state().input&&prior.state().node==other.state().node&&prior.state().precision.mask==other.state().precision.mask&&ra.state==rb.state&&std::abs(prior.state().input[0])<=4,"beta-zero removes evidence from every kernel, not priors or original domain");
    std::vector<std::vector<cl::BlockRecord>> records(4);uint64_t trips=0;
    for(unsigned c=0;c<4;++c) {
        cl::CollapsedTemperatureLadder ladder(tinyNodes(),tiny_ids,beta);check(ladder.start(70143,c),"independent collapsed oracle ladder starts");
        for(unsigned i=0;i<1024+8192;++i){cl::BlockRecord record;check(ladder.scan(.8,i%8==0,2,record),"collapsed complete scan");check(record.covariance[0][0]>0,"cold summaries retain exact within-motion variance");if(i>=1024)records[c].push_back(record);}
        for(auto count:ladder.audit.walker_round_trips)trips+=count;
    }
    const auto p=cl::summarizeBlocks(std::move(records),2,2);check(p.computed&&trips>0,"cold collapsed summary and complete round trips available");constexpr std::array<size_t,3> axes{0,7,13};
    for(size_t i=0;i<3;++i){close(p.mean[axes[i]],expected.mean[i],6*p.mean_diagnostics[axes[i]].batch_mc_se+1e-9,"collapsed cold mean independent oracle");for(size_t j=0;j<3;++j)close(p.covariance[axes[i]][axes[j]],expected.covariance[i][j],6*p.covariance_diagnostics[axes[i]][axes[j]].batch_mc_se+1e-9,"collapsed cold full covariance independent oracle");}
    for(size_t i=0;i<2;++i){close(p.node_probability[i],expected.nodes[i],6*p.node_diagnostics[i].batch_mc_se+1e-9,"collapsed node occupancy independent oracle");close(p.label_probability[i],expected.labels[i],6*p.label_diagnostics[i].batch_mc_se+1e-9,"collapsed revisable mask occupancy independent oracle");}
    close(p.cdf(0,0),expected.cdf[0],6*p.cdfDiagnostic(0,0).batch_mc_se+1e-9,"collapsed motion Gaussian CDF independent oracle");close(p.cdf(7,0),expected.cdf[1],6*p.cdfDiagnostic(7,0).batch_mc_se+1e-9,"collapsed input CDF independent oracle");
    // Interior-beta normalization oracle as well as cold and prior endpoints:
    // catches beta^2, missing determinant powers, or unheated label updates.
    const auto hot_expected=oracle(2048,.5);std::vector<std::vector<cl::BlockRecord>> hot_records(4);
    for(unsigned c=0;c<4;++c) {
        cl::CollapsedTemperatureCell hot(tinyNodes(),tiny_ids,.5);check(hot.start(c%2,{0},c%4),"interior-beta oracle starts all four mask histories");sc::Random random{70167+c};
        for(unsigned i=0;i<1024+8192;++i){check(hot.scan(random,.8,true,2),"interior-beta local scan");if(i>=1024){cl::BlockRecord r;r.mean=hot.state().point.baseline;r.node=hot.state().node;r.labels=hot.state().precision.mask;hot_records[c].push_back(r);}}
        cl::BlockRecord invalid_record;invalid_record.mean[0]=42;check(!hot.coldRecord(invalid_record)&&invalid_record.mean[0]==42,"hot conditionals never publish as cold posterior records");
    }
    const auto hot=cl::summarizeBlocks(std::move(hot_records),2,2);check(hot.computed,"interior-beta diagnostic summary computed separately");
    close(hot.mean[7],hot_expected.mean[1],6*hot.mean_diagnostics[7].batch_mc_se+1e-9,"interior-beta input mean independent normalized quadrature");
    close(hot.covariance[7][7],hot_expected.covariance[1][1],6*hot.covariance_diagnostics[7][7].batch_mc_se+1e-9,"interior-beta input variance independent quadrature");
    for(size_t i=0;i<2;++i){close(hot.label_probability[i],hot_expected.labels[i],6*hot.label_diagnostics[i].batch_mc_se+1e-9,"interior-beta label prior stays unheated");close(hot.node_probability[i],hot_expected.nodes[i],6*hot.node_diagnostics[i].batch_mc_se+1e-9,"interior-beta node prior stays unheated");}
    cl::CollapsedTemperatureLadder ordered(tinyNodes(),tiny_ids,beta),reordered(tinyNodes(false,true),tiny_ids,beta);
    check(ordered.start(70147,0)&&reordered.start(70147,0),"canonical IDs above 2^53 start");
    for(unsigned i=0;i<64;++i){cl::BlockRecord a,b;check(ordered.scan(.8,true,2,a)&&reordered.scan(.8,true,2,b)&&a.mean==b.mean&&a.covariance==b.covariance&&a.labels==b.labels&&a.node==b.node&&ordered.walkers()==reordered.walkers(),"canonical packet storage permutation preserves exact entire ladder trace");}
    for(double probability:{0.,1.}) {
        auto nodes=tinyNodes();for(auto& n:nodes)n.faults.probability=probability;
        cl::CollapsedTemperatureLadder fixed(nodes,tiny_ids,beta);check(fixed.start(70151,0),"zero/one original fault priors start without impossible masks");
        for(unsigned i=0;i<32;++i){cl::BlockRecord r;check(fixed.scan(.8,true,2,r)&&r.labels==(probability==0?0:3),"zero-prior histories never resurrect at hot replicas");}
    }
    cl::CollapsedTemperatureLadder missing(tinyNodes(true),{},beta);check(missing.start(70153,0),"all exogenous missing packets supported");
    for(unsigned i=0;i<32;++i){cl::BlockRecord r;check(missing.scan(.8,true,4,r)&&r.mean[0]==0&&r.covariance[0][0]==1&&r.labels==0,"missing evidence retains original motion variance and empty labels");}
    auto fail=std::make_shared<bool>(false);auto calls=std::make_shared<unsigned>(0);auto injected=tinyNodes();
    for(auto& n:injected){const auto build=n.build;n.build=[build,fail,calls](const auto& u){auto p=build(u);if(*fail&&++*calls==3)p.status=cl::BlockPointStatus::Invalid;return p;};}
    cl::CollapsedTemperatureLadder broken(injected,tiny_ids,beta),clean(tinyNodes(),tiny_ids,beta);
    check(broken.start(70157,0)&&clean.start(70157,0),"collapsed transactional injection starts");*fail=true;
    cl::BlockRecord record;record.mean[0]=42;
    check(!broken.scan(.8,false,2,record)&&record.mean[0]==42&&broken.audit.scans==0&&broken.audit.failures==1,"late hot failure publishes no partial record");
    for(size_t r=0;r<beta.size();++r)check(broken.replicas()[r].state().input==clean.replicas()[r].state().input&&broken.replicas()[r].state().precision.mask==clean.replicas()[r].state().precision.mask&&broken.replicas()[r].state().node==clean.replicas()[r].state().node,"all earlier hot states roll back");
    *fail=false;cl::BlockRecord wanted;
    check(broken.scan(.8,false,2,record)&&clean.scan(.8,false,2,wanted)&&record.mean==wanted.mean&&record.covariance==wanted.covariance&&record.labels==wanted.labels&&record.node==wanted.node&&broken.walkers()==clean.walkers(),"post-injection explicit retry reproduces all committed RNG/state roles");
    for(size_t r=0;r<beta.size();++r)check(broken.replicas()[r].state().input==clean.replicas()[r].state().input&&broken.replicas()[r].state().precision.mask==clean.replicas()[r].state().precision.mask&&broken.replicas()[r].state().node==clean.replicas()[r].state().node&&broken.replicas()[r].logEvidence()==clean.replicas()[r].logEvidence(),"post-injection retry restores every hot state and cached evidence");
    cl::CollapsedTemperatureLadder off(tinyNodes(),tiny_ids,beta,false);cl::CollapsedTemperatureCell alone(tinyNodes(),tiny_ids,1);
    check(off.start(70159,0)&&alone.start(0,{0},0),"paired no-exchange cold setup");sc::Random local{cl::temperatureRoleSeed(70159,0,0)};
    for(unsigned i=0;i<32;++i){cl::BlockRecord a,b;check(off.scan(.8,true,2,a)&&alone.scan(local,.8,true,2)&&alone.coldRecord(b)&&a.mean==b.mean&&a.covariance==b.covariance&&a.labels==b.labels&&a.node==b.node,"disabled hot exchanges leave independent cold kernel bit-identical");}
    auto invalid=tinyNodes();invalid[0].build=[](const auto& u){auto p=tinyPoint(0,u);p.point.log_input_density_correction=.1;return p;};
    check(!cl::CollapsedTemperatureCell(invalid,tiny_ids,1).start(0,{0},0),"transported input densities cannot enter original-prior bridge");
    invalid=tinyNodes();invalid[0].build=[](const auto& u){auto p=tinyPoint(0,u);p.point.packets[1].sequence=p.point.packets[0].sequence;return p;};
    check(!cl::CollapsedTemperatureCell(invalid,tiny_ids,1).start(0,{0},0),"duplicate IDs reject before conditioning");
    invalid=tinyNodes();invalid[0].build=[](const auto& u){auto p=tinyPoint(0,u);++p.point.packets[1].sequence;return p;};
    check(!cl::CollapsedTemperatureCell(invalid,tiny_ids,1).start(0,{0},0),"stale/unknown IDs cannot silently change label identity");
    check(!cl::CollapsedTemperatureCell(tinyNodes(),tiny_ids,NAN).start(0,{0},0),"nonfinite collapsed beta rejects");
    auto wide=tinyPoint(0,{0},true).point;std::vector<uint64_t> wide_ids;
    for(unsigned i=0;i<64;++i){cl::CollapsedMotionPoint::Packet packet;packet.sequence=9007199254741101ULL+i;packet.h={std::vector<double>{0},std::vector<double>{0}};packet.camera={{{.04,0},{0,.04}}};wide.packets.push_back(packet);wide_ids.push_back(packet.sequence);}
    fillJoint(wide);cl::BlockNode wide_node{1,0,faults(),[wide](const auto& u){cl::BlockPoint p;if(u.empty()){p.status=cl::BlockPointStatus::Valid;p.point=wide;}return p;}};
    cl::CollapsedTemperatureCell full_width({wide_node},wide_ids,1);check(full_width.start(0,{},uint64_t(1)<<63),"full-width collapsed labels preserve bit 63");sc::Random wide_random{70163};
    for(unsigned i=0;i<64;++i)check(full_width.scan(wide_random,.8,true,1),"collapsed canonical singleton schedule wraps bit 63 without shift overflow");
    check(full_width.coldRecord(record),"full-width cold Gaussian record remains finite");
    // Domain factorization audit on the actual model, including nonzero initial
    // motion/input cross-covariance. Null motion changes neither corrected input
    // envelope nor heading; beam z/range depend on input roll/pitch, not XY.
    const auto fixture=sc::generate(4,990901,sc::Profile::StochasticDrift);sc::Random motion_rng{70161};unsigned outside=0;
    for(bool correlated:{false,true})for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior) {
        auto s=settings();if(correlated)for(size_t i=0;i<4;++i)for(size_t j=0;j<6;++j)s.initial_motion_input_cross[i][j]=.25*sc::loading()[i][0]*sc::continuousLoading()[j][0];
        cl::LatentTrajectory model(s,scenario,node,sc::nominal(0));
        for(unsigned end=2;end<=4;end+=2){check(model.declare(sc::plan(end)),"factorization capture declared");for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"factorization original prediction");for(unsigned i=end-1;i<=end;++i)check(model.update(fixture.records[i-1],sc::time(end)),"factorization original raw admission");}
        const cl::CollapsedMotionModel collapsed(model);check(collapsed.valid(),"original orthogonal motion split valid");
        for(double scale:{0.,.1,100.}) {
            std::vector<double> u(collapsed.inputDimension(),scale),full;check(collapsed.expand(u,full),"factorization original input expansion");
            const auto point=collapsed.point(u,false),column_point=collapsed.point(u,false,true);cl::LatentTrajectory::Evaluation base;
            check(point.valid==column_point.valid&&point.reason==column_point.reason,"column Gram preserves full domain decision");
            if(point.valid)check(point.joint_covariance.values==column_point.joint_covariance.values&&point.joint_mean==column_point.joint_mean,"column Gram keeps every original dot product bit-exact without reassociation");
            if(point.valid)for(uint64_t mask:{0ULL,5ULL,15ULL}){cl::MotionPrecision precision;double log=42;check(precision.rebuild(point,model.faultModel(),mask)&&cl::collapsedTemperatureEvidence(column_point,model.faultModel(),mask,log)&&log==precision.log_likelihood,"actual-model evidence-only factors preserve full-precision log density bit-exactly");}
            const bool valid=model.evaluate(full,base,false);check(point.valid==valid,"collapsed and full models agree on input-only domain");outside+=!valid;
            for(unsigned draw=0;draw<8;++draw) {
                auto z=full;std::vector<double> m(collapsed.motionDimension());
                for(size_t k=0;k<m.size();++k){m[k]=10*motion_rng.normal();for(size_t j=0;j<z.size();++j)z[j]+=collapsed.split().motion[k][j]*m[k];}
                cl::LatentTrajectory::Evaluation value;check(model.evaluate(z,value,false)==valid,"motion innovations do not change original physical domain");
                if(!valid)continue;
                for(size_t frame=0;frame<value.path.size();++frame)for(size_t axis=4;axis<11;++axis)close(value.path[frame][axis],base.path[frame][axis],1e-12,"heading and all corrected inputs are motion-independent");
                for(size_t i=0;i<point.packets.size();++i)for(size_t a=0;a<2;++a){double predicted=point.packets[i].offset[a];for(size_t k=0;k<m.size();++k)predicted+=point.packets[i].h[a][k]*m[k];close(value.predicted[i][a],predicted,1e-10,"original projection affine in all integrated Gaussian motion coordinates");}
            }
        }
    }
    check(outside>0,"domain audit includes rejected input states, not only safe origin");
    std::cout<<json{{"case","collapsed_evidence_temperature_contracts"},{"checks",checks},{"round_trips",trips},{"oracle_mean",expected.mean},{"sample_mean",{p.mean[0],p.mean[7],p.mean[13]}},{"confidence_qualified",false}}.dump()<<'\n';
}
void collapsedBlockContracts() {
    auto p=tinyPoint(0,{.3}).point;
    for(size_t i=2;i<4;++i){auto packet=p.packets[i-2];packet.sequence=100+i;packet.observed[0]+=.1*i;packet.h[0][0]*=.7;p.packets.push_back(packet);}
    std::vector<uint64_t> ids;for(auto& packet:p.packets)packet.sequence=100+ids.size(),ids.push_back(packet.sequence);fillJoint(p);
    for(double beta:{0.,.25,1.}) {
        std::array<double,16> log,prob;double normalizer=-INFINITY;
        for(uint64_t b=0;b<16;++b){cl::MotionPrecision state;check(state.rebuild(p,faults(),b),"four-label full dense evidence oracle");log[b]=cl::blockLabelPrior(b,4,faults())+beta*state.log_likelihood;normalizer=cl::LatentTrajectory::logAdd(normalizer,log[b]);}
        for(size_t b=0;b<16;++b)prob[b]=std::exp(log[b]-normalizer);
        for(uint64_t mask=0;mask<16;++mask) {
            cl::MotionPrecision state;check(state.rebuild(p,faults(),mask),"four-label current precision");const auto block=cl::inspectFaultBlock(state,p,faults(),{0,1,2,3});check(block.valid&&block.masks.size()==16,"all sixteen block assignments enumerated");
            double total=-INFINITY;std::array<double,16> weights;for(size_t b=0;b<16;++b){weights[b]=cl::blockLabelPrior(block.masks[b],4,faults())+beta*block.likelihood_ratio[b];total=cl::LatentTrajectory::logAdd(total,weights[b]);}
            for(size_t b=0;b<16;++b){const double transition=std::exp(weights[b]-total);close(transition,prob[b],1e-10,"block heatbath equals complete dense target");close(prob[mask]*transition,prob[b]*prob[mask],1e-10,"finite lattice detailed balance for every mask pair");}
        }
        cl::BlockNode constant{1,0,faults(),[p](const auto& u){cl::BlockPoint out;if(u.empty()){out.status=cl::BlockPointStatus::Valid;out.point=p;}return out;}};
        cl::CollapsedTemperatureCell cell({constant},ids,beta);check(cell.start(0,{},0),"constant-context block chain starts");sc::Random random{192017+uint64_t(beta*100)};std::array<uint64_t,16> counts{};
        constexpr unsigned draws=32768;
        for(unsigned i=0;i<draws;++i){check(cell.scan(random,.8,false,4,4),"actual block kernel scan");++counts[cell.state().precision.mask];}
        for(size_t b=0;b<16;++b)close(double(counts[b])/draws,prob[b],7*std::sqrt(prob[b]*(1-prob[b])/draws)+1./draws,"actual kernel frequencies match exact independent heatbath law");
        check(cell.audit.label_block_attempts==draws&&cell.audit.label_block_candidates==16*draws,"all joint candidate work counted");
    }
    const auto beta=cl::defaultTemperatureLadder();
    cl::CollapsedTemperatureLadder a(tinyNodes(),tiny_ids,beta,true,4),b(tinyNodes(false,true),tiny_ids,beta,true,4);
    check(a.start(192023,0)&&b.start(192023,0),"joint block canonical permutation setup");
    for(unsigned i=0;i<64;++i){cl::BlockRecord x,y;check(a.scan(.8,i%8==0,4,x)&&b.scan(.8,i%8==0,4,y)&&x.mean==y.mean&&x.covariance==y.covariance&&x.labels==y.labels&&x.node==y.node&&a.walkers()==b.walkers(),"joint block entire ladder is packet-order invariant");}
    for(double probability:{0.,1.}){auto nodes=tinyNodes();for(auto& n:nodes)n.faults.probability=probability;cl::CollapsedTemperatureLadder fixed(nodes,tiny_ids,beta,true,4);check(fixed.start(192029,0),"fixed prior block starts");for(unsigned i=0;i<32;++i){cl::BlockRecord r;check(fixed.scan(.8,true,4,r)&&r.labels==(probability?3:0),"zero-mass masks never resurrect in joint heatbath");}}
    cl::CollapsedTemperatureLadder missing(tinyNodes(true),{},beta,true,4);check(missing.start(192031,0),"missing block starts");for(unsigned i=0;i<32;++i){cl::BlockRecord r;check(missing.scan(.8,true,4,r)&&r.labels==0&&r.covariance[0][0]==1,"empty block has unit evidence and original motion variance");}
    auto wide=tinyPoint(0,{0},true).point;std::vector<uint64_t> wide_ids;
    for(size_t i=0;i<64;++i){cl::CollapsedMotionPoint::Packet packet;packet.sequence=100+i;packet.h={std::vector<double>{0},std::vector<double>{0}};packet.camera=faults().covariance;wide.packets.push_back(packet);wide_ids.push_back(packet.sequence);}fillJoint(wide);
    cl::BlockNode wide_node{1,0,faults(),[wide](const auto& u){cl::BlockPoint out;if(u.empty()){out.status=cl::BlockPointStatus::Valid;out.point=wide;}return out;}};
    cl::CollapsedTemperatureCell full({wide_node},wide_ids,1);check(full.start(0,{},uint64_t(1)<<63),"joint bit63 starts");sc::Random r{192037};
    for(unsigned i=0;i<32;++i)check(full.scan(r,.8,false,4,4),"full-width joint schedule reaches and wraps bit63");
    check(full.audit.label_attempts==128&&full.audit.label_block_candidates==512,"full-width block schedule counts exact work");
    auto fail=std::make_shared<bool>(false);auto calls=std::make_shared<unsigned>(0);auto injected=tinyNodes();for(auto& n:injected){const auto build=n.build;n.build=[build,fail,calls](const auto& u){auto out=build(u);if(*fail&&++*calls==3)out.status=cl::BlockPointStatus::Invalid;return out;};}
    cl::CollapsedTemperatureLadder broken(injected,tiny_ids,beta,true,4),clean(tinyNodes(),tiny_ids,beta,true,4);check(broken.start(192041,0)&&clean.start(192041,0),"joint transactional setup");*fail=true;cl::BlockRecord record;record.mean[0]=42;
    check(!broken.scan(.8,false,4,record)&&record.mean[0]==42&&broken.audit.scans==0,"late joint hot failure publishes no partial state");*fail=false;cl::BlockRecord expected;
    check(broken.scan(.8,false,4,record)&&clean.scan(.8,false,4,expected)&&record.mean==expected.mean&&record.covariance==expected.covariance&&record.labels==expected.labels&&broken.walkers()==clean.walkers(),"failed joint scan rolls back every state/RNG role");
    for(size_t site=0;site<beta.size();++site)check(broken.replicas()[site].state().input==clean.replicas()[site].state().input&&broken.replicas()[site].state().precision.mask==clean.replicas()[site].state().precision.mask&&broken.replicas()[site].logEvidence()==clean.replicas()[site].logEvidence(),"joint rollback preserves all hot states/evidence");
    cl::CollapsedTemperatureLadder invalid(tinyNodes(),tiny_ids,beta,true,2);check(!invalid.start(192043,0),"unsupported joint width fails explicitly");
    for(bool missing_data:{false,true}) {
        const auto fixture=sc::generate(64,990902,missing_data?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);const auto scenario=sc::prior().front();
        cl::LatentTrajectory model(settings(),scenario,scenario.conditional_prior.front(),sc::nominal(0));
        for(unsigned end=2;end<=64;end+=2){check(model.declare(sc::plan(end)),"long block capture plan");for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"long block prediction");for(unsigned i:{end,end-1})check(model.update(fixture.records[i-1],sc::time(end)),"long block original evidence");}
        const auto original=cl::originalBlockNode(model,1,true);auto point=original.build(std::vector<double>(original.input_dimension));std::vector<uint64_t> packet_ids;for(const auto& packet:point.point.packets)packet_ids.push_back(packet.sequence);
        check(point.status==cl::BlockPointStatus::Valid&&cl::canonicalBlockPoint(point.point,packet_ids),"actual 64-frame block point valid");
        cl::MotionPrecision precision;check(precision.rebuild(point.point,original.faults,0,true),"long block original precision");const auto indices=cl::canonicalFaultBlocks(point.point,4,0).back();
        const auto block=cl::inspectFaultBlock(precision,point.point,original.faults,indices);check(block.valid,"long four-label conditional valid");
        for(double power:{0.,.25,1.}) {
            std::vector<double> mass;check(cl::faultBlockMasses(block,original.faults,power,mass),"long local-prior block normalization");
            std::vector<double> logs(block.masks.size());double maximum=-INFINITY;
            for(size_t b=0;b<logs.size();++b){cl::BlockMotionConditional dense;check(dense.prepare(point.point,block.masks[b],original.faults),"long independent original-H dense candidate");logs[b]=cl::blockLabelPrior(block.masks[b],packet_ids.size(),original.faults)+power*dense.log_likelihood;maximum=std::max(maximum,logs[b]);}
            double total=0;for(double& x:logs){x=std::exp(x-maximum);total+=x;}
            for(size_t b=0;b<logs.size();++b)close(mass[b],logs[b]/total,1e-8,"64-frame four-label normalized probabilities agree with independent original-H oracle");
        }
    }
    std::cout<<json{{"case","collapsed_joint_fault_block_contracts"},{"checks",checks},{"mixing_qualified",false}}.dump()<<'\n';
}
void contextMoveContracts() {
    // Independent finite-grid target and independence-prior input proposal.
    // The marginal joint transition is reversible; the matched composition
    // need only preserve stationarity. A stale-label version must NOT do so.
    double stale_error=0;
    for(unsigned node=0;node<2;++node)for(double beta:{0.,.25,1.}) {
        const std::array<double,3> u{-.7,.1,1.2};std::array<double,3> prior{},sum{};std::array<std::array<double,4>,3> likelihood{},conditional{},target{};
        double norm_prior=0,norm_target=0;
        for(size_t i=0;i<3;++i){prior[i]=std::exp(-.5*u[i]*u[i]);norm_prior+=prior[i];for(size_t b=0;b<4;++b){likelihood[i][b]=std::exp(beta*branch(node,u[i],unsigned(b)).log_likelihood);conditional[i][b]=std::pow(.25,std::popcount(unsigned(b)))*std::pow(.75,2-std::popcount(unsigned(b)))*likelihood[i][b];sum[i]+=conditional[i][b];}}
        for(size_t i=0;i<3;++i){prior[i]/=norm_prior;for(size_t b=0;b<4;++b){target[i][b]=prior[i]*conditional[i][b];norm_target+=target[i][b];conditional[i][b]/=sum[i];}}
        for(auto& row:target)for(double& x:row)x/=norm_target;
        for(size_t i=0;i<3;++i)for(uint64_t b=0;b<4;++b) {
            auto point=tinyPoint(node,{u[i]}).point;cl::MotionPrecision precision;check(precision.rebuild(point,faults(),b,true),"joint context anchor precision");
            const auto block=cl::inspectFaultBlock(precision,point,faults(),{0,1});std::vector<double> weights;double relative=42;
            check(cl::faultBlockMasses(block,faults(),beta,weights,&relative),"joint context complete block normalizer");
            close(beta*precision.log_likelihood+relative,std::log(sum[i]),1e-10,"independent scalar original-motion block sum");
            for(size_t c=0;c<4;++c)close(weights[c],conditional[i][c],1e-10,"joint context conditional probability independent oracle");
        }
        for(auto mode:{cl::CollapsedContextMove::FixedControl,cl::CollapsedContextMove::MarginalBlock}) {
            std::array<std::array<double,12>,12> transition{};std::array<double,12> stationary{};
            for(size_t i=0;i<3;++i)for(size_t b=0;b<4;++b) {
                std::array<double,3> move{};double off=0;
                for(size_t j=0;j<3;++j)if(i!=j){const double ratio=mode==cl::CollapsedContextMove::MarginalBlock?sum[j]/sum[i]:likelihood[j][b]/likelihood[i][b];move[j]=prior[j]*std::min(1.,ratio);off+=move[j];}
                move[i]=1-off;
                for(size_t j=0;j<3;++j)for(size_t c=0;c<4;++c)transition[4*i+b][4*j+c]=move[j]*conditional[j][c];
                double rowsum=0;for(double x:transition[4*i+b])rowsum+=x;close(rowsum,1,1e-12,"joint context finite transition normalized");
            }
            for(size_t i=0;i<12;++i)for(size_t j=0;j<12;++j){stationary[j]+=target[i/4][i%4]*transition[i][j];if(mode==cl::CollapsedContextMove::MarginalBlock)close(target[i/4][i%4]*transition[i][j],target[j/4][j%4]*transition[j][i],1e-12,"joint marginal input plus fresh labels detailed balance");}
            for(size_t i=0;i<12;++i)close(stationary[i],target[i/4][i%4],1e-12,"matched control and marginal transitions preserve complete joint target");
        }
        std::array<std::array<double,4>,3> stale{};
        for(size_t i=0;i<3;++i)for(size_t b=0;b<4;++b){double off=0;for(size_t j=0;j<3;++j)if(i!=j){const double mass=prior[j]*std::min(1.,sum[j]/sum[i]);stale[j][b]+=target[i][b]*mass;off+=mass;}stale[i][b]+=target[i][b]*(1-off);}
        for(size_t i=0;i<3;++i)for(size_t b=0;b<4;++b)stale_error=std::max(stale_error,std::abs(stale[i][b]-target[i][b]));
    }
    check(stale_error>1e-4,"carrying stale block labels after marginal input MH violates the joint law");
    double sentinel=42;check(!cl::collapsedContextLogRatio(cl::CollapsedContextMove::None,1,0,1,0,0,sentinel)&&sentinel==42,"unspecified context ratio rejected transactionally");
    check(!cl::collapsedContextLogRatio(cl::CollapsedContextMove::MarginalBlock,1,0,NAN,0,0,sentinel)&&sentinel==42,"nonfinite context target rejected transactionally");
    const auto expected=oracle(8192);const std::vector<double> beta{1,.5,.125,0};
    for(auto mode:{cl::CollapsedContextMove::FixedControl,cl::CollapsedContextMove::MarginalBlock}) {
        std::vector<std::vector<cl::BlockRecord>> records(4);
        for(unsigned c=0;c<4;++c){cl::CollapsedTemperatureLadder ladder(tinyNodes(),tiny_ids,beta,true,4,mode);check(ladder.start(192113+uint64_t(mode)*101,c),"continuous joint context ladder starts");
            for(unsigned i=0;i<2048+8192;++i){cl::BlockRecord r;check(ladder.scan(.8,i%8==0,4,r),"continuous joint context complete invariant scan");if(i>=2048)records[c].push_back(r);}
            for(size_t site=0;site<beta.size();++site){const auto& a=ladder.replicas()[site].audit;check(a.context_attempts==(site==0?10240:0)&&a.context_refreshes==(site==0?10240:0),"context update is cold-only with every rejected input followed by refresh");}
        }
        const auto p=cl::summarizeBlocks(std::move(records),2,2);check(p.computed,"continuous joint context posterior complete");const std::array<size_t,3> at{0,7,13};
        for(size_t i=0;i<3;++i){close(p.mean[at[i]],expected.mean[i],6*p.mean_diagnostics[at[i]].batch_mc_se+1e-9,"joint context independent continuous mean oracle");for(size_t j=0;j<3;++j)close(p.covariance[at[i]][at[j]],expected.covariance[i][j],6*p.covariance_diagnostics[at[i]][at[j]].batch_mc_se+1e-9,"joint context independent continuous covariance oracle");}
        for(size_t b=0;b<2;++b){close(p.label_probability[b],expected.labels[b],6*p.label_diagnostics[b].batch_mc_se+1e-9,"joint context original fault-history marginal oracle");close(p.node_probability[b],expected.nodes[b],6*p.node_diagnostics[b].batch_mc_se+1e-9,"joint context original node marginal oracle");}
        close(p.cdf(0,0),expected.cdf[0],6*p.cdfDiagnostic(0,0).batch_mc_se+1e-9,"joint context independent motion CDF oracle");close(p.cdf(7,0),expected.cdf[1],6*p.cdfDiagnostic(7,0).batch_mc_se+1e-9,"joint context independent input CDF oracle");
        cl::CollapsedTemperatureLadder canonical(tinyNodes(),tiny_ids,beta,true,4,mode),permuted(tinyNodes(false,true),tiny_ids,beta,true,4,mode);
        check(canonical.start(192119,0)&&permuted.start(192119,0),"context canonical packet setup");
        for(unsigned i=0;i<64;++i){cl::BlockRecord a,b;check(canonical.scan(.8,true,4,a)&&permuted.scan(.8,true,4,b)&&a.mean==b.mean&&a.covariance==b.covariance&&a.labels==b.labels&&a.node==b.node&&canonical.walkers()==permuted.walkers(),"context full-ladder packet permutation identity");}
        auto outside=std::make_shared<bool>(false);auto nodes=tinyNodes();for(auto& n:nodes){const auto build=n.build;n.build=[outside,build](const auto& u){auto p=build(u);if(*outside)p.status=cl::BlockPointStatus::OutsideDomain;return p;};}
        cl::CollapsedTemperatureLadder domain(nodes,tiny_ids,beta,false,4,mode);check(domain.start(192127,0),"context domain-rejection setup");const auto before=domain.replicas()[0].state().input;*outside=true;cl::BlockRecord record;
        check(domain.scan(.8,false,4,record)&&domain.replicas()[0].state().input==before&&domain.replicas()[0].audit.context_domain_rejections==1&&domain.replicas()[0].audit.context_refreshes==1,"outside-domain input is rejected but selected-old-input labels refresh");
        for(double probability:{0.,1.}){auto fixed_nodes=tinyNodes();for(auto& n:fixed_nodes)n.faults.probability=probability;cl::CollapsedTemperatureLadder fixed(fixed_nodes,tiny_ids,beta,true,4,mode);check(fixed.start(192131,0),"context fixed-prior setup");for(unsigned i=0;i<32;++i)check(fixed.scan(.8,true,4,record)&&record.labels==(probability?3:0),"context deterministic priors preserve exact support");}
        cl::CollapsedTemperatureLadder missing(tinyNodes(true),{},beta,true,4,mode);check(missing.start(192137,0),"context all missing setup");for(unsigned i=0;i<32;++i)check(missing.scan(.8,true,4,record)&&record.labels==0&&record.covariance[0][0]==1&&missing.replicas()[0].audit.context_refreshes==0,"no synthetic block labels for missing evidence");
        auto fail=std::make_shared<bool>(false);auto calls=std::make_shared<unsigned>(0);auto injected=tinyNodes();for(auto& n:injected){const auto build=n.build;n.build=[build,fail,calls](const auto& u){auto p=build(u);if(*fail&&++*calls==3)p.status=cl::BlockPointStatus::Invalid;return p;};}
        cl::CollapsedTemperatureLadder broken(injected,tiny_ids,beta,true,4,mode),clean(tinyNodes(),tiny_ids,beta,true,4,mode);check(broken.start(192139,0)&&clean.start(192139,0),"context staged failure setup");*fail=true;record.mean[0]=42;
        check(!broken.scan(.8,false,4,record)&&record.mean[0]==42&&broken.audit.scans==0,"late hot failure after cold context update publishes no partial record");*fail=false;cl::BlockRecord wanted;
        check(broken.scan(.8,false,4,record)&&clean.scan(.8,false,4,wanted)&&record.mean==wanted.mean&&record.covariance==wanted.covariance&&record.labels==wanted.labels&&broken.walkers()==clean.walkers(),"context explicit retry restores every RNG role");
        for(size_t site=0;site<beta.size();++site)check(broken.replicas()[site].state().input==clean.replicas()[site].state().input&&broken.replicas()[site].state().precision.mask==clean.replicas()[site].state().precision.mask&&broken.replicas()[site].state().node==clean.replicas()[site].state().node&&broken.replicas()[site].logEvidence()==clean.replicas()[site].logEvidence(),"context rollback restores all hot and cold dynamic states");
    }
    auto wide=tinyPoint(0,{0},true).point;std::vector<uint64_t> ids;for(size_t i=0;i<64;++i){cl::CollapsedMotionPoint::Packet p;p.sequence=100+i;p.h={std::vector<double>{0},std::vector<double>{0}};p.camera=faults().covariance;wide.packets.push_back(p);ids.push_back(p.sequence);}fillJoint(wide);
    cl::BlockNode wide_node{1,1,faults(),[wide](const auto& u){cl::BlockPoint out;if(u.size()==1){out.status=cl::BlockPointStatus::Valid;out.point=wide;}return out;}};
    for(auto mode:{cl::CollapsedContextMove::FixedControl,cl::CollapsedContextMove::MarginalBlock}){cl::CollapsedTemperatureCell cell({wide_node},ids,1);check(cell.start(0,{0},uint64_t(1)<<63),"context bit63 setup");sc::Random r{192149};for(unsigned i=0;i<32;++i)check(cell.scan(r,.8,false,4,4,mode),"context full-width input/block scan");check(cell.audit.context_assignments==32*32&&cell.audit.context_refreshes==32,"all current/proposed full-width assignments counted");}
    cl::CollapsedTemperatureLadder invalid(tinyNodes(),tiny_ids,beta,true,1,cl::CollapsedContextMove::MarginalBlock);check(!invalid.start(192151,0),"context move cannot silently use singleton schedule");
    for(bool missing_data:{false,true}) {
        const auto fixture=sc::generate(64,990902,missing_data?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);const auto scenario=sc::prior().front();
        cl::LatentTrajectory model(settings(),scenario,scenario.conditional_prior.front(),sc::nominal(0));
        for(unsigned end=2;end<=64;end+=2){check(model.declare(sc::plan(end)),"context long original plan");for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"context long original prediction");for(unsigned i:{end,end-1})check(model.update(fixture.records[i-1],sc::time(end)),"context long original observation");}
        const auto original=cl::originalBlockNode(model,1,true);std::array<std::array<double,3>,2> summed{},anchor{},relative{};
        for(size_t input=0;input<2;++input) {
            std::vector<double> u(original.input_dimension);u[0]=.01*input;auto point=original.build(u);std::vector<uint64_t> packet_ids;for(const auto& packet:point.point.packets)packet_ids.push_back(packet.sequence);
            check(point.status==cl::BlockPointStatus::Valid&&cl::canonicalBlockPoint(point.point,packet_ids),"context long original point valid");
            cl::MotionPrecision precision;check(precision.rebuild(point.point,original.faults,0,true),"context long anchor precision");
            const auto indices=cl::canonicalFaultBlocks(point.point,4,0).back();const auto block=cl::inspectFaultBlock(precision,point.point,original.faults,indices);check(block.valid,"context long complete block valid");
            size_t power_index=0;for(double power:{0.,.25,1.}) {
                std::vector<double> mass;check(cl::faultBlockMasses(block,original.faults,power,mass,&relative[input][power_index]),"context long relative block sum");
                anchor[input][power_index]=precision.log_likelihood;double dense_sum=-INFINITY;
                for(uint64_t mask:block.masks){cl::BlockMotionConditional dense;check(dense.prepare(point.point,mask,original.faults),"context long independent original-H marginal candidate");double prior=0;for(size_t i:indices)prior+=(mask&(uint64_t(1)<<i))?std::log(original.faults.probability):std::log1p(-original.faults.probability);dense_sum=cl::LatentTrajectory::logAdd(dense_sum,prior+power*dense.log_likelihood);}
                summed[input][power_index]=dense_sum;close(power*precision.log_likelihood+relative[input][power_index],dense_sum,1e-8*(1+std::abs(dense_sum)),"64-frame marginal evidence equals independent original-H sum");++power_index;
            }
        }
        size_t power_index=0;for(double power:{0.,.25,1.}){double ratio=0;check(cl::collapsedContextLogRatio(cl::CollapsedContextMove::MarginalBlock,power,anchor[0][power_index],anchor[1][power_index],relative[0][power_index],relative[1][power_index],ratio),"context long proposal ratio finite");close(ratio,summed[1][power_index]-summed[0][power_index],1e-8*(1+std::abs(summed[0][power_index])+std::abs(summed[1][power_index])),"64-frame joint proposal ratio equals original-H marginal target difference");++power_index;}
    }
    std::cout<<json{{"case","collapsed_joint_context_contracts"},{"checks",checks},{"stale_label_stationarity_error",stale_error},{"mixing_qualified",false}}.dump()<<'\n';
}
void contextSliceContracts() {
    const auto expected=oracle(8192);const std::vector<double> beta{1,.5,.125,0};
    for(auto mode:{cl::CollapsedContextMove::FixedSlice,cl::CollapsedContextMove::MarginalSlice}) {
        std::vector<std::vector<cl::BlockRecord>> records(4);
        for(unsigned c=0;c<4;++c){cl::CollapsedTemperatureLadder ladder(tinyNodes(),tiny_ids,beta,true,4,mode);check(ladder.start(193113+uint64_t(mode)*101,c),"continuous slice context ladder starts");
            for(unsigned i=0;i<2048+8192;++i){cl::BlockRecord r;check(ladder.scan(.8,i%8==0,4,r),"complete original-input slice scan");if(i>=2048)records[c].push_back(r);}
            for(size_t site=0;site<beta.size();++site){const auto& a=ladder.replicas()[site].audit;const uint64_t count=site==0?10240:0;
                check(a.context_attempts==count&&a.context_accepts==count&&a.context_refreshes==count&&a.context_slice_trials>=count&&a.context_slice_trials<=256*count,"slice is cold-only; every completed scan accepted and refreshed");
                check(a.context_assignments==4*(count+a.context_slice_trials-a.context_domain_rejections),"all slice candidate/current block assignments counted");}
        }
        const auto p=cl::summarizeBlocks(std::move(records),2,2);check(p.computed,"continuous slice posterior complete");const std::array<size_t,3> at{0,7,13};
        for(size_t i=0;i<3;++i){close(p.mean[at[i]],expected.mean[i],6*p.mean_diagnostics[at[i]].batch_mc_se+1e-9,"slice mean independent quadrature");for(size_t j=0;j<3;++j)close(p.covariance[at[i]][at[j]],expected.covariance[i][j],6*p.covariance_diagnostics[at[i]][at[j]].batch_mc_se+1e-9,"slice full covariance independent quadrature");}
        for(size_t b=0;b<2;++b){close(p.label_probability[b],expected.labels[b],6*p.label_diagnostics[b].batch_mc_se+1e-9,"slice fault marginal independent quadrature");close(p.node_probability[b],expected.nodes[b],6*p.node_diagnostics[b].batch_mc_se+1e-9,"slice node marginal independent quadrature");}
        close(p.cdf(0,0),expected.cdf[0],6*p.cdfDiagnostic(0,0).batch_mc_se+1e-9,"slice motion CDF independent quadrature");close(p.cdf(7,0),expected.cdf[1],6*p.cdfDiagnostic(7,0).batch_mc_se+1e-9,"slice input CDF independent quadrature");
        cl::CollapsedTemperatureLadder a(tinyNodes(),tiny_ids,beta,true,4,mode),b(tinyNodes(false,true),tiny_ids,beta,true,4,mode);check(a.start(193119,0)&&b.start(193119,0),"slice packet-order setup");
        for(unsigned i=0;i<64;++i){cl::BlockRecord x,y;check(a.scan(.8,true,4,x)&&b.scan(.8,true,4,y)&&x.mean==y.mean&&x.covariance==y.covariance&&x.labels==y.labels&&x.node==y.node&&a.walkers()==b.walkers(),"slice canonical complete-ladder identity");}
        auto outside=std::make_shared<bool>(false);auto nodes=tinyNodes();for(auto& n:nodes){const auto build=n.build;n.build=[outside,build](const auto& u){auto p=build(u);if(*outside)p.status=cl::BlockPointStatus::OutsideDomain;return p;};}
        cl::CollapsedTemperatureLadder broken(nodes,tiny_ids,beta,false,4,mode),clean(tinyNodes(),tiny_ids,beta,false,4,mode);check(broken.start(193127,0)&&clean.start(193127,0),"slice exhaustion staged setup");*outside=true;cl::BlockRecord r;r.mean[0]=42;
        check(!broken.scan(.8,false,4,r)&&std::string(broken.reason)=="context_slice_budget_exhausted"&&r.mean[0]==42&&broken.audit.scans==0&&broken.audit.failed_local_evaluations==256,"256 rejected slice candidates invalidate entire scan without a self-loop or redraw");
        *outside=false;cl::BlockRecord wanted;check(broken.scan(.8,false,4,r)&&clean.scan(.8,false,4,wanted)&&r.mean==wanted.mean&&r.covariance==wanted.covariance&&r.labels==wanted.labels&&broken.walkers()==clean.walkers(),"slice exhaustion rolls back complete input/label/RNG state");
        auto invalid=std::make_shared<bool>(false);auto bad_nodes=tinyNodes();for(auto& n:bad_nodes){const auto build=n.build;n.build=[invalid,build](const auto& u){auto p=build(u);if(*invalid)p.status=cl::BlockPointStatus::Invalid;return p;};}
        cl::CollapsedTemperatureLadder bad(bad_nodes,tiny_ids,beta,false,4,mode),good(tinyNodes(),tiny_ids,beta,false,4,mode);check(bad.start(193129,0)&&good.start(193129,0),"slice invalidity setup");*invalid=true;r.mean[0]=42;check(!bad.scan(.8,false,4,r)&&std::string(bad.reason)=="invalid_context_slice_candidate"&&bad.audit.failed_local_evaluations==1&&r.mean[0]==42,"hard slice invalidity aborts immediately rather than shrinking");*invalid=false;
        check(bad.scan(.8,false,4,r)&&good.scan(.8,false,4,wanted)&&r.mean==wanted.mean&&r.covariance==wanted.covariance&&r.labels==wanted.labels&&bad.walkers()==good.walkers(),"hard slice invalidity rolls back RNG");
        for(double probability:{0.,1.}){auto fixed_nodes=tinyNodes();for(auto& n:fixed_nodes)n.faults.probability=probability;cl::CollapsedTemperatureLadder fixed(fixed_nodes,tiny_ids,beta,true,4,mode);check(fixed.start(193131,0),"slice deterministic label-prior setup");for(unsigned i=0;i<32;++i)check(fixed.scan(.8,true,4,r)&&r.labels==(probability?3:0),"slice preserves zero/one prior support");}
        // Unbounded original Gaussian law: no likelihood, domain truncation,
        // motion draw, fitted metric, or synthesized fault label is present.
        const auto flat=tinyPoint(0,{0},true).point;cl::BlockNode gaussian{1,1,faults(),[flat](const auto& u){cl::BlockPoint p;if(u.size()==1&&std::isfinite(u[0])){p.status=cl::BlockPointStatus::Valid;p.point=flat;p.point.baseline[7]=u[0];}return p;}};
        std::vector<std::vector<cl::BlockRecord>> prior_records(4);
        for(unsigned c=0;c<4;++c){cl::CollapsedTemperatureLadder prior({gaussian},{},beta,false,4,mode);check(prior.start(193137,c),"slice original Gaussian prior setup");for(unsigned i=0;i<512+8192;++i){check(prior.scan(.8,false,4,r)&&r.labels==0,"empty-evidence slice with no synthetic faults");if(i>=512)prior_records[c].push_back(r);}const auto& audit=prior.replicas()[0].audit;check(audit.context_slice_trials==8704&&audit.context_refreshes==0&&audit.context_assignments==0,"flat Gaussian slice accepts first angle without fake block work");}
        const auto law=cl::summarizeBlocks(std::move(prior_records),1,0);check(law.computed,"Gaussian slice prior law complete");close(law.mean[7],0,6*law.mean_diagnostics[7].batch_mc_se+1e-9,"slice original Gaussian mean");close(law.covariance[7][7],1,6*law.covariance_diagnostics[7][7].batch_mc_se+1e-9,"slice original Gaussian variance");close(law.cdf(7,0),.5,6*law.cdfDiagnostic(7,0).batch_mc_se+1e-9,"slice original Gaussian CDF");
        auto wide=flat;std::vector<uint64_t> ids;for(size_t i=0;i<64;++i){cl::CollapsedMotionPoint::Packet packet;packet.sequence=100+i;packet.h={std::vector<double>{0},std::vector<double>{0}};packet.camera=faults().covariance;wide.packets.push_back(packet);ids.push_back(packet.sequence);}fillJoint(wide);
        cl::BlockNode wide_node{1,1,faults(),[wide](const auto& u){cl::BlockPoint p;if(u.size()==1){p.status=cl::BlockPointStatus::Valid;p.point=wide;}return p;}};cl::CollapsedTemperatureCell cell({wide_node},ids,1);check(cell.start(0,{0},uint64_t(1)<<63),"slice bit63 setup");sc::Random random{193149};for(unsigned i=0;i<32;++i)check(cell.scan(random,.8,false,4,4,mode),"slice full-width original label masks");check(cell.audit.context_slice_trials==32&&cell.audit.context_assignments==1024,"slice full-width candidate accounting");
    }
    std::cout<<json{{"case","collapsed_context_slice_contracts"},{"checks",checks},{"mixing_qualified",false}}.dump()<<'\n';
}
void motionFeatureContracts() {
    double worst_covariance=0,worst_evidence=0,worst_flip=0;uint64_t points=0,feature_gate_failures=0;
    sc::Random random{0x984fd721};
    // Separate RNG: the established feature negative-control audit below
    // must retain its exact original points, not a shifted test stream.
    sc::Random gram_random{0x2795a891};
    for(size_t n:{0U,1U,2U,3U,4U,5U,6U,7U,8U,9U,17U,32U,63U,64U,65U,128U,134U})for(size_t rank:{0U,1U,2U,7U,16U,33U})for(unsigned mode=0;mode<3;++mode) {
        std::vector<std::vector<double>> rows(n,std::vector<double>(rank));
        for(size_t i=0;i<n;++i)for(size_t k=0;k<rank;++k)rows[i][k]=mode==0?std::copysign(0.,(i+k)%2?-1.:1.):mode==1?gram_random.normal():std::ldexp((k%2?-1.:1.)*(1.+double((i+3*k)%7)/8),int((i+k)%3)*300-300);
        cl::TrajectorySquare expected(n),actual;
        for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j){for(size_t k=0;k<rank;++k)expected[i][j]+=rows[i][k]*rows[j][k];expected[j][i]=expected[i][j];}
        check(cl::orderedColumnMotionGram(rows,rank,actual)&&actual.n==n&&actual.values.size()==expected.values.size(),"four-row Gram supports empty, uneven and remainder shapes");
        bool identical=true;for(size_t i=0;i<expected.values.size();++i)identical=identical&&std::bit_cast<uint64_t>(actual.values[i])==std::bit_cast<uint64_t>(expected.values[i]);
        check(identical,"four-row Gram preserves every scalar bit, including signed zero and cancellation");
    }
    {cl::TrajectorySquare sentinel(1);sentinel[0][0]=42;check(!cl::orderedColumnMotionGram({{1.},{1.,2.}},1,sentinel)&&sentinel.n==1&&sentinel[0][0]==42,"malformed Gram publishes no partial matrix");}
    for(size_t n:{0U,1U,2U,7U,32U,128U}) {
        cl::TrajectorySquare matrix(n);std::vector<std::array<double,3>> rows(n);
        for(auto& row:rows)for(double& x:row)x=random.normal();
        for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j){for(size_t k=0;k<3;++k)matrix[i][j]+=rows[i][k]*rows[j][k];if(i==j)matrix[i][j]+=.01;}
        const cl::FaultBlockFactor dense(matrix),ordered(matrix,true);
        check(dense.valid&&ordered.valid&&dense.lower.values==ordered.lower.values&&dense.logdet==ordered.logdet,"ordered elimination preserves every dense Cholesky operation bit-exactly");
    }
    for(double diagonal:std::array<double,3>{-1.,0.,NAN}){cl::TrajectorySquare bad(1);bad[0][0]=diagonal;check(!cl::FaultBlockFactor(bad).valid&&!cl::FaultBlockFactor(bad,true).valid,"ordered and dense elimination reject the same invalid pivots without repair");}
    for(unsigned frames:{4U,16U,64U})for(bool missing:{false,true})for(bool correlated:{false,true})for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior) {
        const auto fixture=sc::generate(frames,990913,missing?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);
        auto s=settings();if(correlated)for(size_t i=0;i<4;++i)for(size_t j=0;j<6;++j)s.initial_motion_input_cross[i][j]=.25*sc::loading()[i][0]*sc::continuousLoading()[j][0];
        cl::LatentTrajectory model(s,scenario,node,sc::nominal(0));
        for(unsigned end=2;end<=frames;end+=2){check(model.declare(sc::plan(end)),"feature oracle capture with overlapping exposures");for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"feature oracle original prediction");for(unsigned i:{end,end-1})check(model.update(fixture.records[i-1],sc::time(end)),"feature oracle reordered raw/missing arrival");}
        cl::CollapsedMotionModel collapsed(model,true);check(collapsed.valid(),"exact motion feature cache builds");
        check(!collapsed.point(std::vector<double>(collapsed.inputDimension()),false,true,true).valid,"mixed Gram algorithms reject, never silently fall back");
        for(unsigned sample=0;sample<3;++sample) {
            std::vector<double> u(collapsed.inputDimension());if(sample)for(double& x:u)x=(sample==1?.15:100)*random.normal();
            const auto dense=collapsed.point(u,false),feature=collapsed.point(u,false,false,true);
            const auto tiled=collapsed.point(u,false,true);check(tiled.valid==dense.valid&&tiled.reason==dense.reason,"tiled Gram preserves original domain decisions");
            if(dense.valid)check(tiled.joint_mean==dense.joint_mean&&tiled.joint_covariance.values==dense.joint_covariance.values&&tiled.output_rows==dense.output_rows,"tiled original-H points equal dense points on every actual history");
            check(dense.valid==feature.valid&&dense.reason==feature.reason,"feature contraction preserves physical-domain decisions");if(!dense.valid)continue;++points;
            check(dense.baseline==feature.baseline&&dense.output_rows==feature.output_rows&&dense.joint_mean==feature.joint_mean&&dense.packets.size()==feature.packets.size(),"feature contraction changes no physical mean, motion row or observation identity");
            for(size_t i=0;i<dense.packets.size();++i)check(dense.packets[i].sequence==feature.packets[i].sequence&&dense.packets[i].h==feature.packets[i].h,"original packet motion rows retained bit-exactly");
            for(size_t i=0;i<dense.joint_covariance.n;++i)for(size_t j=0;j<dense.joint_covariance.n;++j){const double error=std::abs(dense.joint_covariance[i][j]-feature.joint_covariance[i][j]);worst_covariance=std::max(worst_covariance,error);feature_gate_failures+=error>1e-11;}
            const size_t count=dense.packets.size();const uint64_t all=count==64?UINT64_MAX:(uint64_t(1)<<count)-1;
            for(uint64_t mask:std::array<uint64_t,3>{0,all,all&0xaaaaaaaaaaaaaaaaULL}) {
                cl::MotionPrecision a,b;check(a.rebuild(dense,model.faultModel(),mask)&&b.rebuild(feature,model.faultModel(),mask),"both exact evidence algorithms factor without jitter");
                cl::MotionPrecision ordered;check(ordered.rebuild(dense,model.faultModel(),mask,true)&&ordered.inverse.values==a.inverse.values&&ordered.dual==a.dual&&ordered.log_likelihood==a.log_likelihood,"ordered full precision, dual and normalized evidence are bit-identical to native dense algebra");
                worst_evidence=std::max(worst_evidence,std::abs(a.log_likelihood-b.log_likelihood));feature_gate_failures+=std::abs(a.log_likelihood-b.log_likelihood)>1e-9+1e-11*std::abs(a.log_likelihood);
                if(count)for(size_t at:{size_t(0),count-1}){const auto x=a.inspect(dense,model.faultModel(),at),y=b.inspect(feature,model.faultModel(),at);check(x.valid&&y.valid,"feature label ratio valid");worst_flip=std::max(worst_flip,std::abs(x.log_likelihood_ratio-y.log_likelihood_ratio));
                    feature_gate_failures+=std::abs(x.log_likelihood_ratio-y.log_likelihood_ratio)>1e-8+1e-11*std::abs(x.log_likelihood_ratio);
                    const auto z=ordered.inspect(dense,model.faultModel(),at);check(z.valid&&z.log_likelihood_ratio==x.log_likelihood_ratio,"ordered retrospective label odds remain bit-exact");}
                cl::BlockMotionConditional x,y;check(x.prepare(dense,mask,model.faultModel())&&y.prepare(feature,mask,model.faultModel())&&x.mean==y.mean&&x.covariance==y.covariance,"independent original-H cold oracle retains every conditional mean and covariance bit-exactly");
            }
        }
    }
    check(feature_gate_failures>0,"reassociated feature Gram is a REJECTED negative control, not a shipped sampling algebra");
    std::cout<<json{{"case","ordered_motion_and_rejected_feature_audit"},{"checks",checks},{"valid_points",points},{"ordered_dense_bit_identity",true},{"feature_candidate_accepted",false},{"feature_strict_gate_failures",feature_gate_failures},{"maximum_covariance_error",worst_covariance},{"maximum_log_evidence_error",worst_evidence},{"maximum_label_log_odds_error",worst_flip},{"target_unchanged",true},{"confidence_qualified",false}}.dump()<<'\n';
}
void jointContracts() {
    const auto reference=oracle(1024),refined=oracle(2048);
    for(size_t i=0;i<3;++i){close(reference.mean[i],refined.mean[i],1e-10,"independent branch quadrature refined mean");for(size_t j=0;j<3;++j)close(reference.covariance[i][j],refined.covariance[i][j],1e-10,"independent branch quadrature refined covariance");}
    // Explicitly sum all four SHARED two-axis label masks at fixed joint z.
    // Multiplying two scalar-axis mixtures is deliberately not the oracle.
    for(const auto& n:tinyJointNodes())for(double u:{-.7,0.,1.2})for(double m:{-.9,.2,1.1}) {
        cl::BatchEvaluation e;check(cl::evaluateBatch(n.problem,{u/std::sqrt(2.),u/std::sqrt(2.),m},e),"summed joint target evaluates");
        double logsum=-INFINITY;
        for(unsigned mask=0;mask<4;++mask) {
            double density=0;
            for(unsigned i=0;i<2;++i){const auto& f=n.problem.factors[i];const bool bad=(mask>>i)&1;density+=std::log(bad?.25:.75)+cl::LatentTrajectory::gaussianLog({e.predicted[i][0]-f.observation[0],e.predicted[i][1]-f.observation[1]},bad?f.bad:f.good);}
            logsum=cl::LatentTrajectory::logAdd(logsum,density);
        }
        close(e.log_likelihood,logsum,1e-12,"joint target equals exhaustive normalized packet-label sum");
    }
    std::vector<std::vector<cl::BlockRecord>> records(4);std::vector<std::vector<std::vector<double>>> rb(2,std::vector<std::vector<double>>(4));
    for(unsigned c=0;c<4;++c) {
        cl::JointMarginalChain chain(tinyJointNodes());check(chain.start(c%2,{double(c)-1.5,(1.5-c)/2,.3*(double(c)-1.5)}),"overdispersed full-joint chain starts");sc::Random rng{781071+c*1009};
        for(unsigned i=0;i<2048+16384;++i){cl::JointMarginalRecord r;check(chain.scan(rng,i%8==0,256,r),"full-joint elliptical scan");if(i>=2048){records[c].push_back(r.sample);for(size_t b=0;b<2;++b)rb[b][c].push_back(r.fault_probability[b]);}}
        check(chain.audit.scans==18432&&chain.audit.ellipse_trials>=chain.audit.scans&&chain.audit.node_changes>0&&chain.audit.squared_jump>0,"joint audit counts complete scans and genuine moves");
    }
    const auto p=cl::summarizeBlocks(std::move(records),2,2);check(p.computed,"sampled joint posterior computed");
    constexpr std::array<size_t,3> axes{0,7,13};
    for(size_t i=0;i<3;++i){close(p.mean[axes[i]],refined.mean[i],6*p.mean_diagnostics[axes[i]].batch_mc_se+1e-9,"joint mean agrees with independent exhaustive-motion oracle");for(size_t j=0;j<3;++j)close(p.covariance[axes[i]][axes[j]],refined.covariance[i][j],6*p.covariance_diagnostics[axes[i]][axes[j]].batch_mc_se+1e-9,"joint full input-motion-node covariance oracle");}
    for(size_t b=0;b<2;++b) {
        double probability=0;for(const auto& chain:rb[b])for(double v:chain)probability+=v/(4*16384.);
        close(probability,refined.labels[b],6*cl::blockMetric(rb[b]).batch_mc_se+1e-9,"Rao-Blackwell label probability oracle");
        close(p.label_probability[b],refined.labels[b],6*p.label_diagnostics[b].batch_mc_se+1e-9,"fresh diagnostic label draw oracle");
        close(p.node_probability[b],refined.nodes[b],6*p.node_diagnostics[b].batch_mc_se+1e-9,"all-node joint conditional oracle");
    }
    close(p.cdf(0,0),refined.cdf[0],6*p.cdfDiagnostic(0,0).batch_mc_se+1e-9,"joint sampled-motion CDF oracle");close(p.cdf(7,0),refined.cdf[1],6*p.cdfDiagnostic(7,0).batch_mc_se+1e-9,"joint nonlinear-input CDF oracle");
    close(p.mean[8],0,6*p.mean_diagnostics[8].batch_mc_se,"uninformed orthogonal input remains centered");close(p.covariance[8][8],1,6*p.covariance_diagnostics[8][8].batch_mc_se,"uninformed orthogonal input retains original prior variance");
    std::vector<std::vector<cl::BlockRecord>> blocked_records(4);
    for(unsigned c=0;c<4;++c){cl::JointMarginalChain chain(tinyJointNodes());
        check(chain.start(c%2,{double(c)-1.5,(1.5-c)/2,.3*(double(c)-1.5)}),"blocked whole-kernel start");sc::Random random{861071+c*1009};
        for(unsigned i=0;i<1024+8192;++i){cl::JointMarginalRecord r;const auto before=chain.innovations();
            check(chain.scan(random,false,256,r,2,3),"motion-only elliptical update");
            check(chain.innovations()[0]==before[0]&&chain.innovations()[1]==before[1],"motion block fixes inputs exactly");
            const double motion=chain.innovations()[2];check(chain.scan(random,true,256,r,0,2),"input plus categorical node update");
            check(chain.innovations()[2]==motion,"input block fixes motion exactly");if(i>=1024)blocked_records[c].push_back(r.sample);}}
    const auto blocked=cl::summarizeBlocks(std::move(blocked_records),2,2);check(blocked.computed,"complete blocked scan summary");
    for(size_t i=0;i<3;++i){close(blocked.mean[axes[i]],refined.mean[i],6*blocked.mean_diagnostics[axes[i]].batch_mc_se+1e-9,"whole blocked scan exact-oracle mean");
        for(size_t j=0;j<3;++j)close(blocked.covariance[axes[i]][axes[j]],refined.covariance[i][j],6*blocked.covariance_diagnostics[axes[i]][axes[j]].batch_mc_se+1e-9,"whole blocked scan exact-oracle covariance");}
    close(blocked.cdf(0,0),refined.cdf[0],6*blocked.cdfDiagnostic(0,0).batch_mc_se+1e-9,"whole blocked scan exact-oracle CDF");
    for(size_t n=0;n<2;++n)close(blocked.node_probability[n],refined.nodes[n],6*blocked.node_diagnostics[n].batch_mc_se+1e-9,"whole blocked scan node probability");
    cl::JointMarginalChain a(tinyJointNodes()),b(tinyJointNodes(false,true));check(a.start(0,{0,0,0})&&b.start(0,{0,0,0}),"permuted joint setup");sc::Random ra{781079},rb_rng=ra;
    for(unsigned i=0;i<128;++i){cl::JointMarginalRecord x,y;check(a.scan(ra,true,256,x)&&b.scan(rb_rng,true,256,y)&&x.sample.mean==y.sample.mean&&x.sample.labels==y.sample.labels&&x.sample.node==y.sample.node&&x.fault_probability==y.fault_probability&&a.innovations()==b.innovations(),"canonical full-width packet ordering preserves trajectory and RNG bit-exactly");}
    auto duplicate=tinyJointNodes();duplicate[0].problem.factors[1].id=tiny_ids[0];cl::JointMarginalChain bad_ids(duplicate);check(!bad_ids.start(0,{0,0,0}),"joint duplicate IDs reject");
    auto stale=tinyJointNodes();--stale[1].problem.factors[1].id;cl::JointMarginalChain stale_ids(stale);check(!stale_ids.start(0,{0,0,0}),"joint node ID mismatch rejects");
    for(double probability:{0.,1.}) {
        auto fixed=tinyJointNodes();for(auto& n:fixed)for(auto& f:n.problem.factors)f.fault_probability=probability;
        cl::JointMarginalChain chain(fixed);check(chain.start(0,{0,0,0}),"degenerate packet prior starts");sc::Random rng{781081};
        for(unsigned i=0;i<32;++i){cl::JointMarginalRecord r;check(chain.scan(rng,true,256,r)&&r.sample.labels==(probability?3U:0U)&&r.fault_probability==std::vector<double>(2,probability),"zero/one prior labels remain exact");}
    }
    auto missing=tinyJointNodes(true);cl::JointMarginalChain no_data(missing);check(no_data.start(0,{0,0,0})&&no_data.ids().empty(),"missing packets contribute no fault factors");sc::Random rng{781083};
    std::vector<std::vector<cl::BlockRecord>> prior_records(4);
    for(unsigned c=0;c<4;++c){cl::JointMarginalChain chain(missing);check(chain.start(c%2,{0,0,0}),"missing-data joint starts");sc::Random r{781085+1009*c};for(unsigned i=0;i<512+4096;++i){cl::JointMarginalRecord record;check(chain.scan(r,true,256,record)&&record.fault_probability.empty()&&record.sample.labels==0,"missing packet label integrates to one");if(i>=512)prior_records[c].push_back(record.sample);}}
    const auto prior=cl::summarizeBlocks(std::move(prior_records),2,0);check(prior.computed,"no-data full joint summary");
    const double variance=1-8*std::exp(-8)/std::sqrt(2*sc::pi)/std::erf(4/std::sqrt(2.));
    close(prior.mean[0],0,6*prior.mean_diagnostics[0].batch_mc_se,"no-data motion prior centered");close(prior.covariance[0][0],1,6*prior.covariance_diagnostics[0][0].batch_mc_se,"no-data motion prior not contracted");close(prior.covariance[7][7],variance,6*prior.covariance_diagnostics[7][7].batch_mc_se,"joint coupled input domain retains correct prior law");
    auto injected=tinyJointNodes();auto fail=std::make_shared<bool>(false);const auto original=injected[0].output;
    injected.resize(1);injected[0].output=[original,fail](const auto& z,auto& values){return !*fail&&original(z,values);};
    cl::JointMarginalChain transaction(injected);check(transaction.start(0,{0,0,0}),"joint transaction starts");*fail=true;const auto initial=transaction.innovations();cl::JointMarginalRecord sentinel;sentinel.sample.mean[0]=42;auto old_rng=rng;
    check(!transaction.scan(rng,false,256,sentinel)&&sentinel.sample.mean[0]==42&&transaction.innovations()==initial&&rng.state==old_rng.state,"late joint output failure rolls back state, output and RNG");
    *fail=false;check(transaction.scan(rng,false,256,sentinel),"transaction can be retried explicitly after failure injection removal");
    auto outside=tinyJointNodes();outside.resize(1);auto domain=std::make_shared<bool>(false);const auto predict=outside[0].problem.predict;
    outside[0].problem.predict=[predict,domain](const auto& z,auto& values){return !*domain&&predict(z,values);};cl::JointMarginalChain budget(outside);check(budget.start(0,{0,0,0}),"slice-budget injection starts");*domain=true;const auto before=budget.innovations();old_rng=rng;sentinel.sample.mean[0]=42;
    check(!budget.scan(rng,false,1,sentinel)&&std::string(budget.reason)=="joint_slice_budget_exhausted"&&budget.innovations()==before&&rng.state==old_rng.state&&sentinel.sample.mean[0]==42,"slice exhaustion invalidates run without fake retained self-transition");
    const auto fixture=sc::generate(4,990901,sc::Profile::StochasticDrift);
    for(bool correlated:{false,true})for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior) {
        auto s=settings();if(correlated)for(size_t i=0;i<4;++i)for(size_t j=0;j<6;++j)s.initial_motion_input_cross[i][j]=.25*sc::loading()[i][0]*sc::continuousLoading()[j][0];
        cl::LatentTrajectory model(s,scenario,node,sc::nominal(0));
        for(unsigned end=2;end<=4;end+=2){check(model.declare(sc::plan(end)),"joint original capture plan");for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"joint original prediction");for(unsigned i:{end,end-1})check(model.update(fixture.records[i-1],sc::time(end)),"joint original reordered observation");}
        const auto adapter=cl::originalJointMarginalNode(model,scenario.weight*node.weight);
        for(double displacement:{0.,.1}) {
            std::vector<double> z(model.dimension(),displacement);cl::LatentTrajectory::Evaluation full;cl::BatchEvaluation batch;std::array<double,15> output{};
            check(model.evaluate(z,full)&&cl::evaluateBatch(adapter.problem,z,batch)&&adapter.output(z,output),"joint full-original adapter finite");
            close(batch.log_likelihood,full.log_likelihood,1e-10,"adapter equals original complete-trajectory normalized label sum with original crosscovariance");
            close(output[0],full.path.back()[0],0,"adapter position mapping");close(output[4],full.path.back()[11],0,"adapter camera bias mapping");close(output[7],full.path.back()[5],0,"adapter gyro mapping");close(output[10],full.path.back()[8],0,"adapter height-error mapping");
        }
    }
    std::cout<<json{{"case","joint_marginal_contracts"},{"checks",checks},{"oracle_mean",refined.mean},{"sample_mean",{p.mean[0],p.mean[7],p.mean[13]}},{"node_probability",p.node_probability},{"label_probability",p.label_probability},{"confidence_qualified",false}}.dump()<<'\n';
}
std::vector<cl::BlockNode> rotatedNodes(bool missing,bool reverse);
void referenceContracts() {
    const auto expected=oracle(2048);
    for(bool bad:{false,true}) {
        std::vector<cl::JointMarginalNode> nodes;for(auto n:rotatedNodes(false,false))nodes.push_back(cl::referenceJointMarginalNode(n,tiny_ids,bad?3:0));
        std::vector<std::vector<cl::BlockRecord>> records(4);std::vector<std::vector<std::vector<double>>> probabilities(2,std::vector<std::vector<double>>(4));
        for(unsigned c=0;c<4;++c) {
            cl::JointMarginalChain chain(nodes);std::vector<double> z(7);z[0]=.2*(double(c)-1.5);z[2]=.1*c;
            check(chain.start(c%2,z),"reference-augmented joint starts");sc::Random rng{793071+1009*c};
            for(unsigned i=0;i<2048+16384;++i){cl::JointMarginalRecord r;check(chain.scan(rng,i%8==0,256,r),"exact reference-corrected joint scan");if(i>=2048){records[c].push_back(r.sample);for(size_t b=0;b<2;++b)probabilities[b][c].push_back(r.fault_probability[b]);}}
        }
        const auto p=cl::summarizeBlocks(std::move(records),2,2);check(p.computed,"reference joint posterior computed");constexpr std::array<size_t,3> axes{0,7,13};
        for(size_t i=0;i<3;++i){close(p.mean[axes[i]],expected.mean[i],6*p.mean_diagnostics[axes[i]].batch_mc_se+1e-9,"reference pushforward joint mean independent oracle");for(size_t j=0;j<3;++j)close(p.covariance[axes[i]][axes[j]],expected.covariance[i][j],6*p.covariance_diagnostics[axes[i]][axes[j]].batch_mc_se+1e-9,"reference pushforward full covariance independent oracle");}
        for(size_t b=0;b<2;++b){close(p.node_probability[b],expected.nodes[b],6*p.node_diagnostics[b].batch_mc_se+1e-9,"reference node masses include exact evidence/likelihood-ratio correction");double probability=0;for(const auto& chain:probabilities[b])for(double v:chain)probability+=v/(4*16384.);close(probability,expected.labels[b],6*cl::blockMetric(probabilities[b]).batch_mc_se+1e-9,"reference retains all original fault probabilities");}
        close(p.cdf(0,0),expected.cdf[0],6*p.cdfDiagnostic(0,0).batch_mc_se+1e-9,"reference motion CDF oracle");close(p.cdf(7,0),expected.cdf[1],6*p.cdfDiagnostic(7,0).batch_mc_se+1e-9,"reference input CDF oracle");
        close(p.covariance[8][8],1,6*p.covariance_diagnostics[8][8].batch_mc_se,"reference auxiliary null directions do not create input information");
        // At fixed u, the conditional draw has known scalar mean/variance.
        // Verify the Matheron pushforward directly and the required ratio,
        // independently of empirical chain agreement.
        const double u=.3;const unsigned node=1,mask=bad?3:0;const auto scalar=branch(node,u,mask);
        std::vector<double> z(7);z[0]=u/std::sqrt(2.);z[1]=z[0];cl::BatchEvaluation e;cl::BatchTargetStatus status;
        check(cl::jointMarginalTarget(nodes[node],z,e,status),"reference zero-noise transform");std::array<double,15> base{};check(nodes[node].output(z,base),"reference deterministic output");close(base[0],scalar.mean,1e-12,"Matheron reference mean independent scalar formula");
        double variance=0;for(size_t axis=2;axis<z.size();++axis){auto displaced=z;displaced[axis]=1;cl::BatchEvaluation shifted;std::array<double,15> output{};check(cl::jointMarginalTarget(nodes[node],displaced,shifted,status)&&nodes[node].output(displaced,output),"reference noise basis response");variance+=std::pow(output[0]-base[0],2);}
        close(variance,scalar.variance,1e-12,"Matheron reference covariance includes sensor-noise auxiliary innovations");
        double original=0,ref_likelihood=0;for(size_t i=0;i<2;++i){const auto& f=nodes[node].problem.factors[i];const cl::Pair residual{e.predicted[i][0]-f.observation[0],e.predicted[i][1]-f.observation[1]};original+=cl::localMixture(residual,f.good,f.bad,.25).log_density;ref_likelihood+=cl::LatentTrajectory::gaussianLog(residual,bad?f.bad:f.good);}
        close(e.log_likelihood,scalar.log_likelihood+original-ref_likelihood,1e-12,"reference target retains exact evidence AND original/reference likelihood density ratio");
    }
    std::vector<cl::JointMarginalNode> a,b;
    for(auto n:rotatedNodes(false,false))a.push_back(cl::referenceJointMarginalNode(n,tiny_ids,0));
    for(auto n:rotatedNodes(false,true))b.push_back(cl::referenceJointMarginalNode(n,tiny_ids,0));
    cl::JointMarginalChain canonical(a),permuted(b);check(canonical.start(0,std::vector<double>(7))&&permuted.start(0,std::vector<double>(7)),"permuted reference starts");sc::Random rng{793079},same=rng;
    for(unsigned i=0;i<64;++i){cl::JointMarginalRecord x,y;check(canonical.scan(rng,true,256,x)&&permuted.scan(same,true,256,y)&&x.sample.mean==y.sample.mean&&x.sample.labels==y.sample.labels&&x.sample.node==y.sample.node&&x.fault_probability==y.fault_probability,"reference covariance/auxiliary axes keyed by canonical ID, not storage order");}
    for(double probability:{0.,1.})for(uint64_t mask:{0ULL,3ULL}) {
        auto source=rotatedNodes(false,false)[0];source.faults.probability=probability;cl::JointMarginalChain chain({cl::referenceJointMarginalNode(source,tiny_ids,mask)});
        check(chain.start(0,std::vector<double>(7)),"computational reference valid even when its physical label has zero prior");sc::Random r{793081};
        for(unsigned i=0;i<16;++i){cl::JointMarginalRecord sample;check(chain.scan(r,true,256,sample)&&sample.sample.labels==(probability?3U:0U),"reference cannot reintroduce probability-zero physical labels");}
    }
    auto missing_source=rotatedNodes(true,false)[0];auto missing=cl::referenceJointMarginalNode(missing_source,{},0);cl::JointMarginalChain missing_chain({missing});check(missing_chain.start(0,std::vector<double>(3)),"missing reference needs no camera auxiliary innovations");
    cl::JointMarginalRecord sample;check(missing_chain.scan(rng,true,256,sample)&&sample.fault_probability.empty()&&sample.sample.labels==0,"missing reference contributes unit likelihood and no synthetic labels");
    auto unsupported=cl::referenceJointMarginalNode(rotatedNodes(false,false)[0],tiny_ids,4);cl::JointMarginalChain invalid({unsupported});check(!invalid.start(0,std::vector<double>(7)),"reference mask outside complete canonical packet set rejects");
    auto nonfinite=tinyJointNodes();nonfinite.resize(1);nonfinite[0].problem.predict=[](const auto&,auto& values){values={{NAN,0},{0,0}};return true;};cl::JointMarginalChain broken(nonfinite);check(!broken.start(0,{0,0,0}),"nonfinite renderer is not a domain zero");
    auto malformed=a;malformed[0].auxiliary_target=[](const auto&,auto&,auto& status){status=cl::BatchTargetStatus::Valid;return true;};cl::JointMarginalChain wrong_shape(malformed);check(!wrong_shape.start(0,std::vector<double>(7)),"malformed successful auxiliary evaluation cannot read beyond packet storage");
    std::cout<<json{{"case","joint_reference_contracts"},{"checks",checks},{"confidence_qualified",false}}.dump()<<'\n';
}
std::vector<std::vector<cl::BlockRecord>> tinyChains(bool stale=false,bool missing=false,unsigned collapsed=0,unsigned width=1) {
    std::vector<std::vector<cl::BlockRecord>> chains(4);
    for(unsigned c=0;c<4;++c) {
        cl::ConditionalBlockChain chain(tinyNodes(missing),missing?std::vector<uint64_t>{}:tiny_ids);
        check(chain.start(c%2,{double(c)-1.5},missing?0:c),"overdispersed tiny chain initialization");sc::Random random{710071+1009*c};
        for(unsigned i=0;i<1024+8192;++i) {
            cl::BlockRecord r;check(chain.scan(random,1,true,r,stale?cl::ConditionalBlockChain::Order::DeliberatelyStale:cl::ConditionalBlockChain::Order::FreshMotion,collapsed,width),"tiny conditional scan");
            if(i>=1024)chains[c].push_back(r);
        }
    }
    return chains;
}
// Rotate two independent original Gaussian innovations: w=(u+v)/sqrt(2)
// drives the existing nonlinear oracle; r=(u-v)/sqrt(2) is an independent N(0,1).
// This supplies an independent MULTI-input oracle without reusing kernel code
// or approximating the coupled domain |w|<=4 as independent coordinate bounds.
std::vector<cl::BlockNode> rotatedNodes(bool missing=false,bool reverse=false) {
    auto nodes=tinyNodes(missing,reverse);
    for(unsigned n=0;n<nodes.size();++n) {
        nodes[n].input_dimension=2;nodes[n].input_innovations={{0,0,1},{1,1,2}};
        nodes[n].build=[n,missing,reverse](const auto& u) {
            if(u.size()!=2){cl::BlockPoint invalid;return invalid;}
            auto p=tinyPoint(n,{(u[0]+u[1])/std::sqrt(2.)},missing,reverse);
            if(p.status==cl::BlockPointStatus::Valid){p.point.baseline[8]=(u[0]-u[1])/std::sqrt(2.);p.point.baseline[9]=u[0];p.point.baseline[10]=u[1];}
            return p;
        };
    }
    return nodes;
}
cl::BlockPosterior rotatedChains(unsigned moves,bool stale=false,std::shared_ptr<const cl::FrozenInputMetric> metric={}) {
    const auto nodes=rotatedNodes();std::vector<cl::InputMoveBlock> plan;
    check(cl::inputMoveBlocks(nodes[0],1,plan)&&plan.size()==2,"two original Gaussian innovation blocks");
    std::vector<std::vector<cl::BlockRecord>> records(4);
    for(unsigned c=0;c<4;++c) {
        cl::ConditionalBlockChain chain(nodes,tiny_ids,true,metric?std::vector<cl::InputMoveBlock>{}:plan,metric);check(chain.start(c%2,{double(c)-1.5,(1.5-c)/2},c),"rotated overdispersed input chain");sc::Random random{719071+1009*c};
        for(unsigned i=0;i<2048+8192;++i) {
            cl::BlockRecord r;check(chain.scan(random,.8,i%8==0,r,stale?cl::ConditionalBlockChain::Order::DeliberatelyStale:cl::ConditionalBlockChain::Order::FreshMotion,stale?0:2,2,moves),"complete structured-input scan");
            if(i>=2048)records[c].push_back(r);
        }
        uint64_t attempts=0,accepts=0;for(const auto& a:chain.audit.input_blocks){attempts+=a.attempts;accepts+=a.accepts;check(a.attempts==(metric?10240:5120)*moves&&a.accepts>0&&std::isfinite(a.accepted_squared_jump)&&a.accepted_squared_jump>0,"every input block visited with finite nonzero jumps");}
        check(attempts==chain.audit.input_attempts&&accepts==chain.audit.input_accepts,"per-block audit reconciles total proposal budget");
        if(metric)check(chain.audit.aligned_attempts==8960*moves&&chain.audit.aligned_accepts>0,"fixed seven-eighths aligned / one-eighth global input schedule");
    }
    return cl::summarizeBlocks(std::move(records),2,2);
}
double structuredContracts(const TinyOracle& oracle) {
    constexpr std::array<size_t,6> axes{0,7,8,9,10,13};const double z=1/std::sqrt(2.);
    const std::array<std::array<double,4>,6> transform{{{1,0,0,0},{0,1,0,0},{0,0,1,0},{0,z,z,0},{0,z,-z,0},{0,0,0,1}}};
    std::array<double,4> base{oracle.mean[0],oracle.mean[1],0,oracle.mean[2]};std::array<std::array<double,4>,4> covariance{};covariance[2][2]=1;
    constexpr std::array<size_t,3> map{0,1,3};for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)covariance[map[i]][map[j]]=oracle.covariance[i][j];
    for(unsigned moves:{1U,2U}) {
        const auto p=rotatedChains(moves);check(p.computed,"structured-input joint posterior computed");
        for(size_t i=0;i<6;++i) {
            double mean=0;for(size_t a=0;a<4;++a)mean+=transform[i][a]*base[a];
            close(p.mean[axes[i]],mean,6*p.mean_diagnostics[axes[i]].batch_mc_se+1e-9,"conditional input-block mean independent oracle");
            for(size_t j=0;j<6;++j){double value=0;for(size_t a=0;a<4;++a)for(size_t b=0;b<4;++b)value+=transform[i][a]*covariance[a][b]*transform[j][b];close(p.covariance[axes[i]][axes[j]],value,6*p.covariance_diagnostics[axes[i]][axes[j]].batch_mc_se+1e-9,"all input-motion and inter-block covariances match independent oracle");}
        }
        for(size_t i=0;i<2;++i){close(p.node_probability[i],oracle.nodes[i],6*p.node_diagnostics[i].batch_mc_se,"structured scan node probability oracle");close(p.label_probability[i],oracle.labels[i],6*p.label_diagnostics[i].batch_mc_se,"structured scan label probability oracle");}
        close(p.cdf(0,0),oracle.cdf[0],6*p.cdfDiagnostic(0,0).batch_mc_se,"structured motion CDF oracle");close(p.cdf(7,0),oracle.cdf[1],6*p.cdfDiagnostic(7,0).batch_mc_se,"structured nonlinear input CDF oracle");close(p.cdf(8,0),.5,6*p.cdfDiagnostic(8,0).batch_mc_se,"uninformed orthogonal input CDF not contracted");
    }
    const auto wrong=rotatedChains(1,true);check(wrong.computed,"structured stale-order negative control completed");
    const double error=std::abs(wrong.covariance[0][7]-oracle.covariance[0][1])/wrong.covariance_diagnostics[0][7].batch_mc_se;
    check(error>8,"structured input scan also rejects stale-motion ordering");
    for(const std::vector<cl::InputMoveBlock>& invalid:std::vector<std::vector<cl::InputMoveBlock>>{{{1,2,1,1}},{{0,1,0,0}},{{0,1,0,0},{0,2,1,1}},{{0,3,0,1}},{{0,0,0,0},{0,2,1,1}}}) {
        cl::ConditionalBlockChain chain(rotatedNodes(),tiny_ids,true,invalid);check(!chain.start(0,{0,0},0),"incomplete, overlapping, empty or out-of-range input partitions reject");
    }
    auto missing=rotatedNodes(true);auto observed=std::make_shared<std::vector<std::vector<double>>>();auto build=missing[0].build;
    missing.resize(1);missing[0].probability=1;missing[0].build=[build,observed](const auto& u){observed->push_back(u);return build(u);};
    cl::ConditionalBlockChain local(missing,{},true,{{0,1,0,0},{1,2,1,1}});check(local.start(0,{.1,.2},0),"untouched-coordinate check starts");sc::Random random{719079};cl::BlockRecord r;
    check(local.scan(random,.2,false,r)&&observed->at(1)[1]==.2,"first block leaves all other innovations untouched");const auto first=observed->at(1);
    check(local.scan(random,.2,false,r)&&observed->at(2)[0]==first[0],"second block leaves initial innovation untouched");
    cl::ConditionalBlockChain global(rotatedNodes(),tiny_ids),whole(rotatedNodes(),tiny_ids,true,{{0,2,0,1}}),cached(rotatedNodes(),tiny_ids,true,{{0,1,0,0},{1,2,1,1}}),uncached(rotatedNodes(false,true),tiny_ids,false,{{0,1,0,0},{1,2,1,1}});
    check(global.start(0,{0,0},0)&&whole.start(0,{0,0},0)&&cached.start(0,{0,0},0)&&uncached.start(0,{0,0},0),"input-plan identity setup");sc::Random a{719081},b{719081},c{719083},d{719083};
    for(unsigned i=0;i<64;++i) {
        cl::BlockRecord x,y,v,w;check(global.scan(a,.8,true,x)&&whole.scan(b,.8,true,y)&&x.mean==y.mean&&x.covariance==y.covariance&&x.labels==y.labels&&x.node==y.node,"one full input block preserves original kernel and RNG exactly");
        check(cached.scan(c,.8,true,v,cl::ConditionalBlockChain::Order::FreshMotion,2,2,2)&&uncached.scan(d,.8,true,w,cl::ConditionalBlockChain::Order::FreshMotion,2,2,2)&&v.mean==w.mean&&v.covariance==w.covariance&&v.labels==w.labels&&v.node==w.node,"structured cache/uint64 storage order identity");
    }
    auto malformed=rotatedNodes()[0];malformed.input_innovations[1].begin=0;std::vector<cl::InputMoveBlock> sentinel_plan{{41,42,0,0}};
    check(!cl::inputMoveBlocks(malformed,8,sentinel_plan)&&sentinel_plan.size()==1&&sentinel_plan[0].begin==41,"malformed provenance publishes no partial plan");
    auto incompatible=rotatedNodes();incompatible[1].input_innovations[1].frame=2;
    cl::ConditionalBlockChain mismapped(incompatible,tiny_ids,true,{{0,1,0,0},{1,2,1,1}});check(!mismapped.start(0,{0,0},0),"node-specific coordinate provenance mismatch rejects");
    cl::BlockRecord sentinel;sentinel.mean[0]=42;sc::Random invalid_rng{719089},unchanged_rng=invalid_rng;
    check(!cached.scan(invalid_rng,.8,true,sentinel,cl::ConditionalBlockChain::Order::FreshMotion,0,1,0)&&sentinel.mean[0]==42&&invalid_rng.bits()==unchanged_rng.bits(),"invalid move budget consumes no randomness or output");
    auto regular=rotatedNodes(true);regular.resize(1);regular[0].probability=1;auto injected=regular;
    const auto original=regular[0].build;auto calls=std::make_shared<unsigned>(0);auto inject=std::make_shared<bool>(true);
    injected[0].build=[original,calls,inject](const auto& u){auto p=original(u);if(++*calls==3&&*inject)p.status=cl::BlockPointStatus::Invalid;return p;};
    cl::ConditionalBlockChain retry(injected,{},true,{{0,1,0,0},{1,2,1,1}}),reference(regular,{},true,{{0,1,0,0},{1,2,1,1}});
    check(retry.start(0,{0,0},0)&&reference.start(0,{0,0},0),"multi-move failure injection starts");sc::Random failure_rng{719091};
    check(!retry.scan(failure_rng,.2,false,sentinel,cl::ConditionalBlockChain::Order::FreshMotion,0,1,2)&&sentinel.mean[0]==42,"failure after an accepted first block publishes no compound result");
    *inject=false;sc::Random fresh{719093},same=fresh;cl::BlockRecord after,expected;
    check(retry.scan(fresh,.2,false,after)&&reference.scan(same,.2,false,expected)&&after.mean==expected.mean&&after.covariance==expected.covariance&&after.labels==expected.labels,"failed compound input move rolls back the full chain state");
    return error;
}
void alignedContracts(const TinyOracle& oracle) {
    cl::TrajectorySquare k(2);k[0][0]=.4;k[0][1]=k[1][0]=.3;k[1][1]=1.6;
    const auto metric=std::make_shared<const cl::FrozenInputMetric>(k,.8);check(metric->valid(),"non-diagonal frozen input metric");
    // Independently invert the 2x2 CN system and construct its matrix root.
    const double d=.25,s00=1+d*k[0][0],s01=d*k[0][1],s11=1+d*k[1][1],det=s00*s11-s01*s01;
    const Noise inverse{{{s11/det,-s01/det},{-s01/det,s00/det}}};
    const Noise l{{{std::sqrt(.4),0},{.3/std::sqrt(.4),std::sqrt(1.6-.09/.4)}}};
    Noise noise{};
    for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j) {
        double a=0,b=0;for(size_t q=0;q<2;++q){a+=inverse[i][q]*(double(q==j)-d*k[q][j]);b+=2*std::sqrt(d)*inverse[i][q]*l[q][j];}
        close(metric->a()[i][j],a,1e-13,"CN drift independent closed-form inverse");close(metric->b()[i][j],b,1e-13,"CN noise independent closed-form inverse");
        for(size_t q=0;q<2;++q)noise[i][j]+=metric->b()[i][q]*metric->b()[j][q];
    }
    for(const cl::Pair u:std::array<cl::Pair,3>{{{-.8,.4},{.2,1.1},{2,-1}}})for(const cl::Pair v:std::array<cl::Pair,2>{{{.3,-.5},{1.1,.9}}}) {
        cl::Pair forward{},reverse{};double pu=0,pv=0;
        for(size_t i=0;i<2;++i){forward[i]=v[i];reverse[i]=u[i];pu-=.5*u[i]*u[i];pv-=.5*v[i]*v[i];for(size_t j=0;j<2;++j){forward[i]-=metric->a()[i][j]*u[j];reverse[i]-=metric->a()[i][j]*v[j];}}
        close(pu+cl::LatentTrajectory::gaussianLog(forward,noise),pv+cl::LatentTrajectory::gaussianLog(reverse,noise),1e-12,"aligned proposal detailed balance for ORIGINAL N(0,I)");
    }
    cl::TrajectorySquare bad_a(2),bad_b(2);for(size_t i=0;i<2;++i){bad_a[i][i]=.6;for(size_t j=0;j<2;++j)bad_b[i][j]=.8*l[i][j];}double sym=0,stationary=0;
    check(!cl::inputMetricPriorAudit(bad_a,bad_b,sym,stationary),"negative control rejects scalar drift with fitted-covariance noise replacing original prior");
    auto indefinite=k;indefinite[0][0]=-1;check(!cl::FrozenInputMetric(indefinite,.8).valid(),"indefinite metric rejects without jitter or fallback");
    auto asymmetric=k;asymmetric[1][0]+=.1;check(!cl::FrozenInputMetric(asymmetric,.8).valid(),"asymmetric metric rejects");
    cl::InputPilotMoments pilot;check(pilot.add({2,-3})&&pilot.add({4,-1})&&pilot.add({3,-2})&&pilot.add({5,-4}),"streaming pilot accepts finite original input states");
    const std::array<cl::Pair,4> data{{{2,-3},{4,-1},{3,-2},{5,-4}}};cl::Pair mean{};Noise covariance{};
    for(const auto& x:data)for(size_t i=0;i<2;++i)mean[i]+=x[i]/4;
    for(const auto& x:data)for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)covariance[i][j]+=(x[i]-mean[i])*(x[j]-mean[j])/3;
    const auto fit=std::make_shared<const cl::FrozenInputMetric>(pilot.metric(),.8);check(fit->valid(),"pilot geometry frozen by owned value");
    for(size_t i=0;i<2;++i){close(pilot.mean()[i],mean[i],1e-14,"pilot mean independent batch formula");for(size_t j=0;j<2;++j)close(fit->metric()[i][j],.95*covariance[i][j]+.05*double(i==j),1e-13,"explicit proposal-only 5-percent prior regularisation");}
    const auto frozen=fit->a().values;check(!pilot.add({NAN,0})&&pilot.count()==4&&pilot.add({100,-100})&&fit->a().values==frozen,"bad pilot input is transactional and later pilot changes cannot adapt frozen kernel");
    cl::InputPilotMoments rank_zero;for(unsigned i=0;i<4;++i)check(rank_zero.add({9,-7}),"constant pilot retained, not deduplicated");
    const cl::FrozenInputMetric supported(rank_zero.metric(),.8);check(supported.valid()&&supported.b()[0][0]!=0&&supported.b()[1][1]!=0,"singular pilot retains every prior direction through explicit proposal regularisation");
    sc::Random random{729071};cl::Pair first{},second{};double cross=0;constexpr unsigned n=65536;
    for(unsigned draw=0;draw<n;++draw) {
        const std::vector<double> x{random.normal(),random.normal()};std::vector<double> next;
        check(fit->propose(x,random,next),"aligned Gaussian-reference sample");for(size_t i=0;i<2;++i){first[i]+=next[i]/n;second[i]+=next[i]*next[i]/n;}cross+=next[0]*next[1]/n;
    }
    for(size_t i=0;i<2;++i){close(first[i],0,6/std::sqrt(double(n)),"pilot mean is NOT the proposal's prior centre");close(second[i],1,6*std::sqrt(2./n),"fitted covariance is NOT substituted as the original prior");}
    close(cross,0,6/std::sqrt(double(n)),"original independent-Gaussian cross covariance preserved");
    const auto p=rotatedChains(1,false,metric);check(p.computed,"complete aligned nonlinear joint posterior");
    constexpr std::array<size_t,6> axes{0,7,8,9,10,13};const double z=1/std::sqrt(2.);
    const std::array<std::array<double,4>,6> transform{{{1,0,0,0},{0,1,0,0},{0,0,1,0},{0,z,z,0},{0,z,-z,0},{0,0,0,1}}};
    std::array<double,4> base{oracle.mean[0],oracle.mean[1],0,oracle.mean[2]};std::array<std::array<double,4>,4> c{};c[2][2]=1;
    constexpr std::array<size_t,3> map{0,1,3};for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)c[map[i]][map[j]]=oracle.covariance[i][j];
    for(size_t i=0;i<6;++i){double expected=0;for(size_t a=0;a<4;++a)expected+=transform[i][a]*base[a];close(p.mean[axes[i]],expected,6*p.mean_diagnostics[axes[i]].batch_mc_se+1e-9,"aligned complete scan mean oracle");
        for(size_t j=0;j<6;++j){double value=0;for(size_t a=0;a<4;++a)for(size_t b=0;b<4;++b)value+=transform[i][a]*c[a][b]*transform[j][b];close(p.covariance[axes[i]][axes[j]],value,6*p.covariance_diagnostics[axes[i]][axes[j]].batch_mc_se+1e-9,"aligned full joint input-motion covariance oracle");}}
    for(size_t i=0;i<2;++i){close(p.node_probability[i],oracle.nodes[i],6*p.node_diagnostics[i].batch_mc_se,"aligned node probability oracle");close(p.label_probability[i],oracle.labels[i],6*p.label_diagnostics[i].batch_mc_se,"aligned revisable label probability oracle");}
    close(p.cdf(0,0),oracle.cdf[0],6*p.cdfDiagnostic(0,0).batch_mc_se,"aligned motion CDF oracle");close(p.cdf(7,0),oracle.cdf[1],6*p.cdfDiagnostic(7,0).batch_mc_se,"aligned coupled-domain input CDF oracle");close(p.cdf(8,0),.5,6*p.cdfDiagnostic(8,0).batch_mc_se,"aligned uninformed direction CDF retained");
    cl::ConditionalBlockChain mixed(rotatedNodes(),tiny_ids,true,{{0,1,0,0},{1,2,1,1}},metric);check(!mixed.start(0,{0,0},0),"time partitions cannot silently combine with aligned full-history moves");
    cl::ConditionalBlockChain cached(rotatedNodes(),tiny_ids,true,{},metric),uncached(rotatedNodes(false,true),tiny_ids,false,{},metric);
    check(cached.start(0,{0,0},0)&&uncached.start(0,{0,0},0),"aligned ID/cache identity starts");sc::Random ra{729073},rb=ra;
    for(unsigned i=0;i<64;++i){cl::BlockRecord x,y;check(cached.scan(ra,.8,true,x,cl::ConditionalBlockChain::Order::FreshMotion,2,2)&&uncached.scan(rb,.8,true,y,cl::ConditionalBlockChain::Order::FreshMotion,2,2)&&x.mean==y.mean&&x.covariance==y.covariance&&x.node==y.node&&x.labels==y.labels,"aligned uint64 storage/cache identity");}
}
void coverageContracts() {
    std::vector<std::vector<cl::BlockRecord>> records(2);
    for(auto& chain:records)for(unsigned i=0;i<64;++i){cl::BlockRecord r;r.covariance[0][0]=1;r.mean[6]=i%2?1:-1;r.node=i%2;r.labels=i%2;chain.push_back(r);}
    const auto p=cl::summarizeBlocks(records,2,1);check(p.computed,"analytic Gaussian/atom coverage posterior");
    std::array<double,15> truth{};truth[6]=-1;
    const auto a=cl::blockCoverageDiagnostic(p,truth,17),b=cl::blockCoverageDiagnostic(p,truth,17);
    check(a.computed&&b.computed&&a.joint_bonferroni_covered,"complete coverage diagnostic on analytic law");
    close(a.axes[0].left,.5,1e-14,"analytic Gaussian left CDF");close(a.axes[0].right,.5,1e-14,"analytic Gaussian right CDF");
    close(a.axes[0].lower,-1.959963984540054,1e-12,"analytic normal lower quantile");close(a.axes[0].upper,1.959963984540054,1e-12,"analytic normal upper quantile");
    check(a.axes[0].covered&&a.axes[6].covered,"quantile endpoints include exact atoms");
    close(a.axes[6].left,0,0,"atom left mass");close(a.axes[6].right,.5,0,"atom inclusive mass");
    close(a.axes[6].pit,.5*a.axes[6].randomizer,1e-15,"randomized PIT includes exact atom interval");
    for(size_t i=0;i<15;++i){close(a.axes[i].pit,b.axes[i].pit,0,"same history auxiliary uniform shared across repeats");}
    check(std::string(a.axes[0].tail_screen)=="constant_cdf_unassessed","constant CDF is not promoted by a zero batch error");
    std::vector<std::vector<double>> pit(2);
    for(size_t c=0;c<2;++c)for(const auto& r:records[c])pit[c].push_back(r.mean[6]<=-1?a.axes[6].randomizer:0);
    close(a.axes[6].pit_metric.batch_mc_se,cl::blockMetric(pit).batch_mc_se,0,"PIT Monte Carlo error uses correlated left/right functional");
    truth[0]=3;const auto outside=cl::blockCoverageDiagnostic(p,truth,17);check(outside.computed&&!outside.axes[0].covered&&!outside.joint_bonferroni_covered,"known normal tail excludes truth without altering interval");
    truth[0]=NAN;check(!cl::blockCoverageDiagnostic(p,truth,17).computed,"nonfinite truth cannot publish partial coverage");
    check(!cl::blockCoverageDiagnostic({},std::array<double,15>{},17).computed,"unavailable posterior stays unavailable");
}
void contracts() {
    coverageContracts();
    const auto a=oracle(2048),b=oracle(4096);
    const double structured_wrong_order_error=structuredContracts(b);
    alignedContracts(b);
    for(size_t i=0;i<3;++i){close(a.mean[i],b.mean[i],1e-9,"tiny oracle quadrature refinement");for(size_t j=0;j<3;++j)close(a.covariance[i][j],b.covariance[i][j],1e-9,"tiny joint covariance oracle refinement");}
    for(unsigned n=0;n<2;++n)for(double u:{-1.,.4,1.5})for(unsigned mask=0;mask<4;++mask) {
        auto p=tinyPoint(n,{u});cl::BlockMotionConditional conditional;check(conditional.prepare(std::move(p.point),mask,faults()),"exact motion conditional");const auto expected=branch(n,u,mask);
        close(conditional.log_likelihood,expected.log_likelihood,1e-11,"motion marginal likelihood independent scalar integral");
        close(conditional.mean[0],expected.mean,1e-12,"conditional motion mean independent scalar oracle");close(conditional.covariance[0][0],expected.variance,1e-12,"Joseph conditional covariance exact without jitter");
        for(size_t bit=0;bit<2;++bit){double ratio=0;check(conditional.labelLogRatio(bit,faults(),ratio),"collapsed label ratio");close(ratio,branch(n,u,mask^(1U<<bit)).log_likelihood-expected.log_likelihood,1e-11,"collapsed label ratios independent analytic oracle");}
        for(unsigned next=0;next<4;++next){double ratio=0;check(conditional.labelSetLogRatio(next,faults(),ratio),"joint collapsed label ratio");close(ratio,branch(n,u,next).log_likelihood-expected.log_likelihood,1e-11,"all paired assignments use complete marginal likelihood");}
        if(n==0&&u==.4&&mask==1) {
            sc::Random random{710069};double sum=0,second=0;
            for(unsigned i=0;i<8192;++i){cl::BlockMotionDraw draw;check(conditional.draw(random,draw),"joint conditional Matheron draw");sum+=draw.output[0]/8192;second+=std::pow(draw.output[0]-expected.mean,2)/8192;
                for(size_t k=0;k<2;++k)for(size_t axis=0;axis<2;++axis)close(draw.predicted[k][axis],conditional.point.packets[k].offset[axis]+conditional.point.packets[k].h[axis][0]*draw.output[0],1e-10,"label prediction and output use SAME motion sample");}
            close(sum,expected.mean,6*std::sqrt(expected.variance/8192),"conditional draw mean");close(second,expected.variance,6*expected.variance*std::sqrt(2./8192),"conditional draw variance");
        }
    }
    // Exact two-block data-augmentation label transition, integrated over m.
    // Detailed balance is an independent stationary-law check, not a mixing
    // claim. Full scan invariance additionally uses the pCN identity below.
    std::array<double,4> probability{};std::array<std::array<double,4>,4> transition{};double z=0;
    for(unsigned mask=0;mask<4;++mask){probability[mask]=std::exp(branch(0,.3,mask).log_likelihood+cl::blockLabelPrior(mask,2,faults()));z+=probability[mask];}
    for(double& v:probability)v/=z;
    constexpr unsigned panels=8192;constexpr double dm=16./panels;
    for(unsigned old=0;old<4;++old)for(unsigned j=0;j<=panels;++j) {
        const double m=-8+j*dm;const auto c=branch(0,.3,old);const double density=std::exp(-.5*std::pow(m-c.mean,2)/c.variance)/std::sqrt(2*sc::pi*c.variance);
        const double w=dm/3*(j==0||j==panels?1:j%2?4:2)*density;const auto p=tinyPoint(0,{.3}).point;
        std::array<double,2> bad{};
        for(unsigned k=0;k<2;++k){const auto& packet=p.packets[k];const cl::Pair error{packet.observed[0]-packet.offset[0]-packet.h[0][0]*m,packet.observed[1]-packet.offset[1]-packet.h[1][0]*m};
            const double lg=std::log(.75)+cl::LatentTrajectory::gaussianLog(error,packet.camera),lb=std::log(.25)+cl::LatentTrajectory::gaussianLog(error,faults().covariance);bad[k]=std::exp(lb-cl::LatentTrajectory::logAdd(lg,lb));}
        for(unsigned next=0;next<4;++next)transition[old][next]+=w*((next&1)?bad[0]:1-bad[0])*((next&2)?bad[1]:1-bad[1]);
    }
    for(unsigned i=0;i<4;++i){double mass=0;for(unsigned j=0;j<4;++j){mass+=transition[i][j];close(probability[i]*transition[i][j],probability[j]*transition[j][i],1e-9,"label kernel exact detailed balance");}close(mass,1,1e-9,"label transition normalization");}
    for(double step:{.2,.8})for(double u:{-1.,.2,2.})for(double v:{-.7,.4}) {
        const double rho=std::sqrt(1-step*step),left=-.5*u*u-.5*std::pow((v-rho*u)/step,2),right=-.5*v*v-.5*std::pow((u-rho*v)/step,2);
        close(left,right,1e-12,"pCN prior reversibility; only collapsed likelihood belongs in MH ratio");
    }
    const auto posterior=cl::summarizeBlocks(tinyChains(),2,2);check(posterior.computed,"tiny joint chain summary");
    constexpr std::array<size_t,3> axes{0,7,13};
    for(size_t i=0;i<3;++i){close(posterior.mean[axes[i]],b.mean[i],6*posterior.mean_diagnostics[axes[i]].batch_mc_se+1e-9,"complete scan mean exact oracle");for(size_t j=0;j<3;++j)close(posterior.covariance[axes[i]][axes[j]],b.covariance[i][j],6*posterior.covariance_diagnostics[axes[i]][axes[j]].batch_mc_se+1e-9,"complete scan full joint covariance exact oracle");}
    for(size_t i=0;i<2;++i){close(posterior.node_probability[i],b.nodes[i],6*posterior.node_diagnostics[i].batch_mc_se,"joint node probabilities need no external evidence estimator");close(posterior.label_probability[i],b.labels[i],6*posterior.label_diagnostics[i].batch_mc_se,"all fault labels remain revisable");}
    const auto cdf_metric=[](const cl::BlockPosterior& p,size_t axis) {
        std::vector<std::vector<double>> values(p.chains.size());
        for(size_t c=0;c<p.chains.size();++c)for(const auto& r:p.chains[c])values[c].push_back(axis<6?.5*std::erfc(r.mean[axis]/std::sqrt(2*r.covariance[axis][axis])):double(r.mean[axis]<=0));
        return cl::blockMetric(values);
    };
    close(posterior.cdf(0,0),b.cdf[0],6*cdf_metric(posterior,0).batch_mc_se,"conditional Gaussian CDF retains within-motion uncertainty");close(posterior.cdf(7,0),b.cdf[1],6*cdf_metric(posterior,7).batch_mc_se,"input marginal CDF tiny oracle");
    for(size_t axis:{0U,7U}) {
        const auto expected=cdf_metric(posterior,axis),actual=posterior.cdfDiagnostic(axis,0);
        close(actual.split_rhat,expected.split_rhat,0,"CDF diagnostic independent record construction");
        close(actual.batch_mc_se,expected.batch_mc_se,0,"CDF Monte Carlo error is not physical uncertainty");
    }
    close(posterior.cdf(13,-.1)-posterior.cdf(13,-.1,false),posterior.node_probability[0],1e-12,"left/right CDF preserves discrete prior-node mass for randomized PIT");
    check(!std::isfinite(posterior.cdfDiagnostic(15,0).split_rhat)&&!std::isfinite(cl::BlockPosterior{}.cdfDiagnostic(0,0).split_rhat),"invalid CDF diagnostic cannot report convergence");
    const auto wrong=cl::summarizeBlocks(tinyChains(true),2,2);check(wrong.computed,"wrong-order negative control completed");double mismatch=0;
    const auto collapsed=cl::summarizeBlocks(tinyChains(false,false,4),2,2);check(collapsed.computed,"collapsed-label complete scan");
    for(size_t i=0;i<3;++i){close(collapsed.mean[axes[i]],b.mean[i],6*collapsed.mean_diagnostics[axes[i]].batch_mc_se+1e-9,"collapsed-label full scan mean oracle");for(size_t j=0;j<3;++j)close(collapsed.covariance[axes[i]][axes[j]],b.covariance[i][j],6*collapsed.covariance_diagnostics[axes[i]][axes[j]].batch_mc_se+1e-9,"collapsed-label full scan covariance oracle");}
    for(size_t i=0;i<2;++i){close(collapsed.node_probability[i],b.nodes[i],6*collapsed.node_diagnostics[i].batch_mc_se,"collapsed scan node probability oracle");close(collapsed.label_probability[i],b.labels[i],6*collapsed.label_diagnostics[i].batch_mc_se,"collapsed scan fault probability oracle");}
    close(collapsed.cdf(0,0),b.cdf[0],6*cdf_metric(collapsed,0).batch_mc_se,"collapsed scan motion CDF oracle");close(collapsed.cdf(7,0),b.cdf[1],6*cdf_metric(collapsed,7).batch_mc_se,"collapsed scan input CDF oracle");
    const auto paired=cl::summarizeBlocks(tinyChains(false,false,2,2),2,2);check(paired.computed,"paired-label complete scan");
    for(size_t i=0;i<3;++i){close(paired.mean[axes[i]],b.mean[i],6*paired.mean_diagnostics[axes[i]].batch_mc_se+1e-9,"paired-label scan mean oracle");for(size_t j=0;j<3;++j)close(paired.covariance[axes[i]][axes[j]],b.covariance[i][j],6*paired.covariance_diagnostics[axes[i]][axes[j]].batch_mc_se+1e-9,"paired-label full covariance oracle");}
    for(size_t i=0;i<2;++i){close(paired.node_probability[i],b.nodes[i],6*paired.node_diagnostics[i].batch_mc_se,"paired scan node probability oracle");close(paired.label_probability[i],b.labels[i],6*paired.label_diagnostics[i].batch_mc_se,"paired scan label probability oracle");}
    close(paired.cdf(0,0),b.cdf[0],6*cdf_metric(paired,0).batch_mc_se,"paired scan motion CDF oracle");close(paired.cdf(7,0),b.cdf[1],6*cdf_metric(paired,7).batch_mc_se,"paired scan input CDF oracle");
    for(double p:{0.,1.}) {
        auto nodes=tinyNodes();for(auto& n:nodes)n.faults.probability=p;
        cl::ConditionalBlockChain fixed(nodes,tiny_ids);check(fixed.start(0,{0},p==0?0:3),"degenerate paired label prior starts");sc::Random rng{710081};
        for(unsigned i=0;i<32;++i){cl::BlockRecord r;check(fixed.scan(rng,.8,true,r,cl::ConditionalBlockChain::Order::FreshMotion,2,2)&&r.labels==(p==0?0U:3U),"pair update respects exact zero/one label prior without invalid alternatives");}
    }
    for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j){const double se=wrong.covariance_diagnostics[axes[i]][axes[j]].batch_mc_se;if(se>0)mismatch=std::max(mismatch,std::abs(wrong.covariance[axes[i]][axes[j]]-b.covariance[i][j])/se);}
    check(mismatch>8,"tiny oracle MUST reject stale-motion scan order");
    cl::ConditionalBlockChain first(tinyNodes(),tiny_ids),reordered(tinyNodes(false,true),tiny_ids),uncached(tinyNodes(),tiny_ids,false);
    check(first.start(0,{0},0)&&reordered.start(0,{0},0)&&uncached.start(0,{0},0),"ID remapping/cache setup");sc::Random ra{710073},rb{710073},rc{710073};
    for(unsigned i=0;i<64;++i){cl::BlockRecord x,y,z;const unsigned moves=i%2?4:0,width=i%3?1:2;check(first.scan(ra,.8,true,x,cl::ConditionalBlockChain::Order::FreshMotion,moves,width)&&reordered.scan(rb,.8,true,y,cl::ConditionalBlockChain::Order::FreshMotion,moves,width)&&uncached.scan(rc,.8,true,z,cl::ConditionalBlockChain::Order::FreshMotion,moves,width)&&x.mean==y.mean&&x.covariance==y.covariance&&x.labels==y.labels&&x.node==y.node,"arrival/storage order remaps through uint64 IDs bit-exactly");check(x.mean==z.mean&&x.covariance==z.covariance&&x.labels==z.labels&&x.node==z.node,"exact conditional reuse changes neither RNG consumption nor chain law");}
    check(first.audit.conditional_cache_hits>0&&first.audit.point_evaluations<uncached.audit.point_evaluations,"reuse avoids only provably unchanged conditionals");
    auto duplicate=tinyNodes();duplicate[0].build=[](const auto& u){auto p=tinyPoint(0,u);p.point.packets[1].sequence=p.point.packets[0].sequence;return p;};
    cl::ConditionalBlockChain invalid(duplicate,tiny_ids);check(!invalid.start(0,{0},0),"duplicate IDs invalidate whole chain");
    auto stale=tinyNodes();stale[0].build=[](const auto& u){auto p=tinyPoint(0,u);++p.point.packets[1].sequence;return p;};
    cl::ConditionalBlockChain stale_chain(stale,tiny_ids);check(!stale_chain.start(0,{0},0),"stale/unknown IDs reject rather than relabel faults");
    auto failing=tinyNodes();auto calls=std::make_shared<unsigned>(0);
    failing[0].build=[calls](const auto& u){auto p=tinyPoint(0,u);if(++*calls>1)p.status=cl::BlockPointStatus::Invalid;return p;};
    cl::ConditionalBlockChain fails(failing,tiny_ids);check(fails.start(0,{0},0),"failure injection starts valid");cl::BlockRecord sentinel;sentinel.mean[0]=42;sc::Random bad_random{710077};
    check(!fails.scan(bad_random,.2,false,sentinel)&&sentinel.mean[0]==42,"failed scan publishes no partial record or shortened successful sample");
    const auto prior=cl::summarizeBlocks(tinyChains(false,true),2,0);check(prior.computed,"no-observation conditional chain");
    close(prior.mean[0],0,1e-9,"no-observation Gaussian motion mean exact");close(prior.covariance[0][0],1,1e-9,"no-observation motion variance not contracted");
    const double phi=std::exp(-8)/std::sqrt(2*sc::pi),mass=std::erf(4/std::sqrt(2.)),variance=1-8*phi/mass;
    close(prior.mean[7],0,6*prior.mean_diagnostics[7].batch_mc_se,"no-observation input prior mean");close(prior.covariance[7][7],variance,6*prior.covariance_diagnostics[7][7].batch_mc_se,"declared-domain prior variance, not a replacement bounded prior");
    close(posterior.quantile(13,.025),-.1,0,"gain quantile preserves exact lower atom");close(posterior.quantile(13,.975),.1,0,"gain quantile preserves exact upper atom");
    const auto constant=cl::blockMetric({std::vector<double>(128,.1),std::vector<double>(128,.1)});check(constant.constant&&constant.split_rhat==1&&constant.batch_mc_se==0,"constant estimators cannot acquire spurious R-hat from summation rounding");
    // Full-width label/ID contract, without (1 << 64) undefined behavior.
    auto wide=tinyPoint(0,{0},true).point;
    for(unsigned i=0;i<64;++i){cl::CollapsedMotionPoint::Packet packet;packet.sequence=9007199254741101ULL+i;packet.h={std::vector<double>{0},std::vector<double>{0}};packet.camera={{{.04,0},{0,.04}}};wide.packets.push_back(packet);}
    fillJoint(wide);std::vector<uint64_t> wide_ids;for(const auto& packet:wide.packets)wide_ids.push_back(packet.sequence);
    cl::BlockNode wide_node{1,0,faults(),[wide](const auto& u){cl::BlockPoint p;if(u.empty()){p.status=cl::BlockPointStatus::Valid;p.point=wide;}return p;}};
    cl::ConditionalBlockChain wide_chain({wide_node},wide_ids);check(wide_chain.start(0,{},uint64_t(1)<<63),"bit 63 and IDs above 2^53 retain exact identity");
    cl::BlockRecord wide_record;sc::Random wide_random{710079};check(wide_chain.scan(wide_random,.2,true,wide_record)&&wide_record.labels==(uint64_t(1)<<63),"full-width label refresh does not truncate the conditioning history");
    for(unsigned i=0;i<64;++i)check(wide_chain.scan(wide_random,.2,true,wide_record,cl::ConditionalBlockChain::Order::FreshMotion,1,2),"paired label wraparound through bit 63 stays defined");
    check(wide_chain.audit.collapsed_pair_attempts==64,"every scheduled canonical pair visited, including wraparound");
    // Compare actual original-scene conditionals against the established dense
    // joint conditioning and observation-precision implementations.
    const auto original_fixture=sc::generate(4,990901,sc::Profile::StochasticDrift);
    for(bool correlated:{false,true})for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior) {
        auto s=settings();if(correlated)for(size_t i=0;i<4;++i)for(size_t j=0;j<6;++j)s.initial_motion_input_cross[i][j]=.25*sc::loading()[i][0]*sc::continuousLoading()[j][0];
        cl::LatentTrajectory model(s,scenario,node,sc::nominal(0));
        for(unsigned end=2;end<=4;end+=2){check(model.declare(sc::plan(end)),"dense original oracle declaration");for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"dense original oracle prediction");for(unsigned i=end-1;i<=end;++i)check(model.update(original_fixture.records[i-1],sc::time(end)),"dense original oracle raw admission");}
        const auto source=cl::originalBlockNode(model,scenario.weight*node.weight);
        const auto provenance=model.inputInnovationBlocks();check(provenance.size()==model.grid().size()&&provenance.back().end==source.input_dimension,"original independent-root provenance covers every frame and input coordinate");
        std::vector<cl::InputMoveBlock> partition;check(cl::inputMoveBlocks(source,2,partition)&&partition.front().first_frame==0&&partition.front().last_frame==0,"initial uncertainty never merges into a time-local process block");
        std::vector<double> full;cl::LatentTrajectory::Evaluation zero;
        check(model.evaluate(std::vector<double>(model.dimension()),zero,false),"original zero-innovation reference");
        cl::CollapsedMotionModel collapsed_model(model);
        for(const auto& block:provenance)for(size_t k=block.begin;k<block.end;++k) {
            std::vector<double> u(source.input_dimension);u[k]=.001;cl::LatentTrajectory::Evaluation shifted;
            check(collapsed_model.expand(u,full)&&model.evaluate(full,shifted,false),"input provenance expanded in ORIGINAL Gaussian coordinates");double response=0;
            for(size_t axis=5;axis<11;++axis)response+=std::pow(shifted.path[block.frame][axis]-zero.path[block.frame][axis],2);
            check(response>0,"metadata frame is an actual non-null input innovation");
            for(size_t frame=0;frame<model.grid().size();++frame)for(size_t axis=5;axis<11;++axis)
                close(shifted.path[frame][axis]-zero.path[frame][axis],frame<block.frame?0:shifted.path[block.frame][axis]-zero.path[block.frame][axis],1e-15,"innovation affects its own and subsequent frames, never an earlier input");
        }
        for(double displacement:{0.,.1})for(uint64_t mask:{0ULL,5ULL,15ULL}) {
            const auto point=source.build(std::vector<double>(source.input_dimension,displacement));check(point.status==cl::BlockPointStatus::Valid,"original fixed input supported");
            cl::BlockMotionConditional motion;check(motion.prepare(point.point,mask,model.faultModel()),"original conditional motion prepared");
            cl::MotionPrecision precision;check(precision.rebuild(point.point,model.faultModel(),mask),"established independent observation precision");
            close(motion.log_likelihood,precision.log_likelihood,1e-9,"original motion marginal evidence dense agreement");
            cl::MotionBranch old{point.point.joint_mean,point.point.joint_covariance,0,mask};
            for(size_t i=0;i<point.point.packets.size();++i){cl::MotionBranch next;check(cl::conditionMotionPacket(point.point,old,i,(mask>>i)&1?model.faultModel().covariance:point.point.packets[i].camera,next),"established dense Gaussian conditioning");old=std::move(next);}
            for(size_t i=0;i<6;++i){close(motion.mean[i],old.mean[i],1e-9,"all original motion outputs dense mean agreement");for(size_t j=0;j<6;++j)close(motion.covariance[i][j],old.covariance[i][j],1e-10,"all original motion cross-covariances dense agreement");}
        }
    }
    check(!cl::summarizeBlocks({{}},2,2).computed,"incomplete chains never report success");
    std::cout<<json{{"case","conditional_block_contracts"},{"checks",checks},{"oracle_mean",b.mean},{"sample_mean",{posterior.mean[0],posterior.mean[7],posterior.mean[13]}},
        {"oracle_input_motion_covariance",b.covariance[0][1]},{"sample_input_motion_covariance",posterior.covariance[0][7]},
        {"wrong_order_input_motion_covariance",wrong.covariance[0][7]},{"wrong_order_max_covariance_error_in_batch_SE",mismatch},
        {"structured_wrong_order_input_motion_covariance_error_in_batch_SE",structured_wrong_order_error},
        {"node_probability",posterior.node_probability},{"label_probability",posterior.label_probability},{"confidence_qualified",false}}.dump()<<'\n';
}
cl::ContinuousInputSettings settings() {
    cl::ContinuousInputSettings s;s.declared=true;s.faults=sc::settings().faults;const auto a=sc::continuousLoading(),b=sc::driftLoading();
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<2;++k){s.initial_covariance[i][j]+=a[i][k]*a[j][k];s.walk_density_covariance[i][j]+=b[i][k]*b[j][k];}
    return s;
}
json metricJson(const cl::BlockMetric& m){return {{"classical_split_rhat",m.split_rhat},{"split_rhat_finite",std::isfinite(m.split_rhat)},{"batch_mean_mc_se_diagnostic",m.batch_mc_se},{"batch_mean_ess_diagnostic",m.batch_ess},{"lag_one_correlation",m.lag_one},{"constant_estimator",m.constant}};}
json fixtureDescription(unsigned steps,uint64_t seed,bool missing) {
    const auto fixture=sc::generate(steps,seed,missing?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);
    uint64_t fingerprint=14695981039346656037ULL,truth=14695981039346656037ULL;sc::hashFixture(fingerprint,fixture);
    for(const auto& x:fixture.truth)for(double v:x)sc::hashWord(truth,std::bit_cast<uint64_t>(v));
    json raw=json::array(),excluded=json::array(),arrivals=json::array();
    for(const auto& r:fixture.records){(r.evidence==cl::Evidence::RawRetained?raw:excluded).push_back(r.packet.sequence);arrivals.push_back({{"packet_id",r.packet.sequence},{"start_us",r.packet.start_us},{"end_us",r.packet.end_us},{"arrival_us",r.packet.arrival_us},{"raw_retained",r.evidence==cl::Evidence::RawRetained}});}
    return {{"schema_version",1},{"case","original_stochastic_fixture_description"},{"steps",steps},{"seed",seed},{"profile",missing?"missing":"drift"},{"stimulus_fnv1a64",std::to_string(fingerprint)},{"truth_fnv1a64",std::to_string(truth)},
        {"packet_ids",raw},{"exogenous_missing_ids",excluded},{"declared_arrivals",arrivals},{"state_names",sc::names},{"final_truth",fixture.truth.back()},{"sampling_performed",false},{"truth_used_to_select_kernel",false}};
}
void fixtureDescriptionContracts() {
    for(unsigned steps:{4U,16U,64U})for(uint64_t seed:{uint64_t(990902),UINT64_MAX}){
        const auto a=fixtureDescription(steps,seed,false),b=fixtureDescription(steps,seed,true);
        check(a.at("truth_fnv1a64")==b.at("truth_fnv1a64")&&a.at("final_truth")==b.at("final_truth"),"missing profile does not change generated truth");
        check(a.at("packet_ids").size()==steps&&b.at("packet_ids").size()==steps-(steps>=12?6:0),"fixture gap keeps physical packet identities, not contiguous relabeling");
        for(unsigned i=1;i<=steps;++i){const auto& x=a.at("declared_arrivals")[i-1];const auto& y=b.at("declared_arrivals")[i-1];check(x.at("packet_id")==i&&y.at("packet_id")==i,"description preserves every packet identity");check(y.at("arrival_us")==sc::time(i%2?i+1:i),"description preserves delayed two-frame arrivals");check(y.at("raw_retained")==!(i>=7&&i<=12),"description exogenous gap is explicit");}
        check(a.at("sampling_performed")==false&&b.at("sampling_performed")==false,"fixture preflight neither samples nor tunes a kernel");
    }
    std::cout<<json{{"case","stochastic_fixture_description_contracts"},{"checks",checks},{"passed",true}}.dump()<<'\n';
}
void faultContextReplay(const std::string& path,bool joint_blocks=false) {
    const auto begin=std::chrono::steady_clock::now();std::ifstream file(path);check(bool(file),"context replay file unavailable");const json raw=json::parse(file);
    const auto steps=cl::contextUnsigned(raw.at("steps")),seed=cl::contextUnsigned(raw.at("seed"));
    check(steps>=4&&steps<=64&&steps%2==0,"context source steps out of contract");
    check(raw.at("profile")=="drift"||raw.at("profile")=="missing","context source profile unknown");
    const auto fixture=sc::generate(unsigned(steps),seed,raw.at("profile")=="missing"?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);
    uint64_t fingerprint=14695981039346656037ULL;sc::hashFixture(fingerprint,fixture);std::vector<cl::BlockNode> nodes;std::vector<uint64_t> ids;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior) {
        cl::LatentTrajectory model(settings(),scenario,node,sc::nominal(0));
        for(unsigned end=2;end<=steps;end+=2){check(model.declare(sc::plan(end)),"context capture plan");for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"context prediction");for(unsigned i:{end,end-1})check(model.update(fixture.records[i-1],sc::time(end)),"context evidence admission");}
        nodes.push_back(cl::originalBlockNode(model,scenario.weight*node.weight,true));
        if(ids.empty())for(const auto& r:model.records())if(r.evidence==cl::Evidence::RawRetained)ids.push_back(r.packet.sequence);
    }
    auto result=cl::replayFaultContext(raw,nodes,ids,fingerprint,joint_blocks);result["source_path"]=path;result["steps"]=steps;result["seed"]=seed;result["state_names"]=sc::names;
    result["elapsed_s"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();std::cout<<result.dump()<<'\n';
}
json coverageJson(const cl::BlockPosterior& p,const std::array<double,15>& truth,uint64_t seed) {
    const auto d=cl::blockCoverageDiagnostic(p,truth,seed);json axes=json::array();
    if(d.computed)for(size_t i=0;i<15;++i){const auto& a=d.axes[i];axes.push_back({{"name",sc::names[i]},{"truth",a.truth},{"lower_025",a.lower},{"upper_975",a.upper},{"covered",a.covered},
        {"cdf_left",a.left},{"cdf_right",a.right},{"pit_uniform",a.randomizer},{"randomized_pit",a.pit},{"left_metric",metricJson(a.left_metric)},{"right_metric",metricJson(a.right_metric)},
        {"pit_metric",metricJson(a.pit_metric)},{"tail_screen_diagnostic",a.tail_screen}});}
    return {{"schema_version",1},{"computed",d.computed},{"reason",d.reason},{"axes",axes},{"joint_bonferroni_covered",d.computed?json(d.joint_bonferroni_covered):json(nullptr)},
        {"joint_axes",{0,1,2,3,6}},{"joint_marginal_tail_probability",.005},{"pit_rng_seed",std::to_string(seed^0x733A02F99C1421ULL)},
        {"batch_SE_multiplier_diagnostic_not_bound",3},{"MC_error_or_coverage_qualified",false}};
}
void jointExperiment(const std::vector<cl::JointMarginalNode>& nodes,const sc::Fixture& fixture,unsigned steps,unsigned draws,unsigned warmup,unsigned chains,unsigned period,unsigned trials,uint64_t seed,bool missing,uint64_t sample_seed,bool coverage,bool reference,bool reference_bad,bool temperature,bool exchanges,const std::vector<double>& beta) {
    const auto start=std::chrono::steady_clock::now();const uint64_t initial_seed=sample_seed^0x71921ULL;
    uint64_t fingerprint=14695981039346656037ULL;sc::hashFixture(fingerprint,fixture);
    cl::JointMarginalChain prototype(nodes);const auto ids=prototype.ids();
    std::vector<std::vector<cl::BlockRecord>> records(chains);
    std::vector<std::vector<std::vector<double>>> responsibilities(ids.size(),std::vector<std::vector<double>>(chains));
    json audits=json::array(),failures=json::array(),summaries=json::array(),traces=json::array();uint64_t stream_gap=0;
    if(temperature)check(cl::temperatureStreamAudit(sample_seed,chains,beta.size(),seed,stream_gap),"temperature role/data stream reservations overlap; no automatic reseeding");
    for(unsigned c=0;c<chains;++c) {
        if(temperature) {
            cl::TemperedJointLadder ladder(nodes,beta,exchanges);json trace=json::array();cl::TemperatureBridgeAudit warm;
            if(!ladder.start(sample_seed,c))failures.push_back({{"chain",c},{"iteration",nullptr},{"reason",ladder.reason}});
            else for(unsigned i=0;i<warmup+draws;++i) {
                if(i==warmup)warm=ladder.audit;
                cl::JointMarginalRecord r;
                if(!ladder.scan(i%period==0,trials,r)){failures.push_back({{"chain",c},{"iteration",i},{"reason",ladder.reason}});break;}
                if(i>=warmup){records[c].push_back(r.sample);for(size_t b=0;b<ids.size();++b)responsibilities[b][c].push_back(r.fault_probability[b]);}
                std::vector<size_t> node;std::vector<double> likelihood;
                for(const auto& cell:ladder.replicas()){node.push_back(cell.node());likelihood.push_back(cell.logLikelihood());}
                trace.push_back({{"iteration",i},{"retained",i>=warmup},{"cold_state",r.sample.mean},{"cold_node",r.sample.node},{"cold_labels",std::to_string(r.sample.labels)},{"cold_fault_probability",r.fault_probability},{"walker_by_replica",ladder.walkers()},{"node_by_replica",node},{"untempered_log_likelihood_by_replica",likelihood}});
            }
            json cells=json::array();uint64_t evaluations=0;
            for(size_t r=0;r<ladder.replicas().size();++r) {
                const auto& a=ladder.replicas()[r].audit;evaluations+=a.evaluations;
                cells.push_back({{"replica",r},{"beta",beta[r]},{"initial_rng_seed",std::to_string(cl::temperatureRoleSeed(sample_seed,c,32+r))},{"sampling_rng_seed",std::to_string(cl::temperatureRoleSeed(sample_seed,c,r))},
                    {"scans",a.scans},{"target_evaluations",a.evaluations},{"domain_rejections",a.domain_rejections},{"ellipse_trials",a.ellipse_trials},{"node_changes",a.node_changes},{"mean_absolute_accepted_angle",a.scans?json(a.absolute_angle/a.scans):json(nullptr)},{"mean_squared_joint_jump",a.scans?json(a.squared_jump/a.scans):json(nullptr)}});
            }
            audits.push_back({{"chain",c},{"retained",records[c].size()},{"scans",ladder.audit.scans},{"target_evaluations",evaluations},{"failed_local_evaluations",ladder.audit.failed_local_evaluations},{"failures",ladder.audit.failures},
                {"swap_rng_seed",std::to_string(cl::temperatureRoleSeed(sample_seed,c,64))},{"cold_output_rng_seed",std::to_string(cl::temperatureRoleSeed(sample_seed,c,65))},
                {"swap_attempts",ladder.audit.swap_attempts},{"swap_accepts",ladder.audit.swap_accepts},{"walker_round_trips",ladder.audit.walker_round_trips},
                {"warmup_swap_attempts",warm.swap_attempts},{"warmup_swap_accepts",warm.swap_accepts},{"warmup_walker_round_trips",warm.walker_round_trips},{"replicas",cells}});
            traces.push_back({{"chain",c},{"rows",trace}});continue;
        }
        cl::JointMarginalChain chain(nodes);std::vector<double> z(nodes[0].problem.dimension+nodes[0].auxiliary_dimension);sc::Random initial{initial_seed+c};
        if(c>1)for(double& v:z)v=.2*initial.normal();
        sc::Random random{sample_seed+c*0x7a1fULL};
        if(!chain.start(c%nodes.size(),z))failures.push_back({{"chain",c},{"iteration",nullptr},{"reason",chain.reason}});
        else for(unsigned i=0;i<warmup+draws;++i) {
            cl::JointMarginalRecord r;
            if(!chain.scan(random,i%period==0,trials,r)){failures.push_back({{"chain",c},{"iteration",i},{"reason",chain.reason}});break;}
            if(i>=warmup){records[c].push_back(r.sample);for(size_t b=0;b<ids.size();++b)responsibilities[b][c].push_back(r.fault_probability[b]);}
        }
        const auto& a=chain.audit;
        audits.push_back({{"chain",c},{"retained",records[c].size()},{"initial_rng_seed",std::to_string(initial_seed+c)},{"sampling_rng_seed",std::to_string(sample_seed+c*0x7a1fULL)},
            {"scans",a.scans},{"target_evaluations",a.evaluations},{"domain_rejections",a.domain_rejections},{"ellipse_trials",a.ellipse_trials},{"mean_absolute_accepted_angle",a.scans?json(a.absolute_angle/a.scans):json(nullptr)},
            {"mean_squared_joint_jump",a.scans?json(a.squared_jump/a.scans):json(nullptr)},{"node_updates",a.node_updates},{"node_changes",a.node_changes},{"failures",a.failures}});
    }
    bool complete=failures.empty();for(const auto& r:records)complete=complete&&r.size()==draws;
    cl::BlockPosterior p;if(complete)p=cl::summarizeBlocks(std::move(records),nodes.size(),ids.size());else p.reason="failed_or_incomplete_requested_chains";
    json means=json::array(),covariance_metrics=json::array(),cdf=json::array(),cdf_metrics=json::array(),label_metrics=json::array(),rb_metrics=json::array(),rb_probability=json::array();
    if(p.computed) {
        for(size_t i=0;i<15;++i){means.push_back(metricJson(p.mean_diagnostics[i]));cdf.push_back(p.cdf(i,fixture.truth.back()[i]));cdf_metrics.push_back(metricJson(p.cdfDiagnostic(i,fixture.truth.back()[i])));json row=json::array();for(size_t j=0;j<15;++j)row.push_back(metricJson(p.covariance_diagnostics[i][j]));covariance_metrics.push_back(row);}
        for(size_t b=0;b<ids.size();++b){double probability=0;for(const auto& chain:responsibilities[b])for(double x:chain)probability+=x/(chains*double(draws));rb_probability.push_back(probability);rb_metrics.push_back(metricJson(cl::blockMetric(responsibilities[b])));label_metrics.push_back(metricJson(p.label_diagnostics[b]));}
        for(size_t c=0;c<p.chains.size();++c) {
            std::array<double,15> mean{},distribution{};std::vector<double> labels(ids.size()),rb(ids.size()),node(nodes.size());
            for(const auto& r:p.chains[c]){node[r.node]+=1./draws;for(size_t b=0;b<ids.size();++b)labels[b]+=double((r.labels>>b)&1)/draws;for(size_t i=0;i<15;++i){mean[i]+=r.mean[i]/draws;distribution[i]+=cl::BlockPosterior::recordCdf(r,i,fixture.truth.back()[i])/draws;}}
            for(size_t b=0;b<ids.size();++b)for(double x:responsibilities[b][c])rb[b]+=x/draws;
            summaries.push_back({{"chain",c},{"mean",mean},{"cdf_at_truth",distribution},{"node_probability",node},{"label_probability",labels},{"rao_blackwell_fault_probability",rb}});
        }
    }
    json output{{"schema_version",1},{"case",reference?"exact_reference_joint_fault_marginal_elliptical_slice":"original_joint_fault_marginal_elliptical_slice"},{"steps",steps},{"seed",seed},{"chain_seed_override",std::to_string(sample_seed)},{"profile",missing?"missing":"drift"},{"stimulus_fnv1a64",std::to_string(fingerprint)},
        {"chains",chains},{"draws_per_chain",draws},{"warmup_per_chain",warmup},{"joint_gaussian_dimension",nodes[0].problem.dimension},{"auxiliary_gaussian_dimension",nodes[0].auxiliary_dimension},{"reference_covariance",reference?json(reference_bad?"fault":"camera"):json(nullptr)},{"reference_density_ratio_and_evidence_retained",reference},{"slice_max_trials_per_scan",trials},{"node_update_period",period},{"packet_ids",ids},
        {"computed",p.computed},{"reason",p.reason},{"state_names",sc::names},{"mean",p.mean},{"covariance",p.covariance},{"mean_diagnostics",means},{"covariance_diagnostics",covariance_metrics},{"cdf_at_truth",cdf},{"cdf_diagnostics",cdf_metrics},
        {"node_probability",p.node_probability},{"label_probability",p.label_probability},{"label_diagnostics",label_metrics},{"rao_blackwell_fault_probability",rb_probability},{"rao_blackwell_fault_diagnostics",rb_metrics},{"chain_summaries",summaries},{"audit",audits},{"failures",failures},
        {"target","original_joint_Gaussian_innovations_with_exact_packet_shared_two_axis_fault_sum_and_original_domain"},{"motion_covariance_retained_analytically",false},{"all_discrete_prior_nodes_retained",true},{"fault_draws_diagnostic_only",true},{"importance_weights",false},{"hypothesis_pruning",false},
        {"evidence_available",false},{"mixing_qualified",false},{"confidence_qualified",false},{"control_qualified",false},{"deadline_qualified",false},{"elapsed_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()}};
    if(coverage)output["coverage_diagnostic"]=coverageJson(p,fixture.truth.back(),seed);
    if(temperature) {
        output["case"]="original_mixture_power_temperature_bridge";output["temperature_ladder"]=beta;output["exchanges_enabled"]=exchanges;
        output["temperature_traces"]=traces;output["cold_only_posterior_samples"]=true;output["ladder_frozen_before_sampling"]=true;
        output["temperature_target"]="pi(node)*phi(original_innovations)*L_mix^beta*original_domain_indicator";
        output["stream_audit"]={{"reserved_bit_draws_per_stream",std::to_string(uint64_t(1)<<32)},{"minimum_cycle_gap",std::to_string(stream_gap)},{"finite_separation_not_independence_certificate",true}};
    }
    std::cout<<output.dump()<<'\n';
}
json trainInputMetric(const std::vector<cl::BlockNode>& nodes,const std::vector<uint64_t>& ids,unsigned chains,unsigned period,double step,unsigned collapsed,unsigned width,unsigned input_moves,uint64_t sample_seed,uint64_t initial_seed,unsigned warmup,unsigned draws,std::shared_ptr<const cl::FrozenInputMetric>& metric) {
    const auto start=std::chrono::steady_clock::now();cl::InputPilotMoments pilot;json audits=json::array();
    for(unsigned c=0;c<chains;++c) {
        cl::ConditionalBlockChain chain(nodes,ids);std::vector<double> input(nodes[0].input_dimension);
        const uint64_t init=(initial_seed^0x6c39a71ULL)+c,sample=(sample_seed^0x9e3779b97f4a7c15ULL)+c*0x7a1fULL;sc::Random initial{init},random{sample};
        if(c>1)for(double& v:input)v=.2*initial.normal();
        uint64_t labels=0;
        for(size_t i=0;i<ids.size();++i)if(c%4==1||(c%4==2&&i%2))labels|=uint64_t(1)<<i;
        check(chain.start(c%nodes.size(),input,labels),"independent pilot starts");
        for(unsigned i=0;i<warmup+draws;++i){cl::BlockRecord r;check(chain.scan(random,step,i%period==0,r,cl::ConditionalBlockChain::Order::FreshMotion,collapsed,width,input_moves),"pilot failure invalidates fit, never drops a chain");if(i>=warmup)check(pilot.add(chain.inputCoordinates()),"every pilot state, including self-loops, contributes to geometry");}
        const auto& a=chain.audit;audits.push_back({{"chain",c},{"initial_rng_seed",std::to_string(init)},{"sampling_rng_seed",std::to_string(sample)},{"input_attempts",a.input_attempts},{"input_accepts",a.input_accepts},{"domain_rejections",a.domain_rejections},{"node_changes",a.node_changes},{"label_changes",a.label_changes},{"point_evaluations",a.point_evaluations}});
    }
    metric=std::make_shared<const cl::FrozenInputMetric>(pilot.metric(),step);check(metric->valid(),"frozen metric must pass prior invariance/full-support audit; no global fallback");
    json matrix=json::array();double correlation=0;
    for(size_t i=0;i<metric->metric().n;++i){json row=json::array();for(size_t j=0;j<metric->metric().n;++j){row.push_back(metric->metric()[i][j]);if(i!=j)correlation=std::max(correlation,std::abs(metric->metric()[i][j])/std::sqrt(metric->metric()[i][i]*metric->metric()[j][j]));}matrix.push_back(row);}
    return {{"warmup_per_chain",warmup},{"draws_per_chain",draws},{"samples",pilot.count()},{"input_data_fnv1a64",std::to_string(pilot.fingerprint())},{"pilot_mean",pilot.mean()},{"pilot_mean_used_as_prior_or_proposal_center",false},
        {"proposal_metric_standard_input_coordinates",matrix},{"proposal_prior_weight",.05},{"max_abs_metric_correlation",correlation},{"cn_delta",metric->delta()},
        {"prior_drift_symmetry_error",metric->symmetryError()},{"prior_stationary_covariance_error",metric->stationaryError()},{"frozen_before_sampling_warmup",true},{"posterior_covariance_or_mixing_qualified",false},
        {"audit",audits},{"elapsed_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()}};
}
void experiment(unsigned steps,unsigned draws,unsigned warmup,unsigned chains,unsigned period,double step,uint64_t seed,bool missing,unsigned collapsed,std::optional<uint64_t> chain_seed,unsigned width,bool blocked,unsigned block_frames,unsigned input_moves,bool aligned,unsigned pilot_warmup,unsigned pilot_draws,bool coverage,bool joint,unsigned trials,bool reference,bool reference_bad,bool temperature,bool exchanges,const std::vector<double>& beta,bool collapsed_temperature,unsigned fault_width,cl::CollapsedContextMove context) {
    const auto start=std::chrono::steady_clock::now();const auto fixture=sc::generate(steps,seed,missing?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);
    uint64_t fingerprint=14695981039346656037ULL;sc::hashFixture(fingerprint,fixture);std::vector<cl::BlockNode> nodes;std::vector<cl::JointMarginalNode> joint_nodes;std::vector<uint64_t> ids;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior) {
        cl::LatentTrajectory model(settings(),scenario,node,sc::nominal(0));
        for(unsigned end=2;end<=steps;end+=2){check(model.declare(sc::plan(end)),"original capture plan");for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"original chronological prediction");for(unsigned i:{end,end-1})check(model.update(fixture.records[i-1],sc::time(end)),"raw/missing reordered admission");}
        if(joint&&reference) {
            std::vector<uint64_t> raw_ids;for(const auto& r:model.records())if(r.evidence==cl::Evidence::RawRetained)raw_ids.push_back(r.packet.sequence);
            const uint64_t mask=reference_bad?(raw_ids.size()==64?~uint64_t(0):(uint64_t(1)<<raw_ids.size())-1):0;
            joint_nodes.push_back(cl::referenceJointMarginalNode(cl::originalBlockNode(model,scenario.weight*node.weight),raw_ids,mask));
        }
        else if(joint)joint_nodes.push_back(cl::originalJointMarginalNode(model,scenario.weight*node.weight));
        else nodes.push_back(cl::originalBlockNode(model,scenario.weight*node.weight,collapsed_temperature));
        if(ids.empty())for(const auto& r:model.records())if(r.evidence==cl::Evidence::RawRetained)ids.push_back(r.packet.sequence);
    }
    if(joint){jointExperiment(joint_nodes,fixture,steps,draws,warmup,chains,period,trials,seed,missing,chain_seed.value_or(0x4e91a7ULL+seed*1009),coverage,reference,reference_bad,temperature,exchanges,beta);return;}
    std::vector<cl::InputMoveBlock> input_plan;
    if(blocked)check(cl::inputMoveBlocks(nodes[0],block_frames,input_plan),"original input innovation partition");
    json plan_json=json::array();
    for(const auto& block:input_plan)plan_json.push_back({{"begin",block.begin},{"end",block.end},{"first_frame",block.first_frame},{"last_frame",block.last_frame}});
    const uint64_t sample_seed=chain_seed.value_or(0x4e91a7ULL+seed*1009),initial_seed=chain_seed?*chain_seed^0x71921ULL:0x71921ULL;
    std::shared_ptr<const cl::FrozenInputMetric> metric;json pilot=nullptr;
    if(pilot_draws)pilot=trainInputMetric(nodes,ids,chains,period,step,collapsed,width,input_moves,sample_seed,initial_seed,pilot_warmup,pilot_draws,metric);
    const auto sampling_start=std::chrono::steady_clock::now();
    std::vector<std::vector<cl::BlockRecord>> records(chains);json audits=json::array(),failures=json::array(),traces=json::array();uint64_t stream_gap=0;
    if(collapsed_temperature)check(cl::temperatureStreamAudit(sample_seed,chains,beta.size(),seed,stream_gap),"collapsed temperature role/data streams overlap; no reseeding");
    for(unsigned c=0;c<chains;++c) {
        if(collapsed_temperature) {
            cl::CollapsedTemperatureLadder ladder(nodes,ids,beta,exchanges,fault_width,context);cl::TemperatureBridgeAudit warm;json trace=json::array();
            if(!ladder.start(sample_seed,c))failures.push_back({{"chain",c},{"iteration",nullptr},{"reason",ladder.reason}});
            else for(unsigned i=0;i<warmup+draws;++i) {
                if(i==warmup)warm=ladder.audit;
                cl::BlockRecord r;
                if(!ladder.scan(.8,i%period==0,4,r)){failures.push_back({{"chain",c},{"iteration",i},{"reason",ladder.reason}});break;}
                if(i>=warmup)records[c].push_back(r);
                std::vector<size_t> node;std::vector<double> logz;std::vector<std::string> labels;
                for(const auto& cell:ladder.replicas()){node.push_back(cell.state().node);logz.push_back(cell.logEvidence());labels.push_back(std::to_string(cell.state().precision.mask));}
                trace.push_back({{"iteration",i},{"retained",i>=warmup},{"cold_state",r.mean},{"cold_motion_covariance",r.covariance},{"cold_input_innovations",ladder.replicas()[0].state().input},{"cold_node",r.node},{"cold_labels",std::to_string(r.labels)},
                    {"walker_by_replica",ladder.walkers()},{"node_by_replica",node},{"labels_by_replica",labels},{"untempered_log_evidence_by_replica",logz}});
            }
            json cells=json::array();uint64_t evaluations=0,rebuilds=0,evidence_factorizations=0;
            for(size_t r=0;r<ladder.replicas().size();++r) {
                const auto& a=ladder.replicas()[r].audit;evaluations+=a.evaluations;rebuilds+=a.precision_rebuilds;evidence_factorizations+=a.evidence_factorizations;
                cells.push_back({{"replica",r},{"beta",beta[r]},{"initial_rng_seed",std::to_string(cl::temperatureRoleSeed(sample_seed,c,32+r))},{"sampling_rng_seed",std::to_string(cl::temperatureRoleSeed(sample_seed,c,r))},
                    {"scans",a.scans},{"target_evaluations",a.evaluations},{"precision_rebuilds",a.precision_rebuilds},{"precision_cache_hits",a.precision_cache_hits},{"evidence_factorizations",a.evidence_factorizations},{"domain_rejections",a.domain_rejections},{"input_attempts",a.input_attempts},{"input_accepts",a.input_accepts},{"node_updates",a.node_updates},{"node_changes",a.node_changes},{"label_attempts",a.label_attempts},{"label_changes",a.label_changes}});
                if(fault_width!=1){cells.back()["label_block_attempts"]=a.label_block_attempts;cells.back()["label_block_candidates"]=a.label_block_candidates;}
                if(context!=cl::CollapsedContextMove::None){cells.back()["context_attempts"]=a.context_attempts;cells.back()["context_accepts"]=a.context_accepts;cells.back()["context_domain_rejections"]=a.context_domain_rejections;cells.back()["context_assignments"]=a.context_assignments;cells.back()["context_refreshes"]=a.context_refreshes;cells.back()["context_label_changes"]=a.context_label_changes;}
                if(cl::collapsedContextSlice(context))cells.back()["context_slice_trials"]=a.context_slice_trials;
            }
            audits.push_back({{"chain",c},{"retained",records[c].size()},{"scans",ladder.audit.scans},{"target_evaluations",evaluations},{"precision_rebuilds",rebuilds},{"evidence_factorizations",evidence_factorizations},{"failed_local_evaluations",ladder.audit.failed_local_evaluations},{"failures",ladder.audit.failures},
                {"swap_rng_seed",std::to_string(cl::temperatureRoleSeed(sample_seed,c,64))},{"unused_reserved_output_rng_seed",std::to_string(cl::temperatureRoleSeed(sample_seed,c,65))},
                {"swap_attempts",ladder.audit.swap_attempts},{"swap_accepts",ladder.audit.swap_accepts},{"walker_round_trips",ladder.audit.walker_round_trips},
                {"warmup_swap_attempts",warm.swap_attempts},{"warmup_swap_accepts",warm.swap_accepts},{"warmup_walker_round_trips",warm.walker_round_trips},{"replicas",cells}});
            traces.push_back({{"chain",c},{"rows",trace}});continue;
        }
        cl::ConditionalBlockChain chain(nodes,ids,true,input_plan,aligned?metric:nullptr);std::vector<double> input(nodes[0].input_dimension);sc::Random initial{initial_seed+c};
        if(c>1)for(double& v:input)v=.2*initial.normal();
        uint64_t labels=0;for(size_t i=0;i<ids.size();++i)if(c%4==1||(c%4==2&&i%2))labels|=uint64_t(1)<<i;
        check(chain.start(c%nodes.size(),input,labels),"original block chain initialization");sc::Random random{sample_seed+c*0x7a1fULL};
        for(unsigned i=0;i<warmup+draws;++i){cl::BlockRecord r;if(!chain.scan(random,step,i%period==0,r,cl::ConditionalBlockChain::Order::FreshMotion,collapsed,width,input_moves)){failures.push_back({{"chain",c},{"iteration",i},{"reason",chain.reason}});break;}if(i>=warmup)records[c].push_back(r);}
        const auto& a=chain.audit;json input_stats=json::array();for(const auto& b:a.input_blocks)input_stats.push_back({{"attempts",b.attempts},{"accepts",b.accepts},{"domain_rejections",b.domain_rejections},{"accepted_squared_jump",b.accepted_squared_jump}});
        audits.push_back({{"chain",c},{"retained",records[c].size()},{"initial_rng_seed",std::to_string(initial_seed+c)},{"sampling_rng_seed",std::to_string(sample_seed+c*0x7a1fULL)},{"input_attempts",a.input_attempts},{"input_accepts",a.input_accepts},{"domain_rejections",a.domain_rejections},{"input_blocks",input_stats},
            {"node_updates",a.node_updates},{"node_changes",a.node_changes},{"label_changes",a.label_changes},{"point_evaluations",a.point_evaluations},{"conditional_cache_hits",a.conditional_cache_hits},{"collapsed_label_attempts",a.collapsed_label_attempts},{"collapsed_label_changes",a.collapsed_label_changes},{"collapsed_pair_attempts",a.collapsed_pair_attempts},{"collapsed_pair_changes",a.collapsed_pair_changes},{"aligned_attempts",a.aligned_attempts},{"aligned_accepts",a.aligned_accepts}});
    }
    bool complete=failures.empty();for(const auto& chain:records)complete=complete&&chain.size()==draws;
    cl::BlockPosterior p;
    if(complete)p=cl::summarizeBlocks(std::move(records),nodes.size(),ids.size());
    else p.reason="failed_or_incomplete_requested_chains";
    json means=json::array(),covariances=json::array(),node_stats=json::array(),label_stats=json::array(),cdf=json::array(),cdf_left=json::array(),cdf_stats=json::array(),cdf_left_stats=json::array(),chain_summaries=json::array();
    if(p.computed) {
        for(size_t i=0;i<15;++i) {
            means.push_back(metricJson(p.mean_diagnostics[i]));const double truth=fixture.truth.back()[i];cdf.push_back(p.cdf(i,truth));cdf_left.push_back(p.cdf(i,truth,false));
            cdf_stats.push_back(metricJson(p.cdfDiagnostic(i,truth)));cdf_left_stats.push_back(metricJson(p.cdfDiagnostic(i,truth,false)));
            json row=json::array();for(size_t j=0;j<15;++j)row.push_back(metricJson(p.covariance_diagnostics[i][j]));covariances.push_back(row);
        }
        for(const auto& m:p.node_diagnostics)node_stats.push_back(metricJson(m));
        for(const auto& m:p.label_diagnostics)label_stats.push_back(metricJson(m));
        for(size_t c=0;c<p.chains.size();++c) {
            std::array<double,15> mean{},distribution{},left{};std::vector<double> node(nodes.size()),label(ids.size());const double count=p.chains[c].size();
            for(const auto& r:p.chains[c]) {
                node[r.node]+=1/count;for(size_t i=0;i<ids.size();++i)label[i]+=double((r.labels>>i)&1)/count;
                for(size_t i=0;i<15;++i){mean[i]+=r.mean[i]/count;distribution[i]+=cl::BlockPosterior::recordCdf(r,i,fixture.truth.back()[i])/count;left[i]+=cl::BlockPosterior::recordCdf(r,i,fixture.truth.back()[i],false)/count;}
            }
            chain_summaries.push_back({{"chain",c},{"mean",mean},{"node_probability",node},{"label_probability",label},{"cdf_at_truth",distribution},{"cdf_left_at_truth",left}});
        }
    }
    json output{{"schema_version",5},{"case","original_conditional_blocks"},{"steps",steps},{"seed",seed},{"chain_seed_override",chain_seed?json(std::to_string(*chain_seed)):json(nullptr)},{"profile",missing?"missing":"drift"},{"stimulus_fnv1a64",std::to_string(fingerprint)},
        {"input_scheme",aligned?"aligned":blocked?"blocked":"global"},{"input_metric_pilot",pilot},{"pilot_control_not_applied",pilot_draws&&!aligned},{"aligned_global_move_period",aligned?json(8):json(nullptr)},
        {"input_block_frames",blocked?json(block_frames):json(nullptr)},{"input_move_plan",plan_json},{"input_moves_per_scan",input_moves},{"input_block_schedule","round_robin_by_scan_and_move_index_not_residual_or_acceptance"},
        {"chains",chains},{"draws_per_chain",draws},{"warmup_per_chain",warmup},{"input_dimension",nodes[0].input_dimension},{"input_pcn_step",step},{"node_update_period",period},{"collapsed_label_updates",collapsed},{"collapsed_label_width",width},{"packet_ids",ids},
        {"computed",p.computed},{"reason",p.reason},{"state_names",sc::names},{"mean",p.mean},{"covariance",p.covariance},{"cdf_at_truth",cdf},{"cdf_left_at_truth",cdf_left},{"cdf_diagnostics",cdf_stats},{"cdf_left_diagnostics",cdf_left_stats},{"chain_summaries",chain_summaries},
        {"mean_diagnostics",means},{"covariance_diagnostics",covariances},{"node_probability",p.node_probability},{"node_diagnostics",node_stats},{"label_probability",p.label_probability},{"label_diagnostics",label_stats},
        {"audit",audits},{"failures",failures},{"target","original_Gaussian_input_prior_and_all_original_revisable_labels_with_original_domain_indicator"},
        {"motion_covariance_retained_analytically",true},{"exact_node_conditionals_no_evidence_normalizers",true},{"importance_weights",false},{"hypothesis_pruning",false},{"evidence_available",false},
        {"mixing_qualified",false},{"confidence_qualified",false},{"control_qualified",false},{"deadline_qualified",false},{"sampling_and_summary_elapsed_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-sampling_start).count()},{"elapsed_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()}};
    if(coverage)output["coverage_diagnostic"]=coverageJson(p,fixture.truth.back(),seed);
    if(collapsed_temperature) {
        output["schema_version"]=1;output["case"]="original_collapsed_evidence_temperature_bridge";
        output["temperature_target"]="pi(node)*phi(original_inputs)*p(labels|node)*Z_labels^beta*original_input_domain_indicator";
        output["temperature_ladder"]=beta;output["exchanges_enabled"]=exchanges;output["temperature_traces"]=traces;
        output["cold_only_posterior_samples"]=true;output["ladder_frozen_before_sampling"]=true;
        output["input_pcn_step"]=.8;output["collapsed_label_updates"]=4;output["collapsed_label_width"]=fault_width;
        if(fault_width!=1)output["collapsed_fault_block_schedule"]="four_consecutive_canonical_ID_labels_by_scan; rotate_partition_each_ID_sweep; complete_2^k_heatbath; no_residual_selection";
        if(context!=cl::CollapsedContextMove::None){output["collapsed_context_move"]=cl::collapsedContextName(context);output["context_move_site"]="cold_only";output["context_move_refresh"]="selected_input_before_node_even_after_input_rejection";}
        if(cl::collapsedContextSlice(context)){output["input_pcn_step"]=nullptr;output["context_input_kernel"]="original_whitened_elliptical_slice";output["context_slice_trial_limit"]=256;}
        output["fault_label_semantics"]="posterior_mask_occupancy_not_full_motion_conditional_responsibilities";
        output["augmented_hot_label_refresh"]=false;output["within_motion_conditional_at_cold_beta_only"]=true;
        output["stream_audit"]={{"reserved_bit_draws_per_stream",std::to_string(uint64_t(1)<<32)},{"minimum_cycle_gap",std::to_string(stream_gap)},{"finite_separation_not_independence_certificate",true}};
    }
    output["sampling_and_summary_elapsed_s"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-sampling_start).count();
    output["elapsed_s"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    std::cout<<output.dump()<<'\n';
}
}
int main(int argc,char** argv) {
    try {
        if(argc==1){contracts();return 0;}
        if(argc==2&&std::string(argv[1])=="--joint-contracts"){jointContracts();return 0;}
        if(argc==2&&std::string(argv[1])=="--reference-contracts"){referenceContracts();return 0;}
        if(argc==2&&std::string(argv[1])=="--temperature-contracts"){temperatureContracts();return 0;}
        if(argc==2&&std::string(argv[1])=="--collapsed-temperature-contracts"){collapsedTemperatureContracts();return 0;}
        if(argc==2&&std::string(argv[1])=="--motion-feature-contracts"){motionFeatureContracts();return 0;}
        if(argc==2&&std::string(argv[1])=="--fault-context-contracts"){faultContextContracts();return 0;}
        if(argc==2&&std::string(argv[1])=="--collapsed-block-contracts"){collapsedBlockContracts();return 0;}
        if(argc==2&&std::string(argv[1])=="--context-move-contracts"){contextMoveContracts();return 0;}
        if(argc==2&&std::string(argv[1])=="--context-slice-contracts"){contextSliceContracts();return 0;}
        if(argc==2&&std::string(argv[1])=="--fixture-description-contracts"){fixtureDescriptionContracts();return 0;}
        if(argc==3&&std::string(argv[1])=="--fault-context-replay"){faultContextReplay(argv[2]);return 0;}
        if(argc==3&&std::string(argv[1])=="--fault-block-context-replay"){faultContextReplay(argv[2],true);return 0;}
        unsigned steps=16,draws=512,warmup=256,chains=4,period=8,collapsed=0,width=1,block_frames=8,input_moves=1,pilot_draws=0,pilot_warmup=256,trials=256,fault_width=1;double step=.2;uint64_t seed=990901;std::optional<uint64_t> chain_seed;bool missing=false,blocked=false,aligned=false,coverage=false,joint=false,reference=false,reference_bad=false,temperature=false,exchanges=true,collapsed_temperature=false,describe=false;std::set<std::string> seen;auto beta=cl::defaultTemperatureLadder();cl::CollapsedContextMove context=cl::CollapsedContextMove::None;
        for(int i=1;i<argc;++i){const std::string option=argv[i];check(i+1<argc&&seen.insert(option).second,"missing/duplicate option");const std::string value=argv[++i];
            if(option=="--profile"){check(value=="drift"||value=="missing","profile drift/missing required");missing=value=="missing";continue;}
            if(option=="--sampler"){check(value=="conditional"||value=="joint-marginal-ess"||value=="joint-reference-ess"||value=="temperature-ess"||value=="collapsed-temperature","valid conditional/joint/temperature sampler required");collapsed_temperature=value=="collapsed-temperature";joint=value!="conditional"&&!collapsed_temperature;reference=value=="joint-reference-ess";temperature=value=="temperature-ess";continue;}
            if(option=="--collapsed-context"){bool found=false;for(auto mode:{cl::CollapsedContextMove::None,cl::CollapsedContextMove::FixedControl,cl::CollapsedContextMove::MarginalBlock,cl::CollapsedContextMove::FixedSlice,cl::CollapsedContextMove::MarginalSlice})if(value==cl::collapsedContextName(mode)){context=mode;found=true;break;}check(found,"collapsed context none/fixed/marginal/fixed-slice/marginal-slice required");continue;}
            if(option=="--temperature-ladder") {
                beta.clear();size_t begin=0;
                while(begin<=value.size()){const size_t comma=value.find(',',begin),end=comma==std::string::npos?value.size():comma;double b=0;const auto r=std::from_chars(value.data()+begin,value.data()+end,b);check(r.ec==std::errc{}&&r.ptr==value.data()+end&&beta.size()<32,"finite comma-separated temperatures required");beta.push_back(b);if(comma==std::string::npos)break;begin=end+1;}
                check(cl::validTemperatureLadder(beta),"temperature ladder must strictly descend from 1 to 0, 2..32 replicas");continue;
            }
            if(option=="--reference-noise"){check(value=="camera"||value=="fault","reference noise camera/fault required");reference_bad=value=="fault";continue;}
            if(option=="--input-scheme"){check(value=="global"||value=="blocked"||value=="aligned","input scheme global/blocked/aligned required");blocked=value=="blocked";aligned=value=="aligned";continue;}
            if(option=="--input-step"){const auto r=std::from_chars(value.data(),value.data()+value.size(),step);check(r.ec==std::errc{}&&r.ptr==value.data()+value.size()&&std::isfinite(step)&&step>0&&step<=1,"input step in (0,1] required");continue;}
            uint64_t number=0;const auto r=std::from_chars(value.data(),value.data()+value.size(),number);check(r.ec==std::errc{}&&r.ptr==value.data()+value.size(),"unsigned integer option required");
            if(option=="--steps"){check(number>=4&&number<=64&&number%2==0,"even steps 4..64");steps=unsigned(number);}
            else if(option=="--describe-fixture"){check(number==1,"describe fixture must be 1");describe=true;}
            else if(option=="--draws"){check(number>=64&&number<=8192&&(number&(number-1))==0,"power-of-two draws 64..8192");draws=unsigned(number);}
            else if(option=="--warmup"){check(number<=8192,"warmup 0..8192");warmup=unsigned(number);}
            else if(option=="--chains"){check(number>=2&&number<=8,"chains 2..8");chains=unsigned(number);}
            else if(option=="--node-period"){check(number>=1&&number<=64,"node period 1..64");period=unsigned(number);}
            else if(option=="--collapsed-label-updates"){check(number<=64,"collapsed label updates 0..64");collapsed=unsigned(number);}
            else if(option=="--collapsed-label-width"){check(number==1||number==2,"collapsed label width 1 or 2");width=unsigned(number);}
            else if(option=="--collapsed-fault-width"){check(number==1||number==4,"collapsed fault width 1 or 4");fault_width=unsigned(number);}
            else if(option=="--input-block-frames"){check(number>=1&&number<=64,"input block frames 1..64");block_frames=unsigned(number);}
            else if(option=="--input-moves"){check(number>=1&&number<=16,"input moves 1..16");input_moves=unsigned(number);}
            else if(option=="--pilot-draws"){check(number>=64&&number<=1024&&(number&(number-1))==0,"power-of-two pilot draws 64..1024 per chain");pilot_draws=unsigned(number);}
            else if(option=="--pilot-warmup"){check(number<=2048,"pilot warmup 0..2048");pilot_warmup=unsigned(number);}
            else if(option=="--coverage-diagnostic"){check(number<=1,"coverage diagnostic must be 0 or 1");coverage=number==1;}
            else if(option=="--slice-trials"){check(number>=1&&number<=4096,"slice trials 1..4096");trials=unsigned(number);}
            else if(option=="--temperature-swaps"){check(number<=1,"temperature swaps must be 0 or 1");exchanges=number==1;}
            else if(option=="--seed")seed=number;else if(option=="--chain-seed")chain_seed=number;else check(false,"unknown block option");
        }
        if(describe){for(const auto& option:seen)check(option=="--describe-fixture"||option=="--seed"||option=="--steps"||option=="--profile","fixture description accepts only original data settings");std::cout<<fixtureDescription(steps,seed,missing).dump()<<'\n';return 0;}
        check(blocked||!seen.contains("--input-block-frames"),"input block frames requires blocked input scheme");
        if(joint||collapsed_temperature)for(const auto& option:{"--input-scheme","--input-block-frames","--input-step","--input-moves","--pilot-draws","--pilot-warmup","--collapsed-label-updates","--collapsed-label-width"})check(!seen.contains(option),"conditional-only option supplied to fixed bridge/joint sampler");
        check(joint||!seen.contains("--slice-trials"),"slice trials requires joint sampler");
        check(reference||!seen.contains("--reference-noise"),"reference noise requires reference joint sampler");
        check(collapsed_temperature||!seen.contains("--collapsed-fault-width"),"collapsed fault width requires collapsed-temperature sampler");
        check(collapsed_temperature||!seen.contains("--collapsed-context"),"collapsed context requires collapsed-temperature sampler");
        check(context==cl::CollapsedContextMove::None||fault_width==4,"context move requires grouped fault width four");
        check(temperature||collapsed_temperature||(!seen.contains("--temperature-ladder")&&!seen.contains("--temperature-swaps")),"temperature options require temperature sampler");
        if(aligned&&!pilot_draws)pilot_draws=256;
        check(!blocked||(!pilot_draws&&!seen.contains("--pilot-warmup")),"pilot metric cannot combine with time partitions");
        check(pilot_draws||!seen.contains("--pilot-warmup"),"pilot warmup requires pilot draws or aligned scheme");
        experiment(steps,draws,warmup,chains,period,step,seed,missing,collapsed,chain_seed,width,blocked,block_frames,input_moves,aligned,pilot_warmup,pilot_draws,coverage,joint,trials,reference,reference_bad,temperature,exchanges,beta,collapsed_temperature,fault_width,context);return 0;
    }catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}
