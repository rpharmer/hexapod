#include "support/relative_navigation_matched_candidate.hpp"
#include "support/relative_navigation_collapsed_motion.hpp"
#include "support/relative_navigation_sparse_normal.hpp"
#include <chrono>
#include <fstream>
#include <iostream>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
unsigned checks{};
void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
void close(double a,double b,double tolerance,const char* why){check(std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=tolerance,why);}
unsigned prefixMask(unsigned mask,unsigned count){return mask&((1U<<count)-1);}
unsigned recentMask(unsigned mask,unsigned count){unsigned out=0;for(unsigned i=0;i<count;++i)out=(out<<1)|((mask>>i)&1);return out;}
struct Snapshot {
    cl::ContinuousInputTrajectory::Gaussian before,after;double log_likelihood{};size_t knots{};
    std::vector<test_local::relative_navigation::ExposureKnot> grid;cl::TrajectoryRecord record;
    test_local::relative_navigation::Noise noise;
};
std::array<Snapshot,4> snapshots(const sc::Fixture& fixture,unsigned node,unsigned mask) {
    std::array<Snapshot,4> out;std::array<bool,4> seen{};
    // Existing hook is on the domain-safe path only. It must reproduce the
    // single-linearization distribution bit-for-bit on every selected fixture.
    const auto settings=cl::matchedCandidateSettings(true);cl::ContinuousInputTrajectory bank(settings);
    bank.observeUpdates([&](const auto& before,const auto& after,const auto& record,const auto& noise,const auto& update,const auto& knots,const auto&,const auto&){
        const unsigned frame=unsigned(record.packet.sequence);
        const bool fault=noise==settings.faults.covariance;
        if(before.node!=node||before.recent!=recentMask(mask,frame-1)||fault!=bool((mask>>(frame-1))&1))return;
        check(frame>=1&&frame<=4&&!seen[frame-1],"unique explicit conditional branch update");seen[frame-1]=true;
        out[frame-1]={before,after,update.log_likelihood,knots.size(),knots,record,noise};});
    check(bank.start(sc::nominal(0),sc::prior(),true),"stage bank starts unchanged");
    for(unsigned end:{2U,4U}){check(bank.beginWindow(sc::plan(end)),"original pair plan");
        for(unsigned i=end-1;i<=end;++i)check(bank.predict(sc::nominal(i)),"original prediction");
        for(unsigned i:{end,end-1})check(bank.update(fixture.records[i-1],sc::time(end)),"original delivery");}
    for(bool value:seen)check(value,"all four raw branches observed");
    check(bank.audit().merges==0,"no fault history merge at frame four");
    const auto expected=cl::runMatchedCandidate(fixture,false).posterior,actual=bank.posterior(sc::time(4));
    check(actual.computed&&actual.mean==expected.mean&&actual.covariance==expected.covariance&&actual.parts==expected.parts,"observer leaves entire original replay bit identical");
    return out;
}
cl::LatentTrajectory stageModel(const sc::Fixture& fixture,unsigned frame,unsigned node) {
    const auto prior=sc::prior();size_t index=0;
    for(const auto& scenario:prior)for(const auto& n:scenario.conditional_prior)if(index++==node) {
        cl::LatentTrajectory model(cl::matchedCandidateSettings(false),scenario,n,sc::nominal(0));
        for(unsigned end=2;end<=frame+1;end+=2){auto plan=sc::plan(end);if(end>frame)plan.slots.pop_back();check(model.declare(plan),"original stage plan");}
        for(unsigned i=1;i<=frame;++i)check(model.predict(sc::nominal(i)),"original innovation process");
        for(unsigned i=1;i<=frame;++i)check(model.update(fixture.records[i-1],sc::time(4)),"unchanged original record");
        check(model.complete(),"stage model complete");return model;
    }
    throw std::runtime_error("invalid stage node");
}
json candidateMoment(const cl::ContinuousInputTrajectory::Gaussian& c,size_t knots) {
    const size_t last=11*(knots-1),bias=11*knots;
    const std::array<size_t,13> map{last,last+1,last+2,last+3,bias,bias+1,last+4,last+5,last+6,last+7,last+8,last+9,last+10};
    std::array<double,15> mean{};std::array<std::array<double,15>,15> covariance{};
    for(size_t i=0;i<13;++i){mean[i]=c.mean[map[i]];for(size_t j=0;j<13;++j)covariance[i][j]=c.covariance[map[i]][map[j]];}
    mean[13]=c.gain[0];mean[14]=c.gain[1];return {{"mean",mean},{"covariance",covariance}};
}
json momentJson(const cl::SignedMomentResult& value) {
    return {{"computed",value.valid},{"log_evidence",value.valid?json(value.log_evidence):json(nullptr)},
        {"mean",value.valid?json(value.mean):json(nullptr)},{"covariance",value.valid?json(value.covariance):json(nullptr)},
        {"absolute_over_signed_evidence",value.cancellation_ratio}};
}
json localUpdate(const Snapshot& frozen,unsigned level) {
    const auto& prior=frozen.before;const size_t n=prior.mean.size(),last=11*(frozen.knots-1),bias=11*frozen.knots;
    const std::array<size_t,13> map{last,last+1,last+2,last+3,bias,bias+1,last+4,last+5,last+6,last+7,last+8,last+9,last+10};
    std::vector<size_t> rows;for(size_t k=0;k<frozen.knots;++k)for(size_t j=4;j<=10;++j)rows.push_back(11*k+j);
    const auto split=cl::splitLocalGaussian(prior.covariance,rows);check(split.valid,"fixed supplied Gaussian split");
    const auto project=[&](const auto& x){std::array<double,15> value{};for(size_t i=0;i<13;++i)value[i]=x[map[i]];value[13]=prior.gain[0];value[14]=prior.gain[1];return value;};
    const size_t m=split.affine.size();std::array<std::vector<double>,15> output;
    for(size_t i=0;i<15;++i){output[i].resize(m);if(i<13)for(size_t k=0;k<m;++k)output[i][k]=split.affine[k][map[i]];}
    const auto domain=[&](const auto& x){for(size_t k=0;k<frozen.knots;++k){const auto& a=frozen.grid[k];const size_t j=11*k;
        const double h=a.height_m-x[j+8],r=a.roll-x[j+9],p=a.pitch-x[j+10];
        const double gx=a.body_gyro.x-x[j+5],gy=a.body_gyro.y-x[j+6],gz=a.body_gyro.z-x[j+7];
        if(h<.08||h>6||std::abs(r)>.3||std::abs(p)>.3||gx*gx+gy*gy+gz*gz>.25)return false;}return true;};
    cl::SignedMoments integral(project(prior.mean));size_t domain_zero=0;long double zero_mass=0,zero_absolute=0;double probe_error=0;
    const auto rule=cl::sparseNormal(unsigned(split.nonlinear.size()),level,[&](const auto& input,long double weight){
        auto x=prior.mean;for(size_t k=0;k<input.size();++k)for(size_t i=0;i<n;++i)x[i]+=split.nonlinear[k][i]*input[k];
        if(!domain(x)){++domain_zero;zero_mass+=weight;zero_absolute+=std::abs(weight);return true;}
        cl::Pair value{};if(!cl::ContinuousInputTrajectory::frozenImage(prior,x,frozen.record.packet,frozen.grid,value))return false;
        std::array<std::vector<double>,2> h{std::vector<double>(m),std::vector<double>(m)};
        for(size_t k=0;k<m;++k){auto lo=x,hi=x;for(size_t i=0;i<n;++i){lo[i]-=split.affine[k][i];hi[i]+=split.affine[k][i];}
            cl::Pair a{},b{};if(!domain(lo)||!domain(hi)||!cl::ContinuousInputTrajectory::frozenImage(prior,lo,frozen.record.packet,frozen.grid,a)||!cl::ContinuousInputTrajectory::frozenImage(prior,hi,frozen.record.packet,frozen.grid,b))return false;
            for(size_t axis=0;axis<2;++axis){probe_error=std::max(probe_error,std::abs(.5*(a[axis]+b[axis])-value[axis]));h[axis][k]=.5*(b[axis]-a[axis]);}}
        if(probe_error>1e-10)return false;
        auto s=frozen.noise;for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t k=0;k<m;++k)s[a][b]+=h[a][k]*h[b][k];
        if(!cl::positiveNoise(s))return false;
        const double det=s[0][0]*s[1][1]-s[0][1]*s[1][0];const cl::Pair residual{frozen.record.packet.mean_rate[0]-value[0],frozen.record.packet.mean_rate[1]-value[1]};
        auto mean=project(x);auto remaining=output;std::array<cl::Pair,15> gain{};
        for(size_t i=0;i<15;++i){cl::Pair cross{};for(size_t a=0;a<2;++a)for(size_t k=0;k<m;++k)cross[a]+=output[i][k]*h[a][k];
            gain[i]={(cross[0]*s[1][1]-cross[1]*s[1][0])/det,(cross[1]*s[0][0]-cross[0]*s[0][1])/det};
            for(size_t a=0;a<2;++a){mean[i]+=gain[i][a]*residual[a];for(size_t k=0;k<m;++k)remaining[i][k]-=gain[i][a]*h[a][k];}}
        std::array<std::array<double,15>,15> covariance{};
        const double r00=std::sqrt(frozen.noise[0][0]),r10=frozen.noise[1][0]/r00,r11=std::sqrt(frozen.noise[1][1]-r10*r10);
        for(size_t i=0;i<15;++i)for(size_t j=0;j<=i;++j){double c=0;for(size_t k=0;k<m;++k)c+=remaining[i][k]*remaining[j][k];
            c+=(gain[i][0]*r00+gain[i][1]*r10)*(gain[j][0]*r00+gain[j][1]*r10)+gain[i][1]*gain[j][1]*r11*r11;covariance[i][j]=covariance[j][i]=c;}
        return integral.add(weight,cl::LatentTrajectory::gaussianLog(residual,s),mean,covariance);
    });
    auto result=integral.finish();result.valid=result.valid&&rule.valid;
    return {{"rule_computed",rule.valid},{"reason",rule.reason},{"points",rule.points},{"planned_points",rule.planned_points},
        {"input_dimension",split.nonlinear.size()},{"affine_dimension",m},{"split_reconstruction_error",split.reconstruction_error},
        {"nonlinear_null_error",split.nonlinear_null_error},{"maximum_affine_probe_error",probe_error},
        {"signed_prior_mass",double(rule.mass)},{"absolute_prior_mass",double(rule.absolute_mass)},
        {"domain_zero_points",domain_zero},{"signed_domain_zero_mass",double(zero_mass)},{"absolute_domain_zero_mass",double(zero_absolute)},
        {"posterior",momentJson(result)},{"supplied_Gaussian_prior_not_original_trajectory_prior",true}};
}
json experiment(const json& raw,unsigned frame,unsigned level,unsigned node,unsigned mask,unsigned local_level) {
    const auto start=std::chrono::steady_clock::now();auto fixture=cl::matchedCandidateFixture(raw);
    check(fixture.records.size()==4,"only the frozen four-frame prefix is supported");
    for(const auto& r:fixture.records)check(r.evidence==cl::Evidence::RawRetained,"this branch diagnostic requires all four retained raw records");
    const auto captured=snapshots(fixture,node,mask);const auto original=stageModel(fixture,frame,node);
    const cl::CollapsedMotionModel model(original);check(model.valid(),"original orthogonal motion split");
    const auto center=model.point(std::vector<double>(model.inputDimension()),false,true);check(center.valid,"original zero innovation point");
    cl::SignedMoments before(center.baseline),after(center.baseline);size_t domain_zero=0;long double domain_mass=0,domain_absolute=0;
    const auto rule=cl::sparseNormal(unsigned(model.inputDimension()),level,[&](const auto& input,long double weight){
        const auto point=model.point(input,false,true);
        if(!point.valid){
            std::vector<double> full;cl::LatentTrajectory::Evaluation value;cl::LatentTrajectory::Failure failure;
            if(!model.expand(input,full)||original.evaluate(full,value,false,&failure))return false;
            const std::string reason=failure.reason;
            if(reason!="initial_input_out_of_domain"&&reason!="predicted_input_out_of_domain"&&reason!="exposure_projection_out_of_domain")return false;
            ++domain_zero;domain_mass+=weight;domain_absolute+=std::abs(weight);return true;
        }
        cl::MotionBranch state{point.joint_mean,point.joint_covariance,0,0};
        for(unsigned count=0;count<=frame;++count) {
            if(count==frame-1||count==frame){cl::CollapsedGaussian gaussian;if(!cl::extractMotionGaussian(point,state,gaussian))return false;
                if(!(count==frame-1?before:after).add(weight,state.log_weight,gaussian.mean,gaussian.covariance))return false;}
            if(count<frame){cl::MotionBranch next;const auto& noise=(mask>>count)&1?original.faultModel().covariance:point.packets[count].camera;
                if(!cl::conditionMotionPacket(point,state,count,noise,next))return false;
                state=std::move(next);}
        }
        return true;
    });
    auto a=before.finish(),b=after.finish();a.valid=a.valid&&rule.valid;b.valid=b.valid&&rule.valid;const auto& local=captured[frame-1];
    return {{"schema_version",2},{"case","original_innovation_conditional_branch_stages"},{"seed",raw.at("seed")},{"profile",raw.at("profile")},
        {"stimulus_fnv1a64",raw.at("stimulus_fnv1a64")},{"node",node},{"original_fault_mask",mask},
        {"conditioned_fault_prefix",prefixMask(mask,frame)},{"frame",frame},{"level",level},{"input_dimension",model.inputDimension()},
        {"motion_dimension",model.motionDimension()},{"full_original_dimension",original.dimension()},
        {"rule_computed",rule.valid},{"rule_reason",rule.reason},{"points",rule.points},{"planned_points",rule.planned_points},
        {"signed_prior_mass",double(rule.mass)},{"absolute_prior_mass",double(rule.absolute_mass)},
        {"domain_zero_points",domain_zero},{"signed_domain_zero_mass",double(domain_mass)},{"absolute_domain_zero_mass",double(domain_absolute)},
        {"before_update",momentJson(a)},{"after_update",momentJson(b)},
        {"candidate_before_update",candidateMoment(local.before,local.knots)},{"candidate_after_update",candidateMoment(local.after,local.knots)},
        {"candidate_log_likelihood",local.log_likelihood},{"local_level",local_level?json(local_level):json("none")},
        {"fixed_local_Gaussian_update",local_level?localUpdate(local,local_level):json(nullptr)},
        {"conditional_only",true},{"fault_prior_constant_excluded_from_evidence",true},
        {"original_input_domain_not_renormalized",true},{"all_innovation_directions_retained",true},
        {"before_target_includes_current_knot_domain",true},{"checkpoint_error_increment_is_not_isolated_causal_error",true},
        {"quadrature_agreement_is_not_certificate",true},{"new_sampling_draws",0},{"new_truth_histories",0},
        {"confidence_qualified",false},{"control_qualified",false},
        {"wall_seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()}};
}
void contracts() {
    for(unsigned d:{1U,2U,4U,10U,14U})for(unsigned level:{0U,1U,2U,3U}) {
        long double constant=0,first=0,second=0,cross=0,fourth=0;
        const auto rule=cl::sparseNormal(d,level,[&](const auto& x,long double w){constant+=w;first+=w*x[0];second+=w*x[0]*x[0];fourth+=w*std::pow(x[0],4);if(d>1)cross+=w*x[0]*x[0]*x[1]*x[1];return true;});
        check(rule.valid&&rule.points==rule.planned_points,"bounded sparse rule completes");close(double(constant),1,1e-11,"normalized Gaussian mass");close(double(first),0,1e-11,"Gaussian odd moment");
        if(level){close(double(second),1,1e-11,"all original axes retain unit prior variance");close(double(fourth),3,1e-10,"univariate fourth moment");}
        if(level>=2&&d>1)close(double(cross),1,1e-10,"independent cross moment");
    }
    check(!cl::sparseNormal(15,2,[](const auto&,auto){return true;}).valid,"rank over capacity rejected without truncation");
    check(!cl::sparseNormal(2,6,[](const auto&,auto){return true;}).valid,"level over capacity rejected");
    const auto over_budget=cl::sparseNormal(14,5,[](const auto&,auto){throw std::runtime_error("over-budget integrand called");return true;});
    check(!over_budget.valid&&over_budget.points==0&&over_budget.planned_points>300000&&std::string(over_budget.reason)=="sparse_point_budget","point budget checked before integrand without deleting original dimensions");
    check(!cl::sparseNormal(2,2,[](const auto&,auto){return false;}).valid,"integrand failure cannot become domain zero");
    std::array<std::array<double,6>,6> covariance{};covariance[0][0]=.3;
    cl::SignedMoments exact;std::array<double,15> mean{};mean[0]=1;
    check(exact.add(2,-10000,mean,covariance)&&exact.add(-1,-10000,mean,covariance),"signed weights and very small evidence retained");
    const auto result=exact.finish();check(result.valid,"positive signed final covariance valid");close(result.mean[0],1,1e-13,"signed normalized mean");close(result.covariance[0][0],.3,1e-13,"within-motion variance retained");close(result.log_evidence,-10000,1e-11,"log evidence underflow avoided");close(result.cancellation_ratio,3,1e-13,"cancellation is explicit");
    cl::SignedMoments negative;check(negative.add(-1,0,mean,covariance)&&!negative.finish().valid,"negative sparse evidence rejected");
    mean[0]=NAN;check(!exact.add(1,0,mean,covariance),"nonfinite integrand rejected");
    for(unsigned mask=0;mask<16;++mask)for(unsigned count=1;count<=4;++count)check(recentMask(recentMask(mask,count),count)==prefixMask(mask,count),"acquisition/recent identity involution");
    // Independent analytic Gaussian evidence for a nonlinear-coordinate row.
    cl::SignedMoments integral;std::array<std::array<double,6>,6> zero{};
    const auto rule=cl::sparseNormal(2,5,[&](const auto& x,long double w){std::array<double,15> y{};y[0]=x[0];y[1]=x[1];return integral.add(w,-.5*std::log(2*sc::pi*4)-.5*std::pow(.4-x[0],2)/4,y,zero);});
    const auto gaussian=integral.finish();check(rule.valid&&gaussian.valid,"affine evidence control");
    close(gaussian.log_evidence,-.5*std::log(2*sc::pi*5)-.5*.16/5,2e-8,"independent analytic evidence");close(gaussian.mean[0],.08,2e-7,"analytic conditional mean");close(gaussian.covariance[0][0],.8,2e-7,"analytic conditional variance");close(gaussian.covariance[1][1],1,2e-7,"unused original coordinate retained");
    const auto f=sc::generate(4,990902,sc::Profile::StochasticDrift);
    const auto captured=snapshots(f,2,0);check(captured[3].knots==4,"cloned oldest knot marginalization is explicit at fourth update");
    const auto local=localUpdate(captured[0],5);check(local.at("posterior").at("computed")==true,"first fixed-Gaussian sparse update computed");
    const auto& initial=captured[0];std::vector<size_t> nonlinear_rows;
    for(size_t k=0;k<initial.knots;++k)for(size_t j=4;j<=10;++j)nonlinear_rows.push_back(11*k+j);
    const auto split=cl::splitLocalGaussian(initial.before.covariance,nonlinear_rows);
    const auto positive=cl::integrateLocalWindow(initial.before.mean,split,initial.record.packet.mean_rate,initial.noise,9,
        [](const auto&){return true;},[&](const auto& x,cl::Pair& y){return cl::ContinuousInputTrajectory::frozenImage(initial.before,x,initial.record.packet,initial.grid,y);});
    check(positive.valid&&split.nonlinear.size()==4,"independent positive tensor first-update control");
    close(local.at("posterior").at("log_evidence").get<double>(),positive.log_evidence,1e-7,"sparse versus positive tensor update evidence");
    close(local.at("posterior").at("mean")[10].get<double>(),positive.mean[19],1e-8,"independent first-update height mean");
    close(local.at("posterior").at("covariance")[10][10].get<double>(),positive.covariance[19][19],1e-9,"independent first-update height variance");
    for(unsigned frame=1;frame<=4;++frame){const auto original=stageModel(f,frame,2);const cl::CollapsedMotionModel model(original);check(model.valid()&&model.inputDimension()==2+2*frame&&model.motionDimension()==4+4*frame,"actual stage retains every original innovation");}
    std::cout<<json{{"case","conditional_branch_stage_contracts"},{"checks",checks},{"passed",true},{"qualified",false}}.dump()<<'\n';
}
}
int main(int argc,char** argv) {
    try {
        if(argc==1){contracts();return 0;}
        check(argc==13,"usage: test_relative_navigation_branch_stages --source reference.json --frame 1..4 --level 0..5 --node 0..5 --mask 0..15 --local-level none|1..4");
        std::map<std::string,std::string> args;for(int i=1;i<argc;i+=2)check(args.emplace(argv[i],argv[i+1]).second,"duplicate option");
        check(args.size()==6&&args.count("--source")&&args.count("--frame")&&args.count("--level")&&args.count("--node")&&args.count("--mask")&&args.count("--local-level"),"unknown/missing option");
        const auto number=[&](const char* key,unsigned maximum){const auto& s=args.at(key);check(!s.empty()&&s.find_first_not_of("0123456789")==std::string::npos,"invalid unsigned option");size_t end=0;const auto v=std::stoul(s,&end);check(end==s.size()&&v<=maximum,"unsigned option out of contract");return unsigned(v);};
        const unsigned frame=number("--frame",4),level=number("--level",5),node=number("--node",5),mask=number("--mask",15);check(frame>0,"frame must be positive");
        const unsigned local_level=args.at("--local-level")=="none"?0:number("--local-level",4);check(args.at("--local-level")=="none"||local_level>0,"local level must be none or 1..4");
        std::ifstream file(args.at("--source"));check(bool(file),"source unavailable");std::cout<<experiment(json::parse(file),frame,level,node,mask,local_level).dump()<<'\n';return 0;
    }catch(const std::exception& e){std::cerr<<"branch stages failed: "<<e.what()<<'\n';return 1;}
}
