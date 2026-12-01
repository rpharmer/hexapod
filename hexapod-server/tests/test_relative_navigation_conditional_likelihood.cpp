#include "support/relative_navigation_conditional_likelihood.hpp"
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>
using namespace test_local::relative_navigation;
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace {
unsigned checks=0;
void check(bool x,const char* why){++checks;if(!x)throw std::runtime_error(why);}
void near(double x,double y,double tolerance,const char* why){check(std::isfinite(x)&&std::isfinite(y)&&std::abs(x-y)<tolerance,why);}
constexpr double dt=.02;
std::vector<cl::Node> nodes(unsigned order){
    std::vector<cl::Node> out;const auto one=cl::gaussianNodes(order);check(!one.empty(),"Gaussian quadrature converged");
    for(const auto& a:one)for(const auto& b:one){cl::Node n;n.weight=a[1]*b[1];n.gain={.08*a[0],.02*a[0]+.06*b[0]};
        n.mean={.12,-.04,.003*a[0],-.002*b[0]};n.covariance[0][0]=n.covariance[1][1]=.04*.04;
        n.covariance[2][2]=.015*.015;n.covariance[3][3]=.012*.012;out.push_back(n);}
    return out;
}
ExposureKnot knot(unsigned i){ExposureKnot k;k.stream=1;k.sequence=i+2;k.acquisition_us=1000000+20000*i;k.calibration_revision=7;
    k.mount.configured=k.acquisition_qualified=true;k.mount.position_m={.03,-.015,.01};k.body_gyro={0,0,.12};
    k.height_m=.17+.003*std::sin(i*dt*3);k.known_world_acceleration={.1,-.04,0};return k;}
ExposureMotion motion(unsigned i,cl::Pair velocity){const double t=dt*i;
    return {velocity[0]*t+.05*t*t,velocity[1]*t-.02*t*t,velocity[0]+.1*t,velocity[1]-.04*t,.12*t,0,0,0,0};}
std::vector<cl::Record> records(){
    std::vector<cl::Record> out;
    for(unsigned i=1;i<=3;++i){cl::Record r;r.epoch=2;auto& p=r.packet;p.stream=2;p.sequence=i;p.start_us=knot(i-1).acquisition_us;
        p.end_us=p.arrival_us=knot(i).acquisition_us;p.calibration_revision=7;p.interval_qualified=p.independent_camera_noise=true;
        check(ExposureFilter::imageSlice(knot(i-1),knot(i),motion(i-1,{0,0}),motion(i,{0,0}),{},r.offset),"known input/lever projection");
        for(size_t j=0;j<2;++j){cl::Pair velocity{};velocity[j]=1;cl::Pair projected{};
            check(ExposureFilter::imageSlice(knot(i-1),knot(i),motion(i-1,velocity),motion(i,velocity),{},projected),"velocity projection");
            for(size_t a=0;a<2;++a)r.projection[a][j]=projected[a]-r.offset[a];}
        p.mean_rate={.65+.003*i,.21-.002*i};out.push_back(r);}
    return out;
}
ExposureSettings guardSettings(){ExposureSettings s;s.prior.calibration_revision=7;s.prior.acceleration_density=0;
    s.prior.initial_velocity_std=.04;s.prior.initial_bias_std=s.prior.gyro_density=s.prior.bias_walk_density=s.gyro_error_std=0;
    s.gyro_error_model_qualified=s.flow_error_model_qualified=s.exact_known_geometry_products=true;s.maximum_knots=6;
    const std::array<std::array<double,4>,4> l{{{.08,0,0,0},{.02,.06,0,0},{.003,0,.015,0},{0,-.002,0,.012}}};
    const std::array<size_t,4> order{2,3,0,1};
    for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)for(size_t k=0;k<4;++k)s.flow_error_covariance[order[i]][order[j]]+=l[i][k]*l[j][k];
    return s;
}
bool initialize(ExposureFilter& f){auto before=knot(0);before.sequence--;before.acquisition_us-=20000;
    EpochPrior p;p.source=EpochPriorSource::IndependentSyntheticOracle;p.evidence_id=1;p.gyro_stream=1;p.gyro_sequence=2;
    p.acquisition_us=knot(0).acquisition_us;p.calibration_revision=7;p.mean[2]=.12;p.mean[3]=-.04;
    p.covariance[2][2]=p.covariance[3][3]=.04*.04;
    return f.start(before)&&f.reacquire(knot(0),p,knot(0).acquisition_us);
}
cl::CapturePlan capturePlan(unsigned count=3){
    cl::CapturePlan plan;plan.epoch=2;plan.stream=2;plan.calibration_revision=7;
    for(unsigned i=1;i<=count;++i)plan.slots.push_back({i,knot(i-1).acquisition_us,knot(i).acquisition_us});
    return plan;
}
cl::Posterior infer(const std::vector<cl::Record>& records,const std::vector<cl::Node>& nodes,const cl::FaultModel& model,unsigned slots=3){
    return cl::infer(records,nodes,model,capturePlan(slots));
}
// Independent batch Gaussian conditioning; no recursive Joseph/Kalman path.
cl::Component batch(const std::vector<cl::Record>& r,const cl::Node& node,unsigned mask,const cl::FaultModel& model,double& log_weight){
    constexpr size_t m=6;std::array<cl::Vector,m> h{};std::array<double,m> residual{};
    std::array<std::array<double,m>,m> s{},l{};std::array<std::array<double,m>,4> cross{};
    log_weight=std::log(node.weight);
    for(size_t k=0;k<r.size();++k){const bool fault=(mask>>k)&1;const double p=fault?model.probability:1-model.probability;
        if(p==0){log_weight=-std::numeric_limits<double>::infinity();return {};}
        log_weight+=std::log(p);const auto& noise=fault?model.covariance:r[k].packet.camera_noise;
        for(size_t a=0;a<2;++a){const size_t row=2*k+a;h[row][0]=(1-node.gain[a])*r[k].projection[a][0];
            h[row][1]=(1-node.gain[a])*r[k].projection[a][1];h[row][a+2]=-1;
            residual[row]=r[k].packet.mean_rate[a]-(1-node.gain[a])*r[k].offset[a];
            for(size_t j=0;j<4;++j)residual[row]-=h[row][j]*node.mean[j];
            for(size_t b=0;b<2;++b)s[row][2*k+b]=noise[a][b];}}
    for(size_t i=0;i<4;++i)for(size_t j=0;j<m;++j)for(size_t k=0;k<4;++k)cross[i][j]+=node.covariance[i][k]*h[j][k];
    for(size_t i=0;i<m;++i)for(size_t j=0;j<m;++j)for(size_t k=0;k<4;++k)s[i][j]+=h[i][k]*cross[k][j];
    for(size_t i=0;i<m;++i)for(size_t j=0;j<=i;++j){double v=s[i][j];for(size_t k=0;k<j;++k)v-=l[i][k]*l[j][k];
        if(i==j){check(v>0,"batch SPD");l[i][j]=std::sqrt(v);}else l[i][j]=v/l[j][j];}
    auto solve=[&](std::array<double,m> x){for(size_t i=0;i<m;++i){for(size_t j=0;j<i;++j)x[i]-=l[i][j]*x[j];x[i]/=l[i][i];}
        for(size_t i=m;i-->0;){for(size_t j=i+1;j<m;++j)x[i]-=l[j][i]*x[j];x[i]/=l[i][i];}return x;};
    const auto alpha=solve(residual);cl::Component out;out.mean=node.mean;out.covariance=node.covariance;
    for(size_t i=0;i<m;++i)log_weight-=.5*residual[i]*alpha[i]+std::log(l[i][i])+.5*std::log(2*std::acos(-1.));
    for(size_t i=0;i<4;++i){for(size_t j=0;j<m;++j)out.mean[i]+=cross[i][j]*alpha[j];
        for(size_t j=0;j<4;++j){const auto c=solve(cross[j]);for(size_t k=0;k<m;++k)out.covariance[i][j]-=cross[i][k]*c[k];}}
    return out;
}
double batchAudit(){const auto r=records();const auto prior=nodes(3);cl::FaultModel model;model.declared=true;model.probability=.15;
    const auto posterior=infer(r,prior,model);check(posterior.computed,"mixture computes");double maximum=0;
    size_t component=0;
    for(const auto& node:prior)for(unsigned mask=0;mask<8;++mask){double log_weight;const auto expected=batch(r,node,mask,model,log_weight);
        const auto& got=posterior.components.at(component++);
        for(size_t i=0;i<4;++i){maximum=std::max(maximum,std::abs(expected.mean[i]-got.mean[i]));
            for(size_t j=0;j<4;++j)maximum=std::max(maximum,std::abs(expected.covariance[i][j]-got.covariance[i][j]));}
        near(std::log(got.weight)+posterior.log_evidence,log_weight,1e-8,"component joint likelihood vs batch");}
    check(maximum<1e-10,"component mean/covariance vs independent dense batch");
    double mass=0;for(const auto& c:posterior.components)mass+=c.weight;near(mass,1,1e-12,"normalized evidence weights");
    return maximum;
}
void contracts(){auto r=records();const auto prior=nodes(3);cl::FaultModel model;model.declared=true;model.probability=.15;
    cl::Posterior point;point.computed=true;point.components.push_back({1,{},{},0});
    near(point.quantile(0,.5),0,1e-15,"exact relative-origin point mass has a finite quantile");
    check(point.boundedInterval(0)==cl::Pair{0,0},"exact zero-variance interval is not falsely unavailable");
    point.approximation_error_upper=.01;check(std::isnan(point.boundedInterval(0)[0]),"a point estimate cannot bypass omitted-mass uncertainty");
    const auto before=infer(r,prior,model);check(before.computed&&!before.confidence_qualified&&!before.control_qualified,"offline, no authority");
    for(auto& record:r)record.guard_rejected=true;
    const auto annotated=infer(r,prior,model);
    check(annotated.mean==before.mean&&annotated.covariance==before.covariance&&annotated.log_evidence==before.log_evidence,"raw-retained deterministic gate is not counted twice");
    std::reverse(r.begin(),r.end());const auto reversed=infer(r,prior,model);
    check(reversed.mean==before.mean&&reversed.covariance==before.covariance,"canonical offline ordering");
    r=records();r.push_back(r[0]);check(infer(r,prior,model).log_evidence==before.log_evidence,"identical duplicate no extra likelihood");
    r.back().packet.mean_rate[0]+=.1;check(infer(r,prior,model).reason=="altered_identity","altered duplicate rejected");
    r=records();r[1].evidence=cl::Evidence::GateOnlyCensored;
    check(infer(r,prior,model).reason=="censored_likelihood_required","gate-only evidence is not missing-at-random");
    r[1].evidence=cl::Evidence::ExogenousMissing;
    check(infer(r,prior,model).reason=="missingness_model_required","undeclared missingness unavailable");
    r[1].exogenous_missing_qualified=true;const auto missing=infer(r,prior,model);
    check(missing.computed&&missing.raw_records==2&&missing.missing_records==1&&missing.last_acquisition_us==r.back().packet.end_us,"declared exogenous missing integrates to one");
    r[1].guard_rejected=true;check(infer(r,prior,model).reason=="censored_likelihood_required","known rejected value cannot be relabelled exogenous missing");
    r[1].guard_rejected=false;r.push_back(r[1]);r.back().guard_rejected=true;
    check(infer(r,prior,model).reason=="altered_identity","duplicate missing record cannot hide changed rejection provenance");
    r=records();r.back().evidence=cl::Evidence::ExogenousMissing;r.back().exogenous_missing_qualified=true;
    check(infer(r,prior,model).last_acquisition_us==r[1].packet.end_us,"missing packet cannot renew raw acquisition");
    r=records();r[1].epoch++;check(infer(r,prior,model).reason=="identity_or_epoch_mismatch","no cross-epoch likelihood");
    r=records();r[1].packet.stream++;check(!infer(r,prior,model).computed,"no source mixing");
    r=records();r[1].packet.independent_camera_noise=false;check(!infer(r,prior,model).computed,"no unknown overlap noise");
    r=records();r[1].packet.mean_rate[0]=std::numeric_limits<double>::quiet_NaN();check(!infer(r,prior,model).computed,"NaN raw rejected");
    r=records();r[1].packet.mean_rate[0]=1e250;check(!infer(r,prior,model).computed,"overflow unavailable, no repaired likelihood");
    r=records();r[1].evidence=static_cast<cl::Evidence>(42);check(!infer(r,prior,model).computed,"unknown evidence kind rejected");
    r=records();auto unknown=model;unknown.declared=false;check(!infer(r,prior,unknown).computed,"no implicit fault distribution");
    auto bad=prior;bad[0].weight*=2;check(infer(r,bad,model).reason=="unnormalized_prior","prior not silently renormalized");
    bad=prior;bad[0].covariance[0][0]=-1;check(!infer(r,bad,model).computed,"invalid prior rejected");
    r.resize(9);check(infer(r,prior,model).reason=="allocation_bound","input bound enforced");
    r=records();for(unsigned i=4;i<=5;++i){auto extra=r.back();extra.packet.sequence=i;extra.packet.start_us+=20000;extra.packet.end_us+=20000;r.push_back(extra);}
    check(infer(r,prior,model,4).reason=="unexpected_capture_slot","unexpected fifth factor cannot enter a four-slot capture");
    auto too_many=prior;too_many.resize(1090);check(infer(records(),too_many,model).reason=="allocation_bound","node bound enforced before expansion");
    r.pop_back();const auto maximum=infer(r,nodes(33),model,4);
    check(maximum.computed&&maximum.components.size()==17424&&maximum.raw_sequences==std::array<uint64_t,4>{1,2,3,4},"maximum finite component allocation and sequence mapping");
    check(cl::gaussianNodes(2).empty()&&cl::gaussianNodes(35).empty(),"quadrature allocation/domain limits");
    r=records();r.erase(r.begin()+1);check(infer(r,prior,model).reason=="incomplete_capture_schedule","silently dropping a rejected slot is not an ignorable subset");
    auto plan=capturePlan();plan.slots[1].end_us=plan.slots[0].end_us;
    check(cl::infer(records(),prior,model,plan).reason=="invalid_capture_plan","ambiguous plan rejected");
    plan=capturePlan(5);check(cl::infer(records(),prior,model,plan).reason=="capture_plan_bound","capture plan bounded independently of input");
    check(std::isnan(before.quantile(4,.5))&&std::isnan(before.quantile(0,0)),"invalid interval requests unavailable");
    for(size_t j=0;j<2;++j)for(double p:{.0125,.5,.9875})near(before.cdf(j,before.quantile(j,p)),p,1e-10,"mixture quantile mass");
}
double unobservableBias(){
    // Repeating a motion-confounded image observation cannot provide an
    // independent zero-velocity reference or average away persistent bias.
    auto r=records();for(auto& entry:r){entry.projection={{{1/.17,0},{0,1/.17}}};entry.offset={};entry.packet.mean_rate={.7,-.2};}
    cl::Node node;node.weight=1;node.mean={.12,-.04,0,0};node.covariance[0][0]=node.covariance[1][1]=.0016;
    node.covariance[2][2]=node.covariance[3][3]=.000225;cl::FaultModel model;model.declared=true;
    const auto posterior=infer(r,{node},model);check(posterior.computed,"unobservable-bias posterior");
    const double s=.0016/(.17*.17)+.000225+.000009/3;
    near(posterior.covariance[0][0],.0016-.0016*.0016/(.17*.17*s),1e-12,"persistent bias leaves analytic velocity floor");
    check(posterior.covariance[0][0]>6e-6&&posterior.covariance[2][2]>.0002,"nuisance learning retains unobservable direction");
    check(std::abs(posterior.covariance[0][2])>3e-5,"velocity/bias posterior cross-covariance retained");
    return posterior.covariance[0][0];
}
double censorAudit(){const double a=std::sqrt(9.21),sigma=std::sqrt(2.),threshold=a*sigma;
    const double q=.5*std::erfc(a/std::sqrt(2.)),phi=std::exp(-a*a/2)/std::sqrt(2*std::acos(-1.));
    const double expected=1+.5*a*phi/q;double mass=0,second=0;
    // Independent quadrature of p(theta)*P(|Y|>threshold|theta), theta~N(0,1), eta~N(0,1).
    constexpr unsigned divisions=4800;constexpr double step=24./divisions;
    for(unsigned i=0;i<=divisions;++i){const double x=-12+i*step,w=(i==0||i==divisions)?1:(i%2?4:2);
        const double rejection=.5*(std::erfc((threshold-x)/std::sqrt(2.))+std::erfc((threshold+x)/std::sqrt(2.)));
        const double density=std::exp(-x*x/2)/std::sqrt(2*std::acos(-1.));mass+=w*density*rejection;second+=w*x*x*density*rejection;}
    mass*=step/3;second*=step/3;near(mass,2*q,1e-10,"censored event probability");near(second/mass,expected,1e-8,"censored posterior variance vs analytic formula");
    check(expected>5,"dropping rejected event is materially overconfident");return expected;
}
double ks(std::vector<double> sample){
    if(sample.empty())return std::numeric_limits<double>::quiet_NaN();
    std::sort(sample.begin(),sample.end());double worst=0;
    for(size_t i=0;i<sample.size();++i)worst=std::max({worst,std::abs(sample[i]-double(i)/sample.size()),std::abs(sample[i]-double(i+1)/sample.size())});
    return worst;
}
struct Score {unsigned count=0,eligible=0,covered=0,eligible_covered=0,wrong_covered=0;double maximum_mass_error=0,ks_all=0,ks_eligible=0;};
Score ensemble(unsigned scenario,unsigned seeds){const auto prior=nodes(3);const auto prototype=records();
    cl::FaultModel model;model.declared=true;model.probability=scenario? .15:0;Score score;
    std::vector<double> prior_weights;for(const auto& node:prior)prior_weights.push_back(node.weight);
    std::array<std::vector<double>,2> pits,selected_pits;
    for(unsigned seed=0;seed<seeds;++seed){std::mt19937 rng(297000+10000*scenario+seed);std::normal_distribution<double> normal(0,1);
        std::discrete_distribution<size_t> choose(prior_weights.begin(),prior_weights.end());std::bernoulli_distribution fault(model.probability);
        const auto& node=prior[choose(rng)];cl::Vector truth=node.mean;for(size_t i=0;i<4;++i)truth[i]+=std::sqrt(node.covariance[i][i])*normal(rng);
        auto r=prototype;ExposureFilter guarded(guardSettings());check(initialize(guarded),"ensemble guard initialization");
        for(size_t k=0;k<r.size();++k){const bool contaminated=fault(rng);const double sd=contaminated?.15:.003;
            for(size_t axis=0;axis<2;++axis){r[k].packet.mean_rate[axis]=(1-node.gain[axis])*(r[k].projection[axis][0]*truth[0]+r[k].projection[axis][1]*truth[1]+r[k].offset[axis])-truth[2+axis]+sd*normal(rng);
                if(scenario==2)r[k].packet.mean_rate[axis]+=.20;}
            check(guarded.predict(knot(k+1)),"ensemble guard prediction");guarded.update(r[k].packet);
            r[k].guard_rejected=guarded.diagnostics().reason=="innovation_rejected";
        }
        const auto p=infer(r,prior,model);check(p.computed,"declared mixture inference");
        auto wrong=model;wrong.probability=0;const auto gaussian=infer(r,prior,wrong);check(gaussian.computed,"wrong inlier-only control");
        bool covered=true,wrong_covered=true;const bool eligible=guarded.health(knot(3).acquisition_us).eligible;
        // A 95% simultaneous VX/VY rectangle via 97.5% marginal intervals.
        for(size_t axis=0;axis<2;++axis){const double probability=p.cdf(axis,truth[axis]);covered&=probability>=.0125&&probability<=.9875;
            pits[axis].push_back(probability);if(eligible)selected_pits[axis].push_back(probability);
            const double other=gaussian.cdf(axis,truth[axis]);wrong_covered&=other>=.0125&&other<=.9875;}
        ++score.count;score.covered+=covered;score.wrong_covered+=wrong_covered;
        if(eligible){++score.eligible;score.eligible_covered+=covered;}
        if(std::any_of(r.begin(),r.end(),[](const auto& packet){return packet.guard_rejected;}))check(!eligible,"oracle result cannot clear existing quarantine");
        double mass=0;for(const auto& c:p.components)mass+=c.weight;score.maximum_mass_error=std::max(score.maximum_mass_error,std::abs(mass-1));
        check(!guarded.health(knot(3).acquisition_us).uncertainty_qualified&&!p.confidence_qualified&&!p.control_qualified,"likelihood oracle never recovers authority");
    }
    for(size_t axis=0;axis<2;++axis){score.ks_all=std::max(score.ks_all,ks(pits[axis]));score.ks_eligible=std::max(score.ks_eligible,ks(selected_pits[axis]));}
    return score;
}
double continuousAudit(){const auto r=records();cl::FaultModel model;model.declared=true;model.probability=.15;
    std::array<cl::Posterior,3> p;const std::array<unsigned,3> orders{9,17,33};
    for(size_t i=0;i<3;++i){const auto one=cl::gaussianNodes(orders[i]);double mass=0,mean=0,variance=0,fourth=0;
        for(const auto& x:one){mass+=x[1];mean+=x[1]*x[0];variance+=x[1]*x[0]*x[0];fourth+=x[1]*std::pow(x[0],4);}
        near(mass,1,1e-12,"quadrature mass");near(mean,0,1e-12,"quadrature centring");near(variance,1,1e-12,"quadrature second moment");near(fourth,3,1e-10,"quadrature fourth moment");
        p[i]=infer(r,nodes(orders[i]),model);check(p[i].computed,"continuous-prior quadrature diagnostic");}
    double delta=0;for(size_t j=0;j<4;++j){delta=std::max(delta,std::abs(p[1].mean[j]-p[2].mean[j]));
        for(size_t k=0;k<4;++k)delta=std::max(delta,std::abs(p[1].covariance[j][k]-p[2].covariance[j][k]));}
    check(delta<1e-7,"continuous Gaussian-prior refinement screen, not certification");return delta;
}
}
int main(int argc,char** argv){try{
    const bool algebra_only=argc==2&&std::string(argv[1])=="--algebra-only";
    check(argc==1||algebra_only,"usage: test_relative_navigation_conditional_likelihood [--algebra-only]");
    contracts();const double dense=batchAudit(),censored=censorAudit(),refinement=continuousAudit(),floor=unobservableBias();
    if(algebra_only){std::cout<<"{\"status\":\"passed\",\"scope\":\"conditional_likelihood_algebra_only\",\"checks\":"<<checks<<",\"maximum_components\":17424,\"ensembles_run\":false}\n";return 0;}
    const auto inlier=ensemble(0,2048),mixture=ensemble(1,2048),bias=ensemble(2,2048);
    check(double(inlier.covered)/inlier.count>.90&&double(mixture.covered)/mixture.count>.90,"matched all-run coverage regression floor");
    check(inlier.eligible>800&&mixture.eligible>800,"eligible subset not empty or hidden");
    check(double(inlier.eligible_covered)/inlier.eligible>.90&&double(mixture.eligible_covered)/mixture.eligible>.90,"matched eligible-only coverage regression floor");
    check(mixture.wrong_covered<mixture.covered,"wrong inlier-only likelihood exposes fault-model miss");
    check(double(bias.covered)/bias.count<.90,"persistent bias outside iid fault model stays a failing qualification control");
    // Eight predeclared axis/population checks, family false-alarm bound 1e-6.
    // This is a synthetic calibration regression, not physical certification.
    for(const auto& score:{inlier,mixture}){
        check(score.ks_all<std::sqrt(std::log(16/1e-6)/(2*score.count)),"all-run posterior PIT/DKW calibration");
        check(score.ks_eligible<std::sqrt(std::log(16/1e-6)/(2*score.eligible)),"eligible-only posterior PIT/DKW calibration");}
    std::cout<<std::setprecision(12)<<"{\"status\":\"passed\",\"checks\":"<<checks<<",\"scope\":\"offline_conditional_likelihood_oracle\",\"dense_batch_max_error\":"<<dense
        <<",\"censored_reject_variance\":"<<censored<<",\"naive_drop_variance\":1,\"gaussian_prior_refinement_delta\":"<<refinement
        <<",\"unobservable_velocity_variance\":"<<floor<<",\"ensembles\":[";
    unsigned index=0;for(const auto& s:{inlier,mixture,bias}){if(index)std::cout<<',';
        std::cout<<"{\"name\":\""<<std::array<const char*,3>{"matched_finite_inlier","matched_finite_iid_fault","unmodelled_persistent_bias"}[index++]<<"\",\"runs\":"<<s.count
            <<",\"covered\":"<<s.covered<<",\"eligible\":"<<s.eligible<<",\"eligible_covered\":"<<s.eligible_covered<<",\"wrong_inlier_only_covered\":"<<s.wrong_covered
            <<",\"ks_all_max\":"<<s.ks_all<<",\"ks_eligible_max\":"<<s.ks_eligible<<",\"max_mass_error\":"<<s.maximum_mass_error<<'}';}
    std::cout<<"],\"censored_general_likelihood_implemented\":false,\"continuous_prior_confidence_qualified\":false,\"physical_confidence_qualified\":false,\"control_qualified\":false}\n";
}catch(const std::exception& e){std::cerr<<e.what()<<" after "<<checks<<" checks\n";return 1;}}
