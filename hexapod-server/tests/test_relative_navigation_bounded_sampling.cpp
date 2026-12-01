#include "support/relative_navigation_bounded_sampling.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace test_local::relative_navigation;
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace {
unsigned checks{};
void check(bool condition,const char* why){++checks;if(!condition)throw std::runtime_error(why);}
void near(double a,double b,double tolerance,const char* why){check(std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=tolerance,why);}
cl::SamplingProgram program(unsigned count=3,bool continuous=true){
    cl::SamplingProgram p;p.fixed_schedule_declared=p.known_geometry_model_declared=true;p.epoch=2;p.stream=2;p.calibration_revision=7;
    p.mean={.12,-.04,0,0};p.mean_slope={std::vector<double>(4),std::vector<double>(4)};
    p.covariance=std::vector<std::vector<double>>(4,std::vector<double>(4));p.output={0,1,2,3};
    p.covariance[0][0]=p.covariance[1][1]=.04*.04;p.covariance[2][2]=.015*.015;p.covariance[3][3]=.012*.012;
    if(continuous){p.mean_slope[0][2]=.003;p.mean_slope[1][3]=-.002;}
    p.faults.declared=true;p.faults.probability=.15;
    for(unsigned i=0;i<count;++i){cl::SamplingStep s;s.sequence=i+1;s.start_us=1000000+20000*i;s.end_us=s.start_us+20000;
        s.interval_qualified=s.independent_camera_noise=true;
        for(auto& rows:s.rows)for(auto& row:rows)row.resize(4);
        s.rows[0][0]={1/.17,0,-1,0};s.rows[0][1]={0,1/.17,0,-1};s.value={.7,-.23};
        if(continuous){s.rows[1][0][0]=-.08/.17;s.rows[1][1][1]=-.02/.17;s.rows[2][1][1]=-.06/.17;}
        p.steps.push_back(s);}
    return p;
}
cl::SamplingProgram trajectory(unsigned count=12,bool continuous=true){
    auto p=program(1,continuous);p.steps.clear();p.mean=std::vector<double>(10);p.mean[2]=p.mean[6]=.12;p.mean[3]=p.mean[7]=-.04;
    p.mean_slope={std::vector<double>(10),std::vector<double>(10)};if(continuous){p.mean_slope[0][8]=.003;p.mean_slope[1][9]=-.002;}
    p.covariance=std::vector<std::vector<double>>(10,std::vector<double>(10));p.output={4,5,6,7};
    for(size_t axis=0;axis<2;++axis)for(size_t i:{2+axis,6+axis})for(size_t j:{2+axis,6+axis})p.covariance[i][j]=.04*.04;
    p.covariance[8][8]=.015*.015;p.covariance[9][9]=.012*.012;
    constexpr double dt=.02,density=.05*.05;
    for(unsigned k=0;k<count;++k){cl::SamplingStep s;s.sequence=k+1;s.start_us=1000000+20000*k;s.end_us=s.start_us+20000;
        s.interval_qualified=s.independent_camera_noise=true;
        s.transition=std::vector<std::vector<double>>(10,std::vector<double>(10));s.process=s.transition;s.input.resize(10);
        for(size_t i=0;i<4;++i){s.transition[i][4+i]=1;s.transition[4+i][4+i]=1;}s.transition[4][6]=s.transition[5][7]=dt;s.transition[8][8]=s.transition[9][9]=1;
        for(size_t a=0;a<2;++a){s.process[4+a][4+a]=density*dt*dt*dt/3;s.process[4+a][6+a]=s.process[6+a][4+a]=density*dt*dt/2;s.process[6+a][6+a]=density*dt;}
        const cl::Pair acceleration{k<4?.6:-.8,.3*std::sin(k*.16)};
        for(size_t a=0;a<2;++a){s.input[4+a]=.5*dt*dt*acceleration[a];s.input[6+a]=dt*acceleration[a];}
        for(auto& rows:s.rows)for(auto& row:rows)row.resize(10);
        for(size_t a=0;a<2;++a){s.rows[0][a][a]=-1/(.17*dt);s.rows[0][a][4+a]=1/(.17*dt);s.rows[0][a][8+a]=-1;}
        if(continuous)for(size_t j=0;j<8;++j){s.rows[1][0][j]=-.08*s.rows[0][0][j];s.rows[1][1][j]=-.02*s.rows[0][1][j];s.rows[2][1][j]=-.06*s.rows[0][1][j];}
        p.steps.push_back(s);}
    return p;
}
// Generate once from independent physical primitives. No filter correction,
// mixture posterior, guard, proposed fault history or fitted covariance used.
cl::Vector generate(cl::SamplingProgram& p,uint64_t seed,bool moving,double unmodelled_bias=0){
    std::mt19937_64 random(seed);std::normal_distribution<double> normal;std::uniform_real_distribution<double> uniform;
    const cl::Pair z{normal(random),normal(random)};cl::Pair velocity{.12+.04*normal(random),-.04+.04*normal(random)},position{};
    const cl::Pair bias{.015*normal(random)+.003*z[0],.012*normal(random)-.002*z[1]},gain{.08*z[0],.02*z[0]+.06*z[1]};
    for(size_t k=0;k<p.steps.size();++k){auto& s=p.steps[k];cl::Pair ideal{};
        for(size_t a=0;a<2;++a){if(moving){const double acceleration=a?.3*std::sin(k*.16):(k<4?.6:-.8),w=normal(random),bridge=normal(random),dt=.02;
                const double delta=velocity[a]*dt+.5*acceleration*dt*dt+.05*std::pow(dt,1.5)*(.5*w+bridge/std::sqrt(12.));
                position[a]+=delta;velocity[a]+=acceleration*dt+.05*std::sqrt(dt)*w;ideal[a]=delta/(.17*dt);
            }else ideal[a]=velocity[a]/.17;}
        const bool fault=uniform(random)<p.faults.probability;const double sd=std::sqrt(fault?p.faults.covariance[0][0]:s.noise[0][0]);
        for(size_t a=0;a<2;++a)s.value[a]=(1-gain[a])*ideal[a]-bias[a]+sd*normal(random)+unmodelled_bias;
    }
    return moving?cl::Vector{position[0],position[1],velocity[0],velocity[1]}:cl::Vector{velocity[0],velocity[1],bias[0],bias[1]};
}
std::vector<cl::Node> nodes(bool continuous,unsigned order=33){
    std::vector<cl::Node> out;const auto p=program(1,continuous);
    const auto quadrature=cl::gaussianNodes(order);
    for(const auto& a:quadrature)for(const auto& b:quadrature){cl::Node n;n.weight=a[1]*b[1];
        n.gain=continuous?cl::Pair{.08*a[0],.02*a[0]+.06*b[0]}:cl::Pair{};
        for(size_t i=0;i<4;++i){n.mean[i]=p.mean[i]+p.mean_slope[0][i]*a[0]+p.mean_slope[1][i]*b[0];for(size_t j=0;j<4;++j)n.covariance[i][j]=p.covariance[i][j];}out.push_back(n);}
    return out;
}
cl::Posterior oracle(unsigned count,bool continuous,double fault_probability=.15){
    cl::CapturePlan plan;plan.epoch=2;plan.stream=2;plan.calibration_revision=7;std::vector<cl::Record> records;
    const auto p=program(count,continuous);
    for(const auto& s:p.steps){cl::Record r;r.epoch=2;r.packet.stream=2;r.packet.calibration_revision=7;r.packet.sequence=s.sequence;r.packet.start_us=s.start_us;r.packet.end_us=r.packet.arrival_us=s.end_us;
        r.packet.interval_qualified=r.packet.independent_camera_noise=true;r.packet.camera_noise=s.noise;r.packet.mean_rate=s.value;r.projection={{{1/.17,0},{0,1/.17}}};
        records.push_back(r);plan.slots.push_back({s.sequence,s.start_us,s.end_us});}
    auto faults=p.faults;faults.probability=fault_probability;
    return cl::infer(records,nodes(continuous,continuous?33:3),faults,plan);
}
// Independent all-at-once conditioning of original trajectory primitives.
// No recursive propagation/correction or shared Gaussian update kernel.
cl::Posterior trajectoryBatch(const cl::SamplingProgram& p){const size_t steps=p.steps.size(),basis=4+4*steps,m=2*steps;
    using Rows=std::vector<std::vector<double>>;Rows h(m,std::vector<double>(basis)),output(4,std::vector<double>(basis)),s(m,std::vector<double>(m)),l=s;
    std::vector<double> residual(m);cl::Vector expected{};const double dt=.02,density=.05;
    for(size_t k=0;k<steps;++k){const double t=(k+1)*dt;cl::Pair position{},velocity{.12,-.04};
        for(size_t j=0;j<=k;++j)for(size_t a=0;a<2;++a){const double acceleration=a?.3*std::sin(j*.16):(j<4?.6:-.8);position[a]+=acceleration*dt*dt*(k-j+.5);velocity[a]+=acceleration*dt;}
        for(size_t a=0;a<2;++a){const double average_velocity=velocity[a]-.5*dt*(a?.3*std::sin(k*.16):(k<4?.6:-.8));
            const size_t row=2*k+a;h[row][a]=.04/.17;h[row][2+a]=-(a?.012:.015);residual[row]=p.steps[k].value[a]-average_velocity/.17;
            for(size_t j=0;j<=k;++j){h[row][4+4*j+2*a]=density*std::sqrt(dt)/.17*(j==k?.5:1.);if(j==k)h[row][5+4*j+2*a]=density*std::sqrt(dt)/(.17*std::sqrt(12.));}
            if(k+1==steps){expected[a]=(a?-.04:.12)*t+position[a];expected[2+a]=velocity[a];output[a][a]=.04*t;output[2+a][a]=.04;
                for(size_t j=0;j<=k;++j){output[a][4+4*j+2*a]=density*std::pow(dt,1.5)*(k-j+.5);output[a][5+4*j+2*a]=density*std::pow(dt,1.5)/std::sqrt(12.);output[2+a][4+4*j+2*a]=density*std::sqrt(dt);}}
        }
    }
    Rows cross(4,std::vector<double>(m));cl::Matrix covariance{};
    for(size_t i=0;i<m;++i)for(size_t j=0;j<m;++j){for(size_t k=0;k<basis;++k)s[i][j]+=h[i][k]*h[j][k];if(i/2==j/2)s[i][j]+=p.steps[i/2].noise[i%2][j%2];}
    for(size_t i=0;i<4;++i){for(size_t j=0;j<m;++j)for(size_t k=0;k<basis;++k)cross[i][j]+=output[i][k]*h[j][k];
        for(size_t j=0;j<4;++j)for(size_t k=0;k<basis;++k)covariance[i][j]+=output[i][k]*output[j][k];}
    for(size_t i=0;i<m;++i)for(size_t j=0;j<=i;++j){double v=s[i][j];for(size_t k=0;k<j;++k)v-=l[i][k]*l[j][k];check(i!=j||v>0,"independent batch SPD");l[i][j]=i==j?std::sqrt(v):v/l[j][j];}
    const auto solve=[&](std::vector<double> x){for(size_t i=0;i<m;++i){for(size_t j=0;j<i;++j)x[i]-=l[i][j]*x[j];x[i]/=l[i][i];}
        for(size_t i=m;i-->0;){for(size_t j=i+1;j<m;++j)x[i]-=l[j][i]*x[j];x[i]/=l[i][i];}return x;};
    const auto alpha=solve(residual);for(size_t i=0;i<4;++i){for(size_t j=0;j<m;++j)expected[i]+=cross[i][j]*alpha[j];
        for(size_t j=0;j<4;++j){const auto c=solve(cross[j]);for(size_t k=0;k<m;++k)covariance[i][j]-=cross[i][k]*c[k];}}
    cl::Posterior result;result.computed=true;result.mean=expected;result.covariance=covariance;result.components.push_back({1,expected,covariance,0});return result;
}
void compare(const cl::SamplingResult& got,const cl::Posterior& reference,const char* why){
    check(got.numerical_bound_available&&reference.computed,why);
    for(size_t coordinate=0;coordinate<4;++coordinate)for(unsigned i=1;i<40;++i){const double x=reference.quantile(coordinate,i/40.);const double f=reference.cdf(coordinate,x);
        const auto bound=got.cdfBounds(coordinate,x);check(bound[0]<=f&&f<=bound[1],"reference CDF in randomized band (mesh is a cross-check, not certificate)");}
}
void contracts(){const auto p=program();cl::SamplingSettings s;s.proposals=1;
    const auto unavailable=cl::samplePosterior(p,s);check(!unavailable.numerical_bound_available&&!unavailable.confidence_qualified&&!unavailable.control_qualified,"no authority or manufactured bound at budget exhaustion");
    check(std::isnan(unavailable.cdfBounds(0,0)[0])&&std::isnan(unavailable.interval(0)[0]),"withheld CDF and interval when unavailable");
    auto bad=p;bad.fixed_schedule_declared=false;check(cl::samplePosterior(bad,s).reason=="program_bound_or_model_required","capture schedule must be predeclared");
    bad=p;bad.steps[1].sequence=bad.steps[0].sequence;check(cl::samplePosterior(bad,s).reason=="invalid_capture_schedule","duplicate identity refused");
    bad=p;bad.steps[1].evidence=cl::Evidence::GateOnlyCensored;check(cl::samplePosterior(bad,s).reason=="censored_likelihood_required","cannot drop known rejection");
    bad.steps[1].evidence=cl::Evidence::ExogenousMissing;bad.steps[1].exogenous_missing_qualified=true;bad.steps[1].guard_rejected=true;
    check(cl::samplePosterior(bad,s).reason=="censored_likelihood_required","missing known rejection still censored");
    bad=p;bad.steps[1].noise[0][0]=NAN;check(cl::samplePosterior(bad,s).reason=="invalid_raw_noise_or_value","NaN noise");
    bad=p;bad.steps[1].independent_camera_noise=false;check(cl::samplePosterior(bad,s).reason=="raw_noise_or_interval_unqualified","shared image noise cannot be declared iid by omission");
    bad=p;bad.steps[1].interval_qualified=false;check(cl::samplePosterior(bad,s).reason=="raw_noise_or_interval_unqualified","receipt timing is not an exposure interval");
    bad=p;bad.mean[0]=INFINITY;check(cl::samplePosterior(bad,s).reason=="invalid_joint_prior","infinite prior");
    bad=p;bad.mean_slope[0].pop_back();check(cl::samplePosterior(bad,s).reason=="invalid_joint_prior","dimension mismatch");
    bad=p;bad.steps[0].rows[1][0].pop_back();check(cl::samplePosterior(bad,s).reason=="invalid_projection","row dimension mismatch");
    bad=p;bad.output[3]=bad.output[2];check(cl::samplePosterior(bad,s).reason=="duplicate_output_mapping","duplicate coordinate mapping");
    bad=program(129);check(cl::samplePosterior(bad,s).reason=="program_bound_or_model_required","fixed history allocation bound");
    auto invalid=s;invalid.proposals=32000001;check(cl::samplePosterior(p,invalid).reason=="sampling_settings_bound","fixed work cap");
    invalid=s;invalid.calibration_box=2;check(cl::samplePosterior(p,invalid).reason=="sampling_settings_bound","calibration box bounds");
    bad=p;bad.steps[0].transition={{1}};check(cl::samplePosterior(bad,s).reason=="invalid_motion_program","transition dimensions");
    bad=p;bad.steps[0].process=bad.covariance;bad.steps[0].process[0][0]=-.1;check(cl::samplePosterior(bad,s).reason=="invalid_motion_program","no negative process covariance repair");
    bad=p;bad.faults.declared=false;check(cl::samplePosterior(bad,s).reason=="fault_model_required","fault prior declaration");
    bad=p;for(auto& step:bad.steps){step.evidence=cl::Evidence::ExogenousMissing;step.exogenous_missing_qualified=true;}
    check(cl::samplePosterior(bad,s).reason=="raw_evidence_required","missing factors cannot renew evidence");
    bad=p;bad.steps[1].evidence=cl::Evidence::ExogenousMissing;bad.steps[1].exogenous_missing_qualified=true;
    bad.steps[1].value={NAN,NAN};bad.steps[1].noise={{{NAN,NAN},{NAN,NAN}}};bad.steps[1].rows={};
    check(cl::samplePosterior(bad,s).reason=="posterior_sampling_budget","missing raw data need not be invented for likelihood one");
    bad=p;bad.covariance[0][0]=-1e-16;check(cl::samplePosterior(bad,s).reason=="invalid_joint_prior","strictly negative prior diagonal not repaired by PSD tolerance");
    bad=p;bad.covariance[0][1]=1e-16;check(cl::samplePosterior(bad,s).reason=="invalid_joint_prior","asymmetric input covariance not silently repaired");
    using cl::bounded_sampling_detail::acceptanceLower;
    check(acceptanceLower(0,1000,1e-6)==0,"zero accepts cannot bound discarded prior mass");
    near(acceptanceLower(1000,1000,1e-6),std::pow(1e-6,1./1000),1e-14,"exact all-success Bernoulli lower bound");
    // Exhaustive binomial probability of an erroneous lower bound, not a
    // simulation using the same sampler under test.
    for(unsigned n:{8,32,100})for(double probability:{.001,.02,.2,.5,.9,.999}){double error=0;
        for(unsigned k=0;k<=n;++k)if(acceptanceLower(k,n,.01)>probability){const double logp=std::lgamma(n+1)-std::lgamma(k+1)-std::lgamma(n-k+1)+k*std::log(probability)+(n-k)*std::log1p(-probability);error+=std::exp(logp);}
        check(error<=.01+1e-12,"Bernoulli lower bound has stated coverage on exhaustive grid");}
}
void envelopes(){const auto p=program();const auto& s=p.steps[0];std::mt19937_64 random(123);std::uniform_real_distribution<double> uniform(-6,6);
    const auto fixed=program(1,false);auto exact=cl::bounded_sampling_detail::project(fixed.steps[0].rows[0],fixed.covariance);
    for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)exact[a][b]+=fixed.steps[0].noise[a][b];
    near(cl::bounded_sampling_detail::boxLogPeak(fixed.steps[0],fixed.covariance,fixed.steps[0].noise,6),cl::bounded_sampling_detail::logPeak(exact),2e-10,"fixed-gain innovation peak exact limit");
    for(const auto& noise:{s.noise,p.faults.covariance}){const double bound=cl::bounded_sampling_detail::boxLogPeak(s,p.covariance,noise,6);
        for(unsigned i=0;i<5000;++i){const cl::Pair z{uniform(random),uniform(random)};auto h=s.rows[0];for(size_t a=0;a<2;++a)for(size_t j=0;j<4;++j)h[a][j]+=z[0]*s.rows[1][a][j]+z[1]*s.rows[2][a][j];
            auto covariance=cl::bounded_sampling_detail::project(h,p.covariance);for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)covariance[a][b]+=noise[a][b];
            check(cl::bounded_sampling_detail::logPeak(covariance)<=bound,"analytic envelope dominates interior innovation peak");}
    }
}
void summary(const char* name,const cl::SamplingResult& r,double seconds){
    std::cout<<"{\"case\":\""<<name<<"\",\"bound_available\":"<<(r.numerical_bound_available?"true":"false")<<",\"reason\":\""<<r.reason<<"\",\"proposals\":"<<r.proposals<<",\"accepted\":"<<r.accepted
      <<",\"stored\":"<<r.samples.size()<<",\"factor_evaluations\":"<<r.factor_evaluations<<",\"cdf_error\":"<<r.cdf_error<<",\"sampling_error\":"<<r.sampling_cdf_error<<",\"outside_mass_upper\":"<<r.outside_posterior_mass_upper
      <<",\"acceptance_lower\":"<<r.acceptance_lower<<",\"seconds\":"<<seconds<<"}\n";
}
cl::SamplingResult run(const char* name,const cl::SamplingProgram& p,cl::SamplingSettings settings){const auto begin=std::chrono::steady_clock::now();auto r=cl::samplePosterior(p,settings);
    summary(name,r,std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count());return r;}
void changingMotion(){auto p=trajectory(12);const auto truth=generate(p,194,true);cl::SamplingSettings settings;settings.proposals=300000;settings.maximum_cdf_error=.249;
    const auto r=run("changing_motion_12_iid_faults",p,settings);
    // Sampling budget, rather than a cap on exact mixture branches, is explicit.
    check(r.proposals==settings.proposals&&r.factor_evaluations<=128*settings.proposals,"bounded history work");
    check(r.reason=="posterior_sampling_budget"||r.reason=="cdf_error_budget"||r.numerical_bound_available,"no conditional numerical failure");
    if(r.numerical_bound_available)for(size_t i=0;i<4;++i){const auto band=r.cdfBounds(i,truth[i]);check(std::isfinite(band[0])&&band[0]<=band[1],"changing-motion CDF bounds finite");}
    // Every independent proposal carries the persistent calibration/bias prior
    // over the entire history. There is no reset at the old four-slot boundary.
    auto long_history=program(128);settings.proposals=300000;const auto long_result=run("static_128_iid_faults",long_history,settings);
    check(long_result.proposals==settings.proposals&&long_result.factor_evaluations<=128*settings.proposals,"128-fault history, no branch list");
    check(long_result.reason=="posterior_sampling_budget"||long_result.reason=="cdf_error_budget"||long_result.numerical_bound_available,"long history fails closed only on declared budget");
}
void calibration(double fault_probability,unsigned runs){unsigned available=0,negative_available=0;std::array<std::vector<cl::Pair>,4> pits,wrong;
    cl::SamplingSettings settings;settings.proposals=fault_probability?50000:150000;settings.maximum_cdf_error=.249;settings.maximum_samples=16384;
    for(unsigned run=0;run<runs;++run){auto p=program(3);p.faults.probability=fault_probability;const auto truth=generate(p,10000+run,false);settings.seed=90000+run;
        const auto result=cl::samplePosterior(p,settings);if(result.numerical_bound_available){++available;for(size_t i=0;i<4;++i)pits[i].push_back(result.cdfBounds(i,truth[i]));}
        for(auto& step:p.steps)for(double& v:step.value)v+=.2;
        settings.seed=190000+run;const auto negative=cl::samplePosterior(p,settings);if(negative.numerical_bound_available){++negative_available;for(size_t i=0;i<4;++i)wrong[i].push_back(negative.cdfBounds(i,truth[i]));}
    }
    // Report ALL runs; no calibration claim on the availability-selected subset.
    // For unavailable runs, the unknown PIT interval is [0,1].
    const double calibration_error=std::sqrt(std::log(8/1e-6)/(2*runs));double maximum_miss=0,negative_miss=0;
    for(size_t axis=0;axis<4;++axis)for(unsigned k=1;k<40;++k){const double t=k/40.;size_t definitely=0,possibly=runs-available,negative_definitely=0,negative_possibly=runs-negative_available;
        for(const auto& band:pits[axis]){definitely+=band[1]<=t;possibly+=band[0]<=t;}
        for(const auto& band:wrong[axis]){negative_definitely+=band[1]<=t;negative_possibly+=band[0]<=t;}
        const double miss=std::max(double(definitely)/runs-t,t-double(possibly)/runs);maximum_miss=std::max(maximum_miss,miss);
        negative_miss=std::max(negative_miss,std::max(double(negative_definitely)/runs-t,t-double(negative_possibly)/runs));
        check(miss<=calibration_error,"matched continuous/fault-model PIT compatible with uniform, including unavailable runs");}
    std::cout<<"{\"case\":\"continuous_model_calibration\",\"fault_probability\":"<<fault_probability<<",\"runs\":"<<runs<<",\"available\":"<<available<<",\"negative_available\":"<<negative_available<<",\"all_run_dkw_error\":"<<calibration_error
      <<",\"matched_pit_band_miss\":"<<maximum_miss<<",\"negative_pit_band_miss\":"<<negative_miss<<",\"qualification\":false}\n";
    check(available>0,"some matched posteriors have a numerical bound; all others remain in census");
    if(fault_probability==0)check(negative_miss>calibration_error,"unmodelled common bias must still fail all-run calibration");
}
}
int main(int argc,char** argv){try{const bool algebra_only=argc==2&&std::string(argv[1])=="--algebra-only";
    check(argc==1||algebra_only,"usage: test_relative_navigation_bounded_sampling [--algebra-only]");
    std::cout<<std::setprecision(12);contracts();envelopes();cl::SamplingSettings settings;settings.proposals=algebra_only?50000:300000;settings.maximum_cdf_error=algebra_only?.249:.02;
    const auto gaussian=run("gaussian_limit",program(1,false),settings);compare(gaussian,oracle(1,false),"Gaussian sampling reference");
    const auto continuous=run("continuous_gain_iid_faults",program(3),settings);compare(continuous,oracle(3,true),"continuous integration vs independent Hermite diagnostic");
    check(!continuous.confidence_qualified&&!continuous.control_qualified,"numerical accuracy does not qualify physical model");
    check(std::isnan(continuous.interval(0,.001)[0]),"do not invent tails below numerical resolution");
    auto moving=trajectory(2,false);moving.faults.probability=0;
    for(auto& step:moving.steps)step.value={.71,-.23};
    auto moving_settings=settings;moving_settings.calibration_box=8;if(!algebra_only)moving_settings.proposals=600000;
    const auto moving_result=run("gaussian_stochastic_exposure",moving,moving_settings);compare(moving_result,trajectoryBatch(moving),"stochastic exposure vs independent primitive batch");
    for(double probability:{0.,1.}){auto endpoint=program(1,false);endpoint.faults.probability=probability;
        const auto result=cl::samplePosterior(endpoint,settings);compare(result,oracle(1,false,probability),"fault model endpoint remains exact");}
    if(!algebra_only){settings.proposals=4000000;settings.maximum_cdf_error=.0062;
        const auto precise=run("continuous_joint_intervals",program(3),settings);compare(precise,oracle(3,true),"continuous four-coordinate interval resolution");
        for(size_t i=0;i<4;++i){const auto interval=precise.interval(i);check(std::isfinite(interval[0])&&interval[0]<interval[1],"joint 95 percent intervals resolved");}
        changingMotion();calibration(0,128);calibration(.15,64);}
    std::cout<<"{\"scope\":\"offline_bounded_posterior_sampling\",\"checks\":"<<checks<<",\"ensembles_run\":"<<(algebra_only?"false":"true")<<",\"physical_qualification\":false,\"control_authority\":false}\n";return 0;
}catch(const std::exception& e){std::cerr<<"bounded posterior sampling: "<<e.what()<<'\n';return 1;}}
