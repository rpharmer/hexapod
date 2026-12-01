#include "support/relative_navigation_latent_integral.hpp"
#include "support/relative_navigation_latent_slice.hpp"
#include <nlohmann/json.hpp>
#include <charconv>
#include <iostream>
#include <chrono>
#include <set>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;using Noise=test_local::relative_navigation::Noise;
namespace {
unsigned checks{};void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
cl::ContinuousInputSettings settings(bool drift=true){cl::ContinuousInputSettings s;s.declared=true;s.faults=sc::settings().faults;const auto a=sc::continuousLoading(),b=sc::driftLoading();
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<2;++k){s.initial_covariance[i][j]+=a[i][k]*a[j][k];if(drift)s.walk_density_covariance[i][j]+=b[i][k]*b[j][k];}
    return s;}
std::vector<cl::LatentTrajectory> models(const cl::ContinuousInputSettings& s){std::vector<cl::LatentTrajectory> out;for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior)out.emplace_back(s,scenario,node,sc::nominal(0));return out;}
std::vector<double> priorWeights(){std::vector<double> out;for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior)out.push_back(scenario.weight*node.weight);return out;}
void advance(std::vector<cl::LatentTrajectory>& bank,const sc::Fixture& f,unsigned end,bool delayed){
    for(auto& model:bank){check(model.declare(sc::plan(end)),"capture declared before raw evidence");for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"chronological nonlinear prediction");
        if(delayed){for(unsigned i:{end,end-1})check(model.update(f.records[i-1],sc::time(end)),"reordered original raw/missing observation");}
        else for(unsigned i=end-1;i<=end;++i)check(model.update(f.records[i-1],sc::time(i)),"original raw likelihood admission");}}
cl::Pair independentImage(const std::vector<cl::LatentTrajectory::State>& path,unsigned end,cl::Pair gain){
    const unsigned begin=end>1?end-2:0;cl::Pair value{-path[end][11],-path[end][12]};
    for(unsigned i=begin+1;i<=end;++i){auto a=sc::nominal(i-1),b=sc::nominal(i);const auto& x=path[i-1];const auto& y=path[i];
        const auto correct=[](auto& k,const auto& s){k.body_gyro.x-=s[5];k.body_gyro.y-=s[6];k.body_gyro.z-=s[7];k.height_m-=s[8];k.roll-=s[9];k.pitch-=s[10];};correct(a,x);correct(b,y);
        const double r=.5*(a.roll+b.roll),p=.5*(a.pitch+b.pitch),yaw=.5*(x[4]+y[4]);const sc::Triple mount{.03,-.015,.01},beam{0,0,-1},omega{b.body_gyro.x,b.body_gyro.y,b.body_gyro.z};
        const double range=(.5*(a.height_m+b.height_m)+sc::rotate(mount,r,p,yaw)[2])/(-sc::rotate(beam,r,p,yaw)[2]);const sc::Triple velocity{(y[0]-x[0])/.02,(y[1]-x[1])/.02,0};
        const auto lever=sc::cross(omega,mount),spin=sc::cross(omega,beam);const std::array<sc::Triple,2> axes{{{1,0,0},{0,-1,0}}};
        for(size_t axis=0;axis<2;++axis)value[axis]+=(1-gain[axis])*(sc::dot(velocity,sc::rotate(axes[axis],r,p,yaw))+sc::dot(lever,axes[axis]))/(range*(end-begin))+(1-gain[axis])*sc::dot(spin,axes[axis])/(end-begin);
    }return value;
}
void contracts(){
    check(cl::normalizedLatentWeights(priorWeights(),6)&&!cl::normalizedLatentWeights({1,-1},2)&&!cl::normalizedLatentWeights({.2,.2},2)&&!cl::normalizedLatentWeights({},0),"original six-node mass is normalized, invalid/empty priors rejected");
    check(!cl::finishLatentSamples({},6,256,{}).computed,"empty empirical posterior never reports numerical success");
    const auto fixture=sc::generate(16,990901,sc::Profile::StochasticDrift);auto bank=models(settings()),reordered=bank;
    auto admission=bank[0];check(admission.declare(sc::plan(2))&&admission.predict(sc::nominal(1))&&admission.predict(sc::nominal(2)),"fresh admission contract setup");
    auto invalid=fixture.records[0];invalid.evidence=static_cast<cl::Evidence>(255);check(!admission.update(invalid,sc::time(2))&&admission.records().empty(),"unknown evidence cannot silently become missing likelihood");
    invalid.evidence=cl::Evidence::GateOnlyCensored;check(!admission.update(invalid,sc::time(2))&&admission.records().empty(),"censored evidence rejected without pretending it was raw");
    invalid.evidence=cl::Evidence::ExogenousMissing;invalid.exogenous_missing_qualified=false;check(!admission.update(invalid,sc::time(2))&&admission.records().empty(),"unqualified missing event rejected atomically");
    for(unsigned end=2;end<=16;end+=2){advance(bank,fixture,end,false);advance(reordered,fixture,end,true);}
    for(size_t node=0;node<bank.size();++node){const auto& model=bank[node];check(model.valid()&&model.complete()&&model.dimension()==102,"all six gain/input nodes and original process rank retained");
        const std::vector<double> zero(model.dimension());cl::LatentTrajectory::Evaluation a,b;check(model.evaluate(zero,a)&&reordered[node].evaluate(zero,b)&&a.path==b.path&&a.predicted==b.predicted&&a.log_likelihood==b.log_likelihood,"chronological/reordered exact likelihood equality");
        for(size_t i=0;i<a.predicted.size();++i){const auto expected=independentImage(a.path,unsigned(i+1),model.node().gain);for(size_t axis=0;axis<2;++axis)check(std::abs(a.predicted[i][axis]-expected[axis])<1e-12,"nonlinear exposure against independent trigonometric renderer");}
        sc::Random paths{744037+node};
        for(unsigned trial=0;trial<64;++trial){auto raw=zero;for(double& x:raw)x=.4*paths.normal();std::vector<double> mapped;double determinant=0;cl::LatentTrajectory::Evaluation point,unmapped;
            check(model.transport(zero,raw,mapped,determinant)&&model.evaluate(mapped,point)&&model.evaluate(raw,unmapped),"random nonzero chronological paths, no point clipping");
            for(size_t i=0;i<point.path.size();++i)for(size_t j:{size_t(0),size_t(1),size_t(2),size_t(3),size_t(11),size_t(12)})check(std::abs(point.path[i][j]-unmapped.path[i][j])<1e-12,"domain transport leaves independent motion and bias exactly unchanged");
            for(size_t i=0;i<point.predicted.size();++i){const auto expected=independentImage(point.path,unsigned(i+1),model.node().gain);for(size_t axis=0;axis<2;++axis)check(std::abs(point.predicted[i][axis]-expected[axis])<1e-12,"nonzero shared gyro/height/attitude exposure agrees with independent renderer");}
        }
        auto copy=model;check(copy.update(fixture.records.back(),sc::time(16)),"identical raw replay is idempotent");auto changed=fixture.records.back();changed.packet.mean_rate[0]+=.001;check(!copy.update(changed,sc::time(16)),"conflicting duplicate rejected");
        check(copy.eligible(sc::time(16))&&!copy.eligible(sc::time(16)+50001),"original 50ms freshness gate preserved");check(copy.update(fixture.records.back(),sc::time(16)+50001)&&!copy.eligible(sc::time(16)+50001),"duplicate receipt never refreshes acquisition-time evidence");
        cl::LatentTrajectory::Evaluation after;check(copy.evaluate(zero,after)&&after.path==a.path&&after.predicted==a.predicted&&after.log_likelihood==a.log_likelihood,"duplicate/conflict cannot tighten posterior");
        double log_product=0;for(size_t i=0;i<model.records().size();++i)log_product+=model.packetLog(model.records()[i].packet.mean_rate,a.predicted[i],model.records()[i].packet.camera_noise);check(log_product==a.log_likelihood,"original normalized mixture factors applied once");
        auto z=zero;std::fill(z.begin(),z.end(),1e6);cl::LatentTrajectory::Evaluation sentinel;sentinel.log_likelihood=42;check(!model.evaluate(z,sentinel)&&sentinel.log_likelihood==42,"out-of-domain latent rejects whole evaluation, no clipping or partial result");
    }
    // The full Bernoulli sum equals the product of mixture factors; this is
    // exact marginalization, NOT choosing or pruning fault histories.
    const auto& model=bank[0];cl::LatentTrajectory::Evaluation value;check(model.evaluate(std::vector<double>(model.dimension()),value),"fault enumeration reference point");double enumerated=0;
    for(unsigned mask=0;mask<16;++mask){double l=0;for(size_t i=0;i<4;++i){const auto& r=model.records()[i];const bool fault=(mask>>i)&1;const cl::Pair error{r.packet.mean_rate[0]-value.predicted[i][0],r.packet.mean_rate[1]-value.predicted[i][1]};
            l+=std::log(fault?.15:.85)+cl::LatentTrajectory::gaussianLog(error,fault?model.faultModel().covariance:r.packet.camera_noise);}enumerated+=std::exp(l);}
    double product=0;for(size_t i=0;i<4;++i)product+=model.packetLog(model.records()[i].packet.mean_rate,value.predicted[i],model.records()[i].packet.camera_noise);check(std::abs(std::log(enumerated)-product)<1e-12,"all 16 fault histories retain exact original mass");
    // Affine proposal's sampling and density-ratio identities against an
    // independent dense Gaussian calculation, including correlated noise.
    cl::LatentProposal proposal;proposal.mean.resize(3);proposal.covariance=cl::TrajectorySquare(3);for(size_t i=0;i<3;++i)proposal.covariance[i][i]=1;
    for(unsigned i=0;i<2;++i){cl::LatentProposal::Factor f;f.h={std::vector<double>{1,.2,double(i)},std::vector<double>{-.3,1,.4}};f.offset={.1,-.1};f.observed={.3,-.2};f.noise={{{.03,.004},{.004,.02}}};
        std::vector<cl::Pair> ph(3);for(size_t j=0;j<3;++j)for(size_t k=0;k<3;++k)for(size_t a=0;a<2;++a)ph[j][a]+=proposal.covariance[j][k]*f.h[a][k];cl::Pair error=f.observed;
        for(size_t a=0;a<2;++a){error[a]-=f.offset[a];for(size_t j=0;j<3;++j)error[a]-=f.h[a][j]*proposal.mean[j];}
        std::vector<double> next(3);cl::TrajectorySquare p(3);f.gain.resize(3);const auto u=cl::conditionGaussianPrepared(proposal.mean,proposal.covariance,f.h,error,f.noise,3,ph,f.gain,next,p);
        check(u.valid,"exact affine proposal setup");proposal.mean=next;proposal.covariance=p;proposal.log_normalizer+=u.log_likelihood;proposal.factors.push_back(f);}
    proposal.valid=true;sc::Random random{744017};constexpr unsigned draws=32768;std::array<double,3> sum{};std::array<std::array<double,3>,3> second{};
    for(unsigned i=0;i<draws;++i){const auto z=proposal.sample(random,false);for(size_t j=0;j<3;++j){sum[j]+=z[j]/draws;for(size_t k=0;k<3;++k)second[j][k]+=z[j]*z[k]/draws;}}
    for(size_t i=0;i<3;++i){check(std::abs(sum[i]-proposal.mean[i])<5*std::sqrt(proposal.covariance[i][i]/draws),"Matheron sample mean agrees with exact posterior");for(size_t j=0;j<3;++j)check(std::abs(second[i][j]-sum[i]*sum[j]-proposal.covariance[i][j])<5*std::sqrt((proposal.covariance[i][i]*proposal.covariance[j][j]+proposal.covariance[i][j]*proposal.covariance[i][j])/draws),"Matheron full covariance oracle");}
    // Dense 3x3 determinant, independently normalized density ratio.
    const auto& p=proposal.covariance;const double det=p[0][0]*(p[1][1]*p[2][2]-p[1][2]*p[2][1])-p[0][1]*(p[1][0]*p[2][2]-p[1][2]*p[2][0])+p[0][2]*(p[1][0]*p[2][1]-p[1][1]*p[2][0]);
    for(double t:{-2.,0.,1.,3.}){const std::vector<double> z{t,.3*t,-.4*t};auto d=z;for(size_t i=0;i<3;++i)d[i]-=proposal.mean[i];std::vector<double> solved;check(cl::positiveSolve(p,d,solved),"dense proposal solve");double q=0,prior=0;for(size_t i=0;i<3;++i){q+=d[i]*solved[i];prior+=z[i]*z[i];}check(std::abs(proposal.logRatio(z)+.5*(std::log(det)+q-prior))<1e-10,"q/p0 exactly matches normalized dense Gaussian, not nonlinear evidence");}
    proposal.shift={.2,-.3,.1};for(double t:{-2.,0.,1.,3.}){const std::vector<double> z{t,.3*t,-.4*t};auto d=z;for(size_t i=0;i<3;++i)d[i]-=proposal.mean[i]+proposal.shift[i];std::vector<double> solved;check(cl::positiveSolve(p,d,solved),"translated proposal dense solve");double q=0,prior=0;for(size_t i=0;i<3;++i){q+=d[i]*solved[i];prior+=z[i]*z[i];}
        check(std::abs(proposal.logRatio(z)+.5*(std::log(det)+q-prior))<1e-10&&std::abs(proposal.precisionNorm(z)-q)<1e-9,"translated proposal density and precision exactly normalized");}
    // Independent finite-difference determinant of the six-dimensional map.
    auto initial=models(settings(false))[0];const size_t n=initial.dimension();std::vector<double> center(n),raw(n);for(size_t i=0;i<n;++i)raw[i]=.37*(i+1);std::vector<double> mapped;double logdet=0;
    check(initial.transport(center,raw,mapped,logdet),"domain transport reference point");cl::TrajectorySquare jac(n);
    for(size_t j=0;j<n;++j){auto lo=raw,hi=raw;lo[j]-=1e-5;hi[j]+=1e-5;std::vector<double> a,b;double unused=0;check(initial.transport(center,lo,a,unused)&&initial.transport(center,hi,b,unused),"domain transport derivative probes");for(size_t i=0;i<n;++i)jac[i][j]=(b[i]-a[i])/2e-5;}
    double numerical_logdet=0;for(size_t k=0;k<n;++k){size_t pivot=k;for(size_t i=k+1;i<n;++i)if(std::abs(jac[i][k])>std::abs(jac[pivot][k]))pivot=i;
        check(std::abs(jac[pivot][k])>1e-12,"finite-difference determinant nonsingular");for(size_t j=k;j<n;++j)std::swap(jac[k][j],jac[pivot][j]);numerical_logdet+=std::log(std::abs(jac[k][k]));for(size_t i=k+1;i<n;++i){const double factor=jac[i][k]/jac[k][k];for(size_t j=k+1;j<n;++j)jac[i][j]-=factor*jac[k][j];}}
    check(std::abs(numerical_logdet-logdet)<1e-7,"input-subspace ray determinant independently checked with untouched motion block");
    // Scalar conditional-domain Gaussian oracle. Unlike a replacement bounded
    // prior, density-corrected transport recovers the original Gaussian law
    // within D, including its NONUNIT domain normalizer.
    cl::ContinuousInputSettings scalar;scalar.declared=scalar.faults.declared=true;scalar.acceleration_density=0;scalar.initial_covariance[3][3]=.04*.04;cl::SharedInputScenario scenario;cl::Node atom;
    cl::LatentTrajectory scalar_model(scalar,scenario,atom,sc::nominal(0));check(scalar_model.valid()&&scalar_model.dimension()==1,"scalar transport oracle setup");
    const double upper=(sc::nominal(0).height_m-.08)/.04,phi=std::exp(-.5*upper*upper)/std::sqrt(2*sc::pi),mass=.5*std::erfc(-upper/std::sqrt(2.)),expected_mean=-phi/mass,expected_variance=1-upper*phi/mass-expected_mean*expected_mean;
    constexpr unsigned panels=32768;double z0=0,z1=0,z2=0,naive=0;
    for(unsigned i=0;i<panels;++i){const double u=(i+.5)/panels,r=(2*u-1)/std::sqrt(2*u*(1-u));std::vector<double> x;double determinant=0;check(scalar_model.transport({0},{r},x,determinant),"every scalar quadrature point mapped, none discarded");
        const double weight=std::exp(-.5*(std::log(2*sc::pi)+x[0]*x[0])-cl::LatentProposal::studentLog(1,r*r,0)+determinant);z0+=weight/panels;z1+=weight*x[0]/panels;z2+=weight*x[0]*x[0]/panels;naive+=x[0]*x[0]/panels;}
    check(std::abs(z0-mass)<1e-6&&std::abs(z1/z0-expected_mean)<1e-6&&std::abs(z2/z0-std::pow(z1/z0,2)-expected_variance)<1e-6,"density-corrected transport recovers analytic original Gaussian domain mass/mean/variance");
    check(std::abs(naive-expected_variance)>1e-3,"negative control detects silently using transported proposal as a new prior");
    const auto constant=cl::integrateLatentTrajectories({scalar_model},{1},32768,744019);check(constant.computed&&std::abs(constant.log_evidence-std::log(mass))<5*constant.log_evidence_se,"constant-likelihood integral retains explicit Gaussian domain normalizer");
    std::cout<<json{{"case","density_corrected_domain_transport"},{"normalizer",z0},{"analytic_normalizer",mass},{"mean",z1/z0},{"variance",z2/z0-std::pow(z1/z0,2)},{"analytic_variance",expected_variance},{"naive_transported_second_moment",naive},{"confidence_qualified",false}}.dump()<<'\n';
    std::cout<<json{{"case","latent_chronological_contracts"},{"checks",checks},{"all_six_prior_nodes",true},{"fault_labels_marginalized_not_pruned",true},{"confidence_qualified",false}}.dump()<<'\n';
}
void fittedProposalContracts(){
    const auto fixture=sc::generate(16,990901,sc::Profile::StochasticDrift);auto bank=models(settings());advance(bank,fixture,2,false);advance(bank,fixture,4,false);
    const auto& model=bank[0];const auto proposal=cl::fitLatentProposal(model);check(proposal.valid,"actual chronological fitted proposal valid");const size_t n=model.dimension();std::vector<double> center=proposal.mean;for(size_t j=0;j<n;++j)center[j]+=proposal.shift[j];
    cl::TrajectorySquare lower(n);double logdet=0;
    for(size_t i=0;i<n;++i)for(size_t j=0;j<=i;++j){double value=proposal.covariance[i][j];for(size_t k=0;k<j;++k)value-=lower[i][k]*lower[j][k];if(i==j){check(value>0,"independent fitted-proposal Cholesky positive");lower[i][j]=std::sqrt(value);logdet+=std::log(value);}else lower[i][j]=value/lower[j][j];}
    check(std::abs(logdet-proposal.log_covariance_determinant)<1e-8,"actual fitted determinant agrees with independent dense Cholesky");
    sc::Random random{744043};std::vector<double> sums(n),seconds(n);constexpr unsigned draws=32768;
    const std::vector<double> origin(n);double target_at_center=0,base_at_center=0;
    for(unsigned draw=0;draw<draws;++draw){const auto x=proposal.sample(random,false);for(size_t j=0;j<n;++j){sums[j]+=x[j]/draws;seconds[j]+=x[j]*x[j]/draws;}
        if(draw<16){std::vector<double> d=x;double prior_norm=0;for(size_t j=0;j<n;++j){d[j]-=center[j];prior_norm+=x[j]*x[j];}double quadratic=0;for(size_t j=0;j<n;++j){for(size_t k=0;k<j;++k)d[j]-=lower[j][k]*d[k];d[j]/=lower[j][j];quadratic+=d[j]*d[j];}
            check(std::abs(proposal.logRatio(x)+.5*(logdet+quadratic-prior_norm))<1e-7,"actual chronology proposal density exactly matches its sampler covariance");}}
    for(size_t j=0;j<n;++j){check(std::abs(sums[j]-center[j])<6*std::sqrt(proposal.covariance[j][j]/draws),"actual fitted sampling mean independent oracle");check(std::abs(seconds[j]-sums[j]*sums[j]-proposal.covariance[j][j])<6*proposal.covariance[j][j]*std::sqrt(2./draws),"actual fitted sampling variance independent oracle");}
    const auto normal=[](const auto& z){double sum=0;for(double v:z)sum+=v*v;return -.5*(z.size()*std::log(2*sc::pi)+sum);};
    const auto target=[&](const auto& raw){std::vector<double> z;double determinant=0;cl::LatentTrajectory::Evaluation value;check(model.transport(origin,raw,z,determinant)&&model.evaluate(z,value),"no-move annealing full-model target");return normal(z)+determinant+value.log_likelihood;};
    const auto base=[&](const auto& z){return normal(z)+proposal.logRatio(z);};const auto no_move=[](auto&,const auto&,unsigned){return true;};target_at_center=target(center);base_at_center=base(center);
    for(unsigned temperatures:{1U,16U,64U}){auto x=center;double weight=0;check(cl::annealedPath(x,weight,temperatures,target,base,no_move)&&std::abs(weight-(target_at_center-base_at_center))<1e-10,"no-move full-history AIS exactly equals ordinary importance weight at every temperature count");}
    std::cout<<json{{"case","fitted_chronological_proposal_contracts"},{"checks",checks},{"dimension",n},{"draws",draws},{"log_covariance_determinant",logdet},{"confidence_qualified",false}}.dump()<<'\n';
}
void sliceContracts(){
    sc::Random random{744029};std::vector<double> current{0},center{-.3};uint64_t evaluations=0;
    const auto normal=[](double x,double m,double variance){return -.5*(std::log(2*sc::pi*variance)+std::pow(x-m,2)/variance);};
    const auto target=[&](const auto& x){return 2.7+normal(x[0],1.2,.4);};const auto reference=[&](const auto& x){return normal(x[0],-.3,1.4*1.4);};const auto draw=[&](){return std::vector<double>{-.3+1.4*random.normal()};};
    double first=0,second=0;constexpr unsigned count=8192;
    for(unsigned i=0;i<256+count;++i){check(cl::ellipticalTransition(current,center,target,draw,reference,random,evaluations),"Gaussian-reference elliptical update preserves exact target, no surrogate");if(i>=256){first+=current[0]/count;second+=current[0]*current[0]/count;}}
    check(std::abs(first-1.2)<.05&&std::abs(second-first*first-.4)<.05,"elliptical posterior mean/variance independent Gaussian oracle");
    const auto constant=cl::bridgeNormalizer(std::vector<double>(64,2.7),std::vector<double>(64,2.7));check(constant.valid&&std::abs(constant.log_evidence-2.7)<1e-12,"bridge normalizer constant-ratio identity");
    std::vector<double> proposals,posterior;for(unsigned i=0;i<32768;++i){const auto x=draw();proposals.push_back(target(x)-reference(x));const std::vector<double> y{1.2+std::sqrt(.4)*random.normal()};posterior.push_back(target(y)-reference(y));}
    const auto bridge=cl::bridgeNormalizer(proposals,posterior);check(bridge.valid&&std::abs(bridge.log_evidence-2.7)<.03,"bridge evidence independent normalized Gaussian oracle");
    std::vector<double> constant_state{0};double constant_weight=0;const auto base=[&](const auto& x){return normal(x[0],0,1);};const auto constant_target=[&](const auto& x){return base(x)+2.7;};
    const auto move=[&](auto& x,const auto& density,unsigned){const auto nu=[&](){return std::vector<double>{random.normal()};};return cl::ellipticalTransition(x,std::vector<double>{0},density,nu,base,random,evaluations);};
    check(cl::annealedPath(constant_state,constant_weight,64,constant_target,base,move)&&std::abs(constant_weight-2.7)<1e-12,"annealing weights telescope to one original likelihood, not repeated observations");
    double maximum=-INFINITY;std::vector<double> log_weights,endpoints;
    for(unsigned run=0;run<4096;++run){std::vector<double> state{random.normal()};double w=0;check(cl::annealedPath(state,w,32,target,base,move),"independent annealed Gaussian reference path");maximum=std::max(maximum,w);log_weights.push_back(w);endpoints.push_back(state[0]);}
    double sum=0,mean=0,variance=0;for(size_t i=0;i<log_weights.size();++i){const double w=std::exp(log_weights[i]-maximum);sum+=w;mean+=w*endpoints[i];}mean/=sum;
    for(size_t i=0;i<log_weights.size();++i)variance+=std::exp(log_weights[i]-maximum)*std::pow(endpoints[i]-mean,2)/sum;
    check(std::abs(maximum+std::log(sum/log_weights.size())-2.7)<.03&&std::abs(mean-1.2)<.05&&std::abs(variance-.4)<.05,"annealed normalizer and weighted posterior agree with independent Gaussian oracle");
    std::cout<<json{{"case","elliptical_slice_bridge_contracts"},{"checks",checks},{"posterior_mean",first},{"posterior_variance",second-first*first},{"log_normalizer",bridge.log_evidence},{"analytic_log_normalizer",2.7},{"slice_evaluations",evaluations},{"confidence_qualified",false}}.dump()<<'\n';
}
json scoreJson(const sc::Score& s){json axes=json::object();for(size_t i=0;i<15;++i)axes[sc::names[i]]={{"coverage",double(s.covered[i])/s.attempted},{"pit_ks",s.available?json(sc::ks(s.pit[i])):json(nullptr)},{"binomial_lower_p",sc::binomialLower(s.covered[i],s.attempted)},
        {"rmse",s.available?json(std::sqrt(s.squared[i]/s.available)):json(nullptr)},{"mean_error",s.available?json(s.error_sum[i]/s.available):json(nullptr)},{"mean_variance",s.available?json(s.variance[i]/s.available):json(nullptr)}};
    return {{"attempted",s.attempted},{"available",s.available},{"joint_coverage",double(s.joint_covered)/s.attempted},{"joint_binomial_lower_p",sc::binomialLower(s.joint_covered,s.attempted)},{"axes",axes}};}
void domainAudit(unsigned steps,unsigned draws,uint64_t seed){
    auto bank=models(settings());const auto fixture=sc::generate(steps,seed,sc::Profile::StochasticDrift);for(unsigned end=2;end<=steps;end+=2)advance(bank,fixture,end,false);
    const auto weights=priorWeights();json nodes=json::array();double outside_mass=0,variance=0;
    for(size_t node=0;node<bank.size();++node){sc::Random random{seed+0x417c8edULL*(node+1)};unsigned outside=0;json reasons=json::object(),first_frames=json::object();
        for(unsigned draw=0;draw<draws;++draw){std::vector<double> z(bank[node].dimension());for(double& x:z)x=random.normal();cl::LatentTrajectory::Evaluation value;cl::LatentTrajectory::Failure failure;
            if(!bank[node].evaluate(z,value,false,&failure)){++outside;const std::string reason=failure.reason,frame=std::to_string(failure.frame);reasons[reason]=reasons.value(reason,0U)+1;first_frames[frame]=first_frames.value(frame,0U)+1;}}
        const double mass=double(outside)/draws;outside_mass+=weights[node]*mass;variance+=weights[node]*weights[node]*mass*(1-mass)/draws;
        nodes.push_back({{"node",node},{"draws",draws},{"outside",outside},{"outside_probability",mass},{"wilson_95_diagnostic",sc::wilson(outside,draws)},{"reasons",reasons},{"first_failed_frames",first_frames}});}
    std::cout<<json{{"case","original_gaussian_domain_audit"},{"steps",steps},{"draws_per_node",draws},{"seed",seed},{"nodes",nodes},{"outside_prior_probability",outside_mass},{"monte_carlo_se_diagnostic",std::sqrt(variance)},
        {"posterior_constructed",false},{"samples_deleted_from_inference",false},{"domain_conditioning_is_a_model_restriction",true},{"original_truth_changed",false},{"confidence_qualified",false}}.dump()<<std::endl;
}
void experiment(unsigned runs,unsigned steps,unsigned draws,uint64_t seed,bool missing,bool transport,bool slice,unsigned warmup,bool annealed,unsigned temperatures){const auto started=std::chrono::steady_clock::now();const auto profile=missing?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift;
    std::array<sc::Score,3> scores;const std::array<unsigned,3> ends{4,12,steps};json failures=json::array(),diagnostics=json::array();uint64_t fingerprint=14695981039346656037ULL;unsigned withheld=0,recovered=0;
    for(unsigned run=0;run<runs;++run){const auto fixture=sc::generate(steps,seed+run,profile);sc::hashFixture(fingerprint,fixture);auto bank=models(settings());
        for(unsigned end=2;end<=steps;end+=2){advance(bank,fixture,end,missing);if(missing&&(end==10||end==12)){check(!bank[0].eligible(sc::time(end)),"missing-evidence outage must withhold eligibility");++withheld;}if(missing&&end==14){check(bank[0].eligible(sc::time(end)),"fresh original raw evidence recovers eligibility");++recovered;}
            for(size_t at=0;at<3;++at)if(end==ends[at]){
                if(missing&&end==12)continue;
                const uint64_t integration_seed=0x4f2bc7a9ULL+(seed+run)*1009+end*17;cl::SliceAudit slice_audit;cl::AnnealedAudit annealed_audit;
                const auto posterior=annealed?cl::annealedLatentTrajectories(bank,priorWeights(),draws,temperatures,integration_seed,annealed_audit):slice?cl::sliceLatentTrajectories(bank,priorWeights(),draws,warmup,integration_seed,slice_audit):cl::integrateLatentTrajectories(bank,priorWeights(),draws,integration_seed,transport);scores[at].add(posterior,fixture.truth[end],seed+run);
                diagnostics.push_back({{"seed",seed+run},{"frame",end},{"computed",posterior.computed},{"reason",posterior.reason},{"ess",posterior.ess},{"node_ess",posterior.node_ess},{"node_probability",posterior.node_probability},{"maximum_normalized_weight",posterior.maximum_weight},{"log_evidence",posterior.log_evidence},{"log_evidence_se_diagnostic",posterior.log_evidence_se},{"attempted_draws",posterior.attempted}});
                if(slice)diagnostics.back()["slice_bridge"]={{"chains_per_node",2},{"draws_per_chain",draws},{"warmup_per_chain",warmup},{"node_log_evidence",slice_audit.log_evidence},{"bridge_overlap",slice_audit.overlap},{"maximum_split_rhat_per_node",slice_audit.max_split_rhat},{"target_evaluations",slice_audit.target_evaluations},{"chain_convergence_qualified",false},{"importance_ess_not_a_chain_ess",true}};
                if(annealed)diagnostics.back()["annealed"]={{"temperatures",temperatures},{"independent_paths",annealed_audit.paths},{"slice_target_evaluations",annealed_audit.target_evaluations},{"resampling",false},{"hypothesis_pruning",false},{"endpoint_likelihood_power",1}};
                if(!posterior.computed)failures.push_back({{"seed",seed+run},{"frame",end},{"reason",posterior.reason},{"node",posterior.bad_node},{"draw",posterior.bad_draw},{"prior_draw",posterior.failed_draw_from_prior},
                    {"failure",{{"frame",posterior.failure.frame},{"reason",posterior.failure.reason},{"height",posterior.failure.height},{"roll",posterior.failure.roll},{"pitch",posterior.failure.pitch},{"gyro_norm",posterior.failure.gyro_norm}}}});
            }}std::cerr<<"history "<<run+1<<'/'<<runs<<" complete\n";
    }
    constexpr double alpha=.01/(31*3*2);const double bound=std::sqrt(std::log(2*31*3*2/.01)/(2*runs));bool passed=failures.empty();json endpoints=json::array();
    for(size_t at=0;at<3;++at){if(missing&&ends[at]==12)continue;auto row=scoreJson(scores[at]);row["frame"]=ends[at];bool calibrated=scores[at].available==runs&&sc::binomialLower(scores[at].joint_covered,runs)>alpha;
        for(size_t i=0;i<15;++i)calibrated=calibrated&&sc::ks(scores[at].pit[i])<=bound&&sc::binomialLower(scores[at].covered[i],runs)>alpha;
        row["original_statistical_screen_passed"]=calibrated;passed=passed&&(runs<128||calibrated);endpoints.push_back(row);}
    std::cout<<json{{"case","original_latent_trajectory_integral"},{"method",annealed?"annealed_importance":slice?"elliptical_slice_bridge":"importance"},{"runs",runs},{"steps",steps},{"draws_per_prior_node",draws},{"seed",seed},{"profile",sc::name(profile)},{"stimulus_fnv1a64",fingerprint},{"generator_version",1},{"prior_nodes",6},{"target","original_Gaussian_density_times_original_fault_mixture_and_explicit_validity_domain_indicator"},{"domain_conditioning_explicit",true},{"evidence_kind","joint_data_and_domain_not_conditional_data_evidence"},{"outside_domain_prior_mass_qualified",false},{"point_policy","all_retained_draws_valid_no_point_pruning_or_sampler_fallback"},{"domain_transport",transport},{"proposal","explicit_importance_or_slice_or_annealed_no_automatic_fallback"},{"endpoints",endpoints},{"failures",failures},{"integrals",diagnostics},{"family_dkw_bound",bound},{"binomial_per_check_alpha",alpha},{"elapsed_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()},{"original_screens_required",runs>=128},{"experiment_passed",passed},{"confidence_qualified",false},{"control_qualified",false},{"deadline_qualified",false}}.dump()<<std::endl;
    if(missing)check(withheld==2*runs&&recovered==runs,"each missing-history run withholds and recovers under unchanged freshness limits");
    check(passed,"original-law experiment failed; inspect unavailable/coverage results; no fallback");
}
}
int main(int argc,char** argv){try{if(argc==1){contracts();sliceContracts();fittedProposalContracts();return 0;}unsigned runs=1,steps=16,draws=4096,warmup=1024,temperatures=64;uint64_t seed=990901;bool missing=false,transport=true,slice=false,annealed=false,domain=false;std::set<std::string> seen;
    for(int i=1;i<argc;++i){const std::string option=argv[i];check(i+1<argc&&seen.insert(option).second,"missing/duplicate experiment option");const std::string value=argv[++i];uint64_t number=0;
        if(option=="--profile"){check(value=="drift"||value=="missing","profile drift/missing required");missing=value=="missing";continue;}
        if(option=="--domain-transport"){check(value=="on"||value=="off","domain transport on/off required");transport=value=="on";continue;}
        if(option=="--method"){check(value=="importance"||value=="slice"||value=="annealed"||value=="domain-audit","method importance/slice/annealed/domain-audit required");slice=value=="slice";annealed=value=="annealed";domain=value=="domain-audit";continue;}
        const auto [end,error]=std::from_chars(value.data(),value.data()+value.size(),number);check(error==std::errc{}&&end==value.data()+value.size(),"unsigned integer required");
        if(option=="--runs"){check(number>=1&&number<=128,"runs 1..128");runs=unsigned(number);}else if(option=="--steps"){check(number>=16&&number<=64&&number%2==0,"even steps 16..64");steps=unsigned(number);}else if(option=="--draws"){check(number>=256&&number<=65536,"draws 256..65536");draws=unsigned(number);}else if(option=="--warmup"){check(number>=256&&number<=16384,"warmup 256..16384");warmup=unsigned(number);}else if(option=="--temperatures"){check(number>=16&&number<=512,"temperatures 16..512");temperatures=unsigned(number);}else if(option=="--seed")seed=number;else check(false,"unknown experiment option");}
    check(seed<=UINT64_MAX-runs&&(!slice||(transport&&draws%2==0))&&(!annealed||transport),"seed overflow or unsupported sampler options");if(domain){check(runs==1&&!missing&&transport,"domain audit has one independent prior campaign, no observation profile or transport override");domainAudit(steps,draws,seed);}else experiment(runs,steps,draws,seed,missing,transport,slice,warmup,annealed,temperatures);
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
