#include "support/relative_navigation_local_mixture_batch.hpp"
#include "support/relative_navigation_batch_uncertainty.hpp"
#include "support/relative_navigation_shared_coverage.hpp"
#include <nlohmann/json.hpp>
#include <charconv>
#include <chrono>
#include <iostream>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
using Noise=test_local::relative_navigation::Noise;
namespace {
unsigned checks{};
void check(bool ok,const char* why) {++checks;if(!ok)throw std::runtime_error(why);}
void close(double a,double b,double tolerance,const char* why) {
    if(!std::isfinite(a)||!std::isfinite(b)||std::abs(a-b)>tolerance)
        std::cerr<<why<<": actual="<<a<<", expected="<<b<<", difference="<<a-b<<", tolerance="<<tolerance<<'\n';
    check(std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=tolerance,why);
}
using Matrix=std::array<std::array<double,2>,2>;
struct Tiny {
    cl::BatchProblem problem;
    std::vector<Matrix> h;
};
Tiny tiny(unsigned packets=4,double fault=.15) {
    Tiny out;out.problem.dimension=2;
    for(unsigned i=0;i<packets;++i) {
        out.h.push_back({{{.7+.1*i,.2},{-.15,.6-.03*i}}});
        const cl::Pair y{i==2?1.1:.35+.02*i,i==2?-.9:-.15+.01*i};
        out.problem.factors.push_back({uint64_t(100+i),y,{{{.0625,.012},{.012,.09}}},{{{2.25,-.2},{-.2,1.44}}},fault,true});
    }
    out.problem.predict=[h=out.h](const auto& z,auto& predicted) {
        if(z.size()!=2)return false;
        predicted.resize(h.size());
        for(size_t k=0;k<h.size();++k)for(size_t a=0;a<2;++a)predicted[k][a]=h[k][a][0]*z[0]+h[k][a][1]*z[1];
        return true;
    };
    return out;
}
struct TinyOracle {double log_evidence{};cl::Pair mean{},cdf_at_zero{};Matrix covariance{};};
// Independent exact Gaussian conditioning for EVERY joint label history.
// Components are retained even when their posterior probability is very small.
TinyOracle enumerateTiny(const Tiny& tiny) {
    const auto& factors=tiny.problem.factors;
    struct Component {double log_weight{};std::vector<double> mean;cl::TrajectorySquare covariance;};
    std::vector<Component> components;double peak=-INFINITY;
    for(uint64_t mask=0;mask<(uint64_t(1)<<factors.size());++mask) {
        Component c;c.mean.resize(2);c.covariance=cl::TrajectorySquare(2);c.covariance[0][0]=c.covariance[1][1]=1;
        bool zero_mass=false;
        for(size_t k=0;k<factors.size();++k) {
            const auto& f=factors[k];if(!f.active)continue;
            const bool bad=(mask>>k)&1;
            const double prior=bad?f.fault_probability:1-f.fault_probability;
            if(prior==0){zero_mass=true;break;}
            cl::Pair residual=f.observation;std::array<std::vector<double>,2> h;
            for(size_t a=0;a<2;++a) {h[a]={tiny.h[k][a][0],tiny.h[k][a][1]};for(size_t j=0;j<2;++j)residual[a]-=h[a][j]*c.mean[j];}
            const auto update=cl::conditionGaussian(c.mean,c.covariance,h,residual,bad?f.bad:f.good,2);
            check(update.valid,"tiny independent Gaussian branch conditioning");
            c.log_weight+=std::log(prior)+update.log_likelihood;
        }
        if(zero_mass)continue;
        // Inactive bits are not random labels in this oracle's evidence.
        for(const auto& f:factors)if(!f.active)c.log_weight-=std::log(2.);
        peak=std::max(peak,c.log_weight);components.push_back(std::move(c));
    }
    TinyOracle out;double mass=0;
    for(const auto& c:components) {const double w=std::exp(c.log_weight-peak);mass+=w;for(size_t i=0;i<2;++i)out.mean[i]+=w*c.mean[i];}
    for(double& x:out.mean)x/=mass;
    for(const auto& c:components) {const double w=std::exp(c.log_weight-peak)/mass;for(size_t i=0;i<2;++i) {
        out.cdf_at_zero[i]+=w*.5*std::erfc(c.mean[i]/std::sqrt(2*c.covariance[i][i]));
        for(size_t j=0;j<2;++j)out.covariance[i][j]+=w*(c.covariance[i][j]+(c.mean[i]-out.mean[i])*(c.mean[j]-out.mean[j]));}}
    out.log_evidence=peak+std::log(mass);return out;
}
void contracts() {
    const Noise good{{{.000009,0},{0,.000009}}},bad{{{.0225,0},{0,.0225}}};
    for(double p:{0.,.15,1.})for(cl::Pair r:{cl::Pair{0,0},cl::Pair{.013,0},cl::Pair{.004,-.008},cl::Pair{2,-3}}) {
        const auto factor=cl::localMixture(r,good,bad,p);check(factor.valid,"finite normalized local mixture including pure branches");
        for(size_t j=0;j<2;++j) {
            auto lo=r,hi=r;constexpr double delta=1e-7;lo[j]-=delta;hi[j]+=delta;
            const auto a=cl::localMixture(lo,good,bad,p),b=cl::localMixture(hi,good,bad,p);
            close(factor.gradient[j],-(b.log_density-a.log_density)/(2*delta),1e-5+1e-8*std::abs(factor.gradient[j]),"mixture gradient independent log-density differences");
            for(size_t i=0;i<2;++i)close(factor.curvature[i][j],(b.gradient[i]-a.gradient[i])/(2*delta),.02,"mixture Hessian includes responsibility derivative");
        }
    }
    check(cl::localMixture({.013,0},good,bad,.15).curvature[0][0]<0,"overlap negative curvature must not be replaced with positive information");
    check(!cl::localMixture({NAN,0},good,bad,.15).valid&&!cl::localMixture({0,0},good,bad,NAN).valid,"nonfinite packet rejected");
    auto t=tiny();const std::vector<double> point{.3,-.2};cl::BatchEvaluation value;size_t evaluations=0;
    check(cl::linearizeBatch(t.problem,point,value,evaluations),"linear affine batch derivative setup");
    double enumeration=-INFINITY;
    for(unsigned mask=0;mask<16;++mask) {
        double term=0;
        for(size_t k=0;k<4;++k) {const auto& f=t.problem.factors[k];const bool bad_bit=(mask>>k)&1;
            term+=std::log(bad_bit?f.fault_probability:1-f.fault_probability)+cl::LatentTrajectory::gaussianLog(
                {value.predicted[k][0]-f.observation[0],value.predicted[k][1]-f.observation[1]},bad_bit?f.bad:f.good);}
        enumeration=cl::LatentTrajectory::logAdd(enumeration,term);
    }
    close(value.log_likelihood,enumeration,1e-12,"local product exactly equals all 16 original shared-axis fault histories");
    const auto eight=tiny(8);cl::BatchEvaluation eight_value;
    check(cl::evaluateBatch(eight.problem,point,eight_value),"eight-packet exact enumeration setup");
    double eight_enumeration=-INFINITY;
    for(unsigned mask=0;mask<256;++mask) {
        double term=0;
        for(size_t k=0;k<8;++k) {const auto& f=eight.problem.factors[k];const bool bad_bit=(mask>>k)&1;
            term+=std::log(bad_bit?f.fault_probability:1-f.fault_probability)+cl::LatentTrajectory::gaussianLog(
                {eight_value.predicted[k][0]-f.observation[0],eight_value.predicted[k][1]-f.observation[1]},bad_bit?f.bad:f.good);}
        eight_enumeration=cl::LatentTrajectory::logAdd(eight_enumeration,term);
    }
    close(eight_value.log_likelihood,eight_enumeration,1e-12,"all 256 eight-packet label histories preserved");
    for(size_t j=0;j<2;++j) {
        auto lo=point,hi=point;lo[j]-=1e-5;hi[j]+=1e-5;cl::BatchEvaluation a,b;size_t ignored=0;
        check(cl::linearizeBatch(t.problem,lo,a,ignored)&&cl::linearizeBatch(t.problem,hi,b,ignored),"affine finite derivative audit");
        close(value.gradient[j],(b.cost-a.cost)/2e-5,1e-7,"batch gradient original normalized posterior");
        // Nested central differences also differentiate the renderer's numeric
        // Jacobian, amplifying rounding by 1/(h_renderer*h_audit).
        for(size_t i=0;i<2;++i)close(value.curvature[i][j],(b.gradient[i]-a.gradient[i])/2e-5,1e-5,"affine batch observed Hessian independent derivative");
    }
    auto reverse=t.problem;std::reverse(reverse.factors.begin(),reverse.factors.end());const auto render=t.problem.predict;
    reverse.predict=[render](const auto& z,auto& y){if(!render(z,y))return false;std::reverse(y.begin(),y.end());return true;};
    cl::BatchEvaluation reversed;size_t ignored=0;check(cl::linearizeBatch(reverse,point,reversed,ignored),"reordered packet renderer");
    close(reversed.cost,value.cost,1e-12,"packet ordering cost invariant");
    for(size_t i=0;i<2;++i){close(reversed.gradient[i],value.gradient[i],1e-10,"packet ordering gradient invariant");for(size_t j=0;j<2;++j)close(reversed.curvature[i][j],value.curvature[i][j],1e-9,"packet ordering Hessian invariant");}
    auto invalid=t.problem;invalid.factors[1].id=invalid.factors[0].id;check(!invalid.valid(),"duplicate persistent packet ID rejects batch");
    invalid=t.problem;invalid.factors[0].id=0;check(!invalid.valid(),"invalid packet identity rejected");
    cl::BatchSettings limited;limited.iterations=1;
    const auto unfinished=cl::fitBatch(t.problem,{4,-3},limited);
    check(!unfinished.converged&&std::string(unfinished.reason)=="iteration_limit","iteration exhaustion never reports posterior or optimizer success");
    invalid=t.problem;invalid.predict=[](const auto&,auto& y){y={{0,0}};return true;};check(!cl::evaluateBatch(invalid,point,reversed),"renderer dimension mismatch rejects entire result");
    invalid=t.problem;invalid.predict=[](const auto&,auto&){return false;};reversed.cost=42;check(!cl::evaluateBatch(invalid,point,reversed)&&reversed.cost==42,"domain failure atomic, no clipping or partial result");
    invalid=t.problem;invalid.predict=[](const auto&,auto& y){y.resize(4);y[0][0]=INFINITY;return true;};check(!cl::evaluateBatch(invalid,point,reversed),"nonfinite prediction rejects batch");
    auto missing=t.problem;for(auto& f:missing.factors)f.active=false;
    const auto prior=cl::fitBatch(missing,{.4,-.7});check(prior.converged,"no-observation batch returns prior mode");
    for(size_t i=0;i<2;++i){close(prior.mode[i],0,1e-12,"no-observation mean unchanged");for(size_t j=0;j<2;++j)close(prior.at_mode.curvature[i][j],double(i==j),1e-12,"no-observation covariance not spuriously contracted");}
    auto gaussian=tiny(4,0);const auto oracle=enumerateTiny(gaussian);const auto fit=cl::fitBatch(gaussian.problem,{0,0});check(fit.converged,"pure Gaussian affine batch converges");
    for(size_t i=0;i<2;++i) {close(fit.mode[i],oracle.mean[i],1e-7,"pure Gaussian MAP equals exact mean");std::vector<double> unit(2),column;unit[i]=1;
        check(cl::positiveSolve(fit.at_mode.curvature,unit,column),"unregularized affine covariance invertible");for(size_t j=0;j<2;++j)close(column[j],oracle.covariance[j][i],1e-8,"affine Gaussian covariance exact, damping not retained");}
    auto gauge=gaussian.problem;gauge.predict=[](const auto& z,auto& y){y.assign(4,cl::Pair{z[0],0});return true;};
    const auto gauge_fit=cl::fitBatch(gauge,{0,.8});check(gauge_fit.converged,"unobserved coordinate audit");close(gauge_fit.mode[1],0,1e-12,"unobserved coordinate prior mode");close(gauge_fit.at_mode.curvature[1][1],1,1e-12,"no invented information in unobserved direction");close(gauge_fit.at_mode.curvature[0][1],0,1e-12,"no spurious coupling in unobserved direction");
    const auto mixture_oracle=enumerateTiny(t);double mass=0;cl::Pair mean{},cdf{};Matrix second{};
    constexpr unsigned panels=1200;constexpr double step=16./panels;
    const auto simpson=[](unsigned index,unsigned last){return index==0||index==last?1.:index%2?4.:2.;};
    for(unsigned i=0;i<=panels;++i)for(unsigned j=0;j<=panels;++j) {
        const std::vector<double> z{-8+i*step,-8+j*step};cl::BatchEvaluation a;check(cl::evaluateBatch(t.problem,z,a),"tiny independent Simpson quadrature point");
        const double density=std::exp(-a.cost-mixture_oracle.log_evidence)*step*step/9;
        const double w=density*simpson(i,panels)*simpson(j,panels);mass+=w;
        if(i<=panels/2)cdf[0]+=density*simpson(i,panels/2)*simpson(j,panels);
        if(j<=panels/2)cdf[1]+=density*simpson(i,panels)*simpson(j,panels/2);
        for(size_t x=0;x<2;++x){mean[x]+=w*z[x];for(size_t y=0;y<2;++y)second[x][y]+=w*z[x]*z[y];}
    }
    close(mass,1,2e-8,"tiny oracle evidence agrees with independent two-dimensional quadrature");
    for(size_t i=0;i<2;++i){close(mean[i]/mass,mixture_oracle.mean[i],2e-8,"tiny exact mixture mean quadrature");close(cdf[i]/mass,mixture_oracle.cdf_at_zero[i],2e-7,"tiny exact mixture CDF quadrature");for(size_t j=0;j<2;++j)close(second[i][j]/mass-mean[i]*mean[j]/(mass*mass),mixture_oracle.covariance[i][j],2e-8,"tiny exact mixture full covariance quadrature");}
    const auto mixture_fit=cl::fitBatch(t.problem,{0,0});check(mixture_fit.converged,"sum-mixture affine MAP converges");
    for(size_t i=1;i<mixture_fit.accepted_costs.size();++i)check(mixture_fit.accepted_costs[i]<=mixture_fit.accepted_costs[i-1],"accepted objective never increases");
    // MAP is not the posterior mean, even though the likelihood is EXACT.
    check(std::hypot(mixture_fit.mode[0]-mixture_oracle.mean[0],mixture_fit.mode[1]-mixture_oracle.mean[1])>1e-3,"negative control prevents relabeling MAP as posterior integration");
    Matrix local_inverse{};double covariance_disagreement=0;
    for(size_t i=0;i<2;++i) {
        std::vector<double> unit(2),column;unit[i]=1;
        check(cl::positiveSolve(mixture_fit.at_mode.curvature,unit,column),"tiny unregularized local curvature inverse");
        for(size_t j=0;j<2;++j){local_inverse[j][i]=column[j];covariance_disagreement=std::max(covariance_disagreement,std::abs(column[j]-mixture_oracle.covariance[j][i]));}
    }
    check(covariance_disagreement>1e-3,"exact local Hessian is not full mixture covariance even for affine prediction");
    std::cout<<json{{"case","local_mixture_batch_contracts"},{"checks",checks},{"tiny_exact_mean",mixture_oracle.mean},{"tiny_exact_covariance",mixture_oracle.covariance},
        {"tiny_map",mixture_fit.mode},{"tiny_local_curvature_inverse",local_inverse},{"tiny_exact_cdf_at_zero",mixture_oracle.cdf_at_zero},{"tiny_quadrature_mass_ratio",mass},{"confidence_qualified",false},{"production_linked",false}}.dump()<<'\n';
}
cl::ContinuousInputSettings settings() {
    cl::ContinuousInputSettings s;s.declared=true;s.faults=sc::settings().faults;
    const auto a=sc::continuousLoading(),b=sc::driftLoading();
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<2;++k) {s.initial_covariance[i][j]+=a[i][k]*a[j][k];s.walk_density_covariance[i][j]+=b[i][k]*b[j][k];}
    return s;
}
void trajectoryContracts() {
    for(bool missing:{false,true}) {
        const auto fixture=sc::generate(4,990901,missing?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);
        // Explicit missingness before the ordinary long-fixture outage starts.
        auto records=fixture.records;
        if(missing){records[1].evidence=cl::Evidence::ExogenousMissing;records[1].exogenous_missing_qualified=true;}
        for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior) {
            cl::LatentTrajectory model(settings(),scenario,node,sc::nominal(0)),reordered=model;
            for(unsigned end=2;end<=4;end+=2) {
                for(auto* m:{&model,&reordered}) {check(m->declare(sc::plan(end)),"trajectory contract capture plan");for(unsigned i=end-1;i<=end;++i)check(m->predict(sc::nominal(i)),"trajectory contract prediction");}
                for(unsigned i=end-1;i<=end;++i)check(model.update(records[i-1],sc::time(end)),"trajectory contract raw/missing admission");
                for(unsigned i:{end,end-1})check(reordered.update(records[i-1],sc::time(end)),"trajectory contract reordered admission");
            }
            const auto problem=cl::trajectoryBatchProblem(model),other=cl::trajectoryBatchProblem(reordered);
            std::vector<double> z(model.dimension());for(size_t j=0;j<z.size();++j)z[j]=.2*std::sin(double(j+1));
            cl::BatchEvaluation batch,permuted;cl::LatentTrajectory::Evaluation reference;size_t evaluations=0;
            check(cl::linearizeBatch(problem,z,batch,evaluations)&&cl::evaluateBatch(other,z,permuted)&&model.evaluate(z,reference),"all six original model nodes and missingness linearize");
            close(batch.log_likelihood,reference.log_likelihood,1e-10,"continuous batch equals original trajectory normalized mixture");
            close(permuted.cost,batch.cost,1e-12,"arrival order cannot alter batch target");
            for(size_t j=0;j<z.size();++j) {
                auto lo=z,hi=z;constexpr double h=1e-5;lo[j]-=h;hi[j]+=h;cl::BatchEvaluation a,b;
                check(cl::evaluateBatch(problem,lo,a)&&cl::evaluateBatch(problem,hi,b),"original nonlinear objective derivative probes");
                close(batch.gradient[j],(b.cost-a.cost)/(2*h),1e-5+1e-7*std::abs(batch.gradient[j]),"original nonlinear gradient independent objective differences");
            }
        }
    }
    std::cout<<json{{"case","local_mixture_original_trajectory_contracts"},{"checks",checks},{"nodes",6},{"explicit_missing_and_reordered",true},{"confidence_qualified",false}}.dump()<<'\n';
}
void uncertaintyContracts() {
    cl::TrajectorySquare precision(2);precision[0][0]=4;precision[1][1]=2;precision[0][1]=precision[1][0]=1;
    const auto gaussian=cl::BatchGaussianProposal::make({.3,-.2},precision);
    check(gaussian.valid,"normalized precision proposal Cholesky");
    for(double t:{-3.,-.2,0.,1.7}) {
        const std::vector<double> z{t,.4};const double a=t-.3,b=.6;
        const double expected=-std::log(2*sc::pi)+.5*std::log(7.)-.5*(4*a*a+2*a*b+2*b*b);
        close(gaussian.logDensity(z),expected,1e-12,"proposal density independent precision quadratic and determinant");
    }
    sc::Random random{710017};cl::Pair sum{};Matrix second{};constexpr unsigned gaussian_draws=65536;
    for(unsigned i=0;i<gaussian_draws;++i){const auto x=gaussian.sample(random);for(size_t j=0;j<2;++j){sum[j]+=x[j]/gaussian_draws;for(size_t k=0;k<2;++k)second[j][k]+=(x[j]-gaussian.mean[j])*(x[k]-gaussian.mean[k])/gaussian_draws;}}
    const Matrix expected_cov{{{2./7,-1./7},{-1./7,4./7}}};
    for(size_t i=0;i<2;++i){close(sum[i],gaussian.mean[i],6*std::sqrt(expected_cov[i][i]/gaussian_draws),"proposal sampler mean independent oracle");for(size_t j=0;j<2;++j)close(second[i][j],expected_cov[i][j],6*std::sqrt((expected_cov[i][i]*expected_cov[j][j]+expected_cov[i][j]*expected_cov[i][j])/gaussian_draws),"proposal sampler full covariance independent oracle");}
    cl::BatchProposalMixture mixture;mixture.dimension=2;mixture.components={gaussian};auto duplicate=mixture;duplicate.components.push_back(gaussian);
    for(double t:{-8.,0.,1.,6.})close(mixture.logDensity({t,.4}),duplicate.logDensity({t,.4}),1e-12,"duplicate proposal component cannot create posterior mass");
    const auto t=tiny();const auto oracle=enumerateTiny(t);cl::BatchProposalMixture proposals;proposals.dimension=2;
    for(const std::vector<double>& start:{std::vector<double>{0,0},std::vector<double>{1,-1},std::vector<double>{-1,1}}) {
        const auto fit=cl::fitBatch(t.problem,start);check(fit.converged,"tiny uncertainty proposal fit");
        auto c=cl::BatchGaussianProposal::make(fit.mode,fit.at_mode.curvature);check(c.valid,"tiny uncertainty undamped curvature proposal");proposals.components.push_back(std::move(c));
    }
    const auto identity=[](const auto& z,auto& x){x=z;return true;};
    const cl::BatchIntegralNode node{t.problem,proposals,identity,1};
    const auto integrated=cl::integrateBatch({node},65536,2,710019);check(integrated.computed,"tiny original sum-mixture importance integral");
    close(integrated.log_evidence,oracle.log_evidence,6*integrated.log_evidence_se,"tiny mixture evidence exact enumeration oracle");
    for(size_t i=0;i<2;++i) {
        close(integrated.mean[i],oracle.mean[i],6*integrated.mean_se[i],"weighted posterior mean not MAP");
        close(integrated.cdf(i,0),oracle.cdf_at_zero[i],6*std::sqrt(oracle.cdf_at_zero[i]*(1-oracle.cdf_at_zero[i])/integrated.ess),"weighted CDF exact oracle");
        for(size_t j=0;j<2;++j)close(integrated.covariance[i][j],oracle.covariance[i][j],6*integrated.covariance_se[i][j],"weighted full covariance includes alternative spread");
    }
    // Two well separated posterior interpretations, one initial point near each
    // mode. The exact two-Gaussian posterior remains an independent oracle.
    Tiny bimodal;bimodal.problem.dimension=1;bimodal.h={Matrix{{{1,0},{0,0}}}};
    bimodal.problem.factors={{901,{2.5,0},{{{.01,0},{0,.01}}},{{{4,0},{0,4}}},.8,true}};
    bimodal.problem.predict=[](const auto& z,auto& y){y={{z[0],0}};return true;};
    cl::BatchProposalMixture two;two.dimension=1;
    std::vector<double> modes;
    for(double start:{0.,2.5}){const auto fit=cl::fitBatch(bimodal.problem,{start});check(fit.converged,"separated mode optimizer");modes.push_back(fit.mode[0]);two.components.push_back(cl::BatchGaussianProposal::make(fit.mode,fit.at_mode.curvature));}
    check(std::abs(modes[0]-modes[1])>1,"both separated posterior alternatives represented in proposals");
    double normalization=0,expected_mean=0,expected_second=0,expected_cdf=0;
    for(bool bad:{false,true}) {
        const double variance=bad?4:.01,p=bad?.8:.2,posterior_variance=variance/(1+variance),posterior_mean=2.5/(1+variance);
        const double w=p*std::exp(-.5*2.5*2.5/(1+variance))/(2*sc::pi*std::sqrt((1+variance)*variance));
        normalization+=w;expected_mean+=w*posterior_mean;expected_second+=w*(posterior_variance+posterior_mean*posterior_mean);
        expected_cdf+=w*.5*std::erfc((posterior_mean-1.5)/std::sqrt(2*posterior_variance));
    }
    expected_mean/=normalization;expected_second=expected_second/normalization-expected_mean*expected_mean;expected_cdf/=normalization;
    const auto separated=cl::integrateBatch({{bimodal.problem,two,identity,1}},65536,1,710023);
    check(separated.computed,"separated mixture integral available");
    close(separated.log_evidence,std::log(normalization),6*separated.log_evidence_se,"separated mixture evidence");
    close(separated.mean[0],expected_mean,6*separated.mean_se[0],"separated mixture mean retains both alternatives");
    close(separated.covariance[0][0],expected_second,6*separated.covariance_se[0][0],"separated mixture covariance includes between-mode spread");
    close(separated.cdf(0,1.5),expected_cdf,6*std::sqrt(expected_cdf*(1-expected_cdf)/separated.ess),"separated mixture CDF");
    check(separated.covariance[0][0]>.5,"local Hessian cannot substitute for between-mode uncertainty");
    cl::BatchAnnealingAudit annealing;
    const auto annealed=cl::integrateBatch({{bimodal.problem,two,identity,1}},4096,1,710031,16,&annealing);
    check(annealed.computed&&annealing.transitions==4096*16,"independent annealed paths retain all endpoints without resampling");
    close(annealed.log_evidence,std::log(normalization),6*annealed.log_evidence_se,"annealed mixture evidence exact oracle");
    close(annealed.mean[0],expected_mean,6*annealed.mean_se[0],"annealed mixture mean exact oracle");
    close(annealed.covariance[0][0],expected_second,6*annealed.covariance_se[0][0],"annealed mixture covariance exact oracle");
    // Original prior conditioned on a declared half-space: retain every
    // rejected-domain draw with ZERO weight and original stratum count.
    cl::BatchProblem half;half.dimension=1;half.predict=[](const auto& z,auto& y){y.clear();return z[0]<=0;};
    cl::TrajectorySquare one(1);one[0][0]=1;cl::BatchProposalMixture standard;standard.dimension=1;standard.components={cl::BatchGaussianProposal::make({0},one)};
    const auto truncated=cl::integrateBatch({{half,standard,identity,1}},65536,1,710029);
    check(truncated.computed&&truncated.outside_domain>0&&truncated.attempted==65536,"explicit domain zero draws counted, never resampled");
    close(truncated.log_evidence,-std::log(2.),6*truncated.log_evidence_se,"domain evidence retains nonunit mass");
    close(truncated.mean[0],-std::sqrt(2/sc::pi),6*truncated.mean_se[0],"domain conditioned mean analytic oracle");
    close(truncated.covariance[0][0],1-2/sc::pi,6*truncated.covariance_se[0][0],"domain conditioned variance analytic oracle");
    auto malformed=half;malformed.predict=[](const auto&,auto& y){y={{NAN,0}};return true;};
    check(!cl::integrateBatch({{malformed,standard,identity,1}},16,1,1).computed,"malformed target never treated as a zero-probability domain event");
    auto bad_prior=node;bad_prior.prior_probability=.7;check(!cl::integrateBatch({bad_prior},16,2,1).computed,"unnormalized node prior rejected");
    check(!cl::finishBatchSamples({{0,0,{0},false}},1,2,1).computed,"incomplete draw counts rejected");
    const auto affine_control=cl::batchControl(t.problem,{.2,-.1},true,false);
    for(const std::vector<double>& z:{std::vector<double>{0,0},std::vector<double>{1,-1}}) {
        cl::BatchEvaluation a,b;check(cl::evaluateBatch(t.problem,z,a)&&cl::evaluateBatch(affine_control,z,b),"affine diagnostic control finite");
        close(a.cost,b.cost,1e-9,"affine control equals original target when renderer already affine");
    }
    const auto conditional=cl::batchControl(t.problem,{.2,-.1},true,true);
    for(const auto& factor:conditional.factors)check(factor.fault_probability==0||factor.fault_probability==1,"fixed-label diagnostic explicitly conditional, not hidden mixture pruning");
    const auto half_control=cl::batchControl(half,{-1},true,false);cl::BatchEvaluation ignored;cl::BatchTargetStatus domain_status;
    check(!cl::evaluateBatch(half_control,{1},ignored,&domain_status)&&domain_status==cl::BatchTargetStatus::OutsideDomain,"affine diagnostic retains original physical domain");
    std::cout<<json{{"case","batch_uncertainty_contracts"},{"checks",checks},{"tiny_ess",integrated.ess},{"tiny_mean",integrated.mean},
        {"separated_modes",modes},{"separated_ess",separated.ess},{"separated_expected_mean",expected_mean},{"separated_mean",separated.mean},
        {"separated_expected_variance",expected_second},{"separated_variance",separated.covariance[0][0]},
        {"domain_zero_draws",truncated.outside_domain},{"domain_log_evidence",truncated.log_evidence},{"confidence_qualified",false}}.dump()<<'\n';
}
void experiment(unsigned steps,uint64_t seed,unsigned starts,unsigned iterations,bool missing,bool importance,unsigned draws,unsigned replicate,unsigned temperatures,const std::string& control) {
    const auto started=std::chrono::steady_clock::now();
    const auto fixture=sc::generate(steps,seed,missing?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);
    uint64_t fingerprint=14695981039346656037ULL;sc::hashFixture(fingerprint,fixture);
    json nodes=json::array();size_t node_index=0;std::vector<cl::BatchIntegralNode> integral_nodes;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior) {
        cl::LatentTrajectory model(settings(),scenario,node,sc::nominal(0));
        for(unsigned end=2;end<=steps;end+=2) {
            check(model.declare(sc::plan(end)),"original capture plan");
            for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"original correlated trajectory prediction");
            if(missing) {for(unsigned i:{end,end-1})check(model.update(fixture.records[i-1],sc::time(end)),"original delayed/missing evidence");}
            else for(unsigned i=end-1;i<=end;++i)check(model.update(fixture.records[i-1],sc::time(i)),"original raw packet admission");
        }
        const auto problem=cl::trajectoryBatchProblem(model);check(problem.valid(),"complete continuous original-model batch");
        json fits=json::array();cl::BatchProposalMixture proposal;proposal.dimension=model.dimension();
        double best_cost=INFINITY;std::vector<double> best_anchor;
        for(unsigned start=0;start<starts;++start) {
            std::vector<double> initial(model.dimension());
            if(start) {sc::Random random{0x4c527aULL+node_index*1009+start};for(double& z:initial)z=.2*random.normal();}
            const auto before=std::chrono::steady_clock::now();cl::BatchSettings optimizer;optimizer.iterations=iterations;
            const auto fit=cl::fitBatch(problem,initial,optimizer);
            cl::LatentTrajectory::Evaluation physical;const bool valid=model.evaluate(fit.mode,physical);
            json final_state=nullptr;if(valid)final_state=physical.path.back();
            const bool linearized=fit.at_mode.gradient.size()==model.dimension();
            if(valid&&linearized)close(physical.log_likelihood,fit.at_mode.log_likelihood,1e-8,"batch and original likelihood identical at final state");
            double max_disagreement=0;for(size_t k=1;k<fit.accepted_costs.size();++k)max_disagreement=std::max(max_disagreement,fit.accepted_costs[k]-fit.accepted_costs[k-1]);
            std::vector<double> curvature_probe;
            const bool positive_curvature=cl::positiveSolve(fit.at_mode.curvature,std::vector<double>(model.dimension()),curvature_probe);
            if(importance) {
                // Never omit a failed fit, silently retain fewer modes, or
                // regularize an indefinite curvature into target information.
                proposal.components.push_back(fit.converged?cl::BatchGaussianProposal::make(fit.mode,fit.at_mode.curvature):cl::BatchGaussianProposal{});
            }
            if(fit.converged&&fit.at_mode.cost<best_cost){best_cost=fit.at_mode.cost;best_anchor=fit.mode;}
            fits.push_back({{"start",start},{"converged",fit.converged},{"reason",fit.reason},{"iterations",fit.iterations},{"evaluations",fit.evaluations},
                {"gradient_inf",fit.gradient_inf},{"final_state_valid",valid},{"linearization_available",linearized},
                {"cost",linearized?json(fit.at_mode.cost):json(nullptr)},{"log_likelihood",valid?json(physical.log_likelihood):json(nullptr)},{"accepted_cost_increase",max_disagreement},
                {"renderer_linearized_curvature_positive",positive_curvature},{"full_observed_hessian_computed",false},
                {"rejected_domain_trials",fit.rejected_domain_trials},{"final_physical_state",final_state},{"latent_mode",fit.mode},
                {"elapsed_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-before).count()}});
        }
        const size_t current_node=node_index;
        nodes.push_back({{"node",node_index++},{"prior_probability",scenario.weight*node.weight},{"dimension",model.dimension()},
            {"gain",node.gain},{"input_anchor",scenario.error},{"fits",fits}});
        if(importance) {
            const auto decode=[model](const auto& z,auto& state) {
                cl::LatentTrajectory::Evaluation value;if(!model.evaluate(z,value,false))return false;const auto& x=value.path.back();
                state.resize(15);for(size_t i=0;i<4;++i)state[i]=x[i];state[4]=x[11];state[5]=x[12];state[6]=x[4];
                for(size_t i=0;i<6;++i)state[7+i]=x[5+i];
                state[13]=model.node().gain[0];state[14]=model.node().gain[1];return true;
            };
            auto target_problem=problem;
            if(control!="original") {
                check(!best_anchor.empty(),"diagnostic control requires a stationary original anchor");
                target_problem=cl::batchControl(problem,best_anchor,control!="fixed-label",control!="affine");
                proposal.components.clear();json control_fits=json::array();
                for(unsigned start=0;start<starts;++start) {
                    auto initial=start?best_anchor:std::vector<double>(model.dimension());
                    if(start>1){sc::Random r{0x4c527aULL+current_node*1009+start};for(double& v:initial)v+=.2*r.normal();}
                    cl::BatchSettings optimizer;optimizer.iterations=iterations;const auto fit=cl::fitBatch(target_problem,initial,optimizer);
                    proposal.components.push_back(fit.converged?cl::BatchGaussianProposal::make(fit.mode,fit.at_mode.curvature):cl::BatchGaussianProposal{});
                    control_fits.push_back({{"start",start},{"converged",fit.converged},{"reason",fit.reason},{"cost",fit.at_mode.cost},{"gradient_inf",fit.gradient_inf}});
                }
                nodes.back()["control_fits"]=control_fits;
                nodes.back()["control_anchor_selection"]="lowest_original_stationary_cost_for_surrogate_only_not_posterior_mode_pruning";
            }
            integral_nodes.push_back({std::move(target_problem),std::move(proposal),decode,scenario.weight*node.weight});
        }
    }
    json posterior=nullptr;
    if(importance) {
        const auto before=std::chrono::steady_clock::now();cl::BatchAnnealingAudit audit;
        const auto p=cl::integrateBatch(integral_nodes,draws,15,0x8e4127ULL+seed*1009+replicate*0x74153ULL,temperatures,&audit);
        json cdf=json::array(),intervals=json::array();
        if(p.computed&&control=="original")for(size_t i=0;i<15;++i){cdf.push_back(p.cdf(i,fixture.truth.back()[i]));intervals.push_back({p.quantile(i,.025),p.quantile(i,.975)});}
        posterior={{"computed",p.computed},{"reason",p.reason},{"attempted_draws",p.attempted},{"outside_domain_zero_draws",p.outside_domain},
            {"mean",p.mean},{"covariance",p.covariance.values},{"mean_mc_se_diagnostic",p.mean_se},{"covariance_mc_se_diagnostic",p.covariance_se.values},
            {"state_names",sc::names},{"cdf_at_truth",cdf},{"credible_intervals_95",intervals},{"ess",p.ess},{"node_ess",p.node_ess},
            {"node_probability",p.node_probability},{"maximum_normalized_weight",p.maximum_weight},{"log_evidence",p.log_evidence},
            {"log_evidence_mc_se_diagnostic",p.log_evidence_se},{"elapsed_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-before).count()},
            {"proposal_prior_probability",.1},{"proposal_component_weighting","equal_conditional_on_nonprior_component"},
            {"annealing_temperatures",temperatures},{"annealing_target_evaluations",audit.target_evaluations},{"annealing_transitions",audit.transitions},
            {"complete_proposal_density_divided_out",true},{"numerical_reference_qualified",false}};
    }
    std::cout<<json{{"schema_version",2},{"generator_version",1},{"case","original_local_mixture_batch_map"},{"method",temperatures?"annealed_mode_mixture":importance?"mode_mixture_importance":"map"},{"steps",steps},{"seed",seed},{"profile",missing?"missing":"drift"},{"stimulus_fnv1a64",std::to_string(fingerprint)},
        {"draws_per_node",importance?json(draws):json(nullptr)},{"integration_replicate",importance?json(replicate):json(nullptr)},{"posterior",posterior},
        {"optimizer",{{"method","damped_Newton_Armijo"},{"iteration_limit",iterations},{"gradient_inf_tolerance",cl::BatchSettings{}.gradient_tolerance},
            {"direction_attempt_limit",cl::BatchSettings{}.direction_attempts},{"backtrack_limit",cl::BatchSettings{}.backtracks},{"starts",starts},
            {"renderer_difference_step","cbrt(machine_epsilon)*(1+abs(z_j))"}}},
        {"nodes",nodes},{"control",control},{"original_target",control=="original"},
        {"target",control=="original"?"original_Gaussian_density_times_original_packet_sum_mixtures_and_domain_indicator":"explicit_diagnostic_surrogate_not_original_posterior"},
        {"parameterization","all_original_continuous_Gaussian_innovations_no_motion_collapse"},{"fault_history_pruning",false},{"window_marginalization",false},
        {"posterior_integrated",importance&&posterior.value("computed",false)},{"evidence_available",importance&&posterior.value("computed",false)},{"coverage_scored",false},{"confidence_qualified",false},{"control_qualified",false},{"deadline_qualified",false},
        {"elapsed_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()}}.dump()<<'\n';
}
}
int main(int argc,char** argv) {
    try {
        if(argc==1){contracts();trajectoryContracts();uncertaintyContracts();return 0;}
        unsigned steps=16,starts=1,iterations=80,draws=2048,replicate=0,temperatures=0;uint64_t seed=990901;bool missing=false,importance=false,annealed=false;std::string control="original";std::set<std::string> seen;
        for(int i=1;i<argc;++i) {
            const std::string option=argv[i];check(i+1<argc&&seen.insert(option).second,"missing or duplicate option");const std::string value=argv[++i];
            if(option=="--profile"){check(value=="drift"||value=="missing","profile drift/missing required");missing=value=="missing";continue;}
            if(option=="--method"){check(value=="map"||value=="importance"||value=="annealed","method map/importance/annealed required");importance=value!="map";annealed=value=="annealed";continue;}
            if(option=="--control"){check(value=="original"||value=="affine"||value=="fixed-label"||value=="affine-fixed-label","invalid diagnostic control");control=value;continue;}
            uint64_t number=0;const auto parsed=std::from_chars(value.data(),value.data()+value.size(),number);check(parsed.ec==std::errc{}&&parsed.ptr==value.data()+value.size(),"unsigned integer option required");
            if(option=="--steps"){check(number>=4&&number<=64&&number%2==0,"even steps 4..64 required");steps=unsigned(number);}
            else if(option=="--starts"){check(number>=1&&number<=3,"starts 1..3 required");starts=unsigned(number);}
            else if(option=="--iterations"){check(number>=1&&number<=200,"iterations 1..200 required");iterations=unsigned(number);}
            else if(option=="--seed")seed=number;
            else if(option=="--draws"){check(number>=64&&number<=262144,"draws 64..262144 required");draws=unsigned(number);}
            else if(option=="--replicate"){check(number<=31,"replicate 0..31 required");replicate=unsigned(number);}
            else if(option=="--temperatures"){check(number>=8&&number<=64,"temperatures 8..64 required");temperatures=unsigned(number);}
            else check(false,"unknown batch option");
        }
        check(importance||(!seen.contains("--draws")&&!seen.contains("--replicate")),"draws/replicate require importance method");
        check(annealed||!seen.contains("--temperatures"),"temperatures require annealed method");
        check(control=="original"||(importance&&!annealed),"diagnostic controls require plain importance method");
        if(annealed&&!temperatures)temperatures=32;
        experiment(steps,seed,starts,iterations,missing,importance,draws,replicate,temperatures,control);return 0;
    }catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}
