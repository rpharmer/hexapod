#include "support/relative_navigation_posterior_update.hpp"
#include "support/relative_navigation_continuous_inputs.hpp"
#include "support/relative_navigation_shared_coverage.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
#include <set>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;using Noise=test_local::relative_navigation::Noise;
namespace {
unsigned checks{};void check(bool ok,const char* reason){++checks;if(!ok)throw std::runtime_error(reason);}
struct IntegratedUpdate {
    bool valid{};double log_evidence{},effective_size{},log_evidence_se{},root_error{};
    std::vector<double> mean,mean_se,variance_se;cl::TrajectorySquare covariance,covariance_se;const char* reason{"not_started"};
};
double logCamera(cl::Pair residual,const Noise& camera){const double det=camera[0][0]*camera[1][1]-camera[0][1]*camera[1][0];return -std::log(2*sc::pi)-.5*(std::log(det)+cl::posteriorQuadratic(residual,camera));}
// Fixed-budget defensive importance correction of the ORIGINAL likelihood.
// DPLF is a proposal, not the likelihood or a replacement prior. Every draw
// remains in N; one unsupported point rejects the complete integral.
template<class Decode,class Predict>IntegratedUpdate integratePosterior(const cl::TrajectorySquare& prior_covariance,const cl::PosteriorUpdateResult& proposal,
    cl::Pair observation,const Noise& camera,Decode decode,Predict predict,unsigned draws,uint64_t seed){
    IntegratedUpdate out;const size_t n=prior_covariance.n;if(!proposal.valid||!draws||!cl::positiveNoise(camera)){out.reason="invalid_integration_contract";return out;}
    std::vector<std::vector<double>> root;if(!cl::momentRoot(prior_covariance,root,out.root_error)){out.reason="invalid_integration_root";return out;}
    const size_t r=root.size();if(proposal.latent_mean.size()!=r||proposal.latent_covariance.n!=r||!test_local::relative_navigation::detail::covariancePsd(proposal.latent_covariance,r)){out.reason="proposal_dimension_mismatch";return out;}
    if(!r){std::vector<double> delta(n);cl::Pair value{};if(!decode(delta,out.mean)||out.mean.size()!=n||!predict(delta,value)){out.reason="invalid_integrated_atom";return out;}
        out.log_evidence=logCamera({observation[0]-value[0],observation[1]-value[1]},camera);out.covariance=cl::TrajectorySquare(n);out.covariance_se=cl::TrajectorySquare(n);out.mean_se.resize(n);out.variance_se.resize(n);
        out.valid=std::isfinite(out.log_evidence);for(double x:out.mean)out.valid=out.valid&&std::isfinite(x);out.effective_size=draws;out.reason=out.valid?"analytic_zero_covariance_atom":"invalid_integrated_atom";return out;}
    cl::TrajectorySquare lower(r);double logdet=0;
    for(size_t i=0;i<r;++i)for(size_t j=0;j<=i;++j){double value=proposal.latent_covariance[i][j];for(size_t k=0;k<j;++k)value-=lower[i][k]*lower[j][k];
        if(i==j){if(value<=0||!std::isfinite(value)){out.reason="invalid_integration_proposal";return out;}lower[i][j]=std::sqrt(value);logdet+=std::log(value);}else lower[i][j]=value/lower[j][j];}
    sc::Random random{seed};std::vector<std::vector<double>> values;std::vector<double> weights;values.reserve(draws);weights.reserve(draws);double maximum=-INFINITY;
    for(unsigned draw=0;draw<draws;++draw){const bool prior_draw=random.uniform()<.5;std::vector<double> z(r),standard(r);for(double& value:standard)value=random.normal();
        if(prior_draw)z=standard;else for(size_t i=0;i<r;++i){z[i]=proposal.latent_mean[i];for(size_t j=0;j<=i;++j)z[i]+=lower[i][j]*standard[j];}
        double prior_norm=0,proposal_norm=0;auto whitened=z;for(size_t i=0;i<r;++i){prior_norm+=z[i]*z[i];whitened[i]-=proposal.latent_mean[i];for(size_t j=0;j<i;++j)whitened[i]-=lower[i][j]*whitened[j];whitened[i]/=lower[i][i];proposal_norm+=whitened[i]*whitened[i];}
        const double lp=-.5*(r*std::log(2*sc::pi)+prior_norm),lq=-.5*(r*std::log(2*sc::pi)+logdet+proposal_norm),peak=std::max(lp,lq);
        const double mixture=peak+std::log(.5*std::exp(lp-peak)+.5*std::exp(lq-peak));std::vector<double> delta(n),physical;
        for(size_t j=0;j<r;++j)for(size_t i=0;i<n;++i)delta[i]+=root[j][i]*z[j];
        cl::Pair predicted{};
        if(!decode(delta,physical)||physical.size()!=n||!predict(delta,predicted)){out.reason="unsupported_integration_draw";return out;}
        const double weight=lp+logCamera({observation[0]-predicted[0],observation[1]-predicted[1]},camera)-mixture;
        if(!std::isfinite(weight)){out.reason="nonfinite_integration_weight";return out;}for(double x:physical)if(!std::isfinite(x)){out.reason="nonfinite_integration_state";return out;}
        maximum=std::max(maximum,weight);weights.push_back(weight);values.push_back(std::move(physical));
    }
    out.mean.resize(n);out.mean_se.resize(n);out.variance_se.resize(n);out.covariance=cl::TrajectorySquare(n);out.covariance_se=cl::TrajectorySquare(n);double sum=0,sum2=0;
    for(size_t s=0;s<draws;++s){weights[s]=std::exp(weights[s]-maximum);sum+=weights[s];sum2+=weights[s]*weights[s];for(size_t i=0;i<n;++i)out.mean[i]+=weights[s]*values[s][i];}
    for(double& value:out.mean)value/=sum;
    for(size_t s=0;s<draws;++s)for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j)out.covariance[i][j]+=weights[s]*(values[s][i]-out.mean[i])*(values[s][j]-out.mean[j])/sum;
    for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j)out.covariance[j][i]=out.covariance[i][j];
    double weight_deviation=0;
    for(size_t s=0;s<draws;++s){weight_deviation+=std::pow(weights[s]-sum/draws,2);for(size_t i=0;i<n;++i){const double d=values[s][i]-out.mean[i];out.mean_se[i]+=weights[s]*weights[s]*d*d;
            for(size_t j=i;j<n;++j)out.covariance_se[i][j]+=weights[s]*weights[s]*std::pow(d*(values[s][j]-out.mean[j])-out.covariance[i][j],2);}}
    for(size_t i=0;i<n;++i){for(size_t j=i;j<n;++j)out.covariance_se[j][i]=out.covariance_se[i][j]=std::sqrt(out.covariance_se[i][j])/sum;out.variance_se[i]=out.covariance_se[i][i];}
    for(size_t i=0;i<n;++i)out.mean_se[i]=std::sqrt(out.mean_se[i])/sum;
    out.log_evidence=maximum+std::log(sum/draws);out.effective_size=sum*sum/sum2;out.log_evidence_se=std::sqrt(weight_deviation)/sum;
    out.valid=std::isfinite(out.log_evidence)&&test_local::relative_navigation::detail::covariancePsd(out.covariance,n);out.reason=out.valid?"fixed_budget_integral_not_confidence_qualified":"invalid_integrated_covariance";return out;
}
// Offline simultaneous numerical diagnostic, NOT a confidence/coverage gate.
// Six diagnostic SE is fixed before the frozen run (8 integrals x 1,081 unique
// covariance entries). Report 3-SE exceedances too; never tune physical bounds.
json jointComparison(const IntegratedUpdate& integral,const json& references){
    const size_t n=integral.mean.size();check(references.size()==2,"two independent joint references required");
    std::array<std::vector<double>,2> means,covariances,mean_se,covariance_se;
    for(size_t s=0;s<2;++s){const auto& r=references[s];check(r.at("valid").get<bool>()&&r.at("joint_dimension")==n,"joint reference invalid or dimension mismatch");
        const auto indices=r.at("joint_indices").get<std::vector<size_t>>();check(indices.size()==n,"joint reference missing indices");for(size_t i=0;i<n;++i)check(indices[i]==i,"joint reference index permutation mismatch");
        means[s]=r.at("joint_mean").get<std::vector<double>>();covariances[s]=r.at("joint_covariance_row_major").get<std::vector<double>>();mean_se[s]=r.at("joint_mean_monte_carlo_se_diagnostic").get<std::vector<double>>();covariance_se[s]=r.at("joint_covariance_monte_carlo_se_diagnostic_row_major").get<std::vector<double>>();
        check(means[s].size()==n&&mean_se[s].size()==n&&covariances[s].size()==n*n&&covariance_se[s].size()==n*n,"joint reference array mismatch");
        for(double x:means[s])check(std::isfinite(x),"nonfinite reference mean");
        for(double x:mean_se[s])check(std::isfinite(x)&&x>=0,"invalid reference mean SE");
        for(double x:covariance_se[s])check(std::isfinite(x)&&x>=0,"invalid reference covariance SE");
        cl::TrajectorySquare p(n);p.values=covariances[s];check(test_local::relative_navigation::detail::covariancePsd(p,n),"invalid reference joint covariance");
    }
    double worst_mean=0,worst_covariance=0,worst_cross_time=0,squared_error=0,squared_reference=0;size_t worst_i=0,worst_j=0,three_se=0;bool agrees=true;
    for(size_t i=0;i<n;++i){const double center=.5*(means[0][i]+means[1][i]),se=std::hypot(integral.mean_se[i],.5*std::hypot(mean_se[0][i],mean_se[1][i]));
        const double roundoff=128*n*std::numeric_limits<double>::epsilon()*std::max(std::abs(center),std::sqrt(integral.covariance[i][i]));
        const double error=std::abs(integral.mean[i]-center),z=error/(se+roundoff+std::numeric_limits<double>::min());worst_mean=std::max(worst_mean,z);agrees=agrees&&error<=6*se+roundoff;
        for(size_t j=i;j<n;++j){const size_t k=n*i+j;const double reference=.5*(covariances[0][k]+covariances[1][k]);
            const double covariance_error=integral.covariance[i][j]-reference,cs=std::hypot(integral.covariance_se[i][j],.5*std::hypot(covariance_se[0][k],covariance_se[1][k]));
            const double cr=128*n*std::numeric_limits<double>::epsilon()*std::sqrt(integral.covariance[i][i]*integral.covariance[j][j]);
            const double cz=std::abs(covariance_error)/(cs+cr+std::numeric_limits<double>::min());if(cz>worst_covariance){worst_covariance=cz;worst_i=i;worst_j=j;}
            if(i<44&&j<44&&i/11!=j/11)worst_cross_time=std::max(worst_cross_time,cz);
            three_se+=std::abs(covariance_error)>3*cs+cr;agrees=agrees&&std::abs(covariance_error)<=6*cs+cr;
            squared_error+=(i==j?1:2)*covariance_error*covariance_error;squared_reference+=(i==j?1:2)*reference*reference;
        }
    }
    return {{"dimension",n},{"unique_covariance_entries",n*(n+1)/2},{"six_se_simultaneous_diagnostic_agreement",agrees},{"maximum_mean_standardized_error_diagnostic",worst_mean},
        {"maximum_covariance_standardized_error_diagnostic",worst_covariance},{"maximum_cross_time_covariance_standardized_error_diagnostic",worst_cross_time},{"worst_covariance_pair",{worst_i,worst_j}},
        {"covariance_entries_outside_three_se_diagnostic",three_se},{"relative_covariance_frobenius_error",std::sqrt(squared_error/squared_reference)},{"confidence_bound",false}};
}
json auditJson(const cl::PosteriorUpdateAudit& a){return {{"outer",a.outer},{"inner",a.inner},{"backtracks",a.backtracks},{"evaluations",a.evaluations},
    {"prior_root_error",a.root_error},{"proxy_score_not_evidence",std::isfinite(a.proxy_score)?json(a.proxy_score):json(nullptr)},
    {"last_mean_change",a.last_mean_change},{"last_covariance_change",a.last_covariance_change},{"reason",a.reason},{"fixed_point",a.fixed_point}};}
void contracts(bool differentiated=false){
    const std::vector<double> prior{.2,-.1,.3,0};cl::TrajectorySquare p(4);const std::array<std::array<double,2>,4> loading{{{.3,0},{.1,.2},{0,.4},{0,0}}};
    for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)for(size_t k=0;k<2;++k)p[i][j]+=loading[i][k]*loading[j][k];
    const std::array<std::vector<double>,2> h{{{1,2,0,3},{0,-1,2,0}}};
    const auto affine=[&](const auto& x,cl::Pair& y){y={.7,-.2};for(size_t a=0;a<2;++a)for(size_t i=0;i<4;++i)y[a]+=h[a][i]*x[i];return true;};
    const Noise camera{{{.01,.002},{.002,.02}}};const cl::Pair observed{1,-.3};cl::Pair predicted{};affine(prior,predicted);
    auto exact=prior;auto pe=p;const auto eu=cl::conditionGaussian(exact,pe,h,cl::Pair{observed[0]-predicted[0],observed[1]-predicted[1]},camera,4);
    std::vector<double> mean;cl::TrajectorySquare covariance;cl::PosteriorUpdateAudit audit;
    const auto result=cl::conditionPosteriorLinearized(prior,p,observed,camera,affine,mean,covariance,audit,differentiated);
    check(eu.valid&&result.valid&&audit.fixed_point,"singular correlated affine prior must reduce to exact Gaussian conditioning");
    check(std::abs(result.surrogate_log_normalizer-eu.log_likelihood)<1e-10&&!result.nonlinear_evidence_available,"affine surrogate agrees with exact oracle; no generic nonlinear evidence claim");
    for(size_t i=0;i<4;++i){check(std::abs(mean[i]-exact[i])<1e-10,"affine posterior mean");for(size_t j=0;j<4;++j)check(std::abs(covariance[i][j]-pe[i][j])<1e-10,"affine posterior covariance");}
    if(differentiated){const auto decode=[&](const auto& delta,auto& physical){physical=prior;for(size_t i=0;i<4;++i)physical[i]+=delta[i];return true;};
        const auto predict=[&](const auto& delta,cl::Pair& value){std::vector<double> physical;decode(delta,physical);return affine(physical,value);};
        const auto integral=integratePosterior(p,result,observed,camera,decode,predict,32768,764141);
        check(integral.valid&&std::abs(integral.log_evidence-eu.log_likelihood)<=5*integral.log_evidence_se,"actual normalized affine likelihood integral matches analytic evidence");
        for(size_t i=0;i<3;++i){check(std::abs(integral.mean[i]-exact[i])<=5*integral.mean_se[i],"integrated affine posterior mean oracle");check(std::abs(integral.covariance[i][i]-pe[i][i])<=5*integral.variance_se[i],"integrated affine variance oracle");
            for(size_t j=0;j<3;++j)check(std::abs(integral.covariance[i][j]-pe[i][j])<=5*integral.covariance_se[i][j],"integrated affine cross covariance uncertainty oracle");}
        json exact_reference={{"valid",true},{"joint_dimension",4},{"joint_indices",{0,1,2,3}},{"joint_mean",exact},{"joint_mean_monte_carlo_se_diagnostic",std::vector<double>(4)},
            {"joint_covariance_row_major",pe.values},{"joint_covariance_monte_carlo_se_diagnostic_row_major",std::vector<double>(16)}};
        check(jointComparison(integral,json::array({exact_reference,exact_reference})).at("six_se_simultaneous_diagnostic_agreement").get<bool>(),"joint comparison agrees with exact affine reference");
        auto reflected=pe;for(size_t j=1;j<4;++j)reflected[0][j]=reflected[j][0]=-reflected[0][j];exact_reference["joint_covariance_row_major"]=reflected.values;
        check(!jointComparison(integral,json::array({exact_reference,exact_reference})).at("six_se_simultaneous_diagnostic_agreement").get<bool>(),"joint negative control rejects changed correlations despite identical marginal means/variances");
        const auto rejects=[&](const json& bad){bool rejected=false;try{(void)jointComparison(integral,json::array({bad,bad}));}catch(const std::exception&){rejected=true;}check(rejected,"malformed joint reference rejected, not silently downgraded to marginal comparison");};
        auto malformed=exact_reference;malformed.erase("joint_indices");rejects(malformed);
        malformed=exact_reference;malformed["joint_indices"]={0,1,1,3};rejects(malformed);
        malformed=exact_reference;malformed["joint_dimension"]=3;rejects(malformed);
        malformed=exact_reference;malformed["joint_mean"][0]=nullptr;rejects(malformed);
        malformed=exact_reference;malformed["joint_covariance_row_major"]=std::vector<double>(15);rejects(malformed);
        malformed=exact_reference;malformed["joint_covariance_monte_carlo_se_diagnostic_row_major"][0]=-1;rejects(malformed);
        malformed=exact_reference;malformed["joint_covariance_row_major"][0]=-1;rejects(malformed);
        const auto unsupported_decode=[](const auto&,auto&){return false;};check(!integratePosterior(p,result,observed,camera,unsupported_decode,predict,16,764141).valid,"undefined integration sample rejects the whole integral, not just that sample");}
    // A constant likelihood must not change any part of a singular prior.
    const auto constant=[](const auto&,cl::Pair& value){value={.4,-.1};return true;};
    const auto unchanged=cl::conditionPosteriorLinearized(prior,p,observed,camera,constant,mean,covariance,audit,differentiated);
    check(unchanged.valid&&audit.fixed_point,"uninformative likelihood is a posterior fixed point");
    for(size_t i=0;i<4;++i){check(std::abs(mean[i]-prior[i])<1e-13,"uninformative mean unchanged");for(size_t j=0;j<4;++j)check(std::abs(covariance[i][j]-p[i][j])<1e-13,"uninformative covariance unchanged");}
    for(bool joint:{false,true}){std::vector<double> anchor(13),zero(13);anchor[2]=.1;const auto k=sc::nominal(0);const double alpha=.1/(k.height_m+.01),variance=.0001;
        cl::TrajectorySquare scale(13);scale[2][2]=alpha*alpha*variance;scale[2][8]=scale[8][2]=-alpha*variance;scale[8][8]=variance;
        const cl::InputRetraction chart(anchor,{k},{},joint);const auto predict=[&](const auto& d,cl::Pair& value){std::vector<double> x;if(!chart.decode(d,x))return false;value={x[2]/(k.height_m+.01-x[8]),0};return true;};
        const auto u=cl::conditionPosteriorLinearized(zero,scale,cl::Pair{alpha,0},Noise{{{.000009,0},{0,.000009}}},predict,mean,covariance,audit,differentiated);
        if(joint){check(u.valid&&std::abs(mean[8])<1e-12&&std::abs(covariance[8][8]-variance)<1e-12,"joint map preserves nonlinear scale ambiguity through posterior iteration");
            if(differentiated){const Noise noise{{{.000009,0},{0,.000009}}};const auto decode=[&](const auto& d,auto& x){return chart.decode(d,x);};
                const auto no_information=[&](const auto&,cl::Pair& y){y={alpha,0};return true;};
                const auto posterior=integratePosterior(scale,u,{alpha,0},noise,decode,predict,16384,741091),prior_integral=integratePosterior(scale,u,{alpha,0},noise,decode,no_information,16384,741091);
                check(posterior.valid&&prior_integral.valid&&std::abs(posterior.log_evidence-logCamera({0,0},noise))<1e-10,"uninformative nonlinear integral has the exact constant likelihood");
                for(size_t i=0;i<13;++i){check(std::abs(posterior.mean[i]-prior_integral.mean[i])<1e-12,"uninformative likelihood preserves the same bounded push-forward prior mean");for(size_t j=0;j<13;++j)check(std::abs(posterior.covariance[i][j]-prior_integral.covariance[i][j])<1e-12,"uninformative likelihood preserves complete joint prior covariance");}
                check(std::abs(posterior.covariance[2][2]+alpha*alpha*posterior.covariance[8][8]+2*alpha*posterior.covariance[2][8])<1e-14,"integrated covariance preserves the physical scale-line null space");}}
        else{check(!u.valid||std::abs(mean[8])>1e-8||std::abs(covariance[8][8]-variance)>1e-8,"negative control: posterior iteration does not repair an inconsistent coordinatewise prior");}
    }
    const auto saved_mean=mean;const auto saved_covariance=covariance.values;
    const auto unsupported=[](const auto&,cl::Pair&){return false;};
    check(!cl::conditionPosteriorLinearized(prior,p,observed,camera,unsupported,mean,covariance,audit).valid&&mean==saved_mean&&covariance.values==saved_covariance,"failed regression cannot publish partial output or use a fallback");
    auto bad=p;bad[0][0]=-1;check(!cl::conditionPosteriorLinearized(prior,bad,observed,camera,affine,mean,covariance,audit).valid,"indefinite prior rejected without jitter");
    auto nonfinite=prior;nonfinite[0]=NAN;check(!cl::conditionPosteriorLinearized(nonfinite,p,observed,camera,affine,mean,covariance,audit).valid,"nonfinite prior rejected");
    cl::TrajectorySquare atom(4);const auto atom_proposal=cl::conditionPosteriorLinearized(prior,atom,observed,camera,affine,mean,covariance,audit);check(atom_proposal.valid&&mean==prior,"zero covariance atom remains an atom");
    const auto atom_decode=[&](const auto&,auto& physical){physical=prior;return true;};const auto atom_predict=[&](const auto&,cl::Pair& value){return affine(prior,value);};const auto atom_integral=integratePosterior(atom,atom_proposal,observed,camera,atom_decode,atom_predict,16,918071);
    check(atom_integral.valid&&atom_integral.mean==prior&&atom_integral.covariance.values==atom.values&&atom_integral.log_evidence==atom_proposal.surrogate_log_normalizer,"integrated atom is analytic, with no fabricated sampling variance");
    // A numerical integration rule need not obey the EXACT Gaussian identity.
    cl::TrajectorySquare unit(1);unit[0][0]=1;cl::PosteriorUpdateAudit regression_audit;
    const auto sine=[](const auto& x,cl::Pair& y){y={std::sin(x[0]),0};return true;};
    const auto slr=cl::posteriorRegression(std::vector<double>{.8},unit,sine,regression_audit),lo=cl::posteriorRegression(std::vector<double>{.8-1e-5},unit,sine,regression_audit),hi=cl::posteriorRegression(std::vector<double>{.8+1e-5},unit,sine,regression_audit);
    check(slr.valid&&std::abs(slr.h[0][0]-std::cos(.8)*std::sin(1.))<1e-12,"independent two-point sine regression slope");
    check(std::abs((hi.expected[0]-lo.expected[0])/2e-5-std::cos(.8)*std::cos(1.))<1e-10&&std::abs(slr.h[0][0]-(hi.expected[0]-lo.expected[0])/2e-5)>.1,"cubature objective derivative and regression slope genuinely differ");
    std::cout<<json{{"case","posterior_update_contracts"},{"differentiated_mean",differentiated},{"checks",checks},{"qualified",false}}.dump()<<std::endl;
}
void priorReanchoringControl(){
    // No observations: the original bounded push-forward law must stay fixed.
    // Turning its physical moments into a NEW tangent Gaussian is not merely
    // changing coordinates. Demonstrate the accumulated error before wiring
    // a locally accurate nonlinear integrator into the trajectory bank.
    const auto k=sc::nominal(0);const double alpha=.1/(k.height_m+.01);std::vector<double> original(13);original[2]=.1;
    const auto moments=[&](const std::vector<double>& anchor,double variance){const cl::InputRetraction chart(anchor,{k},{},true);double mass=0,first=0,second=0;
        constexpr unsigned panels=8192;for(unsigned i=0;i<=panels;++i){const double z=-9.+18.*i/panels;std::vector<double> d(13),x;d[8]=std::sqrt(variance)*z;d[2]=-alpha*d[8];check(chart.decode(d,x),"prior-reanchoring quadrature domain");
            const double w=(i==0||i==panels?1:i%2?4:2)*std::exp(-.5*z*z);mass+=w;first+=w*x[8];second+=w*x[8]*x[8];}
        first/=mass;return cl::Pair{first,second/mass-first*first};};
    const auto fixed=moments(original,.0001);auto anchor=original;double variance=.0001;json rows=json::array();
    for(unsigned step=1;step<=64;++step){const auto changed=moments(anchor,variance);anchor[8]=changed[0];anchor[2]=alpha*(k.height_m+.01-anchor[8]);variance=changed[1];
        if(step==1||step==2||step==4||step==12||step==64)rows.push_back({{"reanchors",step},{"height_error_mean",anchor[8]},{"height_error_variance",variance},{"fixed_prior_mean",fixed[0]},{"fixed_prior_variance",fixed[1]}});}
    const auto repeat=moments(original,.0001);check(repeat==fixed,"keeping the original latent law/anchor preserves its prior moments exactly");
    check(std::abs(variance-fixed[1])>1e-10&&std::abs(anchor[8]-fixed[0])>1e-10,"negative control detects fresh-prior substitution without any evidence");
    std::cout<<json{{"case","bounded_prior_reanchoring_negative_control"},{"observations",0},{"quadrature_panels",8192},{"normal_integration_limit_sigma",9},{"endpoints",rows},{"checks",checks},{"qualified",false}}.dump()<<std::endl;
}
void frozen(const std::string& path,bool differentiated=false,bool integrate=false){std::ifstream input(path);check(bool(input),"cannot open frozen update artifact");std::string line;unsigned count=0;bool passed=true,all_joint=true;std::set<unsigned> frames;
    const auto fixture=sc::generate(64,990901,sc::Profile::StochasticDrift);uint64_t hash=14695981039346656037ULL;sc::hashFixture(hash,fixture);
    while(std::getline(input,line)){const auto row=json::parse(line);const unsigned frame=row.at("frame");const size_t n=row.at("dimension"),node=row.at("prior_node");
        check(row.at("case")=="frozen_nonlinear_update_reference"&&row.at("history_seed")==990901&&row.at("stimulus_fnv1a64")==std::to_string(hash),"frozen history identity mismatch");
        check((frame==4||frame==12||frame==32||frame==64)&&n==46&&node<6,"frozen frame/layout/node mismatch");
        check(frames.insert(frame).second,"duplicate frozen frame");
        const bool joint=row.value("joint_reference",false);all_joint=all_joint&&joint;if(joint)check(row.at("schema_version")==2,"unsupported joint-reference schema");
        cl::ContinuousInputTrajectory::Gaussian parent;parent.node=node;parent.mean=row.at("prior_mean").get<std::vector<double>>();parent.covariance=cl::TrajectorySquare(n);
        parent.covariance.values=row.at("prior_covariance_row_major").get<std::vector<double>>();parent.gain=sc::prior()[node/2].conditional_prior[node%2].gain;
        check(parent.mean.size()==n&&parent.covariance.values.size()==n*n,"frozen covariance dimension mismatch");
        for(double value:parent.mean)check(std::isfinite(value),"frozen nonfinite mean");
        check(test_local::relative_navigation::detail::covariancePsd(parent.covariance,n),"frozen covariance invalid");
        const Noise camera=row.at("noise").get<Noise>();auto record=fixture.records[frame-1];record.packet.mean_rate=row.at("observed").get<cl::Pair>();record.packet.camera_noise=camera;
        check(record.packet.mean_rate==fixture.records[frame-1].packet.mean_rate,"frozen raw packet mismatch");
        std::vector<test_local::relative_navigation::ExposureKnot> knots;for(unsigned i=frame-3;i<=frame;++i)knots.push_back(sc::nominal(i));
        const cl::InputRetraction chart(parent.mean,knots,{});check(chart.valid(),"frozen chart invalid");const std::vector<double> zero(n);
        const auto predict=[&](const auto& delta,cl::Pair& value){std::vector<double> physical;return chart.decode(delta,physical)&&cl::ContinuousInputTrajectory::frozenImage(parent,physical,record.packet,knots,value);};
        cl::Pair predicted{};check(predict(zero,predicted),"frozen anchor prediction");std::array<std::vector<double>,2> h{std::vector<double>(n),std::vector<double>(n)};
        for(size_t j=0;j<n;++j){if(j<44&&(j%11==2||j%11==3))continue;auto lo=zero,hi=zero;lo[j]=-1e-5;hi[j]=1e-5;cl::Pair a{},b{};check(predict(lo,a)&&predict(hi,b),"frozen original Jacobian");for(size_t axis=0;axis<2;++axis)h[axis][j]=(b[axis]-a[axis])/2e-5;}
        auto baseline=zero;auto baseline_covariance=parent.covariance;const auto old=cl::conditionGaussian(baseline,baseline_covariance,h,cl::Pair{record.packet.mean_rate[0]-predicted[0],record.packet.mean_rate[1]-predicted[1]},camera,n);
        check(old.valid&&std::abs(old.log_likelihood-row.at("candidate_log_evidence").get<double>())<1e-10,"frozen model reconstruction must reproduce stored baseline evidence");
        std::vector<double> baseline_physical;cl::TrajectorySquare baseline_derivative;check(chart.decode(baseline,baseline_physical,&baseline_derivative),"baseline physical reconstruction");const auto bp=cl::InputRetraction::transport(baseline_covariance,baseline_derivative);
        for(const auto& [name,index]:std::vector<std::pair<std::string,size_t>>{{"px",33},{"vx",35},{"relative_yaw",37},{"height_error",41},{"pitch_error",43}}){const auto& expected=row.at("references")[0].at("axes").at(name);check(std::abs(baseline_physical[index]-expected.at("candidate_mean").get<double>())<1e-10&&std::abs(bp[index][index]-expected.at("candidate_variance").get<double>())<1e-10,"frozen original physical moments reproduce");}
        std::vector<double> mean;cl::TrajectorySquare covariance;cl::PosteriorUpdateAudit audit;const auto update=cl::conditionPosteriorLinearized(zero,parent.covariance,record.packet.mean_rate,camera,predict,mean,covariance,audit,differentiated);
        json report={{"case","frozen_posterior_update"},{"frame",frame},{"prior_node",node},{"differentiated_mean",differentiated},{"prior_kind","same_coordinatewise_tangent_prior_as_frozen_reference"},{"audit",auditJson(audit)},{"valid",update.valid},{"nonlinear_evidence_available",update.nonlinear_evidence_available},{"qualified",false}};
        bool improved=update.valid;
        if(update.valid){std::vector<double> physical;cl::TrajectorySquare derivative;check(chart.decode(mean,physical,&derivative),"posterior physical decode");const auto p=cl::InputRetraction::transport(covariance,derivative);
            report["frozen_surrogate_log_normalizer_not_nonlinear_evidence"]=update.surrogate_log_normalizer;report["axes"]=json::object();const size_t last=33;
            for(const auto& [name,index]:std::vector<std::pair<std::string,size_t>>{{"px",last},{"vx",last+2},{"relative_yaw",last+4},{"height_error",last+8},{"pitch_error",last+10}}){
                const auto& a=row.at("references")[0].at("axes").at(name);const auto& b=row.at("references")[1].at("axes").at(name);
                const double ref_mean=.5*(a.at("reference_mean").get<double>()+b.at("reference_mean").get<double>()),ref_var=.5*(a.at("reference_variance").get<double>()+b.at("reference_variance").get<double>());
                const double old_mean=a.at("candidate_mean"),old_var=a.at("candidate_variance");
                improved=improved&&std::abs(physical[index]-ref_mean)<=std::abs(old_mean-ref_mean)&&std::abs(p[index][index]-ref_var)<=std::abs(old_var-ref_var);
                report["axes"][name]={{"mean",physical[index]},{"variance",p[index][index]},{"reference_mean",ref_mean},{"reference_variance",ref_var},{"baseline_mean",old_mean},{"baseline_variance",old_var}};
            }
            const double ref_z=.5*(row.at("references")[0].at("log_evidence").get<double>()+row.at("references")[1].at("log_evidence").get<double>());
            report["reference_log_evidence"]=ref_z;report["baseline_log_evidence"]=old.log_likelihood;improved=improved&&std::abs(update.surrogate_log_normalizer-ref_z)<=std::abs(old.log_likelihood-ref_z);
            if(integrate){report["integrals"]=json::array();const auto decode=[&](const auto& delta,auto& value){return chart.decode(delta,value);};bool integrals_match=true;
                for(uint64_t seed:{451001ULL,951017ULL}){const auto integral=integratePosterior(parent.covariance,update,record.packet.mean_rate,camera,decode,predict,262144,seed+frame);
                    json item={{"valid",integral.valid},{"reason",integral.reason},{"draws",262144},{"seed",seed+frame},{"qualified",false}};
                    if(integral.valid){item["nonlinear_log_evidence"]=integral.log_evidence;item["effective_sample_size_diagnostic"]=integral.effective_size;item["log_evidence_monte_carlo_se_diagnostic"]=integral.log_evidence_se;item["axes"]=json::object();
                        const double reference_se=.5*std::hypot(row.at("references")[0].at("log_evidence_monte_carlo_se_diagnostic").get<double>(),row.at("references")[1].at("log_evidence_monte_carlo_se_diagnostic").get<double>());
                        bool agrees=std::abs(integral.log_evidence-ref_z)<=3*std::hypot(integral.log_evidence_se,reference_se);
                        for(const auto& [name,index]:std::vector<std::pair<std::string,size_t>>{{"px",33},{"vx",35},{"relative_yaw",37},{"height_error",41},{"pitch_error",43}}){const auto& a=row.at("references")[0].at("axes").at(name);const auto& b=row.at("references")[1].at("axes").at(name);
                            const double rm=.5*(a.at("reference_mean").get<double>()+b.at("reference_mean").get<double>()),rv=.5*(a.at("reference_variance").get<double>()+b.at("reference_variance").get<double>());
                            const double se=.5*std::hypot(a.at("mean_monte_carlo_se_diagnostic").get<double>(),b.at("mean_monte_carlo_se_diagnostic").get<double>());
                            agrees=agrees&&std::abs(integral.mean[index]-rm)<=3*std::hypot(se,integral.mean_se[index]);
                            item["axes"][name]={{"mean",integral.mean[index]},{"variance",integral.covariance[index][index]},{"mean_monte_carlo_se_diagnostic",integral.mean_se[index]},{"variance_monte_carlo_se_diagnostic",integral.variance_se[index]},
                                {"reference_mean",rm},{"reference_variance",rv}};
                        }item["mean_and_evidence_three_se_diagnostic_agreement"]=agrees;
                        if(joint){item["joint_comparison"]=jointComparison(integral,row.at("references"));agrees=agrees&&item["joint_comparison"].at("six_se_simultaneous_diagnostic_agreement").get<bool>();
                            item["joint_mean"]=integral.mean;item["joint_mean_monte_carlo_se_diagnostic"]=integral.mean_se;item["joint_covariance_row_major"]=integral.covariance.values;item["joint_covariance_monte_carlo_se_diagnostic_row_major"]=integral.covariance_se.values;}
                        else item["variance_reference_se_unavailable_no_variance_qualification"]=true;
                        integrals_match=integrals_match&&agrees;
                    }else{integrals_match=false;}
                    report["integrals"].push_back(std::move(item));
                }report["integral_screen_not_posterior_slr_screen"]=true;improved=integrals_match;
            }
        }
        report[integrate?"mean_and_evidence_integral_screen_passed":"no_worse_than_baseline_on_all_reported_moments_and_surrogate"]=improved;report["comparison_is_not_statistical_qualification"]=true;passed=passed&&improved;++count;std::cout<<report.dump()<<std::endl;
    }
    check(count==4,"all four frozen updates required");std::cout<<json{{"case","frozen_posterior_update_complete"},{"integration_correction",integrate},{"all_local_experiment_screens_passed",passed},{"joint_covariance_numerical_screen_complete",integrate&&all_joint&&passed},{"joint_covariance_reference_qualified",false},{"long_history_qualified",false},{"checks",checks},{"qualified",false}}.dump()<<std::endl;
    check(passed,"posterior comparator rejected: at least one frozen solve failed or worsened a reported moment/evidence; no trajectory campaign authorized by this screen");
}
}
int main(int argc,char** argv){try{if(argc==3&&(std::string(argv[1])=="--frozen"||std::string(argv[1])=="--frozen-differentiated"||std::string(argv[1])=="--frozen-integrated"))frozen(argv[2],std::string(argv[1])!="--frozen",std::string(argv[1])=="--frozen-integrated");else{check(argc==1,"unsupported posterior-update option");contracts();contracts(true);priorReanchoringControl();}}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
