#include "support/relative_navigation_latent_law.hpp"
#include "support/relative_navigation_input_chart.hpp"
#include "support/relative_navigation_shared_coverage.hpp"
#include <nlohmann/json.hpp>
#include <iostream>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
unsigned checks{};void check(bool value,const char* reason){++checks;if(!value)throw std::runtime_error(reason);}
struct Summary {std::vector<double> mean;cl::TrajectorySquare covariance;double log_evidence{};};
// Independent one-dimensional Simpson quadrature. Never imported by the law.
Summary summary(const cl::PersistentLatentLaw& law){
    check(law.valid()&&law.latentDimension()==1,"one-dimensional quadrature contract");
    constexpr unsigned panels=8192;std::vector<std::vector<double>> samples;std::vector<double> weights;double maximum=-INFINITY;
    for(unsigned i=0;i<=panels;++i){const double z=-9.+18.*i/panels;std::vector<double> x;double likelihood{};
        check(law.evaluate({z},x,likelihood),"every quadrature node supported");
        const double w=std::log(i==0||i==panels?1:i%2?4:2)-.5*z*z+likelihood;
        maximum=std::max(maximum,w);weights.push_back(w);samples.push_back(std::move(x));}
    Summary out;out.mean.resize(law.stateDimension());out.covariance=cl::TrajectorySquare(law.stateDimension());double sum=0;
    for(size_t s=0;s<samples.size();++s){weights[s]=std::exp(weights[s]-maximum);sum+=weights[s];for(size_t i=0;i<out.mean.size();++i)out.mean[i]+=weights[s]*samples[s][i];}
    for(double& value:out.mean)value/=sum;
    for(size_t s=0;s<samples.size();++s)for(size_t i=0;i<out.mean.size();++i)for(size_t j=0;j<out.mean.size();++j)out.covariance[i][j]+=weights[s]*(samples[s][i]-out.mean[i])*(samples[s][j]-out.mean[j])/sum;
    out.log_evidence=maximum+std::log(sum*18./panels/3/std::sqrt(2*sc::pi));return out;
}
void same(const Summary& a,const Summary& b,double log_difference=0){
    check(a.mean.size()==b.mean.size()&&a.covariance.n==b.covariance.n,"same exported dimensions");
    for(size_t i=0;i<a.mean.size();++i){check(std::abs(a.mean[i]-b.mean[i])<1e-12,"persistent physical mean invariant");for(size_t j=0;j<a.mean.size();++j)check(std::abs(a.covariance[i][j]-b.covariance[i][j])<1e-12,"persistent complete covariance invariant");}
    check(std::abs(a.log_evidence-b.log_evidence-log_difference)<1e-12,"normalized original likelihood invariant");
}
void contracts(){
    const auto knot=sc::nominal(0);const double alpha=.1/(knot.height_m+.01);std::vector<double> anchor(13);anchor[2]=.1;
    cl::TrajectorySquare p(13);p[8][8]=.0001;p[2][2]=alpha*alpha*p[8][8];p[2][8]=p[8][2]=-alpha*p[8][8];
    const cl::InputRetraction chart(anchor,{knot},{},true);
    const auto decode=[chart](const auto& d,auto& x){return chart.decode(d,x);};
    cl::PersistentLatentLaw law(p,decode,13,{});check(cl::PersistentLatentLaw(p,decode,13,{1,128,256,64}).valid(),"latent budget counts stochastic rank, not physical coordinate count");const auto prior=summary(law);json endpoints=json::array();
    for(uint64_t i=1;i<=64;++i){check(law.observe(i,[](const auto&,double& value){value=-.25;return true;}),"append constant likelihood");
        if(i==4||i==12||i==64){auto copy=law;std::vector<std::vector<double>> clone(14,std::vector<double>(13));for(size_t j=0;j<13;++j)clone[j][j]=1;clone[13][8]=1;
            check(copy.affine(clone,std::vector<double>(14),cl::TrajectorySquare(14)),"clone retains the same latent height variable");
            const auto cloned=summary(copy);check(std::abs(cloned.covariance[8][13]-prior.covariance[8][8])<1e-12,"cloned height cross covariance is not independent");
            std::vector<std::vector<double>> select(13,std::vector<double>(14));for(size_t j=0;j<13;++j)select[j][j]=1;
            check(copy.affine(select,std::vector<double>(13),cl::TrajectorySquare(13)),"marginal view retains old law and likelihoods");same(summary(copy),prior,-.25*i);
            check(copy.factorCount()==i&&copy.latentDimension()==1,"clone/drop never forgets a factor or invents a latent");}
        if(i==1||i==4||i==12||i==64){const auto now=summary(law);same(now,prior,-.25*i);same(summary(law),now);
            endpoints.push_back({{"updates",i},{"height_error_mean",now.mean[8]},{"height_error_variance",now.covariance[8][8]},{"log_evidence",now.log_evidence}});}
    }
    std::cout<<json{{"case","persistent_bounded_latent_no_information"},{"constant_likelihood_updates",64},{"endpoints",endpoints},{"confidence_qualified",false}}.dump()<<'\n';
    for(double z:{-9.,-3.,0.,3.,9.}){std::vector<double> x;double weight=0;check(law.evaluate({z},x,weight),"bounded law tail evaluation");
        check(std::abs(x[2]-alpha*(knot.height_m+.01-x[8]))<1e-14&&weight==-16,"complete nonlinear scale support and factor product preserved");}
    // Informative NONLINEAR likelihoods, with physical summaries exported
    // between updates. Compare with one original-law product, not a newly
    // Gaussianized physical prior. Also retain a factor after hiding its input.
    cl::PersistentLatentLaw nonlinear(p,decode,13,{}),nonlinear_batch=nonlinear;
    const auto f=[](const auto& x,double& value){value=-.5*std::pow((x[8]+.006)/.01,2);return true;};
    const auto g=[](const auto& x,double& value){value=-.5*std::pow((std::sin(30*x[8])-.1)/.3,2);return true;};
    check(nonlinear.observe(201,f),"first informative bounded-law factor");const auto interim=summary(nonlinear);check(interim.covariance[8][8]<prior.covariance[8][8],"informative data, not coordinate replacement, may reduce variance");
    check(nonlinear.observe(202,g),"second nonlinear factor after read-only export");
    check(nonlinear_batch.observe(203,[=](const auto& x,double& value){double a=0,b=0;if(!f(x,a)||!g(x,b))return false;value=a+b;return true;}),"same original nonlinear likelihood product");
    same(summary(nonlinear),summary(nonlinear_batch));
    check(nonlinear.affine({std::vector<double>(13)},{1},cl::TrajectorySquare(1)),"hide all physical inputs without deleting acquired factors");
    for(double z:{-3.,0.,3.}){std::vector<double> hidden,full;double hidden_l=0,full_l=0;check(nonlinear.evaluate({z},hidden,hidden_l)&&nonlinear_batch.evaluate({z},full,full_l)&&hidden==std::vector<double>{1}&&hidden_l==full_l,"marginal view retains nonlinear likelihood on hidden latent inputs");}
    // Exact scalar-Gaussian reference: sequential vs batch vs reversed order.
    cl::TrajectorySquare unit(1);unit[0][0]=1;const auto identity=[](const auto& x,auto& y){y=x;return true;};
    cl::PersistentLatentLaw sequential(unit,identity,1,{}),batch=sequential,reverse=sequential;
    const auto likelihood=[](double observation,double variance){return [=](const auto& x,double& l){l=-.5*(std::log(2*sc::pi*variance)+std::pow(x[0]-observation,2)/variance);return true;};};
    check(sequential.observe(101,likelihood(.4,.3)),"first informative factor");const auto first=summary(sequential);auto independent_copy=sequential;
    // Clone x1=2*x0; old factor MUST remain y1=x0+noise, not y1=x1.
    check(sequential.affine({{1},{2}},{0,0},cl::TrajectorySquare(2)),"affine time clone");
    check(sequential.observe(102,[](const auto& x,double& l){l=-.5*(std::log(2*sc::pi*.7)+std::pow(-.2-x[1],2)/.7);return true;}),"second acquisition-time factor");
    check(sequential.affine({{1,0}},{0},cl::TrajectorySquare(1)),"drop time clone without forgetting its factor");
    const auto second=[](const auto& x,double& l){l=-.5*(std::log(2*sc::pi*.7)+std::pow(-.2-2*x[0],2)/.7);return true;};
    check(batch.observe(101,likelihood(.4,.3))&&batch.observe(102,second)&&reverse.observe(102,second)&&reverse.observe(101,likelihood(.4,.3)),"batch and chronological permutations");
    const auto result=summary(sequential);same(result,summary(batch));same(result,summary(reverse));same(first,summary(independent_copy));
    std::vector<double> exact(1);cl::TrajectorySquare exact_p=unit;const std::array<std::vector<double>,2> h{{{1},{2}}};const test_local::relative_navigation::Noise noise{{{.3,0},{0,.7}}};
    const auto u=cl::conditionGaussian(exact,exact_p,h,{.4,-.2},noise,1);
    check(u.valid&&std::abs(result.mean[0]-exact[0])<1e-12&&std::abs(result.covariance[0][0]-exact_p[0][0])<1e-12&&std::abs(result.log_evidence-u.log_likelihood)<1e-12,"batch Gaussian mean covariance normalized evidence independent oracle");
    check(!sequential.observe(101,likelihood(.4,.3)),"duplicate acquisition identity rejected even after marginalization");same(result,summary(sequential));
    for(uint64_t i=1;i<=64;++i)check(sequential.observe(1000+i,[](const auto&,double& value){value=-.25;return true;}),"constant factors after informative conditioning");
    same(summary(sequential),result,-16);
    // Independent process noise augments latents, without redrawing old state.
    cl::PersistentLatentLaw process(unit,identity,1,{});check(process.observe(1,likelihood(.4,.3)),"old observation before noise augmentation");cl::TrajectorySquare q(2);q[1][1]=.25;
    check(process.affine({{1},{2}},{0,1},q)&&process.latentDimension()==2,"independent process-noise augmentation");
    std::vector<double> x;double l=0,expected_l=0;likelihood(.4,.3)(std::vector<double>{.3},expected_l);check(process.evaluate({.3,.4},x,l)&&x==std::vector<double>({.3,1.8})&&l==expected_l,"old latent/factor reused, independent noise affects new clone only");
    cl::PersistentLatentLaw limited(unit,identity,1,{1,1,1,2});check(limited.observe(1,likelihood(0,1)),"first factor under cap");
    check(!limited.observe(2,likelihood(0,1)),"factor cap fails closed, no history deletion");
    check(!limited.affine({{1},{2}},{0,0},q),"latent cap fails closed, no noise compression");
    check(limited.affine({{1}},{0},cl::TrajectorySquare(1))&&!limited.affine({{1}},{0},cl::TrajectorySquare(1)),"map budget fails closed");
    auto bad=unit;bad[0][0]=-1;check(!cl::PersistentLatentLaw(bad,identity,1,{}).valid(),"invalid prior rejected");
    bad=unit;bad.values.clear();check(!cl::PersistentLatentLaw(bad,identity,1,{}).valid(),"malformed covariance storage rejected before indexing");
    auto invalid_factor=independent_copy;check(!invalid_factor.observe(991,[](const auto&,double& weight){weight=NAN;return true;})&&invalid_factor.factorCount()==1,"nonfinite likelihood admission is atomic");
    cl::PersistentLatentLaw atom(cl::TrajectorySquare(1),identity,1,{});check(atom.valid()&&atom.latentDimension()==0&&atom.evaluate({},x,l)&&x==std::vector<double>{0}&&l==0,"zero covariance retains an analytic atom");
    const auto before=summary(limited);check(!limited.affine({{NAN}},{0},cl::TrajectorySquare(1))&&!limited.observe(3,{}),"invalid maps and callbacks rejected");same(before,summary(limited));
    auto failing=independent_copy;check(failing.observe(103,[](const auto& value,double& weight){if(value[0]>1)return false;weight=0;return true;}),"point failure admitted only at evaluation, not suppressed");
    x={42};l=43;check(!failing.evaluate({2},x,l)&&x==std::vector<double>{42}&&l==43,"failed node cannot publish partial output or be silently removed");
    check(!process.evaluate({NAN,0},x,l)&&!process.evaluate({0},x,l),"nonfinite and wrong latent dimension rejected");
    std::cout<<json{{"case","persistent_latent_law_contracts"},{"checks",checks},{"trajectory_propagation_implemented",false},{"confidence_qualified",false},{"deadline_qualified",false}}.dump()<<'\n';
}
}
int main(){try{contracts();}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}
