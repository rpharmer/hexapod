#include "support/practical_tail_density.hpp"
#include "support/practical_tail_development_fixture.hpp"
#include <iostream>
#include <numeric>
#include <stdexcept>

namespace t=practical_local::tail;
namespace {
unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
void near(double a,double b,double tol,const char* why){check(std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=tol,why);}
double pdf(double x,double variance){return std::exp(-x*x/(2*variance))/std::sqrt(2*3.14159265358979323846*variance);}
t::AffineLaw identity(){t::AffineLaw law;law.count=3;law.columns[0]={1,0,0};law.columns[1]={0,1,0};law.columns[2]={0,0,1};return law;}
double independentDensity(const t::AffineLaw& law,t::Vector x){
    // Direct determinant/adjugate oracle, not Cholesky or implementation terms.
    double density=0;
    for(size_t mask=0;mask<(size_t(1)<<law.count);++mask){
        t::Matrix c{};double weight=1;
        for(size_t k=0;k<law.count;++k){const bool high=mask&(size_t(1)<<k);const double variance=high?law.large_variance:law.small_variance;
            weight*=high?law.large_probability:1-law.large_probability;
            for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)c[i][j]+=variance*law.columns[k][i]*law.columns[k][j];}
        const double det=c[0][0]*(c[1][1]*c[2][2]-c[1][2]*c[2][1])-c[0][1]*(c[1][0]*c[2][2]-c[1][2]*c[2][0])+c[0][2]*(c[1][0]*c[2][1]-c[1][1]*c[2][0]);
        check(det>0,"independent covariance singular");
        t::Matrix inverse{};
        for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j){const size_t r1=(j+1)%3,r2=(j+2)%3,c1=(i+1)%3,c2=(i+2)%3;
            inverse[i][j]=(c[r1][c1]*c[r2][c2]-c[r1][c2]*c[r2][c1])/det;}
        double q=0;for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)q+=x[i]*inverse[i][j]*x[j];
        density+=weight*std::exp(-.5*q)/std::sqrt(std::pow(2*3.14159265358979323846,3)*det);
    }
    return std::log(density);
}
void algebra(){
    const auto law=identity();const t::Density density(law);check(density.valid(),"identity mixture rejected");
    check(density.storedComponents()==8&&density.logicalBranches()==8,"positive branches discarded");near(density.weightSum(),1,1e-13,"mass changed");
    for(unsigned k=0;k<40;++k){const t::Vector x{double(k)*.11-2,double(k)*-.07+.3,.04*double(k)};
        double product=1;for(double v:x)product*=.95*pdf(v,.25)+.05*pdf(v,15.25);
        near(*density.logDensity(x),std::log(product),1e-12,"independent product density mismatch");}
    auto correlated=law;correlated.count=4;correlated.columns[3]={.7,-.4,.6};const t::Density full(correlated);
    check(full.valid()&&full.storedComponents()==16,"correlated mixture rejected");
    for(unsigned k=0;k<30;++k){const t::Vector x{.1*double(k)-1,.07*double(k),-.08*double(k)};
        near(*full.logDensity(x),independentDensity(correlated,x),1e-11,"conditional Gaussian mixture oracle mismatch");}
    auto permuted=correlated;std::swap(permuted.columns[0],permuted.columns[3]);const t::Density reordered(permuted);
    check(reordered.valid(),"permutation rejected");
    for(unsigned k=0;k<20;++k){const t::Vector x{.13*double(k),-.11*double(k),.03};near(*full.logDensity(x),*reordered.logDensity(x),1e-12,"input-order density changed");}
    auto zero=law;zero.count=4;const t::Density marginal(zero);check(marginal.valid()&&marginal.storedComponents()==16,"zero effect silently pruned instead of integrated");
    near(*marginal.logDensity({1,2,3}),*density.logDensity({1,2,3}),1e-12,"zero-effect marginalization changed density");
    auto gaussian=correlated;gaussian.small_variance=gaussian.large_variance=1;const t::Density normal(gaussian);
    check(normal.valid()&&normal.storedComponents()==1&&normal.logicalBranches()==16,"identical Gaussian marginalization incorrect");
    near(*normal.logDensity({.4,-.2,.1}),independentDensity(gaussian,{.4,-.2,.1}),1e-12,"Gaussian limit changed");
    t::AffineLaw large;large.count=15;for(size_t k=0;k<15;++k)large.columns[k][k%3]=1/std::sqrt(5.);
    const t::Density maximum(large);check(maximum.valid()&&maximum.storedComponents()==32768,"maximum-budget full law lost components");
    near(maximum.weightSum(),1,1e-12,"maximum-budget mixture mass changed");
    check(maximum.storageBytes()<2*1024*1024,"offline density exceeded fixed storage budget");
    const auto tail=density.logDensity({10000,20000,-30000});check(tail&&std::isfinite(*tail),"log-sum-exp lost distant tails");
    check(!density.logDensity({std::numeric_limits<double>::quiet_NaN(),0,0}),"NaN error accepted");
    check(!density.logDensity({1e308,0,0}),"overflowing error produced a numeric density");
    check(!density.conditionalCovariance(8),"invalid branch index accepted");
    auto bad=law;bad.count=16;check(!t::Density(bad).valid(),"factor budget ignored");
    bad=law;bad.columns[2]={1,0,0};bad.columns[1]={1,0,0};check(!t::Density(bad).valid(),"singular output repaired");
    bad=law;bad.small_variance=0;check(!t::Density(bad).valid(),"zero variance repaired");
    bad=law;bad.large_probability=1;check(!t::Density(bad).valid(),"unsupported probability accepted");
    bad=law;bad.columns[0][0]=std::numeric_limits<double>::infinity();check(!t::Density(bad).valid(),"infinite factor accepted");
    // Strongly correlated but representable input: direct generative inverse
    // gives the independent oracle without subtracting precision cross terms.
    auto ill=law;ill.small_variance=ill.large_variance=1;
    ill.columns[0]={1,1,0};ill.columns[1]={0,1e-5,0};ill.columns[2]={0,0,1};
    const t::Density conditioned(ill);check(conditioned.valid(),"representable correlated model rejected");
    const auto covariance=conditioned.covariance();const double remaining=covariance[1][1]-1;
    for(unsigned k=0;k<20;++k){const double z=.1*double(k);const t::Vector x{z,z+2e-5,.3};
        const double expected=-1.5*std::log(2*3.14159265358979323846)-.5*std::log(remaining)-.5*(z*z+4e-10/remaining+.09);
        near(*conditioned.logDensity(x),expected,1e-8,"whitened correlated density incorrect");}
}
void calibration(){
    const t::Density density(identity());const t::CalibrationContext context{1,2,3,true};
    for(size_t n=1;n<=2048;++n){std::vector<double> scores(n);std::iota(scores.begin(),scores.end(),0.);
        const auto region=t::calibrate(density,scores,context);const size_t rank=(95*(n+1)+99)/100;
        check(region.available==(rank<=n),"finite sample rank availability changed");
        if(region.available){check(region.rank==rank&&region.score_threshold==double(rank-1),"finite sample quantile off by one");
            check(!region.control_authority&&!region.uncertainty_qualified,"offline region granted authority");}}
    std::vector<double> scores(100,100.);const auto region=t::calibrate(density,scores,context);
    check(region.contains(density,{0,0,0},context)==true,"level set failed to include mode");
    auto other=context;other.source_epoch=4;check(!region.contains(density,{0,0,0},other),"source epoch borrowed calibration");
    other=context;other.geometry=7;check(!region.contains(density,{0,0,0},other),"geometry borrowed calibration");
    auto law=identity();law.large_variance=16;const t::Density different(law);
    check(!region.contains(different,{0,0,0},context),"different density borrowed calibration");
    other=context;other.synthetic_exchangeable=false;check(!t::calibrate(density,scores,other).available,"unqualified temporal calibration accepted");
    scores.resize(2049);check(!t::calibrate(density,scores,context).available,"calibration budget ignored");
    scores.resize(100);scores[0]=std::numeric_limits<double>::infinity();check(!t::calibrate(density,scores,context).available,"nonfinite calibration accepted");
}
void exposure(){
    const auto input=t::development::fixture();const auto mapping=t::mapExposure(input);
    check(mapping.valid&&mapping.law.count==15,"full input law compressed to output rank or lost a factor");
    const t::Density density(mapping.law);check(density.valid()&&density.storedComponents()==32768,"exposure law dropped positive branches");
    for(size_t i=0;i<3;++i)for(size_t k=0;k<3;++k)near(density.covariance()[i][k],mapping.nominal.covariance[i][k],1e-14,"tail law changed covariance");
    auto local=input;local.segments[0].covariance[0][0]=1e-100;
    check(!t::mapExposure(local).valid,"unknown segment law treated as common independent error");
    local=input;local.segment_count=2;check(!t::mapExposure(local).valid,"unsupported finite-history law silently approximated");
    auto law=identity();const t::Density shape(law);const double r=2;
    check(std::abs(*shape.logDensity({r,0,0})-*shape.logDensity({r/std::sqrt(3.),r/std::sqrt(3.),r/std::sqrt(3.)}))>.1,"tail score collapsed to Mahalanobis radius");
}
}
int main(){try{algebra();calibration();exposure();std::cout<<"practical_tail_density checks="<<checks<<" production_selected=false\n";return 0;}
catch(const std::exception& e){std::cerr<<e.what()<<" after "<<checks<<" checks\n";return 1;}}
