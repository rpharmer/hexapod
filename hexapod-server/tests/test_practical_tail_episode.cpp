#include "support/practical_tail_episode.hpp"
#include "support/practical_tail_development_fixture.hpp"
#include <iostream>
#include <stdexcept>

namespace t=practical_local::tail;
namespace {
unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
void near(double a,double b,double tol,const char* why){check(std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=tol,why);}
}
int main(){try{
    const auto mapped=t::mapExposure(t::development::fixture());const t::Density reference(mapped.law);
    const auto standardized=t::standardizedLaw(reference);check(bool(standardized),"score reference transform rejected");
    const t::Density score_shape(*standardized);
    check(score_shape.valid()&&score_shape.storedComponents()==32768,"score transform lost branches");
    for(size_t i=0;i<3;++i)for(size_t k=0;k<3;++k)near(score_shape.covariance()[i][k],i==k?1:0,2e-12,"reference standardization changed moments");
    const t::Matrix c{{{4,1,0},{1,1,0},{0,0,.25}}};const t::Vector e{2,1,.5};
    const auto z=t::standardizedError(e,c);check(bool(z),"correlated error rejected");
    near((*z)[0],1,1e-12,"first coordinate incorrect");near((*z)[1],.5/std::sqrt(.75),1e-12,"cross covariance lost");near((*z)[2],1,1e-12,"third coordinate incorrect");
    const auto expected=t::episodeScore(score_shape,e,c);check(bool(expected),"score unavailable");
    const t::Vector units{1000,.001,100};t::Matrix scaled{};t::Vector se{};
    for(size_t i=0;i<3;++i){se[i]=e[i]*units[i];for(size_t k=0;k<3;++k)scaled[i][k]=c[i][k]*units[i]*units[k];}
    near(*t::episodeScore(score_shape,se,scaled),*expected,1e-12,"physical unit changes changed fixed score");
    auto bad=c;bad[0][1]+=.00001;check(!t::standardizedError(e,bad),"asymmetric covariance accepted");
    bad=c;bad[2][2]=0;check(!t::standardizedError(e,bad),"singular covariance repaired");
    bad=c;bad[2][2]=-1;check(!t::standardizedError(e,bad),"negative covariance repaired");
    bad=c;bad[2][2]=std::numeric_limits<double>::quiet_NaN();check(!t::standardizedError(e,bad),"NaN covariance accepted");
    auto wrong=e;wrong[0]=std::numeric_limits<double>::infinity();check(!t::episodeScore(score_shape,wrong,c),"infinite error accepted");
    std::vector<double> scores(256);for(size_t k=0;k<scores.size();++k)scores[k]=double(k);
    const t::CalibrationContext context{1,2,3,true};const auto region=t::calibrate(score_shape,scores,context);
    check(region.rank==245&&region.score_threshold==244,"episode calibration rank changed");
    check(!region.control_authority&&!region.uncertainty_qualified,"calibration granted authority");
    std::cout<<"practical_tail_episode checks="<<checks<<" history_likelihood_claimed=false control_authority=false\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
