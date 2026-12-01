#include "support/practical_multirate_height.hpp"
#include <iostream>
#include <random>
#include <stdexcept>
#include <vector>

namespace m=practical_local::multirate;
namespace {
unsigned checks{};
void check(bool ok,const char* reason){++checks;if(!ok)throw std::runtime_error(reason);}
double height(double t,unsigned regime){return regime==0?.17:regime==1?.17+.008*std::sin(7.5398223686155035*t):.17+.015*std::sin(.8*t);}
double acceleration(double t,unsigned regime){return regime==0?0:regime==1?-.008*7.5398223686155035*7.5398223686155035*std::sin(7.5398223686155035*t):-.015*.64*std::sin(.8*t);}
double lower(unsigned covered){const double n=200,z=1.6448536269514722,p=covered/n;return
    (p+z*z/(2*n)-z*std::sqrt(p*(1-p)/n+z*z/(4*n*n)))/(1+z*z/n);}
bool run(unsigned regime){
    struct Delivery{m::Event event;uint64_t host{};};
    double squared=0;std::vector<double> errors;uint64_t count=0,available=0,predicted_old_range=0;unsigned covered=0;
    for(unsigned trial=0;trial<200;++trial){
        std::mt19937_64 rng(1744830464ULL+regime*10000+trial);std::normal_distribution<double> normal;
        const double range_bias=(regime==2?.007071067811865476:.005)*normal(rng),accel_bias=.05*normal(rng);
        const double range_sd=regime==1?.007071067811865476:.005;
        std::vector<Delivery> deliveries;
        for(uint64_t k=0;k<=600;++k){
            const uint64_t time=1000000+k*10000;const double t=double(k)*.01;
            deliveries.push_back({{m::Kind::Acceleration,k+1,1,time,acceleration(t,regime)+accel_bias+.1*normal(rng)},time+2000});
            if(k%10==0)deliveries.push_back({{m::Kind::Range,k/10+1,1,time,height(t,regime)+range_bias+range_sd*normal(rng)},time+10000+(k/10%2)*2000});
        }
        std::stable_sort(deliveries.begin(),deliveries.end(),[](const auto& a,const auto& b){return a.host<b.host;});
        m::Estimator estimator;size_t cursor=0;
        for(uint64_t tick=0;tick<=6000;++tick){
            const uint64_t host=1000000+tick*1000;
            while(cursor<deliveries.size()&&deliveries[cursor].host<=host){estimator.update(deliveries[cursor].event,deliveries[cursor].host);++cursor;}
            const auto out=estimator.snapshot(host);
            if(tick<300)continue;
            ++count;if(out.available)++available;
            if(out.available&&out.range_age_us>50000)++predicted_old_range;
            const double error=out.state.mean[0]-height(double(tick)*.001,regime);
            check(std::isfinite(error)&&!out.control_authority&&!out.uncertainty_qualified,"invalid multi-rate output or authority");
            squared+=error*error;errors.push_back(std::abs(error));
            if(tick==5900&&out.available&&std::abs(error)<=1.959963984540054*std::sqrt(out.state.covariance[0][0]))++covered;
        }
    }
    std::sort(errors.begin(),errors.end());const double rmse=std::sqrt(squared/count),p95=errors[size_t(std::ceil(.95*errors.size()))-1];
    const bool passed=rmse<=.01&&p95<=.02&&lower(covered)>=.90&&double(available)/count>=.95;
    check(predicted_old_range>0,"native source-rate challenge never used slow range corrections");
    std::cout<<"{\"role\":\"multirate_height_development\",\"regime\":"<<regime<<",\"trials\":200,\"height_rmse_m\":"<<rmse
             <<",\"height_p95_m\":"<<p95<<",\"height_coverage_lower\":"<<lower(covered)<<",\"continuous_availability\":"<<double(available)/count
             <<",\"available_with_range_age_over_50ms\":"<<predicted_old_range<<",\"scenario_gates_passed\":"<<(passed?"true":"false")
             <<",\"software_admission_passed\":false,\"control_authority\":false}"<<std::endl;
    return passed;
}
}
int main(){try{bool passed=true;for(unsigned regime=0;regime<3;++regime)passed=run(regime)&&passed;
    std::cout<<"{\"test_contracts_passed\":true,\"all_development_gates_passed\":"<<(passed?"true":"false")
             <<",\"software_admission_passed\":false,\"checks\":"<<checks<<"}\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
