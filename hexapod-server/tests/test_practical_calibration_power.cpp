#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

// Deterministic design diagnostic: no simulation, new accuracy trials, source
// qualification or regrading of an already-consumed frozen comparison.
namespace {
unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
double lower(unsigned k,unsigned n){const double z=1.6448536269514722,p=double(k)/n;
    return (p+z*z/(2*n)-z*std::sqrt(p*(1-p)/n+z*z/(4*n*n)))/(1+z*z/n);}
unsigned required(unsigned n){for(unsigned k=0;k<=n;++k)if(lower(k,n)>=.90)return k;return n+1;}
double chooseLog(unsigned n,unsigned k){return std::lgamma(double(n)+1)-std::lgamma(double(k)+1)-std::lgamma(double(n-k)+1);}
std::vector<double> binomial(unsigned n,double p){
    std::vector<double> out(n+1);for(unsigned k=0;k<=n;++k)out[k]=std::exp(chooseLog(n,k)+k*std::log(p)+(n-k)*std::log1p(-p));return out;
}
// For a continuous fixed score and exchangeable independent runs, the CDF
// content of the rank-r split set is Beta(r,n_cal+1-r). Integrating the fresh
// binomial evaluation count gives this beta-binomial law. No live law inferred.
std::vector<double> calibrated(unsigned n,unsigned a,unsigned b){
    std::vector<double> out(n+1);const double base=std::lgamma(double(a))+std::lgamma(double(b))-std::lgamma(double(a+b));
    for(unsigned k=0;k<=n;++k)out[k]=std::exp(chooseLog(n,k)+std::lgamma(double(k+a))+std::lgamma(double(n-k+b))-std::lgamma(double(n+a+b))-base);
    return out;
}
double mass(const std::vector<double>& distribution,unsigned first=0){double sum=0;for(size_t k=first;k<distribution.size();++k)sum+=distribution[k];return sum;}
void control(){
    const auto uniform=calibrated(20,1,1);for(double p:uniform)check(std::abs(p-1./21)<1e-13,"uniform beta-binomial oracle mismatch");
    const auto mixed=calibrated(100,2,3);double mean=0,second=0;
    for(size_t k=0;k<mixed.size();++k){mean+=k*mixed[k];second+=k*k*mixed[k];}
    check(std::abs(mass(mixed)-1)<1e-11,"beta-binomial mass changed");
    check(std::abs(mean-40)<1e-9,"beta-binomial mean changed");
    check(std::abs(second-mean*mean-100.*2*3*105/(25*6))<1e-8,"beta-binomial variance changed");
    const auto ordinary=binomial(20,.5);check(std::abs(mass(ordinary)-1)<1e-13,"binomial mass changed");
    check(required(200)==187,"unchanged 200-run Wilson screen changed");
    check(std::abs(mass(binomial(200,.95),187)-.870107837)<1e-7,"existing fixed-coverage power control changed");
}
}
int main(){try{
    control();
    for(unsigned n:{200U,512U,1000U,2000U})for(unsigned calibration:{256U,2048U}){
        const unsigned rank=(95*(calibration+1)+99)/100,k=required(n);
        const auto law=calibrated(n,rank,calibration+1-rank);const double power=mass(law,k),fixed=mass(binomial(n,.95),k);
        check(std::abs(mass(law)-1)<1e-9&&power>=0&&power<=1&&fixed>=0&&fixed<=1,"invalid design probability");
        std::cout<<std::setprecision(12)<<"{\"role\":\"analytic_calibration_power_not_new_trials\",\"calibration_samples\":"<<calibration
            <<",\"rank\":"<<rank<<",\"evaluation_runs\":"<<n<<",\"minimum_covered\":"<<k<<",\"fixed_true_coverage_0_95_pass_probability\":"<<fixed
            <<",\"split_rank_marginal_content\":"<<double(rank)/(calibration+1)<<",\"shared_calibration_pass_probability\":"<<power
            <<",\"hypothetical_nine_calibrated_gates_union_lower\":"<<std::max(0.,1-9*(1-power))
            <<",\"actual_failure_cause_proven\":false,\"exchangeable_continuous_score_assumed\":true,\"existing_failed_scores_changed\":false,\"control_authority\":false}\n";
    }
    std::cout<<"practical_calibration_power checks="<<checks<<" simulation_trials=0\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
