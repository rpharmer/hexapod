#include "support/practical_joint_estimator.hpp"
#include <iostream>
#include <random>
#include <stdexcept>
#include <vector>

namespace j=practical_local::joint;
namespace {
unsigned checks{};
void check(bool condition,const char* reason){++checks;if(!condition)throw std::runtime_error(reason);}
double lower(unsigned covered){
    constexpr double n=200,z=1.6448536269514722;const double p=covered/n;
    return (p+z*z/(2*n)-z*std::sqrt(p*(1-p)/n+z*z/(4*n*n)))/(1+z*z/n);
}
j::Bundle sample(uint64_t k){
    j::Bundle b;b.sequence=k+1;b.exposure_end_us=1000000+(k+1)*20000;b.segments[0].duration_us=20000;
    b.mean[j::Range]=.26;b.mean[j::SonarZ]=b.mean[j::CameraZ]=.1;
    b.mean[j::ScaleX]=b.mean[j::ScaleY]=1;
    const j::InputVector sd{.005,.005,.005,.008,.01,.01,.01,.01,.02,.02,.005,.005,.001,.001,.001,.001,.001,.001};
    for(size_t i=0;i<j::kInputs;++i)b.covariance[i][i]=sd[i]*sd[i];
    return b;
}
bool run(unsigned regime){
    std::vector<double> he,ve;double hs=0,vs=0;unsigned hc=0,vc=0,available=0,continuous=0,total=0;
    for(unsigned trial=0;trial<200;++trial){
        std::mt19937_64 rng(1509949440ULL+regime*10000+trial);std::normal_distribution<double> normal;
        const double persistent=normal(rng);j::Estimator estimator({.0036,.01,.01});
        j::Estimate out;
        for(uint64_t k=0;k<120;++k){
            auto b=sample(k);
            if(regime<2)b.mean[j::Range]+=.007071067811865476*(regime==0?normal(rng):persistent);
            else b.mean[j::FlowX]=.05/.26;
            const uint64_t host=b.exposure_end_us+1000;
            out=estimator.update(b,host,b.exposure_end_us-20000);
            check(std::isfinite(out.mean[0])&&std::isfinite(out.mean[1]),"nonfinite noise challenge output");
            check(!out.control_authority&&!out.uncertainty_qualified,"noise challenge granted authority");
            if(k>=3){
                const double dh=out.mean[0]-.16,dv=std::hypot(out.mean[1],out.mean[2]);
                he.push_back(std::abs(dh));ve.push_back(dv);hs+=dh*dh;vs+=dv*dv;
                for(uint64_t delay=2500;delay<20000;delay+=5000){
                    ++total;if(estimator.snapshot(host+delay).available)++available;++continuous;
                }
            }
        }
        if(out.available&&std::abs(out.mean[0]-.16)<=1.959963984540054*std::sqrt(out.covariance[0][0]))++hc;
        const double dx=out.mean[1],dy=out.mean[2],a=out.covariance[1][1],c=out.covariance[1][2],d=out.covariance[2][2];
        if(out.available&&(d*dx*dx-2*c*dx*dy+a*dy*dy)/(a*d-c*c)<=5.991464547107979)++vc;
    }
    std::sort(he.begin(),he.end());std::sort(ve.begin(),ve.end());const auto p95=size_t(std::ceil(.95*he.size()))-1;
    const double hr=std::sqrt(hs/he.size()),vr=std::sqrt(vs/ve.size()),availability=double(available)/total;
    const bool gates=hr<=.01&&he[p95]<=.02&&vr<=.03&&ve[p95]<=.06&&lower(hc)>=.90&&lower(vc)>=.90&&availability>=.95;
    std::cout<<"{\"role\":\"joint_noise_development_challenge\",\"regime\":"<<regime
             <<",\"trials\":200,\"height_rmse_m\":"<<hr<<",\"height_p95_m\":"<<he[p95]
             <<",\"velocity_rmse_m_s\":"<<vr<<",\"velocity_p95_m_s\":"<<ve[p95]
             <<",\"height_coverage_lower\":"<<lower(hc)<<",\"velocity_coverage_lower\":"<<lower(vc)
             <<",\"continuous_availability\":"<<availability<<",\"continuous_snapshots\":"<<continuous
             <<",\"physical_gates_passed\":"<<(gates?"true":"false")
             <<",\"software_admission_passed\":false,\"control_authority\":false}"<<std::endl;
    // A persistent unobserved bias must remain a failure, not be relabelled as
    // detected motion or a qualified interval. Other cases are scored honestly.
    if(regime==2)check(!gates&&vr>.03,"flow bias negative control no longer represents an undetected bias");
    return gates;
}
}
int main(){
    try{const bool white=run(0),persistent=run(1);run(2);
        std::cout<<"{\"test_contracts_passed\":true,\"twice_variance_cases_passed\":"<<(white&&persistent?"true":"false")
                 <<",\"unmodelled_flow_bias_qualified\":false,\"software_admission_passed\":false,\"checks\":"<<checks<<"}\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
