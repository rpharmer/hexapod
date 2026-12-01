#include "support/practical_probabilistic_tilt.hpp"
#include <iostream>

namespace p=practical_probabilistic;
static size_t checks=0;
static void check(bool condition){++checks;if(!condition)throw std::runtime_error("tilt development check failed");}
template<class F>static void rejects(F f){bool rejected=false;try{f();}catch(const std::exception&){rejected=true;}check(rejected);}
int main(){
    try{
        double worst_j=0,worst_cov=0;
        for(int ir=-2;ir<=2;++ir)for(int ip=-2;ip<=2;++ip)for(int it=0;it<5;++it){
            p::State s;s.time=1000000+it*12000;s.imu=1000000;s.have_imu=true;s.x[0]=.15;
            s.context={ir*.12,ip*.10,.7,.21,-.34,.9,0,0,9.80665};
            for(size_t i=0;i<9;++i){s.x[p::Bias+i]=.0003*double(int(i%3)-1);s.x[p::Held+i]=-.0002*double(int(i%2));}
            std::array<std::array<double,6>,p::N> l{};
            for(size_t i=0;i<p::N;++i)for(size_t k=0;k<6;++k)l[i][k]=.0007*std::sin(double((i+1)*(k+2))+.1*ir);
            for(size_t i=0;i<p::N;++i)for(size_t j=0;j<p::N;++j)for(size_t k=0;k<6;++k)s.p[i][j]+=l[i][k]*l[j][k];
            const auto analytic=p::tiltJacobian(s);std::array<p::Vector,2> numeric{};
            for(size_t k=0;k<p::N;++k){auto a=s,b=s;a.x[k]+=1e-6;b.x[k]-=1e-6;
                const auto aa=p::attitude(a),bb=p::attitude(b);
                for(size_t r=0;r<2;++r){numeric[r][k]=(aa[r]-bb[r])/2e-6;worst_j=std::max(worst_j,std::abs(numeric[r][k]-analytic[r][k]));}
            }
            const auto a=p::tiltRegion(s,.95),b=p::tiltRegion(s,.99);
            check(a.mean==b.mean&&a.covariance==b.covariance);
            check(a.probability==.95&&b.probability==.99&&!a.control_authority&&!b.uncertainty_qualified);
            check(std::abs(a.squared_mahalanobis_limit-5.99146454710798)<1e-13);
            check(b.major_radius_rad>a.major_radius_rad);
            check(std::abs(b.major_radius_rad/a.major_radius_rad-1.2398562713800667)<1e-13);
            check(std::abs(1-std::exp(-b.squared_mahalanobis_limit/2)-b.probability)<1e-15);
            for(size_t r=0;r<2;++r)for(size_t c=0;c<2;++c){double oracle=0;
                for(size_t i=0;i<p::N;++i)for(size_t j=0;j<p::N;++j)oracle+=numeric[r][i]*s.p[i][j]*numeric[c][j];
                worst_cov=std::max(worst_cov,std::abs(oracle-a.covariance[r][c]));
            }
            auto broken=s;broken.time=broken.imu+50001;rejects([&]{p::tiltRegion(broken,.99);});
            broken=s;broken.time=broken.imu-1;rejects([&]{p::tiltRegion(broken,.99);});
            broken=s;broken.context[0]=NAN;rejects([&]{p::tiltRegion(broken,.99);});
            broken=s;broken.p[0][0]=-1;rejects([&]{p::tiltRegion(broken,.99);});
            broken=s;broken.p={};rejects([&]{p::tiltRegion(broken,.99);});
            broken=s;broken.p[p::Bias][p::Bias]=1;rejects([&]{p::tiltRegion(broken,.99);});
            rejects([&]{p::tiltRegion(s,.975);});
        }
        check(worst_j<1e-9&&worst_cov<1e-13);
        std::cout<<checks<<" tilt publication development checks; no qualification or runtime selection\n";
        return 0;
    }catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}
