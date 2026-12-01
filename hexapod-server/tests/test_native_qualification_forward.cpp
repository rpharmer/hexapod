#include "support/native_qualification_forward.hpp"
#include <iostream>
namespace f=native_qualification;
int main(){try{unsigned checks=0;const auto check=[&](bool ok){++checks;if(!ok)throw std::runtime_error("independent forward property failed");};
    for(bool expanded:{false,true})for(uint64_t seed=1;seed<=100;++seed){f::Scenario s(seed,seed%2,seed%3==0,expanded);const auto lim=s.limits();
        for(unsigned k=0;k<50;++k){const double t=double(k)*.12,dt=1e-5;const auto x=s.truth(t),before=s.truth(t-dt),after=s.truth(t+dt);
            check(std::abs((after.height-before.height)/(2*dt)-x.velocity[2])<1e-9);
            for(unsigned i=0;i<3;++i){check(std::abs((after.velocity[i]-before.velocity[i])/(2*dt)-x.acceleration[i])<1e-9);
                for(unsigned j=0;j<3;++j){double product=0;for(unsigned a=0;a<3;++a)product+=x.rotation[a][i]*x.rotation[a][j];check(std::abs(product-(i==j))<1e-12);}}
            const auto force_before=s.specificForce(t-dt),force_after=s.specificForce(t+dt);
            const auto alpha_estimate=f::scale(f::add(after.omega,f::scale(before.omega,-1)),1/(2*dt));
            check(f::length(f::add(alpha_estimate,f::scale(x.alpha,-1)))<1e-8);
            const auto rdot=f::scale(f::add(f::rotate(after.rotation,{.3,.4,.5}),f::scale(f::rotate(before.rotation,{.3,.4,.5}),-1)),1/(2*dt));
            check(f::length(f::add(rdot,f::scale(f::rotate(x.rotation,f::cross(x.omega,{.3,.4,.5})),-1)))<1e-8);
            check(f::length(f::scale(f::add(force_after,f::scale(force_before,-1)),1/(2*dt)))<=lim.force_rate+1e-8);
            check(std::abs((s.range(t+dt)-s.range(t-dt))/(2*dt))<=lim.range_rate+1e-8);
        }
        const auto flow=s.flowIntegral(2),fine=s.flowIntegral(2,.02,4096);for(unsigned k=0;k<2;++k)check(std::abs(flow[k]-fine[k])<=lim.integration_error_rad);
        f::Scenario same(seed,seed%2,seed%3==0,expanded);check(s.flowIntegral(2)==same.flowIntegral(2));
    }
    f::Scenario still(1);still.angle_amplitude=still.height_amplitude=still.vx_amplitude=still.vy_amplitude=0;
    check(still.range(0)==.189);check(f::length(still.specificForce(0))==9.80665);check(still.flowIntegral(0)==std::array<double,2>{0,0});
    still.vx_amplitude=.05;still.vx_frequency=0;const auto rate=still.imageRate(0);check(std::abs(rate[0]-.05*std::cos(still.vx_phase)/.214)<1e-12);
    std::cout<<"native_forward checks="<<checks<<" independent_inverse_math=true qualification_trials=0\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
