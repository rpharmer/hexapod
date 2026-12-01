#include "support/relative_navigation_innovation_bridge.hpp"
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <limits>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace {
size_t checks{};void require(bool value,const char* reason){++checks;if(!value)throw std::runtime_error(reason);}
template<size_t N> double square(const std::array<double,N>& x){double sum=0;for(double v:x)sum+=v*v;return sum;}
double likelihood(const cl::InnovationBridgeBlock& x){
    double a=0,b=0;for(size_t i=0;i<8;++i){a+=std::sin(.3*double(i+1))*x[i];b+=std::cos(x[i])/(i+1);}
    return -.5*std::pow(a+.4*std::sin(b)-.3,2)-.2*std::pow(b-.1,2);
}
}
int main(){try{
    const auto basis=cl::innovationBridgeBasis();double p[8][8]{};
    for(size_t i=0;i<2;++i){double sum=0,moment=0;
        for(size_t t=0;t<4;++t){sum+=basis[i][t];moment+=(4-t)*basis[i][t];}
        require(std::abs(sum)<1e-14&&std::abs(moment)<1e-14,"bridge fails endpoint/time-moment constraints");
        for(size_t j=0;j<2;++j){double dot=0;for(size_t t=0;t<4;++t)dot+=basis[i][t]*basis[j][t];
            require(std::abs(dot-double(i==j))<1e-14,"bridge basis not orthonormal");}
    }
    for(size_t c=0;c<2;++c)for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)
        for(size_t k=0;k<2;++k)p[2*i+c][2*j+c]+=basis[k][i]*basis[k][j];
    double wrong_jitter_covariance_error=0;
    for(size_t i=0;i<8;++i)for(size_t j=0;j<8;++j){double p2=0,covariance=0;
        for(size_t k=0;k<8;++k){p2+=p[i][k]*p[k][j];covariance+=(double(i==k)-p[i][k])*(double(j==k)-p[j][k]);}
        covariance+=p[i][j];
        require(std::abs(p2-p[i][j])<1e-14,"bridge projection is not idempotent");
        require(std::abs(covariance-double(i==j))<1e-14,"bridge changes original standard Gaussian prior covariance");
        wrong_jitter_covariance_error=std::max(wrong_jitter_covariance_error,std::abs(p[i][j]));
    }
    require(wrong_jitter_covariance_error>.1,"wrong additive-jitter proposal must be detected as changing prior covariance");
    double worst_balance=0,worst_moment=0;
    for(size_t n=0;n<1024;++n){cl::InnovationBridgeBlock old{},next{};cl::InnovationBridgeAuxiliary z{};
        for(size_t i=0;i<8;++i)old[i]=2*std::sin(.17*double(1+n)*(i+1));
        for(size_t i=0;i<4;++i)z[i]=1.7*std::cos(.13*double(2+n)*(i+1));
        require(cl::proposeInnovationBridge(old,z,next),"finite bridge proposal rejected");
        const auto a=cl::innovationBridgeCoordinates(old),b=cl::innovationBridgeCoordinates(next);
        for(size_t i=0;i<4;++i)require(std::abs(b[i]-z[i])<1e-13,"bridge failed to refresh internal Gaussian coordinate");
        for(size_t c=0;c<2;++c){double endpoint=0,moment=0;
            for(size_t t=0;t<4;++t){const double d=next[2*t+c]-old[2*t+c];endpoint+=d;moment+=(4-t)*d;}
            worst_moment=std::max(worst_moment,std::max(std::abs(endpoint),std::abs(moment)));
            require(std::abs(endpoint)<1e-13&&std::abs(moment)<1e-13,"bridge drifted conserved process moments");
        }
        // Independent conditional-Gaussian proposal densities. Only the four
        // orthogonal bridge coefficients are refreshed; complements cancel.
        const double lo=likelihood(old),ln=likelihood(next);
        const double forward=-.5*square(old)-.5*square(b)+lo+std::min(0.,ln-lo);
        const double reverse=-.5*square(next)-.5*square(a)+ln+std::min(0.,lo-ln);
        worst_balance=std::max(worst_balance,std::abs(forward-reverse));
        require(std::abs(forward-reverse)<1e-12,"bridge likelihood-only MH violates original nonlinear target balance");
    }
    cl::InnovationBridgeBlock old{},sentinel{};sentinel.fill(771);cl::InnovationBridgeAuxiliary z{};old[2]=NAN;
    require(!cl::proposeInnovationBridge(old,z,sentinel)&&sentinel[0]==771,"invalid bridge input not transactional");
    old.fill(0);z[1]=std::numeric_limits<double>::infinity();
    require(!cl::proposeInnovationBridge(old,z,sentinel)&&sentinel[0]==771,"invalid bridge auxiliary not transactional");
    std::cout<<"{\"passed\":true,\"checks\":"<<checks<<",\"gaussian_prior_covariance_unchanged\":true,\"nonlinear_detailed_balance_pairs\":1024,\"maximum_balance_error\":"<<worst_balance
        <<",\"maximum_moment_error\":"<<worst_moment<<",\"sampler_connected\":false,\"production_connected\":false}\n";return 0;
}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}
