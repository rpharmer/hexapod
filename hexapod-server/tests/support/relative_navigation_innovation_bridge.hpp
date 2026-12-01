#pragma once
#include <array>
#include <cmath>
#include <cstddef>

namespace test_local::relative_navigation::conditional_likelihood {
// TEST ONLY. Four equal-cadence, rank-two original
// STANDARD NORMAL process-innovation blocks, in frame-major order. This is a
// prior-reversible proposal, not a Gaussian approximation of the posterior.
using InnovationBridgeBlock=std::array<double,8>;
using InnovationBridgeAuxiliary=std::array<double,4>;
inline std::array<std::array<double,4>,2> innovationBridgeBasis(){
    const double a=std::sqrt(6.),b=std::sqrt(30.);
    return {{{1/a,-2/a,1/a,0},{2/b,-1/b,-4/b,3/b}}};
}
inline InnovationBridgeAuxiliary innovationBridgeCoordinates(const InnovationBridgeBlock& input){
    InnovationBridgeAuxiliary result{};const auto basis=innovationBridgeBasis();
    for(size_t c=0;c<2;++c)for(size_t j=0;j<2;++j)for(size_t t=0;t<4;++t)
        result[2*c+j]+=basis[j][t]*input[2*t+c];
    return result;
}
inline bool proposeInnovationBridge(const InnovationBridgeBlock& before,const InnovationBridgeAuxiliary& auxiliary,
        InnovationBridgeBlock& after){
    for(double x:before)if(!std::isfinite(x))return false;
    for(double x:auxiliary)if(!std::isfinite(x))return false;
    const auto basis=innovationBridgeBasis();const auto old=innovationBridgeCoordinates(before);auto next=before;
    for(size_t c=0;c<2;++c)for(size_t j=0;j<2;++j)for(size_t t=0;t<4;++t)
        next[2*t+c]+=basis[j][t]*(auxiliary[2*c+j]-old[2*c+j]);
    for(double x:next)if(!std::isfinite(x))return false;
    after=next;return true;
}
} // namespace test_local::relative_navigation::conditional_likelihood
