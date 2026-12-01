#pragma once
#include "practical_probabilistic_filter.hpp"

// Development-only alternative publication, NOT a new estimator or admission.
// Confidence is explicit. Do not substitute a 99% region into the frozen 95%
// candidate stream, or treat its confidence as experimentally qualified.
namespace practical_probabilistic {
struct TiltRegion {
    std::array<double,2> mean{};
    std::array<std::array<double,2>,2> covariance{};
    double probability{}, squared_mahalanobis_limit{}, major_radius_rad{};
    bool uncertainty_qualified{false},control_authority{false};
};
inline std::array<Vector,2> tiltJacobian(const State& s){
    const auto a=corrected(s,0),w=corrected(s,3);
    const double dt=double(s.time-s.imu)*1e-6;
    const double sr=std::sin(a[0]),cr=std::cos(a[0]),tp=std::tan(a[1]),cp=std::cos(a[1]);
    std::array<Vector,2> j{};
    for(auto base:{Bias,Held}){
        j[0][base]=-(1+dt*(cr*tp*w[1]-sr*tp*w[2]));
        j[0][base+1]=-dt*(sr*w[1]+cr*w[2])/(cp*cp);
        j[0][base+3]=-dt;j[0][base+4]=-dt*sr*tp;j[0][base+5]=-dt*cr*tp;
        j[1][base]=dt*(sr*w[1]+cr*w[2]);j[1][base+1]=-1;
        j[1][base+4]=-dt*cr;j[1][base+5]=dt*sr;
    }
    return j;
}
inline TiltRegion tiltRegion(const State& s,double probability){
    if(!std::isfinite(probability)||(probability!=.95&&probability!=.99))throw std::invalid_argument("explicit supported tilt region probability required");
    if(!s.have_imu||!s.imu||s.time<s.imu||s.time-s.imu>50000)throw std::invalid_argument("fresh acquired attitude required");
    for(double v:s.context)if(!std::isfinite(v))throw std::invalid_argument("nonfinite tilt context");
    finite(s);const auto a=attitude(s);const auto j=tiltJacobian(s);
    TiltRegion out;out.mean={a[0],a[1]};out.probability=probability;
    out.squared_mahalanobis_limit=-2*std::log1p(-probability);
    for(size_t i=0;i<2;++i)for(size_t k=0;k<=i;++k){
        for(size_t r=0;r<N;++r)for(size_t c=0;c<N;++c)out.covariance[i][k]+=j[i][r]*s.p[r][c]*j[k][c];
        out.covariance[k][i]=out.covariance[i][k];
    }
    const auto& p=out.covariance;
    const double major=.5*p[0][0]+.5*p[1][1]+std::hypot(.5*(p[0][0]-p[1][1]),p[0][1]);
    if(!std::isfinite(major)||major<=0||p[0][0]<=0||p[0][0]*p[1][1]-p[0][1]*p[0][1]<=0)throw std::runtime_error("invalid tilt covariance");
    out.major_radius_rad=std::sqrt(out.squared_mahalanobis_limit*major);
    if(out.major_radius_rad>5*std::acos(-1.)/180)throw std::runtime_error("tilt region exceeds unchanged useful radius");
    return out;
}
} // namespace practical_probabilistic
