#pragma once
#include "relative_navigation_conditional_likelihood.hpp"
namespace test_local::relative_navigation::conditional_likelihood::gaussian_family {
// TEST ONLY: Loewner covariance/mean-ellipsoid bounds for ALL noise-mode
// histories at a fixed calibration node. These bound Gaussian PARAMETERS, not
// the realized random state. No Gaussian is fitted to the fault mixture.
// All-camera/all-fault auxiliary Gaussians give Pmin/Pmax, mmin/mmax and
// Delta = cumulative_NIS_min - cumulative_NIS_max. Gaussian conditioning and
// inverse covariance order imply, for every intermediate noise history:
// (m-(mmin+mmax)/2)(...)' <= Delta*(Pmax-Pmin)/4,
// (m-mmin)(...)' <= Delta*(P-Pmin).
// The second relation couples mean displacement to density volume. This is an
// analytic model bound audited in floating point, NOT a formal libm certificate.
using Interval=Pair;
inline double down(double x){return std::nextafter(x,-INFINITY);}
inline double up(double x){return std::nextafter(x,INFINITY);}
inline Noise inverse(const Noise& s){const double d=s[0][0]*s[1][1]-s[0][1]*s[1][0];return {{{s[1][1]/d,-s[0][1]/d},{-s[1][0]/d,s[0][0]/d}}};}
inline double padding(double a,double b){return 1e-12*(std::abs(a)+std::abs(b)+1e-20);}
inline double positiveDifference(double a,double b){return up(std::max(0.,a-b)+padding(a,b));}
template<class Cov,class Rows>Noise innovation(const Cov& p,const Rows& h,Noise r,size_t n){
    for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)r[a][b]+=h[a][i]*p[i][j]*h[b][j];
    return r;
}
// Minimum of r' S_max^-1 r over a 2-D residual rectangle. Checking each
// boundary's constrained minimizer is exact for this convex quadratic.
inline double minimumNis(const Noise& maximum,const std::array<Interval,2>& residual){
    if(residual[0][0]<=0&&residual[0][1]>=0&&residual[1][0]<=0&&residual[1][1]>=0)return 0;
    const auto a=inverse(maximum);double best=INFINITY;
    const auto evaluate=[&](double x,double y){return a[0][0]*x*x+(a[0][1]+a[1][0])*x*y+a[1][1]*y*y;};
    for(double x:residual[0]){const double y=std::clamp(-a[0][1]*x/a[1][1],residual[1][0],residual[1][1]);best=std::min(best,evaluate(x,y));}
    for(double y:residual[1]){const double x=std::clamp(-a[1][0]*y/a[0][0],residual[0][0],residual[0][1]);best=std::min(best,evaluate(x,y));}
    return std::max(0.,down(best)-1e-10*(1+std::abs(best)));
}
inline double ellipsoidMinimumNis(const Noise& covariance,const Noise& shape,const Pair& residual){
    // Lagrange dual: for EVERY lambda>0,
    // min_{d'B^-1 d<=1} (r-d)'S^-1(r-d)
    // >= lambda * (r'(B+lambda*S)^-1 r - 1).
    // Searching for a better lambda improves tightness, not validity. No primal
    // optimizer convergence or sampled ellipse boundary is assumed as proof.
    const double scale=std::max(1e-20,(shape[0][0]+shape[1][1])/(covariance[0][0]+covariance[1][1]));
    const auto dual=[&](double lambda)->double{Noise p=shape;for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)p[a][b]+=lambda*covariance[a][b];
        if(!positiveNoise(p))return -INFINITY;
        const auto inv=inverse(p);
        const double q=residual[0]*(inv[0][0]*residual[0]+inv[0][1]*residual[1])+residual[1]*(inv[1][0]*residual[0]+inv[1][1]*residual[1]);
        return lambda*(q-1);};
    double best=0,at=scale;
    for(int exponent=-24;exponent<=24;++exponent){const double lambda=std::ldexp(scale,exponent),value=dual(lambda);if(value>best){best=value;at=lambda;}}
    double lo=at/4,hi=at*4;
    for(unsigned i=0;i<48;++i){const double a=lo+(hi-lo)/3,b=hi-(hi-lo)/3,fa=dual(a),fb=dual(b);best=std::max({best,fa,fb});if(fa<fb)lo=a;else hi=b;}
    return std::max(0.,down(best)-1e-9*(1+std::abs(best)));
}
inline double coupledDensityPenalty(const Noise& minimum,const Noise& maximum,const Pair& residual,double nis_difference){
    const auto inv=inverse(minimum);const double trace=inv[0][0]*maximum[0][0]+inv[0][1]*maximum[1][0]+inv[1][0]*maximum[0][1]+inv[1][1]*maximum[1][1];
    const double ratio=(maximum[0][0]*maximum[1][1]-maximum[0][1]*maximum[1][0])/(minimum[0][0]*minimum[1][1]-minimum[0][1]*minimum[1][0]);
    const double largest=up(.5*(trace+std::sqrt(std::max(0.,trace*trace-4*ratio)))+1e-10*(1+trace));
    const double r2=residual[0]*(inv[0][0]*residual[0]+inv[0][1]*residual[1])+residual[1]*(inv[1][0]*residual[0]+inv[1][1]*residual[1]);
    if(largest<1||r2<0)return 0;
    // For a branch mean shift d from the all-camera mean,
    // d*d' <= DeltaNIS*(S-Smin). Whiten with Smin, let u=|d|/sqrt(DeltaNIS).
    // Then det(S)/det(Smin)>=1+u^2 and u<=sqrt(lambda_max-1).
    // Every interval below bounds log-determinant AND residual together.
    // Min over a COVERING partition, not a sampled optimizer value.
    const double end=std::sqrt(largest-1),radius=std::sqrt(std::max(0.,nis_difference)),r=std::sqrt(r2);double best=0;
    // Both partitions cover the ENTIRE feasible interval. Log spacing avoids
    // losing all resolution near zero when the covariance ceiling is broad.
    for(unsigned grid=0;grid<2;++grid){double lower=INFINITY;
    for(unsigned k=0;k<256;++k){const double lo=grid?std::expm1(std::log1p(end)*k/256):end*k/256;
        const double hi=k==255?end:(grid?std::expm1(std::log1p(end)*(k+1)/256):end*(k+1)/256);
        const double distance=std::max(0.,r-radius*hi),ceiling_penalty=std::log1p(lo*lo)+distance*distance/largest;
        // A second relaxation jointly optimizes covariance inflation. For
        // S >= A=I+d*d'/Delta, min_S logdet(S)+(r-d)'S^-1(r-d)
        // is logdet(A)+f((r-d)'A^-1(r-d)), f(t)=t for t<=1,
        // 1+log(t) otherwise. At fixed |d|, the smallest quadratic is attained
        // parallel to r (its dependence on cos(angle) is concave). Dropping
        // S<=Smax enlarges the feasible set, so still gives a LOWER penalty.
        const double separation=std::max({0.,r-radius*hi,radius*lo-r});
        const double t=separation*separation/(1+hi*hi),f=t<=1?t:1+std::log(t);
        lower=std::min(lower,std::max(ceiling_penalty,std::log1p(lo*lo)+f));}
    best=std::max(best,lower);}
    return std::max(0.,down(best)-1e-9*(1+std::abs(best)));
}
template<class Component,class Rows>
bool ellipsoidPeak(const Component& lo,const Component& hi,const Rows& h,const Pair& raw,const Pair& offset,const Noise& noise,
                   double nis_difference,double& log_peak){
    const size_t n=lo.mean.size();const auto smin=innovation(lo.covariance,h,noise,n),smax=innovation(hi.covariance,h,noise,n);
    if(!positiveNoise(smin)||!positiveNoise(smax)||!std::isfinite(nis_difference)||nis_difference<0)return false;
    std::array<Interval,2> residual{};Pair centre{},from_minimum{};Noise shape{};
    for(size_t a=0;a<2;++a){double mean=offset[a];for(size_t i=0;i<n;++i)mean+=h[a][i]*.5*(lo.mean[i]+hi.mean[i]);
        const double radius=.5*std::sqrt(nis_difference*positiveDifference(smax[a][a],smin[a][a]))+padding(raw[a],mean);
        residual[a]={down(raw[a]-mean-radius),up(raw[a]-mean+radius)};
        centre[a]=raw[a]-mean;
        from_minimum[a]=raw[a]-offset[a];for(size_t i=0;i<n;++i)from_minimum[a]-=h[a][i]*lo.mean[i];
    }
    for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)shape[a][b]=.25*nis_difference*(smax[a][b]-smin[a][b]);
    for(size_t a=0;a<2;++a)shape[a][a]+=1e-10*(1+nis_difference)*(smax[0][0]+smax[1][1]);
    if(!positiveNoise(shape))return false;
    const double det=smin[0][0]*smin[1][1]-smin[0][1]*smin[1][0];
    const double lower_nis=std::max({minimumNis(smax,residual),ellipsoidMinimumNis(smax,shape,centre),coupledDensityPenalty(smin,smax,from_minimum,nis_difference)});
    log_peak=-std::log(2*std::acos(-1.))-.5*(std::log(det)+lower_nis)+1e-9;
    return std::isfinite(log_peak);
}
} // namespace test_local::relative_navigation::conditional_likelihood::gaussian_family
