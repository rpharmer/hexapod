#pragma once
#include "relative_navigation_covariance.hpp"
#include <array>
#include <limits>
#include <vector>

namespace test_local::relative_navigation::product_bounds {
// Test-local UNCONDITIONAL error model, not a posterior or a runtime safety
// envelope. z (two persistent gain primitives), w and eta are independent N(0,I):
// e = c'z + a'w + z'B*w + d'eta.
// Conditional on z: mean=c'z, variance=v0+2*cross'z+z'gram*z.
struct Marginal {
    double v0=0; // ||a||^2+||d||^2
    std::array<double,2> c{},cross{}; // c, B*a
    std::array<std::array<double,2>,2> gram{}; // B*B'
    long double variance()const{return static_cast<long double>(v0)+static_cast<long double>(c[0])*c[0]+
        static_cast<long double>(c[1])*c[1]+gram[0][0]+gram[1][1];}
    bool valid()const{
        if(!std::isfinite(v0)||v0<0||gram[0][0]<0||gram[1][1]<0||gram[0][1]!=gram[1][0])return false;
        std::array<std::array<double,3>,3> p{{{v0,cross[0],cross[1]},
            {cross[0],gram[0][0],gram[0][1]},{cross[1],gram[1][0],gram[1][1]}}};
        double scale=0;
        for(const auto& row:p)for(double x:row){if(!std::isfinite(x))return false;scale=std::max(scale,std::abs(x));}
        for(double x:c)if(!std::isfinite(x))return false;
        // Fail closed on a negative principal minor, including tiny invalid
        // models. Do not repair them using the shared PSD check's tolerance.
        const long double a=v0,b=gram[0][0],d=gram[1][1],x=cross[0],y=cross[1],z=gram[0][1];
        if(a*b-x*x<0||a*d-y*y<0||b*d-z*z<0||a*(b*d-z*z)-x*(x*d-y*z)+y*(x*z-b*y)<0)return false;
        if(scale)for(auto& row:p)for(double& x:row)x/=scale;
        return detail::covariancePsd(p,3)&&std::isfinite(variance());
    }
    bool gaussian()const{return gram[0][0]==0&&gram[1][1]==0&&gram[0][1]==0&&cross[0]==0&&cross[1]==0;}
};
inline long double normalTail(long double x){return .5L*std::erfc(x/std::sqrt(2.L));}
inline long double normalMass(long double lo,long double hi){
    if(lo>=0)return normalTail(lo)-normalTail(hi);
    if(hi<=0)return normalTail(-hi)-normalTail(-lo);
    return .5L*(std::erf(hi/std::sqrt(2.L))-std::erf(lo/std::sqrt(2.L)));
}
inline long double conditionalVariance(const Marginal& m,long double x,long double y){
    return m.v0+2*(m.cross[0]*x+m.cross[1]*y)+m.gram[0][0]*x*x+2*m.gram[0][1]*x*y+m.gram[1][1]*y*y;
}
// Exact analytic log MGF inside its finite domain. Used for an independent
// Chernoff certificate and to check against numerical conditional integration.
inline long double logMgf(const Marginal& m,long double t){
    if(!m.valid()||!std::isfinite(t))return std::numeric_limits<long double>::infinity();
    const long double tt=t*t,a=1-tt*m.gram[0][0],b=-tt*m.gram[0][1],d=1-tt*m.gram[1][1],det=a*d-b*b;
    if(a<=0||d<=0||det<=0)return std::numeric_limits<long double>::infinity();
    const long double q0=t*m.c[0]+tt*m.cross[0],q1=t*m.c[1]+tt*m.cross[1];
    return .5L*tt*m.v0-.5L*std::log(det)+.5L*(d*q0*q0-2*b*q0*q1+a*q1*q1)/det;
}
struct Chernoff {bool valid=false;double radius=0,t=0;};
inline Chernoff chernoff(const Marginal& m,double tail,int sign){
    if(!m.valid()||!std::isfinite(tail)||tail<=0||tail>=1||(sign!=1&&sign!=-1))return {};
    if(m.variance()==0)return {true,0,0};
    const long double risk=-std::log(static_cast<long double>(tail));
    const long double largest=.5L*(m.gram[0][0]+m.gram[1][1]+
        std::hypot(static_cast<long double>(m.gram[0][0])-m.gram[1][1],2.L*m.gram[0][1]));
    long double t;
    if(largest==0)t=std::sqrt(2*risk/m.variance());
    else {
        long double lo=0,hi=(1-1e-8L)/std::sqrt(largest);
        auto objective=[&](long double x){return (logMgf(m,sign*x)+risk)/x;};
        // Any finite-domain t gives a valid (possibly conservative) bound.
        // Optimization is deterministic; it uses no generated trial outcomes.
        constexpr long double ratio=.6180339887498948482L;
        long double x=hi-ratio*(hi-lo),y=lo+ratio*(hi-lo),fx=objective(x),fy=objective(y);
        for(unsigned i=0;i<100;++i){
            if(fx<fy){hi=y;y=x;fy=fx;x=hi-ratio*(hi-lo);fx=objective(x);}
            else {lo=x;x=y;fx=fy;y=lo+ratio*(hi-lo);fy=objective(y);}
        }
        t=fx<fy?x:y;
    }
    const long double radius=(logMgf(m,sign*t)+risk)/t;
    if(!std::isfinite(radius)||radius<0)return {};
    const double rounded=std::nextafter(static_cast<double>(radius),std::numeric_limits<double>::infinity());
    if(!std::isfinite(rounded)||!std::isfinite(static_cast<double>(t)))return {};
    return {true,rounded,static_cast<double>(t)};
}

class CellEnvelope {
    struct Cell {long double mass,positive_mean,negative_mean,sigma;};
    std::vector<Cell> cells_;
    bool valid_=false,gaussian_=false;
    long double variance_=0,outside_=0,roundoff_=0;
public:
    // Entire gain-plane exterior receives probability ONE. On each interior
    // rectangle use maximum mean and variance. Variance is a convex quadratic
    // (gram PSD), so its maximum is attained at a corner. This is an UPPER
    // envelope, not quadrature presumed accurate from agreement on two grids.
    explicit CellEnvelope(const Marginal& m,unsigned divisions=64){
        if(!m.valid()||divisions<8||divisions>256)return;
        gaussian_=m.gaussian();variance_=m.variance();
        if(gaussian_){valid_=true;return;}
        constexpr long double extent=8;
        const long double outside_axis=2*normalTail(extent);
        outside_=2*outside_axis-outside_axis*outside_axis;
        roundoff_=64*std::numeric_limits<long double>::epsilon()*divisions*divisions;
        const long double width=2*extent/divisions;
        for(unsigned i=0;i<divisions;++i)for(unsigned j=0;j<divisions;++j){
            const long double x0=-extent+i*width,x1=x0+width,y0=-extent+j*width,y1=y0+width;
            long double minimum=std::numeric_limits<long double>::infinity(),maximum=-minimum,maxvar=0;
            for(long double x:{x0,x1})for(long double y:{y0,y1}){
                const long double mean=m.c[0]*x+m.c[1]*y,v=conditionalVariance(m,x,y);
                if(!std::isfinite(v)||v<0)return;
                minimum=std::min(minimum,mean);maximum=std::max(maximum,mean);maxvar=std::max(maxvar,v);
            }
            cells_.push_back({normalMass(x0,x1)*normalMass(y0,y1),maximum,-minimum,std::sqrt(maxvar)});
        }
        valid_=true;
    }
    bool valid()const{return valid_;}
    long double exteriorRisk()const{return outside_+roundoff_;}
    long double tail(long double radius,int sign)const{
        if(!valid_||radius<0||(sign!=1&&sign!=-1))return 1;
        if(gaussian_)return variance_==0?0:normalTail(radius/std::sqrt(variance_));
        long double sum=outside_+roundoff_;
        for(const auto& cell:cells_){const long double mean=sign==1?cell.positive_mean:cell.negative_mean;
            // For radius below the largest mean, variance maximization alone
            // is NOT an upper tail bound. Use one, never the wrong monotonicity.
            const long double p=radius<=mean?1:(cell.sigma==0?0:normalTail((radius-mean)/cell.sigma));
            sum+=cell.mass*p;
        }
        return std::min(1.L,sum);
    }
};
struct Interval {
    bool valid=false;
    double lower=0,upper=0,lower_tail=1,upper_tail=1,per_tail_risk=0;
    double chernoff_lower=0,chernoff_upper=0;
};
inline Interval interval(const Marginal& m,double joint_risk=.05,unsigned dimensions=4,unsigned divisions=64){
    if(!std::isfinite(joint_risk)||joint_risk<=0||joint_risk>=1||dimensions==0||dimensions>4096)return {};
    const double risk=joint_risk/(2*dimensions);
    const auto negative=chernoff(m,risk,-1),positive=chernoff(m,risk,1);
    const CellEnvelope envelope(m,divisions);
    if(!negative.valid||!positive.valid||!envelope.valid()||envelope.exteriorRisk()>=risk)return {};
    auto radius=[&](int sign,double start){
        long double lo=0,hi=start;
        // This remains an explicit single model, not an equation-switching
        // recovery path. Start beyond the certificate until the cell envelope
        // also certifies the requested tail, then bisect that envelope.
        for(unsigned i=0;envelope.tail(hi,sign)>risk&&i<32;++i)hi=2*hi+std::sqrt(m.variance());
        if(envelope.tail(hi,sign)>risk)return std::numeric_limits<double>::infinity();
        for(unsigned i=0;i<48;++i){const long double mid=.5L*(lo+hi);if(envelope.tail(mid,sign)>risk)lo=mid;else hi=mid;}
        return m.variance()==0?0:std::nextafter(static_cast<double>(hi),std::numeric_limits<double>::infinity());
    };
    const double low=radius(-1,negative.radius),high=radius(1,positive.radius);
    if(!std::isfinite(low)||!std::isfinite(high))return {};
    const double lt=static_cast<double>(envelope.tail(low,-1)),ut=static_cast<double>(envelope.tail(high,1));
    if(lt>risk||ut>risk)return {};
    return {true,-low,high,lt,ut,risk,negative.radius,positive.radius};
}
} // namespace test_local::relative_navigation::product_bounds
