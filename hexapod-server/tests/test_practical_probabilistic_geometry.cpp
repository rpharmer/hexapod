#include "support/practical_probabilistic_filter.hpp"
#include <iostream>
#include <limits>

namespace p=practical_probabilistic;
static size_t checks=0;
static void check(bool value,const char* message){++checks;if(!value)throw std::runtime_error(message);}
template<class F>static void rejects(F f,const char* message){bool bad=false;try{f();}catch(const std::exception&){bad=true;}check(bad,message);}
static double derivative(const p::State& s,const p::Model& m,size_t k){auto a=s,b=s;a.x[k]+=1e-6;b.x[k]-=1e-6;return (p::range_prediction(a,m)-p::range_prediction(b,m))/2e-6;}
int main(){
    try{
        p::Model m;p::Filter filter(1000000,m);auto s=filter.snapshot(1000000);
        s.have_imu=true;s.imu=s.time;s.context[8]=m.gravity;s.x[0]=.14;
        // Independent closed-form range and derivatives: z row of RzRyRx.
        // No reference generator or estimator rotation helper constructs them.
        for(int i=-4;i<=4;++i)for(int j=-4;j<=4;++j){
            const double r=i*.05,t=j*.05,cr=std::cos(r),sr=std::sin(r),cp=std::cos(t),sp=std::sin(t);
            s.context[0]=r;s.context[1]=t;s.context[2]=.1*i;
            const double u=-sp*m.sonar[0]+cp*sr*m.sonar[1]+cp*cr*m.sonar[2];
            const double c=-cp*cr,n=s.x[0]+u;
            const double ur=cp*cr*m.sonar[1]-cp*sr*m.sonar[2],up=-cp*m.sonar[0]-sp*sr*m.sonar[1]-sp*cr*m.sonar[2];
            const double dr=-(ur*c-n*cp*sr)/(c*c),dp=-(up*c-n*sp*cr)/(c*c);
            check(std::abs(p::range_prediction(s,m)+n/c)<1e-13,"independent range geometry");
            check(std::abs(derivative(s,m,0)+1/c)<1e-9,"height range Jacobian");
            check(std::abs(derivative(s,m,p::RangeBias)-1)<1e-9,"range-bias Jacobian");
            for(size_t group:{p::Bias,p::Held}){
                check(std::abs(derivative(s,m,group)+dr)<1e-9,"roll shared-error Jacobian");
                check(std::abs(derivative(s,m,group+1)+dp)<1e-9,"pitch shared-error Jacobian");
                check(std::abs(derivative(s,m,group+2))<1e-9,"range yaw invariance");
            }
        }
        s.context[0]=s.context[1]=s.context[2]=0;s.x[4]=.12;s.x[5]=-.04;
        const double dt=.005,depth=s.x[0]+m.camera[2];
        const auto next=p::transition(s,dt,m);
        check(std::abs(next[2]-s.x[2]-.12*dt)<1e-13,"constant X integration");
        check(std::abs(next[3]-s.x[3]+.04*dt)<1e-13,"constant Y integration");
        check(std::abs(next[p::Flow]-.12*dt/depth)<1e-13,"angular integral X units/sign");
        check(std::abs(next[p::Flow+1]-.04*dt/depth)<1e-13,"angular integral Y units/sign");
        for(size_t axis=0;axis<2;++axis){
            auto a=s,b=s;a.x[4+axis]+=1e-6;b.x[4+axis]-=1e-6;
            const auto x=p::transition(a,dt,m),y=p::transition(b,dt,m);
            const double expected=(axis?-1:1)*dt/depth;
            check(std::abs((x[p::Flow+axis]-y[p::Flow+axis])/2e-6-expected)<1e-9,"flow velocity Jacobian");
        }
        auto stationary=s;stationary.x[4]=stationary.x[5]=0;
        auto pitch_a=stationary,pitch_b=stationary;pitch_a.x[p::Bias+4]+=1e-6;pitch_b.x[p::Bias+4]-=1e-6;
        const auto pa=p::transition(pitch_a,dt,m),pb=p::transition(pitch_b,dt,m);
        check(std::abs((pa[p::Flow]-pb[p::Flow])/2e-6+dt*(m.camera[2]/depth-1))<1e-9,"gyro lever/spin shared sign");
        auto bad=s;bad.p[0][4]=bad.p[4][0]=1;
        rejects([&]{p::finite(bad);},"positive diagonals cannot hide indefinite covariance");
        bad=s;bad.p[2][0]=bad.p[0][2]=1e-20;
        rejects([&]{p::finite(bad);},"zero-variance correlated row rejected");
        bad=s;bad.p[0][0]=std::numeric_limits<double>::quiet_NaN();
        rejects([&]{p::finite(bad);},"nonfinite covariance rejected");
        auto valid=s;p::finite(valid);check(valid.p==s.p,"PSD validation never repairs covariance");
        // An entirely tiny matrix still gets a relative, not absolute, check.
        auto scaled=s;scaled.p={};scaled.p[0][0]=1e-24;scaled.p[4][4]=1e-18;scaled.p[0][4]=scaled.p[4][0]=2e-21;
        rejects([&]{p::finite(scaled);},"tiny-unit indefinite covariance rejected");
        scaled.p[0][4]=scaled.p[4][0]=.5e-21;p::finite(scaled);check(true,"tiny-unit PSD covariance accepted");
        std::cout<<checks<<" independent geometry/Jacobian/covariance checks; no qualification\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
