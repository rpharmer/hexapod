#include "support/practical_multirate_height.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace m=practical_local::multirate;
namespace {
unsigned checks{};
void check(bool x,const char* reason){++checks;if(!x)throw std::runtime_error(reason);}
void near(double a,double b,double tol,const char* reason){check(std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=tol,reason);}
using Dense=std::vector<std::vector<double>>;
// Independent batch Gaussian conditioning of original initial state and held
// acceleration errors. No recursive updates or transition covariance from the
// candidate is used by this oracle.
m::State oracle(const std::vector<m::Event>& events,uint64_t now){
    m::Settings settings;std::vector<m::Event> acc,range;
    for(const auto& e:events)(e.kind==m::Kind::Acceleration?acc:range).push_back(e);
    const uint64_t first=acc.front().acquired_us;const size_t n=4+acc.size(),r=range.size();
    std::vector<double> variance(n);
    for(size_t i=0;i<4;++i)variance[i]=settings.initial_sd[i]*settings.initial_sd[i];
    for(size_t i=4;i<n;++i)variance[i]=settings.acceleration_sd*settings.acceleration_sd;
    struct Affine{m::Vector mean{};Dense a;};
    const auto at=[&](uint64_t time){
        Affine out;out.a=Dense(5,std::vector<double>(n));const double t=double(time-first)*1e-6;
        out.mean[0]=settings.initial_height_m+settings.initial_velocity_mps*t;out.mean[1]=settings.initial_velocity_mps;
        out.a[0][0]=1;out.a[0][1]=t;out.a[0][2]=-.5*t*t;out.a[1][1]=1;out.a[1][2]=-t;
        out.a[2][2]=out.a[3][3]=1;size_t held=0;
        for(size_t k=0;k<acc.size();++k){
            if(time<acc[k].acquired_us)break;held=k;
            const uint64_t end=k+1<acc.size()?std::min(time,acc[k+1].acquired_us):time;
            const double dt=double(end-acc[k].acquired_us)*1e-6,remaining=double(time-acc[k].acquired_us)*1e-6;
            const double hweight=dt*remaining-.5*dt*dt;
            out.mean[0]+=acc[k].value*hweight;out.mean[1]+=acc[k].value*dt;
            out.a[0][4+k]=-hweight;out.a[1][4+k]=-dt;
        }
        out.a[4][4+held]=1;return out;
    };
    Dense b(r,std::vector<double>(n));std::vector<double> residual(r);
    for(size_t k=0;k<r;++k){const auto a=at(range[k].acquired_us);for(size_t j=0;j<n;++j)b[k][j]=a.a[0][j]+a.a[3][j];residual[k]=range[k].value-a.mean[0];}
    const auto target=at(now);Dense cross(5,std::vector<double>(r)),system(r,std::vector<double>(r+6));
    for(size_t i=0;i<r;++i){
        for(size_t j=0;j<r;++j){for(size_t k=0;k<n;++k)system[i][j]+=b[i][k]*variance[k]*b[j][k];if(i==j)system[i][j]+=settings.range_sd*settings.range_sd;}
        system[i][r]=residual[i];
        for(size_t j=0;j<5;++j){for(size_t k=0;k<n;++k)cross[j][i]+=target.a[j][k]*variance[k]*b[i][k];system[i][r+1+j]=cross[j][i];}
    }
    for(size_t k=0;k<r;++k){
        const double pivot=system[k][k];check(pivot>0,"dense oracle singular");
        for(size_t j=k;j<r+6;++j)system[k][j]/=pivot;
        for(size_t i=0;i<r;++i)if(i!=k){const double f=system[i][k];for(size_t j=k;j<r+6;++j)system[i][j]-=f*system[k][j];}
    }
    m::State out;out.time_us=now;out.mean=target.mean;
    for(size_t i=0;i<5;++i){
        for(size_t k=0;k<r;++k)out.mean[i]+=cross[i][k]*system[k][r];
        for(size_t j=0;j<5;++j){
            for(size_t k=0;k<n;++k)out.covariance[i][j]+=target.a[i][k]*variance[k]*target.a[j][k];
            for(size_t k=0;k<r;++k)out.covariance[i][j]-=cross[i][k]*system[k][r+1+j];
        }
    }
    return out;
}
void algebra(){
    std::vector<m::Event> events;
    for(uint64_t k=0;k<5;++k)events.push_back({m::Kind::Acceleration,k+1,1,1000000+20000*k,.2*std::sin(double(k))});
    for(uint64_t k=0;k<5;++k)events.push_back({m::Kind::Range,k+1,1,1005000+20000*k,.17+.003*std::cos(double(k))});
    const auto expected=oracle(events,1095000);std::array<size_t,5> order{5,6,7,8,9};
    do{
        m::Estimator e;
        for(size_t k=0;k<5;++k)e.update(events[k],events[k].acquired_us+1000);
        for(size_t k:order)e.update(events[k],1095000);
        const auto out=e.snapshot(1095000);
        check(out.available,"delayed range replay unavailable");
        for(size_t i=0;i<5;++i){near(out.state.mean[i],expected.mean[i],1e-10,"mean differs from independent dense Gaussian oracle");
            for(size_t j=0;j<5;++j)near(out.state.covariance[i][j],expected.covariance[i][j],1e-11,"covariance differs from dense oracle or reused acceleration noise was split");}
    }while(std::next_permutation(order.begin(),order.end()));
}
void historicalAlgebra(){
    m::Estimator estimator;std::vector<m::Event> all;
    for(uint64_t k=0;k<=30;++k){
        const uint64_t time=6000000+k*10000;
        const m::Event imu{m::Kind::Acceleration,k+1,1,time,.12*std::sin(double(k)*.1)};
        all.push_back(imu);estimator.update(imu,time+1000);
        if(k%10==0){const m::Event range{m::Kind::Range,k/10+1,1,time,.17+.001*std::cos(double(k)*.1)};
            all.push_back(range);estimator.update(range,time+1000);}
        if(k==21)check(!estimator.history(6195000,time+1000).available,"third correction retroactively admitted pre-recovery history");
    }
    for(uint64_t time=6205000;time<6300000;time+=5000){
        std::vector<m::Event> past;for(const auto& event:all)if(event.acquired_us<=time)past.push_back(event);
        const auto expected=oracle(past,time);const auto actual=estimator.history(time,6301000);
        check(actual.available,"retained causal history unavailable");
        for(size_t i=0;i<5;++i){near(actual.state.mean[i],expected.mean[i],1e-10,"history differs from past-only Gaussian oracle");
            for(size_t k=0;k<5;++k)near(actual.state.covariance[i][k],expected.covariance[i][k],1e-11,"history covariance contains future evidence");}
        check(actual.state.imu_time_us<=time&&actual.state.range_time_us<=time,"future evidence timestamp in history");
    }
}
void lifecycle(){
    {
        m::Estimator clocks;const m::Event first{m::Kind::Acceleration,1,1,1000000,0};
        clocks.update(first,1000000);clocks.update(first,1010000);
        const auto reversed=clocks.update({m::Kind::Acceleration,2,1,1005000,0},1006000);
        check(!reversed.available&&std::string_view(reversed.reason)=="time_or_epoch_reversed",
              "duplicate receipt allowed a later host clock reversal");
    }
    m::Estimator e;uint64_t range_sequence=0;bool saw_old_range=false;
    for(uint64_t k=0;k<=1000;++k){
        const uint64_t time=2000000+k*10000;
        auto out=e.update({m::Kind::Acceleration,k+1,1,time,0},time+1000);
        if(k%10==0)out=e.update({m::Kind::Range,++range_sequence,1,time,.17},time+1000);
        check(out.retained<=16&&out.replayed<=16,"multi-rate history unbounded");
        check(m::positive(out.state.covariance)&&!out.control_authority&&!out.uncertainty_qualified,"invalid covariance or authority");
        if(k>=30){
            const auto between=e.snapshot(time+9000);check(between.available,"100 Hz / 10 Hz profile loses availability");
            if(between.range_age_us>50000){saw_old_range=true;check(between.imu_age_us==9000,"range age was substituted for prediction freshness");}
            near(between.state.mean[0],.17,1e-12,"stationary prediction moved");
        }
    }
    check(saw_old_range,"multi-rate test never exceeded old all-input 50ms policy");
    const auto before=e.snapshot(12001000);
    const auto duplicate=e.update({m::Kind::Range,range_sequence,1,12000000,.17},12001000);
    near(duplicate.state.covariance[0][0],before.state.covariance[0][0],0,"duplicate range double-counted evidence");
    check(!e.update({m::Kind::Range,range_sequence,1,12000000,.18},12001000).available,"mutated range ID accepted");
    for(uint64_t k=1001;k<=1030;++k){
        const uint64_t time=2000000+k*10000;
        auto out=e.update({m::Kind::Acceleration,k+1,1,time,0},time+1000);
        if(k%10==0){out=e.update({m::Kind::Range,++range_sequence,1,time,.17},time+1000);
            check(out.available==(k==1030),"fault recovered without three distinct range corrections");}
    }
    const auto stale=e.snapshot(12400000);check(!stale.available,"stale IMU retained availability");
    auto resumed=e.update({m::Kind::Acceleration,1032,1,12500000,0},12501000);
    check(!resumed.available,"silent IMU gap retained old range recovery");
    check(!e.update({m::Kind::Range,200,0,12500000,.17},12501000).available,"old epoch accepted");
    check(!e.update({m::Kind::Acceleration,2000,1,12502000,std::numeric_limits<double>::quiet_NaN()},12503000).available,"NaN accepted");
    const auto valid_before=e.snapshot(12503000);
    const auto invalid_range=e.update({m::Kind::Range,999,1,12503000,.5},12503000);
    check(!invalid_range.available,"out-of-envelope range correction accepted");
    for(size_t k=0;k<5;++k)near(valid_before.state.mean[k],invalid_range.state.mean[k],0,"invalid correction mutated dynamic state");
    auto invalid_model=m::Settings{};invalid_model.range_sd=0;m::Estimator broken(invalid_model);
    check(!broken.update({m::Kind::Range,1,1,1000000,.17},1000000).available,"invalid noise model accepted");
    m::Estimator missing_range;
    for(uint64_t k=0;k<=40;++k){
        const uint64_t time=3000000+k*10000;
        missing_range.update({m::Kind::Acceleration,k+1,1,time,0},time);
        if(k<=20&&k%10==0)missing_range.update({m::Kind::Range,k/10+1,1,time,.17},time);
    }
    check(!missing_range.snapshot(3400000).available,"old range was relabelled as fresh by fast IMU");
    for(uint64_t k=0;k<=30;++k){
        const uint64_t time=4000000+k*10000;
        auto out=missing_range.update({m::Kind::Acceleration,k+1,2,time,0},time);
        if(k%10==0){out=missing_range.update({m::Kind::Range,k/10+1,2,time,.17},time);
            check(out.available==(k>=20),"new source epoch retained old warmup or failed to reset IDs");}
    }
    check(!missing_range.update({m::Kind::Range,999,1,4300000,.17},4300000).available,"old nonzero source epoch returned");
    m::Estimator capacity;
    for(uint64_t k=0;k<30;++k)capacity.update({m::Kind::Acceleration,k+1,1,5000000+k*1000,0},5000000+k*1000);
    const auto prior=capacity.snapshot(5029000);
    const auto retired=capacity.update({m::Kind::Range,1,1,5005000,.17},5029000);
    check(!retired.available&&std::string_view(retired.reason)=="history_unavailable","retired history was silently approximated");
    near(retired.state.mean[0],prior.state.mean[0],0,"retired insertion changed mean");
    near(retired.state.covariance[0][0],prior.state.covariance[0][0],0,"retired insertion changed covariance");
}
}
int main(){try{algebra();historicalAlgebra();lifecycle();
    std::cout<<"{\"role\":\"multirate_height_algebra_and_lifecycle\",\"checks\":"<<checks
             <<",\"late_range_permutations\":120,\"fixed_estimator_storage_bytes\":"<<sizeof(m::Estimator)
             <<",\"software_admission_passed\":false,\"control_authority\":false}\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
