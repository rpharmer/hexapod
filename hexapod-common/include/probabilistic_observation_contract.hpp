#pragma once
#include <array>
#include <cmath>
#include <cstdint>

namespace probabilistic_observation {
enum class Health {Disabled,Unsupported,Waiting,Ready,Unavailable,Stale,DeadlineMiss,RestartRequired,BusUnavailable,Stopped};
inline const char* name(Health h){
    switch(h){
    case Health::Disabled:return "disabled";case Health::Unsupported:return "unsupported_profile";
    case Health::Waiting:return "initializing";case Health::Ready:return "ready";
    case Health::Unavailable:return "unavailable";case Health::Stale:return "stale";
    case Health::DeadlineMiss:return "deadline_miss";case Health::RestartRequired:return "restart_required";
    case Health::BusUnavailable:return "bus_unavailable";case Health::Stopped:return "stopped";
    }return "unavailable";
}
struct Snapshot {
    Health health{Health::Disabled};
    uint64_t epoch{},estimate_us{},completed_us{},sampled_us{},imu_us{},range_us{},flow_us{};
    bool height_available{},velocity_available{};
    bool tilt99_enabled{},tilt_available{};
    std::array<double,2> tilt_rp{};
    std::array<double,4> tilt_covariance{}; // row-major; nominal 99% contour, not certified coverage
    std::array<double,3> mean{}; // height, local-gravity-aligned initial-heading vx/vy
    std::array<double,9> covariance{}; // same order, row-major; approximate, NOT a hard bound
    uint64_t overflows{},deadline_misses{},rejected{},resets{};
    // Separate experimental semantics; never the point-profile certificate.
    bool completed_interval{},completed_at_query{};
    uint64_t query_us{},clock_domain{},input_revision{};
    uint64_t collection_allowance_us{},data_ready_us{},max_assimilated_end_us{};
};
inline bool finite(const Snapshot& s){
    if(s.collection_allowance_us){
        if(!s.completed_interval||s.collection_allowance_us!=20000)return false;
        if(!s.data_ready_us&&s.max_assimilated_end_us)return false;
        if(s.data_ready_us&&(s.query_us>uint64_t(INT64_MAX)-20000||s.data_ready_us!=s.query_us+20000||
           s.completed_us<s.data_ready_us||s.max_assimilated_end_us>s.query_us))return false;
        if((s.height_available||s.velocity_available||s.tilt_available)&&
           (!s.data_ready_us||s.max_assimilated_end_us!=s.query_us))return false;
    }else if(s.data_ready_us||s.max_assimilated_end_us)return false;
    if(s.completed_interval&&(s.height_available||s.velocity_available||s.tilt_available)&&
       (!s.completed_at_query||!s.clock_domain||s.estimate_us!=s.query_us))return false;
    if(s.tilt_available&&!s.tilt99_enabled)return false;
    if(s.tilt99_enabled){
        for(double v:s.tilt_rp)if(!std::isfinite(v))return false;
        for(double v:s.tilt_covariance)if(!std::isfinite(v))return false;
        const auto& p=s.tilt_covariance;
        if(p[0]<0||p[3]<0||p[1]!=p[2]||p[0]*p[3]-p[1]*p[2]<0)return false;
        if(s.tilt_available&&(p[0]<=0||p[0]*p[3]-p[1]*p[2]<=0))return false;
    }
    for(double v:s.mean)if(!std::isfinite(v))return false;
    for(double v:s.covariance)if(!std::isfinite(v))return false;
    const auto& c=s.covariance;
    for(size_t i=0;i<3;++i){if(c[i*3+i]<0)return false;
        for(size_t j=0;j<3;++j)if(c[i*3+j]!=c[j*3+i])return false;}
    // Scale-relative PSD check of the 3x3 marginal, without repairing it.
    double scale=0;for(double v:c)scale=std::fmax(scale,std::abs(v));
    if(scale==0)return true;
    auto a=c;for(auto& v:a)v/=scale;
    for(size_t i=0;i<3;++i)for(size_t j=i+1;j<3;++j)
        if(a[i*3+i]*a[j*3+j]-a[i*3+j]*a[j*3+i]<-1e-12)return false;
    return a[0]*(a[4]*a[8]-a[5]*a[7])-a[1]*(a[3]*a[8]-a[5]*a[6])+a[2]*(a[3]*a[7]-a[4]*a[6])>=-1e-12;
}
inline void refresh(Snapshot& s,uint64_t now){
    s.sampled_us=now;
    if(!s.height_available&&!s.velocity_available&&!s.tilt_available)return;
    const auto fresh=[&](uint64_t at,uint64_t age){return at&&at<=s.estimate_us&&s.estimate_us<=s.completed_us&&
        s.completed_us<=now&&now-at<=age;};
    const bool current=s.estimate_us&&now>=s.estimate_us&&now-s.estimate_us<=50000;
    const auto& c=s.covariance;
    const double major=.5*c[4]+.5*c[8]+std::hypot(.5*(c[4]-c[8]),c[5]);
    if(s.health!=Health::Ready||!finite(s)){
        s.height_available=s.velocity_available=s.tilt_available=false;s.health=Health::Unavailable;return;
    }
    const bool height_domain=s.mean[0]>=.05&&s.mean[0]<=.35&&std::hypot(s.mean[1],s.mean[2])<=.25&&c[0]<=std::pow(.04/1.959963984540054,2);
    s.height_available=s.height_available&&height_domain;
    s.velocity_available=s.velocity_available&&major<=.12*.12/5.99146454710798;
    s.height_available=s.height_available&&current&&fresh(s.imu_us,50000)&&fresh(s.range_us,150000);
    s.velocity_available=s.velocity_available&&s.height_available&&fresh(s.flow_us,50000);
    const auto& t=s.tilt_covariance;
    const double tilt_major=.5*(t[0]+t[3])+std::hypot(.5*(t[0]-t[3]),t[1]);
    s.tilt_available=s.tilt99_enabled&&s.tilt_available&&current&&fresh(s.imu_us,50000)&&
        tilt_major<=std::pow(5*std::acos(-1.)/180,2)/(-2*std::log1p(-.99));
    if(!s.height_available&&!s.velocity_available&&!s.tilt_available)s.health=height_domain?Health::Stale:Health::Unavailable;
}
} // namespace probabilistic_observation
