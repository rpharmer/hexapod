#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>
#include "observation/practical_v1/relative_navigation_covariance.hpp"

// DEVELOPMENT ONLY. No RobotState, hardware, worker registration or authority.
namespace practical_probabilistic {
constexpr size_t N=27;
using Vector=std::array<double,N>;
using Matrix=std::array<Vector,N>;
using V3=std::array<double,3>;
using M3=std::array<V3,3>;
// h,vz,x,y,vx,vy; persistent context error (RPY,gyro,force); range bias;
// held packet context error (same order); two accumulated angular flow states.
constexpr size_t Bias=6,RangeBias=15,Held=16,Flow=25;
struct Model {
    // Continuous acceleration process-noise density [m/s^(3/2)], not a new
    // independent acceleration measurement at each arbitrary integration split.
    double gravity{9.80665},range_sd{.007071067811865476},range_bias_sd{.0017},flow_sd{.000015},accel_process_density{.03};
    V3 camera{.035,.01,.04},sonar{.02,-.01,.015};
    std::array<double,9> persistent_sd{.001,.001,.001,.0005,.0005,.0005,.01,.01,.01};
    std::array<std::array<double,9>,9> white{};
};
enum class Kind:uint8_t {Imu,Range,Flow};
struct Event {
    Kind kind{};uint64_t sequence{},start{},end{},delivered{};
    std::array<double,9> values{};
    bool operator==(const Event&)const=default;
};
struct State {
    Vector x{};Matrix p{};std::array<double,9> context{};
    uint64_t time{},imu{},range{},flow{},flow_start{};
    bool have_imu{};
};
inline V3 cross(V3 a,V3 b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
inline M3 rotation(V3 q){
    const auto r=q[0],p=q[1],y=q[2];const auto cr=std::cos(r),sr=std::sin(r),cp=std::cos(p),sp=std::sin(p),cy=std::cos(y),sy=std::sin(y);
    return {{{cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr},{sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr},{-sp,cp*sr,cp*cr}}};
}
inline V3 multiply(M3 a,V3 v){V3 out{};for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)out[i]+=a[i][j]*v[j];return out;}
inline V3 corrected(const State& s,size_t offset){V3 out{};for(size_t i=0;i<3;++i)out[i]=s.context[offset+i]-s.x[Bias+offset+i]-s.x[Held+offset+i];return out;}
inline V3 attitude(const State& s,double extra=0){
    auto a=corrected(s,0);const auto w=corrected(s,3);
    const double dt=double(s.time-s.imu)*1e-6+extra;
    if(std::abs(a[1])>.5)throw std::runtime_error("attitude domain");
    const double dr=w[0]+std::sin(a[0])*std::tan(a[1])*w[1]+std::cos(a[0])*std::tan(a[1])*w[2];
    const double dp=std::cos(a[0])*w[1]-std::sin(a[0])*w[2];
    const double dy=(std::sin(a[0])*w[1]+std::cos(a[0])*w[2])/std::cos(a[1]);
    return {a[0]+dt*dr,a[1]+dt*dp,a[2]+dt*dy};
}
inline void finite(const State& s){
    for(double v:s.x)if(!std::isfinite(v))throw std::runtime_error("nonfinite state");
    for(size_t i=0;i<N;++i){
        if(s.p[i][i]<0)throw std::runtime_error("negative covariance");
        for(size_t j=0;j<N;++j)if(!std::isfinite(s.p[i][j])||s.p[i][j]!=s.p[j][i])throw std::runtime_error("invalid covariance");
    }
    // Positive diagonals alone do not establish a covariance. Use the frozen
    // pivoted PSD validator on scratch storage scaled by the largest diagonal
    // in the declared SI coordinates. Its 1e-12 tolerance is relative to this
    // matrix scale, not an absolute variance floor. Do NOT normalize each row
    // to unit correlation: nearly deterministic, rank-deficient subspaces can
    // amplify ordinary Joseph/finite-difference roundoff by many orders.
    // No committed element is clipped, ridged, or otherwise repaired.
    Matrix scaled{};double scale=0;
    for(size_t i=0;i<N;++i)scale=std::max(scale,s.p[i][i]);
    for(size_t i=0;i<N;++i)for(size_t j=0;j<N;++j){
        if(s.p[i][i]==0||s.p[j][j]==0){if(s.p[i][j]!=0)throw std::runtime_error("zero-variance covariance row");}
        if(scale>0)scaled[i][j]=s.p[i][j]/scale;
    }
    if(!practical_observation_v1::covariance_detail::covariancePsd(scaled,N))throw std::runtime_error("non-PSD state covariance");
    if(s.x[0]<.02||s.x[0]>.5||std::hypot(s.x[4],s.x[5])>2)throw std::runtime_error("state domain");
}
inline Vector transition(const State& s,double dt,const Model& m){
    auto out=s.x;
    if(!s.have_imu)return out;
    // The specific-force point belongs to the original packet orientation.
    auto a=multiply(rotation(corrected(s,0)),corrected(s,6));a[2]-=m.gravity;
    for(size_t i=0;i<3;++i){const size_t pos=i==2?0:2+i,vel=i==2?1:4+i;
        out[pos]+=s.x[vel]*dt+.5*a[i]*dt*dt;out[vel]+=a[i]*dt;}
    const auto r=rotation(attitude(s,.5*dt));const auto camera=multiply(r,m.camera);
    const auto beam=multiply(r,{0,0,-1});
    const double h=s.x[0]+.5*dt*s.x[1]+.125*dt*dt*a[2];
    const double depth=-(h+camera[2])/beam[2];
    if(depth<.06||beam[2]>-.8)throw std::runtime_error("flow geometry domain");
    V3 v{s.x[4]+.5*dt*a[0],s.x[5]+.5*dt*a[1],s.x[1]+.5*dt*a[2]},body{};
    for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)body[i]+=r[j][i]*v[j];
    const auto w=corrected(s,3),lever=cross(w,m.camera),spin=cross(w,{0,0,-1});
    out[Flow]+=dt*((body[0]+lever[0])/depth+spin[0]);
    out[Flow+1]+=dt*(-(body[1]+lever[1])/depth-spin[1]);
    return out;
}
inline void predict_segment(State& s,uint64_t until,const Model& m){
    if(until<s.time||until-s.time>50000)throw std::runtime_error("prediction gap/time reversed");
    if(until==s.time)return;
    const double dt=double(until-s.time)*1e-6;
    const auto next=transition(s,dt,m);Matrix f{};
    for(size_t j=0;j<N;++j){auto plus=s,minus=s;const double eps=1e-6;
        plus.x[j]+=eps;minus.x[j]-=eps;const auto a=transition(plus,dt,m),b=transition(minus,dt,m);
        for(size_t i=0;i<N;++i)f[i][j]=(a[i]-b[i])/(2*eps);}
    Matrix fp{},p{};
    for(size_t i=0;i<N;++i)for(size_t k=0;k<N;++k)if(f[i][k]!=0)for(size_t j=0;j<N;++j)fp[i][j]+=f[i][k]*s.p[k][j];
    for(size_t i=0;i<N;++i)for(size_t j=0;j<=i;++j){for(size_t k=0;k<N;++k)p[i][j]+=fp[i][k]*f[j][k];p[j][i]=p[i][j];}
    // Independent white acceleration discrepancy, including its correlation
    // with integrated image motion. Three-point Gauss integration is exact
    // for the quartic linearized kernel; every addition is PSD by construction.
    if(s.have_imu&&m.accel_process_density>0){
        auto acceleration=multiply(rotation(corrected(s,0)),corrected(s,6));acceleration[2]-=m.gravity;
        const auto r=rotation(attitude(s,.5*dt));
        const auto cam=multiply(r,m.camera),beam=multiply(r,{0,0,-1});
        const double height=s.x[0]+.5*dt*s.x[1]+.125*dt*dt*acceleration[2],depth=-(height+cam[2])/beam[2];
        V3 local{s.x[4]+.5*dt*acceleration[0],s.x[5]+.5*dt*acceleration[1],s.x[1]+.5*dt*acceleration[2]},body{};
        for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)body[i]+=r[j][i]*local[j];
        const auto lever=cross(corrected(s,3),m.camera);
        const std::array<double,2> gh{(body[0]+lever[0])/(beam[2]*depth*depth),-(body[1]+lever[1])/(beam[2]*depth*depth)};
        const std::array<double,3> nodes{.5*(1-std::sqrt(.6)),.5,.5*(1+std::sqrt(.6))},weights{5./18,8./18,5./18};
        for(size_t axis=0;axis<3;++axis)for(size_t n=0;n<3;++n){
            const double remaining=dt*(1-nodes[n]);Vector kernel{};
            kernel[axis==2?0:2+axis]=remaining;kernel[axis==2?1:4+axis]=1;
            kernel[Flow]=r[axis][0]*remaining/depth+(axis==2?.5*gh[0]*remaining*remaining:0);
            kernel[Flow+1]=-r[axis][1]*remaining/depth+(axis==2?.5*gh[1]*remaining*remaining:0);
            const double weight=dt*weights[n]*m.accel_process_density*m.accel_process_density;
            for(size_t i=0;i<N;++i)for(size_t j=0;j<=i;++j){p[i][j]+=weight*kernel[i]*kernel[j];p[j][i]=p[i][j];}
        }
    }
    s.x=next;s.p=p;s.time=until;finite(s);
}
inline void reset_flow(State& s,uint64_t start){
    for(size_t axis=0;axis<2;++axis){s.x[Flow+axis]=0;for(size_t j=0;j<N;++j)s.p[Flow+axis][j]=s.p[j][Flow+axis]=0;}
    s.flow_start=start;
}
inline void predict(State& s,uint64_t until,const Model& m){
    if(until<s.time||until-s.time>50000)throw std::runtime_error("prediction gap/time reversed");
    while(s.time<until){
        if(s.time==s.flow_start+20000)reset_flow(s,s.time);
        const auto end=std::min(until,s.flow_start+20000);
        if(end<=s.time)throw std::runtime_error("exposure clock");
        predict_segment(s,end,m);
    }
}
inline void scalar_update(State& s,const Vector& h,double predicted,double observed,double variance){
    Vector ph{},gain{};double innovation_variance=variance;
    for(size_t i=0;i<N;++i)for(size_t j=0;j<N;++j)ph[i]+=s.p[i][j]*h[j];
    for(size_t i=0;i<N;++i)innovation_variance+=h[i]*ph[i];
    if(!(innovation_variance>0)||!std::isfinite(innovation_variance))throw std::runtime_error("singular innovation");
    for(size_t i=0;i<N;++i){gain[i]=ph[i]/innovation_variance;s.x[i]+=gain[i]*(observed-predicted);}
    // Joseph covariance; do not clamp/repair a negative variance after update.
    Matrix a{},ap{},p{};
    for(size_t i=0;i<N;++i)for(size_t j=0;j<N;++j)a[i][j]=(i==j?1.:0.)-gain[i]*h[j];
    for(size_t i=0;i<N;++i)for(size_t k=0;k<N;++k)if(a[i][k]!=0)for(size_t j=0;j<N;++j)ap[i][j]+=a[i][k]*s.p[k][j];
    for(size_t i=0;i<N;++i)for(size_t j=0;j<=i;++j){p[i][j]=gain[i]*variance*gain[j];for(size_t k=0;k<N;++k)p[i][j]+=ap[i][k]*a[j][k];p[j][i]=p[i][j];}
    s.p=p;finite(s);
}
inline double range_prediction(const State& s,const Model& m){const auto r=rotation(attitude(s));return -(s.x[0]+multiply(r,m.sonar)[2])/multiply(r,{0,0,-1})[2]+s.x[RangeBias];}
inline void apply(State& s,const Event& e,const Model& m){
    predict(s,e.end,m);
    if(e.kind==Kind::Imu){
        s.context=e.values;s.imu=e.end;s.have_imu=true;
        // A fresh packet has independent white error, with joint covariance.
        // Its old error has already propagated into state/integral covariance.
        for(size_t i=0;i<9;++i){s.x[Held+i]=0;for(size_t j=0;j<N;++j)s.p[Held+i][j]=s.p[j][Held+i]=0;}
        for(size_t i=0;i<9;++i)for(size_t j=0;j<9;++j)s.p[Held+i][Held+j]=m.white[i][j];
        // Validate the newly installed context before it becomes a replay
        // checkpoint. Otherwise an out-of-domain pitch can commit successfully
        // and make every later prediction fail, including fresh good inputs.
        (void)transition(s,0,m);
    }else if(e.kind==Kind::Range){
        // Retain an early-arriving range pending the same-time IMU. Insertion
        // of that IMU replays this event canonically; no attitude is invented.
        if(!s.have_imu)return;
        Vector h{};const double y=range_prediction(s,m);
        for(size_t j=0;j<N;++j){auto a=s,b=s;a.x[j]+=1e-6;b.x[j]-=1e-6;h[j]=(range_prediction(a,m)-range_prediction(b,m))/2e-6;}
        scalar_update(s,h,y,e.values[0],m.range_sd*m.range_sd);s.range=e.end;
    }else{
        if(!s.have_imu)return;
        if(e.start!=s.flow_start||e.end-e.start!=20000)throw std::runtime_error("missing/overlapping exposure");
        for(size_t axis=0;axis<2;++axis){Vector h{};h[Flow+axis]=1;scalar_update(s,h,s.x[Flow+axis],e.values[axis],m.flow_sd*m.flow_sd);}
        reset_flow(s,e.end);s.flow=e.end;
    }
    finite(s);
}
class Filter {
    struct Entry{Event event;State after;};
    Model model_;State base_,latest_;std::vector<Entry> entries_;
    std::array<uint64_t,3> retired_{};uint64_t host_{},start_{};size_t applications_{};
    bool failed_{};uint64_t fault_at_{};std::string last_error_;
    std::array<uint64_t,3> recovery_ids_{};std::array<unsigned,3> recovery_counts_{};
public:
    Filter(uint64_t start,Model model):model_(model){
        if(!start||!std::isfinite(model.gravity)||model.gravity<9||model.gravity>10||
           !std::isfinite(model.range_sd)||model.range_sd<=0||!std::isfinite(model.range_bias_sd)||model.range_bias_sd<0||!std::isfinite(model.flow_sd)||model.flow_sd<=0||
           !std::isfinite(model.accel_process_density)||model.accel_process_density<0)throw std::invalid_argument("invalid model");
        std::array<std::array<double,9>,9> l{};
        for(size_t i=0;i<9;++i){
            if(!std::isfinite(model.persistent_sd[i])||model.persistent_sd[i]<0)throw std::invalid_argument("invalid persistent prior");
            for(size_t j=0;j<=i;++j){
                if(!std::isfinite(model.white[i][j])||model.white[i][j]!=model.white[j][i])throw std::invalid_argument("invalid joint white covariance");
                double value=model.white[i][j];for(size_t k=0;k<j;++k)value-=l[i][k]*l[j][k];
                if(i==j){if(value<0)throw std::invalid_argument("non-PSD white covariance");l[i][j]=std::sqrt(value);}
                else if(l[j][j]>0)l[i][j]=value/l[j][j];
                else if(value!=0)throw std::invalid_argument("singular invalid white covariance");
            }
        }
        for(double v:model.camera)if(!std::isfinite(v)||std::abs(v)>1)throw std::invalid_argument("camera mount");
        for(double v:model.sonar)if(!std::isfinite(v)||std::abs(v)>1)throw std::invalid_argument("sonar mount");
        start_=start;
        base_.time=base_.flow_start=start;base_.x[0]=.15;
        base_.p[0][0]=.05*.05;base_.p[1][1]=.15*.15;base_.p[4][4]=base_.p[5][5]=.15*.15;
        // Local XY origin is a coordinate gauge, not a position measurement.
        for(size_t i=0;i<9;++i)base_.p[Bias+i][Bias+i]=model_.persistent_sd[i]*model_.persistent_sd[i];
        base_.p[RangeBias][RangeBias]=model_.range_bias_sd*model_.range_bias_sd;latest_=base_;entries_.reserve(256);
    }
    bool submit(const Event& event){
        applications_=0;
        try{
            if(uint8_t(event.kind)>2||!event.sequence||event.end<event.start||event.delivered<event.end||event.delivered<host_||event.delivered-event.end>200000)
                throw std::runtime_error("event identity/time");
            const uint64_t period=event.kind==Kind::Imu?5000:event.kind==Kind::Range?100000:20000;
            if(event.end<start_||(event.end-start_)%period||
               event.sequence!=(event.end-start_)/period+(event.kind==Kind::Flow?0:1)||
               (event.kind==Kind::Flow?(event.end<start_+period||event.start!=event.end-period):event.start!=event.end))
                throw std::runtime_error("unsupported cadence/operator");
            host_=event.delivered;
            for(double v:event.values)if(!std::isfinite(v))throw std::runtime_error("nonfinite input");
            for(const auto& item:entries_)if(item.event.kind==event.kind&&item.event.sequence==event.sequence){
                auto duplicate=event;duplicate.delivered=item.event.delivered;
                if(!(duplicate==item.event))throw std::runtime_error("mutated identity");
                return true;
            }
            while(!entries_.empty()&&host_>entries_.front().event.end&&host_-entries_.front().event.end>200000){base_=entries_.front().after;retired_[size_t(entries_.front().event.kind)]=entries_.front().event.sequence;entries_.erase(entries_.begin());}
            if(event.sequence<=retired_[size_t(event.kind)]||event.end<base_.time||entries_.size()>=256)throw std::runtime_error("history/capacity");
            auto next=entries_;
            const auto order=[](const Event& a,const Event& b){return a.end!=b.end?a.end<b.end:a.kind!=b.kind?a.kind<b.kind:a.sequence<b.sequence;};
            const auto at=std::lower_bound(next.begin(),next.end(),event,[&](const Entry& a,const Event& b){return order(a.event,b);});
            const auto index=size_t(at-next.begin());next.insert(at,{event,{}});
            State work=index?next[index-1].after:base_;
            for(size_t i=index;i<next.size();++i){if(++applications_>256)throw std::runtime_error("replay budget");apply(work,next[i].event,model_);next[i].after=work;}
            entries_=std::move(next);latest_=work;
            const auto kind=size_t(event.kind);
            const uint64_t fresh=event.kind==Kind::Range?150000:50000;
            if(failed_&&event.end>fault_at_&&event.delivered-event.end<=fresh&&event.sequence>recovery_ids_[kind]){
                recovery_ids_[kind]=event.sequence;recovery_counts_[kind]=std::min(3U,recovery_counts_[kind]+1);
            }
            return true;
        }catch(const std::exception& error){last_error_=error.what();failed_=true;host_=std::max(host_,event.delivered);fault_at_=host_;recovery_ids_={};recovery_counts_={};return false;}
    }
    State snapshot(uint64_t now)const{auto out=latest_;predict(out,now,model_);return out;}
    bool ready(uint64_t now,bool range,bool flow)const{
        return !failed_||(now>=fault_at_&&now-fault_at_>=250000&&recovery_counts_[size_t(Kind::Imu)]>=2&&
            (!range||recovery_counts_[size_t(Kind::Range)]>=3)&&(!flow||recovery_counts_[size_t(Kind::Flow)]>=2));
    }
    bool healthy()const{return ready(host_,true,true);}
    bool heightHealthy(uint64_t now)const{return ready(now,true,false);}
    bool velocityHealthy(uint64_t now)const{return ready(now,true,true);}
    bool tiltHealthy(uint64_t now)const{return ready(now,false,false);}
    size_t retained()const{return entries_.size();}
    size_t applications()const{return applications_;}
    const Model& model()const{return model_;}
    const std::string& lastError()const{return last_error_;}
};
} // namespace practical_probabilistic
