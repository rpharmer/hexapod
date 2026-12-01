#pragma once
#include "practical_probabilistic_filter.hpp"
#include <optional>

// TEST-LOCAL DEVELOPMENT PROFILE, NOT THE QUALIFIED POINT-IMU FILTER.
// A packet's force is the WORLD-mean specific force over [start,end], expressed
// in the endpoint body axes (the physics bridge's operator at zero lever arm).
// Attitude/rate are endpoint observations. Position/flow within the interval
// use a declared constant-world-acceleration / interpolated-attitude model.
// This reconstruction is NOT a claim about unresolved contact impulse timing.
namespace practical_interval {
namespace p=practical_probabilistic;
using Noise=std::array<double,9>;
constexpr const char* kProfile="world_mean_imu_endpoint_body_reconstruction_v1";
inline p::V3 endpoint(const p::State& s,const p::Event& e,const Noise& noise,size_t offset){
    p::V3 v{};for(size_t i=0;i<3;++i)v[i]=e.values[offset+i]-s.x[p::Bias+offset+i]-noise[offset+i];return v;
}
inline p::V3 lerp(p::V3 a,p::V3 b,double u,bool angle=false){
    p::V3 out{};for(size_t i=0;i<3;++i)out[i]=a[i]+u*(angle?std::remainder(b[i]-a[i],2*std::acos(-1.)):b[i]-a[i]);return out;
}
inline p::Vector transition(const p::State& s,const p::Event& e,const p::Model& m,const Noise& noise={}){
    if(e.start!=s.time||e.end<=e.start||e.end-e.start!=5000||!s.have_imu)
        throw std::runtime_error("completed contiguous 5ms interval required");
    const double dt=double(e.end-e.start)*1e-6;
    const auto a0=p::corrected(s,0),a1=endpoint(s,e,noise,0),w0=p::corrected(s,3),w1=endpoint(s,e,noise,3);
    if(std::abs(a0[1])>.5||std::abs(a1[1])>.5)throw std::runtime_error("interval attitude domain");
    // Crucially, this affects the interval just COMPLETED, not the next one.
    auto acceleration=p::multiply(p::rotation(a1),endpoint(s,e,noise,6));acceleration[2]-=m.gravity;
    auto out=s.x;
    for(size_t axis=0;axis<3;++axis){const size_t pos=axis==2?0:2+axis,vel=axis==2?1:4+axis;
        out[pos]+=s.x[vel]*dt+.5*acceleration[axis]*dt*dt;out[vel]+=acceleration[axis]*dt;}
    for(size_t i=0;i<9;++i)out[p::Held+i]=noise[i];
    // Simpson integration belongs to this explicitly DECLARED reconstruction.
    // Source-side exposure generation uses independent quadrature and checks.
    for(unsigned node=0;node<3;++node){const double u=.5*node,t=u*dt;
        const auto R=p::rotation(lerp(a0,a1,u,true));const auto cam=p::multiply(R,m.camera),beam=p::multiply(R,{0,0,-1});
        const double height=s.x[0]+s.x[1]*t+.5*acceleration[2]*t*t,depth=-(height+cam[2])/beam[2];
        if(depth<.06||beam[2]>-.8)throw std::runtime_error("interval flow geometry");
        const p::V3 world{s.x[4]+acceleration[0]*t,s.x[5]+acceleration[1]*t,s.x[1]+acceleration[2]*t};p::V3 body{};
        for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)body[i]+=R[j][i]*world[j];
        const auto omega=lerp(w0,w1,u),lever=p::cross(omega,m.camera),spin=p::cross(omega,{0,0,-1});
        const double weight=dt*(node==1?4.:1.)/6.;
        out[p::Flow]+=weight*((body[0]+lever[0])/depth+spin[0]);
        out[p::Flow+1]+=weight*(-(body[1]+lever[1])/depth-spin[1]);
    }
    return out;
}
inline void advance(p::State& s,const p::Event& e,const p::Model& m){
    if(s.time==s.flow_start+20000)p::reset_flow(s,s.time);
    if(e.end>s.flow_start+20000)throw std::runtime_error("interval crosses exposure boundary");
    const auto mean=transition(s,e,m);p::Matrix F{};std::array<Noise,p::N> B{};
    constexpr double eps=1e-6;
    for(size_t j=0;j<p::N;++j){auto a=s,b=s;a.x[j]+=eps;b.x[j]-=eps;
        const auto plus=transition(a,e,m),minus=transition(b,e,m);
        for(size_t i=0;i<p::N;++i)F[i][j]=(plus[i]-minus[i])/(2*eps);}
    for(size_t j=0;j<9;++j){Noise a{},b{};a[j]=eps;b[j]=-eps;
        const auto plus=transition(s,e,m,a),minus=transition(s,e,m,b);
        for(size_t i=0;i<p::N;++i)B[i][j]=(plus[i]-minus[i])/(2*eps);}
    p::Matrix FP{},P{};
    for(size_t i=0;i<p::N;++i)for(size_t k=0;k<p::N;++k)if(F[i][k]!=0)
        for(size_t j=0;j<p::N;++j)FP[i][j]+=F[i][k]*s.p[k][j];
    for(size_t i=0;i<p::N;++i)for(size_t j=0;j<=i;++j){
        for(size_t k=0;k<p::N;++k)P[i][j]+=FP[i][k]*F[j][k];
        for(size_t a=0;a<9;++a)for(size_t b=0;b<9;++b)P[i][j]+=B[i][a]*m.white[a][b]*B[j][b];
        P[j][i]=P[i][j];
    }
    // Reuse the existing PSD continuous acceleration-discrepancy kernel, not
    // a retuned sensor variance. It is an approximation, not new coverage proof.
    auto discrepancy=s;discrepancy.context=e.values;discrepancy.imu=s.time;discrepancy.p={};
    for(size_t i=0;i<9;++i)discrepancy.x[p::Held+i]=0;
    p::predict_segment(discrepancy,e.end,m);
    for(size_t i=0;i<p::N;++i)for(size_t j=0;j<=i;++j){P[i][j]+=discrepancy.p[i][j];P[j][i]=P[i][j];}
    // Old packet uncertainty is marginalized only AFTER it has contributed
    // through F P F^T. Fresh joint white uncertainty and all state/persistent
    // cross-covariances enter through B Q B^T, including the retained Held rows.
    s.x=mean;s.p=P;s.context=e.values;s.time=s.imu=e.end;s.have_imu=true;p::finite(s);
}

class Filter {
    struct Entry {p::Event event;p::State after{};bool complete{};};
    p::Model model_;p::State base_,latest_;std::vector<Entry> entries_;
    uint64_t start_{},host_{},revision_{};std::array<uint64_t,3> retired_{};size_t applications_{};
    bool blocked_{};std::string error_;
public:
    Filter(uint64_t start,p::Model model):model_(model),start_(start){
        // Validates the SAME model/initial covariance without changing its code.
        p::Filter initial(start,model);base_=latest_=initial.snapshot(start);entries_.reserve(256);
    }
    bool submit(const p::Event& e){
        applications_=0;if(blocked_)return false;
        try{
            if(uint8_t(e.kind)>2||!e.sequence||e.end<e.start||e.delivered<e.end||e.delivered<host_||
               e.delivered-e.end>200000||e.end<start_)throw std::runtime_error("interval identity/time");
            const uint64_t period=e.kind==p::Kind::Imu?5000:e.kind==p::Kind::Range?100000:20000;
            const bool seed=e.kind==p::Kind::Imu&&e.end==start_&&e.start==start_;
            if((e.end-start_)%period||e.sequence!=(e.end-start_)/period+(e.kind==p::Kind::Flow?0:1)||
               (e.kind==p::Kind::Imu&&!seed&&(e.end-e.start!=5000||e.start<start_))||
               (e.kind==p::Kind::Range&&e.start!=e.end)||
               (e.kind==p::Kind::Flow&&(e.end<start_+20000||e.end-e.start!=20000)))
                throw std::runtime_error("unsupported interval cadence/operator");
            for(double v:e.values)if(!std::isfinite(v))throw std::runtime_error("nonfinite interval input");
            for(const auto& old:entries_)if(old.event.kind==e.kind&&old.event.sequence==e.sequence){
                auto duplicate=e;duplicate.delivered=old.event.delivered;
                if(!(duplicate==old.event))throw std::runtime_error("mutated interval identity");
                host_=e.delivered;return true;
            }
            if(e.sequence<=retired_[size_t(e.kind)]||e.end<base_.time||entries_.size()>=256)
                throw std::runtime_error("interval history/capacity");
            auto next=entries_;next.push_back({e});
            std::sort(next.begin(),next.end(),[](const auto& a,const auto& b){return a.event.end!=b.event.end?
                a.event.end<b.event.end:a.event.kind!=b.event.kind?a.event.kind<b.event.kind:a.event.sequence<b.event.sequence;});
            size_t index=0;while(index<next.size()&&!(next[index].event==e))++index;
            while(index&&!next[index-1].complete)--index;
            auto work=index?next[index-1].after:base_;
            for(size_t i=index;i<next.size();++i)next[i].complete=false;
            for(size_t i=index;i<next.size();++i){const auto& event=next[i].event;
                if(++applications_>256)throw std::runtime_error("interval replay budget");
                if(event.kind==p::Kind::Imu){
                    if(event.end==start_&&event.start==start_)p::apply(work,event,model_); // attitude seed, no forward prediction
                    else{if(event.start>work.time)break;advance(work,event,model_);}
                }else{
                    if(event.end>work.time)break; // early range/flow remains pending, not thrown away
                    if(event.end!=work.time)throw std::runtime_error("interval acquisition ordering");
                    p::apply(work,event,model_);
                }
                next[i].after=work;next[i].complete=true;
            }
            size_t retire_count=0;
            while(retire_count<next.size()&&next[retire_count].complete&&e.delivered>next[retire_count].event.end&&
                  e.delivered-next[retire_count].event.end>200000)++retire_count;
            if(retire_count){base_=next[retire_count-1].after;for(size_t i=0;i<retire_count;++i)
                    retired_[size_t(next[i].event.kind)]=next[i].event.sequence;
                next.erase(next.begin(),next.begin()+retire_count);}
            latest_=work;entries_=std::move(next);host_=e.delivered;++revision_;return true;
        }catch(const std::exception& e){blocked_=true;error_=e.what();return false;}
    }
    p::State snapshot(uint64_t requested)const{
        if(blocked_||requested<latest_.time||requested-latest_.time>50000||!latest_.have_imu)
            throw std::runtime_error("no completed interval state at requested time");
        // No fabricated endpoint acceleration forecast or timestamp renewal.
        return latest_;
    }
    size_t retained()const{return entries_.size();}
    size_t applications()const{return applications_;}
    uint64_t revision()const{return revision_;}
    uint64_t completedThrough()const{return latest_.time;}
    const std::string& lastError()const{return error_;}
};
} // namespace practical_interval
