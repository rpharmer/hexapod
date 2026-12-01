// Versioned observation-only copy of the frozen block-v1 processing kernel.
// Original files/qualification remain immutable. Only namespaces are relocated;
// historical test-local comments below describe the preserved synthetic scope.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace practical_observation_v1::multirate {
inline constexpr size_t kSize=5;
using Vector=std::array<double,kSize>;
using Matrix=std::array<Vector,kSize>;
enum class Kind:uint8_t { Acceleration,Range };
struct Event {
    Kind kind{};uint64_t sequence{},epoch{},acquired_us{};double value{};
    bool operator==(const Event&)const=default;
};
struct Settings {
    double initial_height_m{.17},initial_velocity_mps{};
    // Four physical states plus the error of the currently held acceleration
    // sample. Keeping that error shared makes split propagation exactly equal
    // to one propagation, rather than pretending reused samples are new noise.
    Vector initial_sd{.1,.1,.1,.007071067811865476,.1};
    double acceleration_sd{.1},range_sd{.005};
};
struct State {
    Vector mean{};Matrix covariance{};
    uint64_t time_us{},imu_time_us{},range_time_us{};double acceleration{};
};
struct View {
    State state{};uint64_t imu_age_us{},range_age_us{},epoch{};
    size_t retained{},replayed{};
    bool available{},control_authority{false},uncertainty_qualified{false};
    const char* reason{"uninitialized"};
};
inline bool positive(const Matrix& p){
    Matrix l{};
    for(size_t i=0;i<kSize;++i)for(size_t j=0;j<=i;++j){
        if(!std::isfinite(p[i][j])||!std::isfinite(p[j][i])||std::abs(p[i][j]-p[j][i])>1e-10)return false;
        double x=p[i][j];for(size_t k=0;k<j;++k)x-=l[i][k]*l[j][k];
        if(i==j){if(!(x>0))return false;l[i][j]=std::sqrt(x);}else l[i][j]=x/l[j][j];
    }
    return true;
}
// Linear Gaussian bounded-height comparator only. It has no active-state or
// hardware interface. Independent sample noise and persistent bias priors are
// explicit assumptions; arbitrary sensor bias/fault rejection is NOT claimed.
class Estimator {
public:
    static constexpr uint64_t kLagUs=100000,kImuFreshUs=50000,kRangeAgeUs=150000;
    static constexpr size_t kCapacity=16;
    explicit Estimator(Settings settings={}):settings_(settings){reset();}
    void reset(){
        count_=0;epoch_=0;last_host_=0;ready_since_=0;range_recovery_=0;seen_=false;faulted_=false;retired_={};
        base_={};base_.mean={settings_.initial_height_m,settings_.initial_velocity_mps,0,0,0};
        for(size_t i=0;i<kSize;++i)base_.covariance[i][i]=settings_.initial_sd[i]*settings_.initial_sd[i];
    }
    View update(const Event& event,uint64_t host){
        const auto fail=[&](const char* reason){faulted_=true;range_recovery_=0;auto out=snapshot(host);out.available=false;out.reason=reason;return out;};
        if(!validSettings()||!event.sequence||!event.epoch||!event.acquired_us||host<event.acquired_us||
           host-event.acquired_us>kLagUs||!std::isfinite(event.value)||uint8_t(event.kind)>1||
           (event.kind==Kind::Range&&(event.value<.05||event.value>.35))||
           (event.kind==Kind::Acceleration&&std::abs(event.value)>20))
            return fail("invalid_event_or_model");
        if(seen_&&(host<last_host_||event.epoch<epoch_))return fail("time_or_epoch_reversed");
        if(seen_&&event.epoch>epoch_)reset();
        if(seen_&&count_&&event.acquired_us>entries_[count_-1].event.acquired_us&&
           event.acquired_us-entries_[count_-1].event.acquired_us>kImuFreshUs){
            auto fence=retired_;
            for(size_t i=0;i<count_;++i)fence[size_t(entries_[i].event.kind)]=std::max(fence[size_t(entries_[i].event.kind)],entries_[i].event.sequence);
            reset();retired_=fence;
        }
        if(!seen_){epoch_=event.epoch;seen_=true;base_.time_us=event.acquired_us;}
        for(size_t i=0;i<count_;++i)if(entries_[i].event.kind==event.kind&&entries_[i].event.sequence==event.sequence){
            if(entries_[i].event==event){
                // A duplicate adds no sensor evidence, but its delivery clock
                // still participates in monotonicity checks for later input.
                last_host_=host;auto out=snapshot(host);out.reason=out.available?"duplicate_ignored":out.reason;return out;
            }
            return fail("mutated_identity");
        }
        if(event.sequence<=retired_[size_t(event.kind)]||event.acquired_us<base_.time_us)return fail("history_unavailable");
        auto next=*this;
        const uint64_t cutoff=host>kLagUs?host-kLagUs:0;
        while(next.count_&&next.entries_[0].event.acquired_us<cutoff)next.retire();
        if(event.acquired_us<next.base_.time_us)return fail("history_unavailable");
        if(next.count_==kCapacity){
            if(event.acquired_us<=next.entries_[0].event.acquired_us)return fail("history_capacity");
            next.retire();
        }
        next.entries_[next.count_++].event=event;
        std::sort(next.entries_.begin(),next.entries_.begin()+next.count_,[](const Entry& a,const Entry& b){
            if(a.event.acquired_us!=b.event.acquired_us)return a.event.acquired_us<b.event.acquired_us;
            if(a.event.kind!=b.event.kind)return a.event.kind<b.event.kind;
            return a.event.sequence<b.event.sequence;
        });
        State state=next.base_;
        for(size_t i=0;i<next.count_;++i){
            const auto& e=next.entries_[i].event;
            if(!next.predict(state,e.acquired_us))return fail("prediction_gap_or_invalid");
            if(e.kind==Kind::Acceleration){
                state.acceleration=e.value;state.imu_time_us=e.acquired_us;state.mean[4]=0;
                for(size_t j=0;j<kSize;++j)state.covariance[4][j]=state.covariance[j][4]=0;
                state.covariance[4][4]=settings_.acceleration_sd*settings_.acceleration_sd;
            }
            else if(!next.correct(state,e.value))return fail("correction_invalid");
            else state.range_time_us=e.acquired_us;
            next.entries_[i].posterior=state;
        }
        // Only distinct range corrections arm recovery; fast IMU ticks cannot.
        if(event.kind==Kind::Range){
            const auto previous=snapshot(host);
            if(previous.range_age_us>kRangeAgeUs)next.range_recovery_=0;
            next.range_recovery_=std::min(3U,next.range_recovery_+1);
            if(next.range_recovery_==3&&range_recovery_<3)
                next.ready_since_=next.entries_[next.count_-1].posterior.time_us;
        }
        next.faulted_=false;next.last_host_=host;*this=next;
        return snapshot(host);
    }
    View snapshot(uint64_t now)const{
        View out;out.epoch=epoch_;out.retained=count_;out.replayed=count_;
        out.state=count_?entries_[count_-1].posterior:base_;
        out.imu_age_us=out.state.imu_time_us&&now>=out.state.imu_time_us?now-out.state.imu_time_us:UINT64_MAX;
        out.range_age_us=out.state.range_time_us&&now>=out.state.range_time_us?now-out.state.range_time_us:UINT64_MAX;
        if(!seen_||now<last_host_||!predict(out.state,now)){out.reason="prediction_unavailable";return out;}
        if(faulted_){out.reason="fault_recovery";return out;}
        if(out.imu_age_us>kImuFreshUs){out.reason="imu_stale";return out;}
        if(out.range_age_us>kRangeAgeUs){out.reason="range_stale";return out;}
        if(range_recovery_<3){out.reason="range_recovery";return out;}
        if(out.state.mean[0]<.05||out.state.mean[0]>.35||out.state.covariance[0][0]>.02*.02){out.reason="height_envelope";return out;}
        out.available=true;out.reason="predicted_height_observation";return out;
    }
    View invalidate(uint64_t now){faulted_=true;range_recovery_=0;return snapshot(now);}
    // Causal acquisition-time query from retained posteriors, NOT a smoother.
    // No correction acquired after `acquired` participates. Receipt time is a
    // separate monotonic/fixed-lag fence and cannot refresh sensor evidence.
    View history(uint64_t acquired,uint64_t host)const{
        View out;out.epoch=epoch_;out.retained=count_;
        if(!seen_||!acquired||host<last_host_||host<acquired||host-acquired>kLagUs||
           acquired<base_.time_us){out.reason="history_unavailable";return out;}
        if(faulted_||range_recovery_<3||acquired<ready_since_){out.reason="history_recovery";return out;}
        out.state=base_;
        for(size_t i=0;i<count_;++i){
            if(entries_[i].event.acquired_us>acquired)break;
            out.state=entries_[i].posterior;
        }
        if(!predict(out.state,acquired)){out.reason="history_prediction_unavailable";return out;}
        out.imu_age_us=out.state.imu_time_us&&acquired>=out.state.imu_time_us?acquired-out.state.imu_time_us:UINT64_MAX;
        out.range_age_us=out.state.range_time_us&&acquired>=out.state.range_time_us?acquired-out.state.range_time_us:UINT64_MAX;
        if(out.imu_age_us>kImuFreshUs){out.reason="imu_stale";return out;}
        if(out.range_age_us>kRangeAgeUs){out.reason="range_stale";return out;}
        if(out.state.mean[0]<.05||out.state.mean[0]>.35||out.state.covariance[0][0]>.02*.02){out.reason="height_envelope";return out;}
        out.available=true;out.reason="causal_historical_height_observation";return out;
    }
private:
    struct Entry {Event event{};State posterior{};};
    bool validSettings()const{
        for(double sd:settings_.initial_sd)if(!std::isfinite(sd)||sd<=0)return false;
        return std::isfinite(settings_.initial_height_m)&&std::isfinite(settings_.initial_velocity_mps)&&
            std::isfinite(settings_.acceleration_sd)&&settings_.acceleration_sd>0&&
            std::isfinite(settings_.range_sd)&&settings_.range_sd>0;
    }
public:
    // Bounded, pure cached-state prediction; never corrects or replays evidence.
    static bool predict(State& s,uint64_t now){
        if(now<s.time_us||now-s.time_us>kImuFreshUs)return false;
        const double dt=double(now-s.time_us)*1e-6;
        Matrix f{};for(size_t i=0;i<kSize;++i)f[i][i]=1;
        f[0][1]=dt;f[0][2]=-.5*dt*dt;f[1][2]=-dt;
        f[0][4]=-.5*dt*dt;f[1][4]=-dt;
        Vector mean{};for(size_t i=0;i<kSize;++i)for(size_t k=0;k<kSize;++k)mean[i]+=f[i][k]*s.mean[k];
        mean[0]+=.5*dt*dt*s.acceleration;mean[1]+=dt*s.acceleration;
        Matrix fp{},p{};
        for(size_t i=0;i<kSize;++i)for(size_t j=0;j<kSize;++j)for(size_t k=0;k<kSize;++k)fp[i][j]+=f[i][k]*s.covariance[k][j];
        for(size_t i=0;i<kSize;++i)for(size_t j=0;j<kSize;++j)for(size_t k=0;k<kSize;++k)p[i][j]+=fp[i][k]*f[j][k];
        for(size_t i=0;i<kSize;++i)for(size_t j=i+1;j<kSize;++j)p[i][j]=p[j][i]=.5*(p[i][j]+p[j][i]);
        for(double x:mean)if(!std::isfinite(x))return false;
        if(!positive(p))return false;
        s.mean=mean;s.covariance=p;s.time_us=now;return true;
    }
private:
    bool correct(State& state,double height)const{
        const auto& p=state.covariance;
        const double noise=settings_.range_sd*settings_.range_sd;
        const double variance=p[0][0]+2*p[0][3]+p[3][3]+noise;
        if(!(variance>0)||!std::isfinite(variance))return false;
        Vector gain{};for(size_t i=0;i<kSize;++i)gain[i]=(p[i][0]+p[i][3])/variance;
        const double residual=height-state.mean[0]-state.mean[3];
        Vector mean=state.mean;for(size_t i=0;i<kSize;++i)mean[i]+=gain[i]*residual;
        Matrix a{},ap{},result{};for(size_t i=0;i<kSize;++i){a[i][i]=1;a[i][0]-=gain[i];a[i][3]-=gain[i];}
        for(size_t i=0;i<kSize;++i)for(size_t j=0;j<kSize;++j)for(size_t k=0;k<kSize;++k)ap[i][j]+=a[i][k]*p[k][j];
        for(size_t i=0;i<kSize;++i)for(size_t j=0;j<kSize;++j){
            for(size_t k=0;k<kSize;++k)result[i][j]+=ap[i][k]*a[j][k];result[i][j]+=noise*gain[i]*gain[j];
        }
        for(size_t i=0;i<kSize;++i)for(size_t j=i+1;j<kSize;++j)result[i][j]=result[j][i]=.5*(result[i][j]+result[j][i]);
        for(double x:mean)if(!std::isfinite(x))return false;
        if(!positive(result))return false;
        state.mean=mean;state.covariance=result;return true;
    }
    void retire(){base_=entries_[0].posterior;retired_[size_t(entries_[0].event.kind)]=
        std::max(retired_[size_t(entries_[0].event.kind)],entries_[0].event.sequence);
        for(size_t i=1;i<count_;++i)entries_[i-1]=entries_[i];--count_;}
    Settings settings_;State base_{};std::array<Entry,kCapacity> entries_{};
    std::array<uint64_t,2> retired_{};size_t count_{};uint64_t epoch_{},last_host_{},ready_since_{};
    unsigned range_recovery_{};bool seen_{},faulted_{};
};
} // namespace practical_observation_v1::multirate
