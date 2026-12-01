#pragma once
#include "observation/probabilistic_observer.hpp"
#include <algorithm>
#include <vector>

namespace probabilistic_observer {
// Scheduling only: do not forecast, change a measurement, or infer calibration.
// The fixed source delivery bound and acquisition cadence are part of this
// explicit profile. Violating either fences the epoch instead of falling back.
class CompletedEndpointCollection {
public:
    static constexpr uint64_t AllowanceUs=20000,PeriodUs=5000;
    static constexpr size_t Capacity=64;
    struct Group {uint64_t query{},ready{},max_assimilated{};std::vector<Event> events;};
private:
    uint64_t start_{},next_{},last_arrival_{};bool blocked_{true};std::vector<Event> pending_;
    bool reject(){blocked_=true;pending_.clear();return false;}
public:
    CompletedEndpointCollection(){pending_.reserve(Capacity);}
    bool reset(uint64_t start){
        pending_.clear();start_=next_=start;last_arrival_=0;
        blocked_=!start||start>uint64_t(INT64_MAX)-AllowanceUs;
        return !blocked_;
    }
    void invalidate(){reject();}
    bool submit(const Event& e,uint64_t now){
        if(blocked_)return false;
        if(size_t(e.kind)>2||!e.sequence||e.start_us<start_||e.end_us<start_||e.end_us<e.start_us||e.delivered_us<e.end_us||
           e.delivered_us>now||e.delivered_us-e.end_us>AllowanceUs||e.delivered_us<last_arrival_||
           e.end_us<next_||pending_.size()>=Capacity)return reject();
        const uint64_t period=e.kind==Kind::Imu?PeriodUs:e.kind==Kind::Range?100000:20000;
        const bool seed=e.kind==Kind::Imu&&e.end_us==start_&&e.start_us==start_;
        if((e.end_us-start_)%period||e.sequence!=(e.end_us-start_)/period+(e.kind==Kind::Flow?0:1)||
           (e.kind==Kind::Range?e.start_us!=e.end_us:!seed&&(e.end_us<period||e.start_us!=e.end_us-period)))return reject();
        for(double v:e.values)if(!std::isfinite(v))return reject();
        pending_.push_back(e);last_arrival_=e.delivered_us;return true;
    }
    // Call only after draining the bounded source read for this tick. A new
    // same/older-endpoint packet after release is not silently assimilated into
    // an already published, fixed-cutoff result (including delayed duplicates).
    std::optional<Group> release(uint64_t now){
        if(blocked_||now<next_||now-next_<AllowanceUs)return {};
        if(now-next_>50000||next_>uint64_t(INT64_MAX)-AllowanceUs-PeriodUs){reject();return {};}
        Group out;out.query=next_;out.ready=next_+AllowanceUs;
        bool have_imu=false;
        for(const auto& e:pending_)if(e.end_us<=next_){
            if(e.delivered_us>out.ready){reject();return {};}
            have_imu=have_imu||(e.kind==Kind::Imu&&e.end_us==next_);
            out.events.push_back(e);out.events.back().delivered_us=out.ready;
            out.max_assimilated=std::max(out.max_assimilated,e.end_us);
        }
        if(!have_imu){reject();return {};}
        pending_.erase(std::remove_if(pending_.begin(),pending_.end(),[&](const auto& e){return e.end_us<=next_;}),pending_.end());
        next_+=PeriodUs;return out;
    }
    bool blocked()const{return blocked_;}
    size_t pending()const{return pending_.size();}
};
} // namespace probabilistic_observer
