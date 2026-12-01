#pragma once
#include "practical_probabilistic_filter.hpp"
#include <memory>
#include <optional>

// DEVELOPMENT ONLY. Explicit lifecycle around the reduced filter, not a live
// source adapter, RobotRuntime selector, publication contract or control grant.
namespace practical_probabilistic {
enum class SessionProfile {DeclaredSynthetic,UnknownPhysical};
class Session {
    Model model_;
    std::unique_ptr<Filter> filter_;
    uint64_t epoch_{},start_{},last_query_{},last_acquisition_{},host_floor_{};
    std::array<uint64_t,3> fresh_ids_{};
    std::array<unsigned,3> fresh_counts_{};
    bool blocked_{true};
public:
    explicit Session(Model model):model_(model){}
    bool reset(uint64_t epoch,uint64_t start,SessionProfile profile){
        // Even an unsupported reset attempt revokes the old session. Epochs
        // are fenced prospectively; the caller cannot roll back to an old one.
        blocked_=true;filter_.reset();fresh_ids_={};fresh_counts_={};
        const bool increasing=epoch>epoch_;
        epoch_=std::max(epoch_,epoch);
        if(!increasing||!start||start<host_floor_||profile!=SessionProfile::DeclaredSynthetic)return false;
        try{filter_=std::make_unique<Filter>(start,model_);}catch(const std::exception&){return false;}
        start_=last_acquisition_=host_floor_=start;last_query_=0;blocked_=false;
        return true;
    }
    bool submit(uint64_t epoch,const Event& event){
        if(epoch!=epoch_){blocked_=true;return false;}
        if(blocked_||!filter_)return false;
        // A complete unsupported acquisition gap cannot be repaired by merely
        // receiving one fresh sample. Keep the old state quarantined until an
        // explicit new-epoch reset; do not assume rest or extrapolate the gap.
        if(event.end>last_acquisition_&&event.end-last_acquisition_>50000){blocked_=true;return false;}
        if(!filter_->submit(event))return false;
        last_acquisition_=std::max(last_acquisition_,event.end);
        const auto kind=size_t(event.kind);
        const uint64_t maximum_age=event.kind==Kind::Range?150000:50000;
        if(event.end>=start_&&event.delivered-event.end<=maximum_age&&event.sequence>fresh_ids_[kind]){
            fresh_ids_[kind]=event.sequence;
            fresh_counts_[kind]=std::min(3U,fresh_counts_[kind]+1);
        }
        return true;
    }
    std::optional<State> snapshot(uint64_t query){
        if(blocked_||!filter_||query<start_||(last_query_&&query<=last_query_))return std::nullopt;
        last_query_=query;host_floor_=std::max(host_floor_,query);
        try{return filter_->snapshot(query);}catch(const std::exception&){return std::nullopt;}
    }
    bool initialized(uint64_t now,bool range,bool flow)const{
        return !blocked_&&filter_&&now>=start_&&now-start_>=250000&&fresh_counts_[0]>=2&&
               (!range||fresh_counts_[1]>=3)&&(!flow||fresh_counts_[2]>=2);
    }
    bool heightReady(uint64_t now)const{return initialized(now,true,false)&&filter_->heightHealthy(now);}
    bool velocityReady(uint64_t now)const{return initialized(now,true,true)&&filter_->velocityHealthy(now);}
    bool tiltReady(uint64_t now)const{return initialized(now,false,false)&&filter_->tiltHealthy(now);}
    bool requiresRestart()const{return blocked_;}
    void invalidate(){blocked_=true;}
    uint64_t epoch()const{return epoch_;}
    size_t retained()const{return filter_?filter_->retained():0;}
    size_t applications()const{return filter_?filter_->applications():0;}
};
} // namespace practical_probabilistic
