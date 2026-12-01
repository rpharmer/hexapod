#pragma once
#include "practical_interval_imu.hpp"
#include "sensors/imu_source.hpp"
#include <memory>

namespace practical_interval {
// Acquisition-domain lifecycle. No RobotState,
// wire capability or control grant. A past completed state is NOT relabelled as
// a prediction at the query time, even when it is recent enough to display.
struct Observation {
    p::State state{};uint64_t epoch{},clock_domain{},requested_us{},input_revision{};
    bool current_complete{},height_observable{},velocity_observable{},tilt_observable{};
    bool uncertainty_qualified{},control_authority{};
};
class Session {
    p::Model model_;std::unique_ptr<Filter> filter_;
    uint64_t epoch_{},clock_{},start_{},floor_{},last_query_{},last_query_revision_{},last_acquisition_{};
    std::array<uint64_t,3> ids_{};std::array<unsigned,3> counts_{};bool blocked_{true};
public:
    explicit Session(p::Model model):model_(model){}
    bool reset(uint64_t epoch,uint64_t start,uint64_t clock,ImuSourceKind source,ImuAccelerationOperator op){
        blocked_=true;filter_.reset();ids_={};counts_={};const bool increasing=epoch>epoch_;epoch_=std::max(epoch_,epoch);
        if(!increasing||!start||start<floor_||!clock||source!=ImuSourceKind::PhysicsSimulation||
            op!=ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom)return false;
        try{filter_=std::make_unique<Filter>(start,model_);}catch(const std::exception&){return false;}
        start_=floor_=last_acquisition_=start;clock_=clock;last_query_=last_query_revision_=0;blocked_=false;return true;
    }
    bool submit(uint64_t epoch,uint64_t clock,const p::Event& event){
        if(blocked_||!filter_)return false;
        if(epoch!=epoch_||clock!=clock_||(event.end>last_acquisition_&&event.end-last_acquisition_>50000)){
            blocked_=true;return false;
        }
        if(!filter_->submit(event)){blocked_=true;return false;}
        last_acquisition_=std::max(last_acquisition_,event.end);const auto kind=size_t(event.kind);
        if(event.sequence>ids_[kind]&&event.delivered-event.end<=(event.kind==p::Kind::Range?150000:50000)){
            ids_[kind]=event.sequence;counts_[kind]=std::min(3U,counts_[kind]+1);
        }
        return true;
    }
    std::optional<Observation> snapshot(uint64_t query){
        if(blocked_||!filter_)return {};
        if(query<floor_||(last_query_&&query<last_query_)){blocked_=true;return {};}
        if(query>filter_->completedThrough()&&query-filter_->completedThrough()>50000){blocked_=true;return {};}
        if(!hasUpdate(query))return {};
        floor_=last_query_=query;last_query_revision_=filter_->revision();
        try{
            Observation out;out.state=filter_->snapshot(query);out.epoch=epoch_;out.clock_domain=clock_;out.requested_us=query;
            out.input_revision=filter_->revision();
            out.current_complete=out.state.time==query;
            const auto fresh=[&](uint64_t t,uint64_t maximum){return t&&t<=out.state.time&&query-t<=maximum;};
            const bool ready=query>=start_&&query-start_>=250000&&counts_[0]>=2&&fresh(out.state.imu,50000);
            // These name available data, not calibrated intervals or authority.
            // Past-state observations remain display/replay evidence only.
            out.tilt_observable=out.current_complete&&ready;
            out.height_observable=out.current_complete&&ready&&counts_[1]>=3&&fresh(out.state.range,150000);
            out.velocity_observable=out.height_observable&&counts_[2]>=2&&fresh(out.state.flow,50000);
            return out;
        }catch(const std::exception&){return {};}
    }
    void sourceLost(){blocked_=true;}
    bool hasUpdate(uint64_t query)const{return filter_&&(query!=last_query_||filter_->revision()!=last_query_revision_);}
    bool requiresRestart()const{return blocked_;}
    uint64_t epoch()const{return epoch_;}
    size_t retained()const{return filter_?filter_->retained():0;}
    size_t applications()const{return filter_?filter_->applications():0;}
};
} // namespace practical_interval
