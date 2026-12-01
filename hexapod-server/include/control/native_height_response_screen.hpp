#pragma once
#include "native_motion_tracking_screen.hpp"
#include <array>
#include <utility>

// Development-only command response, NOT a height estimate or uncertainty
// transform. The original completed-state mean, timestamps and raw safety stay
// intact. Only the height-hold correction sent to foot planning is smoothed.
inline bool nativeHeightResponseSelected() {
    static const bool selected=[] {
        const char* value=std::getenv("HEXAPOD_NATIVE_HEIGHT_RESPONSE_SCREEN");
        return value&&std::strcmp(value,"1")==0;
    }();
    return selected;
}

inline bool nativeHeightReferenceSelected() {
    static const bool selected=[] {
        const char* value=std::getenv("HEXAPOD_NATIVE_HEIGHT_REFERENCE_SCREEN");
        return value&&std::strcmp(value,"1")==0;
    }();
    return selected;
}

class NativeHeightResponseScreen {
public:
    explicit NativeHeightResponseScreen(double tau_s=.10):tau_s_(tau_s){}
    void reset(){epoch_=time_=0;output_=0;}
    double update(const RobotState& state,double correction,uint64_t now,bool selected){
        if(!selected||!nativeMotionTrackingEvidence(state)||!state.probabilistic_control.height||
           !now||now<state.timestamp_us.value||now>state.probabilistic_control.expires_at_us||
           !std::isfinite(correction)||!std::isfinite(tau_s_)||tau_s_<=0){reset();return correction;}
        if(epoch_!=state.probabilistic_control.epoch||!time_||now<=time_||now-time_>50000){
            epoch_=state.probabilistic_control.epoch;time_=now;output_=correction;return output_;
        }
        const double dt=double(now-time_)*1e-6;
        output_+=(-std::expm1(-dt/tau_s_))*(correction-output_);
        time_=now;return output_;
    }
private:
    const double tau_s_;uint64_t epoch_{},time_{};double output_{};
};

// Test-local map-to-continuous-control-frame transport. A posterior height
// correction moves a previously estimated contact anchor by the same amount;
// actual body heave does not. Uses the existing retained base vertical velocity
// in this synthetic profile, NOT a new measurement or a physical qualification.
class NativeHeightReferenceTransport {
public:
    struct Update {bool active{},clear{};double shift_m{},geometry_height_m{};};
    void reset(){epoch_=time_=last_now_=0;height_=vertical_speed_=0;used_=0;}
    Update update(const RobotState& state,uint64_t now,bool selected){
        const auto query=state.probabilistic_control.estimate_us;
        const auto sampled=state.timestamp_us.value;
        if(!selected||!nativeMotionTrackingEvidence(state)||!state.probabilistic_control.height||
           !now||!query||query>sampled||now<sampled||now>state.probabilistic_control.expires_at_us){
            const bool clear=used_!=0;reset();return {false,clear,0};
        }
        const auto& b=state.body_twist_state;
        const auto rotation=Mat3::rotZ(b.twist_pos_rad.z)*Mat3::rotY(b.twist_pos_rad.y)*Mat3::rotX(b.twist_pos_rad.x);
        const double height=b.body_trans_m.z,vertical=(rotation*b.body_trans_mps.raw()).z;
        if(!std::isfinite(height)||!std::isfinite(vertical)){reset();return {false,true,0};}
        if(epoch_!=state.probabilistic_control.epoch||(last_now_&&(now<=last_now_||now-last_now_>50000))){
            reset();epoch_=state.probabilistic_control.epoch;
        }
        last_now_=now;
        if(used_&&sampled<velocities_[used_-1].first){reset();return {false,true,0};}
        if(!used_||sampled>velocities_[used_-1].first){
            if(used_==velocities_.size()){
                for(std::size_t i=1;i<used_;++i)velocities_[i-1]=velocities_[i];
                --used_;
            }
            velocities_[used_++]={sampled,vertical};
        }
        // H belongs to the original completed query, not this bus tick. Do
        // not integrate today's vertical speed over yesterday's height span.
        bool matched=false;double query_vertical=0;std::size_t query_index=0;
        for(std::size_t i=0;i<used_;++i)if(velocities_[i].first==query){matched=true;query_index=i;query_vertical=velocities_[i].second;break;}
        if(!matched){time_=0;return {false,true,0};}
        // Current joint FK needs geometry at its own sample time. Reconstruct
        // only the already observed q..sampled vertical displacement; never
        // retag the posterior or extrapolate beyond the last velocity sample.
        double geometry_height=height;
        for(std::size_t i=query_index+1;i<used_;++i){
            if(velocities_[i].first-velocities_[i-1].first!=5000){time_=0;return {false,true,0};}
            geometry_height+=.5*(velocities_[i-1].second+velocities_[i].second)*.005;
        }
        if(!time_||query<time_||query-time_>50000){
            time_=query;height_=height;vertical_speed_=query_vertical;
            return {true,true,0,geometry_height};
        }
        const double physical_heave=.5*(vertical_speed_+query_vertical)*double(query-time_)*1e-6;
        const double shift=height-height_-physical_heave;
        time_=query;height_=height;vertical_speed_=query_vertical;return {true,false,shift,geometry_height};
    }
private:
    uint64_t epoch_{},time_{},last_now_{};double height_{},vertical_speed_{};
    std::array<std::pair<uint64_t,double>,8> velocities_{};std::size_t used_{};
};
