#pragma once

#include "types.hpp"
#include "physics_sensor_acquisition_protocol.hpp"
#include <array>
#include <cmath>
#include <optional>
#include <type_traits>

namespace native_completed_state {

struct SourceIdentity {
    uint64_t epoch{},clock_domain{},generation{};
    physics_sim::acquisition::BootId boot{};
    bool operator==(const SourceIdentity&)const=default;
    bool valid()const{return epoch&&clock_domain&&generation&&boot!=physics_sim::acquisition::BootId{};}
};

// Preparatory read-only cache, NOT a consumer/admission policy. One estimator
// loop owns it; bus/control threads must not share mutable access. Fixed storage,
// no locks, source callbacks, interpolation, forecasting or timestamp renewal.
class BaseCache {
public:
    static constexpr std::size_t Capacity=4;
    static constexpr uint64_t MaximumAgeUs=5000;
    enum class Store {Stored,Duplicate,Rejected};
    bool supportsSimulationControl()const noexcept{return false;}
    void clear(){active_=false;used_=next_=0;}
    bool begin(SourceIdentity source){
        clear();
        if(!source.valid()||source.epoch<=highest_epoch_)return false;
        highest_epoch_=source.epoch;source_=source;active_=true;return true;
    }
    Store store(const SourceIdentity& source,const RobotState& base){
        if(!active_||source!=source_||!validBase(base)){clear();return Store::Rejected;}
        if(used_){
            const auto& last=history_[(next_+Capacity-1)%Capacity];
            if(base.timestamp_us.value==last.timestamp_us.value&&base.sample_id==last.sample_id){
                // An exact duplicate cannot replace or renew the original.
                if(signature(base)!=signature(last)||base.foot_contacts!=last.foot_contacts||
                   base.joint_stiffness_valid!=last.joint_stiffness_valid){clear();return Store::Rejected;}
                return Store::Duplicate;
            }
            if(base.timestamp_us.value<=last.timestamp_us.value||base.sample_id<=last.sample_id){clear();return Store::Rejected;}
        }
        history_[next_]=base;next_=(next_+1)%Capacity;
        if(used_<Capacity)++used_;
        return Store::Stored;
    }
    std::optional<RobotState> find(const SourceIdentity& source,uint64_t query,uint64_t now)const{
        if(!active_||source!=source_||!query||query>now||now-query>MaximumAgeUs)return {};
        for(std::size_t i=0;i<used_;++i)
            if(history_[i].timestamp_us.value==query)return history_[i];
        return {}; // No nearest/latest-state substitution.
    }
    std::size_t size()const{return used_;}
private:
    static_assert(std::is_trivially_copyable_v<RobotState>,"Cache snapshots must remain bounded value copies");
    static std::array<double,12+3*kNumLegs*kJointsPerLeg> signature(const RobotState& base){
        std::array<double,12+3*kNumLegs*kJointsPerLeg> values{};std::size_t n=0;
        const auto& b=base.body_twist_state;
        for(const auto& v:{b.body_trans_m.raw(),b.body_trans_mps.raw(),b.twist_pos_rad.raw(),b.twist_vel_radps.raw()})
            for(double x:{v.x,v.y,v.z})values[n++]=x;
        for(std::size_t leg=0;leg<kNumLegs;++leg)for(std::size_t joint=0;joint<kJointsPerLeg;++joint){
            values[n++]=base.leg_states[leg].joint_state[joint].pos_rad.value;
            values[n++]=base.leg_states[leg].joint_state[joint].vel_radps.value;
            values[n++]=base.joint_stiffness_valid[leg]?base.joint_stiffness_nm_per_rad[leg][joint]:0.;
        }
        return values;
    }
    static bool validBase(const RobotState& base){
        if(!base.bus_ok||!base.valid||!base.has_body_twist_state||!base.sample_id||base.timestamp_us.isZero()||
           !base.estimation_evidence.simulated||base.probabilistic_control.applied)return false;
        for(const auto& quality:base.joint_state_quality)
            if(!quality.position_valid||!quality.velocity_valid||quality.source!=JointStateSource::Simulated)return false;
        for(double x:signature(base))if(!std::isfinite(x))return false;
        return true;
    }
    std::array<RobotState,Capacity> history_{};SourceIdentity source_{};
    std::size_t used_{},next_{};uint64_t highest_epoch_{};bool active_{};
};

} // namespace native_completed_state
