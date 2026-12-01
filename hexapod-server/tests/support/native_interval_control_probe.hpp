#pragma once
#include "physics_sim_estimator.hpp"
#include "observation/physics_interval_source.hpp"
#include "probabilistic_control_settings.hpp"
#include <algorithm>
#include <functional>
#include <array>
#ifndef NATIVE_INTERVAL_PROBE_PINNED
#define NATIVE_INTERVAL_PROBE_PINNED 0
#endif

// TEST LOCAL, default off. A distinct, explicitly delayed feedback policy; not
// the point-profile SimulationAid and not a production source capability.
// The mixed-state comparator retains the transport/base timestamp. The coherent
// comparator restores the actual cached base sample at the completed query;
// current raw gyro stays an independently timestamped safety channel. Neither
// comparator forecasts, renews acquisition or alters the completed posterior.
class NativeIntervalControlProbe final:public IEstimator {
public:
    NativeIntervalControlProbe(std::shared_ptr<probabilistic_observer::PhysicsIntervalInputSource> source,
        std::function<probabilistic_observation::Snapshot()> observation,bool enabled=false,unsigned components=7,bool atomic_current=false,bool variable_lag=false,uint64_t max_state_lag_us=10000,bool coherent_base=false)
        :source_(std::move(source)),observation_(std::move(observation)),enabled_(enabled),components_(components),atomic_current_(atomic_current),variable_lag_(variable_lag),coherent_base_(coherent_base),max_state_lag_us_(max_state_lag_us){}
    void configure(const control_config::FusionConfig& c)override{base_.configure(c);}
    void reset()override{base_.reset();epoch_=query_=last_now_=history_epoch_=0;consistent_=0;armed_=false;clearHistory();}
    bool armed()const{return armed_;}
    RobotState update(const RobotState& raw)override{
        auto est=base_.update(raw);if(!enabled_)return est;
        auto& d=est.probabilistic_control;d={};d.enabled=true;d.completed_delayed_state=!atomic_current_;
        d.policy=coherent_base_?"native_coherent_completed_state_probe_v1":variable_lag_?"native_variable_lag_completed_state_probe_v1":
            atomic_current_?"native_atomic_completed_state_probe_v1":"native_completed_delayed_state_probe_v1";
        d.component_evidence="native_conditional_combined_200_20261105_marginals";
        const auto reject=[&](const char* reason){consistent_=0;d.reason=reason;est.valid=false;est.has_valid_flag=true;return est;};
        if(!NATIVE_INTERVAL_PROBE_PINNED)return reject("changed_component_evidence");
        if(!components_||components_>7)return reject("invalid_component_selection");
        if(variable_lag_&&atomic_current_)return reject("conflicting_time_policies");
        if(coherent_base_&&!variable_lag_)return reject("coherent_base_requires_bounded_lag");
        if(variable_lag_&&(!max_state_lag_us_||max_state_lag_us_>10000))return reject("invalid_completed_lag_budget");
        if(!source_||!source_->includesRangeFlow()||!observation_)return reject("requires_native_full_acquisition");
        const auto expected=[] {auto m=probabilistic_control::qualifiedSyntheticModel();m.gravity=9.81;return m;}();
        const auto& m=source_->model();
        if(m.gravity!=expected.gravity||m.range_sd!=expected.range_sd||m.range_bias_sd!=expected.range_bias_sd||
           m.flow_sd!=expected.flow_sd||m.accel_process_density!=expected.accel_process_density||m.camera!=expected.camera||
           m.sonar!=expected.sonar||m.persistent_sd!=expected.persistent_sd||m.white!=expected.white)return reject("unreviewed_model");
        const auto stats=source_->stats();
        if(stats.losses||!stats.native_generation||stats.native_boot==physics_sim::acquisition::BootId{}){clearHistory();return reject("native_source_unavailable");}
        if(!raw.bus_ok||!raw.valid||!est.valid||!raw.estimation_evidence.simulated||!est.estimation_evidence.simulated||
           !raw.has_body_twist_state||!est.has_body_twist_state||!raw.sample_id||!raw.timestamp_us.value)
            {clearHistory();return reject("base_or_bus_unavailable");}
        const auto now=raw.timestamp_us.value;
        if(now<last_now_){clearHistory();return reject("clock_reversal");}
        last_now_=now;
        if(coherent_base_){
            if(history_epoch_!=stats.epoch){clearHistory();history_epoch_=stats.epoch;}
            if(!history_size_||base_history_[(history_next_+3)%4].timestamp_us.value<now){
                base_history_[history_next_]=est;history_next_=(history_next_+1)%4;
                history_size_=std::min(std::size_t{4},history_size_+1);
            }
        }
        auto o=observation_();probabilistic_observation::refresh(o,now);
        if(!o.completed_interval||!o.completed_at_query||o.collection_allowance_us!=((atomic_current_||variable_lag_)?0:20000)||o.clock_domain!=source_->clockDomain()||
           o.epoch!=stats.epoch||o.estimate_us!=o.query_us||o.estimate_us>now||(!atomic_current_&&!variable_lag_&&now-o.estimate_us<20000)||
           o.completed_us>now||o.health!=probabilistic_observation::Health::Ready||!probabilistic_observation::finite(o)||
           ((components_&1)&&!o.height_available)||((components_&2)&&!o.velocity_available)||
           ((components_&4)&&!o.tilt_available))return reject("missing_or_stale_completed_state");
        if(atomic_current_&&(o.query_us!=now||stats.last_complete_us!=now||stats.last_delivered_us>now||
           o.data_ready_us||o.max_assimilated_end_us))return reject("missing_atomic_native_watermark");
        if(variable_lag_&&(now-o.estimate_us>max_state_lag_us_||o.query_us>stats.last_complete_us||stats.last_delivered_us>now||
           o.data_ready_us||o.max_assimilated_end_us))return reject("native_completed_lag_budget");
        if(coherent_base_){
            const auto end=base_history_.begin()+history_size_;
            const auto matching=std::find_if(base_history_.begin(),end,
                [&](const auto& state){return state.timestamp_us.value==o.estimate_us;});
            if(matching==end)return reject("missing_completed_base_state");
            const auto diagnostic=d;est=*matching;d=diagnostic;
            // Current raw gyro is an independent safety channel, not a delayed
            // kinematic field. Its own source/acquisition metadata is retained.
            est.imu=raw.imu;est.has_imu=raw.has_imu;
        }
        if(o.epoch<epoch_||(o.epoch==epoch_&&o.query_us<query_))return reject("reordered_completed_state");
        if(o.epoch!=epoch_){epoch_=o.epoch;query_=0;consistent_=0;}
        if(o.query_us>query_){query_=o.query_us;consistent_=std::min(3u,consistent_+1);}
        d.epoch=o.epoch;d.estimate_us=o.estimate_us;d.mapped_at_us=now;
        d.expires_at_us=std::min(o.imu_us+50000,o.estimate_us+50000);
        if(variable_lag_)d.expires_at_us=std::min(d.expires_at_us,o.estimate_us+max_state_lag_us_);
        if(components_&3)d.expires_at_us=std::min(d.expires_at_us,o.range_us+150000);
        if(components_&2)d.expires_at_us=std::min(d.expires_at_us,o.flow_us+50000);
        d.consistent_samples=consistent_;
        if(consistent_<3){d.reason="completed_state_warmup";est.valid=false;return est;}
        const auto& raw_body=raw.body_twist_state;auto& body=est.body_twist_state;
        for(double x:{raw_body.twist_pos_rad.x,raw_body.twist_pos_rad.y,raw_body.body_trans_m.z,
                      body.twist_pos_rad.x,body.twist_pos_rad.y,body.twist_pos_rad.z,body.body_trans_m.z})
            if(!std::isfinite(x))return reject("nonfinite_base");
        const auto R=Mat3::rotZ(body.twist_pos_rad.z)*Mat3::rotY(body.twist_pos_rad.y)*Mat3::rotX(body.twist_pos_rad.x);
        auto world=R*body.body_trans_mps.raw();
        for(double x:{world.x,world.y,world.z,raw_body.body_trans_mps.x,raw_body.body_trans_mps.y,raw_body.body_trans_mps.z})
            if(!std::isfinite(x))return reject("nonfinite_base_velocity");
        d.safety_roll_abs=std::max(std::abs(raw_body.twist_pos_rad.x),std::abs(body.twist_pos_rad.x));
        d.safety_pitch_abs=std::max(std::abs(raw_body.twist_pos_rad.y),std::abs(body.twist_pos_rad.y));
        d.safety_height_m=std::min(raw_body.body_trans_m.z,body.body_trans_m.z);
        d.safety_planar_speed=std::max(std::hypot(raw_body.body_trans_mps.x,raw_body.body_trans_mps.y),std::hypot(body.body_trans_mps.x,body.body_trans_mps.y));
        // Flat ground is declared at world z=0; the source owns the heading gauge.
        if(components_&1)body.body_trans_m.z=o.mean[0];
        if(components_&4){body.twist_pos_rad.x=o.tilt_rp[0];body.twist_pos_rad.y=o.tilt_rp[1];}
        const double c=std::cos(stats.initial_heading_rad),s=std::sin(stats.initial_heading_rad);
        if(components_&2){world.x=c*o.mean[1]-s*o.mean[2];world.y=s*o.mean[1]+c*o.mean[2];}
        const auto mapped=(Mat3::rotZ(body.twist_pos_rad.z)*Mat3::rotY(body.twist_pos_rad.y)*Mat3::rotX(body.twist_pos_rad.x)).transpose()*world;
        body.body_trans_mps=VelocityMps3{mapped.x,mapped.y,mapped.z};
        if(components_&2){est.estimation_evidence.planar_velocity_measured=false;est.estimation_evidence.planar_velocity_aided=true;}
        d.height=components_&1;d.velocity=components_&2;d.tilt=components_&4;d.applied=true;
        d.reason="experimental_delayed_completed_feedback";armed_=true;
        return est;
    }
private:
    PhysicsSimEstimator base_;std::shared_ptr<probabilistic_observer::PhysicsIntervalInputSource> source_;
    std::function<probabilistic_observation::Snapshot()> observation_;const bool enabled_;const unsigned components_;const bool atomic_current_,variable_lag_,coherent_base_;
    const uint64_t max_state_lag_us_;
    uint64_t epoch_{},query_{},last_now_{};unsigned consistent_{};bool armed_{};
    void clearHistory(){history_size_=history_next_=0;}
    uint64_t history_epoch_{};std::array<RobotState,4> base_history_{};std::size_t history_size_{},history_next_{};
};
