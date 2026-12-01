#include "observation/physics_interval_source.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace probabilistic_observer {
PhysicsIntervalInputSource::PhysicsIntervalInputSource(Model model,uint64_t domain,bool range_flow)
    :model_(model),domain_(domain),range_flow_(range_flow){
    if(!domain||!std::isfinite(model.gravity)||model.gravity<9||model.gravity>10)
        throw std::invalid_argument("native IMU source requires explicit clock domain and gravity");
    if(range_flow&&(!physics_sim::acquisition::valid_mount(model.camera)||!physics_sim::acquisition::valid_mount(model.sonar)))
        throw std::invalid_argument("native sensor source requires finite declared mounts");
}
Settings PhysicsIntervalInputSource::settings()const{
    Settings s;s.enabled=s.tilt99_observation=s.collect_interval_endpoints=true;
    s.profile=Profile::DeclaredSyntheticCompletedInterval;s.model=model_;return s;
}
Message PhysicsIntervalInputSource::tag(Message m)const{
    m.epoch=epoch_;m.clock_domain=domain_;m.imu_source=ImuSourceKind::PhysicsSimulation;
    m.acceleration_operator=ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom;return m;
}
bool PhysicsIntervalInputSource::rejectLocked(){
    queue_.clear();sourceLost();return false;
}
bool PhysicsIntervalInputSource::beginEpoch(uint64_t epoch){
    std::lock_guard lock(mutex_);const bool increasing=epoch>maximum_epoch_;maximum_epoch_=std::max(maximum_epoch_,epoch);
    queue_.clear();last_.reset();last_sensors_.reset();start_=last_end_=0;reported_=false;
    if(!increasing){sourceLost();return false;}
    epoch_=epoch;stats_.epoch=epoch;lost_=false;return true;
}
bool PhysicsIntervalInputSource::publishNativeImu(const NativeImuAcquisition& a)noexcept{
    return publish(a,nullptr);
}
bool PhysicsIntervalInputSource::publishNativeAcquisition(const NativeImuAcquisition& a,
    const physics_sim::acquisition::Reply& sensors)noexcept{return publish(a,&sensors);}
bool PhysicsIntervalInputSource::publish(const NativeImuAcquisition& a,const physics_sim::acquisition::Reply* sensors)noexcept{
    try{
        std::unique_lock lock(mutex_,std::try_to_lock);
        if(!lock.owns_lock()){sourceLost();return false;}
        if(lost_)return false;
        if(range_flow_!=bool(sensors))return rejectLocked();
        if(!a.valid||!a.native_sequence||a.clock_domain!=domain_||a.source!=ImuSourceKind::PhysicsSimulation||
           a.op!=ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom||!a.start_us||a.end_us<a.start_us||
           a.end_us-a.start_us!=5000||a.end_us>uint64_t(INT64_MAX)-20000||a.delivered_us<a.end_us||
           a.delivered_us-a.end_us>20000)return rejectLocked();
        for(const auto* v:{&a.rpy,&a.gyro,&a.specific_force,&a.world_gravity})
            for(double x:*v)if(!std::isfinite(x))return rejectLocked();
        if(std::abs(a.world_gravity[0])>1e-5||std::abs(a.world_gravity[1])>1e-5||
           std::abs(a.world_gravity[2]+model_.gravity)>1e-5)return rejectLocked();
        if(last_&&a.native_sequence==last_->native_sequence){
            if(a==*last_&&(!sensors||(last_sensors_&&std::memcmp(sensors,&*last_sensors_,sizeof(*sensors))==0))){
                ++stats_.duplicates;return true;
            }
            return rejectLocked();
        }
        if(last_&&(a.native_sequence<last_->native_sequence||a.start_us!=last_end_||a.delivered_us<last_->delivered_us))
            return rejectLocked();
        const bool seed=!last_;
        bool have_range=false,have_flow=false;
        if(sensors){
            namespace s=physics_sim::acquisition;s::Reply decoded;
            if(!s::decode_reply(sensors,sizeof(*sensors),decoded)||sensors->status!=s::Status::Ok||
               sensors->session!=domain_||sensors->step!=a.native_sequence||
               sensors->endpoint_us!=(seed?0:a.end_us-start_))return rejectLocked();
            if(last_sensors_&&(sensors->boot!=last_sensors_->boot||sensors->generation!=last_sensors_->generation))return rejectLocked();
            have_range=sensors->range==s::Validity::Valid;have_flow=sensors->flow==s::Validity::Valid;
            // The fixed flat/static profile has no no-echo or moving-surface
            // likelihood. Fence it explicitly; do not invent a floor reading.
            if((sensors->range!=s::Validity::Absent&&!have_range)||
               (sensors->flow!=s::Validity::Absent&&!have_flow))return rejectLocked();
        }
        if(queue_.size()+(seed?2:1)+have_range+have_flow>Capacity)return rejectLocked();
        if(seed){
            // The first complete native interval seeds endpoint context only;
            // no unobserved earlier velocity/position increment is invented.
            start_=a.end_us;initial_yaw_=a.rpy[2];stats_.initial_heading_rad=initial_yaw_;
            queue_.push_back(tag({Message::Type::Reset,epoch_,start_,{}}));
        }
        Event e;e.kind=Kind::Imu;e.sequence=(a.end_us-start_)/5000+1;
        e.start_us=seed?a.end_us:a.start_us;e.end_us=a.end_us;e.delivered_us=a.delivered_us;
        for(size_t k=0;k<3;++k){e.values[k]=a.rpy[k];e.values[k+3]=a.gyro[k];e.values[k+6]=a.specific_force[k];}
        e.values[2]=std::remainder(a.rpy[2]-initial_yaw_,2*std::acos(-1.));
        queue_.push_back(tag({Message::Type::Event,epoch_,0,e}));
        if(have_range){
            Event r;r.kind=Kind::Range;r.sequence=(a.end_us-start_)/100000+1;
            r.start_us=r.end_us=a.end_us;r.delivered_us=a.delivered_us;r.values[0]=sensors->distance_m;
            queue_.push_back(tag({Message::Type::Event,epoch_,0,r}));++stats_.ranges;
        }
        if(have_flow){
            Event f;f.kind=Kind::Flow;f.sequence=(a.end_us-start_)/20000;
            f.start_us=a.end_us-20000;f.end_us=a.end_us;f.delivered_us=a.delivered_us;
            f.values[0]=sensors->image_motion_rad[0];f.values[1]=sensors->image_motion_rad[1];
            queue_.push_back(tag({Message::Type::Event,epoch_,0,f}));++stats_.exposures;
            for(size_t i=0;i<2;++i)stats_.peak_trapezoid_right_gap_rad[i]=
                std::max(stats_.peak_trapezoid_right_gap_rad[i],std::abs(sensors->trapezoid_minus_right_rad[i]));
        }
        if(sensors){last_sensors_=*sensors;stats_.native_boot=sensors->boot;stats_.native_generation=sensors->generation;}
        last_=a;last_end_=a.end_us;stats_.last_complete_us=a.end_us;stats_.last_delivered_us=a.delivered_us;
        ++stats_.published;stats_.queue_peak=std::max(stats_.queue_peak,queue_.size());return true;
    }catch(...){sourceLost();return false;}
}
std::optional<Message> PhysicsIntervalInputSource::tryTake(uint64_t now)noexcept{
    if(lost_){if(!reported_.exchange(true))return Message{Message::Type::SourceLost,0,0,{}};return {};}
    std::unique_lock lock(mutex_,std::try_to_lock);if(!lock.owns_lock())return {};
    if(queue_.empty())return {};
    if(queue_.front().type==Message::Type::Reset&&queue_.front().start_us>now)return {};
    if(queue_.front().type==Message::Type::Event&&queue_.front().event.delivered_us>now)return {};
    auto m=queue_.front();queue_.pop_front();return m;
}
PhysicsIntervalInputSource::Stats PhysicsIntervalInputSource::stats()const{
    std::lock_guard lock(mutex_);auto out=stats_;out.losses=losses_.load();
    out.native_available=!lost_&&last_.has_value()&&last_sensors_.has_value();return out;
}
std::optional<PhysicsIntervalInputSource::Stats> PhysicsIntervalInputSource::tryStats()const{
    std::unique_lock lock(mutex_,std::try_to_lock);
    if(!lock.owns_lock())return {};
    auto out=stats_;out.losses=losses_.load();
    out.native_available=!lost_&&last_.has_value()&&last_sensors_.has_value();return out;
}
} // namespace probabilistic_observer
