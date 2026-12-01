#pragma once
#include "telemetry_publisher.hpp"
#include "utils/observation_worker.hpp"

namespace telemetry {
enum class PracticalSourceProvenance { Unknown, DeclaredSyntheticContract, Native };
struct BoundedPracticalSourceSettings {
    bool enabled{false};
    PracticalSourceProvenance provenance{PracticalSourceProvenance::Unknown};
    uint64_t episode_start_us{};
    server_shadow::WorkerClock clock{};
};
enum class PracticalPublication { Accepted, Disabled, Busy, Rejected, Stopped };

// A cache/admission boundary, not a filter or live sensor adapter. One producer,
// concurrent nonblocking readers. No hardware, RobotState or control callbacks.
// One instance represents ONE bounded episode; it cannot reset/re-arm itself.
// Declaring provenance is a trusted producer obligation, not inferred from data
// or from a JSON qualification report. Native data cannot use this contract.
class BoundedPracticalObservationSource final:public IPracticalLocalObservationSource {
public:
    explicit BoundedPracticalObservationSource(BoundedPracticalSourceSettings settings={}) :settings_(settings){
        if(!settings_.clock.read)throw std::invalid_argument("observation source needs a clock");
        if(settings_.enabled&&(!settings_.episode_start_us||settings_.episode_start_us>UINT64_MAX-6000000))
            throw std::invalid_argument("invalid bounded observation episode");
    }
    PracticalPublication publish(const PracticalLocalObservation& value) noexcept {
        if(stopped_.load())return PracticalPublication::Stopped;
        if(!admitted())return PracticalPublication::Disabled;
        try{
            std::unique_lock lock(mutex_,std::try_to_lock);
            if(!lock.owns_lock()){invalidate();return PracticalPublication::Busy;}
            // A cache loss fence cannot be cleared by publishing an older copy.
            const auto generation=barrier_.load();
            const auto now=settings_.clock.now();
            if(!clockValid(now)||fault_.load()||stopped_.load())return PracticalPublication::Rejected;
            auto current=value;
            const hexapod::practical_observation::HeadingTiming input_timing{value.estimate_time_us,value.oldest_fast_time_us,value.oldest_range_time_us,
                value.age_us,value.range_age_us,value.sequence,value.epoch,value.exposure_us};
            const bool input_time_valid=hexapod::practical_observation::consistent(input_timing)&&
                value.oldest_fast_time_us+value.age_us<=now&&now>=value.oldest_range_time_us;
            if(input_time_valid){current.age_us=now-value.oldest_fast_time_us;current.range_age_us=now-value.oldest_range_time_us;}
            if(!value.block_regions||value.block_regions->episode_start_us!=settings_.episode_start_us||!input_time_valid||
               !valid(current,now)||value.sequence<=last_sequence_||
               (last_estimate_&&value.estimate_time_us<=last_estimate_)){
                cached_.reset();++rejected_;return PracticalPublication::Rejected;
            }
            cached_=std::move(current);last_sequence_=value.sequence;last_estimate_=value.estimate_time_us;
            published_generation_=generation;++publications_;return PracticalPublication::Accepted;
        }catch(...){invalidate();return PracticalPublication::Rejected;}
    }
    // Worker queue pressure, cancellation, loss and unavailable results must
    // explicitly fence the cached output. A later genuinely new result may
    // recover only inside this SAME episode, epoch and calibration contract.
    void invalidate() noexcept {barrier_.fetch_add(1);}
    void stop() noexcept {stopped_.store(true);invalidate();}
    std::optional<PracticalLocalObservation> trySnapshotObservation() noexcept override {
        if(!admitted()||stopped_.load())return std::nullopt;
        try{
            std::unique_lock lock(mutex_,std::try_to_lock);
            if(!lock.owns_lock()||!cached_)return std::nullopt;
            auto out=*cached_;const auto now=settings_.clock.now();
            if(!clockValid(now)||fault_.load()||stopped_.load())return std::nullopt;
            if(now<out.oldest_fast_time_us||now<out.oldest_range_time_us)return std::nullopt;
            out.age_us=now-out.oldest_fast_time_us;out.range_age_us=now-out.oldest_range_time_us;
            if(published_generation_!=barrier_.load()){out.available=false;out.reason="worker_unavailable";}
            else if(now<settings_.episode_start_us||now-settings_.episode_start_us>6000000){out.available=false;out.reason="episode_scope_expired";}
            else if(!valid(out,now)){out.available=false;out.reason="stale_or_invalid_region";}
            // Recheck fences after copying/validation; no cached resurrection.
            if(stopped_.load()||fault_.load())return std::nullopt;
            if(published_generation_!=barrier_.load()){out.available=false;out.reason="worker_unavailable";}
            return out;
        }catch(...){invalidate();return std::nullopt;}
    }
    uint64_t publications()const noexcept{return publications_.load();}
    uint64_t rejected()const noexcept{return rejected_.load();}
    static constexpr bool control_authority=false,uncertainty_qualified=false;
private:
    bool admitted()const noexcept{return settings_.enabled&&settings_.provenance==PracticalSourceProvenance::DeclaredSyntheticContract;}
    bool clockValid(uint64_t now)noexcept{
        if(!now||now<last_clock_){fault_.store(true);invalidate();return false;}
        last_clock_=now;return true;
    }
    static bool valid(const PracticalLocalObservation& o,uint64_t now)noexcept{
        if(!o.available||!o.local_heading_exposure||o.joint_ci||!o.block_regions||
           !std::isfinite(o.height_m)||o.height_m<.05||o.height_m>.35||
           !std::isfinite(o.body_heading_velocity_mps[0])||!std::isfinite(o.body_heading_velocity_mps[1])||
           std::hypot(o.body_heading_velocity_mps[0],o.body_heading_velocity_mps[1])>.25||
           !std::isfinite(o.variance_m2)||std::abs(o.variance_m2-o.joint_covariance[0])>1e-12)return false;
        const hexapod::practical_observation::HeadingTiming timing{o.estimate_time_us,o.oldest_fast_time_us,o.oldest_range_time_us,
            o.age_us,o.range_age_us,o.sequence,o.epoch,o.exposure_us};
        return hexapod::practical_observation::validBlockRegions(*o.block_regions,timing,o.joint_covariance)&&
            o.oldest_fast_time_us<=UINT64_MAX-o.age_us&&o.oldest_fast_time_us+o.age_us==now;
    }
    const BoundedPracticalSourceSettings settings_;
    std::mutex mutex_;std::optional<PracticalLocalObservation> cached_;
    uint64_t last_clock_{},last_sequence_{},last_estimate_{},published_generation_{};
    std::atomic<uint64_t> barrier_{},publications_{},rejected_{};
    std::atomic<bool> stopped_{},fault_{};
};
} // namespace telemetry
