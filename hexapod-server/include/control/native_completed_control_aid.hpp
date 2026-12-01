#pragma once

#include "native_completed_base_cache.hpp"
#include "observation/physics_interval_source.hpp"
#include "probabilistic_control_settings.hpp"

namespace native_completed_state {

class SimulationAid {
public:
    explicit SimulationAid(Settings settings={}):settings_(settings){}
    void reset();
    void busUnavailable(RobotState&);
    void metadataUnavailable(RobotState& state){if(settings_.enabled)reject(state,"source_metadata_busy");}
    void timingUnavailable(RobotState& state){if(settings_.enabled)reject(state,"native_phase_unavailable");}
    void apply(const RobotState& raw,RobotState& base,
               probabilistic_observation::Snapshot observation,
               const probabilistic_observer::PhysicsIntervalInputSource::Stats& source,
               uint64_t clock_domain,TimePointUs now);
private:
    void reject(RobotState&,const char*);
    const Settings settings_;
    BaseCache cache_;
    SourceIdentity source_{};
    uint64_t last_now_{},last_query_{};
    unsigned consistent_{};
};

} // namespace native_completed_state
