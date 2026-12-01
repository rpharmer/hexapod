#pragma once
#include "probabilistic_control_settings.hpp"
#include "types.hpp"

namespace probabilistic_control {
class SimulationAid {
public:
    explicit SimulationAid(Settings settings={});
    void reset();
    void busUnavailable(RobotState&);
    void apply(const RobotState& raw,RobotState& estimated,
               probabilistic_observation::Snapshot observation,TimePointUs now);
private:
    void reject(RobotState&,const char*);
    const Settings settings_;
    bool configured_{};
    uint64_t last_now_{},last_raw_{},epoch_{},estimate_{};
    unsigned consistent_{};
};
} // namespace probabilistic_control
