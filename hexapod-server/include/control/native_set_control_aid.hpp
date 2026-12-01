#pragma once

#include "native_set_control_settings.hpp"
#include "types.hpp"

namespace native_control {
// Estimator-thread owner; control/safety read only the copied diagnostics.
class SimulationIntervalAid {
public:
    explicit SimulationIntervalAid(Settings settings = {}): settings_(std::move(settings)) {}
    void reset();
    void busUnavailable(RobotState& estimated);
    void apply(const RobotState& raw, RobotState& estimated,
               const std::optional<observation::Snapshot>& observation, TimePointUs now);
private:
    void reject(RobotState&, const char* reason);
    const Settings settings_;
    uint64_t last_now_{}, last_raw_{}, last_analysis_{}, last_revision_{}, last_flow_{};
    unsigned consistent_{};
    std::optional<observation::PlanarExposure> last_accepted_flow_{};
    uint64_t last_flow_analysis_us_{};
};
} // namespace native_control
