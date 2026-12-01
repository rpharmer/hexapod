#pragma once
#include "observation/probabilistic_observer.hpp"
#include <limits>

namespace probabilistic_control {
enum class VelocityFrame {Unknown, World, Body};
probabilistic_observer::Model qualifiedSyntheticModel();
// API-only declared synthetic experiment. These are NOT hardware admission flags.
struct Settings {
    bool enabled{},height{},velocity{},tilt{};
    VelocityFrame velocity_frame{VelocityFrame::Unknown};
    double world_from_local_yaw_rad{std::numeric_limits<double>::quiet_NaN()};
    double ground_world_z_m{std::numeric_limits<double>::quiet_NaN()};
    std::optional<probabilistic_observer::Model> expected_model{};
    unsigned recovery_samples{3};
    bool valid(const probabilistic_observer::Settings&)const;
};
struct Diagnostics {
    const char* policy{"simulation_statistical_mean_v1"};
    const char* component_evidence{"height_velocity_v3+tilt_only_v5"};
    bool completed_delayed_state{}; // explicit native experiment, never a current prediction
    bool native_simulation_bundle{}; // Select the pinned controller policy as a unit.
    const char* native_timing_policy{};
    bool enabled{},applied{},height{},velocity{},tilt{};
    const char* reason{"disabled"};
    uint64_t epoch{},estimate_us{},mapped_at_us{},expires_at_us{};
    unsigned consistent_samples{};
    // Independent unmodified base/raw safety envelope, not a probabilistic bound.
    double safety_roll_abs{},safety_pitch_abs{},safety_planar_speed{},safety_height_m{};
};
} // namespace probabilistic_control

namespace native_completed_state {
enum class Timing {RealtimeExact, Lockstep, Pipelined};
inline const char* timingName(Timing timing){
    switch(timing){
        case Timing::Lockstep:return "lockstep";
        case Timing::Pipelined:return "pipelined";
        case Timing::RealtimeExact:return "realtime_exact";
    }
    return "unknown";
}
// API-only completed-state integration experiment; never physical admission.
struct Settings {
    bool enabled{};
    bool phased_timing{}; // Single-owner simulator coordinator, not threaded RobotControl.
    Timing timing{Timing::RealtimeExact};
    bool valid(const probabilistic_observer::Settings&)const;
};
}
