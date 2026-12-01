#pragma once

#include "native_set_observation.hpp"
#include <array>
#include <optional>
#include <limits>

namespace native_control {
namespace observation = hexapod::native_set_observation;
enum class PointVelocityFrame : uint8_t { Unknown, World, Body };

// Explicit simulation experiment, not a native calibration/admission record.
struct SimulationProfile {
    PointVelocityFrame point_velocity_frame{PointVelocityFrame::Unknown};
    observation::Context expected{};
    double world_from_local_yaw_rad{std::numeric_limits<double>::quiet_NaN()};
    double ground_world_z_m{std::numeric_limits<double>::quiet_NaN()};
    double horizontal_acceleration_bound_mps2{std::numeric_limits<double>::quiet_NaN()};
    double vertical_acceleration_bound_mps2{std::numeric_limits<double>::quiet_NaN()};
    double max_height_width_m{0.04};
    double max_vertical_velocity_width_mps{0.20};
    double max_planar_velocity_width_mps{0.12};
    // Explicit bounded state prediction, not observation freshness extension.
    // Zero disables coasting; the simulation caller must opt in separately.
    uint64_t max_planar_prediction_us{};
};

struct Settings {
    bool enabled{false};
    std::optional<SimulationProfile> simulation{};
    unsigned recovery_samples{3};
    bool valid() const;
};

struct Diagnostics {
    bool enabled{false}, applied{false};
    const char* reason{"disabled"};
    unsigned consistent_samples{};
    uint64_t evaluated_us{}, mapped_at_us{}, expires_at_us{}, flow_sequence{};
    // World-coordinate outer intervals at the raw-state time. Not covariance.
    observation::Interval height_m{}, vertical_velocity_mps{};
    std::array<observation::Interval, 2> planar_velocity_mps{};
    bool planar_predicted{false};
    uint64_t planar_measurement_analysis_us{};
};
} // namespace native_control
