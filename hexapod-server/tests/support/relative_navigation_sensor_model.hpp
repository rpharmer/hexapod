#pragma once
#include "relative_navigation_filter.hpp"
#include "math_types.hpp"
#include "optical_flow_observation.hpp"

// Test-local declared virtual flow model. No live observation or control API.
// Constant tilt, height, world velocity and yaw rate over the known exposure.
namespace test_local::relative_navigation {
inline constexpr size_t kInputSize=9;
using InputVector=std::array<double,kInputSize>;
// flow rates x/y, body gyro xyz, chassis height, roll/pitch, vertical velocity.
struct SensorInput {
    InputVector value{};
    hexapod_bridge::flow::Mount mount{};
    double exposure_s{.02};
    bool acquisition_interval_qualified{false};
    bool constant_motion_over_interval{false};
};
struct SensorNoise {
    InputVector stddev{};
    bool height_error_independent_per_exposure{false};
};
struct SensorProjection {
    std::array<double,2> level_body_velocity{};
    double yaw_rate{},slant_range{};
    std::array<InputVector,2> velocity_jacobian{};
    InputVector yaw_rate_jacobian{};
    FlowCalibrationJacobian calibration_velocity_jacobian{};
    CalibrationVector calibration_yaw_rate_jacobian{};
};
bool projectSensor(const SensorInput&,SensorProjection&,std::string& reason);
// C = E[(true-estimated state error) * observation noise^T].
// Shared gyro/tilt errors drive the current prediction and flow compensation.
// White noise remains separate from persistent calibration parameters. A nonzero
// revision attaches consider-state Jacobians; its prior belongs in Filter Settings.
// Other historical colored errors (e.g. firmware filtering) remain unsupported.
bool makeSensorFlow(const SensorInput&,const SensorNoise&,uint64_t stream,
                    uint64_t sequence,uint64_t acquisition_end_us,
                    bool prediction_uses_same_sample,Flow&,SensorProjection&,std::string&,
                    uint64_t calibration_revision=0);
}
