#pragma once
#include "relative_navigation_sensor_model.hpp"
#include "relative_navigation_covariance.hpp"

namespace test_local::relative_navigation {
// Independent finite-horizon FIRST-ORDER covariance oracle only. Not the
// conditional smoother, a likelihood, physical confidence or a runtime aid.
struct SharedSquare {
    size_t n{};std::vector<double> values;
    SharedSquare()=default;
    explicit SharedSquare(size_t size):n(size),values(n*n){}
    double* operator[](size_t i){return values.data()+i*n;}
    const double* operator[](size_t i)const{return values.data()+i*n;}
};
struct SharedCapture {
    SensorInput input;
    uint64_t flow_stream{},gyro_stream{},flow_sequence{},gyro_sequence{},end_us{};
    double propagation_s{}; // Gyro integration step, NOT overlapping flow exposure duration.
};
struct SharedInputBatch {
    bool joint_input_model_declared{false};uint64_t epoch{},calibration_revision{};
    std::vector<SharedCapture> captures;
    // Frame-major [flow xy, gyro xyz, height, roll/pitch, vertical velocity].
    // Complete cross-sensor AND cross-time covariance. Persistent bias/gain,
    // height and gyro/attitude errors belong here, not repeated independent R.
    SharedSquare covariance;
};
struct SharedInputProjection {
    bool computed{},confidence_qualified{},control_qualified{};std::string reason{"shared_input_model_required"};
    uint64_t epoch{},calibration_revision{};
    // Frame-major [end-exposure level vx,vy, accumulated relative yaw].
    std::vector<double> mean;
    SharedSquare covariance;
    size_t input_dimension{};std::vector<double> jacobian; // row-major output x input
};
bool projectSharedInputs(const SharedInputBatch&,SharedInputProjection&);
} // namespace test_local::relative_navigation
