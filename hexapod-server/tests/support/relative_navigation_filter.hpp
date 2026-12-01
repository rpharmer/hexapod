#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>

// TEST-LOCAL planar model. No RobotState, hardware, runtime or navigation API.
// Inputs are exact acquisition-time fixture samples, not host receipt aliases.
namespace test_local::relative_navigation {
using Vector=std::array<double,6>; // px,py,vx,vy,relative yaw, residual yaw-rate bias.
using Covariance=std::array<std::array<double,6>,6>;
using Noise=std::array<std::array<double,2>,2>;
using CrossNoise=std::array<std::array<double,2>,6>; // E[state error * measurement noise^T].
inline constexpr size_t kCalibrationSize=9;
// Nominal-minus-true: height, mount position xyz, mount rotation xyz, body roll/pitch.
using CalibrationVector=std::array<double,kCalibrationSize>;
using CalibrationCovariance=std::array<CalibrationVector,kCalibrationSize>;
using StateCalibrationCross=std::array<CalibrationVector,6>;
using FlowCalibrationJacobian=std::array<CalibrationVector,2>;
struct Settings {
    double acceleration_density{.05},gyro_density{.005},bias_walk_density{.0001};
    double initial_velocity_std{.20},initial_bias_std{.01};
    uint64_t lag_us{500000},max_gyro_gap_us{50000};size_t maximum_nodes{128};
    uint64_t calibration_revision{};
    CalibrationCovariance calibration_covariance{};
};
struct Gyro {
    uint64_t stream{},sequence{},acquisition_us{};double yaw_rate_radps{};
    uint64_t calibration_revision{};CalibrationVector calibration_jacobian{};
};
struct Flow {
    uint64_t stream{},sequence{},acquisition_us{};
    std::array<double,2> level_body_velocity_mps{};
    Noise noise{{{.000025,0},{0,.000025}}};CrossNoise cross{};
    uint64_t calibration_revision{};FlowCalibrationJacobian calibration_jacobian{};
    // Optional affine calibration sensitivity B(v)=B0+sum(v_i*Bi).
    // Evaluate about predicted motion during chronological replay, not noisy z.
    bool calibration_velocity_model{false};
    std::array<FlowCalibrationJacobian,2> calibration_velocity_sensitivity{};
};
struct State {
    Vector x{};Covariance covariance{};
    uint64_t acquisition_us{},epoch{},accepted_updates{};
    bool valid{false};double last_nis{};
    // Schmidt/consider block: zero parameter mean, immutable prior covariance.
    // Optical flow never learns/averages away these calibration parameters.
    uint64_t calibration_revision{};
    CalibrationCovariance calibration_covariance{};
    StateCalibrationCross calibration_cross{};
};
bool positiveSemidefinite(const Covariance&);
bool jointPositiveSemidefinite(const State&);
class Filter {
public:
    explicit Filter(Settings s={}):settings_(s){}
    bool start(const Gyro&,double frame_yaw=0);
    bool predict(const Gyro&);
    bool update(const Flow&);
    const State& state()const{return current_;}
    const std::string& reason()const{return reason_;}
    size_t historySize()const{return nodes_.size();}
    // NIS of the latest newly consumed measurement, including innovation rejection.
    std::optional<double> lastUpdateNis()const{return last_update_nis_;}
private:
    struct Node {Gyro gyro;std::optional<Flow> flow;State posterior;};
    bool propagate(State&,const Gyro&)const;
    // 1=accepted, 0=innovation rejected, -1=invalid model/noise.
    int measurement(State&,const Flow&,double* nis=nullptr)const;
    bool settingsValid()const;
    Settings settings_;State current_{},anchor_{};
    Gyro last_gyro_{};uint64_t flow_stream_{},retired_flow_sequence_{},epoch_{};
    std::deque<Node> nodes_;std::string reason_{"not_initialized"};
    std::optional<double> last_update_nis_;
};
}
