#pragma once
#include "types.hpp"
#include "body_imu_observation.hpp"
namespace server_imu {
struct ShadowSettings {
    bool enabled{false},position_enabled{false},mount_confirmed{false},quaternion_model_confirmed{false},bias_set{false};
    std::array<double,3> x{1,0,0},y{0,1,0},gyro_bias_body_radps{};
    double gyro_std_radps{.01};
    bool valid()const;
};
class BodyShadow {
public:
    explicit BodyShadow(ShadowSettings s={}):settings_(s){}
    void reset();
    // Returns only test/shadow copies; never changes raw or controller estimate.
    bool prepare(const RobotState& raw,const RobotState& base,const hexapod_bridge::body_imu::View&,
                 RobotMode,TimePointUs now,RobotState& shadow_raw,RobotState& shadow_est);
    void finish(const RobotState& shadow_est,RobotState& publication);
    void busUnavailable(RobotState& publication);
private:
    ShadowSettings settings_;
    RobotState::BodyImuShadowDiagnostics diagnostic_{};
    std::array<uint8_t,16> stream_{};uint64_t raw_sequence_{},gyro_time_{},last_now_{};
    uint32_t initial_samples_{};bool initialized_{false},position_active_{false};
    EulerAnglesRad3 orientation_{};Vec3 initial_orientation_{};
    uint64_t position_time_{},segment_{};Vec3 position_{},previous_velocity_{};
    bool sample_ready_{false};
};
std::string bodyShadowJson(const RobotState::BodyImuShadowDiagnostics&);
}
