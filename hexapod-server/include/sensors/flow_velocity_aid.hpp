#pragma once
#include "types.hpp"
#include "optical_flow_observation.hpp"
#include <deque>
#include <string>
namespace server_flow {
struct VelocityAidSettings {
    bool enabled{false}, apply_to_estimate{false};
    bool calibration_confirmed{false}, ground_reference_set{false}, rotation_model_confirmed{false};
    double ground_z_m{0}, range_offset_m{0};
    std::array<double,2> scale{1,1};
    double flow_std_at_1m_mps{.01}, height_std_m{.02}, gyro_std_radps{.01}, base_std_mps{.10};
    uint8_t minimum_quality{20};
    bool valid()const;
};
// Experimental two-state error filter, not a full-body EKF. Velocity only:
// no XY position integration, heading, validity, contacts or arming promotion.
class VelocityAid {
public:
    explicit VelocityAid(VelocityAidSettings settings={}):settings_(settings){reset();}
    void reset();
    void apply(const RobotState& raw,RobotState& estimated,
        const hexapod_bridge::flow::View&,RobotMode,TimePointUs now);
private:
    struct Pose {
        uint64_t time{};
        Vec3 position{},velocity{},orientation{},gyro{};
        int support{};
        bool safe{false};
        double leg_return{-1};
    };
    struct Cov { double xx{.01},xy{0},yy{.01}; };
    bool measure(const hexapod_bridge::flow::View&,uint64_t now,Vec3& innovation,Cov& noise,
                 RobotState::FlowVelocityAidDiagnostics&);
    bool correct(const Vec3&,const Cov&,RobotState::FlowVelocityAidDiagnostics&);
    VelocityAidSettings settings_;
    std::deque<Pose> history_;
    TimePointUs last_now_{};
    uint64_t last_raw_time_{}, last_flow_{}, last_sensor_time_{};
    std::array<uint8_t,16> stream_{};
    RobotMode last_mode_{RobotMode::SAFE_IDLE};
    uint32_t consistent_{};
    Vec3 last_innovation_{}, error_{}, output_{};
    Cov covariance_{};
    bool cached_good_{false};
    RobotState::FlowVelocityAidDiagnostics cached_{};
    uint64_t accepted_updates_{}, rejected_updates_{};
};
std::string velocityAidJson(const RobotState::FlowVelocityAidDiagnostics&);
std::string estimationEvidenceJson(const RobotState::EstimationEvidence&);
}
