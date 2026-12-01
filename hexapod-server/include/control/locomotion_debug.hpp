#pragma once

#include "types.hpp"

#include <array>
#include <cstdint>

namespace telemetry {

struct LocomotionDebugSnapshot {
    bool valid{false};
    bool has_shaped_command{false};
    Vec3 shaped_linear_mps{}, shaped_angular_radps{};
    bool native_pi_active{false},native_pi_saturated{false};
    Vec3 native_pi_integral{};
    double native_pi_filtered_yaw_rate_radps{};
    Vec3 native_pi_desired_linear_mps{},native_pi_desired_angular_radps{};
    Vec3 native_pi_output_linear_mps{},native_pi_output_angular_radps{};
    std::array<bool, kNumLegs> planned_stance{};
    std::array<bool, kNumLegs> hold_stance{};
    std::array<bool, kNumLegs> raw_contact{};
    std::array<bool, kNumLegs> fused_load_bearing{};
    std::array<bool, kNumLegs> fusion_phase_active{};
    // Backward-compatible alias for fused load-bearing support.
    std::array<bool, kNumLegs> fused_support{};
    std::array<std::uint8_t, kNumLegs> fused_contact_phase{};
    std::array<double, kNumLegs> fused_contact_confidence{};
    std::array<Vec3, kNumLegs> measured_foot_body_m{};
    std::array<Vec3, kNumLegs> measured_foot_world_m{};
    std::array<Vec3, kNumLegs> commanded_foot_body_m{};
    std::array<Vec3, kNumLegs> commanded_foot_world_m{};
    std::array<Vec3, kNumLegs> planned_leg_target_body_m{};
    std::array<Vec3, kNumLegs> pre_slew_fk_body_m{};
    std::array<Vec3, kNumLegs> post_clamp_fk_body_m{};
    std::array<Vec3, kNumLegs> post_clamp_fk_vel_body_mps{};
    std::array<Vec3, kNumLegs> contact_anchor_world_m{};
    std::array<double, kNumLegs> contact_anchor_drift_m{};
    std::array<double, kNumLegs> contact_anchor_max_drift_m{};
    std::array<double, kNumLegs> commanded_tracking_error_m{};
    std::array<double, kNumLegs> post_clamp_distortion_m{};
    std::array<double, kNumLegs> post_clamp_distortion_mps{};
    std::array<double, kNumLegs> latched_stroke_length_m{};
    std::array<double, kNumLegs> latched_stroke_used_m{};
    std::array<bool, kNumLegs> contact_anchor_valid{};
    double min_measured_foot_world_z_m{0.0};
    double min_commanded_foot_world_z_m{0.0};
    double max_commanded_tracking_error_m{0.0};
    double max_post_clamp_distortion_m{0.0};
    double max_post_clamp_distortion_mps{0.0};
};

} // namespace telemetry
