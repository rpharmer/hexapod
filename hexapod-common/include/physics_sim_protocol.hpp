#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <type_traits>

// Binary UDP protocol between hexapod-server (client) and hexapod-physics-sim --serve (host).
// All structs are packed; wire format is little-endian (native on supported targets).
// Scalar fields on the wire are float32; minphys3d uses double internally — convert at the sim boundary.

namespace physics_sim {

// Revision 3 adds signed foot-to-plane clearance. Rebuild server and simulator together.
// Both handshake directions reject older configuration packets and acknowledgements.
inline constexpr std::uint32_t kProtocolRevision = 3;

// Assembly pitch (LegPitchDirection in Y-up sim) when placing femur/tibia in scenes.cpp.
inline constexpr float kAssemblyFemurPitchRad = -0.20f;
inline constexpr float kAssemblyTibiaPitchRad = -1.00f;
/// Radius of the built-in spherical foot used by `hexapod-physics-sim`'s hexapod demo.
inline constexpr float kHexapodFootRadiusM = 0.018f;
/// Rigid tibia body length in the sim. The remaining reach comes from the spherical foot radius.
inline constexpr float kHexapodTibiaLinkLengthM = 0.104f - kHexapodFootRadiusM;
inline constexpr std::size_t kMaxObstacleFootprints = 16;

// The built-in hexapod used by `hexapod-physics-sim --serve` defines wire angle zero at the
// assembled relaxed pose created in scenes.cpp. In the hexapod-server mechanical joint
// convention that means:
//   coxa  = 0
//   femur = kAssemblyFemurPitchRad
//   tibia = kAssemblyTibiaPitchRad
inline constexpr float kWireZeroCoxaMechanicalRad = 0.0f;
inline constexpr float kWireZeroFemurMechanicalRad = kAssemblyFemurPitchRad;
inline constexpr float kWireZeroTibiaMechanicalRad = kAssemblyTibiaPitchRad;

/// Matrix ToF LiDAR models sharing the same wire layout (`StateResponse` matrix LiDAR tail).
enum class MatrixLidarModel : std::uint8_t {
    None = 0,
    /// 64×8 grid, 120°×20° FOV, 100–5000 mm range, 14 mm resolution (primary sim sensor).
    Matrix64x8 = 1,
    /// VL53L7CX-style 8×8 grid, 60°×60° FOV, 20–3500 mm (same payload; unused cells set to `kMatrixLidarInvalidMm`).
    Vl53l7Cx8x8 = 2,
};

/// Sentinel for “no return” / invalid cell in `matrix_lidar_ranges_mm`.
inline constexpr std::uint16_t kMatrixLidarInvalidMm = 0xFFFF;
inline constexpr std::size_t kMatrixLidarMaxCells = 512;

enum class MessageType : std::uint8_t {
    StepCommand = 1,
    StateResponse = 2,
    ConfigCommand = 3,
    ConfigAck = 4,
    StateCorrection = 5,
    SonarQuery = 6, // Optional read-only extension; see sonar_sim_protocol.hpp.
    SonarResponse = 7,
    OpticalFlowQuery = 8, // Optional read-only extension; see optical_flow_sim_protocol.hpp.
    OpticalFlowResponse = 9,
};

enum class ContactPhase : std::uint8_t {
    Swing = 0,
    ExpectedTouchdown = 1,
    ContactCandidate = 2,
    ConfirmedStance = 3,
    LostCandidate = 4,
    Search = 5,
};

enum class PhysicsSolverMode : std::int32_t {
    LegacyPgs = 0,
    PinocchioProximal = 1,
    PinocchioProximalCompliant = 2,
};

inline bool usesPinocchioProximal(PhysicsSolverMode mode) {
    return mode == PhysicsSolverMode::PinocchioProximal
        || mode == PhysicsSolverMode::PinocchioProximalCompliant;
}

enum class SolverStatus : std::uint8_t {
    Healthy = 0,
    RecoveredRetry = 1,
    HeldLastGood = 2,
    UnsupportedIsland = 3,
};

enum class SolverFailureReason : std::uint8_t {
    None = 0,
    InvalidDt,
    ReadState,
    NonFiniteState,
    NonFiniteMass,
    NonFiniteAcceleration,
    UnsupportedIsland,
    SolverNotConverged,
    NonFiniteImpulse,
    NonFiniteVelocity,
    SpeedLimit,
    NonFiniteConfiguration,
    WriteState,
    NonFiniteEnergy,
    ExtremePenetration,
};

enum class SolverSpeedLimitFrame : std::uint8_t {
    None = 0,
    Chassis = 1,
    Coxa = 2,
    Femur = 3,
    Tibia = 4,
};

enum class SolverSpeedLimitSupport : std::uint8_t {
    Unknown = 0,
    Swing = 1,
    Stance = 2,
};

inline constexpr std::uint8_t kStateCorrectionPoseValid = 1u << 0;
inline constexpr std::uint8_t kStateCorrectionTwistValid = 1u << 1;
inline constexpr std::uint8_t kStateCorrectionContactValid = 1u << 2;
inline constexpr std::uint8_t kStateCorrectionTerrainValid = 1u << 3;
inline constexpr std::uint8_t kStateCorrectionHardReset = 1u << 4;
inline constexpr std::uint8_t kStateCorrectionRelocalize = 1u << 5;

#pragma pack(push, 1)

struct StepCommand {
    std::uint8_t message_type{static_cast<std::uint8_t>(MessageType::StepCommand)};
    /// Normal steps use sequence_id != 0. sequence_id == 0 is reserved: server may request a
    /// state snapshot without advancing physics or applying joint_targets (see hexapod-physics-sim serve mode).
    std::uint32_t sequence_id{0};
    float dt_seconds{0.0f};
    std::array<float, 18> joint_targets{}; // radians, sim servo order (6 legs × 3 joints)
    /// Commanded joint rates (rad/s), same wire order as joint_targets. Optional trailer:
    /// legacy packets omit this field; serve then reconstructs Δq/dt.
    std::array<float, 18> joint_target_velocities{};
};

struct ObstacleFootprint {
    float center_x{0.0f};      // sim world X
    float center_z{0.0f};      // sim world Z (server world Y)
    float half_extent_x{0.0f}; // footprint half-width along local obstacle X
    float half_extent_z{0.0f}; // footprint half-width along local obstacle Z
    float yaw_rad{0.0f};       // yaw about sim +Y (same sign as server +Z yaw)
};

struct StateResponse {
    std::uint8_t message_type{static_cast<std::uint8_t>(MessageType::StateResponse)};
    std::uint32_t sequence_id{0};
    std::array<float, 3> body_position{}; // sim frame (Y-up)
    std::array<float, 4> body_orientation{}; // quaternion wxyz, sim frame
    std::array<float, 3> body_linear_velocity{};
    std::array<float, 3> body_angular_velocity{};
    std::array<float, 18> joint_angles{};
    std::array<float, 18> joint_velocities{};
    std::array<std::uint8_t, 6> foot_contacts{};
    std::array<std::array<float, 3>, 6> foot_contact_normals{}; // sim world
    std::uint32_t obstacle_count{0};
    std::array<ObstacleFootprint, kMaxObstacleFootprints> obstacles{};
    /// Populated by `hexapod-physics-sim --serve` when matrix LiDAR simulation is enabled.
    std::uint8_t matrix_lidar_valid{0};
    MatrixLidarModel matrix_lidar_model{MatrixLidarModel::None};
    std::uint8_t matrix_lidar_cols{0};
    std::uint8_t matrix_lidar_rows{0};
    /// Capture timestamp for the LiDAR frame. Repeated responses reuse the last frame timestamp.
    std::uint64_t matrix_lidar_timestamp_us{0};
    std::array<std::uint16_t, kMatrixLidarMaxCells> matrix_lidar_ranges_mm{};
    SolverStatus solver_status{SolverStatus::Healthy};
    std::uint16_t solver_iterations{0};
    float solver_primal_residual{0.0f};
    float solver_dual_residual{0.0f};
    float solver_complementarity_residual{0.0f};
    std::uint64_t solver_rollback_count{0};
    SolverFailureReason solver_failure_reason{SolverFailureReason::None};
    float solver_ncp_dual_residual{0.0f};
    float solver_ncp_complementarity_residual{0.0f};
    float solver_cone_residual{0.0f};
    float solver_peak_normal_impulse{0.0f};
    float solver_peak_friction_impulse{0.0f};
    float solver_sum_friction_impulse_world_x{0.0f};
    float solver_sum_friction_impulse_world_z{0.0f};
    float solver_sum_abs_friction_impulse_world_x{0.0f};
    float solver_sum_abs_friction_impulse_world_z{0.0f};
    float solver_sum_friction_impulse_world_y{0.0f};
    float solver_contact_delta_vx{0.0f};
    float solver_contact_delta_vz{0.0f};
    float solver_peak_structural_impulse{0.0f};
    float solver_peak_actuator_impulse{0.0f};
    float solver_peak_servo_torque_utilization{0.0f};
    float solver_preintegration_linear_speed{0.0f};
    float solver_preintegration_angular_speed{0.0f};
    float solver_max_contact_penetration{0.0f};
    float solver_mechanical_energy_delta{0.0f};
    float solver_actuator_work{0.0f};
    float solver_dynamics_time_ms{0.0f};
    float solver_contact_setup_time_ms{0.0f};
    float solver_collision_time_ms{0.0f};
    float solver_constraint_assembly_time_ms{0.0f};
    float solver_delassus_time_ms{0.0f};
    float solver_admm_time_ms{0.0f};
    float solver_integration_time_ms{0.0f};
    float solver_total_step_time_ms{0.0f};
    float solver_admm_rho{0.0f};
    float solver_delassus_condition_estimate{0.0f};
    std::uint32_t solver_contact_manifold_count{0};
    std::uint32_t solver_contact_constraint_count{0};
    std::uint64_t solver_warm_start_reset_count{0};
    std::uint64_t solver_retry_count{0};
    std::uint64_t solver_held_state_count{0};
    std::uint64_t solver_unsupported_island_count{0};
    std::uint64_t solver_worst_contact_id{0};
    std::uint64_t solver_contact_set_signature{0};
    std::array<float, 6> solver_leg_friction_impulse_world_x{};
    std::array<float, 6> solver_leg_friction_impulse_world_z{};
    std::array<float, 6> solver_leg_pinocchio_drift_tx{};
    std::array<float, 6> solver_leg_world_slip_tx{};
    std::array<float, 6> solver_leg_world_slip_ty{};
    std::array<std::uint8_t, 6> solver_leg_contact_count{};
    std::array<float, 6> solver_leg_tibia_vx{};
    std::array<float, 6> solver_leg_spin_vx{};
    std::array<float, 6> solver_leg_t0_x{};
    std::array<float, 6> solver_leg_foot_vx{};
    std::array<float, 6> solver_leg_foot_x{};
    std::array<float, 6> solver_leg_foot_pos_vx{};
    std::array<float, 6> solver_leg_foot_vz{};
    std::array<float, 6> solver_leg_foot_z{};
    std::array<float, 6> solver_leg_foot_pos_vz{};
    std::uint8_t solver_speed_limit_frame{0};
    std::uint8_t solver_speed_limit_support{0};
    float solver_chassis_preintegration_angular_speed{0.0f};
    float solver_max_link_preintegration_angular_speed{0.0f};
    /// Projected-gradient residual of the test-only compliant contact experiment.
    /// Zero on the production rigid proximal path.
    float solver_compliant_projected_residual{0.0f};
    // Tail revision 1: sampled nominal actuator stiffness (Nm/rad, wire order).
    // Zero means unavailable (legacy PGS / no accepted proximal step).
    // Excludes temporary retry gain, which must not double the next command bias.
    std::uint32_t actuator_stiffness_revision{1};
    std::array<float, 18> actuator_stiffness_nm_per_rad{};
    // IMU kinematics tail revision 1. All vectors are sim WORLD coordinates.
    // Acceleration is the net velocity change over the completed StepCommand,
    // including contact impulses. It is an interval average, not instantaneous.
    // Snapshot-only or rejected/partial steps have imu_kinematics_valid == 0.
    std::uint32_t imu_kinematics_revision{1};
    std::uint8_t imu_kinematics_valid{0};
    float imu_interval_seconds{0.0f};
    std::array<float, 3> body_linear_acceleration{};
    std::array<float, 3> body_angular_acceleration{};
    std::array<float, 3> world_gravity{0.0f, -9.80665f, 0.0f};
    /// Per-leg normal impulse over the completed step, N·s. Valid when the
    /// proximal solver filled the aggregate. Zero is a real unloaded sample.
    std::uint8_t solver_leg_normal_impulse_valid{0};
    std::array<float, 6> solver_leg_normal_impulse{};
    /// Signed gap from each collision sphere to the unmodified ground plane.
    /// A set bit identifies a measurement from this completed physics step.
    std::uint8_t foot_plane_clearance_valid_mask{0};
    std::array<float, 6> foot_plane_clearance_m{};
};

struct StateCorrection {
    std::uint8_t message_type{static_cast<std::uint8_t>(MessageType::StateCorrection)};
    std::uint32_t sequence_id{0};
    std::uint64_t timestamp_us{0};
    std::uint8_t flags{0};
    float correction_strength{1.0f};
    std::array<float, 3> body_position{};
    std::array<float, 4> body_orientation{};
    std::array<float, 3> body_linear_velocity{};
    std::array<float, 3> body_angular_velocity{};
    std::array<std::uint8_t, 6> foot_contact_phase{};
    std::array<float, 6> foot_contact_confidence{};
    std::array<float, 6> foot_ground_height_m{};
    std::array<float, 6> foot_ground_confidence{};
    std::array<float, 3> terrain_normal{0.0f, 1.0f, 0.0f};
    float terrain_height_m{0.0f};
    std::array<std::uint8_t, 7> reserved{};
};

struct ConfigCommand {
    std::uint8_t message_type{static_cast<std::uint8_t>(MessageType::ConfigCommand)};
    std::array<float, 3> gravity{};
    std::int32_t solver_iterations{8};
    PhysicsSolverMode solver_mode{PhysicsSolverMode::LegacyPgs};
    float proximal_mu{1.0e-6f};
    float absolute_tolerance{1.0e-8f};
    float relative_tolerance{1.0e-6f};
    float contact_regularization{1.0e-10f};
    std::uint32_t protocol_revision{kProtocolRevision};
};

struct ConfigAck {
    std::uint8_t message_type{static_cast<std::uint8_t>(MessageType::ConfigAck)};
    std::uint32_t body_count{0};
    std::uint32_t joint_count{0};
    std::uint32_t protocol_revision{kProtocolRevision};
};

#pragma pack(pop)

static_assert(std::is_trivially_copyable_v<StepCommand>);
static_assert(std::is_trivially_copyable_v<ObstacleFootprint>);
static_assert(std::is_trivially_copyable_v<StateResponse>);
static_assert(std::is_trivially_copyable_v<StateCorrection>);
static_assert(std::is_trivially_copyable_v<ConfigCommand>);
static_assert(std::is_trivially_copyable_v<ConfigAck>);

inline constexpr std::size_t kStepCommandLegacyBytes =
    offsetof(StepCommand, joint_target_velocities);
inline constexpr std::size_t kStepCommandBytes = sizeof(StepCommand);
inline constexpr std::size_t kStateResponseBytes = sizeof(StateResponse);
inline constexpr std::size_t kStateCorrectionBytes = sizeof(StateCorrection);
inline constexpr std::size_t kConfigCommandBytes = sizeof(ConfigCommand);
inline constexpr std::size_t kConfigAckBytes = sizeof(ConfigAck);

static_assert(kStepCommandLegacyBytes == 81U, "legacy StepCommand is positions only");
static_assert(kStepCommandBytes == kStepCommandLegacyBytes + 18U * sizeof(float));

inline bool tryDecodeStepCommand(const void* data,
                                 std::size_t len,
                                 StepCommand& out,
                                 bool* joint_target_velocities_present = nullptr) {
    if (len < kStepCommandLegacyBytes) {
        return false;
    }
    out = StepCommand{};
    const std::size_t copy_n = len < kStepCommandBytes ? len : kStepCommandBytes;
    std::memcpy(&out, data, copy_n);
    if (joint_target_velocities_present != nullptr) {
        *joint_target_velocities_present = len >= kStepCommandBytes;
    }
    return out.message_type == static_cast<std::uint8_t>(MessageType::StepCommand);
}

inline bool tryDecodeStateResponse(const void* data, std::size_t len, StateResponse& out) {
    if (len < kStateResponseBytes) {
        return false;
    }
    std::memcpy(&out, data, kStateResponseBytes);
    bool allZero = true, allPositive = true;
    for (float stiffness : out.actuator_stiffness_nm_per_rad) {
        if (!std::isfinite(stiffness)) return false;
        allZero = allZero && stiffness == 0.0f;
        allPositive = allPositive && stiffness > 0.0f;
    }
    if (!allZero && !allPositive) return false;
    if (out.imu_kinematics_revision != 1 || out.imu_kinematics_valid > 1
        || !std::isfinite(out.imu_interval_seconds)) return false;
    for (std::size_t axis = 0; axis < 3; ++axis) {
        if (!std::isfinite(out.body_linear_acceleration[axis])
            || !std::isfinite(out.body_angular_acceleration[axis])
            || !std::isfinite(out.world_gravity[axis])) return false;
    }
    const bool accepted_step = out.sequence_id != 0 &&
        (out.solver_status == SolverStatus::Healthy || out.solver_status == SolverStatus::RecoveredRetry);
    if (out.imu_kinematics_valid != 0 && (!accepted_step || out.imu_interval_seconds <= 0.0f)) return false;
    const unsigned leg_mask = (1u << out.foot_plane_clearance_m.size()) - 1u;
    if ((out.foot_plane_clearance_valid_mask & ~leg_mask) != 0 ||
        (out.foot_plane_clearance_valid_mask != 0 && !accepted_step)) return false;
    for (const float gap : out.foot_plane_clearance_m) {
        if (!std::isfinite(gap)) return false;
    }
    return out.message_type == static_cast<std::uint8_t>(MessageType::StateResponse)
        && out.actuator_stiffness_revision == 1;
}

inline bool tryDecodeStateCorrection(const void* data, std::size_t len, StateCorrection& out) {
    if (len < kStateCorrectionBytes) {
        return false;
    }
    std::memcpy(&out, data, kStateCorrectionBytes);
    return out.message_type == static_cast<std::uint8_t>(MessageType::StateCorrection);
}

inline bool tryDecodeConfigCommand(const void* data, std::size_t len, ConfigCommand& out) {
    if (len < kConfigCommandBytes) {
        return false;
    }
    std::memcpy(&out, data, kConfigCommandBytes);
    return out.message_type == static_cast<std::uint8_t>(MessageType::ConfigCommand)
        && out.protocol_revision == kProtocolRevision;
}

inline bool tryDecodeConfigAck(const void* data, std::size_t len, ConfigAck& out) {
    if (len < kConfigAckBytes) {
        return false;
    }
    std::memcpy(&out, data, kConfigAckBytes);
    return out.message_type == static_cast<std::uint8_t>(MessageType::ConfigAck)
        && out.protocol_revision == kProtocolRevision;
}

} // namespace physics_sim
