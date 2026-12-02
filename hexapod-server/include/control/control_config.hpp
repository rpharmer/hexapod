#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <memory>

#include "local_map.hpp"
#include "local_planner.hpp"
#include "types.hpp"
#include "sonar_observation.hpp"
#include "optical_flow_observation.hpp"
#include "sensors/sonar_height_aid.hpp"
#include "sensors/flow_velocity_aid.hpp"
#include "sensors/body_imu_shadow.hpp"
#include "observation/probabilistic_observer.hpp"

class ISonarObservationSource;
class IOpticalFlowObservationSource;
class IBodyImuObservationSource;
class ISimulationRuntimeClock;
namespace server_shadow {class IObservationSessionHealthSource;}
namespace telemetry {class IPracticalLocalObservationSource;class INativeSetObservationSource;}

struct ParsedToml;

namespace control_config {

inline constexpr int kDefaultBusLoopPeriodUs = 2000;
inline constexpr int kDefaultEstimatorLoopPeriodUs = 2000;
inline constexpr int kDefaultControlLoopPeriodUs = 4000;
inline constexpr int kDefaultSafetyLoopPeriodUs = 2000;
inline constexpr int kDefaultDiagnosticsPeriodMs = 500;
inline constexpr int kDefaultCommandRefreshPeriodMs = 100;
inline constexpr int kDefaultStandSettlingDelayMs = 2000;
inline constexpr int kDefaultTelemetryPublishPeriodMs = 50;
inline constexpr int kDefaultTelemetryGeometryRefreshPeriodMs = 2000;
inline constexpr int kDefaultTelemetryUdpPort = 9870;
inline constexpr AngleRad kDefaultMaxTiltRad{0.70};
inline constexpr double kDefaultRapidBodyRateRadps{0.0};
inline constexpr int kDefaultRapidBodyRateMaxContacts{2};
inline constexpr DurationUs kDefaultCommandTimeoutUs{300000};
inline constexpr DurationUs kDefaultEstimatorMaxAgeUs{300000};
inline constexpr DurationUs kDefaultIntentMaxAgeUs{300000};
inline constexpr LinearRateMps kDefaultFallbackSpeedMag{0.01};
inline constexpr double kDefaultGaitTransitionBlendS{0.35};
/** STAND→WALK blend. Shorter than gait-type blend so a 0.36 s burst can still reach tripod. */
inline constexpr double kDefaultGaitWalkEntryBlendS{0.15};
inline constexpr double kDefaultGaitNominalPlanarSpeedMps{0.32};
inline constexpr double kDefaultGaitNominalYawRateRadps{0.70};
inline constexpr double kDefaultGaitTurnNominalRadiusM{0.11};
/** Default fraction of estimator body twist blended into foot placement / support velocity (0 = intent only). */
inline constexpr double kDefaultFootEstimatorBlend{0.35};
inline constexpr double kDefaultSwingHeightScale{1.0};
inline constexpr double kDefaultSwingEaseMin{0.40};
inline constexpr double kDefaultSwingEaseMax{1.0};
/** Chassis slew: max planar (XY) acceleration of commanded BodyTwist linear velocity (m/s²). */
inline constexpr double kDefaultLocomotionMaxLinearAccelXYMps2{2.0};
/** Chassis slew: max Z linear acceleration for body heave rate command (m/s²). */
inline constexpr double kDefaultLocomotionMaxLinearAccelZMps2{1.5};
/** Chassis slew: max angular acceleration per body rate axis (rad/s²). */
inline constexpr double kDefaultLocomotionMaxAngularAccelRadps2{8.0};
inline constexpr float kDefaultMinBusVoltageV{10.5f};
inline constexpr float kDefaultMaxBusCurrentA{25.0f};
inline constexpr int kDefaultMinFootContacts{0};
inline constexpr int kDefaultMaxFootContacts{kNumLegs};
inline constexpr double kDefaultBodyHeightCollapseMarginM{0.0};
inline constexpr double kDefaultBodyHeightCollapseMinSafeM{0.0};
/** SafetySupervisor skips margin-drop BODY_COLLAPSE when raw_contact_count exceeds this value. */
inline constexpr int kDefaultBodyHeightCollapseMaxContacts{2};
inline constexpr double kDefaultNavBodyFrameIntegralKiFwdPerS{0.0};
inline constexpr double kDefaultNavBodyFrameIntegralKiLatPerS{0.0};
inline constexpr double kDefaultNavBodyFrameIntegralAbsCapMetersSeconds{0.0};
inline constexpr double kDefaultGovernorLowSpeedPlanarCutoffMps{0.12};
inline constexpr double kDefaultGovernorLowSpeedYawCutoffRadps{0.25};
inline constexpr double kDefaultGovernorStartupSupportMarginM{0.020};
inline constexpr double kDefaultGovernorSupportMarginSoftM{0.015};
inline constexpr double kDefaultGovernorSupportMarginHardM{-0.005};
inline constexpr double kDefaultGovernorTiltSoftRad{0.12};
inline constexpr double kDefaultGovernorTiltHardRad{0.32};
inline constexpr double kDefaultGovernorBodyRateSoftRadps{0.55};
inline constexpr double kDefaultGovernorBodyRateHardRadps{1.20};
inline constexpr double kDefaultGovernorFusionTrustSoft{0.82};
inline constexpr double kDefaultGovernorFusionTrustHard{0.45};
inline constexpr double kDefaultGovernorContactMismatchSoft{0.18};
inline constexpr double kDefaultGovernorContactMismatchHard{0.40};
inline constexpr double kDefaultGovernorCommandAccelSoftMps2{0.45};
inline constexpr double kDefaultGovernorCommandAccelHardMps2{1.20};
inline constexpr double kDefaultGovernorLowSpeedMinScale{0.80};
inline constexpr double kDefaultGovernorActiveMinScale{0.35};
inline constexpr double kDefaultGovernorLowSpeedCadenceMinScale{0.92};
inline constexpr double kDefaultGovernorActiveCadenceMinScale{0.72};
inline constexpr double kDefaultGovernorBodyHeightSquatMaxM{0.020};
inline constexpr double kDefaultGovernorBodyHeightSquatSeverityThreshold{0.40};
inline constexpr double kDefaultGovernorSwingFloorBoostM{0.010};
inline constexpr double kDefaultGovernorBodyHeightDeltaSlewMps{0.04};
inline constexpr double kDefaultGovernorRampOutHealthEntry{0.55};
inline constexpr double kDefaultGovernorRampOutHealthAbort{0.20};
inline constexpr double kDefaultGovernorRampOutHealthFilterTauS{0.080};
inline constexpr double kDefaultGovernorRampOutMinDwellS{0.300};
inline constexpr double kDefaultGovernorRampOutAbortPersistS{0.100};

inline constexpr double kDefaultFootTerrainSwingMarginM{0.018};
inline constexpr double kDefaultFootTerrainSwingMaxLiftM{0.040};
inline constexpr double kDefaultFootTerrainSwingBlend{0.55};
inline constexpr double kDefaultFootTerrainStancePlaneBlend{0.35};
inline constexpr double kDefaultFootTerrainStancePlaneDzMaxM{0.012};
inline constexpr int kDefaultFootTerrainStanceGroundMinSamples{2};
inline constexpr double kDefaultFootTerrainSwingXYNudgeMaxM{0.018};
inline constexpr int kDefaultFootTerrainSwingXYNudgeWindowCells{2};
inline constexpr double kDefaultFootTerrainSwingXYNudgeTauMin{0.55};
inline constexpr double kDefaultFootTerrainSwingXYNudgeBlend{0.60};
inline constexpr int kDefaultFusionContactDebounceSamples{2};
inline constexpr int kDefaultFusionTouchdownWindowMs{120};
inline constexpr int kDefaultFusionContactHoldWindowMs{250};
inline constexpr double kDefaultFusionContactRiseTauS{0.018};
inline constexpr double kDefaultFusionContactDecayTauS{0.040};
inline constexpr double kDefaultFusionLiftoffGraceS{0.080};
inline constexpr double kDefaultFusionTouchdownConfirmS{0.040};
inline constexpr double kDefaultFusionTrustDecayPerMismatch{0.18};
inline constexpr double kDefaultFusionPredictiveTrustBias{0.80};
inline constexpr double kDefaultFusionSoftPoseResyncM{0.04};
inline constexpr double kDefaultFusionHardPoseResyncM{0.14};
inline constexpr double kDefaultFusionSoftOrientationResyncRad{0.18};
inline constexpr double kDefaultFusionHardOrientationResyncRad{0.45};
inline constexpr double kDefaultFusionSoftContactMismatchRatio{0.17};
inline constexpr double kDefaultFusionHardContactMismatchRatio{0.42};
inline constexpr int kDefaultFusionCorrectionHoldSamples{3};
inline constexpr double kDefaultFusionCorrectionStrongReleaseFactor{0.72};
inline constexpr double kDefaultFusionCorrectionSoftReleaseFactor{0.84};

struct LoopTimingConfig {
    std::chrono::microseconds bus_loop_period{std::chrono::microseconds{kDefaultBusLoopPeriodUs}};
    std::chrono::microseconds estimator_loop_period{std::chrono::microseconds{kDefaultEstimatorLoopPeriodUs}};
    std::chrono::microseconds control_loop_period{std::chrono::microseconds{kDefaultControlLoopPeriodUs}};
    std::chrono::microseconds safety_loop_period{std::chrono::microseconds{kDefaultSafetyLoopPeriodUs}};
    std::chrono::milliseconds diagnostics_period{std::chrono::milliseconds{kDefaultDiagnosticsPeriodMs}};
    std::chrono::milliseconds command_refresh_period{std::chrono::milliseconds{kDefaultCommandRefreshPeriodMs}};
    std::chrono::milliseconds stand_settling_delay{std::chrono::milliseconds{kDefaultStandSettlingDelayMs}};
};

struct SafetyConfig {
    AngleRad max_tilt_rad{kDefaultMaxTiltRad};
    /** Pre-fall trigger: body roll/pitch rate above this while walking and support is sparse. */
    double rapid_body_rate_radps{kDefaultRapidBodyRateRadps};
    int rapid_body_rate_max_contacts{kDefaultRapidBodyRateMaxContacts};
    DurationUs command_timeout_us{kDefaultCommandTimeoutUs};
    float min_bus_voltage_v{kDefaultMinBusVoltageV};
    float max_bus_current_a{kDefaultMaxBusCurrentA};
    int min_foot_contacts{kDefaultMinFootContacts};
    int max_foot_contacts{kDefaultMaxFootContacts};
    /** Pre-fall trigger: body height loss beyond this margin while walking and support is sparse (legacy if min-safe unset). */
    double body_height_collapse_margin_m{kDefaultBodyHeightCollapseMarginM};
    /** When > 0, trip BODY_COLLAPSE if measured body height (est) falls below this (m); ignores commanded height / governor squat. */
    double body_height_collapse_min_safe_m{kDefaultBodyHeightCollapseMinSafeM};
    int body_height_collapse_max_contacts{kDefaultBodyHeightCollapseMaxContacts};
};

struct GaitConfig {
    LinearRateMps fallback_speed_mag{kDefaultFallbackSpeedMag};
    /** Seconds to blend gait timing, duty, offsets, and stride shape when `GaitType` changes. */
    double transition_blend_s{kDefaultGaitTransitionBlendS};
    /** Seconds to blend from all-stance walk-entry into the commanded walking gait. */
    double walk_entry_blend_s{kDefaultGaitWalkEntryBlendS};
    /** Planar speed used to normalize `vx` / `vy` for automatic stride and cadence scaling. */
    double nominal_planar_speed_mps{kDefaultGaitNominalPlanarSpeedMps};
    /** Yaw rate used to normalize commanded turn rate for scaling. */
    double nominal_yaw_rate_radps{kDefaultGaitNominalYawRateRadps};
    /** Effective radius (m) for converting yaw rate into a tangential speed scale. */
    double turn_nominal_radius_m{kDefaultGaitTurnNominalRadiusM};
    /** Blend factor [0,1] for measured body yaw vs motion intent in `bodyVelocityForFootPlanning`. */
    double foot_estimator_blend{kDefaultFootEstimatorBlend};
    /** Multiplier on preset swing height after velocity scaling (clamped to a safe range). */
    double swing_height_scale{kDefaultSwingHeightScale};
    /** Clamp lower bound for `swing_time_ease` from `buildTargetUnifiedGait` (S-curve on swing phase). */
    double swing_ease_min{kDefaultSwingEaseMin};
    /** Clamp upper bound for `swing_time_ease`. */
    double swing_ease_max{kDefaultSwingEaseMax};
};

inline constexpr double kDefaultGravityFeedforwardMaxGyroRadps{0.35};
inline constexpr double kDefaultGravityFeedforwardAccelNormMarginMps2{1.5};
inline constexpr double kDefaultGravityFeedforwardMaxDeltaCoxaRad{0.08};
inline constexpr double kDefaultGravityFeedforwardMaxDeltaFemurRad{0.12};
inline constexpr double kDefaultGravityFeedforwardMaxDeltaTibiaRad{0.12};
inline constexpr double kDefaultGravityFeedforwardScaleCoxa{0.0};
inline constexpr double kDefaultGravityFeedforwardScaleFemur{1.0};
inline constexpr double kDefaultGravityFeedforwardScaleTibia{1.0};
inline constexpr double kDefaultGravityFeedforwardStiffnessGainScale{1.0};
inline constexpr double kDefaultGravityFeedforwardDeltaLpfTauS{0.0};

/** Joint-space gravity feedforward: biases commanded servo angles from IMU + stance/contact gates. */
enum class GravityFeedforwardMode : std::uint8_t {
    Off = 0,
    Bounded = 1,
    Full = 2,
};

struct GravityFeedforwardConfig {
    bool enabled{false};
    GravityFeedforwardMode mode{GravityFeedforwardMode::Bounded};
    /** Skip feedforward when ‖gyro‖ exceeds this (rad/s). */
    double max_gyro_radps{kDefaultGravityFeedforwardMaxGyroRadps};
    /**
     * Quasi-static IMU gate: require |‖accel‖ − g| ≤ margin (m/s²). Non-positive disables the check.
     */
    double accel_norm_margin_mps2{kDefaultGravityFeedforwardAccelNormMarginMps2};
    /** Multipliers on analytical Δq per joint (coxa model unused → keep 0). */
    double scale_coxa{kDefaultGravityFeedforwardScaleCoxa};
    double scale_femur{kDefaultGravityFeedforwardScaleFemur};
    double scale_tibia{kDefaultGravityFeedforwardScaleTibia};
    /**
     * Scales ωₙ² in the sag map (Δq ∝ τ/(ωₙ²I)). Values below 1 soften the modeled actuator (larger Δq for
     * the same τ); tune to match effective sim/hardware stiffness.
     */
    double stiffness_gain_scale{kDefaultGravityFeedforwardStiffnessGainScale};
    /** First-order low-pass time constant (s) on femur/tibia Δq per leg; 0 disables filtering. */
    double delta_lpf_tau_s{kDefaultGravityFeedforwardDeltaLpfTauS};
    /** Model share of body weight as upward reaction at each stance foot (world +Z), rotated to leg frame. */
    bool include_foot_reaction{true};
    /** Add descendant-link self-weight torques on stance AND swing legs. Uses
     * measured posture and requires valid joint feedback even in Full mode. */
    bool include_self_weight{false};
    double max_delta_coxa_rad{kDefaultGravityFeedforwardMaxDeltaCoxaRad};
    double max_delta_femur_rad{kDefaultGravityFeedforwardMaxDeltaFemurRad};
    double max_delta_tibia_rad{kDefaultGravityFeedforwardMaxDeltaTibiaRad};
};

/** Limits and optional low-pass on the unified body-frame locomotion twist (Stage 1 command layer). */
struct LocomotionCommandConfig {
    bool enable_first_order_filter{true};
    /** Time constant (s) for exponential smoothing while walking; larger = slower/smoother. */
    double filter_time_constant_s{0.10};
    /** Fallback integration step (s) when intent timestamps do not advance. */
    double nominal_dt_s{0.004};
    double max_abs_linear_x_mps{0.50};
    double max_abs_linear_y_mps{0.50};
    double max_abs_linear_z_mps{0.35};
    double max_abs_angular_x_radps{0.85};
    double max_abs_angular_y_radps{0.85};
    double max_abs_angular_z_radps{1.10};

    /**
     * When true, BodyTwist velocities slew toward the clamped target with bounded acceleration
     * (all modes). Mutually exclusive with enable_first_order_filter while walking: enabling
     * chassis accel uses only slew limiting, not the exponential filter.
     */
    bool enable_chassis_accel_limit{true};
    /** Per-tick planar (XY) velocity change cap: max_linear_accel_xy_mps2 * dt. Zero = unlimited. */
    double max_linear_accel_xy_mps2{kDefaultLocomotionMaxLinearAccelXYMps2};
    /** Per-tick Z velocity change cap. Zero = unlimited. */
    double max_linear_accel_z_mps2{kDefaultLocomotionMaxLinearAccelZMps2};
    /** Per-tick change cap for each angular rate component. Zero = unlimited. */
    double max_angular_accel_radps2{kDefaultLocomotionMaxAngularAccelRadps2};
};

struct StreamFreshnessConfig {
    DurationUs max_allowed_age_us{kDefaultCommandTimeoutUs};
    bool require_timestamp{true};
    bool require_nonzero_sample_id{true};
    bool require_monotonic_sample_id{true};
};

struct FreshnessConfig {
    StreamFreshnessConfig estimator{
        kDefaultEstimatorMaxAgeUs,
        true,
        true,
        true};
    StreamFreshnessConfig intent{
        kDefaultIntentMaxAgeUs,
        true,
        true,
        true};
};

struct TelemetryConfig {
    // Explicit observation-only injection; no model or live source auto-start.
    std::shared_ptr<server_shadow::IObservationSessionHealthSource> relative_navigation_shadow{};
    // API opt-in to cached observation-only telemetry; never selects an estimator.
    std::shared_ptr<telemetry::IPracticalLocalObservationSource> practical_local_observer{};
    // API-only, default-null interval observation cache. No producer auto-start
    // or active-estimator/control selection follows from this injection.
    std::shared_ptr<telemetry::INativeSetObservationSource> native_set_observer{};
    hexapod_bridge::body_imu::Settings body_imu{};
    std::shared_ptr<IBodyImuObservationSource> body_imu_observer{};
    hexapod_bridge::flow::Settings optical_flow{};
    std::shared_ptr<IOpticalFlowObservationSource> optical_flow_observer{};
    hexapod_bridge::sonar::Settings sonar_observation{};
    std::shared_ptr<ISonarObservationSource> sonar_observer{};
    bool enabled{false};
    std::string host{"127.0.0.1"};
    int port{9870};
    double publish_rate_hz{30.0};
    double geometry_resend_interval_sec{1.0};
    std::string udp_host{"127.0.0.1"};
    int udp_port{kDefaultTelemetryUdpPort};
    std::chrono::milliseconds publish_period{std::chrono::milliseconds{kDefaultTelemetryPublishPeriodMs}};
    std::chrono::milliseconds geometry_refresh_period{std::chrono::milliseconds{kDefaultTelemetryGeometryRefreshPeriodMs}};
};

struct ReplayLogConfig {
    bool enabled{false};
    std::string file_path{};
};

/** Tuning for `NavLocomotionBridge` when used by scenarios / callers (not applied automatically in core loop yet). */
struct NavBridgeConfig {
    double body_frame_integral_ki_fwd_per_s{kDefaultNavBodyFrameIntegralKiFwdPerS};
    double body_frame_integral_ki_lat_per_s{kDefaultNavBodyFrameIntegralKiLatPerS};
    double body_frame_integral_abs_cap_m_s{kDefaultNavBodyFrameIntegralAbsCapMetersSeconds};
    /** Opt-in §6 live executable footholds adapter for nav.goto. Default off. */
    bool executable_footholds_live{false};
    /** Opt-in §6.2–§6.3 live terrain observation + foothold-admission proposals. Default off. */
    bool terrain_foothold_live{false};
    /** Opt-in §6.4 live gait-choice / obstacle-recovery proposals. Default off. */
    bool obstacle_recovery_live{false};
};

struct CommandGovernorConfig {
    double low_speed_planar_cutoff_mps{kDefaultGovernorLowSpeedPlanarCutoffMps};
    double low_speed_yaw_cutoff_radps{kDefaultGovernorLowSpeedYawCutoffRadps};
    double startup_support_margin_m{kDefaultGovernorStartupSupportMarginM};
    double support_margin_soft_m{kDefaultGovernorSupportMarginSoftM};
    double support_margin_hard_m{kDefaultGovernorSupportMarginHardM};
    double tilt_soft_rad{kDefaultGovernorTiltSoftRad};
    double tilt_hard_rad{kDefaultGovernorTiltHardRad};
    double body_rate_soft_radps{kDefaultGovernorBodyRateSoftRadps};
    double body_rate_hard_radps{kDefaultGovernorBodyRateHardRadps};
    double fusion_trust_soft{kDefaultGovernorFusionTrustSoft};
    double fusion_trust_hard{kDefaultGovernorFusionTrustHard};
    double contact_mismatch_soft{kDefaultGovernorContactMismatchSoft};
    double contact_mismatch_hard{kDefaultGovernorContactMismatchHard};
    double command_accel_soft_mps2{kDefaultGovernorCommandAccelSoftMps2};
    double command_accel_hard_mps2{kDefaultGovernorCommandAccelHardMps2};
    double low_speed_min_scale{kDefaultGovernorLowSpeedMinScale};
    double active_min_scale{kDefaultGovernorActiveMinScale};
    double low_speed_cadence_min_scale{kDefaultGovernorLowSpeedCadenceMinScale};
    double active_cadence_min_scale{kDefaultGovernorActiveCadenceMinScale};
    double body_height_squat_max_m{kDefaultGovernorBodyHeightSquatMaxM};
    double body_height_squat_severity_threshold{kDefaultGovernorBodyHeightSquatSeverityThreshold};
    double swing_floor_boost_m{kDefaultGovernorSwingFloorBoostM};
    double body_height_delta_slew_mps{kDefaultGovernorBodyHeightDeltaSlewMps};
    double ramp_out_health_entry{kDefaultGovernorRampOutHealthEntry};
    double ramp_out_health_abort{kDefaultGovernorRampOutHealthAbort};
    double ramp_out_health_filter_tau_s{kDefaultGovernorRampOutHealthFilterTauS};
    double ramp_out_min_dwell_s{kDefaultGovernorRampOutMinDwellS};
    double ramp_out_abort_persist_s{kDefaultGovernorRampOutAbortPersistS};
};

/** Tuning for LiDAR map–driven swing clearance, stance height bias, and late-swing XY nudges. */
struct FootTerrainConfig {
    bool enable_stance_plane_bias{true};
    bool enable_swing_clearance{true};
    bool enable_swing_xy_nudge{true};
    bool enable_stance_tilt_leveling{true};
    double swing_margin_m{kDefaultFootTerrainSwingMarginM};
    double swing_max_lift_m{kDefaultFootTerrainSwingMaxLiftM};
    double swing_blend{kDefaultFootTerrainSwingBlend};
    double stance_plane_blend{kDefaultFootTerrainStancePlaneBlend};
    double stance_plane_dz_max_m{kDefaultFootTerrainStancePlaneDzMaxM};
    int stance_ground_min_samples{kDefaultFootTerrainStanceGroundMinSamples};
    double swing_xy_nudge_max_m{kDefaultFootTerrainSwingXYNudgeMaxM};
    int swing_xy_nudge_window_cells{kDefaultFootTerrainSwingXYNudgeWindowCells};
    double swing_xy_nudge_tau_min{kDefaultFootTerrainSwingXYNudgeTauMin};
    double swing_xy_nudge_blend{kDefaultFootTerrainSwingXYNudgeBlend};
};

struct FusionConfig {
    bool emit_physics_sim_corrections{true};
    bool suppress_fusion_resets{false};
    int contact_debounce_samples{kDefaultFusionContactDebounceSamples};
    std::chrono::milliseconds touchdown_window{std::chrono::milliseconds{kDefaultFusionTouchdownWindowMs}};
    std::chrono::milliseconds contact_hold_window{std::chrono::milliseconds{kDefaultFusionContactHoldWindowMs}};
    double contact_rise_tau_s{kDefaultFusionContactRiseTauS};
    double contact_decay_tau_s{kDefaultFusionContactDecayTauS};
    double liftoff_grace_s{kDefaultFusionLiftoffGraceS};
    double touchdown_confirm_s{kDefaultFusionTouchdownConfirmS};
    double trust_decay_per_mismatch{kDefaultFusionTrustDecayPerMismatch};
    double predictive_trust_bias{kDefaultFusionPredictiveTrustBias};
    double soft_pose_resync_m{kDefaultFusionSoftPoseResyncM};
    double hard_pose_resync_m{kDefaultFusionHardPoseResyncM};
    double soft_orientation_resync_rad{kDefaultFusionSoftOrientationResyncRad};
    double hard_orientation_resync_rad{kDefaultFusionHardOrientationResyncRad};
    double soft_contact_mismatch_ratio{kDefaultFusionSoftContactMismatchRatio};
    double hard_contact_mismatch_ratio{kDefaultFusionHardContactMismatchRatio};
    int correction_mode_hold_samples{kDefaultFusionCorrectionHoldSamples};
    double correction_mode_strong_release_factor{kDefaultFusionCorrectionStrongReleaseFactor};
    double correction_mode_soft_release_factor{kDefaultFusionCorrectionSoftReleaseFactor};
};

enum class ControlMarginSource : std::uint8_t {
    Nominal = 0,
    Actual = 1,
    Conservative = 2,
};

struct LocomotionRedesignConfig {
    bool emit_telemetry{true};
    bool enable_feasibility_recovery{false};
    bool enable_feasibility_lift_gating{false};
    bool enable_contact_mode_planning{false};
    bool enable_height_policy{false};
    ControlMarginSource control_margin_source{ControlMarginSource::Nominal};
    double high_demand_planar_mps{0.18};
    double high_demand_yaw_radps{0.35};
    double emergency_tilt_rad{0.20};
    double emergency_body_rate_radps{3.0};
    double min_liftoff_margin_m{0.008};
    double support_inset_m{0.002};
};

struct ControlConfig {
    // Default-off observe-only replay/simulation integration; never a control selector.
    probabilistic_observer::Settings probabilistic_observation{};
    std::shared_ptr<probabilistic_observer::IInputSource> probabilistic_input{};
    // API-only, default-off, declared synthetic simulation consumer. No CLI/TOML.
    probabilistic_control::Settings probabilistic_control{};
    native_completed_state::Settings native_completed_control{}; // Default off; simulation scenario coordinator only.
    // Optional virtual acquisition time for deterministic simulator tests only.
    std::shared_ptr<const ISimulationRuntimeClock> simulation_clock{};
    // API-only simulation experiment. Never populated by TOML/CLI parsing.
    native_control::Settings native_set_control{};
    std::shared_ptr<telemetry::INativeSetObservationSource> native_set_control_source{};
    server_imu::ShadowSettings body_imu_shadow{};
    server_flow::VelocityAidSettings flow_velocity_aid{};
    server_sonar::HeightAidSettings sonar_height_aid{};
    LoopTimingConfig loop_timing{};
    SafetyConfig safety{};
    GaitConfig gait{};
    GravityFeedforwardConfig gravity_feedforward{};
    LocomotionCommandConfig locomotion_cmd{};
    FreshnessConfig freshness{};
    TelemetryConfig telemetry{};
    ReplayLogConfig replay_log{};
    NavBridgeConfig nav_bridge{};
    CommandGovernorConfig command_governor{};
    FootTerrainConfig foot_terrain{};
    FusionConfig fusion{};
    LocomotionRedesignConfig locomotion_redesign{};
    LocalMapConfig local_map{};
    LocalPlannerConfig local_planner{};
    bool control_loop_trace_enabled{false};
};

ControlConfig fromParsedToml(const ParsedToml& config);

} // namespace control_config
