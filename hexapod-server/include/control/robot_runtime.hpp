#pragma once

#include "control_pipeline.hpp"
#include "control_config.hpp"
#include "double_buffer.hpp"
#include "estimator.hpp"
#include "native_set_control_aid.hpp"
#include "probabilistic_control_aid.hpp"
#include "native_completed_control_aid.hpp"
#include "native_coxa_handoff_screen.hpp"
#include "native_phased_cycle.hpp"
#include "freshness_policy.hpp"
#include "hardware_bridge.hpp"
#include "logger.hpp"
#include "navigation_manager.hpp"
#include "replay_logger.hpp"
#include "process_resource_monitoring.hpp"
#include "runtime_resource_monitoring.hpp"
#include "runtime_diagnostics_reporter.hpp"
#include "runtime_freshness_gate.hpp"
#include "runtime_timing_metrics.hpp"
#include "safety_supervisor.hpp"
#include "telemetry_publisher.hpp"
#include "sim_hardware_bridge.hpp"
#include "types.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <optional>

class RobotRuntime {
public:
    RobotRuntime(std::unique_ptr<IHardwareBridge> hw,
                 std::unique_ptr<IEstimator> estimator,
                 std::shared_ptr<logging::AsyncLogger> logger,
                 control_config::ControlConfig config = {},
                 std::unique_ptr<telemetry::ITelemetryPublisher> telemetry_publisher = telemetry::makeNoopTelemetryPublisher(),
                 std::unique_ptr<replay::IReplayLogger> replay_logger = replay::makeNoopReplayLogger());

    bool init();
    void startTelemetry();

    void busStep();
    void estimatorStep();
    void controlStep();
    void safetyStep();
    void diagnosticsStep();
    // Single-owner simulator phases. The caller advances the registered
    // acquisition clock and passes the scheduled release for real-time pipeline ticks.
    bool nativePhasedDispatch(std::optional<native_completed_state::PhasedCycle::Clock::time_point> release = {});
    // Optional outer coordinator wait for the exact endpoint, not a control or estimator call.
    std::optional<double> nativePhasedAwaitReadyUs();
    bool nativePhasedConsume();
    double nativePhasedLastHandoffUs() const { return native_handoff_us_; }

    void setMotionIntent(const MotionIntent& intent);
    void setMotionIntentForTest(const MotionIntent& intent);
    bool setSimFaultToggles(const SimHardwareFaultToggles& toggles);
    /** Sim/scenario tests: AND-mask `SafetyState::leg_enabled` after supervisor evaluate; nullopt disables. */
    void setSafetyLegEnabledTestMask(std::optional<std::array<bool, kNumLegs>> mask);
    void setNavigationManager(std::unique_ptr<NavigationManager> navigation_manager);
    void setCommandAuthorityTelemetry(const telemetry::ControlStepTelemetry::CommandAuthorityTelemetry& authority);
    ControlStatus getStatus() const;
    SafetyState getSafetyState() const;

    /** Latest estimated state (for navigation / tests; same buffer the control step reads). */
    [[nodiscard]] RobotState estimatedSnapshot() const { return estimated_state_.read(); }
    [[nodiscard]] RobotState rawSnapshot() const { return raw_state_.read(); }
    [[nodiscard]] probabilistic_observation::Snapshot probabilisticObservationSnapshot()const {
        return probabilistic_observer_?probabilistic_observer_->snapshot(runtimeNow().value):probabilistic_observation::Snapshot{};
    }
    /** Latest gait state (for tests and targeted stability diagnostics). */
    [[nodiscard]] GaitState gaitSnapshot() const { return gait_state_.read(); }
    /** Latest command-governor snapshot from the control pipeline. */
    [[nodiscard]] CommandGovernorState commandGovernorSnapshot() const { return command_governor_state_.read(); }
    /** Effective post-navigation intent, for diagnostics and live-command validation. */
    [[nodiscard]] MotionIntent effectiveMotionIntentSnapshot() const { return effective_motion_intent_.read(); }
    /** Latest measured-vs-commanded locomotion diagnostics snapshot. */
    [[nodiscard]] telemetry::LocomotionDebugSnapshot locomotionDebugSnapshot() const {
        return locomotion_debug_.read();
    }
    [[nodiscard]] LocomotionFeasibility locomotionFeasibilitySnapshot() const {
        return locomotion_feasibility_.read();
    }
    [[nodiscard]] std::array<bool, kNumLegs> strokeClampHitSnapshot() const {
        return stroke_clamp_hit_.read();
    }
    [[nodiscard]] std::array<bool, kNumLegs> workspaceXyHitSnapshot() const {
        return workspace_xy_hit_.read();
    }
    [[nodiscard]] std::array<bool, kNumLegs> ikReachClampHitSnapshot() const {
        return ik_reach_clamp_hit_.read();
    }
    [[nodiscard]] std::array<bool, kNumLegs> slewClampHitSnapshot() const {
        return slew_clamp_hit_.read();
    }
    /// Test-only P5: restore gait history, governor snapshot, and contact anchors.
    void debugRestoreTurnEntryController(const GaitState& gait,
                                         const CommandGovernorState& governor,
                                         const std::array<bool, kNumLegs>& anchor_valid,
                                         const std::array<Vec3, kNumLegs>& anchor_world);
    [[nodiscard]] const NavigationManager* navigationManager() const { return navigation_manager_.get(); }
    [[nodiscard]] NavigationManager* navigationManager() { return navigation_manager_.get(); }

private:
    bool nativePhaseAllows(const RobotState& raw, const RobotState* estimate = nullptr) const;
    void invalidateNativePhase(RobotState& state);
    enum class NativePhase {Idle, Bus, Consume};
    NativePhase native_phase_{NativePhase::Idle};
    native_completed_state::PhasedCycle native_cycle_{};
    native_completed_state::PhasedCycle native_previous_cycle_{};
    native_completed_state::SourceIdentity native_base_source_{};
    uint64_t native_base_sample_{};
    bool native_target_pending_{}, native_phase_armed_{};
    std::optional<JointTargets> native_issued_targets_;
    double native_handoff_us_{};
    TimePointUs native_stand_blend_start_{};
    JointTargets native_stand_blend_from_{};
    NativeCoxaHandoffScreen native_coxa_handoff_{};
    struct GaitHandoffLiftState {
        struct Swing {
            bool support_hold_seen{};
            bool considered{};
            std::uint64_t priority_start_us{};
        };
        std::array<Swing, kNumLegs> swings{};
        std::optional<GaitType> previous_gait;
        std::uint64_t wave_to_tripod_us{};
    };
    GaitHandoffLiftState gait_handoff_lift_{};
    void applyGaitHandoffLift(const RobotState& raw, const SafetyState& safety, const GaitState& gait,
                             std::uint64_t tick, bool wave_to_tripod, const JointTargets& previous,
                             JointTargets& targets, double dt_s, double slew_scale,
                             int fitted_wave_swing_leg);
    TimePointUs runtimeNow() const noexcept;
    MotionIntent resolveEffectiveIntent(const RobotState& est, TimePointUs now);
    struct FusionControlPolicy {
        double aggressiveness_scale{1.0};
        bool force_stand{false};
    };
    FusionControlPolicy applyFusionConsistency(const RobotState& est,
                                              TimePointUs now,
                                              const LocalMapSnapshot* terrain_snapshot);
    static void scaleMotionIntent(MotionIntent& intent, double scale);
    struct ControlInputSnapshot {
        TimePointUs now{};
        RobotState raw{};
        RobotState estimated{};
        MotionIntent intent{};
        SafetyState safety_state{};
        JointTargets previous_joint_targets{};
        GaitState previous_gait_state{};
        const LocalMapSnapshot* terrain_snapshot{nullptr};
        TimePointUs terrain_timestamp_us{};
        FreshnessPolicy::Evaluation freshness{};
        uint64_t loop_counter{0};
        bool bus_ok{false};
    };
    void maybePublishTelemetry(const ControlInputSnapshot& snapshot);
    void maybeWriteReplayRecord(const ControlInputSnapshot& snapshot);

    std::unique_ptr<IHardwareBridge> hw_;
    std::unique_ptr<IEstimator> estimator_;
    std::shared_ptr<logging::AsyncLogger> logger_;
    control_config::ControlConfig config_;
    native_control::SimulationIntervalAid native_set_control_aid_;
    probabilistic_control::SimulationAid probabilistic_control_aid_;
    native_completed_state::SimulationAid native_completed_control_aid_;
    std::unique_ptr<probabilistic_observer::Observer> probabilistic_observer_;
    server_sonar::HeightAid sonar_height_aid_;
    server_flow::VelocityAid flow_velocity_aid_;
    server_imu::BodyShadow body_imu_shadow_;
    std::unique_ptr<telemetry::ITelemetryPublisher> telemetry_publisher_;
    std::unique_ptr<replay::IReplayLogger> replay_logger_;

    ControlPipeline pipeline_;
    SafetySupervisor safety_;
    FreshnessPolicy freshness_policy_;
    std::unique_ptr<NavigationManager> navigation_manager_{};

    std::atomic<uint64_t> control_loop_counter_{0};
    std::atomic<uint64_t> control_dt_sum_us_{0};
    std::atomic<uint64_t> control_jitter_max_us_{0};
    std::atomic<uint64_t> stale_intent_count_{0};
    std::atomic<uint64_t> stale_estimator_count_{0};
    std::atomic<uint64_t> raw_sample_seq_{0};
    uint64_t last_async_raw_sample_id_{0};
    uint64_t last_async_estimator_sample_id_{0};
    uint64_t last_async_submitted_control_loop_{0};
    TimePointUs async_raw_expires_at_us_{};
    TimePointUs async_startup_deadline_us_{};
    std::atomic<bool> async_startup_faulted_{false};
    std::atomic<uint64_t> intent_sample_seq_{0};
    RuntimeFreshnessGate freshness_gate_;
    RuntimeTimingMetrics timing_metrics_;
    resource_monitoring::ProcessResourceSampler process_resource_sampler_;
    runtime_resource_monitoring::Profiler resource_profiler_{runtime_resource_monitoring::kSectionLabels};
    std::optional<resource_monitoring::ProcessResourceSnapshot> last_process_resources_{};
    std::optional<telemetry::ResourceSectionSummary> last_resource_sections_{};
    RuntimeDiagnosticsReporter diagnostics_reporter_;
    TimePointUs last_estimator_snapshot_log_us_{};

    DoubleBuffer<RobotState> raw_state_;
    DoubleBuffer<RobotState> estimated_state_;
    DoubleBuffer<MotionIntent> motion_intent_;
    DoubleBuffer<MotionIntent> effective_motion_intent_;
    DoubleBuffer<SafetyState> safety_state_;
    DoubleBuffer<LegTargets> leg_targets_;
    DoubleBuffer<GaitState> gait_state_;
    DoubleBuffer<CommandGovernorState> command_governor_state_;
    DoubleBuffer<JointTargets> joint_targets_;
    DoubleBuffer<telemetry::LocomotionDebugSnapshot> locomotion_debug_;
    DoubleBuffer<LocomotionFeasibility> locomotion_feasibility_;
    DoubleBuffer<std::array<bool, kNumLegs>> stroke_clamp_hit_;
    DoubleBuffer<std::array<bool, kNumLegs>> workspace_xy_hit_;
    DoubleBuffer<std::array<bool, kNumLegs>> ik_reach_clamp_hit_;
    DoubleBuffer<std::array<bool, kNumLegs>> slew_clamp_hit_;
    DoubleBuffer<ControlStatus> status_;

    TimePointUs next_telemetry_publish_at_{};
    TimePointUs next_geometry_refresh_at_{};
    uint64_t last_effective_intent_estimator_sample_id_{0};
    uint64_t last_fusion_reset_sample_id_{0};
    uint64_t last_fusion_correction_sample_id_{0};
    FaultCode last_logged_safety_fault_{FaultCode::NONE};
    bool last_logged_recovery_hold_active_{false};
    RecoveryStage last_logged_recovery_stage_{RecoveryStage::None};
    std::uint8_t last_fusion_correction_mode_{0};
    telemetry::FusionCorrectionTelemetry last_fusion_correction_{};
    telemetry::ControlStepTelemetry::CommandAuthorityTelemetry last_command_authority_{};
    TimePointUs next_local_map_publish_at_{};
    std::atomic<uint64_t> fusion_hard_reset_request_count_{0};
    std::atomic<uint64_t> fusion_resync_request_count_{0};
    std::atomic<uint64_t> fusion_emit_soft_count_{0};
    std::atomic<uint64_t> fusion_emit_strong_count_{0};
    std::atomic<uint64_t> fusion_emit_hard_reset_count_{0};
    std::atomic<uint64_t> fusion_suppressed_count_{0};
    std::array<bool, kNumLegs> contact_anchor_valid_{};
    std::array<Vec3, kNumLegs> contact_anchor_world_{};
    std::array<double, kNumLegs> contact_anchor_max_drift_m_{};
    std::optional<std::array<bool, kNumLegs>> safety_leg_enabled_test_mask_{};
};
