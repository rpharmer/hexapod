#pragma once

#include <optional>

#include "body_controller.hpp"
#include "command_governor.hpp"
#include "control_config.hpp"
#include "gait_scheduler.hpp"
#include "leg_ik.hpp"
#include "local_map.hpp"
#include "locomotion_command.hpp"
#include "locomotion_feasibility.hpp"
#include "locomotion_stability.hpp"
#include "wave_swing_execution.hpp"
#include "runtime_resource_monitoring.hpp"
#include "types.hpp"
#include "in_place_turn_hold.hpp"
#include "tripod_support_exchange.hpp"

struct PipelineStepResult {
    BodyTwist shaped_command{};
    NativeMotionTrackingDiagnostics native_motion_tracking{};
    LegTargets leg_targets{};
    JointTargets joint_targets{};
    ControlStatus status{};
    GaitState gait_state{};
    CommandGovernorState command_governor{};
    LocomotionFeasibility locomotion_feasibility{};
    std::array<bool, kNumLegs> stroke_clamp_hit{};
    std::array<bool, kNumLegs> workspace_xy_hit{};
    std::array<bool, kNumLegs> ik_reach_clamp_hit{};
    std::array<double, kNumLegs> latched_stroke_length_m{};
    std::array<Vec3, kNumLegs> latched_plant_position_m{};
    R2SwingDecompSnapshot r2_swing_decomp{};
    // The fitted executor owns this leg's trajectory through touchdown.
    int fitted_wave_swing_leg{-1};
};

class ControlPipeline {
public:
    explicit ControlPipeline(control_config::GaitConfig gait_config = {},
                             control_config::LocomotionCommandConfig loco_config = {},
                             control_config::SafetyConfig safety_config = {},
                             control_config::CommandGovernorConfig governor_config = {},
                             control_config::FootTerrainConfig foot_terrain_config = {},
                             control_config::GravityFeedforwardConfig gravity_feedforward_config = {},
                             control_config::LocomotionRedesignConfig locomotion_redesign_config = {},
                             runtime_resource_monitoring::Profiler* profiler = nullptr,
                             bool absolute_position_feedback = false);

    void reset();
    /// Test-only: restore last gait / stride integrator from a turn-entry dump.
    void debugRestoreGaitHistory(const GaitState& gait);
    [[nodiscard]] const control_config::CommandGovernorConfig& commandGovernorConfig() const;
    PipelineStepResult runStep(const RobotState& estimated,
                               const MotionIntent& intent,
                               const SafetyState& safety_state,
                               bool bus_ok,
                               uint64_t loop_counter,
                               const LocalMapSnapshot* terrain_snapshot = nullptr,
                               double control_dt_s = 0.004,
                               const JointTargets* issued_targets = nullptr,
                               const RobotState* raw_sim_sample = nullptr);

private:
    /**
     * A pure in-place turn commands zero planar velocity, so nothing closes a
     * loop on body translation: any per-stride asymmetry integrates straight
     * into the scored `net_horizontal_distance_m`. Leftover §4.2 measures
     * 0.04 m/s of parasitic translation and a 144 mm migration of the rotation
     * centre. This adds a bounded body-frame planar command opposing measured
     * drift from the latched turn origin, so "in place" is regulated rather
     * than assumed. Gait timing, duty and stroke are untouched.
     */
    void applyInPlaceTurnTranslationHold(const RobotState& estimated,
                                         const MotionIntent& intent,
                                         BodyTwist& cmd_twist);

    void applyHeldWaveReleaseClock(const RobotState& estimated, const MotionIntent& intent,
                                  const SafetyState& safety, TimePointUs clock, double control_dt_s,
                                  bool walking, bool phase_frozen, GaitState& gait);
    void applyOrdinaryWaveReleaseGate(const RobotState& estimated, const SafetyState& safety,
                                      TimePointUs command_clock, bool enabled, bool trace_steps,
                                      GaitState& gait);
    void applyWaveReplacementReservation(const RobotState& estimated, const MotionIntent& intent,
                                         const SafetyState& safety, TimePointUs clock, double control_dt_s,
                                         bool walking, GaitState& gait);

    struct HeldWaveRelease {
        std::uint64_t hold_us{};
        std::uint64_t release_us{};
        double swing_s{};
    };
    std::array<HeldWaveRelease, kNumLegs> held_wave_releases_{};
    std::optional<GaitType> previous_release_gait_;
    TimePointUs ripple_to_wave_release_start_{};
    std::optional<GaitType> previous_reservation_gait_;
    std::optional<WaveSwingReservation> wave_reservation_;
    bool wave_reservation_entry_{false};
    std::uint64_t wave_reservation_tick_us_{};
    WaveStepExecutor wave_step_{};
    std::optional<GaitType> wave_step_previous_gait_;
    bool wave_step_admit_{};
    struct WaveHandoff {
        WaveOpeningTouchdowns touchdowns;
        std::optional<WaveRestartReleaseProof> restart_release;
        std::optional<BodyTwist> command;
        std::uint64_t deadline_us{};
        bool opening{};
        bool waiting_for_schedule{};
        std::uint64_t height_until_us{};
        double supported_height_m{};
        std::array<bool, kNumLegs> partial{};
        bool restarting_from_stance{};
        bool after_stop{};
    } wave_handoff_;
    struct WaveCapture {
        SupportExchangePose brake;
        std::array<std::optional<Vec3>, kNumLegs> issued_anchors{};
        std::uint64_t start_us{};
        unsigned support_mask{};
    };
    struct WaveEntryPreparation {
        std::uint64_t deadline_us{};
        std::uint64_t last_sample{};
        int donor{-1};
        unsigned backup_mask{};
        unsigned prepared_samples{};
        std::optional<WaveCapture> transfer;
        std::optional<Vec3> support_goal_world;
        double transfer_s{};
        double advance_s{};
        bool ready{};
    } wave_entry_preparation_;
    struct IssuedWaveFlight {
        std::uint64_t deadline_us{};
        std::uint64_t sample_id{};
        unsigned clear_samples{};
    };
    std::array<IssuedWaveFlight, kNumLegs> issued_wave_flights_{};
    std::optional<MotionIntent> outgoing_wave_intent_;
    struct ContactWaveFallback {
        struct StanceReturn {
            int leg;
            LegState target;
            bool previous_sample_holding{};
        };
        struct ApproachReturn {
            WaveCapture hold;
            int outgoing_leg;
            bool landed{};
        };
        std::optional<ApproachReturn> approach_return;
        std::optional<WaveCapture> capture;
        std::optional<StanceReturn> stance_return;
        struct FirstLiftSupport {
            int donor;
            unsigned primary;
            unsigned backup;
            double preload_m{};
            double planar_shift_m{};
        };
        std::optional<FirstLiftSupport> first_lift_support;
        std::uint64_t planted_load_triangles{};
        std::uint64_t last_reach_adjustment_us{};
        double reach_drop_m{};
        std::array<std::optional<double>, kNumLegs> retained_phases{};
        std::uint64_t queued_us{};
        std::uint64_t approach_triangles{};
        std::array<double, 1u << kNumLegs> loaded_s{};
        std::uint64_t approach_drain_us{};
        double approach_scale{1.0};
        double approach_cycle_s{};
        bool capture_aborted{};
        bool active{};
        bool braking{true};
        std::uint64_t sample_id{};
        std::uint64_t triangles{};
        unsigned unloaded{};
        unsigned completed_legs{};
        bool owns_step{};
        bool step_failed{};
    } contact_wave_fallback_;
    bool wave_restart_after_stop_{};
    std::uint64_t wave_opening_return_traction_until_us_{};
    bool wave_opening_return_after_stop_{};
    enum class OrdinaryWaveRelease { Scheduled, Waiting, Cancelled };
    std::array<OrdinaryWaveRelease, kNumLegs> ordinary_wave_releases_{};
    std::uint64_t contact_referenced_landing_us_{};
    std::optional<double> tripod_entry_body_height_m_;
    std::optional<double> outgoing_wave_height_m_;
    std::uint64_t tripod_height_descend_after_us_{};
    std::uint64_t last_wave_motion_preview_us_{};
    std::array<bool, kNumLegs> wave_step_finished_{};
    std::array<bool, kNumLegs> wave_step_deferred_{};
    std::array<DeferredWaveSwing, kNumLegs> ordinary_wave_steps_{};

    runtime_resource_monitoring::Profiler* profiler_{nullptr};
    CommandGovernor command_governor_{};
    GaitScheduler gait_;
    LocomotionCommandProcessor loco_cmd_{};
    LocomotionStability locomotion_stability_{};
    BodyController body_;
    LegIK ik_;
    control_config::GravityFeedforwardConfig gravity_feedforward_{};
    control_config::LocomotionRedesignConfig locomotion_redesign_{};
    GaitState last_gait_state_{};
    bool have_last_gait_state_{false};
    InPlaceTurnHold turn_hold_{};
    TripodSupportExchange tripod_exchange_{};
    bool absolute_position_feedback_{false};
    bool have_tripod_exchange_cmd_{false};
    // Pre-slew requested planar+yaw (not the slew-limited cmd_twist).
    double previous_exchange_cmd_vx_{};
    double previous_exchange_cmd_vy_{};
    double previous_exchange_cmd_yaw_{};
    bool previous_commanded_stop_{false};
};
