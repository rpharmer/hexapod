#pragma once

#include "control_config.hpp"
#include "command_governor.hpp"
#include "gait_params.hpp"
#include "twist_field.hpp"
#include "types.hpp"

#include <array>

/**
 * Parametric gait timing only: which legs are in swing vs stance and when (duty, phase offsets,
 * cadence, transition blending, speed-based preset blends). Does not own spatial foot paths —
 * foothold + `swing_trajectory` + stance integration do.
 */
class GaitScheduler {
public:
    explicit GaitScheduler(control_config::GaitConfig config = {});

    void reset();
    [[nodiscard]] bool blending() const { return !transition_start_us_.isZero(); }
    // Advance the next schedule to stance for a landed, independently executed tripod.
    bool adoptTripodTouchdown(const GaitState& scheduled, int landed_leg);
    /// Test-only: seed the stride integrator and last committed gait from a dump.
    void debugRestore(const GaitState& gait);
    GaitState preview(const RobotState& est,
                      const MotionIntent& intent,
                      const SafetyState& safety,
                      const BodyTwist& cmd_twist,
                      const CommandGovernorState& governor = CommandGovernorState{});
    GaitState update(const RobotState& est,
                      const MotionIntent& intent,
                      const SafetyState& safety,
                      const BodyTwist& cmd_twist,
                      const CommandGovernorState& governor = CommandGovernorState{});

private:
    control_config::GaitConfig config_{};
    double wrap01(double x) const;
    GaitState compute(const RobotState& est,
                      const MotionIntent& intent,
                      const SafetyState& safety,
                      const BodyTwist& cmd_twist,
                      const CommandGovernorState& governor,
                      bool commit_state);
    double phase_accum_{0.0};
    TimePointUs last_update_us_{};
    /// Spent load-aware phase-hold budget, refilled once no planned swing drags.
    double drag_hold_s_{0.0};

    GaitType committed_gait_{GaitType::TRIPOD};
    bool committed_initialized_{false};
    UnifiedGaitDescription transition_from_snap_{};
    UnifiedGaitDescription last_blended_{};
    TimePointUs transition_start_us_{};
    bool have_last_blended_{false};
    bool walk_entry_blend_{false};
    double transition_duration_s_{};
    double transition_delay_s_{};
    bool finite_tripod_entry_{};
    bool wave_to_tripod_blend_{};
    std::array<double, kNumLegs> previous_raw_phase_{};
    std::array<bool, kNumLegs> reverse_wrap_hold_{};
    // A gait-type change already has a blend.  Keep STAND -> WALK separate so the first
    // walking frame is a six-leg stance frame rather than an immediate mid-swing tripod.
    bool was_walking_{false};

    double last_cmd_vx_mps_{0.0};
    double last_cmd_vy_mps_{0.0};
    /// Time the measured-lift clock has already slowed this low-foot episode.
    double measured_lift_stretch_s_{0.0};
};

/** Enable the paired gait-timing and lift policy in native simulation. */
bool nativeGaitHandoffScreenEnabled();
/** Enable fresh swing timing and its paired touchdown policy in native simulation. */
bool nativeWaveReleaseClockEnabled();

namespace gait_scheduler_detail {

/**
 * Shared-phase scale while an early-swing foot is still near the ground.
 * Returns 0.5 only for a fresh native-WAVE lift. Otherwise 1.
 */
double measuredLiftClockScale(bool screen_enabled,
                              bool native_wave,
                              double swing_tau,
                              double measured_clearance_m,
                              double stretch_age_s);

} // namespace gait_scheduler_detail
