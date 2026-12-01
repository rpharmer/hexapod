#pragma once

#include "types.hpp"

#include <array>

struct LocomotionFeasibility;

struct LocomotionStabilityConfig {
    /** Minimum clearance from projected COM to support boundary when allowing a liftoff (m). */
    double min_margin_required_m{0.008};
    /** Extra inward margin applied when testing support polygons (m). */
    double support_inset_m{0.002};
    /** Phase span (cycle fraction) before liftoff where support checks gate the swing. */
    double liftoff_gate_phase_span{0.07};
    /** Stride rates below this (Hz) use stricter margin requirements. */
    double slow_stride_hz_threshold{0.78};
    /** Multiplier on `min_margin_required_m` during slow gaits. */
    double slow_gait_margin_multiplier{0.85};
    /**
     * Max consecutive control ticks a contralateral pending-receiver pair may
     * extend the liftoff hold (Batch F membership screen). ~one swing slot at 200 Hz.
     */
    int pending_receiver_max_hold_ticks{48};
};

class LocomotionStability {
public:
    explicit LocomotionStability(LocomotionStabilityConfig config = {});

    /** Updates stance hold flags, per-leg liftoff clearance diagnostics, and the static support margin. */
    void apply(const RobotState& est,
               const MotionIntent& intent,
               GaitState& gait,
               const LocomotionFeasibility* feasibility = nullptr,
               const SafetyState& safety = {});

    void reset();

private:
    LocomotionStabilityConfig config_{};
    std::array<int, kNumLegs> pending_pair_hold_ticks_{};
    bool pending_receiver_budget_freeze_{false};
    std::array<bool, kNumLegs> pending_group_release_{};
    std::array<bool, kNumLegs> approved_group_release_{};
};
