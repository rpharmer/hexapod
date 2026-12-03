#pragma once

#include "foot_reachability.hpp"
#include "leg_fk.hpp"
#include "leg_ik.hpp"
#include "rate_feasible_swing.hpp"
#include "support_exchange_preview.hpp"

#include <algorithm>
#include <cmath>

/** Smoothstep peak slope vs linear travel. Packing descent into raw
 * `swingJointTravelTime` makes the profile request ~1.5× configured vmax. */
inline constexpr double kGroundRecoverySmoothstepPeakSlope = 1.5;

/** True when sampling `plan` at `dt_s` never exceeds configured joint vmax
 * (scaled by `rate_scale`) by more than `slack`. */
inline bool recoveryPlanRespectsJointRateLimit(const RateFeasibleSwing& plan,
                                               const LegGeometry& geometry, double dt_s,
                                               double rate_scale, double slack = 1.01) {
    if (!(dt_s > 0.0) || !(rate_scale > 0.0) || !(plan.duration_s > dt_s)) {
        return false;
    }
    LegState prev = plan.sample(0.0);
    for (double t = dt_s; t <= plan.arrival_s + 0.5 * dt_s; t += dt_s) {
        const LegState cur = plan.sample(std::min(t, plan.arrival_s));
        for (int joint = 0; joint < kJointsPerLeg; ++joint) {
            const double delta =
                cur.joint_state[joint].pos_rad.value - prev.joint_state[joint].pos_rad.value;
            const auto& limits = geometry.servoDynamics[joint];
            const double vmax =
                (delta < 0.0 ? limits.negative_direction.vmax_radps
                             : limits.positive_direction.vmax_radps) *
                rate_scale;
            if (!(vmax > 0.0) || std::abs(delta) / dt_s > vmax * slack + 1e-9) {
                return false;
            }
        }
        prev = cur;
    }
    return true;
}

/** Fit a return for an already airborne foot without a new lateral placement.
 * The ground height must come from a known foothold. The caller retains
 * support ownership and verifies landing contact and load.
 *
 * Short Return budgets (~30 ms after cadence confirmation inside a 40 ms
 * absolute window) cannot use TrapezoidalVelocity: its 40/45 ms lift/descent
 * floors always reject. Recovery has no lift apex (`issued == lift`), so this
 * fits a Smoothstep descent from the captured issued joints into the remaining
 * motion slot.
 *
 * Peak joint rate must stay within configured vmax: Smoothstep needs
 * `kGroundRecoverySmoothstepPeakSlope` × raw travel time. Compressing into raw
 * travel (the prior "urgent" path) accepted 1.5× over-rate plans and broke
 * handback on repeated-diagonal replay. */
inline std::optional<RateFeasibleSwing> fitGroundRecoveryDescent(
    const SupportExchangePose& pose, const LegGeometry& geometry,
    const LegState& issued, const LegState& measured, double ground_world_z,
    double motion_budget_s, double dt_s, double rate_scale) {
    Vec3 ground = pose.toWorld(LegFK{}.footInBodyFrame(measured, geometry).pos_body_m, 0.0);
    if (!(ground_world_z < ground.z)) return std::nullopt;
    ground.z = ground_world_z;
    const Vec3 endpoint = pose.toBody(ground, 0.0);
    if (!foot_reachability::footInReachAnnulus(geometry, endpoint)) return std::nullopt;
    const auto landing = LegIK::solveReachableFoot(FootTarget{endpoint}, geometry);
    if (!landing) return std::nullopt;
    if (!(std::isfinite(motion_budget_s) && std::isfinite(dt_s) && dt_s >= 0.001 &&
          motion_budget_s > 3.0 * dt_s && rate_scale > 0.0)) {
        return std::nullopt;
    }

    const auto down = swingJointTravelTime(issued, *landing, geometry, rate_scale);
    if (!down || !std::isfinite(*down) || *down < 0.0) {
        return std::nullopt;
    }
    // Require peak-slope time so Smoothstep never asks above configured vmax.
    const double descent_need_s =
        std::max(dt_s, kGroundRecoverySmoothstepPeakSlope * *down);
    const double lift_s = dt_s;  // no apex — start descending from the issued plant
    const double arrival_cap_s = motion_budget_s - dt_s;
    if (lift_s + descent_need_s > arrival_cap_s + 1e-12) {
        return std::nullopt;
    }
    const double arrival_s = lift_s + descent_need_s;
    RateFeasibleSwing plan{issued, issued, *landing, lift_s, arrival_s, motion_budget_s, lift_s,
                           SwingJointProfile::Smoothstep};
    if (!recoveryPlanRespectsJointRateLimit(plan, geometry, dt_s, rate_scale)) {
        return std::nullopt;
    }
    return plan;
}
