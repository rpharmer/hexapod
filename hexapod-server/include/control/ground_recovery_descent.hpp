#pragma once

#include "foot_reachability.hpp"
#include "leg_fk.hpp"
#include "leg_ik.hpp"
#include "rate_feasible_swing.hpp"
#include "support_exchange_preview.hpp"

/** Fit a return for an already airborne foot without a new lateral placement.
 * The ground height must come from a known foothold. The caller retains
 * support ownership and verifies landing contact and load.
 *
 * Short Return budgets (~30 ms after cadence confirmation inside a 40 ms
 * absolute window) cannot use TrapezoidalVelocity: its 40/45 ms lift/descent
 * floors always reject. Recovery has no lift apex (`issued == lift`), so this
 * fits a Smoothstep descent from the captured issued joints into the remaining
 * motion slot. */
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
    // Prefer the Smoothstep peak-slope margin when it fits; otherwise use raw
    // joint travel so a late Return can still close inside the absolute budget.
    constexpr double kSmoothstepPeakSlope = 1.5;
    const double preferred_descent_s = std::max(dt_s, kSmoothstepPeakSlope * *down);
    const double urgent_descent_s = std::max(dt_s, *down);
    const double lift_s = dt_s;  // no apex — start descending from the issued plant
    const double arrival_cap_s = motion_budget_s - dt_s;
    const double descent_need_s =
        (lift_s + preferred_descent_s <= arrival_cap_s + 1e-12) ? preferred_descent_s
                                                                : urgent_descent_s;
    if (lift_s + descent_need_s > arrival_cap_s + 1e-12) {
        return std::nullopt;
    }
    const double arrival_s = lift_s + descent_need_s;
    return RateFeasibleSwing{issued, issued, *landing, lift_s, arrival_s, motion_budget_s, lift_s,
                             SwingJointProfile::Smoothstep};
}
