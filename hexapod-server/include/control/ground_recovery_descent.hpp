#pragma once

#include "foot_reachability.hpp"
#include "leg_fk.hpp"
#include "leg_ik.hpp"
#include "rate_feasible_swing.hpp"
#include "support_exchange_preview.hpp"

/** Fit a return for an already airborne foot without a new lateral placement.
 * The ground height must come from a known foothold. The caller retains
 * support ownership and verifies landing contact and load. */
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
    return fitRateFeasibleSwing(issued, issued, *landing, geometry, motion_budget_s,
        dt_s, rate_scale, SwingJointProfile::TrapezoidalVelocity, true);
}
