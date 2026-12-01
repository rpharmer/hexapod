#pragma once

#include "motion_intent_utils.hpp"
#include "types.hpp"

struct BodyPoseSetpoint {
    double roll_rad{0.0};
    double pitch_rad{0.0};
    double yaw_rad{0.0};
    double body_height_m{0.14};
};

/** Base orientation and height from `MotionIntent`, plus motion-dependent lean scaled by stability margin. */
BodyPoseSetpoint computeBodyPoseSetpoint(const MotionIntent& intent,
                                         const PlanarMotionCommand& cmd,
                                         double static_stability_margin_m,
                                         double stride_phase_rate_hz);

/**
 * Add this to pose pitch to reverse the vx pitch lean when `vx < 0`.
 * Forward commands return 0. The default pose is unchanged unless the caller adds it.
 */
double reversePitchLeanSignFlipRad(const PlanarMotionCommand& cmd,
                                   double static_stability_margin_m,
                                   double stride_phase_rate_hz);
