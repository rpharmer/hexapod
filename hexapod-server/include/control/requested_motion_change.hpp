#pragma once

#include <cmath>

/** Pre-slew stop / reverse / heading change relative to a booked or prior demand. */
enum class RequestedMotionChange { None, Stop, Reverse, Heading };

/** Classify requested planar+yaw motion against a reference demand before slew.
 *  Stop: leave WALK, or travel collapses below the live threshold.
 *  Reverse: body-frame planar cosine below -0.5 while both sides are live.
 *  Heading: frame-consistent yaw-rate sign flip with meaningful magnitude. */
inline RequestedMotionChange classifyRequestedMotionChange(
    double ref_vx_mps, double ref_vy_mps, double ref_yaw_radps,
    double req_vx_mps, double req_vy_mps, double req_yaw_radps,
    bool ref_valid, bool mode_is_walk) {
    constexpr double kMinSpeedMps = 0.02;
    constexpr double kReverseCosine = -0.5;
    constexpr double kMinYawRadps = 0.05;
    if (!mode_is_walk) return RequestedMotionChange::Stop;
    if (!ref_valid) return RequestedMotionChange::None;

    const double ref_speed = std::hypot(ref_vx_mps, ref_vy_mps);
    const double req_speed = std::hypot(req_vx_mps, req_vy_mps);
    if (ref_speed > kMinSpeedMps && req_speed <= kMinSpeedMps) {
        return RequestedMotionChange::Stop;
    }
    if (ref_speed > kMinSpeedMps && req_speed > kMinSpeedMps) {
        const double cosine =
            (ref_vx_mps * req_vx_mps + ref_vy_mps * req_vy_mps) / (ref_speed * req_speed);
        if (cosine < kReverseCosine) return RequestedMotionChange::Reverse;
    }
    if (std::abs(ref_yaw_radps) > kMinYawRadps && std::abs(req_yaw_radps) > kMinYawRadps &&
        ref_yaw_radps * req_yaw_radps < 0.0 &&
        std::abs(req_yaw_radps) >= 0.5 * std::abs(ref_yaw_radps)) {
        return RequestedMotionChange::Heading;
    }
    return RequestedMotionChange::None;
}

inline bool requestedMotionContinues(double ref_vx_mps, double ref_vy_mps, double ref_yaw_radps,
                                     double req_vx_mps, double req_vy_mps, double req_yaw_radps,
                                     bool ref_valid, bool mode_is_walk) {
    return classifyRequestedMotionChange(ref_vx_mps, ref_vy_mps, ref_yaw_radps, req_vx_mps,
                                         req_vy_mps, req_yaw_radps, ref_valid,
                                         mode_is_walk) == RequestedMotionChange::None;
}
