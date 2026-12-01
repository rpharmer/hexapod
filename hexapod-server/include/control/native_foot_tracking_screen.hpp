#pragma once

#include "kinematics/math_types.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

// Test-local spatial companion to native PI. Timing and production defaults
// are unchanged. Callers must additionally require an active native tracker.
inline bool nativeFootTrackingSelected() {
    static const bool selected=[] {
        const char* value=std::getenv("HEXAPOD_NATIVE_FOOT_TRACKING_SCREEN");
        return value&&std::strcmp(value,"1")==0;
    }();
    return selected;
}

inline bool nativeYawNormalizationSelected() {
    static const bool selected=[] {
        const char* value=std::getenv("HEXAPOD_NATIVE_YAW_NORMALIZATION_SCREEN");
        return value&&std::strcmp(value,"1")==0;
    }();
    return selected;
}

inline double nativeTrackingStrokeBudget(double previous,const Vec3& foot_velocity,
                                         double duty,double frequency_hz) {
    if(!(frequency_hz>0&&std::isfinite(frequency_hz)&&duty>0&&duty<=1&&std::isfinite(duty)))
        return previous;
    const double candidate=std::hypot(foot_velocity.x,foot_velocity.y)*(duty/frequency_hz);
    return std::isfinite(candidate)?std::max(previous,candidate):previous;
}
