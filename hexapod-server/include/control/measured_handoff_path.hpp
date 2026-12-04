#pragma once

#include "measured_handoff_coordinator.hpp"

#include <algorithm>
#include <cmath>

/** Assessment of booked receiver anchors vs measured stance / load. */
struct BookedSupportPathAssessment {
    bool anchors_held{true};
    unsigned unloaded_receivers{};
    double worst_anchor_drift_m{};

    [[nodiscard]] bool ok() const {
        return anchors_held && unloaded_receivers == 0;
    }
};

/** Compare booked server-world anchors (horizontal XY) and receiver load against the
 * reservation. Missing measured points fail the held-anchor check when the
 * path was recorded as valid. */
inline BookedSupportPathAssessment assessBookedSupportPath(
    const MeasuredHandoffCoordinator::Request::BookedSupportPath& path,
    unsigned support_mask,
    unsigned loaded_mask,
    const std::array<std::optional<Vec3>, kNumLegs>& measured_world,
    bool have_measured) {
    BookedSupportPathAssessment out{};
    if (!path.valid || support_mask == 0) return out;
    for (int foot = 0; foot < kNumLegs; ++foot) {
        if ((support_mask & (1u << foot)) == 0) continue;
        if ((loaded_mask & (1u << foot)) == 0) ++out.unloaded_receivers;
        if (!have_measured) continue;
        const auto& booked = path.receiver_world[foot];
        const auto& measured = measured_world[foot];
        if (!booked || !measured) {
            out.anchors_held = false;
            continue;
        }
        // Both points are in the server's Z-up world frame.
        const double drift =
            std::hypot(booked->x - measured->x, booked->y - measured->y);
        out.worst_anchor_drift_m = std::max(out.worst_anchor_drift_m, drift);
        if (!(std::isfinite(drift) && drift <= path.anchor_drift_m)) {
            out.anchors_held = false;
        }
    }
    return out;
}
