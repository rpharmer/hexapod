#pragma once

#include "hexapod_dynamics_constants.hpp"
#include "types.hpp"

#include <array>
#include <cmath>
#include <cstdint>

struct CoxaHandoffObservation {
    bool valid{false};
    bool planned_stance{false};
    bool measured_contact{false};
    bool stability_hold{false};
    bool outside_error_band{false};
};

class NativeCoxaHandoffScreen {
public:
    // Arm only for a recent touchdown when WAVE changes gait and yaw pose.
    // A scheduled swing alone cannot release the bound on a loaded foot.
    std::array<double, kNumLegs> update(
        std::uint64_t now_us, GaitType gait, double yaw_rad, double dt_s,
        const std::array<CoxaHandoffObservation, kNumLegs>& observations) {
        const bool contiguous = now_us > last_us_ && (now_us - last_us_) * 1e-6 <= 1.5 * dt_s;
        if (!contiguous) legs_ = {};
        const bool changed_from_wave = contiguous && last_gait_ == GaitType::WAVE && gait != last_gait_ &&
            std::abs(std::remainder(yaw_rad - last_yaw_rad_, 2.0 * kPi)) > 1e-6;
        last_us_ = now_us;
        last_gait_ = gait;
        last_yaw_rad_ = yaw_rad;

        std::array<double, kNumLegs> blends{};
        for (std::size_t leg = 0; leg < legs_.size(); ++leg) {
            const auto& observation = observations[leg];
            auto& state = legs_[leg];
            if (!observation.valid) {
                state = {};
                continue;
            }
            if (!observation.measured_contact) state.contact_since_us = 0;
            else if (!state.contact_since_us) state.contact_since_us = now_us;
            if (changed_from_wave && observation.measured_contact && observation.outside_error_band &&
                elapsedTimeConstants(now_us, state.contact_since_us) <= 1.0) {
                state.active = true;
            }
            if (!state.active) continue;
            if (observation.planned_stance) state.stance_seen = true;
            if (state.release_us && elapsedTimeConstants(now_us, state.release_us) >= 1.0) {
                state = {};
                continue;
            }
            const bool contact_or_hold = observation.measured_contact || observation.stability_hold;
            if (contact_or_hold) state.release_us = 0;
            if (state.stance_seen && !observation.planned_stance && !contact_or_hold &&
                !state.release_us) {
                state.release_us = now_us;
            }
            blends[leg] = state.release_us ? 1.0 - elapsedTimeConstants(now_us, state.release_us) : 1.0;
        }
        return blends;
    }

private:
    static double elapsedTimeConstants(std::uint64_t now_us, std::uint64_t start_us) {
        return (now_us - start_us) * 1e-6 * hexapod_dynamics::kServoOmegaN;
    }

    struct LegState {
        std::uint64_t contact_since_us{0};
        std::uint64_t release_us{0};
        bool active{false};
        bool stance_seen{false};
    };
    std::array<LegState, kNumLegs> legs_{};
    std::uint64_t last_us_{0};
    GaitType last_gait_{GaitType::TRIPOD};
    double last_yaw_rad_{0.0};
};
