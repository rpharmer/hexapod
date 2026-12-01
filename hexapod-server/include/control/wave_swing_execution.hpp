#pragma once

#include "support_assessment.hpp"

#include <algorithm>
#include <bit>
#include <cstdint>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <optional>
#include <string_view>

// Default-off WAVE experiment. Scheduled phase still orders the six legs.
// A stability hold already restarts tau at zero; forcing stance here prevents
// that release. The per-joint clamp stays in place. Spare slot time leads the
// ascent by the servo budget and is gone again at touchdown.
inline constexpr double kWaveSwingReleaseLoadN = 1.0;
inline constexpr double kWaveSwingServoOmegaRadPerS = 25.0;
inline constexpr double kWaveSwingSlewRadPerS = 7.48;
inline constexpr double kWaveSwingTrailRad = 0.20;
inline constexpr double kWaveSwingTiltLimitRad = 0.20;

inline bool waveSwingExecutionEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_WAVE_SWING_EXECUTION");
        return value != nullptr && std::string_view(value) == "1";
    }();
    return enabled;
}

inline double waveSwingActuatorBudgetS() {
    return 2.0 / kWaveSwingServoOmegaRadPerS + kWaveSwingTrailRad / kWaveSwingSlewRadPerS;
}

inline bool waveSupportExchangeEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_SUPPORT_EXCHANGE");
        return value && std::string_view(value) == "1";
    }();
    return enabled;
}

// Opt-in live MeasuredHandoffCoordinator caller on the WAVE support-exchange
// path. Default off. Does not promote production defaults.
inline bool measuredHandoffEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_MEASURED_HANDOFF");
        return value && std::string_view(value) == "1";
    }();
    return enabled;
}

// Log coordinator decisions without gating release (noninterference screen).
inline bool measuredHandoffShadowEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_MEASURED_HANDOFF_SHADOW");
        return value && std::string_view(value) == "1";
    }();
    return enabled;
}

struct WaveReceivingGroup {
    std::array<int, 3> legs{};
    std::array<double, 3> load_share{};
};

// A proposed triangle may include an expected touchdown. Its force shares
// balance the static chassis projection at the measured toe positions.
inline std::optional<WaveReceivingGroup> selectWaveReceivingGroup(
    SupportAssessment support, int donor, int receiver, double margin, double inset,
    const auto& supportedTime) {
    const auto eligible = support.effective_support;
    const auto& toes = support.foot_xy_body_m;
    const auto cross = [](SupportPoint2 a, SupportPoint2 b, SupportPoint2 c) {
        return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    };
    std::optional<WaveReceivingGroup> best;
    double best_clearance = -1.0;
    double best_time = -1.0;
    for (int a = 0; a < kNumLegs; ++a) {
        for (int b = a + 1; b < kNumLegs; ++b) {
            for (int c = b + 1; c < kNumLegs; ++c) {
                const std::array legs{a, b, c};
                if (receiver >= 0 && std::find(legs.begin(), legs.end(), receiver) == legs.end()) continue;
                if (std::any_of(legs.begin(), legs.end(), [&](int leg) {
                    return leg == donor || !eligible[leg];
                })) continue;
                const double area = cross(toes[a], toes[b], toes[c]);
                if (!std::isfinite(area) || std::abs(area) <= 1e-9) continue;
                support.effective_support.fill(false);
                for (const int leg : legs) support.effective_support[leg] = true;
                const double clearance = supportPolygonClearanceExcludingLeg(support, donor, margin, inset);
                if (!(clearance >= 0.0)) continue;
                const auto com = support.projected_com_xy_m;
                const WaveReceivingGroup trial{legs, {cross(com, toes[b], toes[c]) / area,
                                                      cross(com, toes[c], toes[a]) / area,
                                                      cross(com, toes[a], toes[b]) / area}};
                const double time = supportedTime(trial);
                if (time < best_time || (time == best_time && clearance <= best_clearance)) continue;
                best = trial;
                best_clearance = clearance;
                best_time = time;
            }
        }
    }
    return best;
}

inline std::optional<WaveReceivingGroup> selectWaveReceivingGroup(
    SupportAssessment support, int donor, int receiver, double margin, double inset) {
    return selectWaveReceivingGroup(support, donor, receiver, margin, inset,
                                   [](const WaveReceivingGroup&) { return 0.0; });
}

// Certificate duration is handled by the caller. Only the three observed
// feet named by each mask enter its support polygon.
inline std::uint64_t waveLoadedTriangles(SupportAssessment support, unsigned observed,
                                         unsigned eligible, double margin, double inset) {
    if (!support.observations_available) return 0;
    const unsigned pool = observed & eligible;
    std::uint64_t result = 0;
    for (unsigned members = pool; members; members = (members - 1) & pool) {
        if (std::popcount(members) != 3) continue;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            support.effective_support[leg] = (members & (1u << leg)) != 0;
        }
        if (supportPolygonClearanceExcludingLeg(support, -1, margin, inset) >= 0.0) {
            result |= std::uint64_t{1} << members;
        }
    }
    return result;
}

inline bool waveSwingFootLoaded(bool load_known, double load_n, bool contacting) {
    if (load_known) {
        return std::isfinite(load_n) && load_n > kWaveSwingReleaseLoadN;
    }
    return contacting;
}

inline bool waveSwingSupportCoversSlot(int other_supporting_feet,
                                       double polygon_clearance_m,
                                       double tilt_rad,
                                       bool liftoff_safe,
                                       bool stability_hold) {
    return liftoff_safe && !stability_hold && other_supporting_feet >= 3 &&
        std::isfinite(polygon_clearance_m) && polygon_clearance_m >= 0.0 &&
        std::isfinite(tilt_rad) && tilt_rad <= kWaveSwingTiltLimitRad;
}

/** Opt-in MeasuredHandoffCoordinator body-path membership: tip within the
 * WAVE tilt limit and the projected COM still inside the booked triangle. */
inline bool measuredHandoffBodyWithinPath(double tip_rad,
                                          SupportAssessment support,
                                          const std::array<int, 3>& support_legs,
                                          double margin_m,
                                          double inset_m) {
    if (!(std::isfinite(tip_rad) && tip_rad <= kWaveSwingTiltLimitRad)) return false;
    support.effective_support.fill(false);
    for (int foot : support_legs) {
        if (foot < 0 || foot >= kNumLegs ||
            support.support_point_source[foot] != SupportPointSource::JointFk) {
            return false;
        }
        support.effective_support[foot] = true;
    }
    const double clearance = supportPolygonClearanceExcludingLeg(support, -1, margin_m, inset_m);
    return std::isfinite(clearance) && clearance >= 0.0;
}

inline bool waveSwingMayLift(bool support_covers_slot, bool loaded) {
    return support_covers_slot && !loaded;
}

// A first departure after restart needs the same supporting triangle on
// two consecutive samples. Each entry describes support excluding that donor.
class WaveRestartReleaseProof {
public:
    using Triangles = std::array<std::uint64_t, kNumLegs>;

    Triangles observe(std::uint64_t sample, const Triangles& available) {
        if (sample == 0 || sample < last_sample_) {
            *this = {};
            return {};
        }
        if (sample == last_sample_) return {};

        Triangles confirmed{};
        if (last_sample_ && sample - last_sample_ == 1) {
            for (int leg = 0; leg < kNumLegs; ++leg) {
                confirmed[leg] = previous_[leg] & available[leg];
            }
        }
        previous_ = available;
        last_sample_ = sample;
        return confirmed;
    }

private:
    std::uint64_t last_sample_{};
    Triangles previous_{};
};

// A transfer can restart the schedule only after each outgoing flight has
// resumed issued stance and supplied two fresh loaded contact observations.
class WaveOpeningTouchdowns {
public:
    void begin(const std::array<bool, kNumLegs>& feet) {
        required_ = feet;
        last_sample_ = 0;
        discardEvidence();
    }

    [[nodiscard]] bool complete() const {
        return std::none_of(pending_.begin(), pending_.end(), [](bool waiting) { return waiting; });
    }

    [[nodiscard]] bool waitingFor(int leg) const { return pending_[leg]; }

    void discardEvidence() {
        pending_ = required_;
        loaded_samples_.fill(0);
    }

    void observe(const RobotState& sample, double dt_s, const SafetyState& safety,
                 const std::array<bool, kNumLegs>& issued_stance) {
        if (sample.sample_id <= last_sample_) return;
        if (sample.sample_id - last_sample_ != 1) discardEvidence();
        last_sample_ = sample.sample_id;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (!pending_[leg]) continue;
            const double impulse = sample.foot_normal_impulse_ns[leg];
            const bool loaded = issued_stance[leg] && safety.leg_enabled[leg] && sample.foot_contacts[leg] &&
                std::isfinite(impulse) && impulse > kWaveSwingReleaseLoadN * dt_s;
            auto& ticks = loaded_samples_[leg];
            ticks = loaded ? ticks + 1 : 0;
            if (ticks == 2) pending_[leg] = false;
        }
    }

private:
    std::array<bool, kNumLegs> required_{};
    std::array<bool, kNumLegs> pending_{};
    std::array<unsigned, kNumLegs> loaded_samples_{};
    std::uint64_t last_sample_{};
};

// A wait belongs to one proposed swing. Expiry leaves the foot in stance;
// only consecutive fresh observations can authorize the delayed release.
class WaveLoadTransfer {
public:
    enum class Decision { Inactive, Started, Holding, Released, Skipped };

    Decision update(bool swing_requested, bool loaded_unsafe_release,
                    std::uint64_t sample, bool ready) {
        if (!swing_requested) {
            const bool skipped = pending_;
            *this = {};
            return skipped ? Decision::Skipped : Decision::Inactive;
        }
        if (!pending_) {
            if (!loaded_unsafe_release) return Decision::Inactive;
            pending_ = true;
            last_sample_ = sample;
            return Decision::Started;
        }
        const bool fresh = sample != 0 && sample > last_sample_;
        confirmed_ = fresh && ready
            ? (sample - last_sample_ == 1 ? confirmed_ + 1 : 1) : 0;
        if (fresh) last_sample_ = sample;
        if (confirmed_ >= 2) {
            *this = {};
            return Decision::Released;
        }
        return Decision::Holding;
    }

    [[nodiscard]] bool pending() const { return pending_; }

private:
    std::uint64_t last_sample_{};
    unsigned confirmed_{};
    bool pending_{};
};

// The joint-rate path is already the fastest the slew cap can play. Slowing
// tau when that path is longer than the slot leaves the foot down at the next
// gait, and the body leaves the 0.25 m/s observer domain. Stay on the schedule
// in that case. When the slot has time left after the path, lead the ascent by
// the servo budget and remove that lead by touchdown.
inline double limitSwingTauToActuator(double requested_tau,
                                      double available_s,
                                      double path_s) {
    if (!(available_s > 0.0) || !(path_s > 0.0) ||
        !std::isfinite(requested_tau) || !std::isfinite(available_s) || !std::isfinite(path_s)) {
        return requested_tau;
    }
    const double requested = std::clamp(requested_tau, 0.0, 1.0);
    const double spare_s = available_s - path_s;
    if (!(spare_s > 0.0)) {
        return requested;
    }
    const double lead = std::min(0.20, std::min(waveSwingActuatorBudgetS(), spare_s) / available_s);
    if (requested <= 0.5) {
        return std::min(1.0, requested + lead);
    }
    const double fade = (1.0 - requested) / 0.5;
    return std::min(1.0, requested + lead * fade);
}
