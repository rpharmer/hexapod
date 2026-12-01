#pragma once
#include "types.hpp"
#include "sonar_observation.hpp"
#include <string>
#include <deque>

namespace server_sonar {
struct HeightAidSettings {
    bool enabled{false}, ground_reference_set{false}, ground_return_confirmed{false};
    double ground_z_m{0};
    bool walking_enabled{false};
    bool valid() const {
        return (!walking_enabled || enabled) && (!enabled || (ground_reference_set && ground_return_confirmed &&
            std::isfinite(ground_z_m) && std::abs(ground_z_m) <= 10));
    }
};
// Conservative experimental flat-ground STAND aid and separately opted-in WALK.
// Does not change bus health, source qualification, arming, contacts or commanded height.
class HeightAid {
public:
    explicit HeightAid(HeightAidSettings settings = {}) : settings_(settings) {}
    void reset();
    void apply(const RobotState& raw, RobotState& estimated,
               const hexapod_bridge::sonar::View& observation, RobotMode mode, TimePointUs now);
private:
    struct PoseSample {
        uint64_t time_us{};
        Vec3 position{}, orientation{};
        int support{};
        bool walk_motion_safe{false};
        double leg_return_m{-1};
    };
    void walkingInnovation(const hexapod_bridge::sonar::View& observation, uint64_t now);
    HeightAidSettings settings_;
    TimePointUs last_update_{};
    std::array<uint8_t, 16> stream_{};
    uint64_t sequence_{0};
    uint64_t pulse_ns_{0};
    uint32_t consistent_{0};
    double last_height_{0}, correction_{0};
    std::deque<PoseSample> history_;
    RobotMode last_mode_{RobotMode::SAFE_IDLE};
    uint64_t last_good_sample_us_{0}, walking_sequence_{0};
    std::array<uint8_t, 16> walking_stream_{};
    bool walking_cache_valid_{false}, walking_bound_valid_{false};
    double walking_innovation_{0}, walking_uncertainty_{0};
    const char* walking_reason_{"motion_history_unavailable"};
};
// Conservative predicted-leg veto, not proof of an unobstructed physical beam.
double predictedLegReturn(const RobotState& state, const hexapod_bridge::sonar::Mount& mount,
                          const HexapodGeometry& geometry);
std::string heightAidJson(const RobotState::SonarHeightAidDiagnostics& d);
}
