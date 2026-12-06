#pragma once

#include "types.hpp"

#include <functional>
#include <optional>
#include <vector>

enum class NativeSwingFeasibility { Off, Audit, Execute };
NativeSwingFeasibility nativeSwingFeasibilityMode();

enum class SwingJointProfile { Smoothstep, TrapezoidalVelocity };

struct WaveWorldDeparture {
    Vec3 start_world;
    Vec3 apex_world;
    Vec3 landing_world;

    [[nodiscard]] Vec3 point(double elapsed_s, double lift_s, double departure_s,
                             double arrival_s, bool horizontal_authorized,
                             SwingJointProfile profile = SwingJointProfile::Smoothstep) const;
};

struct RateFeasibleSwing {
    LegState start;
    LegState lift;
    LegState landing;
    double lift_s{};
    double arrival_s{};
    double duration_s{};
    double descent_start_s{};
    SwingJointProfile profile{SwingJointProfile::Smoothstep};
    std::optional<WaveWorldDeparture> world_departure{};

    [[nodiscard]] LegState sample(double elapsed_s) const;
};

struct RateFeasibleSwingRequest {
    LegState issued;
    LegState measured;
    Vec3 nominal_lift;
    Vec3 nominal_landing;
    Vec3 world_up_body;
    double ground_projection_m{};
    double available_s{};
    double dt_s{};
    double rate_scale{1.0};
    bool prefer_touchdown{};
    double minimum_issued_rise_m{};
};

struct RateFeasibleSwingResult {
    std::optional<RateFeasibleSwing> plan;
    std::optional<double> nominal_minimum_s;
    // Profile-aware timing bounds. Neither bound establishes physical clearance.
    std::optional<double> shortest_candidate_slot_s;
    std::optional<double> nominal_smoothstep_slot_s;
    std::optional<double> nominal_trapezoid_slot_s;
    // Compare the directional command-rate budget at the issued and measured
    // positions. These geometric bounds exclude load and measured velocity.
    std::optional<double> nominal_lift_travel_s;
    std::optional<double> measured_lift_travel_s;
    std::optional<double> measured_nominal_trapezoid_slot_s;
    double predicted_clearance_m{};
    double predicted_landing_error_m{};
    Vec3 predicted_landing_body{};
    double landing_shift_m{};
    std::optional<double> following_support_s;
    std::optional<double> first_fit_following_support_s;
};

/** Exact travel-time bound for simultaneous, directional joint motion. */
std::optional<double> swingJointTravelTime(
    const LegState& from, const LegState& to, const LegGeometry& leg, double rate_scale);

/** Lower bound on the slot for these waypoints and profile, including one bus tick
 * after arrival. The fitter remains authoritative at the floating-point boundary.
 */
std::optional<double> minimumSwingSlot(
    const LegState& issued, const LegState& lift, const LegState& landing,
    const LegGeometry& leg, double dt_s, double rate_scale,
    SwingJointProfile profile = SwingJointProfile::Smoothstep);

/** Fit rate-limited joint segments and reserve one bus tick after arrival. */
std::optional<RateFeasibleSwing> fitRateFeasibleSwing(
    const LegState& issued, const LegState& lift, const LegState& landing,
    const LegGeometry& leg, double available_s, double dt_s, double rate_scale,
    SwingJointProfile profile = SwingJointProfile::Smoothstep, bool settle_before_end = false);

/** Screen reachable clearance waypoints. An optional score receives a timed
 * fit and its predicted measured landing, after the predicted clearance
 * check. Ties preserve search order. */
RateFeasibleSwingResult selectRateFeasibleSwing(
    const RateFeasibleSwingRequest& request, const LegGeometry& leg, bool require_fit = false,
    const std::function<double(const RateFeasibleSwing&, const Vec3&)>& followingSupport = {});

struct SwingContactForecast {
    double peak_clearance_m{};
    std::optional<double> clearance_s;
    std::optional<double> return_to_plane_band_s;
};

/** Forecast two clear samples and the descent back into the clearance band.
 * This uses the fitted command and a free-joint response. Ground contact and
 * load acceptance still require measurement.
 */
std::optional<SwingContactForecast> forecastSwingContact(const RateFeasibleSwing& plan,
    const LegState& measured, const LegGeometry& leg, const Vec3& world_up_body,
    double ground_projection_m, double dt_s, double ascent_wait_s, double landing_window_s);

struct SupportExchangePose;

enum class WavePlantTimingMode { Off, Audit, Gate };
WavePlantTimingMode wavePlantTimingMode();

struct WorldSwingTiming {
    double peak_clearance_m{};
    std::optional<double> clear_s;
    std::optional<double> plane_band_s;
    std::optional<double> confirmation_slack_s;

    [[nodiscard]] bool fits() const {
        return confirmation_slack_s && *confirmation_slack_s >= -1e-9;
    }
};

// Free-joint response to the issued world path and moving body. This
// budgets time for contact observations but cannot certify them.
std::optional<WorldSwingTiming> forecastWorldSwingTiming(const RateFeasibleSwing& plan,
    const SupportExchangePose& body_path, const LegGeometry& leg, const LegState& measured,
    double ground_world_z, double dt_s, double landing_window_s, bool inherited_flight = false);

struct SampledWaveSwingFit {
    std::vector<LegState> commands;
    double predicted_middle_clearance_m{};
    double predicted_arrival_s{};
};

/** Screen a rate-limited command sequence in the reserved flight window.
 * A moving-pose, free-joint forecast estimates clearance and return to
 * ground. The result does not establish contact, load or release authority. */
std::optional<SampledWaveSwingFit> fitSampledWaveSwing(
    const RateFeasibleSwingRequest& request, const LegGeometry& leg,
    EulerAnglesRad3 body_attitude, AngularVelocityRadPerSec3 body_angular_rate,
    double world_vertical_mps, double landing_grace_s);
