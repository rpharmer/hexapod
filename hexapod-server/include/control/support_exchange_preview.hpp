#pragma once

#include "rate_feasible_swing.hpp"
#include "types.hpp"

#include <array>
#include <optional>

struct SupportExchangePose {
    Vec3 origin_world;
    EulerAnglesRad3 orientation;
    Vec3 velocity_world;
    AngularVelocityRadPerSec3 angular_rate_body;
    // A shadow body path that settles toward a stop from the measured twist.
    double brake_response_s{};

    [[nodiscard]] SupportExchangePose at(double lead_s) const;
    [[nodiscard]] Vec3 toWorld(const Vec3& body_point, double lead_s) const;
    [[nodiscard]] Vec3 toBody(const Vec3& world_point, double lead_s) const;
};

/** Sample a fixed world support triangle until reach or support margin fails.
 * The caller must still confirm actual contact and load before authorizing lift.
 */
struct WaveSupportForecast {
    enum class Limit { None, MissingGeometry, ReachInset, JointReach, Margin };
    double duration_s{};
    Limit limit{Limit::MissingGeometry};
    int limiting_leg{-1};
};

struct WaveStandbyLoadPreview {
    std::array<double, 3> primary_change_per_newton{};
    double additional_standby_load_n{};
};

// Static vertical force and roll/pitch moment balance in gravity-horizontal
// world XY. The result describes load reserve without granting contact authority.
std::optional<WaveStandbyLoadPreview> previewWaveStandbyLoad(
    const std::array<Vec3, 3>& primary_world, const Vec3& standby_world,
    const std::array<double, 3>& primary_load_n, double minimum_load_n);

// Wrench coordinates are total vertical force and the two horizontal
// first moments, with feet expressed relative to a common origin.
std::optional<std::array<double, kNumLegs>> allocateWaveNormalLoads(
    const std::array<std::optional<Vec3>, kNumLegs>& feet_from_origin,
    const std::array<double, kNumLegs>& current_load_n, const Vec3& wrench,
    double minimum_load_n);

// Restore stance height from the last issued toe if a prepared lift is deferred.
class WaveStanceHandback {
public:
    std::optional<double> update(std::uint64_t now_us, bool preparing, double issued_world_z,
                                 double stance_world_z, double response_s);

private:
    bool was_preparing_{};
    std::uint64_t last_us_{};
    std::uint64_t restore_us_{};
    double from_world_z_{};
};

struct WaveDeparturePreview {
    double weakest_projected_load_n{};
    int limiting_foot{-1};
    double donor_target_separation_m{};
    double donor_tracking_error_rad{};
};

std::optional<WaveDeparturePreview> previewWaveDeparture(
    const SupportExchangePose& pose, const LegGeometry& leg,
    const LegState& issued, const LegState& measured, unsigned receiving_mask,
    const std::array<double, kNumLegs>& projected_load_n);

struct WaveAscentTiming {
    bool hold_apex{};
    double minimum_clearance_time_s{};
    bool prefer_clearance{};
    bool reserve_plant_timing{};
    bool continue_issued_start{};
};

std::optional<RateFeasibleSwing> fitWaveWorldDeparture(
    const SupportExchangePose& pose, const LegGeometry& leg,
    const LegState& issued, const LegState& measured, const Vec3& landing_world,
    double duration_s, double landing_window_s, double dt_s, double rate_scale, WaveAscentTiming timing = {});


// Retain an already-issued swing, with no additional lift. Check its return
// and confirmation against the same moving pose used by the stance feet.
std::optional<RateFeasibleSwing> fitWaveApproachReturn(
    const SupportExchangePose& brake, const LegGeometry& geometry, const LegState& issued,
    double ground_world_z, double remaining_s, double dt_s, double rate_scale);

struct SupportExchangeTimingPreview {
    TimePointUs time;
    std::uint64_t sample_id{};
    GaitType gait;
    int leg{};
    unsigned receiving_mask{};
    WaveSupportForecast support;
    std::optional<WaveSupportForecast> braked_support;
    int following_leg{-1};
    std::optional<double> following_support_s;
    double ground_projection_m{};
    double dt_s{};
    double ascent_wait_s{};
    double landing_window_s{};
    double preparation_s{};
};

bool supportExchangeTimingTraceEnabled();
void traceSupportExchangeTiming(const SupportExchangeTimingPreview& preview,
    const RateFeasibleSwing& plan, const LegState& measured,
    const LegGeometry& leg, const Vec3& world_up_body);

struct SupportAssessment;
struct BodyTwist;

/** Put measured FK points and the COM reference in the gravity-horizontal
 * plane, with the chassis position as origin. Nominal feet cannot carry proof. */
void projectWaveSupportToGravityPlane(SupportAssessment& support, const RobotState& state,
                                      const HexapodGeometry& geometry);

struct WaveMotionPreview {
    int donor{-1};
    double lead_s{};
    double minimum_support_s{};
    double nominal_support_s{};
    double scheduled_support_s{};
    std::array<int, 3> receivers{-1, -1, -1};
    WaveSupportForecast measured_twist;
    WaveSupportForecast settling_to_request;
    WaveSupportForecast settling_to_half_planar_request;
};

/** Compare body paths for the next scheduled WAVE departure on the same
 * observed support triangle. These forecasts carry no release authority. */
std::optional<WaveMotionPreview> previewWaveMotion(const RobotState& robot,
    const GaitState& gait, const SafetyState& safety, SupportAssessment support,
    const HexapodGeometry& geometry, const BodyTwist& request, double dt_s);

enum class WaveSupportProjection { BodyPlane, GravityPlane };

WaveSupportForecast forecastWaveSupport(const SupportExchangePose& pose,
                                        const std::array<LegGeometry, kNumLegs>& legs,
                                        const std::array<int, 3>& support_legs,
                                        const std::array<Vec3, 3>& anchors_world,
                                        const Vec3& projected_com_body_m,
                                        double max_s, double margin_m, double inset_m,
                                        double start_s = 0.0,
                                        WaveSupportProjection projection = WaveSupportProjection::BodyPlane);

// A preparation path may start inside the physical joint workspace with
// less than the planning inset. It must preserve initial reserve along the
// path and restore the full inset by the end. This grants no release proof.
WaveSupportForecast forecastRecoveringWaveSupport(const SupportExchangePose& pose,
    const std::array<LegGeometry, kNumLegs>& legs, const std::array<int, 3>& support_legs,
    const std::array<Vec3, 3>& anchors_world, const Vec3& projected_com_body_m,
    double max_s, double margin_m, double inset_m);

/** Forecast fixed support while braking from the measured twist. */
WaveSupportForecast forecastBrakedSupport(const SupportExchangePose& pose,
    const std::array<LegGeometry, kNumLegs>& legs, const std::array<int, 3>& support_legs,
    const std::array<Vec3, 3>& anchors_world, const Vec3& projected_com_body_m,
    double max_s, double margin_m, double inset_m, double response_s);

struct FixedFootTravelForecast {
    double initial_alignment_s{};
    double reachable_s{};
    double peak_rate_fraction{};
    double peak_rate_at_s{};
    std::array<double, kJointsPerLeg> peak_joint_delta_rad{};
    std::optional<double> first_over_rate_s;
};

// The alignment cost reports the offset from the issued joints at time zero.
// Rate demand thereafter comes from maintaining the measured world anchor.
std::optional<FixedFootTravelForecast> forecastFixedFootTravel(const SupportExchangePose& pose,
    const LegGeometry& leg, const LegState& issued, const Vec3& anchor_world,
    double horizon_s, double dt_s, double rate_scale);

struct WaveApproachFoot {
    LegState issued;
    LegState measured;
    Vec3 planted_world;
};

struct WaveApproachRequest {
    SupportExchangePose brake;
    std::array<std::optional<WaveApproachFoot>, kNumLegs> plants;
    Vec3 projected_com_body_m;
    // Triangles must qualify on two consecutive samples. Bit index is the leg mask.
    std::uint64_t loaded_triangles{};
    unsigned stance_mask{};
    int donor{-1};
    bool donor_unloaded{};
    bool flight_in_progress{};
    Vec3 touchdown_world;
    double remaining_s{};
    double dt_s{};
    double rate_scale{};
    double margin_m{};
    double inset_m{};
};

struct WaveApproachPlan {
    enum class Limit {
        None, Evidence, Window, BrakeSupport, DonorLoad, FlightSupport, SwingFit, FlightInProgress
    };
    Limit limit{Limit::Evidence};
    unsigned brake_mask{};
    unsigned flight_mask{};
    std::optional<RateFeasibleSwing> swing;
};

// Compare holding stance and releasing the donor along the same body path.
// The returned masks and fit are forecasts. They grant no release authority.
WaveApproachPlan planWaveApproach(const WaveApproachRequest& request,
                                  const HexapodGeometry& geometry);

struct WaveAlternateSupportRequest {
    SupportExchangePose pose;
    std::array<std::optional<WaveApproachFoot>, kNumLegs> feet;
    Vec3 projected_com_body_m;
    unsigned primary_mask{};
    unsigned eligible_mask{};
    int replace_leg{-1};
    double margin_m{};
    double inset_m{};
    double preparation_s{};
    // Keep both triangles viable for this swing and touchdown interval
    // after the preparation shift, under the supplied body twist.
    double supported_s{};
    double clearance_reserve_m{};
    double maximum_body_drop_m{};
    double dt_s{};
    double rate_scale{};
};

struct WaveAlternateSupportPlan {
    enum class Limit { None, MissingOverlap, Time, Reach, Rate };
    unsigned backup_mask{};
    Vec3 body_shift_world;
    bool preparation_fits{};
    Limit limit{Limit::MissingOverlap};
    int limiting_leg{-1};
};

// Find the smallest shift into the overlap of two inset support triangles.
// This is a preparation proposal. Load and contact must be observed at release.
WaveAlternateSupportPlan planWaveAlternateSupport(
    const WaveAlternateSupportRequest& request, const HexapodGeometry& geometry);

/** Planar body shift for a measured triangle close to the reach inset.
 * This geometric proposal does not confer load or release authority.
 */
Vec3 proposeWaveSupportBodyShift(const SupportExchangePose& pose,
                                const std::array<LegGeometry, kNumLegs>& legs,
                                const std::array<int, 3>& support_legs,
                                const std::array<Vec3, 3>& anchors_world,
                                const Vec3& projected_com_body_m,
                                double margin_m, double inset_m, double max_shift_m);

/** Longest forecast support after touchdown among triangles including the
 * landing foot and excluding the next donor. Missing anchors are ineligible. */
double forecastFollowingWaveSupport(const SupportExchangePose& pose, const HexapodGeometry& geometry,
                                     const std::array<std::optional<Vec3>, kNumLegs>& anchors_world,
                                     int landing_leg, int next_donor, const Vec3& projected_com_body_m,
                                     double start_s, double max_s, double margin_m, double inset_m);

struct FollowingWaveStepRequest {
    SupportExchangePose measured_pose;
    Vec3 issued_linear_body_mps;
    Vec3 issued_angular_body_radps;
    std::array<std::optional<Vec3>, kNumLegs> anchors_world;
    Vec3 projected_com_body_m;
    int first_donor{-1};
    int second_donor{-1};
    Vec3 first_landing_body;
    double first_ground_world_z{};
    Vec3 second_lift_body;
    Vec3 second_landing_body;
    double first_arrival_s{};
    double first_loaded_s{};
    double second_release_s{};
    double second_deadline_s{};
    double landing_grace_s{};
    double dt_s{};
    double rate_scale{1.0};
    double margin_m{};
    double inset_m{};
};

struct FollowingWaveStepFit {
    std::array<int, 3> supports;
    double support_s{};
    double swing_s{};
};

struct FollowingWaveStepBudget {
    double support_s{};
    double available_s{};
};

// Conditional lookahead only. The landed foot must be measured and loaded
// before the second donor may leave its stance.
std::optional<FollowingWaveStepFit> fitFollowingWaveStep(
    const FollowingWaveStepRequest& request, const HexapodGeometry& geometry,
    FollowingWaveStepBudget* budget = nullptr);

struct SupportExchangeFoot {
    double phase{};
    bool enabled{};
    bool contact{};
    bool planted_this_stance{};
    bool has_joint_state{};
    bool has_joint_velocity{};
    double observed_contact_age_s{};
    LegState issued{};
    LegState measured{};
    std::optional<Vec3> planted_world;
    // Optional diagnostic from the resolved stance command in this control sample.
    std::optional<Vec3> resolved_stance_world;
    std::optional<Vec3> landing_world;
    Vec3 nominal_apex_body;
    Vec3 nominal_landing_body;
};

struct SupportExchangeRequest {
    SupportExchangePose pose;
    double duty{};
    double swing_s{};
    double rate_scale{1.0};
    std::array<SupportExchangeFoot, kNumLegs> feet{};
    double control_dt_s{};
    bool audit_shared_landing_support{};
    bool need_measured_arrival_travel{};
};

struct WavePairPreview {
    enum class Outcome { MissingContact, FirstSupport, FirstTravel, FollowingStep, Complete };
    Outcome outcome{Outcome::MissingContact};
    std::array<int, 2> donors{};
    double first_support_s{};
    double first_release_s{};
    double first_swing_s{};
    std::optional<double> first_current_slot_s;
    std::array<int, 3> first_receivers{-1, -1, -1};
    double second_release_s{};
    FollowingWaveStepBudget best_following_budget{};
    std::optional<FollowingWaveStepFit> following;
};

// The caller supplies only observed loaded plants. This considers a serial
// pair, with the second lift conditional on the first measured touchdown.
WavePairPreview previewWavePair(const SupportExchangeRequest& request, const HexapodGeometry& geometry,
    const std::array<std::optional<Vec3>, kNumLegs>& anchors_world, std::array<int, 2> donors,
    const Vec3& projected_com_body_m, const Vec3& issued_linear_body_mps, const Vec3& issued_angular_body_radps,
    bool reschedule = false);

enum class ExchangeSupportRole { InSwing, Continuing, Recovering, Receiving };

struct ExchangeFootPreview {
    ExchangeSupportRole role{ExchangeSupportRole::InSwing};
    std::optional<Vec3> target_body;
    bool reachable{};
    bool observed_contact{};
    // Included in the forecast hull for this release.
    bool conditional_support{};
    // Observed stance with scheduled and reachable support through the entire swing.
    bool continuing_through_swing{};
    double scheduled_contact_s{};
    double observed_contact_age_s{};
    std::optional<double> reach_margin_m;
    // Minimum sampled annulus margin from now or scheduled touchdown to release.
    // The planning inset is subtracted, so a negative value spends the reserve.
    std::optional<double> support_path_min_inset_margin_m;
    // Continuous sampled reach from now, capped at this release. Zero means
    // the current point already lies on the way out or outside the inset.
    std::optional<double> resolved_stance_inset_horizon_s;
    std::optional<double> observed_stance_inset_horizon_s;
    std::optional<Vec3> shared_landing_world;
    std::optional<double> shared_landing_shift_m;
    std::optional<double> shared_landing_travel_s;
    // Change in time to the first support shortfall in each exchange if
    // this receiver alone uses the alternative. With no shortfall, the
    // covered time is the full planned swing. The live support gate owns release.
    std::optional<std::array<double, 2>> shared_landing_coverage_delta_s;
    std::optional<double> arrival_issued_travel_s;
    std::optional<double> arrival_measured_travel_s;
    std::optional<double> issued_travel_s;
    std::optional<double> measured_travel_s;
    std::optional<double> issued_ground_gap_m;
    std::optional<double> observed_ground_gap_m;
    // Trace-only world speed of the measured FK point, including body motion.
    std::optional<double> observed_planar_speed_mps;
    std::optional<double> descent_eta_s;
};

struct SupportExchangePreview {
    int outgoing{-1};
    double lead_s{};
    std::optional<bool> outgoing_start_reachable;
    std::optional<double> outgoing_travel_s;
    // Slot bounds for the nominal waypoints, including the arrival reserve.
    std::optional<double> outgoing_smoothstep_slot_s;
    std::optional<double> outgoing_trapezoid_slot_s;
    // Ratio needed to fit the nominal joint travel if the path and duty are fixed.
    std::optional<double> cadence_scale_from_travel;
    std::array<ExchangeFootPreview, kNumLegs> feet{};
    double continuing_margin_m{};
    double conditional_margin_m{};
    // Lowest sampled hull margin using only the observed contacts that can persist.
    // Unavailable when fewer than three contacts persist.
    std::optional<double> continuing_swing_margin_m;
    // Sampled support from scheduled stance, after conditionally feasible arrivals.
    std::optional<double> first_swing_support_shortfall_s;
    std::optional<double> conditional_swing_margin_m;
};

struct SupportExchangeCandidates {
    std::array<bool, kNumLegs> continuing_with_reach_reserve{};
    std::array<bool, kNumLegs> receivers_needing_observation{};
};

/** Find candidates for support preparation and receiver monitoring.
 *  Receiver candidates are airborne with a measured gap and no evidence of
 *  reaching contact by the forecast release. They confer no support authority.
 */
SupportExchangeCandidates selectSupportExchangeCandidates(const SupportExchangePreview& preview);

/** Evaluate two scheduled releases under the current phase rate and body twist.
 * Future geometry and command travel are conditional estimates. The result
 * has no authority over contact membership or the live liftoff gate.
 */
std::array<SupportExchangePreview, 2> previewSupportExchanges(
    const SupportExchangeRequest& request, const HexapodGeometry& geometry);
