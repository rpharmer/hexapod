#pragma once

#include "kinematics/math_types.hpp"
#include "rate_feasible_swing.hpp"
#include "support_exchange_preview.hpp"
#include "types.hpp"

#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <string_view>

/** Pure body + foothold planner for one WAVE exchange (simulation-only).
 * Evaluates a measured snapshot and gait proposal without mutating gait
 * phase, owner state or issued targets. Live adapters stay opt-in later.
 */
namespace body_foothold {

constexpr int kNumLegs = 6;
constexpr int kMaxBodyPaths = 3;
constexpr int kMaxTouchdownsPerPath = 5;
constexpr int kMaxSupportTriangles = 10;
constexpr int kMaxFitFinalists = 6;
/** Max XY shift when applying a published touchdown to the live exchange swing. */
constexpr double kMaxLiveTouchdownApplyM = 0.020;

enum class FixtureId {
    R1ShortHorizonInsufficientSupport,
    PositiveSupportedReturn,
    DiagonalPassingReference,
};

enum class DecisionKind { Feasible, Prepare, Refuse };

enum class BindingConstraint {
    None,
    InvalidEvidence,
    UnknownGround,
    MissingSupportedGeometry,
    Reach,
    Rate,
    Clearance,
    InsufficientTime,
    ExhaustedBudget,
    DeadEndNextStep,
};

enum class BodyPathKind { Continue, Slowdown, Hold };

enum class WaveBookingLimit {
    InvalidEvidence,
    ReceiversUnproven,
    MissingMotionFit,
    NoClearanceTime,
    LoadedRiseUnknown,
    LoadedRiseExceedsBudget,
    FollowingSupportUnknown,
    FollowingSupportTooShort,
    WithinBudget,
};

// The caller matches the evidence to the same path and operating conditions.
// A trial that ended without clearance gives only a lower bound for that trial.
struct LoadedRiseEvidence {
    enum class Kind { ConservativeClearBy, StillBelowClearance };
    Kind kind;
    double elapsed_s{};
};

struct WaveBookingBudget {
    int donor{-1};
    unsigned receiving_mask{};
    unsigned freshly_loaded_mask{};
    // Time horizon from this observation for the candidate body path.
    double support_s{};
    double prepare_s{};
    std::optional<double> travel_and_descent_s;
    double touchdown_proof_s{};
    std::optional<LoadedRiseEvidence> loaded_rise;
    std::optional<double> following_support_s;
    std::optional<double> minimum_following_support_s;
};

struct WaveBookingAssessment {
    WaveBookingLimit limit{WaveBookingLimit::InvalidEvidence};
    std::optional<double> clearance_budget_s;
    std::optional<double> clearance_slack_s;
};

// Time and evidence screen for a proposed path before booking. WithinBudget
// is conditional on this candidate and confers no release or contact authority.
[[nodiscard]] WaveBookingAssessment assessWaveBooking(const WaveBookingBudget& budget);
void traceWaveBooking(const WaveBookingBudget& budget, std::uint64_t time_us,
                      std::uint64_t sample_id, const char* stage, const char* timing_basis,
                      std::optional<double> braked_support_s = std::nullopt);

enum class WaveReceiverLimit { MissingCommand, Reach, Rate, Fits };

// Fit the commanded stance separately from the measured support hull.
struct WaveReceiverFit {
    WaveReceiverLimit limit{WaveReceiverLimit::MissingCommand};
    int limiting_foot{-1};
    double fitted_s{};
    std::optional<double> max_xy_rebase_m;
    // Joint travel at the starting body pose, for diagnostics only.
    std::optional<double> static_rebase_s;
};

struct WavePathRequest {
    SupportExchangePose measured_pose;
    std::array<std::optional<Vec3>, kNumLegs> measured_plants_world{};
    std::array<std::optional<LegState>, kNumLegs> issued_receivers{};
    Vec3 projected_com_body;
    Vec3 landing_world;
    LegState issued;
    LegState measured;
    WaveBookingBudget budget;
    int next_donor{-1};
    double dt_s{};
    double rate_scale{1.0};
    double margin_m{};
    double inset_m{};
    double brake_response_s{};
};

struct WavePathCandidate {
    BodyPathKind body_path{BodyPathKind::Continue};
    SupportExchangePose release_pose{};
    WaveSupportForecast support{};
    WaveReceiverFit receiver_fit;
    std::optional<RateFeasibleSwing> swing;
    double landing_shift_m{};
    WaveBookingBudget budget;
    WaveBookingAssessment assessment;
};

// Refit both the original body motion and a brake using the same observed
// stance anchors and proposed world landing. An unfittable landing can shorten
// toward the measured toe within the existing touchdown shift cap. Both paths
// still require observed preparation, clearance and support.
[[nodiscard]] std::array<WavePathCandidate, 2> previewWavePaths(
    const WavePathRequest& request, const HexapodGeometry& geometry);

void traceWavePath(const WavePathCandidate& candidate, std::uint64_t time_us,
                   std::uint64_t sample_id, const char* stage);

struct LegEvidence {
    bool joints_valid{false};
    bool contact_raw{false};
    bool contact_fused{false};
    double load_n{0.0};
    Vec3 issued_joints_rad{};
    Vec3 measured_joints_rad{};
    std::uint64_t joint_age_us{};
    /** Fixed world stance anchor; unset until a measured touchdown owned it. */
    std::optional<Vec3> stance_anchor_world{};
};

struct MeasuredSnapshot {
    std::uint64_t command_time_us{};
    std::uint64_t acquisition_time_us{};
    std::uint64_t sample_id{};
    std::uint64_t frame_epoch{};
    bool pose_valid{false};
    Vec3 body_position_world{};
    /** Roll, pitch, yaw (rad). */
    Vec3 body_rpy_rad{};
    Vec3 body_twist_world_mps{};
    double body_yaw_rate_radps{};
    std::uint64_t intent_generation{};
    std::uint64_t command_identity{};
    std::array<LegEvidence, kNumLegs> legs{};
    /** Known level-floor height (m). NaN / missing → unknown ground. */
    std::optional<double> floor_height_m{};
    bool landing_patch_known{false};
};

struct Request {
    std::uint64_t intent_generation{};
    std::uint64_t proposal_identity{};
    std::uint64_t command_identity{};
    int donor{-1};
    int next_donor{-1};
    unsigned receiving_mask{};
    double earliest_release_s{};
    double confirm_by_s{};
    double nominal_lift_s{};
    double nominal_touchdown_s{};
    double required_swing_s{};
    double preparation_reserve_s{0.020};
    double landing_proof_reserve_s{0.020};
    double governed_vx_mps{};
    double governed_vy_mps{};
    double governed_yaw_rate_radps{};
    double stance_height_m{0.120};
    double margin_m{0.008};
    double inset_m{0.002};
    /** Nominal touchdown in world XY at the arrival pose; Z = floor. */
    Vec3 nominal_touchdown_world{};
    /** Measured support horizon from achieved motion (s). Forecast only. */
    double measured_support_horizon_s{};
    /** Conditional following-step support after the first landing (s). */
    double following_support_horizon_s{};
    double min_following_support_s{0.080};
    bool following_step_required{true};
    /** Control tick used by finalist `fitRateFeasibleSwing` (default 5 ms). */
    double command_dt_s{0.005};
    /** Joint rate scale passed to the fitter (1.0 = full walk slew). */
    double rate_scale{1.0};
    /** Body-frame toe rise used to seed the apex waypoint for the fitter. */
    double lift_clearance_m{0.025};
};

struct BodyPathSample {
    BodyPathKind kind{BodyPathKind::Hold};
    double lead_s{};
    Vec3 body_position_world{};
    double planar_speed_mps{};
};

struct Proposal {
    std::uint64_t source_sample_id{};
    std::uint64_t command_identity{};
    std::uint64_t frame_epoch{};
    int donor{-1};
    unsigned receiving_mask{};
    BodyPathKind body_path{BodyPathKind::Hold};
    Vec3 touchdown_world{};
    double earliest_release_s{};
    double arrival_s{};
    double confirm_by_s{};
    double support_reserve_s{};
    double reach_reserve_m{};
    double following_support_s{};
    bool following_feasible{false};
    int limiting_leg{-1};
    /** True when annulus / support-forecast helpers contributed to the screen. */
    bool used_geometry_helpers{false};
    double annulus_reach_margin_m{std::numeric_limits<double>::quiet_NaN()};
    double polygon_clearance_m{std::numeric_limits<double>::quiet_NaN()};
    double forecast_support_s{std::numeric_limits<double>::quiet_NaN()};
    /** True when finalist `fitRateFeasibleSwing` contributed arrival/duration. */
    bool used_rate_fit{false};
    double fitted_arrival_s{std::numeric_limits<double>::quiet_NaN()};
    double fitted_duration_s{std::numeric_limits<double>::quiet_NaN()};
};

struct Decision {
    DecisionKind kind{DecisionKind::Refuse};
    BindingConstraint binding{BindingConstraint::InvalidEvidence};
    std::optional<Proposal> proposal{};
    int candidates_screened{};
    int candidates_fitted{};
};

struct FixtureCase {
    FixtureId id{};
    const char* label{};
    MeasuredSnapshot snapshot{};
    Request request{};
    DecisionKind expected_kind{};
    BindingConstraint expected_binding{};
};

[[nodiscard]] std::string_view fixtureLabel(FixtureId id);
[[nodiscard]] FixtureCase makeFixture(FixtureId id);
/** Place anchors and the nominal touchdown on `computeNominalStance` for helper screens. */
void alignFixtureToGeometry(FixtureCase& fixture, const HexapodGeometry& geometry);
[[nodiscard]] Decision evaluate(const MeasuredSnapshot& snapshot, const Request& request,
                                const HexapodGeometry* geometry = nullptr);

/** Opt-in simulation shadow (`HEXAPOD_NATIVE_BODY_FOOTHOLD_SHADOW=1`). Default off. */
[[nodiscard]] bool shadowEnabled();
/** Opt-in live publish into the measured owner (`HEXAPOD_NATIVE_BODY_FOOTHOLD_LIVE=1`).
 * Default off. Does not enable itself; the caller must still book through MeasuredHandoff. */
[[nodiscard]] bool liveEnabled();
/** Evaluate without mutating control and emit one JSON observation line.
 * `event` labels the live hook (`"proposal"` or `"book"`). */
[[nodiscard]] Decision evaluateShadow(const MeasuredSnapshot& snapshot, const Request& request,
                                      const HexapodGeometry* geometry, std::uint64_t time_us,
                                      const char* event = "book");
/** Emit one `body_foothold_live` JSON observation for a decision published into the owner. */
void traceLivePublish(const Decision& decision, std::uint64_t time_us, int donor,
                      unsigned receiving_mask, bool booked, bool touchdown_applied = false,
                      bool body_shift_applied = false);

/** Why a booked foothold was or was not applied at release. */
enum class RetargetStatus {
    Applied,
    NotMeaningful,
    ShiftCap,
    IkFail,
    RateFail,
    ScreenFail,
    OwnerDeadline,
    BadArgs,
};

struct RetargetResult {
    RetargetStatus status{RetargetStatus::BadArgs};
    std::optional<RateFeasibleSwing> swing{};
    double requested_shift_m{std::numeric_limits<double>::quiet_NaN()};
    double accepted_shift_m{std::numeric_limits<double>::quiet_NaN()};
    double slot_s{std::numeric_limits<double>::quiet_NaN()};
};

/** Geometry + following-support screen for the exact release commit candidate. */
struct ReleaseCommitScreen {
    bool ok{false};
    BindingConstraint binding{BindingConstraint::None};
    double annulus_margin_m{std::numeric_limits<double>::quiet_NaN()};
    double polygon_clearance_m{std::numeric_limits<double>::quiet_NaN()};
    double forecast_support_s{std::numeric_limits<double>::quiet_NaN()};
    double following_support_s{std::numeric_limits<double>::quiet_NaN()};
};

/** Screen a working-frame touchdown against release pose anchors, clearance,
 * reach annulus and following-step / handback transition support. Callers should
 * stamp actual measured receiving feet into the snapshot. Release screens keep
 * measured body motion; book-time helpers may still hold the body still. */
[[nodiscard]] ReleaseCommitScreen screenReleaseCommitTarget(
    const MeasuredSnapshot& snapshot, const Request& request, const HexapodGeometry& geometry,
    const Vec3& touchdown_world, double path_lead_s = 0.0);

/** Convert a planner working-frame touchdown (body at z=`body_height_m`, identity
 * attitude) into body-frame landing — same conversion used at booking. */
[[nodiscard]] Vec3 workingFrameTouchdownToBody(const Vec3& touchdown_world, double body_height_m);

/** Retarget an already-fitted swing landing in body frame if the XY shift fits
 * the live apply budget and the new descent fits the original schedule. */
[[nodiscard]] RetargetResult tryRetargetSwingTouchdownDetailed(
    const RateFeasibleSwing& swing, const LegGeometry& leg, const Vec3& landing_body_m,
    double command_dt_s, double rate_scale,
    double max_xy_shift_m = kMaxLiveTouchdownApplyM);

[[nodiscard]] std::optional<RateFeasibleSwing> tryRetargetSwingTouchdown(
    const RateFeasibleSwing& swing, const LegGeometry& leg, const Vec3& landing_body_m,
    double command_dt_s, double rate_scale,
    double max_xy_shift_m = kMaxLiveTouchdownApplyM);

/** True when `slot_s + landing_window_s` fits the original owner return budget. */
[[nodiscard]] bool fitsOwnerDeadline(double slot_s, double landing_window_s,
                                     double owner_remain_s);

/** Release-path observation: booked proposal identity + retarget outcome.
 * Distinct from fresh planner `evaluate` diagnostics on the same tick. */
void traceLiveRetarget(std::uint64_t time_us, int donor, std::uint64_t planner_sample_id,
                       const Vec3& booked_world, const Vec3& release_body,
                       const Vec3& baseline_body, const RetargetResult& result, bool committed,
                       double remain_s, double owner_deadline_remain_s, double exchange_deadline_remain_s,
                       const char* diagnostic_kind = nullptr, int diagnostic_binding = -1);

/** Same-tick A/B observation of the following-support forecast used by the
 * release handback screen. `role` is typically "baseline" or "candidate". */
void traceFollowingSupportForecast(std::uint64_t time_us, const char* role, int donor,
                                   int next_donor, double next_donor_lead_s,
                                   const Request& request, const MeasuredSnapshot& snapshot,
                                   const Vec3& touchdown_world, const ReleaseCommitScreen& screen);

/** Restore fixture identities after a round-trip copy (replay adapter stub). */
[[nodiscard]] bool identitiesMatch(const MeasuredSnapshot& a, const MeasuredSnapshot& b);
[[nodiscard]] bool identitiesMatch(const Request& a, const Request& b);

}  // namespace body_foothold
