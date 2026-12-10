#pragma once
#include "native_motion_tracking_screen.hpp"
#include "native_height_response_screen.hpp"

#include "control_config.hpp"
#include "contact_foot_response.hpp"
#include "geometry_config.hpp"
#include "local_map.hpp"
#include "rate_feasible_swing.hpp"
#include "swing_trajectory.hpp"
#include "locomotion_feasibility.hpp"
#include "twist_field.hpp"
#include "measured_handoff_coordinator.hpp"
#include "tripod_support_exchange.hpp"
#include "wave_swing_reservation.hpp"
#include "wave_step_executor.hpp"
#include "wave_swing_execution.hpp"
#include "types.hpp"

#include <optional>

/** Diagnostic split of R2 walking swing: untilted Bezier vs origin/coxa rotation vs clamp. */
struct R2SwingDecompSnapshot {
    bool valid{false};
    Vec3 anchor{};
    Vec3 stance_end{};
    Vec3 v_liftoff_body{};
    double tau01{0.0};
    double swing_span{0.0};
    double f_hz{0.0};
    double step_length_m{0.0};
    double swing_height_m{0.0};
    double cmd_accel_body_x_mps2{0.0};
    double cmd_accel_body_y_mps2{0.0};
    double stance_lookahead_s{0.0};
    double static_stability_margin_m{0.0};
    double swing_time_ease_01{0.0};
    BodyTwist kinematic_twist{};
    bool est_valid{false};
    bool est_has_body_twist{false};
    Vec3 est_linear_mps{};
    Vec3 est_angular_radps{};
    Vec3 planned_pre_rot{};
    Vec3 after_terrain{};
    Vec3 origin_rot{};
    Vec3 coxa_rot{};
    Vec3 coxa{};
    Vec3 target_clamped{};
    Vec3 foothold_nominal{};
    Vec3 capture_body{};
    Vec3 foothold_final{};
    Vec3 terrain_xy_delta{};
    double capture_limit_m{0.0};
    double clamp_dxy{0.0};
    double roll_rad{0.0};
    double pitch_rad{0.0};
    double yaw_rad{0.0};
};

enum class TripodReturnPolicy { Ordinary, Traction, RetainReceivers };

class BodyController {
public:
    explicit BodyController(control_config::GaitConfig gait_cfg = {},
                            control_config::FootTerrainConfig foot_terrain_cfg = {},
                            control_config::LocomotionCommandConfig loco_cfg = {});
    NativeMotionTrackingDiagnostics nativeMotionTrackingDiagnostics() const { return native_motion_tracking_.diagnostics(); }

    struct WaveEntryBooking {
        int donor{-1};
        unsigned primary_mask{};
        unsigned alternate_mask{};
    };

    LegTargets update(const RobotState& est,
                      const MotionIntent& intent,
                      const GaitState& gait,
                      const SafetyState& safety,
                      const BodyTwist& cmd_twist,
                      const LocalMapSnapshot* terrain_snapshot = nullptr,
                      const std::array<LegContactDecision, kNumLegs>* contact_modes = nullptr,
                      const JointTargets* issued_targets = nullptr,
                      double command_dt_s = 0.004,
                      const TripodExchangeTargets* tripod_exchange = nullptr,
                      WaveStepExecutor* wave_step = nullptr,
                      const std::array<bool, kNumLegs>* deferred_exchange = nullptr,
                      bool allow_independent_wave_fit = true,
                      TripodReturnPolicy return_policy = TripodReturnPolicy::Ordinary,
                      const RobotState* raw_sim_sample = nullptr,
                      bool search_wave_pair_order = false,
                      bool hold_planar_body = false,
                      const std::array<std::optional<FootTarget>, kNumLegs>* wave_capture_stance = nullptr,
                      const WaveEntryBooking* wave_entry_booking = nullptr);

    void reset();
    [[nodiscard]] bool waveSupportReserved(int leg) const {
        return wave_receiving_group_ && std::find(wave_receiving_group_->legs.begin(),
            wave_receiving_group_->legs.end(), leg) != wave_receiving_group_->legs.end();
    }
    [[nodiscard]] bool waveFollowingReceiverReserved(int leg, std::uint64_t now) const {
        return wave_following_booking_ && waveReleasePending(wave_following_booking_->donor) &&
            wave_exchange_window_ && wave_exchange_window_->contains(now) &&
            ((wave_following_booking_->primary_mask | wave_following_booking_->alternate_mask) & (1u << leg));
    }
    [[nodiscard]] bool waveReleasePending(int leg) const {
        return wave_exchange_donor_ >= 0 && wave_exchange_donor_ == leg && wave_load_transfers_[leg].pending();
    }
    [[nodiscard]] int waveReservedReleaseLeg(std::uint64_t now) const {
        return waveReleasePending(wave_exchange_donor_) &&
               wave_exchange_window_ && wave_exchange_window_->contains(now) &&
               now >= wave_exchange_window_->release_us ? wave_exchange_donor_ : -1;
    }
    [[nodiscard]] double wavePreparedSupportS(int donor, std::uint64_t now) const {
        return waveReleasePending(donor) && wave_exchange_window_ && wave_exchange_window_->contains(now)
            ? wave_exchange_window_->prepared_support_s : 0.0;
    }
    /** Opt-in measured handoff still owns an airborne / returning donor. */
    [[nodiscard]] bool measuredHandoffOwnsReturn(int leg = -1) const {
        if (!measured_handoff_.ownsBoundedReturn()) return false;
        if (leg < 0) return true;
        const auto* request = measured_handoff_.activeRequest();
        return request && request->donor == leg;
    }

    const std::array<TripodTravelPreview, kNumLegs>& tripodTravelPreviews() const {
        return tripod_travel_previews_;
    }
    std::array<WaveSwingSlotClaim, kNumLegs> waveSwingSlotClaims() const;
    [[nodiscard]] bool emittedStance(int leg) const { return have_stance_pos_[leg]; }
    const std::array<std::optional<double>, kNumLegs>& releasedHeldFeet() const {
        return released_held_feet_;
    }

    [[nodiscard]] std::array<bool, kNumLegs> lastStrokeClampHit() const {
        return last_stroke_clamp_hit_;
    }

    [[nodiscard]] std::array<bool, kNumLegs> lastWorkspaceXyHit() const {
        return last_workspace_xy_hit_;
    }

    [[nodiscard]] std::array<double, kNumLegs> latchedStrokeLengthM() const {
        return latched_stroke_l_m_;
    }

    [[nodiscard]] std::array<Vec3, kNumLegs> latchedPlantPositionM() const {
        return latched_plant_pos_;
    }

    [[nodiscard]] R2SwingDecompSnapshot lastR2SwingDecomp() const {
        return last_r2_swing_decomp_;
    }

private:
    std::array<Vec3, kNumLegs> nominalStance(double body_height_m) const;

    /**
     * Resolve this leg's swing plan once per swing and reuse it afterwards, so the
     * commanded foot path is continuous. The live foothold capture term integrates
     * the measured body twist over ~0.95 s and `stance_end` adds a further
     * `duty / f_hz`; re-resolving per sample let estimator noise move the whole
     * Bezier by up to 92 mm between samples (leftover §3.15).
     */
    const swing_trajectory::SwingPlanCommit& commitSwingPlan(std::size_t leg_index,
                                                            const RobotState& est,
                                                            const BodyTwist& nominal_body,
                                                            const struct SwingFootInputs& in);

    HexapodGeometry geometry_{defaultHexapodGeometry()};
    double foot_estimator_blend_{control_config::kDefaultFootEstimatorBlend};
    NativeMotionTrackingScreen native_motion_tracking_{};
    NativeHeightResponseScreen native_height_response_{};
    NativeHeightReferenceTransport native_height_reference_{};
    control_config::FootTerrainConfig foot_terrain_cfg_{};
    double height_hold_integral_m_{0.0};
    TimePointUs last_intent_timestamp_us_{};
    std::array<std::optional<double>, kNumLegs> last_traced_swing_phase_{};
    std::array<std::optional<double>, kNumLegs> released_held_feet_{};
    struct LandingHandoff {
        Vec3 anchor_world{};
        double airborne_s{};
        double flight_clearance_m{};
        double settling_s{};
        Vec3 landing_delta_world{};
        double transfer_height_delta_m{};
        double transfer_elapsed_s{};
        bool transfer_active{};
        bool active{};
        bool stance_seen{};
    };
    std::array<LandingHandoff, kNumLegs> landing_handoffs_{};
    struct TripodTouchdownAnchor {
        Vec3 anchor_world{};
        std::uint64_t contact_us{};
        bool observed_flight{};
    };
    std::array<TripodTouchdownAnchor, kNumLegs> tripod_touchdown_anchors_{};
    struct TripodSupportAnchor {
        std::uint64_t generation{};
        std::uint64_t contact_us{};
        Vec3 world{};
    };
    struct TripodReturnHeight {
        std::uint64_t start_us{};
        double initial_z{};
        double ground_z{};
        double apex_z{};
    };
    TripodSupportAnchor tripod_support_anchor_{};
    std::array<TripodReturnHeight, kNumLegs> tripod_return_heights_{};
    std::array<TripodTravelPreview, kNumLegs> tripod_travel_previews_{};
    std::uint64_t tripod_handoff_started_us_{};
    int inherited_wave_swing_leg_{-1};
    std::uint64_t inherited_wave_descent_us_{};
    struct SwingExecution {
        std::optional<RateFeasibleSwing> plan;
        std::uint64_t start_us{};
        double slot_s{};
        bool assessed{};
        bool preserve_landing{};
    };
    std::array<SwingExecution, kNumLegs> swing_execution_{};
    struct StanceExitPreview {
        LegState issued{};
        LegState projected{};
        std::uint64_t timestamp_us{};
        double lead_s{};
        double swing_slot_s{};
        std::optional<double> nominal_minimum_s;
        std::optional<double> nominal_trapezoid_slot_s;
        bool held_after_preview{};
    };
    std::array<std::optional<StanceExitPreview>, kNumLegs> stance_exit_previews_{};
    struct ExchangeContactHistory {
        std::optional<Vec3> landing_world;
        std::uint64_t contact_since_us{};
        bool planned_stance{};
        bool planted_this_stance{};
    };
    std::array<ExchangeContactHistory, kNumLegs> exchange_contact_history_{};
    std::uint64_t last_exchange_preview_us_{};
    struct SupportRetention {
        int leg{-1};
        Vec3 world_anchor{};
        std::uint64_t start_us{};
        std::uint64_t end_us{};
    };
    SupportRetention support_retention_{};
    struct PairedSupportHandoff {
        int outgoing{-1};
        int retained{-1};
        int braking_leg{-1};
        std::uint64_t reservation_us{};
        std::uint64_t touchdown_us{};
        std::uint64_t last_preview_us{};
        bool observed_flight{};
    };
    PairedSupportHandoff paired_handoff_{};
    struct SupportAscent {
        int leg{-1};
        int receiver{-1};
        std::uint64_t forecast_us{};
        std::uint64_t release_us{};
        std::uint64_t applied_us{};
        bool shared_landing{};
        bool released{};
        bool starts_late_receiver_recovery{};
    };
    SupportAscent support_ascent_{};
    bool recovering_late_receiver_{};
    std::array<std::uint64_t, kNumLegs> stance_unload_started_us_{};
    std::array<WaveLoadTransfer, kNumLegs> wave_load_transfers_{};
    std::array<bool, kNumLegs> wave_transfer_receivers_{};
    int wave_exchange_donor_{-1};
    Vec3 wave_support_shift_world_{};
    Vec3 wave_support_shift_goal_world_{};
    std::array<double, kNumLegs> previous_wave_phase_{};
    std::optional<double> previous_wave_duty_;
    std::optional<WaveReceivingGroup> wave_receiving_group_;
    struct WaveStandbyFoot {
        Vec3 seed_world{};
        double ground_world_z{};
        std::uint64_t start_us{};
        bool finish_descent{};
    };
    std::array<WaveStandbyFoot, kNumLegs> wave_standby_feet_{};
    std::array<WaveStanceHandback, kNumLegs> wave_stance_handbacks_{};
    std::array<double, kNumLegs> wave_support_filtered_load_n_{};
    std::uint64_t wave_support_load_sample_{};
    struct WaveLoadFeedbackReference {
        std::uint64_t booked_us{};
        unsigned receivers{};
        Vec3 origin_world{};
        Vec3 wrench{};
        std::array<Vec3, kNumLegs> issued_world{};
    };
    WaveLoadFeedbackReference wave_load_feedback_{};
    unsigned wave_load_handback_receivers_{};
    std::optional<WaveEntryBooking> wave_following_booking_;
    std::uint64_t wave_following_preload_sample_{};
    struct WaveAlternateEvidence {
        std::uint64_t sample{};
        std::uint64_t triangles{};
        unsigned primary{};
        int replaced_leg{-1};
    };
    WaveAlternateEvidence wave_alternate_evidence_{};
    std::optional<WaveExchangeWindow> wave_exchange_window_;
    MeasuredHandoffCoordinator measured_handoff_;
    std::array<bool, kNumLegs> have_stance_pos_{};
    std::array<Vec3, kNumLegs> latched_stance_pos_{};
    std::array<Vec3, kNumLegs> latched_plant_pos_{};
    std::array<double, kNumLegs> latched_stroke_l_m_{};
    std::array<bool, kNumLegs> last_planned_stance_{};
    std::array<bool, kNumLegs> last_stroke_clamp_hit_{};
    std::array<bool, kNumLegs> last_workspace_xy_hit_{};
    std::array<bool, kNumLegs> have_last_clamped_stance_{};
    std::array<Vec3, kNumLegs> last_clamped_stance_body_{};
    // One swing plan committed per swing. Re-resolving every control sample made
    // the commanded foot path discontinuous; see `SwingPlanCommit`.
    std::array<swing_trajectory::SwingPlanCommit, kNumLegs> committed_swing_plan_{};
    std::array<double, kNumLegs> delayed_swing_start_tau_{};
    std::array<double, kNumLegs> wave_execution_tau_{};
    struct IssuedSwingEntry {
        Vec3 offset{};
        Vec3 lift_offset{};
        double release_phase{};
        double phase{};
    };
    std::array<std::optional<IssuedSwingEntry>, kNumLegs> issued_swing_entries_{};
    std::array<std::optional<Vec3>, kNumLegs> tripod_swing_start_{};
    bool had_wave_support_reservation_{};
    std::array<std::optional<contact_foot_response::FlightTouchdownGate>, kNumLegs> flight_touchdowns_{};
    struct WaveHeldSwing {
        std::uint64_t handoff_us{};
        std::array<bool, kNumLegs> inherited_hold{};
        std::array<std::uint64_t, kNumLegs> release_us{};
    };
    WaveHeldSwing wave_held_swing_{};
    std::optional<GaitType> previous_walking_gait_{};
    bool wave_entered_from_walk_{};
    std::array<Vec3, kNumLegs> last_emitted_target_{};
    std::array<bool, kNumLegs> have_last_emitted_target_{};
    std::array<double, kNumLegs> support_foot_world_z_{};
    std::array<bool, kNumLegs> have_support_foot_world_z_{};
    std::array<Vec3, kNumLegs> support_contact_world_xy_{};
    std::array<bool, kNumLegs> have_support_contact_world_xy_{};
    R2SwingDecompSnapshot last_r2_swing_decomp_{};
    int stand_untilt_ticks_{0};
    bool stand_untilt_stop_owned_{false};
    double wave_receiver_squat_m_{0.0};
    double wave_body_overshoot_bleed_m_{0.0};
};

/** Nominal stance placement for a given body height and leg geometry. */
std::array<Vec3, kNumLegs> computeNominalStance(const HexapodGeometry& geometry, double body_height_m);

namespace body_controller_detail {

/** Internal/test seam for the height-hold integrator update. */
double updateBodyHeightHoldIntegralM(double current_integral_m,
                                     double commanded_body_height_m,
                                     bool has_measured_body_height,
                                     double measured_body_height_m);

/**
 * Proportional height-hold offset. Positive lengthens the legs (body is low).
 * During a walk, a body above the command returns 0. STAND may pull down,
 * capped, when `correct_static_overshoot` is set.
 */
double bodyHeightHoldOffsetM(const RobotState& est,
                             double commanded_body_height_m,
                             bool correct_static_overshoot);

/** Walk tilt feedback for one axis. Negative when the measured angle is above the pose. */
double walkTiltCorrectionRad(double measured_rad, double pose_rad, double trust_scale);

/**
 * Bounded squat while a native-WAVE receiver is saturated and the body is above
 * its command. Rate-limited. A closed window returns 0 so the unset path is unchanged.
 */
double updateWaveReceiverSquatM(double previous_m,
                                bool window_open,
                                double body_overshoot_m,
                                double saturated_gap_m,
                                double dt_s);

/** The one saturated receiver, or -1 when the count is not exactly one. */
int soleSaturatedReceiver(const std::array<bool, kNumLegs>& saturated);

/**
 * Shorten only the contralateral partner of that receiver, and only while it
 * is in contact and commanded below its own last contact.
 */
bool waveReceiverSquatAppliesToFoot(int leg,
                                   int saturated_receiver,
                                   bool foot_in_contact,
                                   bool commanded_below_last_contact);

/**
 * Slow stance-height reduction while a native WAVE body stays more than 10 mm
 * above its command. Negative. Rate 5 mm/s, cap 20 mm. A disabled screen returns 0.
 */
double updateBodyOvershootBleedM(double previous_m,
                                 bool screen_active,
                                 bool wave_gait,
                                 double body_overshoot_m,
                                 double dt_s);

/** Stance tilt about the coxa. Pitch and roll do not slide the plant in body XY. */
inline Vec3 tiltStanceAboutCoxa(const Mat3& body_rotation, const Vec3& coxa, const Vec3& untilted) {
    return coxa + (body_rotation * (untilted - coxa));
}

/** Inverse of `tiltStanceAboutCoxa`. */
inline Vec3 untiltStanceAboutCoxa(const Mat3& body_rotation, const Vec3& coxa, const Vec3& emitted) {
    return coxa + (body_rotation.transpose() * (emitted - coxa));
}

/**
 * Delayed-swing seed. This inverts a rotation about the body origin. A target
 * emitted by `tiltStanceAboutCoxa` does not round-trip through it.
 */
inline Vec3 delayedSwingStartFromEmitted(const Mat3& body_rotation, const Vec3& emitted) {
    return body_rotation.transpose() * emitted;
}

inline double issuedSwingEntryWeight(double progress) {
    const double remaining = 1.0 - std::clamp(progress, 0.0, 1.0);
    return remaining * remaining * (3.0 - 2.0 * remaining);
}

inline double issuedSwingEntrySlope(double progress) {
    const double phase = std::clamp(progress, 0.0, 1.0);
    return -6.0 * phase * (1.0 - phase);
}

inline Vec3 issuedSwingLiftOffset(const Vec3& offset, const Vec3& up) {
    const double vertical = offset.x * up.x + offset.y * up.y + offset.z * up.z;
    return up * std::min(0.0, vertical);
}

inline Vec3 issuedSwingEntryCorrection(const Vec3& offset, const Vec3& lift_offset, double progress) {
    return (offset - lift_offset) * issuedSwingEntryWeight(progress) +
        lift_offset * issuedSwingEntryWeight(2.0 * progress);
}

/** Match the world anchor's horizontal coordinates while preserving target body Z. */
inline std::optional<Vec3> horizontalTargetForWorldAnchor(
    const Mat3& rotation, const Vec3& origin, const Vec3& anchor, Vec3 target) {
    const Vec3 delta = anchor - (origin + rotation * target);
    const double a = rotation.m[0][0], b = rotation.m[0][1];
    const double c = rotation.m[1][0], d = rotation.m[1][1];
    const double determinant = a * d - b * c;
    if (!std::isfinite(determinant) || std::abs(determinant) <= 1e-6) {
        return std::nullopt;
    }
    target.x += (d * delta.x - b * delta.y) / determinant;
    target.y += (a * delta.y - c * delta.x) / determinant;
    return target;
}

/** Rate-model duration of one already-retimed swing. A constant joint bias cancels. */
struct DelayedSwingRateEstimate {
    double available_s{0.0};
    double required_s{0.0};
    double ratio{0.0};
    double max_segment_s{0.0};
    int max_segment_joint{-1};
    double joint_travel_rad[kJointsPerLeg]{};
    int samples{0};
    bool finite{false};
};

DelayedSwingRateEstimate delayedSwingRateEstimate(
    const swing_trajectory::SwingPlanCommit& plan,
    const HexapodGeometry& geometry,
    int leg,
    const Mat3& body_rotation,
    double landing_delta_z,
    bool ease_liftoff,
    const std::array<double, kJointsPerLeg>& joint_bias_rad);

} // namespace body_controller_detail
