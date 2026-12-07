#pragma once

#include "contact_foot_response.hpp"
#include "rate_feasible_swing.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <optional>

class WaveStepExecutor {
public:
    enum class Outcome { Running, Landed, MissedLift, LandingTimeout, Interrupted, SupportLost };
    struct SupportReservation {
        std::array<std::optional<Vec3>, kNumLegs> stance_world{};
        // Backup mode reserves the existing primary stance and the prepared feet.
        // Ordinarily the primary targets come from the stance controller.
        unsigned primary_mask{};
        unsigned standby_mask{};
        std::uint64_t initial_triangles{};
        bool allow_interval_continuation{};
        bool allow_apex_search{};
        // Entry-qualified receivers remain available while the same stance
        // reservation owns them. Substitution still requires live load and margin.
        bool allow_prequalified_backups{};
        bool allow_late_vertical_landing{};
        bool requires_plane_clearance{};
        bool accept_fixed_xy_touchdown{};
        bool hold_prepared_receivers{};
        // Both triangles use the issued anchors certified through touchdown.
        bool tracks_issued_stance{};
        // Keep reserved XY while normal load feedback owns command height.
        bool tracks_issued_height{};
        // A prepared backup has its own continuous load certificate.
        bool prefer_measured_backup{};
        // Toe heights from the release sample that qualified initial_triangles.
        std::optional<std::array<double, kNumLegs>> initial_support_toe_z;
        [[nodiscard]] bool backupsEnabled() const { return standby_mask != 0; }
    };
    struct SupportSample {
        bool outgoing_loaded{};
        // Bit index is the six-leg mask of a qualifying triangle.
        std::uint64_t incoming_triangles{};
        std::uint64_t backup_triangles{};
        bool interval_supported{};
        std::array<double, kNumLegs> toe_world_z{};
        std::uint64_t interval_triangles{};
    };
    static constexpr double kMaximumSwingS = .500;
    static constexpr double kLandingGraceS = .080;

    /** Landing confirmation reserve from two fresh samples at the command
     * cadence, capped by `kLandingGraceS`. Use this instead of the full grace
     * when fitting a bounded return inside a short absolute deadline. */
    [[nodiscard]] static double landingConfirmationReserveS(double command_dt_s) {
        if (!(command_dt_s > 0.0) || !std::isfinite(command_dt_s)) {
            return kLandingGraceS;
        }
        return std::min(kLandingGraceS, 2.0 * command_dt_s);
    }

    bool commit(int leg, std::uint64_t now, std::uint64_t sample, bool authorized,
                const RateFeasibleSwing& plan, double ground_z_m, bool follow_ground = false,
                double ascent_wait_s = 0.0, std::optional<double> loaded_landing_window_s = std::nullopt,
                std::optional<SupportReservation> support = std::nullopt,
                bool alternate_touchdown = false) {
        return start(leg, now, sample, authorized, plan, ground_z_m, follow_ground,
                     ascent_wait_s, loaded_landing_window_s, support, alternate_touchdown, false);
    }

private:
    bool start(int leg, std::uint64_t now, std::uint64_t sample, bool authorized,
               const RateFeasibleSwing& plan, double ground_z_m, bool follow_ground,
               double ascent_wait_s, std::optional<double> loaded_landing_window_s,
               const std::optional<SupportReservation>& support, bool alternate_touchdown,
               bool inherited_return) {
        const bool valid_lift = inherited_return
            ? (plan.lift_s == 0.0 && plan.descent_start_s == 0.0 && plan.arrival_s > 0.0)
            : plan.lift_s > 0.0;
        if (plan_ || !authorized || !now || !sample || leg < 0 || leg >= kNumLegs ||
            !std::isfinite(ground_z_m) || !(plan.duration_s > 0 && plan.duration_s <= kMaximumSwingS) ||
            !(valid_lift && plan.arrival_s >= plan.lift_s && plan.arrival_s <= plan.duration_s) ||
            !(ascent_wait_s >= 0.0 && ascent_wait_s <= plan.duration_s - plan.arrival_s) ||
            (loaded_landing_window_s &&
             !(*loaded_landing_window_s > 0.0 && *loaded_landing_window_s <= kLandingGraceS))) {
            return false;
        }
        if (plan.world_departure && (!support || !support->backupsEnabled() ||
            !loaded_landing_window_s || (!inherited_return &&
                !(plan.lift_s < plan.descent_start_s && plan.descent_start_s < plan.arrival_s)))) return false;
        if (support) {
            unsigned anchored = 0;
            for (int foot = 0; foot < kNumLegs; ++foot) {
                const auto& point = support->stance_world[foot];
                if (!point) continue;
                if (!(std::isfinite(point->x) && std::isfinite(point->y) && std::isfinite(point->z))) return false;
                anchored |= 1u << foot;
            }
            if (support->backupsEnabled()) {
                const unsigned reserved = support->primary_mask | support->standby_mask;
                const unsigned expected_anchors = support->tracks_issued_stance ? reserved : 0u;
                if (std::popcount(support->primary_mask) != 3 || anchored != expected_anchors ||
                    (reserved & ~((1u << kNumLegs) - 1u)) ||
                    (reserved & (1u << leg)) || (support->primary_mask & support->standby_mask)) return false;
            } else if (support->tracks_issued_stance || std::popcount(anchored) != 3 || (anchored & (1u << leg))) {
                return false;
            }
            if (support->tracks_issued_height && !support->tracks_issued_stance) return false;
            if (support->initial_support_toe_z) {
                if (!support->backupsEnabled() || !support->allow_interval_continuation ||
                    !(support->initial_triangles & (std::uint64_t{1} << support->primary_mask))) return false;
                for (int foot = 0; foot < kNumLegs; ++foot) {
                    if (((support->primary_mask | support->standby_mask) & (1u << foot)) &&
                        !std::isfinite((*support->initial_support_toe_z)[foot])) return false;
                }
            }
        }
        support_ = support;
        previous_landing_triangles_ = 0;
        previous_backup_triangles_ = support ? support->initial_triangles : 0;
        previous_support_grounded_ = support && support->initial_support_toe_z.has_value();
        if (previous_support_grounded_) previous_support_z_ = *support->initial_support_toe_z;
        interval_continuation_ = false;
        current_support_mask_ = support ? support->primary_mask : 0;
        plan_ = plan;
        staged_departure_ = plan.world_departure.has_value() && !inherited_return;
        adopted_return_ = inherited_return;
        leg_ = leg;
        committed_us_ = start_us_ = last_us_ = now;
        last_sample_ = sample;
        ground_z_m_ = ground_z_m;
        follow_ground_ = follow_ground;
        alternate_touchdown_ = alternate_touchdown;
        ascent_wait_s_ = ascent_wait_s;
        loaded_landing_window_s_ = loaded_landing_window_s;
        confirmed_delay_s_ = 0.0;
        contact_ticks_ = loaded_landing_ticks_ = clear_ticks_ = 0;
        flew_ = vertical_flight_confirmed_ = false;
        descent_extension_m_ = apex_extension_m_ = 0.0;
        last_outcome_.reset();
        return true;
    }

public:
    // The caller supplies fresh consecutive physical flight proof. Adoption
    // uses the inherited deadline, including confirmation, from the original
    // issued swing. It must never trigger a second lift.
    bool adoptGroundReturn(int leg, std::uint64_t now, std::uint64_t sample,
                           bool observed_flight, std::uint64_t deadline_us,
                           const RateFeasibleSwing& plan, double ground_z_m,
                           double confirm_s, const SupportReservation& support) {
        const auto& path = plan.world_departure;
        if (!observed_flight || deadline_us <= now || !path || !support.requires_plane_clearance ||
            path->start_world.x != path->apex_world.x || path->start_world.y != path->apex_world.y ||
            path->start_world.z != path->apex_world.z || path->landing_world.z != ground_z_m ||
            !(ground_z_m <= path->start_world.z) ||
            plan.duration_s + confirm_s > (deadline_us - now) * 1e-6 + 1e-12 ||
            !start(leg, now, sample, true, plan, ground_z_m, true, 0.0, confirm_s, support,
                   false, true)) {
            return false;
        }
        flew_ = true;
        return true;
    }

    /** Replace the active swing with one bounded recovery plan. Keeps the donor
     * leg and any prior airborne proof so landing confirmation can finish.
     * Accepts the current observed sample (same tick) so the pipeline can
     * observe then replan without inventing a future sample ID. When
     * `absolute_budget_s` is set, motion plus confirmation must fit inside it. */
    bool replanBoundedReturn(std::uint64_t now, std::uint64_t sample,
                             const RateFeasibleSwing& plan, double ground_z_m,
                             std::optional<double> loaded_landing_window_s = std::nullopt,
                             std::optional<double> absolute_budget_s = std::nullopt) {
        if (!plan_ || !now || !sample || now < last_us_ || sample < last_sample_ ||
            !std::isfinite(ground_z_m) ||
            !(plan.duration_s > 0 && plan.duration_s <= kMaximumSwingS) ||
            !(plan.lift_s > 0 && plan.arrival_s >= plan.lift_s &&
              plan.arrival_s <= plan.duration_s) ||
            (loaded_landing_window_s &&
             !(*loaded_landing_window_s > 0.0 &&
               *loaded_landing_window_s <= kLandingGraceS))) {
            return false;
        }
        const double confirm_s = loaded_landing_window_s.value_or(0.0);
        if (absolute_budget_s) {
            if (!(std::isfinite(*absolute_budget_s) && *absolute_budget_s > 0.0) ||
                plan.duration_s + confirm_s > *absolute_budget_s + 1e-12) {
                return false;
            }
        }
        plan_ = plan;
        start_us_ = last_us_ = now;
        last_sample_ = sample;
        ground_z_m_ = ground_z_m;
        follow_ground_ = true;
        ascent_wait_s_ = 0.0;
        loaded_landing_window_s_ = loaded_landing_window_s;
        confirmed_delay_s_ = 0.0;
        contact_ticks_ = loaded_landing_ticks_ = clear_ticks_ = 0;
        descent_extension_m_ = apex_extension_m_ = 0.0;
        last_outcome_.reset();
        return true;
    }

    /** Keep the existing landing search when it is already under way and its
     * deadline fits inside the owner's remaining Return budget. */
    [[nodiscard]] bool canContinueLanding(std::uint64_t now, double remaining_s) const {
        if (!plan_ || !flew_ || now != last_us_ || !(remaining_s > 0.0)) {
            return false;
        }
        const double elapsed = elapsedSeconds(now);
        const double arrival = plan_->arrival_s + descentDelay(elapsed);
        const double deadline = plan_->duration_s + loaded_landing_window_s_.value_or(kLandingGraceS);
        return elapsed >= arrival && deadline <= elapsed + remaining_s + 1e-12;
    }

    /** Stop the current swing while retaining its terminal handback. */
    void interrupt() {
        if (plan_) end(Outcome::Interrupted);
    }

    /** Last terminal observe result, if the step ended since the previous take. */
    [[nodiscard]] std::optional<Outcome> takeLastOutcome() {
        const auto outcome = last_outcome_;
        last_outcome_.reset();
        return outcome;
    }

    Outcome observe(std::uint64_t now, std::uint64_t sample, bool usable,
                    bool contact, double clearance_m, bool loaded = false, bool seek_landing_load = false,
                    std::optional<SupportSample> support = std::nullopt) {
        if (!plan_ || !usable || now <= last_us_ || sample <= last_sample_ ||
            !std::isfinite(clearance_m)) return end(Outcome::Interrupted);
        interval_continuation_ = false;
        if (sample - last_sample_ != 1) {
            clear_ticks_ = contact_ticks_ = loaded_landing_ticks_ = 0;
            previous_landing_triangles_ = previous_backup_triangles_ = 0;
            if (support_ && support_->allow_prequalified_backups) support_->initial_triangles = 0;
            previous_support_grounded_ = false;
        }
        const double previous_elapsed = elapsedSeconds(last_us_);
        last_sample_ = sample;
        last_us_ = now;
        const double elapsed = elapsedSeconds(now);
        const double deadline = plan_->duration_s + loaded_landing_window_s_.value_or(kLandingGraceS);
        if (elapsed > deadline + 1e-9) return end(Outcome::LandingTimeout);
        clear_ticks_ = !contact && clearance_m >= .002 ? std::min(2u, clear_ticks_ + 1) : 0;
        if (plan_->world_departure) {
            // Check clearance at the departure boundary. Earlier clearance
            // cannot authorize a stroke after the foot has touched down again.
            if (!adopted_return_ && previous_elapsed < plan_->descent_start_s - 1e-9 &&
                elapsed >= plan_->descent_start_s - 1e-9) {
                flew_ = clear_ticks_ >= 2;
            }
            if (support_ && support_->allow_late_vertical_landing &&
                elapsed >= plan_->descent_start_s && clear_ticks_ >= 2) {
                // Clearance acquired after the horizontal cutoff verifies
                // flight for the return. It cannot start horizontal motion.
                vertical_flight_confirmed_ = true;
            }
        } else if (!flew_ && clear_ticks_ >= 2) {
            confirmed_delay_s_ = descentDelay(elapsed);
            flew_ = true;
        }
        const bool observed_flight = flew_ || vertical_flight_confirmed_;
        const double arrival = plan_->arrival_s + descentDelay(elapsed);
        // A vertical return has no horizontal arrival left to complete.
        // Contact and a common loaded triangle must still survive two samples.
        const auto& path = plan_->world_departure;
        const bool fixed_xy = path && support_ && support_->accept_fixed_xy_touchdown &&
            path->start_world.x == path->apex_world.x && path->start_world.y == path->apex_world.y &&
            path->start_world.x == path->landing_world.x && path->start_world.y == path->landing_world.y;
        const bool vertical_only = (!flew_ && vertical_flight_confirmed_) || (fixed_xy && observed_flight);
        const bool vertical_return_at_ground = vertical_only && path &&
            elapsed > plan_->descent_start_s && std::abs(clearance_m) <= .001;
        contact_ticks_ = contact && (elapsed >= arrival - 1e-9 || vertical_return_at_ground)
            ? std::min(2u, contact_ticks_ + 1) : 0;
        if (support_) {
            const bool landed_sample = support && observed_flight && contact_ticks_ && loaded;
            auto landing_triangles = landed_sample ? support->incoming_triangles : std::uint64_t{0};
            if (landed_sample && support_->backupsEnabled() && support->outgoing_loaded) {
                // A loaded landing can finish while the current triangle
                // remains in charge. A later departure still needs its own proof.
                landing_triangles |= std::uint64_t{1} << current_support_mask_;
            }
            if ((landing_triangles & previous_landing_triangles_) != 0) return end(Outcome::Landed);
            previous_landing_triangles_ = landing_triangles;
            const auto available = support && support_->backupsEnabled()
                ? support->backup_triangles : std::uint64_t{0};
            const auto qualified = support_->allow_prequalified_backups
                ? previous_backup_triangles_ | support_->initial_triangles
                : previous_backup_triangles_;
            const auto confirmed = available & qualified;
            const auto interval_backups = support && support_->allow_prequalified_backups
                ? support->interval_triangles & previous_backup_triangles_ & support_->initial_triangles
                : std::uint64_t{0};
            previous_backup_triangles_ = available;
            if (!support) return end(Outcome::SupportLost);
            if (!support->outgoing_loaded) {
                const auto stayed_planted = [&](unsigned mask) {
                    for (int foot = 0; foot < kNumLegs; ++foot) {
                        if ((mask & (1u << foot)) &&
                            !(std::abs(support->toe_world_z[foot] - previous_support_z_[foot]) <= .001)) return false;
                    }
                    return true;
                };
                unsigned interval_mask = 0;
                if (support_->allow_interval_continuation && previous_support_grounded_) {
                    if (support->interval_supported && stayed_planted(current_support_mask_)) {
                        interval_mask = current_support_mask_;
                    } else if (!confirmed) {
                        for (auto remaining = interval_backups; remaining; remaining &= remaining - 1) {
                            const unsigned mask = std::countr_zero(remaining);
                            if (stayed_planted(mask)) {
                                interval_mask = mask;
                                break;
                            }
                        }
                    }
                }
                if (confirmed && support_->prefer_measured_backup) {
                    // Spend the single interval bridge only when there is
                    // no qualified triangle with observed endpoint contact.
                    const auto prepared = confirmed & support_->initial_triangles;
                    current_support_mask_ = std::countr_zero(prepared ? prepared : confirmed);
                } else if (interval_mask) {
                    current_support_mask_ = interval_mask;
                    // Preserve a grounded reservation for one measured load
                    // interval. Wait for endpoint contact before landing proof.
                    interval_continuation_ = true;
                    previous_landing_triangles_ = 0;
                } else if (confirmed) {
                    current_support_mask_ = std::countr_zero(confirmed);
                } else {
                    return end(Outcome::SupportLost);
                }
            }
            previous_support_grounded_ = !interval_continuation_ && (support->outgoing_loaded || confirmed != 0);
            if (previous_support_grounded_) previous_support_z_ = support->toe_world_z;
        } else if (flew_ && (confirmed_delay_s_ > 0.0 || loaded_landing_window_s_)) {
            loaded_landing_ticks_ = contact_ticks_ && loaded ? std::min(2u, loaded_landing_ticks_ + 1) : 0;
            if (loaded_landing_ticks_ >= 2) return end(Outcome::Landed);
        }
        if (elapsed >= plan_->duration_s - 1e-9 && contact_ticks_ >= 2 &&
            (!observed_flight || (!loaded_landing_window_s_ && !support_))) {
            return end(observed_flight ? Outcome::Landed : Outcome::MissedLift);
        }
        if (elapsed >= deadline - 1e-9) return end(Outcome::LandingTimeout);
        // Once the contact-referenced command reaches its landing waypoint,
        // use the settling time for the bounded search if the foot is still clear.
        const double search_begin_s = follow_ground_ ? arrival : plan_->duration_s;
        const bool needs_search = !contact || (seek_landing_load && !loaded);
        if (!plan_->world_departure && support_ && support_->allow_apex_search && !interval_continuation_ && !flew_ &&
            !contact && !loaded && elapsed > descentStart() && elapsed < descentStart() + ascent_wait_s_) {
            const double dt = elapsed - std::max(previous_elapsed, descentStart());
            constexpr double kMaximumApexCorrectionM = .004;
            apex_extension_m_ = std::min(kMaximumApexCorrectionM, apex_extension_m_ +
                                        kMaximumApexCorrectionM * dt / kLandingGraceS);
        }
        if (observed_flight && needs_search && elapsed > search_begin_s) {
            const double search_dt = elapsed - std::max(previous_elapsed, search_begin_s);
            const double depth = contact_foot_response::kMaxTouchdownExtensionM;
            descent_extension_m_ = std::min(depth, descent_extension_m_ + depth * search_dt / kLandingGraceS);
        }
        return Outcome::Running;
    }

    [[nodiscard]] int leg() const { return leg_; }
    [[nodiscard]] bool active() const { return plan_.has_value(); }
    [[nodiscard]] double duration() const { return plan_->duration_s; }
    [[nodiscard]] double groundZ() const { return ground_z_m_; }
    [[nodiscard]] bool followsGround() const { return follow_ground_; }
    // Kept with the release identity even when a bounded descent replaces the flight.
    [[nodiscard]] bool stagedDeparture() const { return staged_departure_; }
    // A changed foothold may use a fresh paired simulator contact and load for
    // landing proof. It uses the ordinary clearance evidence during ascent.
    [[nodiscard]] bool needsAlternateLandingSample(std::uint64_t now) const {
        if (!plan_ || !alternate_touchdown_ || !flew_ || now <= last_us_) {
            return false;
        }
        const double elapsed = elapsedSeconds(now);
        return elapsed >= plan_->arrival_s + confirmed_delay_s_ - 1e-9;
    }
    [[nodiscard]] const SupportReservation* supportReservation() const {
        return plan_ && support_ ? &*support_ : nullptr;
    }
    /** Running reservation with a support decision from this exact sample.
     * The decision may certify the current triangle, a measured backup,
     * or the existing bounded interval continuation. */
    [[nodiscard]] bool observedReservedSupport(std::uint64_t now, std::uint64_t sample) const {
        return plan_ && support_ && support_->backupsEnabled() &&
            last_us_ == now && last_sample_ == sample &&
            (previous_support_grounded_ || interval_continuation_);
    }
    [[nodiscard]] unsigned currentSupportMask() const { return current_support_mask_; }
    [[nodiscard]] bool usedIntervalContinuation() const { return interval_continuation_; }
    void prepareStandby(int leg) {
        if (supportReservation() && support_->backupsEnabled() &&
            leg >= 0 && leg < kNumLegs && leg != leg_ && !(support_->primary_mask & (1u << leg))) {
            support_->standby_mask |= 1u << leg;
        }
    }
    [[nodiscard]] const LegState& landing() const { return plan_->landing; }
    [[nodiscard]] const RateFeasibleSwing& fittedPlan() const { return *plan_; }
    [[nodiscard]] double landingBlend(std::uint64_t now, double lookahead_s) const {
        const double start = descentStart();
        if (!(plan_->arrival_s > start)) return 0.0;
        const double u = std::clamp((commandTime(now, lookahead_s) - start) /
            (plan_->arrival_s - start), 0.0, 1.0);
        return u * u * (3.0 - 2.0 * u);
    }
    [[nodiscard]] double descentExtension() const { return descent_extension_m_; }
    [[nodiscard]] double apexExtension(std::uint64_t now, double lookahead_s) const {
        return apex_extension_m_ * (1.0 - landingBlend(now, lookahead_s));
    }
    /** Identity of the original accepted release, stable through recovery replans. */
    [[nodiscard]] std::uint64_t committedUs() const { return committed_us_; }
    /** Origin of the currently commanded trajectory. */
    [[nodiscard]] std::uint64_t startUs() const { return start_us_; }
    [[nodiscard]] double phase(std::uint64_t now, double dt_s) const {
        return std::clamp((elapsedSeconds(now) + dt_s) / plan_->duration_s, .0001, .999);
    }
    [[nodiscard]] std::optional<Vec3> worldTarget(std::uint64_t now, double lookahead_s) const {
        if (!plan_ || !plan_->world_departure) return std::nullopt;
        return plan_->world_departure->point(elapsedSeconds(now) + lookahead_s, plan_->lift_s,
            plan_->descent_start_s, plan_->arrival_s, flew_,
            adopted_return_ ? plan_->profile : SwingJointProfile::Smoothstep);
    }
    [[nodiscard]] LegState sample(std::uint64_t now, double lookahead_s) const {
        return plan_->sample(commandTime(now, lookahead_s));
    }

private:
    Outcome end(Outcome outcome) {
        last_outcome_ = outcome;
        plan_.reset();
        return outcome;
    }

    double elapsedSeconds(std::uint64_t now) const {
        return static_cast<double>(now - start_us_) * 1e-6;
    }

    double descentStart() const {
        return !plan_->world_departure && plan_->profile == SwingJointProfile::Smoothstep
            ? plan_->lift_s : plan_->descent_start_s;
    }

    double descentDelay(double elapsed_s) const {
        if (plan_->world_departure) return 0.0;
        return flew_ ? confirmed_delay_s_ : std::clamp(elapsed_s - descentStart(), 0.0, ascent_wait_s_);
    }

    double commandTime(std::uint64_t now, double lookahead_s) const {
        const double elapsed = elapsedSeconds(now) + lookahead_s;
        // Dwell at the fitted apex. Neither segment speeds up to catch up with the wall clock.
        return elapsed - descentDelay(elapsed);
    }

    std::optional<RateFeasibleSwing> plan_;
    std::optional<SupportReservation> support_;
    std::uint64_t previous_landing_triangles_{};
    std::uint64_t previous_backup_triangles_{};
    unsigned current_support_mask_{};
    std::array<double, kNumLegs> previous_support_z_{};
    bool previous_support_grounded_{};
    bool interval_continuation_{};
    int leg_{-1};
    std::uint64_t committed_us_{};
    std::uint64_t start_us_{};
    std::uint64_t last_us_{};
    std::uint64_t last_sample_{};
    double ground_z_m_{};
    double descent_extension_m_{};
    double apex_extension_m_{};
    double ascent_wait_s_{};
    std::optional<double> loaded_landing_window_s_;
    double confirmed_delay_s_{};
    unsigned clear_ticks_{};
    unsigned contact_ticks_{};
    unsigned loaded_landing_ticks_{};
    bool flew_{};
    bool vertical_flight_confirmed_{};
    bool follow_ground_{};
    bool staged_departure_{};
    bool adopted_return_{};
    bool alternate_touchdown_{};
    std::optional<Outcome> last_outcome_{};
};

// Observes an authorized ordinary swing relinquishing a held WAVE stance.
// There is no command generation or support authority in this observer.
class DeferredWaveSwing {
public:
    using Outcome = WaveStepExecutor::Outcome;

    bool start(std::uint64_t now, std::uint64_t sample, double ground_z) {
        if (started() || !now || !sample || !std::isfinite(ground_z)) return false;
        start_us_ = last_us_ = now;
        last_sample_ = sample;
        ground_z_ = ground_z;
        active_ = true;
        return true;
    }

    Outcome observe(std::uint64_t now, std::uint64_t sample, bool usable,
                    bool contact, double clearance_m, bool loaded) {
        if (!active_ || !usable || now <= last_us_ || sample <= last_sample_ ||
            !std::isfinite(clearance_m)) return finish(Outcome::Interrupted);
        if (sample - last_sample_ != 1) clear_ticks_ = loaded_ticks_ = 0;
        last_us_ = now;
        last_sample_ = sample;

        constexpr auto timeout_us = static_cast<std::uint64_t>(
            (WaveStepExecutor::kMaximumSwingS + WaveStepExecutor::kLandingGraceS) * 1e6 + .5);
        if (now - start_us_ > timeout_us) return finish(flew_ ? Outcome::LandingTimeout : Outcome::MissedLift);

        if (!flew_) {
            clear_ticks_ = !contact && clearance_m >= .002 ? clear_ticks_ + 1 : 0;
            flew_ = clear_ticks_ >= 2;
        }
        if (flew_) {
            loaded_ticks_ = contact && loaded ? loaded_ticks_ + 1 : 0;
            if (loaded_ticks_ >= 2) return finish(Outcome::Landed);
        }
        return Outcome::Running;
    }

    [[nodiscard]] bool started() const { return start_us_ != 0; }
    [[nodiscard]] bool active() const { return active_; }
    [[nodiscard]] std::uint64_t startUs() const { return start_us_; }
    [[nodiscard]] double groundZ() const { return ground_z_; }

private:
    Outcome finish(Outcome outcome) {
        active_ = false;
        return outcome;
    }

    std::uint64_t start_us_{};
    std::uint64_t last_us_{};
    std::uint64_t last_sample_{};
    double ground_z_{};
    unsigned clear_ticks_{};
    unsigned loaded_ticks_{};
    bool flew_{};
    bool active_{};
};
