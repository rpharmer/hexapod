#pragma once

#include "types.hpp"
#include "rate_feasible_swing.hpp"
#include "wave_step_executor.hpp"
#include "wave_swing_execution.hpp"

#include <array>
#include <cstdint>
#include <optional>

struct TripodTravelPreview {
    std::uint64_t sample_us{};
    Vec3 apex_body{};
    Vec3 landing_body{};
    double rate_scale{};
};

struct TripodReturnTarget {
    std::uint64_t start_us{};
    double phase{};
    struct CompactPose {
        LegState current;
        LegState next;
        double ground_world_z{};
        bool at_landing{};
        std::optional<LegState> measured_landing{};
        double landing_blend{};
        double descent_extension_m{};
    };
    std::optional<CompactPose> compact{};
};

struct TripodExchangeTargets {
    std::array<bool, kNumLegs> preview_requested{};
    std::array<TripodReturnTarget, kNumLegs> returns{};
    std::array<std::optional<Vec3>, kNumLegs> measured_plants_world{};
    bool preserve_measured_support{};
    // An owned measured return must finish (STAND, reversal, or event). Keep
    // emitting the bounded descent and planted anchors; inhibit new bookings.
    bool return_owned{};
    bool group_owns_stance{};
    std::array<bool, kNumLegs> recent_group_landing{};
    int landed_tripod_leg{-1};
    std::array<bool, kNumLegs> measured_handoff_feet{};
    double measured_handoff_blend{};
    int anchor_leg{-1};
    std::uint64_t anchor_generation{};
    std::uint64_t anchor_until_us{};
};

// Owns the temporary schedule for a WAVE-to-TRIPOD exchange. The caller
// applies the support checker between the two stages.
class TripodSupportExchange {
public:
    struct Sample {
        const RobotState& robot;
        const SafetyState& safety;
        const HexapodGeometry& geometry;
        GaitType gait;
        std::uint64_t time_us;
        double dt_s;
        bool retain_receiver_request{};
        bool reserve_measured_support{};
        bool reserve_tripod_group{};
        const std::array<bool, kNumLegs>* raw_sim_contacts{};
        int completed_staged_wave_leg{-1};
    };

    struct EntrySupportPreview {
        unsigned measured_loaded_mask{};
        unsigned receiving_mask{};
        int first_donor{-1};
        double first_donor_load_n{};
        double geometric_support_s{};
        std::uint64_t loaded_triangles{};
    };

    // Snapshot for preparing a fresh TRIPOD departure after a staged WAVE
    // touchdown. The measured support still has to be checked at release.
    [[nodiscard]] static std::optional<EntrySupportPreview> previewEntrySupport(
        const Sample& sample, const GaitState& scheduled);

    enum class ReturnOwnership { None, Stop, CommandChange, Event };

    void reset(std::uint64_t commanded_stop_us = 0);
    // Keep airborne measured returns through a stop, reversal, or event. Returns
    // false when nothing was airborne (caller may wipe or ignore).
    bool retainActiveReturns(std::uint64_t now_us, ReturnOwnership reason);
    void prepare(const Sample& sample, const GaitState* previous, GaitState& gait);
    void resolve(const Sample& sample, const JointTargets* issued,
                 const std::array<TripodTravelPreview, kNumLegs>& previews, GaitState& gait);

    [[nodiscard]] bool completedMeasuredGroup() const { return recent_group_until_us_ != 0; }
    [[nodiscard]] bool hasActiveMeasuredReturn() const;
    [[nodiscard]] bool ownsActiveReturn() const { return return_owned_; }
    [[nodiscard]] ReturnOwnership returnOwnership() const { return ownership_; }
    const TripodExchangeTargets& targets() const { return targets_; }

private:
    struct WaveDeparture {
        std::uint64_t time_us{};
        double height_m{};
    };
    struct Receiver {
        std::uint64_t start_us{};
        double ground_z{};
        double natural_phase{};
        double phase_debt{};
        double held_s{};
        std::optional<double> pending_phase;
        unsigned clear_ticks{};
        bool done{};
        bool canceled{};
        bool waiting{};
        bool resumed{};
        bool needs_anchor{};
    };
    struct ReturnSwing {
        std::uint64_t authorized_us{};
        std::uint64_t start_us{};
        double duration_s{};
        double elapsed_s{};
        double release_height_m{};
        unsigned clear_ticks{};
        unsigned contact_ticks{};
        bool flew{};
        bool finished{};
        std::optional<RateFeasibleSwing> compact{};
        std::uint64_t last_observed_sample{};
    };
    struct SupportFoot {
        bool attempted{};
        bool reported_missing_budget{};
        bool inherited_stability_hold{};
        bool compact_return{};
        std::uint64_t held_us{};
        std::uint64_t contact_us{};
        double ground_z{};
        double natural_phase{};
        std::optional<double> release_phase;
        ReturnSwing swing{};
    };

    struct MeasuredReservation {
        int donor{-1};
        std::uint64_t deadline_us{};
        std::uint64_t last_sample{};
        unsigned ready_samples{};
        double unload_m{};
        std::optional<WaveReceivingGroup> group;
        std::array<Vec3, 3> anchors{};
        std::array<double, 3> preload_m{};
        double body_height_m{};
        Vec3 donor_anchor{};
        WaveStepExecutor step;
    };

    struct GroupReservation {
        std::array<int, 3> outgoing{};
        std::array<int, 3> receiving{};
        std::array<Vec3, kNumLegs> anchors{};
        std::array<double, 3> preload_m{};
        std::array<double, 3> unload_m{};
        std::array<WaveStepExecutor, 3> steps{};
        std::array<bool, 3> settled{};
        std::uint64_t release_us{};
        std::uint64_t deadline_us{};
        std::uint64_t last_sample{};
        unsigned ready_samples{};
        double body_height_m{};
        bool captured{};
        bool failed{};
    };

    bool prepareGroupReservation(const Sample& sample, const GaitState* previous, GaitState& gait);
    void resolveGroupReservation(const Sample& sample, const JointTargets* issued, GaitState& gait);
    void retireGroup(GaitState& gait, std::uint64_t now, bool landed = false);

    void prepareMeasuredReservation(const Sample& sample, const GaitState* previous, GaitState& gait);
    void resolveMeasuredReservation(const Sample& sample, const JointTargets* issued, GaitState& gait);
    void cancelMeasuredReservation(GaitState& gait);
    void finishReturnOwnershipIfIdle();

    void observeTransition(const Sample& sample, const GaitState* previous, const GaitState& gait);
    void prepareReceiver(const Sample& sample, const GaitState* previous, GaitState& gait);
    bool prepareReturn(const Sample& sample, int leg, bool natural_stance, GaitState& gait);
    void resolveReceiver(const Sample& sample, GaitState& gait);
    void beginSupportHold(SupportFoot& foot, int leg, std::uint64_t now);

    std::uint64_t last_sample_us_{};
    std::optional<GaitType> previous_gait_;
    std::array<WaveDeparture, kNumLegs> wave_departures_{};
    std::uint64_t transition_us_{};
    int anchor_{-1};
    int receiver_{-1};
    unsigned anchor_clear_ticks_{};
    unsigned anchor_contact_ticks_{};
    bool anchor_flew_{};
    Receiver reception_{};
    std::array<bool, kNumLegs> support_group_{};
    std::array<SupportFoot, kNumLegs> support_{};
    std::array<std::optional<double>, kNumLegs> rewind_plant_height_{};
    TripodExchangeTargets targets_{};
    MeasuredReservation measured_{};
    GroupReservation measured_group_{};
    std::uint64_t next_group_until_us_{};
    int next_group_member_{-1};
    std::uint64_t measured_handoff_us_{};
    bool group_handoff_{};
    std::optional<std::array<int, 3>> landed_tripod_;
    std::array<bool, kNumLegs> recent_group_landing_{};
    std::uint64_t recent_group_until_us_{};
    std::array<bool, kNumLegs> measured_handoff_feet_{};
    std::array<bool, kNumLegs> skip_measured_departure_{};
    bool receive_window_{};
    bool reserve_window_{};
    bool waiting_for_receiver_{};
    bool exchange_live_{};
    bool return_owned_{};
    ReturnOwnership ownership_{ReturnOwnership::None};
    std::uint64_t retain_us_{};
};
