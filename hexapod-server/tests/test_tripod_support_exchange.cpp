#include "tripod_support_exchange.hpp"

#include "geometry_config.hpp"
#include "leg_fk.hpp"
#include "leg_ik.hpp"
#include "locomotion_stability.hpp"
#include "rate_feasible_swing.hpp"
#include "support_assessment.hpp"
#include "wave_swing_execution.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <utility>

namespace {
constexpr double kDt = .005;

void require(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}

struct Replay {
    TripodSupportExchange exchange;
    HexapodGeometry geometry{defaultHexapodGeometry()};
    RobotState robot{};
    SafetyState safety{};
    JointTargets issued{};
    std::array<TripodTravelPreview, kNumLegs> previews{};
    GaitState previous{};
    std::uint64_t time_us{10'000};
    int anchor{};
    int receiver{};
    int held{};
    int next{};
    double slot_s{};
    bool retain_receiver_request{};
    bool reserve_measured_support{};
    bool reserve_tripod_group{};
    bool check_measured_support{};
    bool repeat_observation{};
    int raw_contact_removed_leg{-1};
    int completed_staged_wave_leg{-1};
    LocomotionStability stability;

    void init(int anchor_leg, int held_leg, int next_leg) {
        anchor = anchor_leg;
        receiver = contralateralSameRowPartner(anchor);
        held = held_leg;
        next = next_leg;
        robot = {};
        robot.foot_contacts.fill(true);
        robot.body_twist_state.body_trans_m.z = .14;
        for (auto& quality : robot.joint_state_quality) {
            quality.position_valid = true;
            quality.source = JointStateSource::Simulated;
        }
        const auto& geo = geometry.legGeometry[held];
        const auto toe = [&](const LegState& j) -> Vec3 {
            return LegFK{}.footInBodyFrame(j, geo).pos_body_m;
        };
        LegState lift{};
        lift.joint_state[FEMUR].pos_rad.value = .24;
        lift.joint_state[TIBIA].pos_rad.value = -.18;
        const auto lifted = LegIK::solveReachableFoot(FootTarget{toe(lift)}, geo);
        const auto planted = LegIK::solveReachableFoot(FootTarget{toe({})}, geo);
        require(lifted.has_value() && planted.has_value(), "Fixture IK needs reachable waypoints");
        const auto need = minimumSwingSlot({}, *lifted, *planted, geo, kDt, 1.0,
                                          SwingJointProfile::TrapezoidalVelocity);
        require(need.has_value(), "Fixture needs a rate-limited lift and landing");
        slot_s = *need + .100;
        previews = {};
        previews[held] = {0, toe(lift), toe({}), 1.0};
        previous = stance();
    }

    GaitState stance() const {
        GaitState gait;
        gait.in_stance.fill(true);
        gait.phase.fill(.25);
        gait.swing_duration_s = slot_s;
        return gait;
    }

    static void planSwing(GaitState& gait, int leg, double phase) {
        gait.in_stance[leg] = false;
        gait.phase[leg] = phase;
    }

    GaitState tick(GaitType kind, GaitState gait, bool release_receiver = true,
                   bool release_held = true, bool fresh_preview = true) {
        time_us += 5'000;
        if (!repeat_observation) ++robot.sample_id;
        previews[held].sample_us = fresh_preview ? time_us-5'000 : 0;
        auto raw_contacts = robot.foot_contacts;
        if (raw_contact_removed_leg >= 0) raw_contacts[raw_contact_removed_leg] = false;
        const TripodSupportExchange::Sample sample{robot, safety, geometry, kind, time_us, kDt,
            retain_receiver_request, reserve_measured_support, reserve_tripod_group,
            reserve_tripod_group ? &raw_contacts : nullptr, completed_staged_wave_leg};
        exchange.prepare(sample, &previous, gait);
        if (check_measured_support) {
            MotionIntent intent{};
            intent.gait = kind;
            intent.requested_mode = RobotMode::WALK;
            intent.twist.body_trans_m.z = .14;
            stability.apply(robot, intent, gait, nullptr, safety);
        } else {
            gait.support_liftoff_safe_to_lift.fill(true);
            gait.support_liftoff_safe_to_lift[receiver] = release_receiver;
            gait.support_liftoff_safe_to_lift[held] = release_held;
        }
        exchange.resolve(sample, &issued, previews, gait);
        previous = gait;
        return gait;
    }

    GaitState reserve(bool fresh_preview = true) {
        auto gait = stance();
        tick(GaitType::RIPPLE, gait);
        tick(GaitType::WAVE, gait);
        planSwing(gait, anchor, .75);
        tick(GaitType::WAVE, gait);

        robot.foot_contacts[anchor] = false;
        robot.body_twist_state.body_trans_m.z = .144;
        tick(GaitType::TRIPOD, gait);
        tick(GaitType::TRIPOD, gait);
        robot.foot_contacts[anchor] = true;
        robot.body_twist_state.body_trans_m.z = .14;
        gait = stance();
        tick(GaitType::TRIPOD, gait);
        tick(GaitType::TRIPOD, gait);

        planSwing(gait, next, .53);
        planSwing(gait, receiver, .56);
        for (int i = 0; i < 6; ++i) tick(GaitType::TRIPOD, gait, false);
        planSwing(gait, held, .5 + .5*.100/slot_s);
        const auto hold = tick(GaitType::TRIPOD, gait, false);
        require(hold.in_stance[held], "Keep the borrowed support planted for the receiver");
        require(exchange.targets().preview_requested[held], "Request travel for the borrowed foot");

        robot.foot_contacts[receiver] = false;
        robot.body_twist_state.body_trans_m.z = .144;
        tick(GaitType::TRIPOD, gait, true, false);
        const auto blocked = tick(GaitType::TRIPOD, gait, true, false);
        require(blocked.in_stance[held] && !exchange.targets().returns[held].start_us,
                "A clear receiver cannot override the borrowed foot's support gate");
        tick(GaitType::TRIPOD, gait, true, true, fresh_preview);
        require(!exchange.targets().returns[held].start_us,
                "The first swing command follows release authorization");
        return gait;
    }

    void finishAndCheckFollowingRelease() {
        auto gait = reserve();
        tick(GaitType::TRIPOD, gait);
        const auto first = exchange.targets().returns[held].start_us;
        require(first == time_us, "Start the return on the first authorized swing command");
        robot.foot_contacts[held] = false;
        robot.body_twist_state.body_trans_m.z = .148;
        gait = stance();
        tick(GaitType::TRIPOD, gait);
        planSwing(gait, next, .53);
        const auto pending = tick(GaitType::TRIPOD, gait);
        require(!pending.in_stance[held] && pending.in_stance[next],
                "The following scheduled departure must preserve support for the unfinished return");
        // Keep the original touchdown pending until two measured contacts.
        gait = stance();
        for (int i = 0; i < static_cast<int>(slot_s/kDt); ++i) tick(GaitType::TRIPOD, gait);
        require(exchange.targets().returns[held].start_us == first,
                "A planned touchdown cannot finish an airborne return");
        robot.foot_contacts[held] = true;
        const auto one = tick(GaitType::TRIPOD, gait);
        require(!one.in_stance[held], "One touch sample is insufficient to complete the return");
        const auto two = tick(GaitType::TRIPOD, gait);
        require(two.in_stance[held] && !exchange.targets().returns[held].start_us,
                "Two contact samples complete the return and retire its target");
        planSwing(gait, next, .53);
        const auto next_release = tick(GaitType::TRIPOD, gait);
        require(!next_release.in_stance[next],
                "The following leg can take its authorized release after contact");
    }
};

struct RecordedReturnFoot {
    Vec3 toe_body_m;
    double phase;
    double raw_load_n;
    bool raw_contact;
    bool fused_contact;
    ContactPhase fused_phase;
};

struct RecordedReturnSample {
    double duty;
    double swing_s;
    double height_m;
    double pitch_rad;
    std::array<RecordedReturnFoot, kNumLegs> feet;
};

// Four excerpted samples from the archived and current second returns.
// The production support check is applied to each observation independently.
void checkRecordedReturnSupport() {
    // 47.725 s
    const RecordedReturnSample blocked_receiver{0.550444077, 0.579437034, 0.158614692, 0.000292313383, {{
            {{0.195839723, 0.146222897, -0.137400274}, 0.527237184, 4.7905759, true, true, ContactPhase::ConfirmedStance},
            {{0.131038201, -0.166313411, -0.132546394}, 0.0272371835, 0, false, false, ContactPhase::Search},
            {{0.0327097006, 0.214806587, -0.136523414}, 0.0535101401, 0.959446854, true, true, ContactPhase::ConfirmedStance},
            {{0.0290565708, -0.212463361, -0.143337906}, 0.55351014, 0.930530733, true, true, ContactPhase::ConfirmedStance},
            {{-0.127357143, 0.189458053, -0.136843424}, 0.579783097, 0.695779325, true, true, ContactPhase::ConfirmedStance},
            {{-0.18122907, -0.13935347, -0.142277025}, 0.0797830966, 5.88926642, true, true, ContactPhase::ConfirmedStance},
    }}};
    // 47.750 s
    const RecordedReturnSample overlapping_departure{0.533887552, 0.695063123, 0.159237525, -0.000128276262, {{
            {{0.194546511, 0.144382126, -0.139114923}, 0.544671474, 3.4216453, true, true, ContactPhase::ConfirmedStance},
            {{0.13125674, -0.158648312, -0.137557356}, 0.0446714737, 0, false, false, ContactPhase::Search},
            {{0.031213863, 0.21308833, -0.138580355}, 0.0623212402, 3.39991817, true, true, ContactPhase::ConfirmedStance},
            {{0.027252527, -0.213215886, -0.14266149}, 0.543965043, 3.17061273, true, true, ContactPhase::ConfirmedStance},
            {{-0.135416819, 0.185055931, -0.137893056}, 0.579971007, 0, false, false, ContactPhase::LostCandidate},
            {{-0.182536023, -0.140977396, -0.141902691}, 0.0799710067, 3.81677493, true, true, ContactPhase::ConfirmedStance},
    }}};
    // 47.775 s
    const RecordedReturnSample loaded_receivers{0.520108171, 0.608642709, 0.159251823, 0.00308565533, {{
            {{0.195795027, 0.140408714, -0.139957084}, 0.563108201, 1.60677692, true, true, ContactPhase::ConfirmedStance},
            {{0.133146444, -0.1554615, -0.140505597}, 0.0631082008, 4.27477066, true, true, ContactPhase::ConfirmedStance},
            {{0.0327341713, 0.210197495, -0.140615623}, 0.0735812068, 5.02118329, true, true, ContactPhase::ConfirmedStance},
            {{0.0263133411, -0.214313485, -0.140594568}, 0.53653675, 0.577585362, true, true, ContactPhase::ConfirmedStance},
            {{-0.145703916, 0.180904156, -0.137259192}, 0.584054213, 0, false, false, ContactPhase::Search},
            {{-0.183002302, -0.142744177, -0.141275115}, 0.0840542127, 3.03220838, true, true, ContactPhase::ConfirmedStance},
    }}};
    // 47.760 s
    const RecordedReturnSample ordinary_receiver{0.528016836, 0.653463183, 0.158024773, 0.0426923195, {{
            {{0.182033137, 0.158917634, -0.133257305}, 0.51394771, 3.20724794, true, true, ContactPhase::ConfirmedStance},
            {{0.152812904, -0.172334023, -0.131975227}, 0.0139477103, 2.66736968, true, true, ContactPhase::ConfirmedStance},
            {{0.0428246054, 0.205221828, -0.140172009}, 0.0285398126, 1.80852111, true, true, ContactPhase::ConfirmedStance},
            {{0.0518435411, -0.212264059, -0.136110086}, 0.528539813, 0.116747833, false, true, ContactPhase::ConfirmedStance},
            {{-0.115767426, 0.123088012, -0.146645096}, 0.543131915, 2.03653532, true, true, ContactPhase::ConfirmedStance},
            {{-0.139211932, -0.168400804, -0.145024185}, 0.043131915, 4.16755371, true, true, ContactPhase::ConfirmedStance},
    }}};

    const auto evaluate = [](const RecordedReturnSample& observation) {
        Replay replay;
        replay.init(2, 0, 4);
        // Reconstruct the measured joint positions from the recorded toe centers.
        // The replay's existing compact-return test covers the execution after the vote.
        replay.robot.valid = true;
        replay.robot.has_body_twist_state = true;
        replay.robot.has_foot_contact_observation = true;
        replay.robot.has_foot_normal_impulse = true;
        replay.robot.body_twist_state.body_trans_m.z = observation.height_m;
        replay.robot.body_twist_state.twist_pos_rad.y = observation.pitch_rad;
        auto schedule = replay.stance();
        schedule.duty_factor = observation.duty;
        schedule.swing_duration_s = observation.swing_s;
        schedule.stride_phase_rate_hz = FrequencyHz{(1.0 - observation.duty) / observation.swing_s};
        for (int leg = 0; leg < kNumLegs; ++leg) {
            const auto& foot = observation.feet[leg];
            const auto joints = LegIK::solveReachableFoot(FootTarget{foot.toe_body_m}, replay.geometry.legGeometry[leg]);
            require(joints.has_value(), "Recorded support geometry must have a reachable joint state");
            replay.robot.leg_states[leg] = *joints;
            replay.robot.foot_contacts[leg] = foot.fused_contact;
            replay.robot.foot_contact_fusion[leg].phase = foot.fused_phase;
            replay.robot.foot_normal_impulse_ns[leg] = foot.raw_load_n * kDt;
            schedule.phase[leg] = foot.phase;
            schedule.in_stance[leg] = foot.phase < observation.duty;
        }
        MotionIntent intent{};
        intent.requested_mode = RobotMode::WALK;
        intent.gait = GaitType::TRIPOD;
        intent.twist.body_trans_m.z = .155;
        replay.stability.apply(replay.robot, intent, schedule, nullptr, replay.safety);
        return schedule;
    };
    constexpr int support = 1; // L3
    constexpr int receiver = 3; // L2
    constexpr int next_donor = 0; // R3
    const auto loaded = [](const RecordedReturnSample& sample, int leg) {
        return sample.feet[leg].raw_contact && sample.feet[leg].raw_load_n > kWaveSwingReleaseLoadN;
    };
    require(!loaded(blocked_receiver, support) && !loaded(overlapping_departure, support) &&
            loaded(loaded_receivers, support) && loaded(ordinary_receiver, support),
            "Recorded raw support must distinguish the two returns");
    const auto blocked = evaluate(blocked_receiver);
    require(!blocked.support_liftoff_safe_to_lift[receiver] && blocked.stability_hold_stance[receiver],
            "The archived L2 request must wait while L3 is airborne");
    const auto overlapping = evaluate(overlapping_departure);
    require(!overlapping.support_liftoff_safe_to_lift[next_donor] && overlapping.stability_hold_stance[next_donor],
            "The archived overlapping R3 request must keep stance");
    const auto recovered = evaluate(loaded_receivers);
    require(recovered.support_liftoff_safe_to_lift[receiver],
            "The archived L2 request can open once the missing support lands");
    const auto ordinary = evaluate(ordinary_receiver);
    require(ordinary.support_liftoff_safe_to_lift[receiver] && !ordinary.stability_hold_stance[receiver],
            "The current second return has enough support for the ordinary L2 release");
}

void checkMeasuredReservation() {
    const int donor = 4;
    auto fixture = [&] {
        Replay replay;
        replay.init(1, donor, 2);
        replay.reserve_measured_support = true;
        replay.retain_receiver_request = true;
        replay.robot.valid = true;
        replay.robot.has_body_twist_state = true;
        replay.robot.has_foot_contact_observation = true;
        replay.robot.has_foot_normal_impulse = true;
        replay.robot.foot_normal_impulse_ns.fill(3.0 * kDt);
        replay.slot_s = .500;
        return replay;
    };
    auto departure = [&](Replay& replay) {
        auto gait = replay.stance();
        gait.phase[0] = .490;
        gait.phase[3] = .495;
        replay.tick(GaitType::WAVE, gait);
        Replay::planSwing(gait, donor, .501);
        return gait;
    };

    auto replay = fixture();
    auto gait = departure(replay);
    require(replay.tick(GaitType::TRIPOD, gait).in_stance[donor],
            "Two imminent support departures require a measured reservation");
    require(replay.exchange.targets().preserve_measured_support &&
                replay.exchange.targets().measured_plants_world[donor],
            "The support exchange must keep the donor planted during load transfer");

    replay.robot.foot_normal_impulse_ns[donor] = .5 * kDt;
    replay.tick(GaitType::TRIPOD, gait);
    require(!replay.exchange.targets().returns[donor].start_us,
            "One measured transfer sample cannot authorize the swing");
    replay.repeat_observation = true;
    replay.tick(GaitType::TRIPOD, gait);
    require(!replay.exchange.targets().returns[donor].start_us,
            "A repeated sample cannot confirm a measured transfer");
    replay.repeat_observation = false;
    require(!replay.tick(GaitType::TRIPOD, gait).in_stance[donor] &&
                replay.exchange.targets().returns[donor].compact,
            "Confirmed load transfer must start a fitted swing from the issued state");

    replay.reserve_tripod_group = true;
    gait = replay.stance();
    replay.robot.foot_contacts[donor] = false;
    replay.robot.foot_normal_impulse_ns[donor] = 0.0;
    replay.robot.body_twist_state.body_trans_m.z = .144;
    for (int tick = 0; tick < 40; ++tick) replay.tick(GaitType::TRIPOD, gait);
    replay.robot.foot_contacts[donor] = true;
    replay.robot.foot_normal_impulse_ns[donor] = 3.0 * kDt;
    replay.robot.body_twist_state.body_trans_m.z = .14;
    replay.raw_contact_removed_leg = donor;
    auto fitted = replay.exchange.targets().returns[donor].compact;
    for (int tick = 0; tick < 59 && fitted && fitted->landing_blend < 1.0; ++tick) {
        replay.tick(GaitType::TRIPOD, gait);
        fitted = replay.exchange.targets().returns[donor].compact;
    }
    require(fitted && fitted->landing_blend == 1.0, "The test must reach the fitted arrival");
    for (int tick = 0; tick < 3; ++tick) replay.tick(GaitType::TRIPOD, gait);
    require(replay.exchange.targets().returns[donor].start_us,
            "Fused stance and impulse alone cannot confirm touchdown when raw contact is lost");
    replay.raw_contact_removed_leg = -1;
    replay.tick(GaitType::TRIPOD, gait);
    require(replay.exchange.targets().returns[donor].start_us, "One raw touchdown needs confirmation");
    replay.tick(GaitType::TRIPOD, gait);
    require(!replay.exchange.targets().returns[donor].start_us, "Two loaded raw samples confirm touchdown");
    for (int tick = 0; tick < 20; ++tick) replay.tick(GaitType::TRIPOD, gait);
    for (int leg : {0, 3, 4}) Replay::planSwing(gait, leg, .501);
    const auto blocked_group = replay.tick(GaitType::TRIPOD, gait);
    require(blocked_group.in_stance[0] && blocked_group.in_stance[3] && blocked_group.in_stance[4],
            "A synchronized return must hold all outgoing feet during preparation");
    replay.robot.foot_normal_impulse_ns[3] = replay.robot.foot_normal_impulse_ns[4] = .5 * kDt;
    replay.tick(GaitType::TRIPOD, gait);
    require(!replay.exchange.targets().returns[3].start_us && !replay.exchange.targets().returns[4].start_us,
            "Two ready legs cannot start while the third still carries load");
    replay.robot.foot_normal_impulse_ns[0] = .5 * kDt;
    replay.tick(GaitType::TRIPOD, gait);
    require(!replay.exchange.targets().returns[0].start_us, "The group needs two distinct ready observations");
    const auto released_group = replay.tick(GaitType::TRIPOD, gait);
    for (int leg : {0, 3, 4}) {
        require(!released_group.in_stance[leg] && replay.exchange.targets().returns[leg].start_us == replay.time_us,
                "All fitted group swings must start on the same sample");
    }

    const auto complete_group = [gait = replay.stance()](Replay& group) {
        for (int leg : {0, 3, 4}) {
            group.robot.foot_contacts[leg] = false;
            group.robot.foot_normal_impulse_ns[leg] = 0.0;
        }
        group.robot.body_twist_state.body_trans_m.z = .149;
        for (int tick = 0; tick < 60; ++tick) group.tick(GaitType::TRIPOD, gait);
        require(group.exchange.targets().returns[0].start_us,
                "The group must still own touchdown after measured flight");
        for (int leg : {0, 3, 4}) {
            group.robot.foot_contacts[leg] = true;
            group.robot.foot_normal_impulse_ns[leg] = 3.0 * kDt;
        }
        group.robot.body_twist_state.body_trans_m.z = .14;
        for (int tick = 0; tick < 20 && group.exchange.targets().returns[0].start_us; ++tick) {
            group.tick(GaitType::TRIPOD, gait);
        }
        require(group.exchange.targets().group_owns_stance,
                "A landed group must enter stance handback");
    };
    complete_group(replay);
    require(replay.exchange.targets().recent_group_landing == std::array<bool, kNumLegs>{},
            "A group in handback must not authorize the next ordinary release");
    auto stale_phase_group = replay;
    // Reach the end of the 80 ms handback with no pending swing. The old
    // schedule asks the other tripod to swing on the exact receipt sample.
    for (int tick = 0; tick < 15; ++tick) {
        stale_phase_group.tick(GaitType::TRIPOD, stale_phase_group.stance());
        require(stale_phase_group.exchange.targets().landed_tripod_leg < 0,
                "Receipt must wait for the measured handback interval");
    }
    auto stale_phase = stale_phase_group.stance();
    for (int leg : {1, 2, 5}) Replay::planSwing(stale_phase, leg, .501);
    const auto adopted = stale_phase_group.tick(GaitType::TRIPOD, stale_phase);
    const auto& receipt = stale_phase_group.exchange.targets();
    require(receipt.landed_tripod_leg == 0 && adopted.in_stance == std::array{true, true, true, true, true, true},
            "A loaded touchdown receipt retains stance on the outgoing phase sample");
    for (int leg : {1, 2, 5}) {
        require(!receipt.returns[leg].start_us && !receipt.measured_plants_world[leg],
                "The receipt sample cannot book a new departure on the old phase");
    }
    auto unloaded_group = replay;
    unloaded_group.raw_contact_removed_leg = 3;
    for (int tick = 0; tick < 18; ++tick) {
        replay.tick(GaitType::TRIPOD, replay.stance());
        unloaded_group.tick(GaitType::TRIPOD, unloaded_group.stance());
    }
    require(unloaded_group.exchange.targets().recent_group_landing == std::array<bool, kNumLegs>{},
            "Missing raw contact at handback must withhold lift-first evidence");
    require(replay.exchange.targets().recent_group_landing == std::array{true, false, false, true, true, false},
            "Only the legs in the confirmed reload group should carry lift-first evidence");
    auto expired_group = replay;
    expired_group.time_us += static_cast<std::uint64_t>(replay.slot_s / (1.0 - gait.duty_factor) * 1e6);
    expired_group.tick(GaitType::TRIPOD, expired_group.stance());
    require(expired_group.exchange.targets().recent_group_landing == std::array<bool, kNumLegs>{},
            "Lift-first evidence must expire after one gait cycle");
    replay.tick(GaitType::WAVE, replay.stance());
    require(replay.exchange.targets().recent_group_landing == std::array<bool, kNumLegs>{},
            "Lift-first evidence must be discarded on leaving TRIPOD");

    replay = fixture();
    gait = departure(replay);
    replay.tick(GaitType::TRIPOD, gait);
    replay.time_us += 250'000;
    const auto expired = replay.tick(GaitType::TRIPOD, gait);
    require(expired.in_stance[donor] && !replay.exchange.targets().returns[donor].start_us &&
                !replay.exchange.targets().preserve_measured_support,
            "The preparation deadline must cancel the swing with no ordinary fallback");
    require(replay.tick(GaitType::TRIPOD, gait).in_stance[donor],
            "Cancellation must suppress the remainder of the same scheduled swing");
}

void checkCommandedStopRetainsActiveReturn() {
    const int donor = 4;
    Replay replay;
    replay.init(1, donor, 2);
    replay.reserve_measured_support = true;
    replay.retain_receiver_request = true;
    replay.robot.valid = true;
    replay.robot.has_body_twist_state = true;
    replay.robot.has_foot_contact_observation = true;
    replay.robot.has_foot_normal_impulse = true;
    replay.robot.foot_normal_impulse_ns.fill(3.0 * kDt);
    replay.slot_s = .500;

    auto gait = replay.stance();
    gait.phase[0] = .490;
    gait.phase[3] = .495;
    replay.tick(GaitType::WAVE, gait);
    Replay::planSwing(gait, donor, .501);
    require(replay.tick(GaitType::TRIPOD, gait).in_stance[donor],
            "Stop fixture needs a measured reservation");
    replay.robot.foot_normal_impulse_ns[donor] = .5 * kDt;
    replay.tick(GaitType::TRIPOD, gait);
    replay.tick(GaitType::TRIPOD, gait);
    require(!replay.tick(GaitType::TRIPOD, gait).in_stance[donor] &&
                replay.exchange.targets().returns[donor].compact,
            "Stop fixture needs an airborne measured return");
    const auto start_us = replay.exchange.targets().returns[donor].start_us;
    require(start_us != 0, "Stop fixture needs a started return command");

    const std::uint64_t stop_us = replay.time_us + 5'000;
    replay.exchange.reset(stop_us);
    require(replay.exchange.ownsActiveReturn() &&
                replay.exchange.returnOwnership() == TripodSupportExchange::ReturnOwnership::Stop,
            "STAND must hand ownership to the active return");
    require(replay.exchange.targets().return_owned &&
                replay.exchange.targets().preserve_measured_support,
            "Stop ownership must drop travel demand and keep publishing returns");

    // Mimic the STAND scheduler: all feet reported in stance, but the stop
    // owner still advances the already-airborne descent.
    gait = replay.stance();
    replay.robot.foot_contacts[donor] = false;
    replay.robot.foot_normal_impulse_ns[donor] = 0.0;
    replay.robot.body_twist_state.body_trans_m.z = .144;
    const auto held = replay.tick(GaitType::TRIPOD, gait);
    require(replay.exchange.ownsActiveReturn(),
            "Stop ownership must survive the next control tick");
    require(replay.exchange.targets().returns[donor].start_us == start_us &&
                replay.exchange.targets().returns[donor].compact,
            "Commanded stop must keep the bounded descent instead of wiping it");
    require(held.in_stance[0] && held.in_stance[1] && held.in_stance[2] &&
                held.in_stance[3] && held.in_stance[5],
            "Stop ownership must inhibit new departures on supporting feet");
    require(!held.in_stance[donor],
            "The owned return leg must remain a swing command through STAND");

    replay.exchange.reset();
    require(!replay.exchange.ownsActiveReturn() &&
                !replay.exchange.targets().returns[donor].start_us,
            "A safety wipe must still clear stop ownership immediately");
}

void checkCommandChangeAndEventRetainActiveReturn() {
    const int donor = 4;
    auto launch = [&] {
        Replay replay;
        replay.init(1, donor, 2);
        replay.reserve_measured_support = true;
        replay.retain_receiver_request = true;
        replay.robot.valid = true;
        replay.robot.has_body_twist_state = true;
        replay.robot.has_foot_contact_observation = true;
        replay.robot.has_foot_normal_impulse = true;
        replay.robot.foot_normal_impulse_ns.fill(3.0 * kDt);
        replay.slot_s = .500;
        auto gait = replay.stance();
        gait.phase[0] = .490;
        gait.phase[3] = .495;
        replay.tick(GaitType::WAVE, gait);
        Replay::planSwing(gait, donor, .501);
        require(replay.tick(GaitType::TRIPOD, gait).in_stance[donor],
                "Reversal fixture needs a measured reservation");
        replay.robot.foot_normal_impulse_ns[donor] = .5 * kDt;
        replay.tick(GaitType::TRIPOD, gait);
        replay.tick(GaitType::TRIPOD, gait);
        require(!replay.tick(GaitType::TRIPOD, gait).in_stance[donor] &&
                    replay.exchange.targets().returns[donor].compact,
                "Reversal fixture needs an airborne measured return");
        return replay;
    };

    {
        auto replay = launch();
        const auto start_us = replay.exchange.targets().returns[donor].start_us;
        require(replay.exchange.retainActiveReturns(
                    replay.time_us + 5'000, TripodSupportExchange::ReturnOwnership::CommandChange),
                "A reversal must retain an airborne return");
        require(replay.exchange.ownsActiveReturn() &&
                    replay.exchange.returnOwnership() ==
                        TripodSupportExchange::ReturnOwnership::CommandChange &&
                    replay.exchange.targets().return_owned &&
                    !replay.exchange.targets().preserve_measured_support,
                "Reversal ownership keeps body demand while inhibiting new departures");
        auto gait = replay.stance();
        Replay::planSwing(gait, 0, .55);
        replay.robot.foot_contacts[donor] = false;
        replay.robot.foot_normal_impulse_ns[donor] = 0.0;
        replay.robot.body_twist_state.body_trans_m.z = .144;
        const auto held = replay.tick(GaitType::TRIPOD, gait);
        require(replay.exchange.targets().returns[donor].start_us == start_us &&
                    replay.exchange.targets().returns[donor].compact,
                "Reversal must keep the bounded descent");
        require(held.in_stance[0],
                "Reversal ownership must inhibit a newly scheduled departure");
        require(!held.in_stance[donor],
                "The owned return leg must remain a swing command through reversal");
    }

    {
        auto replay = launch();
        const auto start_us = replay.exchange.targets().returns[donor].start_us;
        // Drop the evidence that usableMeasuredSupport requires. prepare must
        // promote the airborne return to event ownership instead of wiping it.
        replay.robot.has_foot_normal_impulse = false;
        auto gait = replay.stance();
        replay.robot.foot_contacts[donor] = false;
        replay.robot.body_twist_state.body_trans_m.z = .144;
        const auto held = replay.tick(GaitType::TRIPOD, gait);
        require(replay.exchange.ownsActiveReturn() &&
                    replay.exchange.returnOwnership() == TripodSupportExchange::ReturnOwnership::Event,
                "Evidence loss mid-flight must become an event-triggered handoff");
        require(replay.exchange.targets().returns[donor].start_us == start_us &&
                    replay.exchange.targets().returns[donor].compact &&
                    !replay.exchange.targets().preserve_measured_support,
                "Event ownership keeps the bounded descent without zeroing travel");
        require(!held.in_stance[donor],
                "Event ownership must keep commanding the owned return");
    }
}

// H4-style short restored window at the exchange layer: fork one airborne
// measured return into uninterrupted / stop / reverse / wipe branches and
// compare ownership, travel demand, departure inhibition and return continuity.
void checkPairedStopAndReversalTimingComparison() {
    const int donor = 4;
    constexpr int kWindowTicks = 8;
    auto launch = [&] {
        Replay replay;
        replay.init(1, donor, 2);
        replay.reserve_measured_support = true;
        replay.retain_receiver_request = true;
        replay.robot.valid = true;
        replay.robot.has_body_twist_state = true;
        replay.robot.has_foot_contact_observation = true;
        replay.robot.has_foot_normal_impulse = true;
        replay.robot.foot_normal_impulse_ns.fill(3.0 * kDt);
        replay.slot_s = .500;
        auto gait = replay.stance();
        gait.phase[0] = .490;
        gait.phase[3] = .495;
        replay.tick(GaitType::WAVE, gait);
        Replay::planSwing(gait, donor, .501);
        require(replay.tick(GaitType::TRIPOD, gait).in_stance[donor],
                "Paired timing fixture needs a measured reservation");
        replay.robot.foot_normal_impulse_ns[donor] = .5 * kDt;
        replay.tick(GaitType::TRIPOD, gait);
        replay.tick(GaitType::TRIPOD, gait);
        require(!replay.tick(GaitType::TRIPOD, gait).in_stance[donor] &&
                    replay.exchange.targets().returns[donor].compact,
                "Paired timing fixture needs an airborne measured return");
        return replay;
    };
    auto advance_flight = [&](Replay& replay, bool schedule_competing_departure) {
        auto gait = replay.stance();
        if (schedule_competing_departure) Replay::planSwing(gait, 0, .55);
        replay.robot.foot_contacts[donor] = false;
        replay.robot.foot_normal_impulse_ns[donor] = 0.0;
        replay.robot.body_twist_state.body_trans_m.z = .144;
        return replay.tick(GaitType::TRIPOD, gait);
    };

    auto uninterrupted = launch();
    auto stopped = uninterrupted;
    auto reversed = uninterrupted;
    auto wiped = uninterrupted;
    const auto fork_us = uninterrupted.time_us;
    const auto start_us = uninterrupted.exchange.targets().returns[donor].start_us;
    require(start_us != 0, "Paired timing fork needs a started return");

    stopped.exchange.reset(fork_us + 5'000);
    require(stopped.exchange.ownsActiveReturn() &&
                stopped.exchange.returnOwnership() == TripodSupportExchange::ReturnOwnership::Stop &&
                stopped.exchange.targets().preserve_measured_support,
            "Stop branch zeros travel while owning the descent");
    require(reversed.exchange.retainActiveReturns(
                fork_us + 5'000, TripodSupportExchange::ReturnOwnership::CommandChange) &&
                reversed.exchange.returnOwnership() ==
                    TripodSupportExchange::ReturnOwnership::CommandChange &&
                !reversed.exchange.targets().preserve_measured_support,
            "Reverse branch keeps body demand under CommandChange ownership");
    wiped.exchange.reset();
    require(!wiped.exchange.ownsActiveReturn() &&
                !wiped.exchange.targets().returns[donor].start_us,
            "Legacy wipe branch must clear the airborne return at the fork");

    for (int tick = 0; tick < kWindowTicks; ++tick) {
        const auto free = advance_flight(uninterrupted, true);
        const auto held_stop = advance_flight(stopped, true);
        const auto held_reverse = advance_flight(reversed, true);
        advance_flight(wiped, true);

        require(!free.in_stance[donor] &&
                    uninterrupted.exchange.targets().returns[donor].start_us == start_us,
                "Uninterrupted branch must keep commanding the same return");
        require(!uninterrupted.exchange.ownsActiveReturn(),
                "Uninterrupted branch must not enter return ownership");
        require(held_stop.in_stance[0],
                "Stop ownership must inhibit a newly scheduled departure");
        require(!held_stop.in_stance[donor] &&
                    stopped.exchange.targets().returns[donor].start_us == start_us &&
                    stopped.exchange.targets().preserve_measured_support,
                "Stop branch must keep the bounded descent and zero travel");
        require(held_reverse.in_stance[0],
                "Reverse ownership must inhibit a newly scheduled departure");
        require(!held_reverse.in_stance[donor] &&
                    reversed.exchange.targets().returns[donor].start_us == start_us &&
                    !reversed.exchange.targets().preserve_measured_support,
                "Reverse branch must keep the bounded descent without zeroing travel");
        require(!wiped.exchange.targets().returns[donor].start_us,
                "Wipe branch must stay empty through the comparison window");
    }

    require(uninterrupted.exchange.targets().returns[donor].start_us == start_us &&
                stopped.exchange.targets().returns[donor].start_us == start_us &&
                reversed.exchange.targets().returns[donor].start_us == start_us,
            "Paired stop and reverse must preserve the same return start as the uninterrupted branch");
    require(stopped.exchange.ownsActiveReturn() && reversed.exchange.ownsActiveReturn(),
            "Ownership must survive the short restored timing window");

    // Holding STAND for many ticks must not re-arm or drop ownership.
    require(stopped.exchange.retainActiveReturns(
                fork_us + 50'000, TripodSupportExchange::ReturnOwnership::Stop),
            "A repeated Stop retain must stay armed while the return is active");
    require(stopped.exchange.returnOwnership() == TripodSupportExchange::ReturnOwnership::Stop &&
                stopped.exchange.targets().returns[donor].start_us == start_us,
            "Idempotent Stop retain must keep the same bounded descent");

    // H4 nearby timing: stop one control tick early and one tick late must
    // still own the same return start and inhibit competing departures.
    for (const std::int64_t offset_us : {-5'000, 5'000}) {
        auto nearby = launch();
        const auto nearby_start = nearby.exchange.targets().returns[donor].start_us;
        require(nearby_start == start_us, "Nearby timing forks must share the same return start");
        nearby.exchange.reset(static_cast<std::uint64_t>(
            static_cast<std::int64_t>(nearby.time_us) + offset_us));
        require(nearby.exchange.ownsActiveReturn() &&
                    nearby.exchange.returnOwnership() == TripodSupportExchange::ReturnOwnership::Stop &&
                    nearby.exchange.targets().preserve_measured_support,
                "Nearby stop timing must still take Stop ownership");
        for (int tick = 0; tick < kWindowTicks; ++tick) {
            const auto held = advance_flight(nearby, true);
            require(held.in_stance[0],
                    "Nearby stop timing must inhibit a newly scheduled departure");
            require(!held.in_stance[donor] &&
                        nearby.exchange.targets().returns[donor].start_us == nearby_start &&
                        nearby.exchange.targets().preserve_measured_support,
                    "Nearby stop timing must keep the same bounded descent");
        }
        require(nearby.exchange.ownsActiveReturn(),
                "Nearby stop ownership must survive the short restored window");
    }
}

// H4 retain-gate / noninterference at the exchange layer: same WAVE→TRIPOD
// departure schedule with and without measured reservation. The paired target
// holds the donor until consecutive unload proof; the passing comparison never
// engages reservation ownership and progresses the ordinary swing.
void checkPairedRetainGateNoninterferenceComparison() {
    const int donor = 4;
    constexpr int kWindowTicks = 8;
    auto launch = [&](bool reserve_measured) {
        Replay replay;
        replay.init(1, donor, 2);
        replay.reserve_measured_support = reserve_measured;
        replay.retain_receiver_request = true;
        replay.robot.valid = true;
        replay.robot.has_body_twist_state = true;
        replay.robot.has_foot_contact_observation = true;
        replay.robot.has_foot_normal_impulse = true;
        replay.robot.foot_normal_impulse_ns.fill(3.0 * kDt);
        replay.slot_s = .500;
        auto gait = replay.stance();
        gait.phase[0] = .490;
        gait.phase[3] = .495;
        replay.tick(GaitType::WAVE, gait);
        Replay::planSwing(gait, donor, .501);
        return std::pair{std::move(replay), gait};
    };

    auto target_pair = launch(true);
    auto comparison_pair = launch(false);
    auto& target = target_pair.first;
    auto& comparison = comparison_pair.first;
    auto target_gait = target_pair.second;
    auto comparison_gait = comparison_pair.second;

    const auto held = target.tick(GaitType::TRIPOD, target_gait);
    const auto free = comparison.tick(GaitType::TRIPOD, comparison_gait);
    require(held.in_stance[donor] && target.exchange.targets().preserve_measured_support &&
                target.exchange.targets().measured_plants_world[donor] &&
                !target.exchange.targets().returns[donor].start_us &&
                !target.exchange.ownsActiveReturn(),
            "Paired target retain gate must plant the donor before measured unload proof");
    // Without measured reservation the schedule is free to leave stance. That is
    // noninterference: no plant, no preserve flag, no owned return, no compact
    // measured descent — the handoff path never triggers.
    require(!free.in_stance[donor] && !comparison.exchange.targets().preserve_measured_support &&
                !comparison.exchange.targets().measured_plants_world[donor] &&
                !comparison.exchange.targets().returns[donor].start_us &&
                !comparison.exchange.targets().returns[donor].compact &&
                !comparison.exchange.ownsActiveReturn(),
            "Passing comparison must leave stance without engaging measured handoff");

    // One unload sample is insufficient on the target; comparison stays free.
    target.robot.foot_normal_impulse_ns[donor] = .5 * kDt;
    comparison.robot.foot_contacts[donor] = false;
    comparison.robot.foot_normal_impulse_ns[donor] = 0.0;
    comparison.robot.body_twist_state.body_trans_m.z = .144;
    require(target.tick(GaitType::TRIPOD, target_gait).in_stance[donor] &&
                !target.exchange.targets().returns[donor].start_us,
            "Paired target retain gate still holds after one unload sample");
    require(!comparison.tick(GaitType::TRIPOD, comparison_gait).in_stance[donor] &&
                !comparison.exchange.targets().returns[donor].start_us &&
                !comparison.exchange.ownsActiveReturn(),
            "Passing comparison must remain free of measured-return ownership");

    // Fresh second unload opens the retain gate on the target only.
    const auto released = target.tick(GaitType::TRIPOD, target_gait);
    require(!released.in_stance[donor] && target.exchange.targets().returns[donor].compact &&
                target.exchange.targets().returns[donor].start_us != 0 &&
                !target.exchange.ownsActiveReturn(),
            "Paired target must release once consecutive unload proof clears the retain gate");
    const auto target_start = target.exchange.targets().returns[donor].start_us;
    require(target_start > comparison.time_us - 5'000 * 2,
            "Paired target release must lag the comparison that never waited on retain");

    for (int tick = 0; tick < kWindowTicks; ++tick) {
        target.robot.foot_contacts[donor] = false;
        target.robot.foot_normal_impulse_ns[donor] = 0.0;
        target.robot.body_twist_state.body_trans_m.z = .144;
        comparison.robot.foot_contacts[donor] = false;
        comparison.robot.foot_normal_impulse_ns[donor] = 0.0;
        comparison.robot.body_twist_state.body_trans_m.z = .144;
        Replay::planSwing(target_gait, 0, .55);
        Replay::planSwing(comparison_gait, 0, .55);
        const auto target_flight = target.tick(GaitType::TRIPOD, target_gait);
        const auto comparison_flight = comparison.tick(GaitType::TRIPOD, comparison_gait);
        require(!target_flight.in_stance[donor] &&
                    target.exchange.targets().returns[donor].start_us == target_start &&
                    !target.exchange.ownsActiveReturn(),
                "Paired target must keep the released return without inventing ownership");
        require(!comparison_flight.in_stance[donor] &&
                    !comparison.exchange.targets().returns[donor].start_us &&
                    !comparison.exchange.ownsActiveReturn() &&
                    !comparison.exchange.targets().preserve_measured_support,
                "Passing comparison must stay free of measured-handoff ownership");
        require(!comparison_flight.in_stance[0],
                "Noninterference comparison must not inhibit ordinary competing departures");
    }
}

void checkTripodEntryPreview() {
    Replay replay;
    replay.init(2, 0, 4);
    replay.safety.inhibit_motion = false;
    replay.robot.valid = true;
    replay.robot.bus_ok = true;
    replay.robot.sample_id = 42;
    replay.robot.has_body_twist_state = true;
    replay.robot.has_foot_contact_observation = true;
    replay.robot.has_foot_normal_impulse = true;
    replay.robot.foot_normal_impulse_ns.fill(3.0 * kDt);
    auto raw = replay.robot.foot_contacts;
    TripodSupportExchange::Sample sample{replay.robot, replay.safety, replay.geometry, GaitType::TRIPOD,
        replay.time_us, kDt, true, true, true, &raw, 2};
    auto gait = replay.stance();
    const auto preferred = TripodSupportExchange::previewEntrySupport(sample, gait);
    constexpr unsigned landed_group = (1u << 1) | (1u << 2) | (1u << 5);
    require(preferred && preferred->receiving_mask == landed_group && preferred->first_donor == 0,
            "Prefer a measured receiving tripod that retains the last landed foot");

    replay.robot.foot_normal_impulse_ns[1] = .5 * kDt;
    const auto other = TripodSupportExchange::previewEntrySupport(sample, gait);
    constexpr unsigned alternate = (1u << 0) | (1u << 3) | (1u << 4);
    require(other && other->receiving_mask == alternate && other->first_donor == 1 &&
            (other->loaded_triangles & (std::uint64_t{1} << alternate)),
            "A lightly loaded leg disqualifies its tripod and can become the first donor");

    raw[1] = false;
    require(!TripodSupportExchange::previewEntrySupport(sample, gait),
            "A foot missing raw contact may still own flight and cannot take part in entry");
    raw[1] = true;
    replay.robot.foot_normal_impulse_ns[2] = 0;
    require(!TripodSupportExchange::previewEntrySupport(sample, gait),
            "A previous touchdown cannot substitute for current load on that foot");
}

void checkOwnedWaveLandingSeedsTripodReception() {
    for (const bool raw_contact : {false, true}) {
        Replay replay;
        replay.init(2, 0, 4);
        replay.retain_receiver_request = true;
        replay.reserve_tripod_group = true;
        replay.robot.foot_normal_impulse_ns.fill(2.0 * kDt);
        auto gait = replay.stance();
        replay.tick(GaitType::WAVE, gait);
        replay.completed_staged_wave_leg = replay.anchor;
        if (!raw_contact) replay.raw_contact_removed_leg = replay.anchor;
        Replay::planSwing(gait, replay.receiver, .56);
        const auto entered = replay.tick(GaitType::TRIPOD, gait, false);
        require(entered.stability_hold_stance[replay.receiver] == raw_contact,
                "Owned WAVE touchdown starts reception only with fresh loaded contact");
    }
}

}

int main() {
    checkOwnedWaveLandingSeedsTripodReception();
    checkTripodEntryPreview();
    checkRecordedReturnSupport();
    checkMeasuredReservation();
    checkCommandedStopRetainsActiveReturn();
    checkCommandChangeAndEventRetainActiveReturn();
    checkPairedStopAndReversalTimingComparison();
    checkPairedRetainGateNoninterferenceComparison();
    Replay replay;
    replay.init(2, 0, 4);
    replay.finishAndCheckFollowingRelease();
    replay.init(5, 1, 0);
    replay.finishAndCheckFollowingRelease();

    replay.init(2, 0, 4);
    auto gait = replay.reserve(false);
    const auto blocked = replay.tick(GaitType::TRIPOD, gait, true, true, false);
    require(blocked.in_stance[0] && !replay.exchange.targets().returns[0].start_us,
            "A stale preview must preserve stance until a return fits");
    replay.tick(GaitType::TRIPOD, gait);
    replay.tick(GaitType::TRIPOD, gait);
    require(replay.exchange.targets().returns[0].start_us,
            "A fresh feasible preview can recover the held departure");

    replay.init(2, 0, 4);
    gait = replay.reserve();
    replay.tick(GaitType::TRIPOD, gait);
    require(replay.exchange.targets().returns[0].start_us, "Missed-lift trial did not start");
    for (int i = 0; i < static_cast<int>(replay.slot_s/kDt); ++i) {
        replay.tick(GaitType::TRIPOD, gait);
    }
    require(replay.previous.in_stance[0] && !replay.exchange.targets().returns[0].start_us,
            "A missed lift retires its swing target and holds the grounded foot");

    replay.init(2, 0, 4);
    gait = replay.reserve();
    replay.tick(GaitType::TRIPOD, gait);
    require(replay.exchange.targets().returns[0].start_us, "Observation-loss trial did not start");
    replay.robot.joint_state_quality[0].source = JointStateSource::CommandEcho;
    replay.tick(GaitType::TRIPOD, gait);
    require(!replay.exchange.targets().returns[0].start_us, "Observation loss must clear the timed command");

    replay.init(2, 0, 4);
    gait = replay.reserve();
    replay.tick(GaitType::TRIPOD, gait);
    require(replay.exchange.targets().returns[0].start_us, "Timeout trial did not start");
    replay.robot.foot_contacts[0] = false;
    replay.time_us += 1'000'000;
    replay.tick(GaitType::TRIPOD, gait);
    require(!replay.exchange.targets().returns[0].start_us, "An expired return must clear the timed command");
    replay.time_us = 10'000;
    replay.tick(GaitType::TRIPOD, gait);
    require(!replay.exchange.targets().returns[0].start_us, "A rewound clock must retire the exchange");

    Replay pending;
    pending.init(3, 0, 4);
    pending.retain_receiver_request = true;
    gait = pending.stance();
    pending.tick(GaitType::WAVE, gait);
    Replay::planSwing(gait, pending.anchor, .75);
    pending.tick(GaitType::WAVE, gait);
    pending.robot.foot_contacts[pending.anchor] = false;
    pending.robot.body_twist_state.body_trans_m.z = .144;
    pending.tick(GaitType::TRIPOD, gait);
    pending.tick(GaitType::TRIPOD, gait);
    gait = pending.stance();
    Replay::planSwing(gait, pending.receiver, .53);
    require(pending.tick(GaitType::TRIPOD, gait).in_stance[pending.receiver],
            "The receiver must stay planted while the previous anchor is still airborne");
    pending.robot.foot_contacts[pending.anchor] = true;
    pending.robot.body_twist_state.body_trans_m.z = .14;
    Replay::planSwing(gait, pending.receiver, .54);
    require(pending.tick(GaitType::TRIPOD, gait).in_stance[pending.receiver],
            "One anchor contact sample must not release the queued receiver");
    Replay::planSwing(gait, pending.receiver, .55);
    const auto released = pending.tick(GaitType::TRIPOD, gait);
    require(!released.in_stance[pending.receiver] &&
                std::abs(released.phase[pending.receiver] - .53) < 1e-9,
            "The queued receiver must retain its original swing phase once anchor contact is confirmed");

    Replay rewind;
    rewind.init(3, 0, 4);
    rewind.retain_receiver_request = true;
    gait = rewind.stance();
    gait.phase[rewind.next] = .001;
    rewind.tick(GaitType::WAVE, gait);
    Replay::planSwing(gait, rewind.next, .999);
    require(rewind.tick(GaitType::TRIPOD, gait).in_stance[rewind.next],
            "A backwards phase wrap must preserve a measured plant");
    Replay::planSwing(gait, rewind.next, .98);
    require(rewind.tick(GaitType::TRIPOD, gait).in_stance[rewind.next],
            "Retain the plant while the blended phase is still in late swing");
    rewind.robot.foot_contacts[rewind.next] = false;
    require(rewind.tick(GaitType::TRIPOD, gait).in_stance[rewind.next],
            "A contact flicker at the same height must preserve the plant");
    rewind.robot.body_twist_state.body_trans_m.z = .144;
    require(!rewind.tick(GaitType::TRIPOD, gait).in_stance[rewind.next],
            "A phase wrap hold must stop after measured clearance");

    const auto replay_early_support_edge = [](bool receiver_recovers) {
        // Start with one completed return, then create another support conflict
        // from measured contacts and use the production support checker.
        Replay conflict;
        conflict.init(2, 0, 4);
        conflict.finishAndCheckFollowingRelease();
        conflict.init(2, 0, 4);
        conflict.check_measured_support = true;
        conflict.retain_receiver_request = true;
        conflict.slot_s = .640;
        conflict.robot.valid = true;
        conflict.robot.has_foot_contact_observation = true;
        conflict.robot.has_foot_normal_impulse = true;
        auto gait = conflict.stance();
        conflict.tick(GaitType::WAVE, gait);
        Replay::planSwing(gait, conflict.anchor, .75);
        conflict.tick(GaitType::WAVE, gait);
        conflict.robot.foot_contacts[conflict.anchor] = false;
        conflict.robot.body_twist_state.body_trans_m.z = .144;
        conflict.tick(GaitType::TRIPOD, gait);
        conflict.tick(GaitType::TRIPOD, gait);
        conflict.robot.foot_contacts.fill(false);
        for (int leg : {conflict.anchor, conflict.receiver, conflict.held}) {
            conflict.robot.foot_contacts[leg] = true;
        }
        conflict.robot.body_twist_state.body_trans_m.z = .14;
        gait = conflict.stance();
        conflict.tick(GaitType::TRIPOD, gait);
        conflict.tick(GaitType::TRIPOD, gait);
        Replay::planSwing(gait, conflict.receiver, .54);
        gait.phase[conflict.held] = .49;
        for (int tick = 0; tick < 6; ++tick) {
            if (tick == 4) {
                Replay::planSwing(gait, conflict.held, .53);
            }
            if (tick == 5 && receiver_recovers) {
                conflict.robot.foot_contacts.fill(true);
            }
            const auto observed = conflict.tick(GaitType::TRIPOD, gait);
            if (tick == 5 && receiver_recovers) {
                require(observed.support_liftoff_safe_to_lift[conflict.receiver] &&
                            !observed.in_stance[conflict.held],
                        "A fresh receiver authorization must leave the existing support hold with stability");
                return;
            }
            require(!observed.support_liftoff_safe_to_lift[conflict.receiver] &&
                        observed.stability_hold_stance[conflict.receiver],
                    "The receiver must wait when removing it leaves only two measured supports");
            if (tick == 4) {
                require(!observed.in_stance[conflict.held] && observed.stability_hold_stance[conflict.held],
                        "Stability must keep the early departure planted during the receiver's dwell");
            }
        }
        // Match the archived timing. R3 becomes due 20 ms into the
        // wait, and L2 does not regain support authorization until 50 ms.
        for (int tick = 6; tick < 10; ++tick) {
            const auto borrowed = conflict.tick(GaitType::TRIPOD, gait);
            require(!borrowed.in_stance[conflict.held] && borrowed.stability_hold_stance[conflict.held] &&
                        conflict.exchange.targets().preview_requested[conflict.held],
                    "Keep R3 planted during the measured-support wait without resetting its planned swing");
        }
        conflict.robot.foot_contacts.fill(true);
        conflict.robot.foot_contacts[conflict.receiver] = false;
        conflict.robot.body_twist_state.body_trans_m.z = .144;
        conflict.tick(GaitType::TRIPOD, gait);
        conflict.tick(GaitType::TRIPOD, gait);
        conflict.tick(GaitType::TRIPOD, gait);
        const auto& return_target = conflict.exchange.targets().returns[conflict.held];
        require(return_target.start_us != 0 && return_target.compact.has_value(),
                "Measured touchdown elsewhere must start the fitted compact return");
        const auto& command = *return_target.compact;
        const auto& geo = conflict.geometry.legGeometry[conflict.held];
        const auto entry = swingJointTravelTime(conflict.issued.leg_states[conflict.held], command.current, geo, 1.0);
        const auto step = swingJointTravelTime(command.current, command.next, geo, 1.0);
        require(entry && *entry < 1e-9 && step && *step <= kDt + 1e-9,
                "The compact return must start at the issued joints and respect the first tick's slew");
        gait = conflict.stance();
        conflict.robot.foot_contacts[conflict.held] = false;
        conflict.robot.body_twist_state.body_trans_m.z = .149;
        for (int i = 0; i < static_cast<int>(conflict.slot_s / kDt); ++i) conflict.tick(GaitType::TRIPOD, gait);
        conflict.robot.foot_contacts[conflict.held] = true;
        conflict.robot.body_twist_state.body_trans_m.z = .14;
        conflict.tick(GaitType::TRIPOD, gait);
        conflict.tick(GaitType::TRIPOD, gait);
        require(conflict.exchange.targets().returns[conflict.held].start_us,
                "Touch without load cannot close the compact return");
        conflict.robot.foot_normal_impulse_ns[conflict.held] = 2.0 * kDt;
        conflict.tick(GaitType::TRIPOD, gait);
        conflict.repeat_observation = true;
        conflict.tick(GaitType::TRIPOD, gait);
        require(conflict.exchange.targets().returns[conflict.held].start_us,
                "Reusing a loaded observation cannot supply the second touchdown sample");
        conflict.repeat_observation = false;
        const auto landed = conflict.tick(GaitType::TRIPOD, gait);
        require(landed.in_stance[conflict.held] && !conflict.exchange.targets().returns[conflict.held].start_us,
                "Two fresh loaded observations must close the compact return");
        conflict.robot.foot_contacts.fill(true);
        Replay::planSwing(gait, conflict.next, .53);
        const auto following = conflict.tick(GaitType::TRIPOD, gait);
        require(!following.in_stance[conflict.next] && following.support_liftoff_safe_to_lift[conflict.next],
                "The support checker must allow the next departure after the loaded return");
    };
    replay_early_support_edge(true);
    replay_early_support_edge(false);
}
