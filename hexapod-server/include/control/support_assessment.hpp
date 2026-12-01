#pragma once

#include "types.hpp"

#include <array>
#include <cstdint>

struct SupportPoint2 {
    double x{0.0};
    double y{0.0};
};

enum class SupportPointSource : std::uint8_t {
    Nominal = 0,
    JointFk = 1,
    AnchorFallback = 2,
};

/**
 * Layered support roles (Batch F). Hull membership uses load-bearing and
 * hold-protected only. Pending receivers never enlarge the polygon; they gate
 * contralateral same-row predecessor lifts when the membership screen is on.
 */
enum class SupportMembershipRole : std::uint8_t {
    None = 0,
    LoadBearing = 1,
    HoldProtected = 2,
    PendingReceiver = 3,
    Schedulable = 4,
};

struct SupportAssessment {
    std::array<bool, kNumLegs> effective_support{};
    /** Active support point set used by control. */
    std::array<SupportPoint2, kNumLegs> foot_xy_body_m{};
    std::array<SupportPoint2, kNumLegs> nominal_foot_xy_body_m{};
    std::array<SupportPoint2, kNumLegs> actual_foot_xy_body_m{};
    std::array<SupportPointSource, kNumLegs> support_point_source{};
    SupportPoint2 projected_com_xy_m{};
    double static_margin_m{0.0};
    double nominal_static_margin_m{0.0};
    double actual_static_margin_m{0.0};
    int support_count{0};
    int confirmed_support_count{0};
    int uncertain_support_count{0};
    int search_leg_count{0};
    int lost_candidate_count{0};
    int expected_touchdown_count{0};
    bool observations_available{false};
    bool all_support_confirmed{false};
    bool sparse_support{false};
    bool degraded_support{false};

    /** Opt-in layered membership fields (always filled; hull uses them only when screen on). */
    bool layered_membership_active{false};
    std::array<bool, kNumLegs> load_bearing{};
    std::array<bool, kNumLegs> hold_protected{};
    std::array<bool, kNumLegs> pending_receiver{};
    std::array<bool, kNumLegs> schedulable{};
    std::array<double, kNumLegs> pending_height_gap_m{};
    int load_bearing_count{0};
    int hold_protected_count{0};
    int pending_receiver_count{0};
    /** Legs that would falsely enlarge the hull if treated as planted (should be 0 when layered). */
    int false_member_count{0};
};

/** Contralateral same-row partner: RR↔RL, MR↔ML, FR↔FL (indices 0↔1, 2↔3, 4↔5). */
inline int contralateralSameRowPartner(const int leg) {
    if (leg < 0 || leg >= kNumLegs) {
        return -1;
    }
    return leg ^ 1;
}

bool waveSupportMembershipScreenEnabled();

SupportAssessment assessSupportState(const RobotState& est,
                                     const MotionIntent& intent,
                                     const GaitState& gait,
                                     const HexapodGeometry& geometry,
                                     const SafetyState& safety = {});

double supportPolygonClearanceExcludingLeg(const SupportAssessment& support,
                                           int excluded_leg,
                                           double margin_required_m,
                                           double inset_m);
