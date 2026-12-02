#pragma once

#include "nav_terrain_observation.hpp"

#include <cstdint>
#include <limits>
#include <string_view>

/** Pure terrain foothold admission (roadmap §6.3).
 *
 * Perception may propose a foothold from §6.2 terrain observations. Admission
 * requires known reach, modest height change, descent clearance, a reachable
 * backup or stop, and fresh contact confirmation. Disagreement between mapped
 * height and measured touchdown refuses before any sensor authority.
 *
 * Perception influences proposals; the measured owner retains release
 * authority. `sensor_authority` stays false. Fixtures / host-test only — no
 * live NavigationManager or MeasuredHandoff wiring.
 */
namespace nav_foothold_admit {

constexpr double kDefaultMaxModestHeightChangeM = 0.030;
constexpr double kDefaultMaxMapTouchdownDisagreeM = 0.015;
constexpr double kDefaultMinDescentClearanceM = 0.010;
constexpr double kDefaultMinReachMarginM = 0.0;
constexpr double kEpsM = 1e-9;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

enum class FixtureId {
    ModestHeightAdmit,
    StopFallbackAdmit,
    HeightTooLargeRefuse,
    OutOfReachRefuse,
    DescentClearanceRefuse,
    NoBackupOrStopRefuse,
    ContactNotFreshRefuse,
    MappedTouchdownDisagreeRefuse,
    TerrainUnknownRefuse,
    SensorAuthorityRequestRefuse,
};

enum class Verdict { Admit, Refuse, StopFallback };

enum class RefuseReason {
    None,
    HeightChangeTooLarge,
    OutOfReach,
    DescentClearanceInsufficient,
    NoBackupOrStop,
    ContactNotFresh,
    MappedTouchdownDisagree,
    TerrainUnknown,
    SensorAuthorityForbidden,
};

/** Perception-side foothold proposal (may come from §6.2 patch). */
struct PerceptionProposal {
    double touchdown_x_m{0.0};
    double touchdown_y_m{0.0};
    double mapped_height_z_m{0.0};
    double nominal_stance_z_m{0.0};
    double height_uncertainty_z_m{nav_terrain::kDefaultSigmaZM};
    nav_terrain::TerrainKind terrain_kind{nav_terrain::TerrainKind::Plane};
    double unknown_fraction{0.0};
    /** If true, admission refuses — this slice never grants sensor authority. */
    bool sensor_authority_requested{false};
    std::uint64_t proposal_id{0};
};

/** Measured-owner evidence used for admission / release gate. */
struct MeasuredOwnerEvidence {
    double reach_margin_m{0.0};
    double descent_clearance_m{0.020};
    double min_descent_clearance_m{kDefaultMinDescentClearanceM};
    bool backup_reachable{true};
    bool stop_available{true};
    bool contact_fresh{true};
    bool has_touchdown_measurement{false};
    double measured_touchdown_z_m{kNaN};
};

struct Limits {
    double max_modest_height_change_m{kDefaultMaxModestHeightChangeM};
    double max_map_touchdown_disagree_m{kDefaultMaxMapTouchdownDisagreeM};
    double min_reach_margin_m{kDefaultMinReachMarginM};
    double max_unknown_fraction{0.49};
};

struct Decision {
    Verdict verdict{Verdict::Refuse};
    RefuseReason reason{RefuseReason::None};
    bool perception_influenced{false};
    /** Always true in this slice. */
    bool release_authority_measured_owner{true};
    /** Always false in this slice. */
    bool sensor_authority{false};
    double height_change_m{0.0};
    double map_touchdown_error_m{kNaN};
    std::uint64_t proposal_id{0};
    const char* detail{""};
};

struct Fixture {
    FixtureId id{};
    const char* label{""};
    PerceptionProposal proposal{};
    MeasuredOwnerEvidence evidence{};
    Limits limits{};
    Verdict expected_verdict{Verdict::Refuse};
    RefuseReason expected_reason{RefuseReason::None};
};

[[nodiscard]] Decision evaluate(const PerceptionProposal& proposal,
                                const MeasuredOwnerEvidence& evidence,
                                const Limits& limits = {});
[[nodiscard]] Fixture makeFixture(FixtureId id);
[[nodiscard]] const char* verdictName(Verdict verdict);
[[nodiscard]] const char* refuseReasonName(RefuseReason reason);

}  // namespace nav_foothold_admit
