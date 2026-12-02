#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string_view>

/** Pure simulated local-terrain observation model (roadmap §6.2).
 *
 * Represents ground estimates with uncertainty, observation time, and unknown
 * space. Fixtures synthesize matched observations for planes, slope changes,
 * edges, low obstacles, and missing returns. Sensor / ToF authority is never
 * granted here (`sensor_authority` stays false). No live LocalMap /
 * NavigationManager wiring.
 */
namespace nav_terrain {

constexpr int kMaxSamples = 32;
constexpr double kDefaultSigmaZM = 0.005;
constexpr double kDefaultStaleTimeoutS = 0.5;
constexpr double kEpsM = 1e-9;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

enum class TerrainKind {
    Plane,
    Slope,
    Edge,
    LowObstacle,
    MissingReturns,
    Unknown,
};

enum class FixtureId {
    PlaneKnown,
    SlopeChange,
    EdgeDrop,
    LowObstacle,
    MissingReturns,
    StaleObservation,
    UnknownSpaceDominant,
};

enum class Freshness { Fresh, Stale, Unknown };

struct TerrainSample {
    double x_m{0.0};
    double y_m{0.0};
    /** Measured world +Z (m); NaN when the return is missing. */
    double z_m{kNaN};
    double sigma_z_m{kDefaultSigmaZM};
    std::uint64_t time_us{0};
    bool valid{false};
};

struct ObservationSet {
    std::array<TerrainSample, kMaxSamples> samples{};
    int count{0};
    std::uint64_t capture_time_us{0};
};

/** Idealized reference surface used to synthesize matched observations. */
struct ReferenceTerrain {
    TerrainKind kind{TerrainKind::Plane};
    double plane_z_m{0.0};
    /** Slope about body +Y (rad): z = plane_z + x * tan(slope). */
    double slope_rad{0.0};
    /** Edge at x = edge_x_m; x >= edge drops by edge_drop_m. */
    double edge_x_m{0.10};
    double edge_drop_m{0.04};
    /** Low obstacle box centered at obstacle_x_m with height obstacle_height_m. */
    double obstacle_x_m{0.12};
    double obstacle_half_width_m{0.03};
    double obstacle_height_m{0.03};
    /** Fraction of samples forced missing (MissingReturns / unknown). */
    double missing_fraction{0.0};
    double sigma_z_m{kDefaultSigmaZM};
};

struct TerrainPatch {
    TerrainKind kind{TerrainKind::Unknown};
    double ground_z_m{0.0};
    double uncertainty_z_m{kDefaultSigmaZM};
    std::uint64_t observation_time_us{0};
    double unknown_fraction{1.0};
    int valid_sample_count{0};
    int total_sample_count{0};
    /** Always false in this slice — no sensor authority. */
    bool sensor_authority{false};
    Freshness freshness{Freshness::Unknown};
};

struct Classification {
    TerrainKind kind{TerrainKind::Unknown};
    bool matches_reference{false};
    double ground_z_m{0.0};
    double uncertainty_z_m{kDefaultSigmaZM};
    double unknown_fraction{1.0};
    Freshness freshness{Freshness::Unknown};
    bool sensor_authority{false};
    const char* detail{""};
};

struct Fixture {
    FixtureId id{};
    const char* label{""};
    ReferenceTerrain reference{};
    std::uint64_t capture_time_us{0};
    std::uint64_t query_time_us{0};
    double stale_timeout_s{kDefaultStaleTimeoutS};
    TerrainKind expected_kind{TerrainKind::Unknown};
    bool expect_match{true};
    Freshness expected_freshness{Freshness::Fresh};
    double max_unknown_fraction{1.0};
};

[[nodiscard]] ObservationSet synthesize(const ReferenceTerrain& reference,
                                        std::uint64_t capture_time_us,
                                        int sample_count = 16);
[[nodiscard]] TerrainPatch summarize(const ObservationSet& obs,
                                     std::uint64_t now_us,
                                     double stale_timeout_s = kDefaultStaleTimeoutS);
[[nodiscard]] Classification classify(const ObservationSet& obs,
                                      const ReferenceTerrain& reference,
                                      std::uint64_t now_us,
                                      double stale_timeout_s = kDefaultStaleTimeoutS);
[[nodiscard]] Fixture makeFixture(FixtureId id);
[[nodiscard]] const char* terrainKindName(TerrainKind kind);
[[nodiscard]] const char* freshnessName(Freshness freshness);

}  // namespace nav_terrain
