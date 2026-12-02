#include "nav_terrain_observation.hpp"

#include <algorithm>
#include <cmath>

namespace nav_terrain {
namespace {

bool isFinite(double v) {
    return std::isfinite(v);
}

double referenceZ(const ReferenceTerrain& ref, double x_m) {
    switch (ref.kind) {
        case TerrainKind::Plane:
            return ref.plane_z_m;
        case TerrainKind::Slope:
            return ref.plane_z_m + x_m * std::tan(ref.slope_rad);
        case TerrainKind::Edge:
            return x_m >= ref.edge_x_m ? (ref.plane_z_m - ref.edge_drop_m) : ref.plane_z_m;
        case TerrainKind::LowObstacle: {
            if (std::abs(x_m - ref.obstacle_x_m) <= ref.obstacle_half_width_m) {
                return ref.plane_z_m + ref.obstacle_height_m;
            }
            return ref.plane_z_m;
        }
        case TerrainKind::MissingReturns:
        case TerrainKind::Unknown:
            return ref.plane_z_m;
    }
    return ref.plane_z_m;
}

TerrainKind inferKind(const ObservationSet& obs, const ReferenceTerrain& reference) {
    if (obs.count <= 0) {
        return TerrainKind::Unknown;
    }
    int valid = 0;
    for (int i = 0; i < obs.count; ++i) {
        if (obs.samples[static_cast<std::size_t>(i)].valid) {
            ++valid;
        }
    }
    const double unknown = 1.0 - (static_cast<double>(valid) / static_cast<double>(obs.count));
    if (unknown >= 0.5 - kEpsM) {
        return TerrainKind::MissingReturns;
    }

    // Compare valid samples to candidate surfaces; pick the reference kind if it fits.
    double max_abs_err = 0.0;
    int compared = 0;
    for (int i = 0; i < obs.count; ++i) {
        const auto& s = obs.samples[static_cast<std::size_t>(i)];
        if (!s.valid || !isFinite(s.z_m)) {
            continue;
        }
        const double expect = referenceZ(reference, s.x_m);
        max_abs_err = std::max(max_abs_err, std::abs(s.z_m - expect));
        ++compared;
    }
    if (compared == 0) {
        return TerrainKind::MissingReturns;
    }
    const double tol = std::max(3.0 * reference.sigma_z_m, 0.01);
    if (max_abs_err <= tol) {
        return reference.kind == TerrainKind::Unknown ? TerrainKind::Plane : reference.kind;
    }
    return TerrainKind::Unknown;
}

}  // namespace

const char* terrainKindName(TerrainKind kind) {
    switch (kind) {
        case TerrainKind::Plane:
            return "plane";
        case TerrainKind::Slope:
            return "slope";
        case TerrainKind::Edge:
            return "edge";
        case TerrainKind::LowObstacle:
            return "low_obstacle";
        case TerrainKind::MissingReturns:
            return "missing_returns";
        case TerrainKind::Unknown:
            return "unknown";
    }
    return "unknown";
}

const char* freshnessName(Freshness freshness) {
    switch (freshness) {
        case Freshness::Fresh:
            return "fresh";
        case Freshness::Stale:
            return "stale";
        case Freshness::Unknown:
            return "unknown";
    }
    return "unknown";
}

ObservationSet synthesize(const ReferenceTerrain& reference,
                          std::uint64_t capture_time_us,
                          int sample_count) {
    ObservationSet out;
    out.capture_time_us = capture_time_us;
    const int n = std::clamp(sample_count, 1, kMaxSamples);
    out.count = n;
    const int missing_n = static_cast<int>(std::lround(reference.missing_fraction * n));
    for (int i = 0; i < n; ++i) {
        TerrainSample s;
        // Sample along +X in [0, 0.20] m at y=0.
        s.x_m = (n == 1) ? 0.0 : (0.20 * static_cast<double>(i) / static_cast<double>(n - 1));
        s.y_m = 0.0;
        s.sigma_z_m = reference.sigma_z_m;
        s.time_us = capture_time_us;
        const bool force_missing =
            (reference.kind == TerrainKind::MissingReturns && i < missing_n) ||
            (reference.kind != TerrainKind::MissingReturns &&
             reference.missing_fraction > kEpsM && i < missing_n);
        if (force_missing) {
            s.valid = false;
            s.z_m = kNaN;
        } else {
            s.valid = true;
            s.z_m = referenceZ(reference, s.x_m);
        }
        out.samples[static_cast<std::size_t>(i)] = s;
    }
    return out;
}

TerrainPatch summarize(const ObservationSet& obs, std::uint64_t now_us, double stale_timeout_s) {
    TerrainPatch patch;
    patch.sensor_authority = false;
    patch.total_sample_count = obs.count;
    patch.observation_time_us = obs.capture_time_us;

    int valid = 0;
    double sum_z = 0.0;
    double sum_var = 0.0;
    for (int i = 0; i < obs.count; ++i) {
        const auto& s = obs.samples[static_cast<std::size_t>(i)];
        if (!s.valid || !isFinite(s.z_m)) {
            continue;
        }
        sum_z += s.z_m;
        sum_var += s.sigma_z_m * s.sigma_z_m;
        ++valid;
    }
    patch.valid_sample_count = valid;
    patch.unknown_fraction =
        obs.count > 0 ? 1.0 - (static_cast<double>(valid) / static_cast<double>(obs.count)) : 1.0;
    if (valid > 0) {
        patch.ground_z_m = sum_z / static_cast<double>(valid);
        patch.uncertainty_z_m = std::sqrt(sum_var / static_cast<double>(valid));
    } else {
        patch.ground_z_m = kNaN;
        patch.uncertainty_z_m = kNaN;
    }

    if (obs.capture_time_us == 0 || now_us < obs.capture_time_us) {
        patch.freshness = Freshness::Unknown;
    } else {
        const double age_s =
            static_cast<double>(now_us - obs.capture_time_us) * 1e-6;
        patch.freshness = (age_s > stale_timeout_s) ? Freshness::Stale : Freshness::Fresh;
    }

    if (patch.unknown_fraction >= 0.5 - kEpsM) {
        patch.kind = TerrainKind::MissingReturns;
    } else if (valid == 0) {
        patch.kind = TerrainKind::Unknown;
    } else {
        patch.kind = TerrainKind::Plane;  // summarize alone; classify refines kind
    }
    return patch;
}

Classification classify(const ObservationSet& obs,
                        const ReferenceTerrain& reference,
                        std::uint64_t now_us,
                        double stale_timeout_s) {
    const TerrainPatch patch = summarize(obs, now_us, stale_timeout_s);
    Classification out;
    out.sensor_authority = false;
    out.ground_z_m = patch.ground_z_m;
    out.uncertainty_z_m = patch.uncertainty_z_m;
    out.unknown_fraction = patch.unknown_fraction;
    out.freshness = patch.freshness;
    out.kind = inferKind(obs, reference);

    if (out.freshness == Freshness::Stale) {
        out.matches_reference = false;
        out.detail = "observation stale; no sensor authority";
        return out;
    }
    if (out.kind == TerrainKind::MissingReturns &&
        reference.kind == TerrainKind::MissingReturns) {
        out.matches_reference = true;
        out.detail = "missing returns match reference";
        return out;
    }
    if (out.kind == reference.kind) {
        out.matches_reference = true;
        out.detail = "classified kind matches reference";
        return out;
    }
    out.matches_reference = false;
    out.detail = "classified kind disagrees with reference";
    return out;
}

Fixture makeFixture(FixtureId id) {
    Fixture fixture;
    fixture.id = id;
    fixture.capture_time_us = 1'000'000;
    fixture.query_time_us = 1'100'000;  // +0.1 s, fresh under 0.5 s timeout
    fixture.stale_timeout_s = kDefaultStaleTimeoutS;
    fixture.expect_match = true;
    fixture.expected_freshness = Freshness::Fresh;
    fixture.max_unknown_fraction = 0.49;

    switch (id) {
        case FixtureId::PlaneKnown:
            fixture.label = "plane_known";
            fixture.reference.kind = TerrainKind::Plane;
            fixture.reference.plane_z_m = 0.0;
            fixture.expected_kind = TerrainKind::Plane;
            break;
        case FixtureId::SlopeChange:
            fixture.label = "slope_change";
            fixture.reference.kind = TerrainKind::Slope;
            fixture.reference.plane_z_m = 0.0;
            fixture.reference.slope_rad = 0.15;  // ~8.6 deg
            fixture.expected_kind = TerrainKind::Slope;
            break;
        case FixtureId::EdgeDrop:
            fixture.label = "edge_drop";
            fixture.reference.kind = TerrainKind::Edge;
            fixture.reference.plane_z_m = 0.0;
            fixture.reference.edge_x_m = 0.10;
            fixture.reference.edge_drop_m = 0.04;
            fixture.expected_kind = TerrainKind::Edge;
            break;
        case FixtureId::LowObstacle:
            fixture.label = "low_obstacle";
            fixture.reference.kind = TerrainKind::LowObstacle;
            fixture.reference.plane_z_m = 0.0;
            fixture.reference.obstacle_x_m = 0.12;
            fixture.reference.obstacle_half_width_m = 0.03;
            fixture.reference.obstacle_height_m = 0.03;
            fixture.expected_kind = TerrainKind::LowObstacle;
            break;
        case FixtureId::MissingReturns:
            fixture.label = "missing_returns";
            fixture.reference.kind = TerrainKind::MissingReturns;
            fixture.reference.plane_z_m = 0.0;
            fixture.reference.missing_fraction = 0.75;
            fixture.expected_kind = TerrainKind::MissingReturns;
            fixture.max_unknown_fraction = 1.0;
            break;
        case FixtureId::StaleObservation:
            fixture.label = "stale_observation";
            fixture.reference.kind = TerrainKind::Plane;
            fixture.reference.plane_z_m = 0.0;
            fixture.capture_time_us = 1'000'000;
            fixture.query_time_us = 1'000'000 + 800'000;  // 0.8 s > 0.5 s
            fixture.expected_kind = TerrainKind::Plane;
            fixture.expect_match = false;
            fixture.expected_freshness = Freshness::Stale;
            break;
        case FixtureId::UnknownSpaceDominant:
            fixture.label = "unknown_space_dominant";
            fixture.reference.kind = TerrainKind::Plane;
            fixture.reference.plane_z_m = 0.0;
            fixture.reference.missing_fraction = 0.80;
            fixture.expected_kind = TerrainKind::MissingReturns;
            fixture.expect_match = false;  // reference says Plane; classify → MissingReturns
            fixture.max_unknown_fraction = 1.0;
            break;
    }
    return fixture;
}

}  // namespace nav_terrain
