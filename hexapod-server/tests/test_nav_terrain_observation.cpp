#include "nav_terrain_observation.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string_view>

namespace {

using nav_terrain::FixtureId;
using nav_terrain::Freshness;
using nav_terrain::TerrainKind;

void check(bool condition, const char* message) {
    if (condition) {
        return;
    }
    std::cerr << "FAIL: " << message << '\n';
    std::exit(EXIT_FAILURE);
}

void testAllFixtures() {
    for (const auto id : {
             FixtureId::PlaneKnown,
             FixtureId::SlopeChange,
             FixtureId::EdgeDrop,
             FixtureId::LowObstacle,
             FixtureId::MissingReturns,
             FixtureId::StaleObservation,
             FixtureId::UnknownSpaceDominant,
         }) {
        const auto fixture = nav_terrain::makeFixture(id);
        check(fixture.label != nullptr && *fixture.label != '\0', "fixture label");
        const auto obs = nav_terrain::synthesize(
            fixture.reference, fixture.capture_time_us, 16);
        check(obs.count == 16, "sixteen samples");
        const auto cls = nav_terrain::classify(
            obs, fixture.reference, fixture.query_time_us, fixture.stale_timeout_s);
        check(cls.sensor_authority == false, "no sensor authority");
        check(cls.kind == fixture.expected_kind, fixture.label);
        check(cls.matches_reference == fixture.expect_match, fixture.label);
        check(cls.freshness == fixture.expected_freshness, fixture.label);
        check(cls.unknown_fraction <= fixture.max_unknown_fraction + 1e-9, fixture.label);

        const auto patch = nav_terrain::summarize(
            obs, fixture.query_time_us, fixture.stale_timeout_s);
        check(patch.sensor_authority == false, "patch no authority");
        check(patch.freshness == fixture.expected_freshness, "patch freshness");
    }
}

void testPlaneGroundEstimate() {
    const auto fixture = nav_terrain::makeFixture(FixtureId::PlaneKnown);
    const auto obs = nav_terrain::synthesize(fixture.reference, fixture.capture_time_us);
    const auto patch = nav_terrain::summarize(obs, fixture.query_time_us);
    check(std::abs(patch.ground_z_m - 0.0) < 1e-12, "plane ground z");
    check(patch.unknown_fraction < 0.01, "plane fully known");
    check(patch.valid_sample_count == patch.total_sample_count, "all valid");
}

void testSlopeSamplesRise() {
    const auto fixture = nav_terrain::makeFixture(FixtureId::SlopeChange);
    const auto obs = nav_terrain::synthesize(fixture.reference, fixture.capture_time_us);
    check(obs.samples[0].valid && obs.samples[15].valid, "ends valid");
    check(obs.samples[15].z_m > obs.samples[0].z_m + 0.01, "slope rises along +x");
}

void testEdgeDrop() {
    const auto fixture = nav_terrain::makeFixture(FixtureId::EdgeDrop);
    const auto obs = nav_terrain::synthesize(fixture.reference, fixture.capture_time_us);
    // Find samples before/after edge at 0.10 m.
    double before = 0.0;
    double after = 0.0;
    bool saw_before = false;
    bool saw_after = false;
    for (int i = 0; i < obs.count; ++i) {
        const auto& s = obs.samples[static_cast<std::size_t>(i)];
        if (!s.valid) {
            continue;
        }
        if (s.x_m < 0.10) {
            before = s.z_m;
            saw_before = true;
        }
        if (s.x_m >= 0.10) {
            after = s.z_m;
            saw_after = true;
        }
    }
    check(saw_before && saw_after, "edge both sides");
    check(before - after > 0.03, "edge drops");
}

void testLowObstaclePeak() {
    const auto fixture = nav_terrain::makeFixture(FixtureId::LowObstacle);
    const auto obs = nav_terrain::synthesize(fixture.reference, fixture.capture_time_us);
    double peak = -1.0;
    for (int i = 0; i < obs.count; ++i) {
        const auto& s = obs.samples[static_cast<std::size_t>(i)];
        if (s.valid) {
            peak = std::max(peak, s.z_m);
        }
    }
    check(peak >= 0.03 - 1e-12, "obstacle height present");
}

void testMissingFraction() {
    const auto fixture = nav_terrain::makeFixture(FixtureId::MissingReturns);
    const auto obs = nav_terrain::synthesize(fixture.reference, fixture.capture_time_us);
    int missing = 0;
    for (int i = 0; i < obs.count; ++i) {
        if (!obs.samples[static_cast<std::size_t>(i)].valid) {
            ++missing;
        }
    }
    check(missing >= 12, "majority missing");
}

void testNames() {
    check(std::string_view{nav_terrain::terrainKindName(TerrainKind::Plane)} == "plane", "plane");
    check(std::string_view{nav_terrain::terrainKindName(TerrainKind::LowObstacle)} == "low_obstacle",
          "obstacle");
    check(std::string_view{nav_terrain::freshnessName(Freshness::Stale)} == "stale", "stale");
}

}  // namespace

int main() {
    testAllFixtures();
    testPlaneGroundEstimate();
    testSlopeSamplesRise();
    testEdgeDrop();
    testLowObstaclePeak();
    testMissingFraction();
    testNames();
    std::cout << "ok\n";
    return EXIT_SUCCESS;
}
