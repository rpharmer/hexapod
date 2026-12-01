#include "geometry_profile_service.hpp"

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>
#include <unistd.h>

namespace {

bool expect(bool condition, const char* message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        return false;
    }
    return true;
}

bool restoreBaseline(const HexapodGeometry& baseline) {
    std::string error;
    if (!geometry_profile_service::preview(baseline, &error)) {
        std::cerr << "FAIL: baseline preview restore failed: " << error << '\n';
        return false;
    }
    if (!geometry_profile_service::apply(&error)) {
        std::cerr << "FAIL: baseline apply restore failed: " << error << '\n';
        return false;
    }
    return true;
}

bool testPreviewApplyRollbackTransitions() {
    const HexapodGeometry baseline = geometry_config::activeHexapodGeometry();

    HexapodGeometry candidate = baseline;
    candidate.toBottom = LengthM{baseline.toBottom.value + 0.01};
    candidate.legGeometry[0].servoDynamics[COXA].positive_direction.tau_s = 0.12;

    std::string error;
    if (!expect(geometry_profile_service::preview(candidate, &error),
                "preview should accept valid candidate")) {
        return false;
    }
    if (!expect(geometry_profile_service::previewSnapshot() != nullptr,
                "preview snapshot should be available after preview")) {
        return false;
    }

    if (!expect(geometry_profile_service::apply(&error),
                "apply should succeed after preview")) {
        return false;
    }

    const HexapodGeometry& active_after_apply = geometry_config::activeHexapodGeometry();
    if (!expect(std::abs(active_after_apply.toBottom.value - candidate.toBottom.value) < 1e-12,
                "apply should update active geometry")) {
        restoreBaseline(baseline);
        return false;
    }
    if (!expect(geometry_profile_service::previewSnapshot() == nullptr,
                "preview should be cleared after apply")) {
        restoreBaseline(baseline);
        return false;
    }

    if (!expect(geometry_profile_service::rollback(&error),
                "rollback should restore pre-apply geometry")) {
        restoreBaseline(baseline);
        return false;
    }
    const HexapodGeometry& active_after_rollback = geometry_config::activeHexapodGeometry();
    if (!expect(std::abs(active_after_rollback.toBottom.value - baseline.toBottom.value) < 1e-12,
                "rollback should restore original toBottom")) {
        restoreBaseline(baseline);
        return false;
    }

    return restoreBaseline(baseline);
}

bool testInvariantValidation() {
    const HexapodGeometry baseline = geometry_config::activeHexapodGeometry();

    HexapodGeometry invalid = baseline;
    invalid.legGeometry[2].femurLength = LengthM{-0.01};

    std::string error;
    if (!expect(!geometry_profile_service::preview(invalid, &error),
                "preview should reject negative link lengths")) {
        restoreBaseline(baseline);
        return false;
    }

    invalid = baseline;
    invalid.legGeometry[1].servoDynamics[TIBIA].positive_direction.vmax_radps =
        std::numeric_limits<double>::infinity();
    if (!expect(!geometry_profile_service::preview(invalid, &error),
                "preview should reject non-finite servo dynamics")) {
        restoreBaseline(baseline);
        return false;
    }

    return restoreBaseline(baseline);
}

bool testPerLegPropagationApply() {
    const HexapodGeometry baseline = geometry_config::activeHexapodGeometry();

    HexapodGeometry candidate = baseline;
    std::array<ServoJointDynamics, kJointsPerLeg> profile{};
    for (int joint = 0; joint < kJointsPerLeg; ++joint) {
        profile[joint].positive_direction.tau_s = 0.05 + 0.01 * static_cast<double>(joint);
        profile[joint].negative_direction.tau_s = 0.07 + 0.01 * static_cast<double>(joint);
        profile[joint].positive_direction.vmax_radps = 1.0 + static_cast<double>(joint);
        profile[joint].negative_direction.vmax_radps = 2.0 + static_cast<double>(joint);
    }

    for (int leg = 0; leg < kNumLegs; ++leg) {
        candidate.legGeometry[leg].servoDynamics = profile;
    }

    std::string error;
    if (!expect(geometry_profile_service::preview(candidate, &error),
                "preview should accept propagated per-leg profile")) {
        restoreBaseline(baseline);
        return false;
    }
    if (!expect(geometry_profile_service::apply(&error),
                "apply should accept propagated per-leg profile")) {
        restoreBaseline(baseline);
        return false;
    }

    const HexapodGeometry& active = geometry_config::activeHexapodGeometry();
    for (int leg = 0; leg < kNumLegs; ++leg) {
        for (int joint = 0; joint < kJointsPerLeg; ++joint) {
            const ServoJointDynamics& observed = active.legGeometry[leg].servoDynamics[joint];
            if (!expect(std::abs(observed.positive_direction.tau_s -
                                 profile[joint].positive_direction.tau_s) < 1e-12,
                        "positive tau should propagate to every leg")) {
                restoreBaseline(baseline);
                return false;
            }
            if (!expect(std::abs(observed.negative_direction.vmax_radps -
                                 profile[joint].negative_direction.vmax_radps) < 1e-12,
                        "negative vmax should propagate to every leg")) {
                restoreBaseline(baseline);
                return false;
            }
        }
    }

    return restoreBaseline(baseline);
}

bool testImmutableSnapshotRoundTrip() {
    const HexapodGeometry baseline = geometry_config::activeHexapodGeometry();
    char directory_template[] = "/tmp/hexapod-profile-test-XXXXXX";
    const char* created = ::mkdtemp(directory_template);
    if (!expect(created != nullptr, "snapshot test directory should be created")) return false;
    const std::filesystem::path directory(created);
    const auto snapshot = directory / "geometry-v1.profile";
    const auto corrupt = directory / "corrupt.profile";
    const auto linked = directory / "linked.profile";

    HexapodGeometry candidate = baseline;
    candidate.toBottom = LengthM{baseline.toBottom.value + 0.003};
    candidate.legGeometry[1].servo.tibiaOffset = AngleRad{0.123456789};
    candidate.legGeometry[4].servoDynamics[TIBIA].negative_direction.vmax_radps = 4.321;
    std::string error;
    bool ok = expect(geometry_profile_service::preview(candidate, &error), "candidate preview") &&
              expect(geometry_profile_service::apply(&error), "candidate apply") &&
              expect(geometry_profile_service::persist(snapshot.string(), &error),
                     "explicit immutable save");
    ok = expect(geometry_profile_service::rollback(&error), "restore before load") && ok;
    ok = expect(!geometry_profile_service::persist(snapshot.string(), &error),
                "existing snapshot must not be overwritten") && ok;
    ok = expect(geometry_profile_service::loadPreview(snapshot.string(), &error),
                "valid snapshot loads as preview") && ok;
    ok = expect(geometry_profile_service::previewSnapshot() != nullptr,
                "load must not apply automatically") && ok;
    ok = expect(std::abs(geometry_config::activeHexapodGeometry().toBottom.value -
                         baseline.toBottom.value) < 1e-12,
                "loading preview must leave active geometry unchanged") && ok;
    ok = expect(geometry_profile_service::apply(&error), "apply loaded snapshot") && ok;
    const auto& loaded = geometry_config::activeHexapodGeometry();
    ok = expect(std::abs(loaded.legGeometry[1].servo.tibiaOffset.value - 0.123456789) < 1e-15,
                "per-leg servo offset round-trips") && ok;
    ok = expect(std::abs(loaded.legGeometry[4].servoDynamics[TIBIA]
                          .negative_direction.vmax_radps - 4.321) < 1e-15,
                "per-leg dynamics round-trip") && ok;
    ok = expect(geometry_profile_service::rollback(&error), "rollback loaded geometry") && ok;

    {
        std::ofstream out(corrupt);
        out << "HEXAPOD_GEOMETRY_PROFILE_V2\n";
    }
    ok = expect(!geometry_profile_service::loadPreview(corrupt.string(), &error),
                "unknown schema must fail") && ok;
    std::filesystem::create_symlink(snapshot, linked);
    ok = expect(!geometry_profile_service::loadPreview(linked.string(), &error),
                "symlinked snapshot must fail") && ok;
    ok = expect(geometry_profile_service::previewSnapshot() == nullptr,
                "failed load must not leave an active preview") && ok;
    HexapodGeometry out_of_bounds = baseline;
    out_of_bounds.legGeometry[2].femurLength = LengthM{0.5};
    ok = expect(geometry_profile_service::preview(out_of_bounds, &error),
                "preview-only geometry may remain experimental") && ok;
    ok = expect(geometry_profile_service::apply(&error),
                "apply experimental geometry for snapshot rejection") && ok;
    ok = expect(!geometry_profile_service::persist((directory / "unsafe.profile").string(),
                                                   &error),
                "persistent snapshots enforce configuration bounds") && ok;
    ok = expect(geometry_profile_service::rollback(&error),
                "rollback experimental geometry") && ok;
    ok = expect(!std::filesystem::exists(directory / "unsafe.profile"),
                "rejected snapshot must not create a file") && ok;
    std::filesystem::remove_all(directory);
    return restoreBaseline(baseline) && ok;
}

} // namespace

int main() {
    if (!testPreviewApplyRollbackTransitions() ||
        !testInvariantValidation() ||
        !testPerLegPropagationApply() ||
        !testImmutableSnapshotRoundTrip()) {
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
