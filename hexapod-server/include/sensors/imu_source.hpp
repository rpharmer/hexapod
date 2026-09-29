#pragma once

#include <cstdint>
#include <string_view>

// Provenance, not permission to use a sample for control. Physical/replay
// observations remain in the separate shadow process until explicitly qualified.
enum class ImuSourceKind : std::uint8_t {
    Unknown,
    PhysicsSimulation,
    ContactPlaneSynthetic,
    TestInjection,
    PhysicalUnqualified,
    Recorded,
};

constexpr std::string_view imuSourceName(ImuSourceKind source) {
    switch (source) {
    case ImuSourceKind::PhysicsSimulation: return "physics_simulation";
    case ImuSourceKind::ContactPlaneSynthetic: return "contact_plane_synthetic";
    case ImuSourceKind::TestInjection: return "test_injection";
    case ImuSourceKind::PhysicalUnqualified: return "physical_unqualified";
    case ImuSourceKind::Recorded: return "recorded";
    default: return "unknown";
    }
}
