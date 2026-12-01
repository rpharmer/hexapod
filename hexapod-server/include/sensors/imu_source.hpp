#pragma once

#include <cstdint>
#include <string_view>

// Provenance, not permission to use a sample for control. Physical/replay
// observations remain diagnostic-only (separate tools or explicit runtime
// shadow copies) until qualified. A provenance enum is not arming permission.
enum class ImuSourceKind : std::uint8_t {
    Unknown,
    PhysicsSimulation,
    ContactPlaneSynthetic,
    TestInjection,
    PhysicalUnqualified,
    Recorded,
};

// Measurement operator, NOT permission or a clock-registration claim. In
// particular a completed interval must never be silently held forward as a
// measured point acceleration. Unknown physical timing stays unknown.
enum class ImuAccelerationOperator : std::uint8_t {
    Unknown,
    PhysicsWorldMeanEndpointBodyAtCom,
    PhysicsMeanWithEndpointLeverApproximation,
    GravityOnlyProxy,
};
constexpr std::string_view imuAccelerationOperatorName(ImuAccelerationOperator value){
    switch(value){
    case ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom:return "physics_world_mean_endpoint_body_at_com";
    case ImuAccelerationOperator::PhysicsMeanWithEndpointLeverApproximation:return "physics_mean_with_endpoint_lever_approximation";
    case ImuAccelerationOperator::GravityOnlyProxy:return "gravity_only_proxy";
    default:return "unknown";
    }
}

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
