#pragma once
// Offline optimistic-model experiment, NEVER a tightened bound on the
// original model. Clone/retag rather than mutating or relabelling a producer.
#include "observation/native_estimator_pipeline.hpp"
#include <optional>

namespace practical_native::experimental {
struct ExactRigidGeometryCounterfactual {
    NativeEstimatorModel model{};
    static constexpr bool original_model_bound=false,control_authority=false,
        native_qualified=false,uncertainty_qualified=false;
};
inline std::optional<ExactRigidGeometryCounterfactual> exactRigidGeometryCounterfactual(
    const NativeEstimatorModel& original,uint64_t revision,const Hash& identity){
    const auto& d=original.descriptor;
    if(!revision||revision==d.profile_revision||!nonzero(identity)||identity==original.geometry.evidence.artifact_sha256||
        d.profile_revision!=original.geometry.profile_revision||d.profile_revision!=original.temporal.profile_revision||
        d.profile_revision!=original.inertial.profile_revision||d.profile_revision!=original.vertical.descriptor.profile_revision||
        d.profile_revision!=original.vertical.initial.profile_revision)return std::nullopt;
    const auto& g0=original.geometry;const auto& t0=original.temporal;const auto& i0=original.inertial;const auto& v0=original.vertical;
    if(!d.source_epoch||g0.source_epoch!=d.source_epoch||t0.source_epoch!=d.source_epoch||i0.source_epoch!=d.source_epoch||
        v0.descriptor.source_epoch!=d.source_epoch||v0.initial.source_epoch!=d.source_epoch||g0.clock_domain!=d.clock_domain||
        t0.clock_domain!=d.clock_domain||i0.clock_domain!=d.clock_domain||v0.descriptor.clock_domain!=d.clock_domain||
        v0.initial.clock_domain!=d.clock_domain||g0.streams!=d.streams||t0.streams!=d.streams||v0.descriptor.streams!=d.streams||
        i0.streams!=std::array{d.streams[1],d.streams[2]}||v0.geometry_sha256!=g0.evidence.artifact_sha256||
        v0.temporal_sha256!=t0.evidence.artifact_sha256||v0.inertial_sha256!=i0.evidence.artifact_sha256)return std::nullopt;
    if(!physical_detail::nonnegative({g0.imu_mount_angle_error_rad,g0.sonar_mount_angle_error_rad,g0.camera_mount_angle_error_rad,
        g0.sonar_origin_error_m,g0.camera_origin_error_m,i0.imu_origin_error_m,g0.plane_height_error_m,g0.range_bias_error_m}))return std::nullopt;
    ExactRigidGeometryCounterfactual out;out.model=original;auto& m=out.model;
    auto& g=m.geometry;auto& i=m.inertial;auto& t=m.temporal;auto& v=m.vertical;
    // Keep nominal transforms/origins, the nonzero IMU lever, all motion
    // limits, per-observation errors, gravity and reference registration.
    g.imu_mount_angle_error_rad=g.sonar_mount_angle_error_rad=g.camera_mount_angle_error_rad=0;
    g.sonar_origin_error_m=g.camera_origin_error_m=i.imu_origin_error_m=0;
    g.plane_height_error_m=g.range_bias_error_m=0;
    m.descriptor.profile_revision=g.profile_revision=t.profile_revision=i.profile_revision=v.initial.profile_revision=revision;
    for(auto& e:m.descriptor.evidence)e.artifact_sha256=identity;
    for(auto* e:{&g.evidence,&g.flat_horizontal_plane,&g.flow_calibration,&i.evidence,&i.gravity_evidence,&t.evidence,&v.provider_evidence,&v.initial.evidence})e->artifact_sha256=identity;
    v.descriptor=m.descriptor;v.geometry_sha256=g.evidence.artifact_sha256;v.temporal_sha256=t.evidence.artifact_sha256;v.inertial_sha256=i.evidence.artifact_sha256;
    return out;
}
} // namespace practical_native::experimental
