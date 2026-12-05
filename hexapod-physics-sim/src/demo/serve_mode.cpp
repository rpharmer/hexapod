#include "demo/serve_mode.hpp"

#include "demo/frame_sink.hpp"
#include "demo/matrix_lidar_sim.hpp"
#include "demo/native_sensor_acquisition.hpp"
#include "sonar_sim_protocol.hpp"
#include "optical_flow_sim_protocol.hpp"
#include "demo/process_resource_diagnostics.hpp"
#include "demo/scene_json.hpp"
#include "demo/scenes.hpp"
#include "demo/serve_async.hpp"
#include "demo/terrain_patch.hpp"
#include "minphys3d/collision/shapes.hpp"
#include "minphys3d/core/world.hpp"
#include "minphys3d/demo/hexapod_scene.hpp"
#if defined(MINPHYS3D_ENABLE_PINOCCHIO)
#include "minphys3d/demo/pinocchio_hexapod.hpp"
#include "demo/accepted_substep_trace.hpp"
#endif
#include "minphys3d/math/vec3.hpp"
#include "minphys3d/solver/types.hpp"
#include "physics_sim_protocol.hpp"
#include "physics_sim_imu_kinematics.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <condition_variable>
#include <cstring>
#include <cstdlib>
#include <deque>
#include <iostream>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>
#include <sys/time.h>
#include <time.h>

#if defined(__linux__) || defined(__APPLE__)
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#else
#error "serve_mode requires POSIX sockets (Linux/macOS)"
#endif

namespace minphys3d::demo {
namespace {

constexpr std::size_t kRecvBufBytes = 512;
constexpr int kSocketRetryCount = 5;
constexpr int kSocketRetryDelayMs = 25;
constexpr std::uint64_t kMatrixLidarFramePeriodUs = 15'625; // 64 Hz full-frame cadence
constexpr float kServeMaxPhysicsSubstepSeconds = 1.0f / 240.0f;
constexpr float kProximalMaxPhysicsSubstepSeconds = 1.0f / 480.0f;
constexpr int kServeMaxPhysicsSubsteps = 16;
constexpr float kSubstepRatioRoundingTolerance = 1.0e-3f;

enum class ServeSection : std::size_t {
    PollWait = 0,
    RecvDatagram,
    DecodeConfig,
    ApplyConfig,
    DecodeCorrection,
    ApplyCorrection,
    DecodeStep,
    ApplyJointTargets,
    PhysicsStep,
    PackResponse,
    SendResponse,
    PreviewBuild,
    PreviewFlush,
    MatrixLidarScan,
    MatrixLidarFusion,
    TerrainPatchUpdate,
    Count,
};

inline constexpr std::array<const char*, static_cast<std::size_t>(ServeSection::Count)> kServeSectionLabels = {
    "serve.poll",
    "serve.recv_datagram",
    "serve.decode_config",
    "serve.apply_config",
    "serve.decode_correction",
    "serve.apply_correction",
    "serve.decode_step",
    "serve.apply_joint_targets",
    "serve.physics_step",
    "serve.pack_response",
    "serve.send_response",
    "serve.preview_build",
    "serve.preview_flush",
    "serve.matrix_lidar_scan",
    "serve.matrix_lidar_fusion",
    "serve.terrain_patch_update",
};

template <std::size_t N>
void EnableOnlySections(resource_monitoring::SectionProfiler<N>& profiler, std::initializer_list<std::size_t> enabled_indices) {
    profiler.setAllSectionsEnabled(false);
    for (const std::size_t index : enabled_indices) {
        profiler.setSectionEnabled(index, true);
    }
}

void ConfigureServeProfiler(resource_monitoring::SectionProfiler<kServeSectionLabels.size()>& profiler,
                            ResourceMonitoringMode mode) {
    switch (mode) {
        case ResourceMonitoringMode::Full:
            profiler.setAllSectionsEnabled(true);
            break;
        case ResourceMonitoringMode::TopLevel:
            EnableOnlySections(
                profiler,
                {
                    static_cast<std::size_t>(ServeSection::PollWait),
                    static_cast<std::size_t>(ServeSection::RecvDatagram),
                    static_cast<std::size_t>(ServeSection::ApplyConfig),
                    static_cast<std::size_t>(ServeSection::ApplyCorrection),
                    static_cast<std::size_t>(ServeSection::ApplyJointTargets),
                    static_cast<std::size_t>(ServeSection::PhysicsStep),
                    static_cast<std::size_t>(ServeSection::PackResponse),
                    static_cast<std::size_t>(ServeSection::SendResponse),
                    static_cast<std::size_t>(ServeSection::PreviewBuild),
                    static_cast<std::size_t>(ServeSection::PreviewFlush),
                    static_cast<std::size_t>(ServeSection::MatrixLidarScan),
                    static_cast<std::size_t>(ServeSection::MatrixLidarFusion),
                    static_cast<std::size_t>(ServeSection::TerrainPatchUpdate),
                });
            break;
        case ResourceMonitoringMode::Off:
            profiler.setAllSectionsEnabled(false);
            break;
    }
}

const char* ResourceMonitoringModeLabel(ResourceMonitoringMode mode) {
    switch (mode) {
        case ResourceMonitoringMode::Full:
            return "full";
        case ResourceMonitoringMode::TopLevel:
            return "top-level";
        case ResourceMonitoringMode::Off:
            return "off";
    }
    return "unknown";
}

struct CachedMatrixLidarFrame {
    bool valid{false};
    std::uint64_t timestamp_us{0};
    std::uint8_t model{static_cast<std::uint8_t>(physics_sim::MatrixLidarModel::None)};
    std::uint8_t cols{0};
    std::uint8_t rows{0};
    std::array<std::uint16_t, physics_sim::kMatrixLidarMaxCells> ranges_mm{};
};

void SyncTerrainHeightfield(World& world, const TerrainPatch& terrain_patch) {
    if (!terrain_patch.initialized()) {
        world.ClearTerrainHeightfield();
        return;
    }
    world.SetTerrainHeightfield(terrain_patch.BuildTerrainHeightfieldAttachment());
}

void writeCachedMatrixLidarFrame(const CachedMatrixLidarFrame& cache, physics_sim::StateResponse& rsp) {
    if (!cache.valid) {
        rsp.matrix_lidar_valid = 0;
        rsp.matrix_lidar_model = physics_sim::MatrixLidarModel::None;
        rsp.matrix_lidar_cols = 0;
        rsp.matrix_lidar_rows = 0;
        rsp.matrix_lidar_timestamp_us = 0;
        rsp.matrix_lidar_ranges_mm.fill(physics_sim::kMatrixLidarInvalidMm);
        return;
    }

    rsp.matrix_lidar_valid = 1;
    rsp.matrix_lidar_model = static_cast<physics_sim::MatrixLidarModel>(cache.model);
    rsp.matrix_lidar_cols = cache.cols;
    rsp.matrix_lidar_rows = cache.rows;
    rsp.matrix_lidar_timestamp_us = cache.timestamp_us;
    rsp.matrix_lidar_ranges_mm = cache.ranges_mm;
}

int OpenUdpSocketWithRetry() {
    for (int attempt = 0; attempt < kSocketRetryCount; ++attempt) {
        const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (fd >= 0) {
            return fd;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(kSocketRetryDelayMs));
    }
    return -1;
}

std::array<std::uint32_t, 18> ServoJointIdsInWireOrder(const HexapodSceneObjects& scene) {
    return {
        scene.legs[0].bodyToCoxaJoint,   scene.legs[0].coxaToFemurJoint,   scene.legs[0].femurToTibiaJoint,
        scene.legs[1].bodyToCoxaJoint,   scene.legs[1].coxaToFemurJoint,   scene.legs[1].femurToTibiaJoint,
        scene.legs[2].bodyToCoxaJoint,   scene.legs[2].coxaToFemurJoint,   scene.legs[2].femurToTibiaJoint,
        scene.legs[3].bodyToCoxaJoint,   scene.legs[3].coxaToFemurJoint,   scene.legs[3].femurToTibiaJoint,
        scene.legs[4].bodyToCoxaJoint,   scene.legs[4].coxaToFemurJoint,   scene.legs[4].femurToTibiaJoint,
        scene.legs[5].bodyToCoxaJoint,   scene.legs[5].coxaToFemurJoint,   scene.legs[5].femurToTibiaJoint,
    };
}

Vec3 AverageUnitNormal(const Vec3& acc, const Vec3& n) {
    const Vec3 sum = acc + n;
    const float len = Length(sum);
    if (len <= 1.0e-6f) {
        return n;
    }
    return sum * (1.0f / len);
}

float WrapAngleRad(const float angle_rad) {
    return std::atan2(std::sin(angle_rad), std::cos(angle_rad));
}

float YawAboutSimUp(const Quat& q) {
    const float siny_cosp = 2.0f * (q.w * q.y + q.x * q.z);
    const float cosy_cosp = 1.0f - 2.0f * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
}

template <std::size_t N>
bool IsFiniteArray(const std::array<float, N>& values) {
    for (const float v : values) {
        if (!std::isfinite(v)) {
            return false;
        }
    }
    return true;
}

float Clamp01(float value) {
    return std::clamp(value, 0.0f, 1.0f);
}

float QuatDot(const Quat& a, const Quat& b) {
    return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
}

float QuatAngleBetween(const Quat& a, const Quat& b) {
    const Quat qa = Normalize(a);
    Quat qb = Normalize(b);
    if (QuatDot(qa, qb) < 0.0f) {
        qb = qb * -1.0f;
    }
    const float dot = std::clamp(std::abs(QuatDot(qa, qb)), 0.0f, 1.0f);
    return 2.0f * std::acos(dot);
}

Quat NlerpShortest(const Quat& a, const Quat& b, float t) {
    const Quat qa = Normalize(a);
    Quat qb = Normalize(b);
    if (QuatDot(qa, qb) < 0.0f) {
        qb = qb * -1.0f;
    }
    return Normalize(qa * (1.0f - t) + qb * t);
}

Vec3 LerpVec3(const Vec3& a, const Vec3& b, float t) {
    return a * (1.0f - t) + b * t;
}

float ContactPhaseWeight(std::uint8_t phase_value) {
    switch (static_cast<physics_sim::ContactPhase>(phase_value)) {
        case physics_sim::ContactPhase::Swing:
            return 0.0f;
        case physics_sim::ContactPhase::ExpectedTouchdown:
            return 0.35f;
        case physics_sim::ContactPhase::ContactCandidate:
            return 0.70f;
        case physics_sim::ContactPhase::ConfirmedStance:
            return 1.0f;
        case physics_sim::ContactPhase::LostCandidate:
            return 0.20f;
        case physics_sim::ContactPhase::Search:
            return 0.10f;
    }
    return 0.0f;
}

float ContactSupportWeight(const physics_sim::StateCorrection& correction) {
    float total = 0.0f;
    int count = 0;
    for (std::size_t i = 0; i < correction.foot_contact_phase.size(); ++i) {
        const float confidence = Clamp01(correction.foot_contact_confidence[i]);
        const float phase_weight = ContactPhaseWeight(correction.foot_contact_phase[i]);
        const float weight = confidence * phase_weight;
        if (weight > 0.0f) {
            total += weight;
            ++count;
        }
    }
    if (count == 0) {
        return 0.0f;
    }
    return Clamp01(total / static_cast<float>(count));
}

std::optional<Vec3> FootCenterWorld(const World& world, const HexapodSceneObjects& scene, const std::size_t leg_index) {
    if (leg_index >= scene.legs.size()) {
        return std::nullopt;
    }
    const Body& tibia = world.GetBody(scene.legs[leg_index].tibia);
    for (const CompoundChild& child : tibia.compoundChildren) {
        if (child.shape == ShapeType::Sphere) {
            return tibia.position + Rotate(tibia.orientation, child.localPosition);
        }
    }
    return std::nullopt;
}

std::vector<TerrainSample> BuildTerrainSamples(const World& world,
                                               const HexapodSceneObjects& scene,
                                               const physics_sim::StateCorrection& correction) {
    std::vector<TerrainSample> samples;
    for (std::size_t leg = 0; leg < scene.legs.size(); ++leg) {
        const float confidence = Clamp01(correction.foot_ground_confidence[leg]);
        const float phase_weight = ContactPhaseWeight(correction.foot_contact_phase[leg]);
        const float sample_confidence = confidence * phase_weight;
        const float height = correction.foot_ground_height_m[leg];
        if (sample_confidence <= 0.0f || !std::isfinite(height)) {
            continue;
        }
        const std::optional<Vec3> foot_world = FootCenterWorld(world, scene, leg);
        if (!foot_world.has_value()) {
            continue;
        }
        samples.push_back(TerrainSample{*foot_world, height, sample_confidence});
    }
    return samples;
}

bool NormalizeTerrainNormal(const std::array<float, 3>& in, Vec3& out) {
    const Vec3 candidate{in[0], in[1], in[2]};
    return TryNormalize(candidate, out);
}

void ApplyRigidTransformToRobot(World& world,
                                const HexapodSceneObjects& scene,
                                const Vec3& source_origin,
                                const Quat& rotation_delta,
                                const Vec3& target_origin,
                                bool zero_velocities) {
    for (const std::uint32_t body_id : scene.body_ids) {
        if (body_id == scene.plane) {
            continue;
        }
        Body& body = world.GetBody(body_id);
        body.position = target_origin + Rotate(rotation_delta, body.position - source_origin);
        body.orientation = Normalize(rotation_delta * body.orientation);
        if (zero_velocities) {
            body.velocity = {};
            body.angularVelocity = {};
        } else {
            body.velocity = Rotate(rotation_delta, body.velocity);
            body.angularVelocity = Rotate(rotation_delta, body.angularVelocity);
        }
        body.force = {};
        body.torque = {};
        body.isSleeping = false;
        body.sleepCounter = 0;
    }
}

struct AssimilationReport {
    enum class Mode : std::uint8_t {
        Soft = 0,
        Strong = 1,
        HardReset = 2,
    };

    Mode mode{Mode::Soft};
    float position_error{0.0f};
    float orientation_error_rad{0.0f};
    float linear_velocity_error{0.0f};
    float angular_velocity_error{0.0f};
    float terrain_error{0.0f};
    float correction_strength{1.0f};
    float contact_support_weight{0.0f};
    std::uint64_t timestamp_us{0};
};

struct AssimilationState {
    std::uint64_t last_timestamp_us{0};
    AssimilationReport last_report{};
    std::array<std::uint8_t, 6> last_contact_phase{};
    std::array<float, 6> last_contact_confidence{};
    std::array<float, 6> last_foot_ground_height{};
    std::array<float, 6> last_foot_ground_confidence{};
    float last_contact_support_weight{0.0f};
    bool has_contact_hints{false};
    Vec3 last_terrain_normal{0.0f, 1.0f, 0.0f};
    float last_terrain_height{0.0f};
    bool has_terrain_hints{false};
};

void ApplyContactArbitrationToLidarSamples(const World& world,
                                           const HexapodSceneObjects& scene,
                                           const AssimilationState& assimilation_state,
                                           const TerrainPatchConfig& terrain_config,
                                           std::vector<TerrainSample>& lidar_samples) {
    if (!assimilation_state.has_contact_hints || lidar_samples.empty()) {
        return;
    }

    const float radius =
        std::max(0.0f, static_cast<float>(terrain_config.lidar_contact_arbitration_radius_m));
    const float disagreement =
        std::max(0.0f, static_cast<float>(terrain_config.lidar_contact_disagreement_m));
    if (radius <= 1.0e-5f) {
        return;
    }

    std::vector<TerrainSample> filtered;
    filtered.reserve(lidar_samples.size());
    for (const TerrainSample& sample : lidar_samples) {
        bool gated_by_contact = false;
        for (std::size_t leg = 0; leg < scene.legs.size(); ++leg) {
            const float phase_weight = ContactPhaseWeight(assimilation_state.last_contact_phase[leg]);
            const float contact_conf = Clamp01(assimilation_state.last_contact_confidence[leg]);
            const float ground_conf = Clamp01(assimilation_state.last_foot_ground_confidence[leg]);
            const float contact_weight = phase_weight * contact_conf * ground_conf;
            if (contact_weight < 0.50f) {
                continue;
            }
            const float contact_height = assimilation_state.last_foot_ground_height[leg];
            if (!std::isfinite(contact_height)) {
                continue;
            }
            const std::optional<Vec3> foot_world = FootCenterWorld(world, scene, leg);
            if (!foot_world.has_value()) {
                continue;
            }
            const float dx = sample.world_position.x - foot_world->x;
            const float dz = sample.world_position.z - foot_world->z;
            if (dx * dx + dz * dz > radius * radius) {
                continue;
            }
            if (std::abs(sample.height_m - contact_height) > disagreement) {
                gated_by_contact = true;
                break;
            }
        }
        if (!gated_by_contact) {
            filtered.push_back(sample);
        }
    }
    lidar_samples.swap(filtered);
}

template <std::size_t MaxSections>
AssimilationReport ApplyStateCorrection(World& world,
                                        const HexapodSceneObjects& scene,
                                        const physics_sim::StateCorrection& correction,
                                        AssimilationState& assimilation_state,
                                        TerrainPatch& terrain_patch,
                                        resource_monitoring::SectionProfiler<MaxSections>* profiler = nullptr) {
    AssimilationReport report{};
    report.timestamp_us = correction.timestamp_us;
    report.correction_strength = Clamp01(correction.correction_strength);
    report.contact_support_weight = assimilation_state.has_contact_hints ? assimilation_state.last_contact_support_weight : 0.0f;

    if (correction.timestamp_us != 0 && correction.timestamp_us < assimilation_state.last_timestamp_us) {
        return report;
    }
    const std::uint64_t previous_timestamp_us = assimilation_state.last_timestamp_us;
    if (correction.timestamp_us != 0) {
        assimilation_state.last_timestamp_us = correction.timestamp_us;
    }

    Body& chassis = world.GetBody(scene.body);
    Body& plane = world.GetBody(scene.plane);

    const bool pose_valid =
        (correction.flags & physics_sim::kStateCorrectionPoseValid) != 0 &&
        IsFiniteArray(correction.body_position) &&
        IsFiniteArray(correction.body_orientation);
    const bool twist_valid =
        (correction.flags & physics_sim::kStateCorrectionTwistValid) != 0 &&
        IsFiniteArray(correction.body_linear_velocity) &&
        IsFiniteArray(correction.body_angular_velocity);
    const bool terrain_valid =
        (correction.flags & physics_sim::kStateCorrectionTerrainValid) != 0 &&
        std::isfinite(correction.terrain_height_m) &&
        IsFiniteArray(correction.terrain_normal);
    const bool hard_reset_requested =
        (correction.flags & physics_sim::kStateCorrectionHardReset) != 0 ||
        (correction.flags & physics_sim::kStateCorrectionRelocalize) != 0;
    float terrain_age_seconds = 0.0f;
    if (previous_timestamp_us != 0 &&
        correction.timestamp_us != 0 &&
        correction.timestamp_us > previous_timestamp_us) {
        terrain_age_seconds = static_cast<float>(correction.timestamp_us - previous_timestamp_us) / 1000000.0f;
    }

    Vec3 target_position = chassis.position;
    Quat target_orientation = chassis.orientation;
    Vec3 target_linear_velocity = chassis.velocity;
    Vec3 target_angular_velocity = chassis.angularVelocity;
    Vec3 target_terrain_normal = plane.planeNormal;
    float target_terrain_height = plane.planeOffset;
    std::vector<TerrainSample> terrain_samples;

    if (pose_valid) {
        target_position = {correction.body_position[0], correction.body_position[1], correction.body_position[2]};
        target_orientation = Normalize(Quat{
            correction.body_orientation[0],
            correction.body_orientation[1],
            correction.body_orientation[2],
            correction.body_orientation[3],
        });
        report.position_error = Length(target_position - chassis.position);
        report.orientation_error_rad = QuatAngleBetween(chassis.orientation, target_orientation);
    }

    if (twist_valid) {
        target_linear_velocity = {
            correction.body_linear_velocity[0],
            correction.body_linear_velocity[1],
            correction.body_linear_velocity[2],
        };
        target_angular_velocity = {
            correction.body_angular_velocity[0],
            correction.body_angular_velocity[1],
            correction.body_angular_velocity[2],
        };
        report.linear_velocity_error = Length(target_linear_velocity - chassis.velocity);
        report.angular_velocity_error = Length(target_angular_velocity - chassis.angularVelocity);
    }

    if ((correction.flags & physics_sim::kStateCorrectionContactValid) != 0) {
        assimilation_state.has_contact_hints = true;
        assimilation_state.last_contact_support_weight = ContactSupportWeight(correction);
        assimilation_state.last_contact_phase = correction.foot_contact_phase;
        assimilation_state.last_contact_confidence = correction.foot_contact_confidence;
        assimilation_state.last_foot_ground_height = correction.foot_ground_height_m;
        assimilation_state.last_foot_ground_confidence = correction.foot_ground_confidence;
        report.contact_support_weight = assimilation_state.last_contact_support_weight;
    }

    if (terrain_valid) {
        Vec3 normal{};
        if (NormalizeTerrainNormal(correction.terrain_normal, normal)) {
            target_terrain_normal = normal;
        }

        float weighted_height = correction.terrain_height_m;
        float weighted_sum = 0.0f;
        float weight_total = 0.0f;
        for (std::size_t i = 0; i < correction.foot_ground_height_m.size(); ++i) {
            const float height = correction.foot_ground_height_m[i];
            const float ground_conf = Clamp01(correction.foot_ground_confidence[i]);
            const float contact_conf = Clamp01(correction.foot_contact_confidence[i]);
            const float phase_weight = ContactPhaseWeight(correction.foot_contact_phase[i]);
            const float weight = ground_conf * contact_conf * phase_weight;
            if (std::isfinite(height) && weight > 0.0f) {
                weighted_sum += weight * height;
                weight_total += weight;
            }
        }
        if (weight_total > 0.0f) {
            weighted_height = weighted_sum / weight_total;
        }
        target_terrain_height = weighted_height;
        report.terrain_error = std::abs(target_terrain_height - plane.planeOffset);
        assimilation_state.has_terrain_hints = true;
        assimilation_state.last_terrain_normal = target_terrain_normal;
        assimilation_state.last_terrain_height = target_terrain_height;
    } else if (assimilation_state.has_terrain_hints && report.mode != AssimilationReport::Mode::HardReset) {
        target_terrain_normal = assimilation_state.last_terrain_normal;
        target_terrain_height = assimilation_state.last_terrain_height;
    } else if (report.mode == AssimilationReport::Mode::HardReset) {
        assimilation_state.has_terrain_hints = false;
        assimilation_state.last_terrain_normal = plane.planeNormal;
        assimilation_state.last_terrain_height = plane.planeOffset;
    }

    if (hard_reset_requested && !twist_valid) {
        target_linear_velocity = {};
        target_angular_velocity = {};
    }

    const bool large_divergence =
        report.position_error > 0.35f ||
        report.orientation_error_rad > 0.75f ||
        report.linear_velocity_error > 1.50f ||
        report.angular_velocity_error > 4.0f ||
        report.terrain_error > 0.20f;

    if (hard_reset_requested || large_divergence) {
        report.mode = AssimilationReport::Mode::HardReset;
    } else if (report.position_error > 0.12f ||
               report.orientation_error_rad > 0.25f ||
               report.terrain_error > 0.05f ||
               report.linear_velocity_error > 0.50f ||
               report.angular_velocity_error > 1.0f) {
        report.mode = AssimilationReport::Mode::Strong;
    } else {
        report.mode = AssimilationReport::Mode::Soft;
    }

    float pose_blend = 0.0f;
    float twist_blend = 0.0f;
    float terrain_blend = 0.0f;
    switch (report.mode) {
        case AssimilationReport::Mode::Soft:
            pose_blend = 0.15f * report.correction_strength;
            twist_blend = 0.20f * report.correction_strength;
            terrain_blend = 0.10f * report.correction_strength;
            break;
        case AssimilationReport::Mode::Strong:
            pose_blend = 0.55f * report.correction_strength;
            twist_blend = 0.65f * report.correction_strength;
            terrain_blend = 0.40f * report.correction_strength;
            break;
        case AssimilationReport::Mode::HardReset:
            pose_blend = 1.0f;
            twist_blend = 1.0f;
            terrain_blend = 1.0f;
            break;
    }

    const float support_bias = 0.5f + 0.5f * report.contact_support_weight;
    pose_blend = Clamp01(pose_blend * support_bias);
    twist_blend = Clamp01(twist_blend * (0.75f + 0.25f * report.contact_support_weight));
    terrain_blend = Clamp01(terrain_blend * (0.35f + 0.65f * report.contact_support_weight));

    if (terrain_valid) {
        if (report.mode == AssimilationReport::Mode::HardReset) {
            plane.planeNormal = Normalize(target_terrain_normal);
            plane.planeOffset = target_terrain_height;
        } else {
            plane.planeNormal = Normalize(LerpVec3(plane.planeNormal, target_terrain_normal, terrain_blend));
            plane.planeOffset = plane.planeOffset * (1.0f - terrain_blend) + target_terrain_height * terrain_blend;
        }
    }

    if (pose_valid) {
        const Vec3 source_origin = chassis.position;
        const Quat source_orientation = chassis.orientation;
        const Vec3 final_position =
            report.mode == AssimilationReport::Mode::HardReset
                ? target_position
                : LerpVec3(chassis.position, target_position, std::max(pose_blend, terrain_blend));
        const Quat final_orientation =
            report.mode == AssimilationReport::Mode::HardReset
                ? Normalize(target_orientation)
                : NlerpShortest(chassis.orientation, target_orientation, pose_blend);
        const Quat rotation_delta = final_orientation * Conjugate(source_orientation);
        const bool zero_velocities = report.mode == AssimilationReport::Mode::HardReset;
        ApplyRigidTransformToRobot(world, scene, source_origin, rotation_delta, final_position, zero_velocities);
    }

    if (twist_valid) {
        if (report.mode == AssimilationReport::Mode::HardReset) {
            chassis.velocity = target_linear_velocity;
            chassis.angularVelocity = target_angular_velocity;
        } else {
            chassis.velocity = LerpVec3(chassis.velocity, target_linear_velocity, twist_blend);
            chassis.angularVelocity = LerpVec3(chassis.angularVelocity, target_angular_velocity, twist_blend);
        }
    }

    if (report.mode == AssimilationReport::Mode::HardReset) {
        for (std::uint32_t i = 0; i < world.GetBodyCount(); ++i) {
            Body& body = world.GetBody(i);
            body.isSleeping = false;
            body.sleepCounter = 0;
        }
        chassis.force = {};
        chassis.torque = {};
    }

    if ((correction.flags & physics_sim::kStateCorrectionContactValid) != 0) {
        terrain_samples = BuildTerrainSamples(world, scene, correction);
    }

    const Vec3 patch_center = pose_valid ? target_position : chassis.position;
    if (profiler != nullptr) {
        const auto scope = profiler->scope(static_cast<std::size_t>(ServeSection::TerrainPatchUpdate));
        terrain_patch.update(
            world, patch_center, target_terrain_height, target_terrain_normal, terrain_samples, terrain_age_seconds);
        SyncTerrainHeightfield(world, terrain_patch);
        (void)scope;
    } else {
        terrain_patch.update(world, patch_center, target_terrain_height, target_terrain_normal, terrain_samples, terrain_age_seconds);
        SyncTerrainHeightfield(world, terrain_patch);
    }

    assimilation_state.last_report = report;
    std::cout << "[serve] correction mode="
              << (report.mode == AssimilationReport::Mode::Soft
                      ? "soft"
                      : report.mode == AssimilationReport::Mode::Strong ? "strong" : "hard_reset")
              << " pos_err=" << report.position_error
              << " yaw_err=" << report.orientation_error_rad
              << " vel_err=" << report.linear_velocity_error
              << " terrain_err=" << report.terrain_error
              << " support=" << report.contact_support_weight
              << " strength=" << report.correction_strength
              << "\n";
    return report;
}

std::optional<physics_sim::ObstacleFootprint> BuildObstacleFootprint(const Body& body) {
    if (body.shape == ShapeType::Plane) {
        return std::nullopt;
    }

    physics_sim::ObstacleFootprint footprint{};
    footprint.center_x = body.position.x;
    footprint.center_z = body.position.z;
    footprint.yaw_rad = WrapAngleRad(YawAboutSimUp(body.orientation));

    switch (body.shape) {
        case ShapeType::Box:
        case ShapeType::Compound:
            footprint.half_extent_x = body.halfExtents.x;
            footprint.half_extent_z = body.halfExtents.z;
            break;
        case ShapeType::Sphere:
            footprint.half_extent_x = body.radius;
            footprint.half_extent_z = body.radius;
            footprint.yaw_rad = 0.0f;
            break;
        case ShapeType::Capsule:
        case ShapeType::Cylinder:
        case ShapeType::HalfCylinder: {
            const float extent = std::max(body.radius, body.halfHeight + body.radius);
            footprint.half_extent_x = extent;
            footprint.half_extent_z = extent;
            footprint.yaw_rad = 0.0f;
            break;
        }
        default:
            return std::nullopt;
    }

    if (footprint.half_extent_x <= 0.0f || footprint.half_extent_z <= 0.0f) {
        return std::nullopt;
    }
    return footprint;
}

std::vector<std::uint32_t> CollectObstacleBodyIds(const World& world, const HexapodSceneObjects& scene) {
    std::vector<std::uint32_t> out{};
    std::vector<bool> robot_body_flags(world.GetBodyCount(), false);
    for (const std::uint32_t id : scene.body_ids) {
        if (id < robot_body_flags.size()) {
            robot_body_flags[id] = true;
        }
    }

    for (std::uint32_t body_id = 0; body_id < world.GetBodyCount(); ++body_id) {
        if (robot_body_flags[body_id]) {
            continue;
        }
        if (world.IsTerrainAttachmentBody(body_id)) {
            continue;
        }
        const Body& body = world.GetBody(body_id);
        if (body.shape == ShapeType::Plane) {
            continue;
        }
        if (BuildObstacleFootprint(body).has_value()) {
            out.push_back(body_id);
        }
    }
    return out;
}

void FillObstacleFootprints(const World& world,
                            const std::vector<std::uint32_t>& obstacle_body_ids,
                            physics_sim::StateResponse& rsp) {
    rsp.obstacle_count = 0;
    for (const std::uint32_t body_id : obstacle_body_ids) {
        if (rsp.obstacle_count >= physics_sim::kMaxObstacleFootprints) {
            break;
        }
        const auto footprint = BuildObstacleFootprint(world.GetBody(body_id));
        if (!footprint.has_value()) {
            continue;
        }
        rsp.obstacles[static_cast<std::size_t>(rsp.obstacle_count)] = *footprint;
        ++rsp.obstacle_count;
    }
}

/// Maps a leg tibia body id to [0, 6); returns -1 if not a hexapod foot body.
int LegIndexForTibia(std::uint32_t body_id, const std::array<std::uint32_t, 6>& tibia_ids) {
    for (int i = 0; i < 6; ++i) {
        if (tibia_ids[static_cast<std::size_t>(i)] == body_id) {
            return i;
        }
    }
    return -1;
}

struct FootPlaneSample {
    Vec3 sphere_center;
    double radius_m;
    double clearance_m;
};

std::optional<FootPlaneSample> ReadFootPlaneSample(
    const Body& tibia, const Vec3& plane_origin, const Vec3& plane_normal) {
    for (const CompoundChild& child : tibia.compoundChildren) {
        if (child.shape != ShapeType::Sphere) continue;
        const Vec3 center = tibia.position + Rotate(tibia.orientation, child.localPosition);
        return FootPlaneSample{center, child.radius, Dot(center - plane_origin, plane_normal) - child.radius};
    }
    return std::nullopt;
}

void FillFootPlaneClearance(const World& world, const HexapodSceneObjects& scene,
                            physics_sim::StateResponse& rsp) {
    const Body& plane = world.GetBody(scene.plane);
    const Vec3 normal = Normalize(plane.planeNormal);
    for (std::size_t leg = 0; leg < scene.legs.size(); ++leg) {
        const auto foot = ReadFootPlaneSample(world.GetBody(scene.legs[leg].tibia), plane.position, normal);
        if (foot && std::isfinite(foot->clearance_m)) {
            rsp.foot_plane_clearance_m[leg] = static_cast<float>(foot->clearance_m);
            rsp.foot_plane_clearance_valid_mask |= static_cast<std::uint8_t>(1u << leg);
        }
    }
}

void FillFootContactsFromManifolds(
    const World& world,
    const HexapodSceneObjects& scene,
    std::array<std::uint8_t, 6>& out_contact,
    std::array<std::array<float, 3>, 6>& out_normals) {
    out_contact.fill(0);
    for (auto& n : out_normals) {
        n = {0.0f, 1.0f, 0.0f};
    }
    std::array<Vec3, 6> accum{};
    std::array<int, 6> counts{};

    std::array<std::uint32_t, 6> tibia_ids{};
    tibia_ids.fill(std::numeric_limits<std::uint32_t>::max());
    for (std::size_t leg = 0; leg < scene.legs.size() && leg < 6; ++leg) {
        tibia_ids[leg] = scene.legs[leg].tibia;
    }

    Vec3 plane_up{0.0f, 1.0f, 0.0f};
    const Body& plane_body = world.GetBody(scene.plane);
    if (plane_body.shape == ShapeType::Plane) {
        plane_up = Normalize(plane_body.planeNormal);
    }

    for (const Manifold& manifold : world.DebugManifolds()) {
        if (manifold.contacts.empty()) continue;
        const int leg_a = LegIndexForTibia(manifold.a, tibia_ids);
        const int leg_b = LegIndexForTibia(manifold.b, tibia_ids);
        if ((leg_a >= 0) == (leg_b >= 0)) continue;

        const bool foot_is_a = leg_a >= 0;
        const auto lu = static_cast<std::size_t>(foot_is_a ? leg_a : leg_b);
        const auto surface = foot_is_a ? manifold.b : manifold.a;
        Vec3 n = foot_is_a ? manifold.normal * -1.0f : manifold.normal;
        if (surface == scene.plane || world.IsTerrainAttachmentBody(surface)) {
            if (Dot(n, plane_up) < 0.0f) n = n * -1.0f;
        } else {
            // A static top can carry a stance foot. Orient the normal from
            // the surface into the foot so a side or underside cannot count.
            constexpr double kMinUpwardSupport = 0.5;
            if (!world.GetBody(surface).isStatic || !(Dot(n, plane_up) >= kMinUpwardSupport)) continue;
        }
        out_contact[lu] = 1;
        accum[lu] = AverageUnitNormal(accum[lu], n);
        ++counts[lu];
    }
    for (std::size_t leg = 0; leg < 6; ++leg) {
        if (counts[leg] > 0) {
            const Vec3 u = Normalize(accum[leg]);
            out_normals[leg] = {u.x, u.y, u.z};
        }
    }
}

constexpr std::size_t kServeOutboundPacketBytes =
    physics_sim::kStateResponseBytes > physics_sim::kConfigAckBytes
    ? physics_sim::kStateResponseBytes
    : physics_sim::kConfigAckBytes;

struct ServePeerAddress {
    sockaddr_in addr{};
    socklen_t len{sizeof(sockaddr_in)};
};

using ServeInboundPayload = std::variant<
    physics_sim::acquisition::Query,
    hexapod_bridge::flow::SimQuery,
    hexapod_bridge::sonar::SimQuery,
    physics_sim::ConfigCommand,
    physics_sim::StateCorrection,
    physics_sim::StepCommand>;

struct ServeInboundMessage {
    ServePeerAddress peer{};
    ServeInboundPayload payload{};
    bool step_joint_target_velocities_present{false};
    DemoSteadyClock::time_point step_received{};
};

// Opt-in diagnostic only. No wire fields or scheduling changes.
struct ServeStepTiming {
    uint32_t sequence{};
    DemoSteadyClock::time_point received{}, started{}, queued{}, send_started{}, sent{};
    double solver_us{}, solver_cpu_us{}, native_us{}, lidar_us{};
    unsigned substeps{}, iterations{};
};

double StepWallUs(DemoSteadyClock::duration elapsed) {
    return std::chrono::duration<double, std::micro>(elapsed).count();
}

double StepThreadCpuUs() {
#if defined(CLOCK_THREAD_CPUTIME_ID)
    timespec stamp{};
    if (::clock_gettime(CLOCK_THREAD_CPUTIME_ID, &stamp) == 0)
        return double(stamp.tv_sec) * 1e6 + double(stamp.tv_nsec) * .001;
#endif
    return 0.;
}

struct ServeOutboundPacket {
    ServePeerAddress peer{};
    std::size_t size{0};
    std::array<std::byte, kServeOutboundPacketBytes> bytes{};
    ServeStepTiming step_timing{};
};

template <typename T>
class ServeMessageQueue {
public:
    void push(T value) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            queue_.push_back(std::move(value));
        }
        cv_.notify_one();
    }

    bool tryPop(T& out) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.empty()) {
            return false;
        }
        out = std::move(queue_.front());
        queue_.pop_front();
        return true;
    }

    bool waitPopFor(T& out, std::chrono::milliseconds timeout, const std::atomic<bool>& stop_requested) {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait_for(lock, timeout, [&]() { return !queue_.empty() || stop_requested.load(std::memory_order_acquire); });
        if (queue_.empty()) {
            return false;
        }
        out = std::move(queue_.front());
        queue_.pop_front();
        return true;
    }

    bool empty() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.empty();
    }

    void notifyAll() {
        cv_.notify_all();
    }

private:
    mutable std::mutex mutex_{};
    std::condition_variable cv_{};
    std::deque<T> queue_{};
};

int SetNonBlocking(int fd) {
    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0) {
        return -1;
    }
    if (::fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        return -1;
    }
    return 0;
}

bool WakeIoThread(int wake_fd) {
    if (wake_fd < 0) {
        return false;
    }
    const std::uint8_t byte = 1;
    const ssize_t written = ::write(wake_fd, &byte, sizeof(byte));
    return written == static_cast<ssize_t>(sizeof(byte)) || (written < 0 && errno == EAGAIN);
}

void DrainWakePipe(int wake_fd) {
    if (wake_fd < 0) {
        return;
    }
    std::array<std::uint8_t, 64> discard{};
    for (;;) {
        const ssize_t n = ::read(wake_fd, discard.data(), discard.size());
        if (n <= 0) {
            if (n < 0 && errno == EINTR) {
                continue;
            }
            break;
        }
        if (static_cast<std::size_t>(n) < discard.size()) {
            break;
        }
    }
}

template <typename Packet>
ServeOutboundPacket PackServeOutboundPacket(const ServePeerAddress& peer, const Packet& packet, std::size_t packet_size) {
    ServeOutboundPacket out{};
    out.peer = peer;
    out.size = std::min(packet_size, out.bytes.size());
    std::memcpy(out.bytes.data(), &packet, out.size);
    return out;
}

PreviewFrameSnapshot BuildPreviewFrameSnapshot(int frame_index,
                                              float sim_time_s,
                                              const TerrainPatch& terrain_patch,
                                              const World& world,
                                              const HexapodSceneObjects& scene,
                                              const std::vector<std::uint32_t>& obstacle_body_ids) {
    PreviewFrameSnapshot snapshot{};
    snapshot.frame_index = frame_index;
    snapshot.sim_time_s = sim_time_s;
    snapshot.terrain_patch = CaptureTerrainPatchFrameSnapshot(terrain_patch);
    snapshot.bodies.reserve(scene.body_ids.size() + obstacle_body_ids.size());
    for (const std::uint32_t body_id : scene.body_ids) {
        snapshot.bodies.push_back(PreviewBodySnapshot{body_id, world.GetBody(body_id)});
    }
    for (const std::uint32_t body_id : obstacle_body_ids) {
        snapshot.bodies.push_back(PreviewBodySnapshot{body_id, world.GetBody(body_id)});
    }
    return snapshot;
}

#if defined(MINPHYS3D_ENABLE_PINOCCHIO)
void MergeProximalDiagnostics(ProximalStepDiagnostics& aggregate,
                              const ProximalStepDiagnostics& current,
                              bool& haveAggregate) {
    if (!haveAggregate) {
        aggregate = current;
        haveAggregate = true;
        return;
    }

    if (static_cast<int>(current.status) > static_cast<int>(aggregate.status)) {
        aggregate.status = current.status;
    }
    if (current.failureReason != ProximalFailureReason::None) {
        aggregate.failureReason = current.failureReason;
    }
    aggregate.iterations = std::max(aggregate.iterations, current.iterations);
    aggregate.primalResidual = std::max(aggregate.primalResidual, current.primalResidual);
    aggregate.dualResidual = std::max(aggregate.dualResidual, current.dualResidual);
    aggregate.complementarityResidual = std::max(
        aggregate.complementarityResidual, current.complementarityResidual);
    aggregate.ncpDualResidual = std::max(aggregate.ncpDualResidual, current.ncpDualResidual);
    aggregate.ncpComplementarityResidual = std::max(
        aggregate.ncpComplementarityResidual, current.ncpComplementarityResidual);
    aggregate.coneResidual = std::max(aggregate.coneResidual, current.coneResidual);
    aggregate.compliantProjectedResidual = std::max(
        aggregate.compliantProjectedResidual, current.compliantProjectedResidual);
    aggregate.ncpCcpRecovery = aggregate.ncpCcpRecovery || current.ncpCcpRecovery;
    aggregate.peakNormalImpulse = std::max(
        aggregate.peakNormalImpulse, current.peakNormalImpulse);
    aggregate.peakFrictionImpulse = std::max(
        aggregate.peakFrictionImpulse, current.peakFrictionImpulse);
    aggregate.sumFrictionImpulseWorldX += current.sumFrictionImpulseWorldX;
    aggregate.sumFrictionImpulseWorldZ += current.sumFrictionImpulseWorldZ;
    aggregate.sumAbsFrictionImpulseWorldX += current.sumAbsFrictionImpulseWorldX;
    aggregate.sumAbsFrictionImpulseWorldZ += current.sumAbsFrictionImpulseWorldZ;
    aggregate.sumFrictionImpulseWorldY += current.sumFrictionImpulseWorldY;
    aggregate.contactDeltaVx += current.contactDeltaVx;
    aggregate.contactDeltaVz += current.contactDeltaVz;
    for (std::size_t leg = 0; leg < 6; ++leg) {
        aggregate.legFrictionImpulseWorldX[leg] += current.legFrictionImpulseWorldX[leg];
        aggregate.legFrictionImpulseWorldZ[leg] += current.legFrictionImpulseWorldZ[leg];
        aggregate.legNormalImpulse[leg] += current.legNormalImpulse[leg];
        aggregate.legPinocchioDriftTx[leg] = current.legPinocchioDriftTx[leg];
        aggregate.legWorldSlipTx[leg] = current.legWorldSlipTx[leg];
        aggregate.legWorldSlipTy[leg] = current.legWorldSlipTy[leg];
        aggregate.legTibiaVx[leg] = current.legTibiaVx[leg];
        aggregate.legSpinVx[leg] = current.legSpinVx[leg];
        aggregate.legT0x[leg] = current.legT0x[leg];
        aggregate.legFootVx[leg] = current.legFootVx[leg];
        aggregate.legFootX[leg] = current.legFootX[leg];
        aggregate.legFootPosVx[leg] = current.legFootPosVx[leg];
        aggregate.legFootVz[leg] = current.legFootVz[leg];
        aggregate.legFootZ[leg] = current.legFootZ[leg];
        aggregate.legFootPosVz[leg] = current.legFootPosVz[leg];
        aggregate.legContactCount[leg] = std::max(
            aggregate.legContactCount[leg], current.legContactCount[leg]);
    }
    aggregate.peakStructuralImpulse = std::max(
        aggregate.peakStructuralImpulse, current.peakStructuralImpulse);
    aggregate.peakActuatorImpulse = std::max(
        aggregate.peakActuatorImpulse, current.peakActuatorImpulse);
    aggregate.peakServoTorqueUtilization = std::max(
        aggregate.peakServoTorqueUtilization, current.peakServoTorqueUtilization);
    aggregate.preIntegrationLinearSpeed = std::max(
        aggregate.preIntegrationLinearSpeed, current.preIntegrationLinearSpeed);
    aggregate.preIntegrationAngularSpeed = std::max(
        aggregate.preIntegrationAngularSpeed, current.preIntegrationAngularSpeed);
    aggregate.maxContactPenetration = std::max(
        aggregate.maxContactPenetration, current.maxContactPenetration);
    aggregate.mechanicalEnergyDelta += current.mechanicalEnergyDelta;
    aggregate.actuatorWork += current.actuatorWork;
    aggregate.dynamicsTimeMs += current.dynamicsTimeMs;
    aggregate.contactSetupTimeMs += current.contactSetupTimeMs;
    aggregate.collisionTimeMs += current.collisionTimeMs;
    aggregate.constraintAssemblyTimeMs += current.constraintAssemblyTimeMs;
    aggregate.delassusTimeMs += current.delassusTimeMs;
    aggregate.admmTimeMs += current.admmTimeMs;
    aggregate.integrationTimeMs += current.integrationTimeMs;
    aggregate.totalStepTimeMs += current.totalStepTimeMs;
    aggregate.contactManifoldCount = std::max(
        aggregate.contactManifoldCount, current.contactManifoldCount);
    aggregate.contactConstraintCount = std::max(
        aggregate.contactConstraintCount, current.contactConstraintCount);
    aggregate.robotRobotManifoldCount = std::max(
        aggregate.robotRobotManifoldCount, current.robotRobotManifoldCount);
    aggregate.externalManifoldCount = std::max(
        aggregate.externalManifoldCount, current.externalManifoldCount);
    aggregate.contactPointCount = std::max(
        aggregate.contactPointCount, current.contactPointCount);
    aggregate.duplicateContactCount = std::max(
        aggregate.duplicateContactCount, current.duplicateContactCount);
    aggregate.delassusConditionEstimate = std::max(
        aggregate.delassusConditionEstimate, current.delassusConditionEstimate);
    aggregate.delassusMinEigenvalue = std::min(
        aggregate.delassusMinEigenvalue, current.delassusMinEigenvalue);
    aggregate.delassusMaxEigenvalue = std::max(
        aggregate.delassusMaxEigenvalue, current.delassusMaxEigenvalue);
    aggregate.admmRho = current.admmRho;
    aggregate.contactSetSignature = current.contactSetSignature;
    aggregate.warmStartResets = std::max(aggregate.warmStartResets, current.warmStartResets);
    aggregate.retries = std::max(aggregate.retries, current.retries);
    aggregate.rollbackCount = std::max(aggregate.rollbackCount, current.rollbackCount);
    aggregate.heldStateCount = std::max(aggregate.heldStateCount, current.heldStateCount);
    aggregate.unsupportedIslandCount = std::max(
        aggregate.unsupportedIslandCount, current.unsupportedIslandCount);
    if (current.worstContactId != 0) {
        aggregate.worstContactId = current.worstContactId;
    }
}
#endif

} // namespace

int RunPhysicsServeMode(std::uint16_t listen_port,
                        SinkKind preview_sink,
                        const std::string& preview_udp_host,
                        int preview_udp_port,
                        const std::string& scene_file,
                        int preview_emit_stride,
                        ResourceMonitoringMode resource_monitoring_mode) {
    const int fd = OpenUdpSocketWithRetry();
    if (fd < 0) {
        std::cerr << "[serve] socket() failed\n";
        std::perror("[serve] socket");
        return 1;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(listen_port);

    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::cerr << "[serve] bind port " << listen_port << " failed\n";
        ::close(fd);
        return 1;
    }

    if (SetNonBlocking(fd) != 0) {
        std::perror("[serve] fcntl(O_NONBLOCK)");
    }

    int wake_pipe[2]{-1, -1};
    if (::pipe(wake_pipe) != 0) {
        std::perror("[serve] pipe");
        ::close(fd);
        return 1;
    }
    if (SetNonBlocking(wake_pipe[0]) != 0 || SetNonBlocking(wake_pipe[1]) != 0) {
        std::perror("[serve] fcntl(wake_pipe)");
        ::close(wake_pipe[0]);
        ::close(wake_pipe[1]);
        ::close(fd);
        return 1;
    }

    World world(Vec3{0.0f, -9.81f, 0.0f});
    world.SetResourceMonitoringMode(resource_monitoring_mode);
    HexapodSceneObjects scene = BuildHexapodScene(world);
    RelaxBuiltInHexapodServos(world, scene);
    if (const char* torque_scale_env = std::getenv("HEXAPOD_SERVO_TORQUE_SCALE");
        torque_scale_env != nullptr && torque_scale_env[0] != '\0') {
        const double torque_scale = std::atof(torque_scale_env);
        if (torque_scale > 0.0 && std::abs(torque_scale - 1.0) > 1.0e-12) {
            for (const std::uint32_t joint_id : HexapodServoJointIds(scene)) {
                world.GetServoJointMutable(joint_id).maxServoTorque *= static_cast<Real>(torque_scale);
            }
        }
    }
    int solver_iterations = 8;
    physics_sim::PhysicsSolverMode solver_mode = physics_sim::PhysicsSolverMode::LegacyPgs;
#if defined(MINPHYS3D_ENABLE_PINOCCHIO)
    ProximalSolverSettings proximal_settings{};
    ProximalStepDiagnostics proximal_diagnostics{};
    const bool trace_proximal_failures = [] {
        const char* value = std::getenv("HEXAPOD_PROXIMAL_TRACE_FAILURES");
        return value != nullptr && value[0] != '\0' && value[0] != '0';
    }();
    std::uint64_t traced_proximal_failures = 0;
#endif
    AssimilationState assimilation_state{};
    TerrainPatchConfig terrain_config{};
    TerrainPatchSeed terrain_seed{};

    if (!scene_file.empty()) {
        std::string error;
        int appended_joints = 0;
        if (!AppendWorldFromMinphysSceneJsonFile(
                scene_file, world, solver_iterations, error, &appended_joints, &terrain_config, &terrain_seed)) {
            std::cerr << "[serve] failed to append scene file '" << scene_file << "': " << error << "\n";
            ::close(wake_pipe[0]);
            ::close(wake_pipe[1]);
            ::close(fd);
            return 1;
        }
        std::cout << "[serve] appended scene file '" << scene_file << "' joints=" << appended_joints << "\n";
    }

    TerrainPatch terrain_patch{terrain_config};
    const Vec3 initial_center = world.GetBody(scene.body).position;
    const Vec3 patch_center = terrain_seed.has_center ? terrain_seed.center : initial_center;
    const float plane_height = terrain_seed.has_plane_height ? terrain_seed.plane_height_m : world.GetBody(scene.plane).planeOffset;
    const Vec3 plane_normal = terrain_seed.has_plane_normal ? terrain_seed.plane_normal : world.GetBody(scene.plane).planeNormal;
    terrain_patch.initialize(world, patch_center, plane_height, plane_normal);
    SyncTerrainHeightfield(world, terrain_patch);
    bool has_unmodified_ground_plane = scene_file.empty();

    if (const char* no_contact_env = std::getenv("MINPHYS_HEXAPOD_NO_CONTACT_TEST");
        no_contact_env != nullptr && no_contact_env[0] != '\0' && no_contact_env[0] != '0') {
        world.SetGravity(Vec3{0.0f, 0.0f, 0.0f});
        world.ClearTerrainHeightfield();
        has_unmodified_ground_plane = false;
        // Keep normal robot self-collision active to expose internal instability.
        // "No contact" here means no terrain/ground contacts.
        std::cout << "[serve] MINPHYS_HEXAPOD_NO_CONTACT_TEST enabled (zero-g + terrain contacts disabled, self-collision enabled)\n";
    }

    const std::vector<std::uint32_t> obstacle_body_ids = CollectObstacleBodyIds(world, scene);

    JointSolverConfig joint_cfg = world.GetJointSolverConfig();
    joint_cfg.servoPositionPasses = 8;
    joint_cfg.hingeAnchorBiasFactor = 0.25f;
    joint_cfg.hingeAnchorDampingFactor = 0.3f;
    world.SetJointSolverConfig(joint_cfg);
    world.SetBodyVelocityLimits(5.0f, 15.0f);

    if (const char* disable_pre_corr = std::getenv("MINPHYS_DISABLE_VELOCITY_PRECORR");
        disable_pre_corr != nullptr && disable_pre_corr[0] != '\0' && disable_pre_corr[0] != '0') {
        auto articulation_cfg = world.GetArticulationConfig();
        articulation_cfg.enableVelocityPreCorrection = false;
        articulation_cfg.enableVelocityPreCorrectionFullForwardPass = false;
        articulation_cfg.enableVelocityPreCorrectionChassisCoupling = false;
        articulation_cfg.enableVelocityPreCorrectionChassisArticulatedTree = false;
        world.SetArticulationConfig(articulation_cfg);
        std::cout << "[serve] MINPHYS_DISABLE_VELOCITY_PRECORR enabled\n";
    }

    const std::array<std::uint32_t, 18> wire_joints = ServoJointIdsInWireOrder(scene);
#if defined(MINPHYS3D_ENABLE_PINOCCHIO)
    std::unique_ptr<PinocchioHexapodModel> pinocchio_model;
    pinocchio_model = std::make_unique<PinocchioHexapodModel>(world, scene, wire_joints);
    const bool traceAcceptedWork=[] {
        const char* value=std::getenv("HEXAPOD_ACCEPTED_SUBSTEP_WORK_TRACE");
        return value&&value[0]=='1'&&value[1]=='\0';
    }();
    pinocchio_model->enableAcceptedSubstepJournal(traceAcceptedWork);
#endif
    std::array<float, 18> prev_angles{};
    std::array<float, 18> previous_joint_targets{};
    for (std::size_t i = 0; i < wire_joints.size(); ++i) {
        prev_angles[i] = world.GetServoJointAngle(wire_joints[i]);
        previous_joint_targets[i] = world.GetServoJoint(wire_joints[i]).targetAngle;
    }

    bool configured = false;
    AsyncPreviewCounters preview_counters{};
    std::shared_ptr<FrameSink> preview_visual{};
    std::unique_ptr<AsyncPreviewDispatcher> preview_dispatcher{};
    int preview_frame = 0;
    float preview_sim_time_s = 0.0f;
    const int preview_stride = preview_emit_stride < 1 ? 1 : preview_emit_stride;
    std::uint64_t preview_step_counter = 0;

    ProcessResourceDiagnosticsState resource_diag{};
    resource_monitoring::SectionProfiler<kServeSectionLabels.size()> serve_profiler{kServeSectionLabels};
    ConfigureServeProfiler(serve_profiler, resource_monitoring_mode);

    CachedMatrixLidarFrame cached_lidar_frame{};
    std::uint64_t lidar_sim_time_us = 0;
    std::uint64_t next_lidar_capture_us = 0;

    auto refreshMatrixLidarFrame = [&](physics_sim::StateResponse& rsp,
                                       const Body& chassis,
                                       const float fusion_age_seconds,
                                       const bool advance_sensor_time) {
        if (advance_sensor_time && std::isfinite(fusion_age_seconds) && fusion_age_seconds > 0.0f) {
            lidar_sim_time_us += static_cast<std::uint64_t>(
                std::llround(static_cast<double>(fusion_age_seconds) * 1.0e6));
        }

        const bool need_capture = !cached_lidar_frame.valid || lidar_sim_time_us >= next_lidar_capture_us;
        if (!need_capture) {
            writeCachedMatrixLidarFrame(cached_lidar_frame, rsp);
            return;
        }

        {
            const auto scope = serve_profiler.scope(static_cast<std::size_t>(ServeSection::MatrixLidarScan));
            FillSimMatrixLidar64x8(world, scene, terrain_patch, chassis, rsp);
            (void)scope;
        }
        rsp.matrix_lidar_timestamp_us = lidar_sim_time_us == 0 ? 1ULL : lidar_sim_time_us;

        if (terrain_patch.config().lidar_fusion_enable) {
            std::vector<TerrainSample> lidar_samples;
            {
                const auto scope = serve_profiler.scope(static_cast<std::size_t>(ServeSection::MatrixLidarFusion));
                AppendMatrixLidarTerrainSamples(
                    world, scene, terrain_patch, chassis, rsp, terrain_patch.config(), lidar_samples);
                ApplyContactArbitrationToLidarSamples(
                    world, scene, assimilation_state, terrain_patch.config(), lidar_samples);
                (void)scope;
            }
            if (!lidar_samples.empty()) {
                Body& plane_body = world.GetBody(scene.plane);
                // LiDAR fusion intentionally follows response generation: the response reports what this
                // step saw, and the fused terrain influences subsequent contacts/rays.
                const auto scope =
                    serve_profiler.scope(static_cast<std::size_t>(ServeSection::TerrainPatchUpdate));
                terrain_patch.update(world,
                                     world.GetBody(scene.body).position,
                                     plane_body.planeOffset,
                                     plane_body.planeNormal,
                                     lidar_samples,
                                     fusion_age_seconds);
                SyncTerrainHeightfield(world, terrain_patch);
                (void)scope;
            }
        }

        cached_lidar_frame.valid = true;
        cached_lidar_frame.timestamp_us = rsp.matrix_lidar_timestamp_us;
        cached_lidar_frame.model = static_cast<std::uint8_t>(rsp.matrix_lidar_model);
        cached_lidar_frame.cols = rsp.matrix_lidar_cols;
        cached_lidar_frame.rows = rsp.matrix_lidar_rows;
        cached_lidar_frame.ranges_mm = rsp.matrix_lidar_ranges_mm;

        if (next_lidar_capture_us == 0) {
            next_lidar_capture_us = kMatrixLidarFramePeriodUs;
        }
        while (next_lidar_capture_us <= lidar_sim_time_us) {
            next_lidar_capture_us += kMatrixLidarFramePeriodUs;
        }
    };

    if (preview_sink == SinkKind::Udp) {
        preview_visual = std::shared_ptr<FrameSink>(MakeFrameSink(preview_sink, preview_udp_host, preview_udp_port).release());
        preview_dispatcher = std::make_unique<AsyncPreviewDispatcher>(
            [sink = preview_visual, &serve_profiler](const PreviewFrameSnapshot& frame) {
                {
                    const auto scopeBuild = serve_profiler.scope(static_cast<std::size_t>(ServeSection::PreviewBuild));
                    sink->begin_frame(frame.frame_index, frame.sim_time_s);
                    sink->emit_terrain_patch_snapshot(frame.terrain_patch);
                    for (const PreviewBodySnapshot& body : frame.bodies) {
                        sink->emit_body(body.id, body.body);
                    }
                    (void)scopeBuild;
                }
                {
                    const auto scopeFlush = serve_profiler.scope(static_cast<std::size_t>(ServeSection::PreviewFlush));
                    sink->end_frame();
                    (void)scopeFlush;
                }
            },
            &preview_counters);
    }

    std::cout << "[hexapod-physics-sim] serve mode UDP *:" << listen_port;
    if (preview_dispatcher != nullptr) {
        std::cout << "  preview UDP -> " << preview_udp_host << ":" << preview_udp_port;
        if (preview_stride > 1) {
            std::cout << "  preview_stride=" << preview_stride;
        }
    }
    std::cout << "  resource_monitoring=" << ResourceMonitoringModeLabel(resource_monitoring_mode);
    if (!scene_file.empty()) {
        std::cout << "  scene_file=" << scene_file;
    }
    std::cout << "\n";

    auto logResourceSnapshot = [&](const char* prefix = "[resource]") {
        if (stdout == nullptr) {
            return;
        }
        const DemoSteadyClock::time_point now = DemoSteadyClock::now();
        if (resource_diag.next_emit_at.time_since_epoch().count() != 0 && now < resource_diag.next_emit_at) {
            return;
        }

        const resource_monitoring::ProcessResourceSnapshot process_snapshot = resource_diag.sampler.sample();
        const bool sections_enabled = resource_monitoring_mode != ResourceMonitoringMode::Off;
        const std::string serve_sections_summary = sections_enabled
            ? resource_monitoring::formatResourceSectionSummary(serve_profiler.topSections(10))
            : "disabled";
        const std::string world_sections_summary = sections_enabled
            ? resource_monitoring::formatResourceSectionSummary(world.SnapshotResourceSections())
            : "disabled";
        const auto topology = world.SnapshotTopology();
        std::fprintf(stdout,
                     "%s process_resource=%s serve_sections=%s world_sections=%s topology={bodies=%u dynamic=%u awake=%u contacts=%u manifolds=%u islands=%u max_island_bodies=%u max_island_manifolds=%u max_island_joints=%u max_island_servos=%u} preview={enqueued=%llu sent=%llu dropped=%llu} terrain={adds=%llu cells=%llu emitted=%llu merges=%llu cache_hits=%llu dirty=%llu} face4={attempted=%llu used=%llu fallback_block2=%llu fallback_scalar=%llu blocked_coherence=%llu}\n",
                     prefix,
                     resource_monitoring::formatProcessResourceSnapshot(process_snapshot).c_str(),
                     serve_sections_summary.c_str(),
                     world_sections_summary.c_str(),
                     topology.bodyCount,
                     topology.dynamicBodyCount,
                     topology.awakeBodyCount,
                     topology.contactCount,
                     topology.manifoldCount,
                     topology.islandCount,
                     topology.maxIslandBodyCount,
                     topology.maxIslandManifoldCount,
                     topology.maxIslandJointCount,
                     topology.maxIslandServoCount,
                     static_cast<unsigned long long>(preview_counters.enqueued.load(std::memory_order_relaxed)),
                     static_cast<unsigned long long>(preview_counters.sent.load(std::memory_order_relaxed)),
                     static_cast<unsigned long long>(preview_counters.dropped.load(std::memory_order_relaxed)),
#if MINPHYS3D_SOLVER_TELEMETRY_ENABLED
                     static_cast<unsigned long long>(world.GetSolverTelemetry().terrainContactAdds),
                     static_cast<unsigned long long>(world.GetSolverTelemetry().terrainCellsTested),
                     static_cast<unsigned long long>(world.GetSolverTelemetry().terrainContactsEmitted),
                     static_cast<unsigned long long>(world.GetSolverTelemetry().terrainManifoldMerges),
                     static_cast<unsigned long long>(world.GetSolverTelemetry().terrainCacheHits),
                     static_cast<unsigned long long>(world.GetSolverTelemetry().terrainDirtyCellRefreshes),
                     static_cast<unsigned long long>(world.GetSolverTelemetry().face4Attempted),
                     static_cast<unsigned long long>(world.GetSolverTelemetry().face4Used),
                     static_cast<unsigned long long>(world.GetSolverTelemetry().face4FallbackToBlock2),
                     static_cast<unsigned long long>(world.GetSolverTelemetry().face4FallbackToScalar),
                     static_cast<unsigned long long>(world.GetSolverTelemetry().face4BlockedByFrictionCoherenceGate)
#else
                     0ULL,
                     0ULL,
                     0ULL,
                     0ULL,
                     0ULL,
                     0ULL,
                     0ULL,
                     0ULL,
                     0ULL,
                     0ULL,
                     0ULL
#endif
        );
        std::fflush(stdout);
        resource_diag.next_emit_at = now + resource_diag.emit_interval;
    };
    logResourceSnapshot();

    std::atomic<bool> shutdown_requested{false};
    std::atomic<int> serve_status{0};
    ServeMessageQueue<ServeInboundMessage> inbound_queue{};
    ServeMessageQueue<ServeOutboundPacket> outbound_queue{};
    const char* timing_env = std::getenv("HEXAPOD_SERVE_STEP_TIMING");
    const bool trace_step_timing = timing_env && std::strcmp(timing_env, "1") == 0;
    // IO-thread-owned buffer. Emit only after the client goes quiet, so trace
    // formatting/pipe writes do not sit on the measured response path.
    std::vector<ServeStepTiming> step_timings;
    if (trace_step_timing) step_timings.reserve(4096);
    unsigned step_timing_dropped=0;
    auto flushStepTimings = [&]() {
        for (const auto& row : step_timings) {
            std::fprintf(stderr, "serve_step_timing %u %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f %u %u\n",
                row.sequence, StepWallUs(row.started-row.received),
                StepWallUs(row.queued-row.started), StepWallUs(row.send_started-row.queued),
                StepWallUs(row.sent-row.send_started), row.solver_us, row.solver_cpu_us,
                row.native_us, row.lidar_us, row.substeps, row.iterations);
        }
        step_timings.clear();
        if (step_timing_dropped) std::fprintf(stderr, "serve_step_timing_dropped %u\n", step_timing_dropped);
        step_timing_dropped=0;
    };

    auto requestShutdown = [&]() {
        shutdown_requested.store(true, std::memory_order_release);
        inbound_queue.notifyAll();
        outbound_queue.notifyAll();
        (void)WakeIoThread(wake_pipe[1]);
    };

    auto drainOutboundPackets = [&]() {
        ServeOutboundPacket outbound{};
        while (outbound_queue.tryPop(outbound)) {
            const auto scope = serve_profiler.scope(static_cast<std::size_t>(ServeSection::SendResponse));
            if (outbound.step_timing.sequence) outbound.step_timing.send_started=DemoSteadyClock::now();
            (void)::sendto(
                fd,
                outbound.bytes.data(),
                outbound.size,
                0,
                reinterpret_cast<const sockaddr*>(&outbound.peer.addr),
                outbound.peer.len);
            if (outbound.step_timing.sequence) {
                outbound.step_timing.sent=DemoSteadyClock::now();
                if (step_timings.size()<4096) step_timings.push_back(outbound.step_timing);
                else ++step_timing_dropped;
            }
            (void)scope;
        }
    };

    std::thread io_thread([&]() {
        std::vector<std::byte> recv_buf(kRecvBufBytes);
        for (;;) {
            drainOutboundPackets();
            if (shutdown_requested.load(std::memory_order_acquire) && outbound_queue.empty()) {
                if(trace_step_timing)flushStepTimings();
                break;
            }
            if(trace_step_timing&&!step_timings.empty()&&
               DemoSteadyClock::now()-step_timings.back().sent>=std::chrono::milliseconds(60))flushStepTimings();

            struct pollfd pfds[2]{};
            pfds[0].fd = fd;
            pfds[0].events = POLLIN;
            pfds[1].fd = wake_pipe[0];
            pfds[1].events = POLLIN;

            int poll_rc = 0;
            {
                const auto scopePoll = serve_profiler.scope(static_cast<std::size_t>(ServeSection::PollWait));
                poll_rc = ::poll(pfds, 2, 5);
                (void)scopePoll;
            }
            if (poll_rc < 0) {
                if (errno == EINTR) {
                    continue;
                }
                std::cerr << "[serve] poll failed\n";
                serve_status.store(1, std::memory_order_release);
                requestShutdown();
                break;
            }

            if ((pfds[1].revents & POLLIN) != 0) {
                DrainWakePipe(wake_pipe[0]);
            }

            if ((pfds[0].revents & POLLIN) != 0) {
                for (;;) {
                    ServePeerAddress peer{};
                    ssize_t n = 0;
                    {
                        const auto scopeRecv = serve_profiler.scope(static_cast<std::size_t>(ServeSection::RecvDatagram));
                        n = ::recvfrom(
                            fd,
                            reinterpret_cast<char*>(recv_buf.data()),
                            recv_buf.size(),
                            0,
                            reinterpret_cast<sockaddr*>(&peer.addr),
                            &peer.len);
                        (void)scopeRecv;
                    }
                    if (n < 0) {
                        if (errno == EAGAIN || errno == EWOULDBLOCK) {
                            break;
                        }
                        if (errno == EINTR) {
                            continue;
                        }
                        std::cerr << "[serve] recvfrom failed\n";
                        serve_status.store(1, std::memory_order_release);
                        requestShutdown();
                        return;
                    }
                    if (n < 1) {
                        continue;
                    }

                    const auto* bytes = reinterpret_cast<const std::byte*>(recv_buf.data());
                    const std::uint8_t mtype = static_cast<std::uint8_t>(*bytes);
                    if(mtype==10){
                        physics_sim::acquisition::Query query;
                        if(physics_sim::acquisition::decode_query(bytes,static_cast<size_t>(n),query))
                            inbound_queue.push(ServeInboundMessage{peer,query});
                        continue;
                    }
                    if (mtype == 6) {
                        hexapod_bridge::sonar::SimQuery query;
                        if (hexapod_bridge::sonar::decode_sim_query(bytes, static_cast<size_t>(n), query))
                            inbound_queue.push(ServeInboundMessage{peer, query});
                        continue;
                    }
                    if(mtype==8) {
                        hexapod_bridge::flow::SimQuery query;
                        if(hexapod_bridge::flow::decode_sim_query(bytes,static_cast<size_t>(n),query))
                            inbound_queue.push(ServeInboundMessage{peer,query});
                        continue;
                    }
                    if (mtype == static_cast<std::uint8_t>(physics_sim::MessageType::ConfigCommand)) {
                        physics_sim::ConfigCommand cmd{};
                        const auto scope = serve_profiler.scope(static_cast<std::size_t>(ServeSection::DecodeConfig));
                        if (!physics_sim::tryDecodeConfigCommand(bytes, static_cast<std::size_t>(n), cmd)) {
                            continue;
                        }
                        (void)scope;
                        inbound_queue.push(ServeInboundMessage{peer, cmd});
                        continue;
                    }
                    if (mtype == static_cast<std::uint8_t>(physics_sim::MessageType::StateCorrection)) {
                        physics_sim::StateCorrection correction{};
                        const auto scope = serve_profiler.scope(static_cast<std::size_t>(ServeSection::DecodeCorrection));
                        if (!physics_sim::tryDecodeStateCorrection(bytes, static_cast<std::size_t>(n), correction)) {
                            continue;
                        }
                        (void)scope;
                        inbound_queue.push(ServeInboundMessage{peer, correction});
                        continue;
                    }
                    if (mtype == static_cast<std::uint8_t>(physics_sim::MessageType::StepCommand)) {
                        physics_sim::StepCommand step{};
                        bool velocities_present = false;
                        const auto scope = serve_profiler.scope(static_cast<std::size_t>(ServeSection::DecodeStep));
                        if (!physics_sim::tryDecodeStepCommand(
                                bytes, static_cast<std::size_t>(n), step, &velocities_present)) {
                            continue;
                        }
                        (void)scope;
                        inbound_queue.push(ServeInboundMessage{peer, step, velocities_present,
                            trace_step_timing?DemoSteadyClock::now():DemoSteadyClock::time_point{}});
                    }
                }
            }
        }
    });

    physics_sim::StateResponse rsp{};
    uint64_t sonar_sequence = 0;
    uint64_t flow_sequence=0;
    std::array<uint8_t,16> flow_stream{};
    const auto flow_epoch=std::chrono::steady_clock::now().time_since_epoch().count();
    std::memcpy(flow_stream.data(),&flow_epoch,sizeof(flow_epoch));
    const auto flow_pid=getpid();std::memcpy(flow_stream.data()+8,&flow_pid,sizeof(flow_pid));
    NativeSensorSampler native_sensors(flow_stream);
    uint32_t native_latest_step=0;
    ServePeerAddress native_peer{},native_step_peer{},native_latest_step_peer{};
    auto sameNativePeer=[&](const ServePeerAddress& p){
        return p.addr.sin_addr.s_addr==native_peer.addr.sin_addr.s_addr&&p.addr.sin_port==native_peer.addr.sin_port;
    };
    static_assert(sizeof(physics_sim::acquisition::Reply)<=kServeOutboundPacketBytes);
    for (;;) {
        ServeInboundMessage inbound{};
        if (!inbound_queue.waitPopFor(inbound, std::chrono::milliseconds(100), shutdown_requested)) {
            if (shutdown_requested.load(std::memory_order_acquire) && inbound_queue.empty()) {
                break;
            }
            logResourceSnapshot();
            continue;
        }

        const auto step_started = trace_step_timing?DemoSteadyClock::now():DemoSteadyClock::time_point{};
        if (const auto* cmd = std::get_if<physics_sim::ConfigCommand>(&inbound.payload)) {
            native_sensors.invalidate(); // No continuity across changed dynamics/configuration.
            native_latest_step=0;
            {
                const auto scope = serve_profiler.scope(static_cast<std::size_t>(ServeSection::ApplyConfig));
                world.SetGravity(Vec3{(*cmd).gravity[0], (*cmd).gravity[1], (*cmd).gravity[2]});
                solver_iterations = (*cmd).solver_iterations > 0 ? (*cmd).solver_iterations : 8;
                solver_mode = (*cmd).solver_mode;
#if defined(MINPHYS3D_ENABLE_PINOCCHIO)
                proximal_settings.maxIterations = solver_iterations;
                proximal_settings.proximalMu = std::max(1.0e-12, static_cast<double>((*cmd).proximal_mu));
                proximal_settings.absoluteTolerance = std::max(1.0e-12, static_cast<double>((*cmd).absolute_tolerance));
                proximal_settings.relativeTolerance = std::max(1.0e-12, static_cast<double>((*cmd).relative_tolerance));
                proximal_settings.contactRegularization = std::max(1.0e-14, static_cast<double>((*cmd).contact_regularization));
                proximal_settings.compliantContact =
                    solver_mode == physics_sim::PhysicsSolverMode::PinocchioProximalCompliant;
#endif
#if !defined(MINPHYS3D_ENABLE_PINOCCHIO)
                if (physics_sim::usesPinocchioProximal(solver_mode)) {
                    solver_mode = physics_sim::PhysicsSolverMode::LegacyPgs;
                }
#endif
                configured = true;
                (void)scope;
            }

            physics_sim::ConfigAck ack{};
            ack.message_type = static_cast<std::uint8_t>(physics_sim::MessageType::ConfigAck);
            ack.body_count = world.GetBodyCount() - (world.HasTerrainHeightfield() ? 1u : 0u);
            ack.joint_count = world.GetServoJointCount();
            outbound_queue.push(PackServeOutboundPacket(inbound.peer, ack, physics_sim::kConfigAckBytes));
            (void)WakeIoThread(wake_pipe[1]);
            logResourceSnapshot();
            continue;
        }

        if (const auto* correction = std::get_if<physics_sim::StateCorrection>(&inbound.payload)) {
            // Terrain or contact hints can change the collision surface away
            // from the base plane. Retire the flat-scene evidence for this run.
            if ((correction->flags & (physics_sim::kStateCorrectionTerrainValid |
                                      physics_sim::kStateCorrectionContactValid)) != 0) {
                has_unmodified_ground_plane = false;
            }
            native_sensors.invalidate(); // Includes terrain/pose/twist discontinuities.
            native_latest_step=0;
            AssimilationReport correction_report{};
            {
                const auto scope = serve_profiler.scope(static_cast<std::size_t>(ServeSection::ApplyCorrection));
                correction_report = ApplyStateCorrection(
                    world, scene, *correction, assimilation_state, terrain_patch, &serve_profiler);
                (void)scope;
            }
#if defined(MINPHYS3D_ENABLE_PINOCCHIO)
            const bool correction_changes_dynamics =
                (correction->flags & (physics_sim::kStateCorrectionPoseValid
                                      | physics_sim::kStateCorrectionTwistValid
                                      | physics_sim::kStateCorrectionTerrainValid)) != 0;
            if (correction_changes_dynamics
                && physics_sim::usesPinocchioProximal(solver_mode)
                && !pinocchio_model->synchronizeAfterExternalCorrection(world, proximal_settings)) {
                std::cerr << "[serve] failed to synchronize proximal state after correction mode="
                          << static_cast<unsigned>(correction_report.mode) << "\n";
            }
#endif
            (void)correction_report;
            cached_lidar_frame.valid = false;
            lidar_sim_time_us = std::max(lidar_sim_time_us + 1, next_lidar_capture_us);
            logResourceSnapshot();
            continue;
        }

        if(const auto* query=std::get_if<physics_sim::acquisition::Query>(&inbound.payload)){
            if(query->action==physics_sim::acquisition::Action::Start&&native_sensors.active()&&!sameNativePeer(inbound.peer))
                native_sensors.invalidate();
            auto reply=native_sensors.query(*query,native_latest_step,world,scene,terrain_patch);
            if(reply.status==physics_sim::acquisition::Status::Ok){
                if(query->action==physics_sim::acquisition::Action::Start){
                    native_peer=inbound.peer;native_step_peer=native_latest_step_peer;
                }
                else if(!sameNativePeer(inbound.peer))reply.status=physics_sim::acquisition::Status::EpochMismatch;
            }
            outbound_queue.push(PackServeOutboundPacket(inbound.peer,reply,sizeof(reply)));
            (void)WakeIoThread(wake_pipe[1]);continue;
        }
        if(const auto* query=std::get_if<hexapod_bridge::flow::SimQuery>(&inbound.payload)) {
            namespace f=hexapod_bridge::flow;
            f::Mount mount;mount.configured=true;
            for(size_t i=0;i<3;++i){mount.position_m[i]=query->position_m[i];mount.x[i]=query->x[i];mount.y[i]=query->y[i];}
            auto sample=SampleMountedSimFlow(world,scene,terrain_patch,mount);
            sample.stream=flow_stream;sample.sequence=sample.range_sequence=sample.flow_sequence=++flow_sequence;
            f::SimReply reply;const auto bytes=f::response(query->nonce,sample);
            std::copy(bytes.begin(),bytes.end(),reply.observation.begin());
            outbound_queue.push(PackServeOutboundPacket(inbound.peer,reply,sizeof(reply)));
            (void)WakeIoThread(wake_pipe[1]);
            continue; // No stepping, target write, configuration or assimilation.
        }
        if (const auto* query = std::get_if<hexapod_bridge::sonar::SimQuery>(&inbound.payload)) {
            namespace sonar = hexapod_bridge::sonar;
            const Real hit = CastMountedSimSonar(world, scene, terrain_patch, query->position_m, query->beam_axis);
            sonar::Snapshot sample; sample.stream[0] = 1; sample.sequence = ++sonar_sequence;
            sample.status = hit < 0 ? sonar::Status::NoEcho : sonar::Status::OutOfRange;
            if (hit >= .02 && hit <= 4) {
                sample.status = sonar::Status::Plausible;
                sample.pulse_ns = static_cast<uint64_t>(std::llround(hit * 2e9 / sample.sound_speed_mps));
                sample.distance_m = sample.pulse_ns * sample.sound_speed_mps / 2e9;
            }
            sonar::SimReply reply;
            const auto encoded = sonar::response(query->nonce, sample);
            std::copy(encoded.begin(), encoded.end(), reply.observation.begin());
            outbound_queue.push(PackServeOutboundPacket(inbound.peer, reply, sizeof(reply)));
            (void)WakeIoThread(wake_pipe[1]);
            continue; // Read-only: no physics step, actuator update or assimilation.
        }
        const auto* step = std::get_if<physics_sim::StepCommand>(&inbound.payload);
        if (step == nullptr) {
            logResourceSnapshot();
            continue;
        }
        if (!configured) {
            logResourceSnapshot();
            continue;
        }

        if (step->sequence_id == 0) {
            rsp = physics_sim::StateResponse{};
            rsp.message_type = static_cast<std::uint8_t>(physics_sim::MessageType::StateResponse);
            rsp.sequence_id = 0;
            rsp.solver_status = physics_sim::SolverStatus::Healthy;

            const Body& chassis = world.GetBody(scene.body);
            rsp.body_position = {chassis.position.x, chassis.position.y, chassis.position.z};
            rsp.body_orientation = {
                chassis.orientation.w,
                chassis.orientation.x,
                chassis.orientation.y,
                chassis.orientation.z,
            };
            rsp.body_linear_velocity = {chassis.velocity.x, chassis.velocity.y, chassis.velocity.z};
            rsp.body_angular_velocity = {
                chassis.angularVelocity.x,
                chassis.angularVelocity.y,
                chassis.angularVelocity.z,
            };
            const auto gravity = world.GetGravity();
            rsp.world_gravity = {static_cast<float>(gravity.x), static_cast<float>(gravity.y),
                                 static_cast<float>(gravity.z)};
            for (std::size_t i = 0; i < wire_joints.size(); ++i) {
                rsp.joint_angles[i] = world.GetServoJointAngle(wire_joints[i]);
                rsp.joint_velocities[i] = 0.0f;
            }
            {
                const auto scope = serve_profiler.scope(static_cast<std::size_t>(ServeSection::PackResponse));
                FillFootContactsFromManifolds(world, scene, rsp.foot_contacts, rsp.foot_contact_normals);
                FillObstacleFootprints(world, obstacle_body_ids, rsp);
                refreshMatrixLidarFrame(rsp, world.GetBody(scene.body), 0.0f, false);
                (void)scope;
            }
            outbound_queue.push(PackServeOutboundPacket(inbound.peer, rsp, physics_sim::kStateResponseBytes));
            (void)WakeIoThread(wake_pipe[1]);
            logResourceSnapshot();
            continue;
        }

        if (step->dt_seconds <= 0.0f || !std::isfinite(step->dt_seconds)) {
            logResourceSnapshot();
            continue;
        }
        if(native_sensors.active()&&(inbound.peer.addr.sin_addr.s_addr!=native_step_peer.addr.sin_addr.s_addr||
           inbound.peer.addr.sin_port!=native_step_peer.addr.sin_port))native_sensors.invalidate();

        {
            const auto scope = serve_profiler.scope(static_cast<std::size_t>(ServeSection::ApplyJointTargets));
            for (std::size_t i = 0; i < wire_joints.size(); ++i) {
                ServoJoint& sj = world.GetServoJointMutable(wire_joints[i]);
                if (inbound.step_joint_target_velocities_present) {
                    sj.targetVelocity = static_cast<double>(step->joint_target_velocities[i]);
                } else {
                    sj.targetVelocity = WrapAngleRad(step->joint_targets[i] - previous_joint_targets[i])
                        / step->dt_seconds;
                }
                sj.targetAngle = step->joint_targets[i];
                previous_joint_targets[i] = step->joint_targets[i];
            }
            (void)scope;
        }

        for (std::size_t i = 0; i < wire_joints.size(); ++i) {
            prev_angles[i] = world.GetServoJointAngle(wire_joints[i]);
        }

        const float max_physics_substep =
            physics_sim::usesPinocchioProximal(solver_mode)
            ? kProximalMaxPhysicsSubstepSeconds
            : kServeMaxPhysicsSubstepSeconds;
        const int physics_substeps = std::clamp(
            static_cast<int>(std::ceil(
                step->dt_seconds / max_physics_substep - kSubstepRatioRoundingTolerance)),
            1,
            kServeMaxPhysicsSubsteps);
        const float substep_dt = step->dt_seconds / static_cast<float>(physics_substeps);
        // Corrections/configuration have already been applied. Do not turn
        // their discontinuities into apparent physical acceleration.
        const auto linear_before = world.GetBody(scene.body).velocity;
        const auto angular_before = world.GetBody(scene.body).angularVelocity;
        ServeStepTiming timing{.sequence=trace_step_timing?step->sequence_id:0,
                               .received=inbound.step_received,.started=step_started};
        bool completed_physics_interval = true;
        {
            const auto scope = serve_profiler.scope(static_cast<std::size_t>(ServeSection::PhysicsStep));
#if defined(MINPHYS3D_ENABLE_PINOCCHIO)
            bool have_proximal_diagnostics = false;
            if (physics_sim::usesPinocchioProximal(solver_mode)) {
                pinocchio_model->setCommandInterval(static_cast<double>(step->dt_seconds));
            }
#endif
            NativeImageRate image_before{};
            // Sample each distinct endpoint once. Within this uninterrupted
            // step, the previous right endpoint is the next left endpoint.
            // Do not reuse across step/configuration/correction boundaries.
            if(native_sensors.active()){
                const auto began=trace_step_timing?DemoSteadyClock::now():DemoSteadyClock::time_point{};
                image_before=SampleNativeImageRate(world,scene,terrain_patch,native_sensors.cameraMount());
                if(trace_step_timing)timing.native_us+=StepWallUs(DemoSteadyClock::now()-began);
            }
            for (int substep_index = 0; substep_index < physics_substeps; ++substep_index) {
                const auto solver_started=trace_step_timing?DemoSteadyClock::now():DemoSteadyClock::time_point{};
                const double cpu_started=trace_step_timing?StepThreadCpuUs():0.;
                if (physics_sim::usesPinocchioProximal(solver_mode)) {
#if defined(MINPHYS3D_ENABLE_PINOCCHIO)
                    ProximalStepDiagnostics substep_diagnostics{};
                    const bool usable = pinocchio_model->stepProximal(
                        world, substep_dt, proximal_settings, substep_diagnostics);
                    if(traceAcceptedWork){
                        std::vector<PinocchioHexapodModel::AcceptedSubstep> samples;
                        const bool complete=pinocchio_model->debugLastAcceptedSubsteps(samples);
                        std::ostringstream line;
                        WriteAcceptedSubstepTrace(line,step->sequence_id,substep_index,usable,complete,samples);
                        std::cerr << line.str();
                    }
                    MergeProximalDiagnostics(
                        proximal_diagnostics, substep_diagnostics, have_proximal_diagnostics);
                    if (!usable) {
                        if(trace_step_timing){
                            timing.solver_cpu_us+=StepThreadCpuUs()-cpu_started;
                            timing.solver_us+=StepWallUs(DemoSteadyClock::now()-solver_started);
                            ++timing.substeps;
                        }
                        completed_physics_interval = false;
                        break;
                    }
#else
                    completed_physics_interval = false;
                    break;
#endif
                } else {
                    world.Step(substep_dt, solver_iterations);
                }
                if(trace_step_timing){
                    timing.solver_cpu_us+=StepThreadCpuUs()-cpu_started;
                    timing.solver_us+=StepWallUs(DemoSteadyClock::now()-solver_started);
                    ++timing.substeps;
                }
                if(native_sensors.active()){
                    const auto began=trace_step_timing?DemoSteadyClock::now():DemoSteadyClock::time_point{};
                    const auto image_after=SampleNativeImageRate(world,scene,terrain_patch,native_sensors.cameraMount());
                    native_sensors.addSubstep(image_before,image_after,substep_dt);
                    image_before=image_after;
                    if(trace_step_timing)timing.native_us+=StepWallUs(DemoSteadyClock::now()-began);
                }
            }
            (void)scope;
        }

        native_latest_step=step->sequence_id;
        native_latest_step_peer=inbound.peer;
        const auto sensor_finish_started=trace_step_timing?DemoSteadyClock::now():DemoSteadyClock::time_point{};
        native_sensors.finishStep(step->sequence_id,step->dt_seconds,completed_physics_interval,
            world,scene,terrain_patch);
        if(trace_step_timing)timing.native_us+=StepWallUs(DemoSteadyClock::now()-sensor_finish_started);

        rsp = physics_sim::StateResponse{};
        rsp.message_type = static_cast<std::uint8_t>(physics_sim::MessageType::StateResponse);
        rsp.sequence_id = step->sequence_id;
        if (physics_sim::usesPinocchioProximal(solver_mode)) {
#if defined(MINPHYS3D_ENABLE_PINOCCHIO)
            rsp.solver_status = static_cast<physics_sim::SolverStatus>(proximal_diagnostics.status);
            rsp.solver_iterations = static_cast<std::uint16_t>(std::max(0, proximal_diagnostics.iterations));
            rsp.solver_primal_residual = static_cast<float>(proximal_diagnostics.primalResidual);
            rsp.solver_dual_residual = static_cast<float>(proximal_diagnostics.dualResidual);
            rsp.solver_complementarity_residual = static_cast<float>(proximal_diagnostics.complementarityResidual);
            rsp.solver_rollback_count = proximal_diagnostics.rollbackCount;
            rsp.solver_failure_reason = static_cast<physics_sim::SolverFailureReason>(
                proximal_diagnostics.failureReason);
            rsp.solver_ncp_dual_residual = static_cast<float>(proximal_diagnostics.ncpDualResidual);
            rsp.solver_ncp_complementarity_residual =
                static_cast<float>(proximal_diagnostics.ncpComplementarityResidual);
            rsp.solver_cone_residual = static_cast<float>(proximal_diagnostics.coneResidual);
            rsp.solver_compliant_projected_residual =
                static_cast<float>(proximal_diagnostics.compliantProjectedResidual);
            rsp.solver_peak_normal_impulse = static_cast<float>(proximal_diagnostics.peakNormalImpulse);
            rsp.solver_peak_friction_impulse = static_cast<float>(proximal_diagnostics.peakFrictionImpulse);
            rsp.solver_sum_friction_impulse_world_x =
                static_cast<float>(proximal_diagnostics.sumFrictionImpulseWorldX);
            rsp.solver_sum_friction_impulse_world_z =
                static_cast<float>(proximal_diagnostics.sumFrictionImpulseWorldZ);
            rsp.solver_sum_abs_friction_impulse_world_x =
                static_cast<float>(proximal_diagnostics.sumAbsFrictionImpulseWorldX);
            rsp.solver_sum_abs_friction_impulse_world_z =
                static_cast<float>(proximal_diagnostics.sumAbsFrictionImpulseWorldZ);
            rsp.solver_sum_friction_impulse_world_y =
                static_cast<float>(proximal_diagnostics.sumFrictionImpulseWorldY);
            rsp.solver_contact_delta_vx = static_cast<float>(proximal_diagnostics.contactDeltaVx);
            rsp.solver_contact_delta_vz = static_cast<float>(proximal_diagnostics.contactDeltaVz);
            rsp.solver_leg_normal_impulse_valid = 1;
            for (std::size_t leg = 0; leg < 6; ++leg) {
                rsp.solver_leg_normal_impulse[leg] =
                    static_cast<float>(proximal_diagnostics.legNormalImpulse[leg]);
                rsp.solver_leg_friction_impulse_world_x[leg] =
                    static_cast<float>(proximal_diagnostics.legFrictionImpulseWorldX[leg]);
                rsp.solver_leg_friction_impulse_world_z[leg] =
                    static_cast<float>(proximal_diagnostics.legFrictionImpulseWorldZ[leg]);
                rsp.solver_leg_pinocchio_drift_tx[leg] =
                    static_cast<float>(proximal_diagnostics.legPinocchioDriftTx[leg]);
                rsp.solver_leg_world_slip_tx[leg] =
                    static_cast<float>(proximal_diagnostics.legWorldSlipTx[leg]);
                rsp.solver_leg_world_slip_ty[leg] =
                    static_cast<float>(proximal_diagnostics.legWorldSlipTy[leg]);
                rsp.solver_leg_contact_count[leg] = proximal_diagnostics.legContactCount[leg];
                rsp.solver_leg_tibia_vx[leg] =
                    static_cast<float>(proximal_diagnostics.legTibiaVx[leg]);
                rsp.solver_leg_spin_vx[leg] =
                    static_cast<float>(proximal_diagnostics.legSpinVx[leg]);
                rsp.solver_leg_t0_x[leg] =
                    static_cast<float>(proximal_diagnostics.legT0x[leg]);
                rsp.solver_leg_foot_vx[leg] =
                    static_cast<float>(proximal_diagnostics.legFootVx[leg]);
                rsp.solver_leg_foot_x[leg] =
                    static_cast<float>(proximal_diagnostics.legFootX[leg]);
                rsp.solver_leg_foot_pos_vx[leg] =
                    static_cast<float>(proximal_diagnostics.legFootPosVx[leg]);
                rsp.solver_leg_foot_vz[leg] =
                    static_cast<float>(proximal_diagnostics.legFootVz[leg]);
                rsp.solver_leg_foot_z[leg] =
                    static_cast<float>(proximal_diagnostics.legFootZ[leg]);
                rsp.solver_leg_foot_pos_vz[leg] =
                    static_cast<float>(proximal_diagnostics.legFootPosVz[leg]);
            }
            rsp.solver_peak_structural_impulse = static_cast<float>(proximal_diagnostics.peakStructuralImpulse);
            rsp.solver_peak_actuator_impulse = static_cast<float>(proximal_diagnostics.peakActuatorImpulse);
            rsp.solver_peak_servo_torque_utilization =
                static_cast<float>(proximal_diagnostics.peakServoTorqueUtilization);
            rsp.solver_preintegration_linear_speed =
                static_cast<float>(proximal_diagnostics.preIntegrationLinearSpeed);
            rsp.solver_preintegration_angular_speed =
                static_cast<float>(proximal_diagnostics.preIntegrationAngularSpeed);
            rsp.solver_chassis_preintegration_angular_speed =
                static_cast<float>(proximal_diagnostics.chassisPreIntegrationAngularSpeed);
            rsp.solver_max_link_preintegration_angular_speed =
                static_cast<float>(proximal_diagnostics.maxLinkPreIntegrationAngularSpeed);
            rsp.solver_speed_limit_frame =
                static_cast<std::uint8_t>(proximal_diagnostics.speedLimitFrame);
            rsp.solver_speed_limit_support =
                static_cast<std::uint8_t>(proximal_diagnostics.speedLimitSupport);
            rsp.solver_max_contact_penetration =
                static_cast<float>(proximal_diagnostics.maxContactPenetration);
            rsp.solver_mechanical_energy_delta =
                static_cast<float>(proximal_diagnostics.mechanicalEnergyDelta);
            rsp.solver_actuator_work = static_cast<float>(proximal_diagnostics.actuatorWork);
            rsp.solver_dynamics_time_ms =
                static_cast<float>(proximal_diagnostics.dynamicsTimeMs);
            rsp.solver_contact_setup_time_ms =
                static_cast<float>(proximal_diagnostics.contactSetupTimeMs);
            rsp.solver_collision_time_ms =
                static_cast<float>(proximal_diagnostics.collisionTimeMs);
            rsp.solver_constraint_assembly_time_ms =
                static_cast<float>(proximal_diagnostics.constraintAssemblyTimeMs);
            rsp.solver_delassus_time_ms =
                static_cast<float>(proximal_diagnostics.delassusTimeMs);
            rsp.solver_admm_time_ms = static_cast<float>(proximal_diagnostics.admmTimeMs);
            rsp.solver_integration_time_ms =
                static_cast<float>(proximal_diagnostics.integrationTimeMs);
            rsp.solver_total_step_time_ms =
                static_cast<float>(proximal_diagnostics.totalStepTimeMs);
            rsp.solver_admm_rho = static_cast<float>(proximal_diagnostics.admmRho);
            rsp.solver_delassus_condition_estimate =
                static_cast<float>(proximal_diagnostics.delassusConditionEstimate);
            rsp.solver_contact_manifold_count = static_cast<std::uint32_t>(
                proximal_diagnostics.contactManifoldCount);
            rsp.solver_contact_constraint_count = static_cast<std::uint32_t>(
                proximal_diagnostics.contactConstraintCount);
            rsp.solver_warm_start_reset_count = proximal_diagnostics.warmStartResets;
            rsp.solver_retry_count = proximal_diagnostics.retries;
            rsp.solver_held_state_count = proximal_diagnostics.heldStateCount;
            rsp.solver_unsupported_island_count = proximal_diagnostics.unsupportedIslandCount;
            rsp.solver_worst_contact_id = proximal_diagnostics.worstContactId;
            rsp.solver_contact_set_signature =
                proximal_diagnostics.contactSetSignature;
            if (trace_proximal_failures
                && proximal_diagnostics.status == ProximalStepStatus::HeldLastGood) {
                ++traced_proximal_failures;
                if (traced_proximal_failures <= 12 || traced_proximal_failures % 250 == 0) {
                    std::cerr << "[proximal-failure] seq=" << step->sequence_id
                              << " reason=" << static_cast<int>(proximal_diagnostics.failureReason)
                              << " iterations=" << proximal_diagnostics.iterations
                              << " primal=" << proximal_diagnostics.primalResidual
                              << " dual=" << proximal_diagnostics.dualResidual
                              << " comp=" << proximal_diagnostics.complementarityResidual
                              << " ncp_dual=" << proximal_diagnostics.ncpDualResidual
                              << " ncp_comp=" << proximal_diagnostics.ncpComplementarityResidual
                              << " cone=" << proximal_diagnostics.coneResidual
                              << " constraints=" << proximal_diagnostics.contactConstraintCount
                              << " manifolds=" << proximal_diagnostics.contactManifoldCount
                              << " duplicates=" << proximal_diagnostics.duplicateContactCount
                              << " signature=" << proximal_diagnostics.contactSetSignature
                              << " rho=" << proximal_diagnostics.admmRho
                              << " delassus_min=" << proximal_diagnostics.delassusMinEigenvalue
                              << " delassus_max=" << proximal_diagnostics.delassusMaxEigenvalue
                              << " delassus_condition=" << proximal_diagnostics.delassusConditionEstimate
                              << " warm_resets=" << proximal_diagnostics.warmStartResets
                              << " pre_v=" << proximal_diagnostics.preIntegrationLinearSpeed
                              << " pre_w=" << proximal_diagnostics.preIntegrationAngularSpeed
                              << " chassis_w=" << proximal_diagnostics.chassisPreIntegrationAngularSpeed
                              << " max_link_w=" << proximal_diagnostics.maxLinkPreIntegrationAngularSpeed
                              << " speed_frame=" << static_cast<int>(proximal_diagnostics.speedLimitFrame)
                              << " speed_support=" << static_cast<int>(proximal_diagnostics.speedLimitSupport)
                              << '\n';
                }
            }
#else
            rsp.solver_status = physics_sim::SolverStatus::UnsupportedIsland;
#endif
        } else {
            rsp.solver_status = physics_sim::SolverStatus::Healthy;
            rsp.solver_iterations = static_cast<std::uint16_t>(std::max(0, solver_iterations));
        }

        const Body& chassis = world.GetBody(scene.body);
        rsp.body_position = {chassis.position.x, chassis.position.y, chassis.position.z};
        rsp.body_orientation = {
            chassis.orientation.w,
            chassis.orientation.x,
            chassis.orientation.y,
            chassis.orientation.z,
        };
        rsp.body_linear_velocity = {chassis.velocity.x, chassis.velocity.y, chassis.velocity.z};
        rsp.body_angular_velocity = {
            chassis.angularVelocity.x,
            chassis.angularVelocity.y,
            chassis.angularVelocity.z,
        };
        const auto gravity = world.GetGravity();
        physics_sim::fillImuKinematics(
            {linear_before.x, linear_before.y, linear_before.z},
            {angular_before.x, angular_before.y, angular_before.z},
            {chassis.velocity.x, chassis.velocity.y, chassis.velocity.z},
            {chassis.angularVelocity.x, chassis.angularVelocity.y, chassis.angularVelocity.z},
            {gravity.x, gravity.y, gravity.z}, step->dt_seconds, completed_physics_interval, rsp);

        const float inv_dt = 1.0f / step->dt_seconds;
#ifdef MINPHYS3D_ENABLE_PINOCCHIO
        if (solver_mode != physics_sim::PhysicsSolverMode::LegacyPgs && pinocchio_model) {
            const auto stiffness = pinocchio_model->servoStiffnessNmPerRad();
            for (std::size_t i = 0; i < stiffness.size(); ++i)
                rsp.actuator_stiffness_nm_per_rad[i] = static_cast<float>(stiffness[i]);
        }
#endif
        for (std::size_t i = 0; i < wire_joints.size(); ++i) {
            const float ang_after = world.GetServoJointAngle(wire_joints[i]);
            rsp.joint_angles[i] = ang_after;
            // Joint angles are wrapped; unwrap delta first so crossing +/-pi does not
            // produce a false ~2pi jump in one sample.
            const float delta = WrapAngleRad(ang_after - prev_angles[i]);
            rsp.joint_velocities[i] = delta * inv_dt;
            prev_angles[i] = ang_after;
        }

        {
            const auto scope = serve_profiler.scope(static_cast<std::size_t>(ServeSection::PackResponse));
            FillFootContactsFromManifolds(world, scene, rsp.foot_contacts, rsp.foot_contact_normals);
            FillObstacleFootprints(world, obstacle_body_ids, rsp);
            if (has_unmodified_ground_plane && completed_physics_interval &&
                (rsp.solver_status == physics_sim::SolverStatus::Healthy ||
                 rsp.solver_status == physics_sim::SolverStatus::RecoveredRetry)) {
                FillFootPlaneClearance(world, scene, rsp);
            }
            const auto began=trace_step_timing?DemoSteadyClock::now():DemoSteadyClock::time_point{};
            refreshMatrixLidarFrame(rsp, world.GetBody(scene.body), step->dt_seconds, true);
            if(trace_step_timing)timing.lidar_us=StepWallUs(DemoSteadyClock::now()-began);
            (void)scope;
        }

        // Test-only ground-clearance census. The centre and radius come from the
        // actual compound collision sphere, not the server's reconstructed FK.
        // Impulses are summed across this command's physics substeps.
#if defined(MINPHYS3D_ENABLE_PINOCCHIO)
        static const char traceFootPhysics = [] {
            const char* value = std::getenv("HEXAPOD_FOOT_PHYSICS_TRACE");
            return value != nullptr && (value[0] == '1' || value[0] == '2') && value[1] == '\0'
                ? value[0] : '\0';
        }();
        if (traceFootPhysics != '\0' && physics_sim::usesPinocchioProximal(solver_mode)) {
            const bool traceContactDynamics = traceFootPhysics == '2';
            const Body& plane = world.GetBody(scene.plane);
            const Vec3 planeNormal = Normalize(plane.planeNormal);
            std::ostringstream line;
            line << std::setprecision(12)
                 << "{\"kind\":\"foot_physics_trace\",\"schema_version\":1"
                 << ",\"sequence_id\":" << step->sequence_id
                 << ",\"dt_s\":" << step->dt_seconds;
            if (traceContactDynamics) {
                line << ",\"chassis_position_sim_m\":["
                     << chassis.position.x << ',' << chassis.position.y << ',' << chassis.position.z << ']'
                     << ",\"chassis_velocity_sim_mps\":["
                     << chassis.velocity.x << ',' << chassis.velocity.y << ',' << chassis.velocity.z << ']'
                     << ",\"chassis_angular_velocity_sim_radps\":["
                     << chassis.angularVelocity.x << ',' << chassis.angularVelocity.y << ','
                     << chassis.angularVelocity.z << ']'
                     << ",\"solver_status\":" << static_cast<unsigned>(rsp.solver_status);
            }
            line << ",\"legs\":[";
            for (std::size_t leg = 0; leg < scene.legs.size(); ++leg) {
                if (leg != 0) line << ',';
                const auto foot = ReadFootPlaneSample(world.GetBody(scene.legs[leg].tibia),
                                                      plane.position, planeNormal);
                line << "{\"leg\":" << leg << ",\"sphere_center_sim_m\":";
                if (!foot) {
                    line << "null,\"sphere_radius_m\":null,\"plane_clearance_m\":null";
                } else {
                    const Vec3& center = foot->sphere_center;
                    line << '[' << center.x << ',' << center.y << ',' << center.z << ']'
                         << ",\"sphere_radius_m\":" << foot->radius_m
                         << ",\"plane_clearance_m\":" << foot->clearance_m;
                }
                line << ",\"manifold_contact\":"
                     << (rsp.foot_contacts[leg] != 0 ? "true" : "false")
                     << ",\"solver_contact_count\":"
                     << static_cast<unsigned>(proximal_diagnostics.legContactCount[leg])
                     << ",\"normal_impulse_ns\":"
                     << proximal_diagnostics.legNormalImpulse[leg];
                if (traceContactDynamics) {
                    line << ",\"friction_impulse_sim_xz_ns\":["
                         << proximal_diagnostics.legFrictionImpulseWorldX[leg] << ','
                         << proximal_diagnostics.legFrictionImpulseWorldZ[leg] << ']';
                }
                line << '}';
            }
            line << "]}";
            std::cerr << line.str() << '\n';
        }
#endif

        auto response=PackServeOutboundPacket(inbound.peer, rsp, physics_sim::kStateResponseBytes);
        if(trace_step_timing){
            timing.iterations=rsp.solver_iterations;
            timing.queued=DemoSteadyClock::now();
            response.step_timing=timing;
        }
        outbound_queue.push(std::move(response));
        (void)WakeIoThread(wake_pipe[1]);

        preview_sim_time_s += step->dt_seconds;
        const bool emit_preview =
            preview_dispatcher != nullptr
            && (preview_stride <= 1
                || (preview_step_counter % static_cast<std::uint64_t>(preview_stride) == 0ULL));
        ++preview_step_counter;
        if (emit_preview) {
            preview_dispatcher->submit(
                BuildPreviewFrameSnapshot(preview_frame, preview_sim_time_s, terrain_patch, world, scene, obstacle_body_ids));
            ++preview_frame;
        }

        logResourceSnapshot();
    }

    requestShutdown();
    if (io_thread.joinable()) {
        io_thread.join();
    }
    if (preview_dispatcher != nullptr) {
        preview_dispatcher->shutdown();
    }
    ::close(wake_pipe[0]);
    ::close(wake_pipe[1]);
    ::close(fd);
    return serve_status.load(std::memory_order_acquire);
}

} // namespace minphys3d::demo
