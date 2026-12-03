#include "control_config.hpp"
#include "motion_intent_utils.hpp"
#include "physics_sim_test_utils.hpp"
#include "velocity_lead_experiment.hpp"
#include "stored_motion_experiment.hpp"
#include "physics_sim_link_speed_audit.hpp"
#include "physics_sim_bridge.hpp"
#include "physics_sim_estimator.hpp"
#include "replay_logger.hpp"
#include "locomotion_metrics.hpp"
#include "locomotion_motion_sequence.hpp"
#include "replay_json.hpp"
#include "robot_runtime.hpp"
#include "scenario_driver.hpp"
#include "telemetry_json.hpp"
#include "test_limits_manifest.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <initializer_list>
#include <iostream>
#include <map>
#include <memory>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include <thread>

#if defined(__linux__)
#include <csignal>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace {

using namespace locomotion_test;

bool expect(bool condition, const std::string& message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        return false;
    }
    return true;
}

std::string gaitName(const GaitType gait) {
    switch (gait) {
    case GaitType::TRIPOD:
        return "TRIPOD";
    case GaitType::RIPPLE:
        return "RIPPLE";
    case GaitType::WAVE:
        return "WAVE";
    case GaitType::CRAWL:
        return "CRAWL";
    case GaitType::TURN_IN_PLACE:
        return "TURN_IN_PLACE";
    }
    return "UNKNOWN";
}

const char* solverStatusName(const physics_sim::SolverStatus status) {
    switch (status) {
    case physics_sim::SolverStatus::Healthy:
        return "Healthy";
    case physics_sim::SolverStatus::RecoveredRetry:
        return "RecoveredRetry";
    case physics_sim::SolverStatus::HeldLastGood:
        return "HeldLastGood";
    case physics_sim::SolverStatus::UnsupportedIsland:
        return "UnsupportedIsland";
    }
    return "unknown";
}

const char* solverFailureReasonName(const physics_sim::SolverFailureReason reason) {
    switch (reason) {
    case physics_sim::SolverFailureReason::None:
        return "none";
    case physics_sim::SolverFailureReason::InvalidDt:
        return "invalid_dt";
    case physics_sim::SolverFailureReason::ReadState:
        return "read_state";
    case physics_sim::SolverFailureReason::NonFiniteState:
        return "non_finite_state";
    case physics_sim::SolverFailureReason::NonFiniteMass:
        return "non_finite_mass";
    case physics_sim::SolverFailureReason::NonFiniteAcceleration:
        return "non_finite_acceleration";
    case physics_sim::SolverFailureReason::UnsupportedIsland:
        return "unsupported_island";
    case physics_sim::SolverFailureReason::SolverNotConverged:
        return "solver_not_converged";
    case physics_sim::SolverFailureReason::NonFiniteImpulse:
        return "non_finite_impulse";
    case physics_sim::SolverFailureReason::NonFiniteVelocity:
        return "non_finite_velocity";
    case physics_sim::SolverFailureReason::SpeedLimit:
        return "speed_limit";
    case physics_sim::SolverFailureReason::NonFiniteConfiguration:
        return "non_finite_configuration";
    case physics_sim::SolverFailureReason::WriteState:
        return "write_state";
    case physics_sim::SolverFailureReason::NonFiniteEnergy:
        return "non_finite_energy";
    case physics_sim::SolverFailureReason::ExtremePenetration:
        return "extreme_penetration";
    }
    return "unknown";
}

const char* speedLimitFrameName(const std::uint8_t frame) {
    switch (static_cast<physics_sim::SolverSpeedLimitFrame>(frame)) {
    case physics_sim::SolverSpeedLimitFrame::None:
        return "none";
    case physics_sim::SolverSpeedLimitFrame::Chassis:
        return "chassis";
    case physics_sim::SolverSpeedLimitFrame::Coxa:
        return "coxa";
    case physics_sim::SolverSpeedLimitFrame::Femur:
        return "femur";
    case physics_sim::SolverSpeedLimitFrame::Tibia:
        return "tibia";
    }
    return "unknown";
}

const char* speedLimitSupportName(const std::uint8_t support) {
    switch (static_cast<physics_sim::SolverSpeedLimitSupport>(support)) {
    case physics_sim::SolverSpeedLimitSupport::Unknown:
        return "unknown";
    case physics_sim::SolverSpeedLimitSupport::Swing:
        return "swing";
    case physics_sim::SolverSpeedLimitSupport::Stance:
        return "stance";
    }
    return "unknown";
}

// Match the frozen replay's seed channels and default 0.25 perturbation scale,
// but apply them to live controller output rather than replaying frozen commands.
std::uint64_t splitMix64(const std::uint64_t input) {
    std::uint64_t value = input + 0x9e3779b97f4a7c15ULL;
    value = (value ^ (value >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    value = (value ^ (value >> 27U)) * 0x94d049bb133111ebULL;
    return value ^ (value >> 31U);
}

double seededUnitInterval(const std::uint64_t seed, const std::uint64_t channel) {
    const std::uint64_t bits = splitMix64(seed ^ (channel * 0x9e3779b97f4a7c15ULL));
    return static_cast<double>(bits >> 11U) * (1.0 / 9007199254740992.0);
}

std::array<double, 4> multiplyQuaternion(const std::array<double, 4>& lhs,
                                         const std::array<double, 4>& rhs) {
    return {
        lhs[0] * rhs[0] - lhs[1] * rhs[1] - lhs[2] * rhs[2] - lhs[3] * rhs[3],
        lhs[0] * rhs[1] + lhs[1] * rhs[0] + lhs[2] * rhs[3] - lhs[3] * rhs[2],
        lhs[0] * rhs[2] - lhs[1] * rhs[3] + lhs[2] * rhs[0] + lhs[3] * rhs[1],
    };
}

physics_sim::StateCorrection seededStandingCorrection(const std::uint64_t seed) {
    constexpr double kScale = 0.25;
    constexpr double kDegreesToRadians = 0.01745329251994329577;
    const auto symmetric = [seed](const std::uint64_t channel) {
        return 2.0 * seededUnitInterval(seed, channel) - 1.0;
    };
    const double horizontal_x = seed == 0 ? 0.0 : kScale * 0.003 * symmetric(1);
    const double vertical = seed == 0 ? 0.0 : kScale * 0.0015 * symmetric(2);
    const double horizontal_z = seed == 0 ? 0.0 : kScale * 0.003 * symmetric(3);
    const double roll = seed == 0 ? 0.0 : kScale * 0.75 * kDegreesToRadians * symmetric(4);
    const double yaw = seed == 0 ? 0.0 : kScale * 1.0 * kDegreesToRadians * symmetric(5);
    const double pitch = seed == 0 ? 0.0 : kScale * 0.75 * kDegreesToRadians * symmetric(6);
    const std::array<double, 4> qx{std::cos(0.5 * roll), std::sin(0.5 * roll), 0.0, 0.0};
    const std::array<double, 4> qy{std::cos(0.5 * yaw), 0.0, std::sin(0.5 * yaw), 0.0};
    const std::array<double, 4> qz{std::cos(0.5 * pitch), 0.0, 0.0, std::sin(0.5 * pitch)};
    const std::array<double, 4> orientation =
        multiplyQuaternion(qy, multiplyQuaternion(qz, qx));

    physics_sim::StateCorrection correction{};
    correction.message_type = static_cast<std::uint8_t>(physics_sim::MessageType::StateCorrection);
    correction.sequence_id = static_cast<std::uint32_t>(seed);
    correction.timestamp_us = now_us().value;
    correction.flags = physics_sim::kStateCorrectionPoseValid
        | physics_sim::kStateCorrectionTwistValid
        | physics_sim::kStateCorrectionHardReset;
    correction.correction_strength = 1.0f;
    correction.body_position = {
        static_cast<float>(horizontal_x),
        static_cast<float>(physicsSimStandingBodyHeightM() + vertical),
        static_cast<float>(horizontal_z)};
    correction.body_orientation = {
        static_cast<float>(orientation[0]), static_cast<float>(orientation[1]),
        static_cast<float>(orientation[2]), static_cast<float>(orientation[3])};
    correction.body_linear_velocity = {0.0f, 0.0f, 0.0f};
    correction.body_angular_velocity = {0.0f, 0.0f, 0.0f};
    return correction;
}

struct PhysicsSimProcess {
    PhysicsSimProcess(std::string exe_path, int port,
                      std::optional<std::uint64_t> contact_order_seed = std::nullopt)
        : exe_path_(std::move(exe_path)), port_(port),
          contact_order_seed_(contact_order_seed) {}

    ~PhysicsSimProcess() {
        stop();
    }

    bool start() {
#if !defined(__linux__)
        return false;
#else
        pid_ = ::fork();
        if (pid_ < 0) {
            std::cerr << "fork failed\n";
            return false;
        }
        if (pid_ == 0) {
            if (contact_order_seed_.has_value()) {
                const std::string seed_text = std::to_string(*contact_order_seed_);
                (void)::setenv("HEXAPOD_PINOCCHIO_CONTACT_ORDER_SEED",
                               seed_text.c_str(), 1);
            }
            if (const char* value = std::getenv("HEXAPOD_LOCOMOTION_CHILD_STDIO");
                value == nullptr || value[0] == '\0' || value[0] == '0') {
                physics_sim_test_utils::quietChildProcessStdIo();
            } else {
                // Preserve the parent's machine-readable metrics on stdout.
                ::dup2(STDERR_FILENO, STDOUT_FILENO);
            }
            const std::string port_str = std::to_string(port_);
            ::execl(exe_path_.c_str(), exe_path_.c_str(), "--serve", "--serve-port", port_str.c_str(), nullptr);
            std::perror("execl");
            _exit(127);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds{250});
        return true;
#endif
    }

    void stop() {
#if defined(__linux__)
        if (pid_ > 0) {
            ::kill(pid_, SIGTERM);
            ::waitpid(pid_, nullptr, 0);
            pid_ = -1;
        }
#endif
    }

private:
    std::string exe_path_{};
    int port_{0};
    std::optional<std::uint64_t> contact_order_seed_{};
#if defined(__linux__)
    pid_t pid_{-1};
#endif
};

class CapturingPhysicsSimBridge final : public IHardwareBridge {
public:
    CapturingPhysicsSimBridge(std::string host,
                              int port,
                              int bus_loop_period_us,
                              PhysicsSimSolverSettings solver_settings,
                              std::optional<std::uint64_t> perturbation_seed = std::nullopt)
        : inner_(std::move(host), port, bus_loop_period_us, solver_settings, nullptr),
          velocity_lead_(bus_loop_period_us * 1e-6), stored_motion_(bus_loop_period_us * 1e-6),
          perturbation_seed_(perturbation_seed) {}

    bool init() override {
        if (!inner_.init()) {
            return false;
        }
        return !perturbation_seed_.has_value()
            || inner_.sendStateCorrection(seededStandingCorrection(*perturbation_seed_));
    }
    bool usesPhysicsSimBodyAngularConvention() const override {
        return inner_.usesPhysicsSimBodyAngularConvention();
    }
    bool supportsAbsoluteBodyPositionFeedback() const override { return inner_.supportsAbsoluteBodyPositionFeedback(); }

    bool read(RobotState& out) override {
        const bool ok = inner_.read(out);
        if (!ok) {
            ever_read_failed_ = true;
        }
        if (ok && injected_roll_next_read_rad_.has_value()) {
            // Safety-policy injection only: keep the physical simulator state
            // untouched, but present one over-limit measured attitude sample.
            out.body_twist_state.twist_pos_rad.x = *injected_roll_next_read_rad_;
            injected_roll_next_read_rad_.reset();
        }
        last_solver_telemetry_ = inner_.latestSolverTelemetry();
        if (ok) auditPublishedPhysicsSimLinkSpeed(out, last_solver_telemetry_);
        if (last_solver_telemetry_.has_value()) {
            accumulateSolverTelemetry(*last_solver_telemetry_, ok);
        }
        if (!ok && !first_failed_solver_telemetry_.has_value()) {
            first_failed_solver_telemetry_ = last_solver_telemetry_;
        }
        if (ok) {
            last_state_ = out;
        }
        return ok;
    }

    bool write(const JointTargets& in) override {
        const auto led = velocity_lead_.apply(in, physics_sim_test_utils::VelocityLeadExperiment::enabledFromEnv(),
                                               physics_sim_test_utils::VelocityLeadExperiment::filteredFromEnv());
        return inner_.write(stored_motion_.apply(led, last_state_ ? &*last_state_ : nullptr,
            geometry_config::activeHexapodGeometry(), physics_sim_test_utils::StoredMotionExperiment::enabledFromEnv()));
    }

    void injectMeasuredRollForNextRead(double roll_rad) {
        injected_roll_next_read_rad_ = roll_rad;
    }

    std::optional<BridgeCommandResultMetadata> last_bridge_result() const override {
        return inner_.last_bridge_result();
    }

    const std::optional<RobotState>& last_state() const { return last_state_; }

    const std::optional<PhysicsSimSolverTelemetry>& last_solver_telemetry() const {
        return last_solver_telemetry_;
    }

    const std::optional<PhysicsSimSolverTelemetry>& first_failed_solver_telemetry() const {
        return first_failed_solver_telemetry_;
    }

    void applySolverHealthToMetrics(LocomotionMetrics& metrics) const {
        metrics.first_read_fail = metrics.first_read_fail || ever_read_failed_;
        metrics.solver_held_steps = solver_held_steps_;
        metrics.solver_held_solver_not_converged_steps = solver_held_solver_not_converged_steps_;
        metrics.solver_held_non_finite_impulse_steps = solver_held_non_finite_impulse_steps_;
        metrics.solver_held_non_finite_velocity_steps = solver_held_non_finite_velocity_steps_;
        metrics.solver_speed_limit_steps = solver_speed_limit_steps_;
        metrics.peak_solver_normal_impulse = peak_solver_normal_impulse_;
        metrics.max_solver_contact_penetration = max_solver_contact_penetration_;
        metrics.max_solver_mechanical_energy_delta_abs = max_solver_mechanical_energy_delta_abs_;
        metrics.sum_solver_actuator_work = sum_solver_actuator_work_;
        metrics.max_solver_compliant_projected_residual = max_solver_compliant_projected_residual_;
        if (!compliant_projected_residual_samples_.empty()) {
            std::vector<double> samples = compliant_projected_residual_samples_;
            std::sort(samples.begin(), samples.end());
            const std::size_t p99Index = std::min(
                samples.size() - 1U,
                (99U * samples.size() + 99U) / 100U - 1U);
            metrics.p99_solver_compliant_projected_residual = samples[p99Index];
        }
        if (!contact_penetration_samples_.empty()) {
            std::vector<double> samples = contact_penetration_samples_;
            std::sort(samples.begin(), samples.end());
            const std::size_t p99Index = std::min(
                samples.size() - 1U,
                (99U * samples.size() + 99U) / 100U - 1U);
            metrics.p99_solver_contact_penetration = samples[p99Index];
        }
    }

private:
    void accumulateSolverTelemetry(const PhysicsSimSolverTelemetry& solver, const bool read_ok) {
        peak_solver_normal_impulse_ = std::max(
            peak_solver_normal_impulse_, static_cast<double>(solver.peak_normal_impulse));
        max_solver_contact_penetration_ = std::max(
            max_solver_contact_penetration_, static_cast<double>(solver.max_contact_penetration));
        contact_penetration_samples_.push_back(
            static_cast<double>(solver.max_contact_penetration));
        max_solver_mechanical_energy_delta_abs_ = std::max(
            max_solver_mechanical_energy_delta_abs_,
            std::abs(static_cast<double>(solver.mechanical_energy_delta)));
        sum_solver_actuator_work_ += static_cast<double>(solver.actuator_work);
        max_solver_compliant_projected_residual_ = std::max(
            max_solver_compliant_projected_residual_,
            static_cast<double>(solver.compliant_projected_residual));
        compliant_projected_residual_samples_.push_back(
            static_cast<double>(solver.compliant_projected_residual));
        if (solver.failure_reason == physics_sim::SolverFailureReason::SpeedLimit) {
            ++solver_speed_limit_steps_;
        }
        if (!read_ok
            || solver.status == physics_sim::SolverStatus::HeldLastGood) {
            ++solver_held_steps_;
            if (solver.failure_reason == physics_sim::SolverFailureReason::SolverNotConverged) {
                ++solver_held_solver_not_converged_steps_;
            } else if (solver.failure_reason == physics_sim::SolverFailureReason::NonFiniteImpulse) {
                ++solver_held_non_finite_impulse_steps_;
            } else if (solver.failure_reason == physics_sim::SolverFailureReason::NonFiniteVelocity) {
                ++solver_held_non_finite_velocity_steps_;
            }
        }
    }

    PhysicsSimBridge inner_;
    physics_sim_test_utils::VelocityLeadExperiment velocity_lead_;
    physics_sim_test_utils::StoredMotionExperiment stored_motion_;
    std::optional<std::uint64_t> perturbation_seed_{};
    std::optional<RobotState> last_state_{};
    std::optional<double> injected_roll_next_read_rad_{};
    std::optional<PhysicsSimSolverTelemetry> last_solver_telemetry_{};
    std::optional<PhysicsSimSolverTelemetry> first_failed_solver_telemetry_{};
    bool ever_read_failed_{false};
    int solver_held_steps_{0};
    int solver_held_solver_not_converged_steps_{0};
    int solver_held_non_finite_impulse_steps_{0};
    int solver_held_non_finite_velocity_steps_{0};
    int solver_speed_limit_steps_{0};
    double peak_solver_normal_impulse_{0.0};
    double max_solver_contact_penetration_{0.0};
    double max_solver_mechanical_energy_delta_abs_{0.0};
    double sum_solver_actuator_work_{0.0};
    double max_solver_compliant_projected_residual_{0.0};
    std::vector<double> compliant_projected_residual_samples_{};
    std::vector<double> contact_penetration_samples_{};
};

class CollectingReplayLogger final : public replay::IReplayLogger {
public:
    explicit CollectingReplayLogger(std::string file_path)
        : file_path_(std::move(file_path)) {}

    void write(const replay_json::ReplayTelemetryRecord& record) override {
        records.push_back(record);
    }

    void flush() const {
        if (file_path_.empty()) {
            return;
        }
        std::filesystem::create_directories(std::filesystem::path(file_path_).parent_path());
        std::ofstream out(file_path_, std::ios::trunc);
        for (const auto& record : records) {
            out << replay_json::serializeReplayTelemetryRecord(record) << '\n';
        }
    }

    std::string file_path_{};
    std::vector<replay_json::ReplayTelemetryRecord> records{};
};

struct CaseResult {
    std::string name{};
    std::string description{};
    std::optional<std::uint64_t> perturbation_seed{};
    int solver_mode{1};
    bool compliant_experiment_override{false};
    bool passed{false};
    std::string failure_reason{};
    std::filesystem::path replay_path{};
    std::filesystem::path geometry_path{};
    std::filesystem::path summary_path{};
    std::filesystem::path metrics_path{};
    std::vector<MotionSample> samples{};
    LocomotionMetrics metrics{};
};

struct CaseSpec {
    std::string name{};
    std::string description{};
    std::vector<MotionPhase> phases{};
    bool stress_case{false};
    bool use_live_tilt_safety_trip{false};
    std::function<bool(const CaseResult&, std::string&)> evaluate{};
    std::function<void(control_config::ControlConfig&)> configure{};
    bool explicit_only{false};
    std::function<bool(CapturingPhysicsSimBridge&, const MotionPhase&, std::size_t)> before_step{};
};

enum class CaseProfile {
    Canonical,
    Stress,
    All,
};

std::filesystem::path defaultArtifactRoot() {
    if (const char* env = std::getenv("HEXAPOD_LOCOMOTION_ARTIFACT_DIR"); env != nullptr && env[0] != '\0') {
        return std::filesystem::path(env);
    }
    const auto now = std::chrono::system_clock::now().time_since_epoch();
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now).count();
    std::filesystem::path root = std::filesystem::temp_directory_path();
    root /= "hexapod_locomotion_regression";
    root /= std::to_string(ms);
    root /= std::to_string(::getpid());
    return root;
}

void writeTextFile(const std::filesystem::path& path, const std::string& text) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream out(path);
    out << text;
}

std::filesystem::path resolveExistingPath(const std::vector<std::filesystem::path>& candidates) {
    for (const auto& candidate : candidates) {
        std::error_code ec;
        if (std::filesystem::exists(candidate, ec)) {
            return std::filesystem::weakly_canonical(candidate, ec);
        }
    }
    return {};
}

std::vector<MotionPhase> buildPhasesFromScenario(const std::filesystem::path& path, const std::string& label) {
    if (path.empty()) {
        throw std::runtime_error(label + ": scenario file not found");
    }
    ScenarioDefinition def{};
    std::string error;
    const std::string path_str = path.string();
    if (!ScenarioDriver::loadFromToml(path_str, def, error)) {
        throw std::runtime_error(label + ": failed to load scenario " + path_str + ": " + error);
    }

    std::vector<MotionPhase> phases;
    if (def.events.empty()) {
        return phases;
    }

    std::vector<ScenarioEvent> events = def.events;
    std::sort(events.begin(), events.end(), [](const ScenarioEvent& lhs, const ScenarioEvent& rhs) {
        return lhs.at_ms < rhs.at_ms;
    });

    for (std::size_t i = 0; i < events.size(); ++i) {
        const ScenarioEvent& event = events[i];
        const uint64_t next_at_ms = (i + 1 < events.size()) ? events[i + 1].at_ms : def.duration_ms;
        const uint64_t span_ms = next_at_ms > event.at_ms ? next_at_ms - event.at_ms : def.tick_ms;
        MotionPhase phase{};
        phase.label = label + "_phase_" + std::to_string(i);
        phase.motion = event.motion;
        phase.steps = static_cast<std::size_t>(std::max<uint64_t>(1, span_ms / def.tick_ms));
        phase.refresh_each_step = def.refresh_motion_intent;
        if (event.has_safety_overrides && event.safety.has_legs_enabled) {
            phase.safety_leg_enabled_mask = event.safety.legs_enabled;
        }
        phases.push_back(std::move(phase));
    }
    return phases;
}

MotionPhase makePhase(const std::string& label,
                      const ScenarioMotionIntent& motion,
                      const std::size_t steps,
                      const bool refresh_each_step = true) {
    MotionPhase phase{};
    phase.label = label;
    phase.motion = motion;
    phase.steps = steps;
    phase.refresh_each_step = refresh_each_step;
    return phase;
}

void scalePhasesForHarness(std::vector<MotionPhase>& phases, const int bus_loop_period_us) {
    for (MotionPhase& phase : phases) {
        phase.steps = physics_sim_test_utils::scaledLegacyStepCount(phase.steps, bus_loop_period_us);
    }
}

std::size_t samplesForDuration(const double duration_s, const double sample_period_s) {
    if (sample_period_s <= 0.0) {
        return 1;
    }
    return std::max<std::size_t>(
        1, static_cast<std::size_t>(std::llround(duration_s / sample_period_s)));
}

double locomotionLimitDouble(const char* case_name, const char* key, const double fallback) {
    return test_limits::getDouble("locomotion_regression", case_name, "", key, fallback);
}

std::size_t locomotionLimitSizeT(const char* case_name, const char* key, const std::size_t fallback) {
    return test_limits::getSizeT("locomotion_regression", case_name, "", key, fallback);
}

std::string locomotionRegressionLimitsAppliedJson(const std::string& case_name, const LocomotionMetrics& m) {
    std::ostringstream o;
    o << "{\"case_name\":\"" << jsonEscape(case_name) << '"';
    if (case_name == "steady_forward_walk") {
        const double max_anchor =
            locomotionLimitDouble(case_name.c_str(), "max_contact_anchor_max_drift_m", 0.80);
        const double min_foot_z =
            locomotionLimitDouble(case_name.c_str(), "min_measured_foot_world_z_m", -0.08);
        const double max_track_err =
            locomotionLimitDouble(case_name.c_str(), "max_contact_tracking_error_m", 0.20);
        o << ",\"walk_sample_count_min\":250"
          << ",\"stride_count_min\":5"
          << ",\"path_length_m_min\":0.12"
          << ",\"net_displacement_m_min\":0.08"
          << ",\"max_abs_roll_rad_max\":0.65"
          << ",\"max_abs_pitch_rad_max\":0.65"
          << ",\"mean_horizontal_speed_mps_min\":0.02"
          << ",\"mean_horizontal_speed_mps_max\":0.22"
          << ",\"max_contact_anchor_max_drift_m\":" << formatDouble(max_anchor)
          << ",\"min_measured_foot_world_z_m\":" << formatDouble(min_foot_z)
          << ",\"max_contact_tracking_error_m\":" << formatDouble(max_track_err)
          << ",\"expect_fault\":false";
    } else if (case_name == "turn_in_place" || case_name == "turn_in_place_negative" ||
               case_name == "ripple_turn_in_place" || case_name == "ripple_turn_in_place_negative") {
        o << ",\"yaw_delta_abs_min_rad\":0.25"
          << ",\"net_displacement_m_max\":0.20"
          << ",\"path_length_m_max\":2.5"
          << ",\"stride_count_min\":4"
          << ",\"require_commanded_yaw_direction\":true"
          << ",\"expect_fault\":false";
    } else if (case_name == "gait_transition_stability") {
        const std::size_t walk_sample_min =
            locomotionLimitSizeT(case_name.c_str(), "walk_sample_count_min", 400);
        const std::size_t stride_min =
            locomotionLimitSizeT(case_name.c_str(), "stride_count_min", 6);
        const double max_anchor =
            locomotionLimitDouble(case_name.c_str(), "max_contact_anchor_max_drift_m", 0.60);
        const double min_foot_z =
            locomotionLimitDouble(case_name.c_str(), "min_measured_foot_world_z_m", -0.08);
        const double max_track_err =
            locomotionLimitDouble(case_name.c_str(), "max_contact_tracking_error_m", 0.12);
        o << ",\"mode_transition_count_min\":2"
          << ",\"gait_segments_min\":4"
          << ",\"walk_sample_count_min\":" << walk_sample_min
          << ",\"stride_count_min\":" << stride_min
          << ",\"step_length_delta_min_m\":0.001"
          << ",\"swing_height_delta_min_m\":0.001"
          << ",\"max_contact_anchor_max_drift_m\":" << formatDouble(max_anchor)
          << ",\"min_measured_foot_world_z_m\":" << formatDouble(min_foot_z)
          << ",\"max_contact_tracking_error_m\":" << formatDouble(max_track_err)
          << ",\"expect_fault\":false";
    } else if (case_name == "aggressive_governor") {
        const double max_anchor =
            locomotionLimitDouble(case_name.c_str(), "max_contact_anchor_max_drift_m", 0.55);
        const double min_foot_z =
            locomotionLimitDouble(case_name.c_str(), "min_measured_foot_world_z_m", -0.11);
        const double max_track_err =
            locomotionLimitDouble(case_name.c_str(), "max_contact_tracking_error_m", 0.24);
        o << ",\"min_command_scale_max\":0.95"
          << ",\"min_cadence_scale_max\":0.97"
          << ",\"max_governed_speed_mps_min\":0.01"
          << ",\"stride_count_min\":2"
          << ",\"max_contact_anchor_max_drift_m\":" << formatDouble(max_anchor)
          << ",\"min_measured_foot_world_z_m\":" << formatDouble(min_foot_z)
          << ",\"max_contact_tracking_error_m\":" << formatDouble(max_track_err)
          << ",\"expect_fault\":false";
    } else if (case_name == "command_timeout_fallback") {
        const double path_max =
            locomotionLimitDouble(case_name.c_str(), "path_length_m_max_after_fault", 0.25);
        const double displacement_max =
            locomotionLimitDouble(case_name.c_str(), "net_displacement_m_max_after_fault", 0.05);
        const double max_roll =
            locomotionLimitDouble(case_name.c_str(), "max_abs_roll_rad_max", 0.20);
        const double max_pitch =
            locomotionLimitDouble(case_name.c_str(), "max_abs_pitch_rad_max", 0.20);
        o << ",\"expect_fault\":true"
          << ",\"expected_fault\":\"COMMAND_TIMEOUT\""
          << ",\"final_mode\":\"SAFE_IDLE\""
          << ",\"first_fault_step_min\":20"
          << ",\"path_length_m_max_after_fault\":" << formatDouble(path_max)
          << ",\"net_displacement_m_max_after_fault\":" << formatDouble(displacement_max)
          << ",\"max_abs_roll_rad_max\":" << formatDouble(max_roll)
          << ",\"max_abs_pitch_rad_max\":" << formatDouble(max_pitch);
    } else if (case_name == "low_support_walk") {
        const double max_anchor =
            locomotionLimitDouble(case_name.c_str(), "max_contact_anchor_max_drift_m", 0.30);
        const double min_foot_z =
            locomotionLimitDouble(case_name.c_str(), "min_measured_foot_world_z_m", -0.10);
        const double max_track_err =
            locomotionLimitDouble(case_name.c_str(), "max_contact_tracking_error_m", 0.08);
        o << ",\"walk_sample_count_min\":250"
          << ",\"stride_count_min\":4"
          << ",\"min_support_margin_m_max\":0.06"
          << ",\"governor_attenuation_required\":true"
          << ",\"max_contact_anchor_max_drift_m\":" << formatDouble(max_anchor)
          << ",\"min_measured_foot_world_z_m\":" << formatDouble(min_foot_z)
          << ",\"max_contact_tracking_error_m\":" << formatDouble(max_track_err)
          << ",\"expect_fault\":false";
    } else if (case_name == "long_walk_observability") {
        constexpr const char* kSuite = "locomotion_regression";
        constexpr const char* kCase = "long_walk_observability";
        const std::size_t trans_win = samplesForDuration(1.2, m.sample_period_s);
        const std::size_t base_tail = samplesForDuration(0.8, m.sample_period_s);
        const std::size_t stride_min = test_limits::getSizeT(kSuite, kCase, "", "min_stride_count", 6);
        const double path_min = test_limits::getDouble(kSuite, kCase, "", "min_path_length_m", 0.75);
        const double trans_improve =
            test_limits::getDouble(kSuite, kCase, "", "transition_improvement_min_m", 0.001);
        const double trans_max_h =
            test_limits::getDouble(kSuite, kCase, "", "transition_max_body_height_m", 0.141);
        const double max_anchor_drift =
            test_limits::getDouble(kSuite, kCase, "", "max_contact_anchor_max_drift_m", 0.08);
        const double min_foot_z =
            test_limits::getDouble(kSuite, kCase, "", "min_measured_foot_world_z_m", -0.03);
        const double max_track_err =
            test_limits::getDouble(kSuite, kCase, "", "max_contact_tracking_error_m", 0.10);
        o << ",\"expect_fault\":false"
          << ",\"full_requested_walk_required\":true"
          << ",\"zero_solver_held_steps_required\":true"
          << ",\"zero_failed_reads_required\":true"
          << ",\"stride_count_min\":" << stride_min
          << ",\"path_length_m_min\":" << formatDouble(path_min)
          << ",\"transition_improvement_body_height_min_m\":" << formatDouble(trans_improve)
          << ",\"transition_max_body_height_m\":" << formatDouble(trans_max_h)
          << ",\"max_contact_anchor_max_drift_m\":" << formatDouble(max_anchor_drift)
          << ",\"min_measured_foot_world_z_m\":" << formatDouble(min_foot_z)
          << ",\"max_contact_tracking_error_m\":" << formatDouble(max_track_err)
          << ",\"transition_window_samples\":" << trans_win
          << ",\"baseline_tail_samples\":" << base_tail;
    } else if (case_name == "long_walk_contact_health") {
        constexpr const char* kSuite = "locomotion_regression";
        constexpr const char* kCase = "long_walk_contact_health";
        const std::size_t walk_min =
            samplesForDuration(test_limits::getDouble(kSuite, kCase, "", "min_walk_duration_s", 10.0),
                               m.sample_period_s);
        const std::size_t stride_min = test_limits::getSizeT(kSuite, kCase, "", "min_stride_count", 6);
        const double path_min = test_limits::getDouble(kSuite, kCase, "", "min_path_length_m", 0.75);
        const double max_impulse = test_limits::getDouble(kSuite, kCase, "", "max_peak_normal_impulse_ns", 1.0);
        o << ",\"expect_fault\":false"
          << ",\"walk_sample_count_min\":" << walk_min
          << ",\"stride_count_min\":" << stride_min
          << ",\"path_length_m_min\":" << formatDouble(path_min)
          << ",\"max_peak_normal_impulse_ns\":" << formatDouble(max_impulse)
          << ",\"fail_on_solver_not_converged_hold\":true"
          << ",\"speed_limit_counted_not_failed\":true";
    } else if (case_name == "tilt_safety_trip" || case_name == "tilt_safety_immediate") {
        // Both scenarios intentionally enforce the same tilt-safety envelope.
        constexpr const char* tilt_limits_case = "tilt_safety_trip";
        const std::size_t first_fault_step_max =
            locomotionLimitSizeT(tilt_limits_case, "first_fault_step_max", 1200);
        const double max_roll =
            locomotionLimitDouble(tilt_limits_case, "max_abs_roll_rad_max", 0.24);
        const double max_pitch =
            locomotionLimitDouble(tilt_limits_case, "max_abs_pitch_rad_max", 0.16);
        const double max_track_err =
            locomotionLimitDouble(tilt_limits_case, "max_contact_tracking_error_m", 0.16);
        o << ",\"expect_fault\":true"
          << ",\"expected_fault\":\"TIP_OVER\""
          << ",\"first_fault_step_min\":40"
          << ",\"first_fault_step_max\":" << first_fault_step_max
          << ",\"prefault_path_length_m_min\":" << (case_name == "tilt_safety_trip" ? "0.1" : "null")
          << ",\"configured_max_tilt_rad\":0.25"
          << ",\"configured_rapid_body_rate_radps\":0.45"
          << ",\"max_abs_roll_rad_max\":" << formatDouble(max_roll)
          << ",\"max_abs_pitch_rad_max\":" << formatDouble(max_pitch)
          << ",\"max_contact_tracking_error_m\":" << formatDouble(max_track_err);
    }
    o << '}';
    return o.str();
}

std::string caseResultSummaryJson(const CaseResult& result) {
    std::ostringstream out;
    out << '{'
        << "\"suite\":\"locomotion_regression\","
        << "\"name\":\"" << jsonEscape(result.name) << "\","
        << "\"solver_mode\":" << result.solver_mode << ','
        << "\"compliant_experiment_override\":"
        << (result.compliant_experiment_override ? "true" : "false") << ','
        << "\"description\":\"" << jsonEscape(result.description) << "\","
        << "\"perturbation_seed\":";
    if (result.perturbation_seed.has_value()) {
        out << *result.perturbation_seed;
    } else {
        out << "null";
    }
    out << ','
        << "\"passed\":" << (result.passed ? "true" : "false") << ','
        << "\"failure_reason\":\"" << jsonEscape(result.failure_reason) << "\","
        << "\"prefault_path_length_m\":" << formatDouble(pathBeforeFirstFaultM(result.samples, result.metrics.sample_period_s)) << ','
        << "\"replay_path\":\"" << jsonEscape(result.replay_path.string()) << "\","
        << "\"geometry_path\":\"" << jsonEscape(result.geometry_path.string()) << "\","
        << "\"summary_path\":\"" << jsonEscape(result.summary_path.string()) << "\","
        << "\"metrics_path\":\"" << jsonEscape(result.metrics_path.string()) << "\","
        << "\"limits_applied\":" << locomotionRegressionLimitsAppliedJson(result.name, result.metrics) << ','
        << "\"metrics\":" << metricsToJson(result.metrics)
        << '}';
    return out.str();
}

std::string motionTimelineString(const std::vector<MotionPhase>& phases) {
    std::ostringstream out;
    for (std::size_t i = 0; i < phases.size(); ++i) {
        if (i > 0) {
            out << " -> ";
        }
        const MotionPhase& phase = phases[i];
        out << '[' << phase.label
            << " mode=" << robotModeName(phase.motion.mode)
            << " gait=" << gaitName(phase.motion.gait)
            << " height=" << phase.motion.body_height_m
            << " speed=" << phase.motion.speed_mps
            << " yaw_rate=" << phase.motion.yaw_rate_radps
            << " steps=" << phase.steps
            << ']';
    }
    return out.str();
}

void applyFirstFailedSolverTelemetry(LocomotionMetrics& metrics,
                                     const std::optional<PhysicsSimSolverTelemetry>& telemetry) {
    if (!telemetry.has_value()) {
        return;
    }
    metrics.first_read_fail = true;
    metrics.first_failed_solver_status = static_cast<int>(telemetry->status);
    metrics.first_failed_failure_reason = static_cast<int>(telemetry->failure_reason);
    metrics.first_failed_speed_limit_frame = static_cast<int>(telemetry->speed_limit_frame);
    metrics.first_failed_speed_limit_support = static_cast<int>(telemetry->speed_limit_support);
    metrics.first_failed_chassis_w = telemetry->chassis_preintegration_angular_speed;
    metrics.first_failed_max_link_w = telemetry->max_link_preintegration_angular_speed;
    metrics.first_failed_retry_count = telemetry->retry_count;
    metrics.first_failed_held_state_count = telemetry->held_state_count;
}

CaseResult runCase(const std::string& sim_exe,
                   const std::filesystem::path& artifact_root,
                   const CaseSpec& spec,
                   const PhysicsSimSolverSettings& solver_settings,
                   const std::optional<std::uint64_t> perturbation_seed) {
    CaseResult result{};
    result.name = spec.name;
    result.description = spec.description;
    result.perturbation_seed = perturbation_seed;
    result.solver_mode = static_cast<int>(solver_settings.mode);
    const char* compliant_override =
        std::getenv("HEXAPOD_PINOCCHIO_COMPLIANT_CONTACT_EXPERIMENT");
    result.compliant_experiment_override = compliant_override != nullptr
        && compliant_override[0] != '\0';

    const std::filesystem::path case_dir = artifact_root / spec.name;
    std::filesystem::create_directories(case_dir);
    result.replay_path = case_dir / "replay.ndjson";
    result.geometry_path = case_dir / "geometry.json";
    result.summary_path = case_dir / "summary.json";
    result.metrics_path = case_dir / "metrics.json";

    writeTextFile(result.geometry_path, telemetry_json::serializeGeometryPacket(geometry_config::activeHexapodGeometry()));

    const int port = 27000 + (static_cast<int>(::getpid()) % 4000) + static_cast<int>(std::hash<std::string>{}(spec.name) % 1000);
    PhysicsSimProcess sim(sim_exe, port, perturbation_seed);
    if (!sim.start()) {
        throw std::runtime_error(spec.name + ": failed to start physics sim process");
    }

    const auto harness = physics_sim_test_utils::loadHarnessSettings();
    auto bridge = std::make_unique<CapturingPhysicsSimBridge>(
        "127.0.0.1",
        port,
        harness.bus_loop_period_us,
        solver_settings,
        perturbation_seed);
    CapturingPhysicsSimBridge* bridge_ptr = bridge.get();
    control_config::ControlConfig cfg = harness.control_cfg;
    cfg.freshness.estimator.max_allowed_age_us = DurationUs{10'000'000};
    cfg.freshness.intent.max_allowed_age_us = DurationUs{10'000'000};
    cfg.control_loop_trace_enabled = false;
    cfg.telemetry.enabled = false;
    cfg.replay_log.enabled = true;
    cfg.replay_log.file_path = result.replay_path.string();
    if (spec.configure) {
        spec.configure(cfg);
    }
    const char* gravity_ff = std::getenv("HEXAPOD_WALK_TEST_GRAVITY_FF");
    if (gravity_ff != nullptr && gravity_ff[0] != '\0' && std::string{gravity_ff} != "0") {
        cfg.gravity_feedforward.enabled = true;
        cfg.gravity_feedforward.mode = control_config::GravityFeedforwardMode::Bounded;
        cfg.gravity_feedforward.scale_coxa = 0.0;
        cfg.gravity_feedforward.scale_femur = 0.30;
        cfg.gravity_feedforward.scale_tibia = 0.30;
        cfg.gravity_feedforward.stiffness_gain_scale = 0.62;
        cfg.gravity_feedforward.delta_lpf_tau_s = 0.08;
        cfg.gravity_feedforward.include_foot_reaction = true;
        cfg.gravity_feedforward.include_self_weight = false;
    }

    physics_sim_test_utils::applySelfWeightOnlyScreen(cfg);
    std::vector<MotionPhase> scaled_phases = spec.phases;
    scalePhasesForHarness(scaled_phases, harness.bus_loop_period_us);
    std::vector<MotionSample> samples{};
    LocomotionMetrics metrics{};
    metrics.sample_period_s = physics_sim_test_utils::controlLoopPeriodSeconds(cfg);
    auto replay_logger = std::make_unique<CollectingReplayLogger>(result.replay_path.string());
    const auto* replay_logger_ptr = replay_logger.get();
    {
        RobotRuntime runtime(
            std::move(bridge),
            std::make_unique<PhysicsSimEstimator>(),
            nullptr,
            cfg,
            telemetry::makeNoopTelemetryPublisher(),
            std::move(replay_logger));
        if (!runtime.init()) {
            throw std::runtime_error(spec.name + ": runtime init failed");
        }

        if (!runMotionSequence(
                runtime,
                scaled_phases,
                samples,
                metrics,
                [&spec, bridge_ptr](const MotionPhase& phase, std::size_t step_in_phase) {
                    return !spec.before_step || spec.before_step(*bridge_ptr, phase, step_in_phase);
                })) {
            throw std::runtime_error(spec.name + ": motion runner failed unexpectedly");
        }
        applyFirstFailedSolverTelemetry(metrics, bridge_ptr->first_failed_solver_telemetry());
        bridge_ptr->applySolverHealthToMetrics(metrics);
        replay_logger_ptr->flush();
    }

    result.samples = std::move(samples);
    result.metrics = metrics;

    std::string failure_reason;
    result.passed = spec.evaluate(result, failure_reason);
    result.failure_reason = failure_reason;

    std::ofstream metrics_out(result.metrics_path);
    metrics_out << metricsToJson(result.metrics) << '\n';
    std::ofstream summary_out(result.summary_path);
    summary_out << caseResultSummaryJson(result) << '\n';

    return result;
}

bool caseSteadyForwardWalk(const CaseResult& result, std::string& reason) {
    constexpr const char* kCase = "steady_forward_walk";
    const auto& m = result.metrics;
    if (!(m.walk_sample_count >= 250)) {
        reason = "steady walk should sustain many active samples";
        return false;
    }
    if (!(m.stride_count >= 5)) {
        reason = "steady walk should cover multiple strides";
        return false;
    }
    if (!(m.path_length_m >= 0.12)) {
        reason = "steady walk should accumulate measurable path length";
        return false;
    }
    if (!(m.net_displacement_m >= 0.08)) {
        reason = "steady walk should move the body forward";
        return false;
    }
    if (!(m.max_abs_roll_rad < 0.65 && m.max_abs_pitch_rad < 0.65)) {
        reason = "steady walk should remain inside the tilt envelope";
        return false;
    }
    if (!(m.saw_fault == false)) {
        reason = "steady walk should not trip a fault";
        return false;
    }
    if (!(m.mean_horizontal_speed_mps >= 0.02 && m.mean_horizontal_speed_mps <= 0.22)) {
        reason = "steady walk mean speed should stay in the expected band";
        return false;
    }
    if (!(m.max_contact_anchor_max_drift_m <=
          locomotionLimitDouble(kCase, "max_contact_anchor_max_drift_m", 0.80))) {
        reason = "steady walk should keep stance anchors bounded over repeated contacts";
        return false;
    }
    if (!(m.min_measured_foot_world_z_m >=
          locomotionLimitDouble(kCase, "min_measured_foot_world_z_m", -0.08))) {
        reason = "steady walk should avoid deep measured foot penetration";
        return false;
    }
    if (!(m.max_contact_tracking_error_m <=
          locomotionLimitDouble(kCase, "max_contact_tracking_error_m", 0.20))) {
        reason = "steady walk should keep stance tracking error bounded";
        return false;
    }
    return true;
}

bool caseTurnInPlace(const CaseResult& result, std::string& reason,
                     const double expected_yaw_sign = 1.0) {
    const auto& m = result.metrics;
    if (!(std::abs(m.yaw_delta_rad) >= 0.25)) {
        reason = "turn-in-place should accumulate yaw";
        return false;
    }
    if (!(m.yaw_delta_rad * expected_yaw_sign > 0.0)) {
        reason = "turn-in-place yaw should match commanded sign";
        return false;
    }
    if (!(m.net_displacement_m <= 0.20)) {
        reason = "turn-in-place should keep net translation bounded";
        return false;
    }
    if (!(m.path_length_m <= 2.5)) {
        reason = "turn-in-place path length should stay bounded";
        return false;
    }
    if (!(m.stride_count >= 4)) {
        reason = "turn-in-place should still step through multiple strides";
        return false;
    }
    if (m.saw_fault) {
        reason = "turn-in-place should not fault";
        return false;
    }
    return true;
}

bool caseTurnInPlacePositive(const CaseResult& result, std::string& reason) {
    return caseTurnInPlace(result, reason, 1.0);
}

bool caseTurnInPlaceNegative(const CaseResult& result, std::string& reason) {
    return caseTurnInPlace(result, reason, -1.0);
}

bool caseGaitTransitionStability(const CaseResult& result, std::string& reason) {
    constexpr const char* kCase = "gait_transition_stability";
    const auto& m = result.metrics;
    if (m.saw_fault) {
        reason = "gait transition case should not fault";
        return false;
    }
    if (m.mode_transition_count < 2) {
        reason = "gait transition case should show at least two mode transitions";
        return false;
    }
    if (m.gait_segments.size() < 4) {
        reason = "gait transition case should preserve multiple gait segments";
        return false;
    }
    if (!(m.walk_sample_count >= locomotionLimitSizeT(kCase, "walk_sample_count_min", 400))) {
        reason = "gait transition case should preserve a sustained active walk window";
        return false;
    }
    if (!(m.stride_count >= locomotionLimitSizeT(kCase, "stride_count_min", 6))) {
        reason = "gait transition case should cover multiple strides across transitions";
        return false;
    }
    if (!(m.max_step_length_m > m.min_step_length_m + 0.001)) {
        reason = "gait transition case should change step length across gait changes";
        return false;
    }
    if (!(m.max_swing_height_m > m.min_swing_height_m + 0.001)) {
        reason = "gait transition case should change swing height across gait changes";
        return false;
    }
    if (!(m.max_contact_anchor_max_drift_m <=
          locomotionLimitDouble(kCase, "max_contact_anchor_max_drift_m", 0.60))) {
        reason = "gait transitions should keep stance anchors bounded";
        return false;
    }
    if (!(m.min_measured_foot_world_z_m >=
          locomotionLimitDouble(kCase, "min_measured_foot_world_z_m", -0.08))) {
        reason = "gait transitions should avoid deep measured foot penetration";
        return false;
    }
    if (!(m.max_contact_tracking_error_m <=
          locomotionLimitDouble(kCase, "max_contact_tracking_error_m", 0.12))) {
        reason = "gait transitions should keep stance tracking error bounded";
        return false;
    }
    return true;
}

bool caseLongWalkObservability(const CaseResult& result, std::string& reason) {
    constexpr const char* kSuite = "locomotion_regression";
    constexpr const char* kCase = "long_walk_observability";
    const auto& m = result.metrics;
    const std::size_t min_stride = test_limits::getSizeT(kSuite, kCase, "", "min_stride_count", 6);
    const double min_path_m = test_limits::getDouble(kSuite, kCase, "", "min_path_length_m", 0.75);
    const double kTransitionImprovementMinM =
        test_limits::getDouble(kSuite, kCase, "", "transition_improvement_min_m", 0.001);
    const double kMaxContactAnchorMaxDriftM =
        test_limits::getDouble(kSuite, kCase, "", "max_contact_anchor_max_drift_m", 0.08);
    const double kMinMeasuredFootWorldZM =
        test_limits::getDouble(kSuite, kCase, "", "min_measured_foot_world_z_m", -0.03);
    const double kMaxContactTrackingErrorM =
        test_limits::getDouble(kSuite, kCase, "", "max_contact_tracking_error_m", 0.10);
    if (m.first_read_fail || m.solver_held_steps != 0) {
        reason = "long walk must not lose a physics read or publish a held solver sample";
        return false;
    }
    if (m.saw_fault || m.final_fault != FaultCode::NONE) {
        reason = "long walk must complete without a safety fault; the separate tilt test checks detection";
        return false;
    }
    const std::size_t requested_walk_samples = static_cast<std::size_t>(std::count_if(
        result.samples.begin(), result.samples.end(), [](const MotionSample& sample) {
            return sample.requested_motion.mode == RobotMode::WALK;
        }));
    if (requested_walk_samples == 0 || m.walk_sample_count != requested_walk_samples
        || m.final_mode != RobotMode::STAND) {
        reason = "long walk must remain in WALK for the entire requested window and return to STAND";
        return false;
    }
    if (!(m.stride_count >= min_stride)) {
        reason = "long walk should accumulate many strides";
        return false;
    }
    if (!(m.path_length_m >= min_path_m)) {
        reason = "long walk should accumulate path length";
        return false;
    }
    constexpr const char* kSlowTripodPhaseLabel = "long_walk_observability_phase_2";
    constexpr const char* kFastTripodPhaseLabel = "long_walk_observability_phase_3";
    const std::size_t kTransitionWindowSamples = samplesForDuration(1.2, m.sample_period_s);
    const std::size_t kBaselineTailSamples = samplesForDuration(0.8, m.sample_period_s);
    std::vector<double> slow_tripod_body_heights_m{};
    std::vector<double> slow_tripod_governor_height_delta_m{};
    std::vector<bool> slow_tripod_feasibility_degraded{};
    std::size_t transition_samples = 0;
    double transition_sum_body_height_m = 0.0;
    double transition_max_body_height_m = -std::numeric_limits<double>::infinity();
    double transition_sum_governor_height_delta_m = 0.0;
    std::size_t transition_degraded_samples = 0;
    for (const MotionSample& sample : result.samples) {
        if (sample.phase_label == kSlowTripodPhaseLabel) {
            slow_tripod_body_heights_m.push_back(sample.position.z);
            slow_tripod_governor_height_delta_m.push_back(sample.governor.body_height_delta_m);
            slow_tripod_feasibility_degraded.push_back(
                sample.locomotion_feasibility.dynamic_risk ||
                sample.locomotion_feasibility.control_margin_m < 0.0 ||
                sample.locomotion_feasibility.sparse_support);
        }
        if (sample.phase_label != kFastTripodPhaseLabel) {
            continue;
        }
        transition_sum_body_height_m += sample.position.z;
        transition_max_body_height_m = std::max(transition_max_body_height_m, sample.position.z);
        transition_sum_governor_height_delta_m += sample.governor.body_height_delta_m;
        if (sample.locomotion_feasibility.dynamic_risk ||
            sample.locomotion_feasibility.control_margin_m < 0.0 ||
            sample.locomotion_feasibility.sparse_support) {
            ++transition_degraded_samples;
        }
        ++transition_samples;
        if (transition_samples >= kTransitionWindowSamples) {
            break;
        }
    }
    if (slow_tripod_body_heights_m.size() < kBaselineTailSamples) {
        reason = "long walk should expose enough slow-tripod samples before the fast transition";
        return false;
    }
    if (transition_samples < kTransitionWindowSamples) {
        reason = "long walk should expose enough early fast-tripod samples for transition validation";
        return false;
    }
    double baseline_tail_sum_body_height_m = 0.0;
    for (std::size_t i = slow_tripod_body_heights_m.size() - kBaselineTailSamples;
         i < slow_tripod_body_heights_m.size();
         ++i) {
        baseline_tail_sum_body_height_m += slow_tripod_body_heights_m[i];
    }
    const double baseline_tail_mean_body_height_m =
        baseline_tail_sum_body_height_m / static_cast<double>(kBaselineTailSamples);
    const double transition_mean_body_height_m =
        transition_sum_body_height_m / static_cast<double>(transition_samples);
    double baseline_tail_sum_governor_height_delta_m = 0.0;
    std::size_t baseline_degraded_samples = 0;
    for (std::size_t i = slow_tripod_governor_height_delta_m.size() - kBaselineTailSamples;
         i < slow_tripod_governor_height_delta_m.size();
         ++i) {
        baseline_tail_sum_governor_height_delta_m += slow_tripod_governor_height_delta_m[i];
        baseline_degraded_samples += slow_tripod_feasibility_degraded[i] ? 1 : 0;
    }
    const double baseline_tail_mean_governor_height_delta_m =
        baseline_tail_sum_governor_height_delta_m / static_cast<double>(kBaselineTailSamples);
    const double transition_mean_governor_height_delta_m =
        transition_sum_governor_height_delta_m / static_cast<double>(transition_samples);
    const bool transition_feasibility_worsened =
        transition_degraded_samples > baseline_degraded_samples;
    if (!(transition_mean_body_height_m >= baseline_tail_mean_body_height_m + kTransitionImprovementMinM) &&
        transition_mean_governor_height_delta_m < baseline_tail_mean_governor_height_delta_m - 0.001 &&
        !transition_feasibility_worsened) {
        reason = "fast tripod transition should not request additional body squat without worse feasibility";
        return false;
    }
    (void)transition_max_body_height_m;
    double max_pre_fault_contact_anchor_max_drift_m = 0.0;
    double min_pre_fault_measured_foot_world_z_m = std::numeric_limits<double>::infinity();
    double max_pre_fault_contact_tracking_error_m = 0.0;
    for (const MotionSample& sample : result.samples) {
        if (!sample.locomotion_debug.valid) {
            continue;
        }
        min_pre_fault_measured_foot_world_z_m = std::min(
            min_pre_fault_measured_foot_world_z_m,
            sample.locomotion_debug.min_measured_foot_world_z_m);
        for (int leg = 0; leg < kNumLegs; ++leg) {
            const std::size_t leg_index = static_cast<std::size_t>(leg);
            max_pre_fault_contact_anchor_max_drift_m = std::max(
                max_pre_fault_contact_anchor_max_drift_m,
                sample.locomotion_debug.contact_anchor_max_drift_m[leg_index]);
            if (sample.locomotion_debug.contact_anchor_valid[leg_index]) {
                max_pre_fault_contact_tracking_error_m = std::max(
                    max_pre_fault_contact_tracking_error_m,
                    sample.locomotion_debug.commanded_tracking_error_m[leg_index]);
            }
        }
    }
    if (!std::isfinite(min_pre_fault_measured_foot_world_z_m)) {
        reason = "long walk should expose locomotion diagnostics throughout the run";
        return false;
    }
    if (!(max_pre_fault_contact_anchor_max_drift_m <= kMaxContactAnchorMaxDriftM)) {
        reason = "long walk should keep stance foot contact anchors from drifting excessively while contact is held";
        return false;
    }
    if (!(min_pre_fault_measured_foot_world_z_m >= kMinMeasuredFootWorldZM)) {
        reason = "long walk should keep measured feet from penetrating materially below the ground plane";
        return false;
    }
    if (!(max_pre_fault_contact_tracking_error_m <= kMaxContactTrackingErrorM)) {
        reason = "long walk should avoid sustained large commanded-versus-measured stance foot error";
        return false;
    }
    return true;
}

bool caseLongWalkAggressiveDiagnostic(const CaseResult& result, std::string& reason) {
    const auto& m = result.metrics;
    if (m.first_read_fail || m.solver_held_steps != 0) {
        reason = "aggressive long-walk diagnostic exposed a failed read or held physics sample";
        return false;
    }
    if (m.first_fault != FaultCode::NONE
        && m.first_fault != FaultCode::TIP_OVER
        && m.first_fault != FaultCode::BODY_COLLAPSE) {
        reason = "aggressive long-walk diagnostic exposed an unexpected fault class";
        return false;
    }
    if (m.saw_fault && m.first_fault_step * m.sample_period_s <= 2.5) {
        reason = "aggressive long-walk diagnostic faulted before a useful motion window";
        return false;
    }
    if (m.stride_count < 5
        || pathBeforeFirstFaultM(result.samples, m.sample_period_s) < 0.75) {
        reason = "aggressive long-walk diagnostic did not collect enough pre-fault motion";
        return false;
    }
    return true;
}

bool caseLongWalkInjectedTiltSafety(const CaseResult& result, std::string& reason) {
    const auto& m = result.metrics;
    if (m.first_read_fail || m.solver_held_steps != 0) {
        reason = "injected tilt should not turn into a physics bus failure";
        return false;
    }
    if (m.first_fault != FaultCode::TIP_OVER || m.first_fault_step >= result.samples.size()) {
        reason = "injected tilt should trigger TIP_OVER under the long-walk safety configuration";
        return false;
    }
    const auto injected_phase = std::find_if(
        result.samples.begin(), result.samples.end(), [](const MotionSample& sample) {
            return sample.phase_label == "long_walk_observability_phase_3";
        });
    // Match the explicit callback's phase-local sample, including when the
    // harness scales phase lengths for a different bus period.
    constexpr std::size_t kInjectionStepInPhase = 300;
    const auto injected_step = static_cast<std::size_t>(
        std::distance(result.samples.begin(), injected_phase)) + kInjectionStepInPhase;
    if (injected_phase == result.samples.end() || m.first_fault_step != injected_step) {
        reason = "injected tilt should fault on the injected sample, not on a spontaneous earlier tilt";
        return false;
    }
    if (!(m.first_fault_step * m.sample_period_s > 10.0)) {
        reason = "injected tilt should follow a sustained healthy walking window";
        return false;
    }
    return true;
}

void configureLongWalkController(control_config::ControlConfig& cfg) {
    cfg.gravity_feedforward.enabled = true;
    cfg.gravity_feedforward.scale_coxa = 0.0;
    cfg.gravity_feedforward.scale_femur = 0.30;
    cfg.gravity_feedforward.scale_tibia = 0.30;
    cfg.gravity_feedforward.stiffness_gain_scale = 0.62;
    cfg.gravity_feedforward.delta_lpf_tau_s = 0.08;
    cfg.gravity_feedforward.include_foot_reaction = true;
    cfg.gravity_feedforward.include_self_weight = false;
}

bool caseLongWalkContactHealth(const CaseResult& result, std::string& reason) {
    constexpr const char* kSuite = "locomotion_regression";
    constexpr const char* kCase = "long_walk_contact_health";
    const auto& m = result.metrics;
    const double min_walk_duration_s =
        test_limits::getDouble(kSuite, kCase, "", "min_walk_duration_s", 10.0);
    const std::size_t min_stride = test_limits::getSizeT(kSuite, kCase, "", "min_stride_count", 6);
    const double min_path_m = test_limits::getDouble(kSuite, kCase, "", "min_path_length_m", 0.75);
    const double max_impulse_ns =
        test_limits::getDouble(kSuite, kCase, "", "max_peak_normal_impulse_ns", 1.0);
    if (m.solver_held_solver_not_converged_steps > 0
        || m.solver_held_non_finite_impulse_steps > 0
        || m.solver_held_non_finite_velocity_steps > 0) {
        reason =
            "contact-health walk should not hold on solver non-convergence or non-finite impulse/velocity";
        return false;
    }
    if (m.first_read_fail
        && (m.first_failed_failure_reason
                == static_cast<int>(physics_sim::SolverFailureReason::SolverNotConverged)
            || m.first_failed_failure_reason
                == static_cast<int>(physics_sim::SolverFailureReason::NonFiniteImpulse)
            || m.first_failed_failure_reason
                == static_cast<int>(physics_sim::SolverFailureReason::NonFiniteVelocity))) {
        reason = "contact-health walk should not bus-timeout from a contact-solver hold";
        return false;
    }
    if (!(m.peak_solver_normal_impulse <= max_impulse_ns)) {
        reason = "contact-health walk should keep peak normal impulse inside the live 1 N·s cap";
        return false;
    }
    if (!(m.walk_sample_count >= samplesForDuration(min_walk_duration_s, m.sample_period_s))) {
        reason = "contact-health walk should sustain a long walking window";
        return false;
    }
    if (!(m.stride_count >= min_stride)) {
        reason = "contact-health walk should accumulate strides";
        return false;
    }
    if (!(m.path_length_m >= min_path_m)) {
        reason = "contact-health walk should accumulate path length";
        return false;
    }
    return true;
}

bool caseTimeoutFallback(const CaseResult& result, std::string& reason) {
    constexpr const char* kCase = "command_timeout_fallback";
    const auto& m = result.metrics;
    if (!m.saw_fault) {
        reason = "timeout fallback should eventually reject the stale intent";
        return false;
    }
    auto timeout_it = std::find_if(
        result.samples.begin(),
        result.samples.end(),
        [](const MotionSample& sample) {
            return sample.status.active_fault == FaultCode::COMMAND_TIMEOUT;
        });
    if (timeout_it == result.samples.end()) {
        reason = "timeout fallback should trip COMMAND_TIMEOUT";
        return false;
    }
    const std::size_t timeout_step = timeout_it->step_index;
    if (!(m.final_mode == RobotMode::SAFE_IDLE)) {
        reason = "timeout fallback should land in SAFE_IDLE";
        return false;
    }
    if (!(timeout_step > 20 && timeout_step < result.samples.size())) {
        reason = "timeout fallback should trip after the initial hold window";
        return false;
    }
    double post_fault_path_length_m = 0.0;
    double max_post_fault_roll_rad = 0.0;
    double max_post_fault_pitch_rad = 0.0;
    for (std::size_t i = 1; i < result.samples.size(); ++i) {
        const MotionSample& sample = result.samples[i];
        if (sample.step_index <= timeout_step) {
            continue;
        }
        post_fault_path_length_m += sample.horizontal_speed_mps * m.sample_period_s;
        max_post_fault_roll_rad = std::max(
            max_post_fault_roll_rad,
            std::abs(sample.estimated.body_twist_state.twist_pos_rad.x));
        max_post_fault_pitch_rad = std::max(
            max_post_fault_pitch_rad,
            std::abs(sample.estimated.body_twist_state.twist_pos_rad.y));
    }
    if (!(post_fault_path_length_m <= locomotionLimitDouble(kCase, "path_length_m_max_after_fault", 0.25))) {
        reason = "timeout fallback should not keep accumulating path length after the freshness trip";
        return false;
    }
    if (!(max_post_fault_roll_rad <= locomotionLimitDouble(kCase, "max_abs_roll_rad_max", 0.20) &&
          max_post_fault_pitch_rad <= locomotionLimitDouble(kCase, "max_abs_pitch_rad_max", 0.20))) {
        reason = "timeout fallback should settle without secondary instability";
        return false;
    }
    return true;
}

bool caseSparseSupportWalk(const CaseResult& result, std::string& reason) {
    constexpr const char* kCase = "low_support_walk";
    const auto& m = result.metrics;
    if (!(m.walk_sample_count >= 250)) {
        reason = "low-support walk should keep moving";
        return false;
    }
    if (!(m.stride_count >= 4)) {
        reason = "low-support walk should still generate stride cycles";
        return false;
    }
    if (!(m.min_support_margin_m < 0.06)) {
        reason = "low-support walk should actually exercise the lower margin envelope";
        return false;
    }
    if (!(m.min_command_scale < 0.99 || m.min_cadence_scale < 0.99)) {
        reason = "low-support walk should trigger some governor shaping";
        return false;
    }
    if (m.saw_fault) {
        reason = "low-support walk should not fault";
        return false;
    }
    if (!(m.max_contact_anchor_max_drift_m <=
          locomotionLimitDouble(kCase, "max_contact_anchor_max_drift_m", 0.30))) {
        reason = "low-support walk should keep stance anchors bounded";
        return false;
    }
    if (!(m.min_measured_foot_world_z_m >=
          locomotionLimitDouble(kCase, "min_measured_foot_world_z_m", -0.10))) {
        reason = "low-support walk should avoid deep measured foot penetration";
        return false;
    }
    if (!(m.max_walk_contact_tracking_error_m <=
          locomotionLimitDouble(kCase, "max_contact_tracking_error_m", 0.08))) {
        reason = "low-support walk should keep stance tracking error bounded";
        return false;
    }
    return true;
}

bool caseAggressiveGovernor(const CaseResult& result, std::string& reason) {
    constexpr const char* kCase = "aggressive_governor";
    const auto& m = result.metrics;
    if (!(m.min_command_scale < 0.95)) {
        reason = "aggressive command should be attenuated by the governor";
        return false;
    }
    if (!(m.min_cadence_scale < 0.97)) {
        reason = "aggressive command should reduce cadence";
        return false;
    }
    if (!(m.max_governed_speed_mps > 0.01)) {
        reason = "aggressive command should not collapse to zero";
        return false;
    }
    if (!(m.stride_count >= 2)) {
        reason = "aggressive command should still produce stepping";
        return false;
    }
    if (m.saw_fault) {
        reason = "aggressive governor case should remain in bounds";
        return false;
    }
    if (!(m.max_contact_anchor_max_drift_m <=
          locomotionLimitDouble(kCase, "max_contact_anchor_max_drift_m", 0.55))) {
        reason = "aggressive governor case should keep stance anchors bounded";
        return false;
    }
    if (!(m.min_measured_foot_world_z_m >=
          locomotionLimitDouble(kCase, "min_measured_foot_world_z_m", -0.11))) {
        reason = "aggressive governor case should avoid deep measured foot penetration";
        return false;
    }
    if (!(m.max_contact_tracking_error_m <=
          locomotionLimitDouble(kCase, "max_contact_tracking_error_m", 0.24))) {
        reason = "aggressive governor case should keep stance tracking error bounded";
        return false;
    }
    return true;
}

bool checkTiltSafetyTrip(const CaseResult& result, std::string& reason, bool require_travel) {
    constexpr const char* kCase = "tilt_safety_trip";
    const auto& m = result.metrics;
    if (!m.saw_fault) {
        reason = "tilt safety case should trip a fault";
        return false;
    }
    if (m.first_fault != FaultCode::TIP_OVER) {
        reason = "tilt safety case should trip TIP_OVER";
        return false;
    }
    if (!(m.first_fault_step > 40 && m.first_fault_step < result.samples.size())) {
        reason = "tilt safety case should fault after motion begins";
        return false;
    }
    if (result.samples[m.first_fault_step].phase_label != "unsafe_walk") {
        reason = "tilt safety case must remain healthy until the unsafe command";
        return false;
    }
    const double prefault_path_m = pathBeforeFirstFaultM(result.samples, m.sample_period_s);
    std::cout << "tilt_path_census prefault_path_m=" << prefault_path_m
              << " whole_run_path_m=" << m.path_length_m << '\n';
    if (require_travel && !(prefault_path_m > 0.1)) {
        reason = "tilt safety case should accumulate motion before the fault";
        return false;
    }
    if (!(m.first_fault_step <= locomotionLimitSizeT(kCase, "first_fault_step_max", 1200))) {
        reason = "tilt safety case should fault before a prolonged unstable tail develops";
        return false;
    }
    const std::size_t pre_fault_quality_end_step =
        m.first_fault_step > samplesForDuration(0.25, m.sample_period_s)
            ? m.first_fault_step - samplesForDuration(0.25, m.sample_period_s)
            : m.first_fault_step;
    double pre_fault_max_roll_rad = 0.0;
    double pre_fault_max_pitch_rad = 0.0;
    double pre_fault_max_contact_tracking_error_m = 0.0;
    for (const MotionSample& sample : result.samples) {
        if (sample.step_index >= pre_fault_quality_end_step) {
            break;
        }
        pre_fault_max_roll_rad = std::max(
            pre_fault_max_roll_rad,
            std::abs(sample.estimated.body_twist_state.twist_pos_rad.x));
        pre_fault_max_pitch_rad = std::max(
            pre_fault_max_pitch_rad,
            std::abs(sample.estimated.body_twist_state.twist_pos_rad.y));
        if (sample.locomotion_debug.valid) {
            for (int leg = 0; leg < kNumLegs; ++leg) {
                const std::size_t leg_index = static_cast<std::size_t>(leg);
                if (sample.locomotion_debug.contact_anchor_valid[leg_index]) {
                    pre_fault_max_contact_tracking_error_m = std::max(
                        pre_fault_max_contact_tracking_error_m,
                        sample.locomotion_debug.commanded_tracking_error_m[leg_index]);
                }
            }
        }
    }
    if (!(pre_fault_max_roll_rad <= locomotionLimitDouble(kCase, "max_abs_roll_rad_max", 0.24) &&
          pre_fault_max_pitch_rad <= locomotionLimitDouble(kCase, "max_abs_pitch_rad_max", 0.16))) {
        reason = "tilt safety case should trip before extreme secondary tilt develops";
        return false;
    }
    if (!(pre_fault_max_contact_tracking_error_m <=
          locomotionLimitDouble(kCase, "max_contact_tracking_error_m", 0.16))) {
        reason = "tilt safety case should not accumulate extreme stance tracking error before the trip";
        return false;
    }
    return true;
}

bool caseTiltSafetyTrip(const CaseResult& result, std::string& reason) {
    return checkTiltSafetyTrip(result, reason, true);
}

bool caseTiltSafetyImmediate(const CaseResult& result, std::string& reason) {
    return checkTiltSafetyTrip(result, reason, false);
}

std::vector<CaseSpec> buildCaseCatalog() {
    const std::filesystem::path nominal_scenario = resolveExistingPath({
        "scenarios/01_nominal_stand_walk.toml",
        "../scenarios/01_nominal_stand_walk.toml",
        "hexapod-server/scenarios/01_nominal_stand_walk.toml",
    });
    const std::filesystem::path long_walk_scenario = resolveExistingPath({
        "scenarios/05_long_walk_observability.toml",
        "../scenarios/05_long_walk_observability.toml",
        "hexapod-server/scenarios/05_long_walk_observability.toml",
    });
    const std::filesystem::path long_walk_contact_health_scenario = resolveExistingPath({
        "scenarios/05_long_walk_contact_health.toml",
        "../scenarios/05_long_walk_contact_health.toml",
        "hexapod-server/scenarios/05_long_walk_contact_health.toml",
    });
    const std::filesystem::path timeout_scenario = resolveExistingPath({
        "scenarios/02_command_timeout_fallback.toml",
        "../scenarios/02_command_timeout_fallback.toml",
        "hexapod-server/scenarios/02_command_timeout_fallback.toml",
    });

    const std::vector<MotionPhase> nominal_stand_walk = buildPhasesFromScenario(
        nominal_scenario,
        "nominal_stand_walk");
    const std::vector<MotionPhase> long_walk_aggressive = buildPhasesFromScenario(
        long_walk_scenario,
        "long_walk_aggressive_diagnostic");
    const std::filesystem::path long_walk_health_scenario = resolveExistingPath({
        "scenarios/05_long_walk_feasible_health.toml",
        "../scenarios/05_long_walk_feasible_health.toml",
        "hexapod-server/scenarios/05_long_walk_feasible_health.toml",
    });
    const std::vector<MotionPhase> long_walk = buildPhasesFromScenario(
        long_walk_health_scenario,
        "long_walk_observability");
    const std::vector<MotionPhase> long_walk_contact_health = buildPhasesFromScenario(
        long_walk_contact_health_scenario,
        "long_walk_contact_health");
    const std::vector<MotionPhase> timeout_fallback = buildPhasesFromScenario(
        timeout_scenario,
        "command_timeout_fallback");

    std::vector<CaseSpec> cases;

    cases.push_back(CaseSpec{
        "steady_forward_walk",
        "Sustained forward walk should accumulate displacement over many strides without tipping.",
        {
            makePhase("stand_settle", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0}, 100),
            makePhase("steady_walk", ScenarioMotionIntent{true, RobotMode::WALK, GaitType::TRIPOD, 0.14, 0.08, 0.0, 0.0}, 700),
            makePhase("stand_exit", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0}, 80),
        },
        false,
        false,
        caseSteadyForwardWalk,
    });

    cases.push_back(CaseSpec{
        "turn_in_place",
        "A +yaw turn-in-place command should rotate the body while keeping translation bounded.",
        {
            makePhase("stand_settle", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0}, 100),
            makePhase("turn", ScenarioMotionIntent{true, RobotMode::WALK, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0, 0.45}, 700),
            makePhase("stand_exit", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0}, 60),
        },
        false,
        false,
        caseTurnInPlacePositive,
    });

    cases.push_back(CaseSpec{
        "turn_in_place_negative",
        "A -yaw turn-in-place command should rotate the opposite way with the same translation bounds.",
        {
            makePhase("stand_settle", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0}, 100),
            makePhase("turn", ScenarioMotionIntent{true, RobotMode::WALK, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0, -0.45}, 700),
            makePhase("stand_exit", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0}, 60),
        },
        false,
        false,
        caseTurnInPlaceNegative,
    });

    cases.push_back(CaseSpec{
        "ripple_turn_in_place",
        "Fixed-gait RIPPLE +yaw spot turn should rotate while keeping translation bounded (not a default).",
        {
            makePhase("stand_settle", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0}, 100),
            makePhase("turn", ScenarioMotionIntent{true, RobotMode::WALK, GaitType::RIPPLE, 0.14, 0.0, 0.0, 0.0, 0.45}, 700),
            makePhase("stand_exit", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0}, 60),
        },
        false,
        false,
        caseTurnInPlacePositive,
    });

    cases.push_back(CaseSpec{
        "ripple_turn_in_place_negative",
        "Fixed-gait RIPPLE -yaw spot turn mirror (not a default or automatic transition).",
        {
            makePhase("stand_settle", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0}, 100),
            makePhase("turn", ScenarioMotionIntent{true, RobotMode::WALK, GaitType::RIPPLE, 0.14, 0.0, 0.0, 0.0, -0.45}, 700),
            makePhase("stand_exit", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0}, 60),
        },
        false,
        false,
        caseTurnInPlaceNegative,
    });

    cases.push_back(CaseSpec{
        "gait_transition_stability",
        "Mixed gait changes should preserve motion without an abrupt safety stop.",
        {
            makePhase("settle", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0}, 100),
            makePhase("tripod_walk", ScenarioMotionIntent{true, RobotMode::WALK, GaitType::TRIPOD, 0.14, 0.06, 0.0, 0.0}, 260),
            makePhase("ripple_walk", ScenarioMotionIntent{true, RobotMode::WALK, GaitType::RIPPLE, 0.14, 0.05, 0.12, 0.18}, 240),
            makePhase("wave_walk", ScenarioMotionIntent{true, RobotMode::WALK, GaitType::WAVE, 0.14, 0.04, -0.18, -0.12}, 240),
            makePhase("recover", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0}, 100),
        },
        false,
        false,
        caseGaitTransitionStability,
    });

    // Diagnostic for the opt-in contact-clearance screen. The yaw boundary is
    // deliberately placed between ordinary 5 ms ticks rather than at a gait
    // reset; full-rate target continuity is checked from the emitted trace.
    cases.push_back(CaseSpec{
        "clearance_yaw_transition_probe",
        "A walking translation-to-yaw command transition should remain observable without a physics hold.",
        {
            makePhase("settle", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0}, 100),
            makePhase("translate", ScenarioMotionIntent{true, RobotMode::WALK, GaitType::TRIPOD, 0.14, 0.14, 0.0, 0.0}, 301),
            makePhase("mixed_turn", ScenarioMotionIntent{true, RobotMode::WALK, GaitType::TRIPOD, 0.14, 0.14, 0.0, 0.0, 0.18}, 121),
            makePhase("pure_turn", ScenarioMotionIntent{true, RobotMode::WALK, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0, 0.35}, 240),
            makePhase("translate_again", ScenarioMotionIntent{true, RobotMode::WALK, GaitType::TRIPOD, 0.14, 0.14, 0.0, 0.0}, 300),
            makePhase("recover", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0}, 80),
        },
        false,
        false,
        [](const CaseResult& result, std::string& reason) {
            if (result.metrics.saw_fault || result.metrics.solver_held_steps != 0) {
                reason = "clearance/yaw probe should not fault or hold";
                return false;
            }
            if (result.metrics.stride_count < 4) {
                reason = "clearance/yaw probe should include multiple strides";
                return false;
            }
            return true;
        },
        {},
        true,
    });

    cases.push_back(CaseSpec{
        "aggressive_governor",
        "Aggressive commands should be softened continuously instead of being hard-stopped.",
        {
            makePhase("settle", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0}, 100),
            makePhase("aggressive_walk", ScenarioMotionIntent{true, RobotMode::WALK, GaitType::TRIPOD, 0.14, 0.28, 0.24, 0.0}, 140),
            makePhase("recover", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0}, 80),
        },
        false,
        false,
        caseAggressiveGovernor,
    });

    cases.push_back(CaseSpec{
        "command_timeout_fallback",
        "A stale command stream should fall back through freshness gating rather than keep walking indefinitely.",
        timeout_fallback,
        false,
        false,
        caseTimeoutFallback,
        [](control_config::ControlConfig& cfg) {
            cfg.freshness.intent.max_allowed_age_us = DurationUs{250'000};
            cfg.freshness.intent.require_timestamp = true;
            cfg.freshness.intent.require_nonzero_sample_id = true;
            cfg.freshness.intent.require_monotonic_sample_id = true;
        },
    });

    cases.push_back(CaseSpec{
        "low_support_walk",
        "A low-body, sparse-support walk should be shaped by the governor but still keep moving.",
        {
            makePhase("settle", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.08, 0.0, 0.0, 0.0}, 100),
            makePhase("sparse_walk", ScenarioMotionIntent{true, RobotMode::WALK, GaitType::WAVE, 0.08, 0.03, 0.0, 0.05}, 500),
            makePhase("recover", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.08, 0.0, 0.0, 0.0}, 80),
        },
        false,
        false,
        caseSparseSupportWalk,
    });

    cases.push_back(CaseSpec{
        "long_walk_contact_health",
        "A moderate long walk should stay free of contact-solver holds without requiring a late safety trip.",
        long_walk_contact_health,
        false,
        false,
        caseLongWalkContactHealth,
    });

    cases.push_back(CaseSpec{
        "long_walk_observability",
        "The long-walk scenario should complete its full motion window without faults, held samples, or failed reads.",
        long_walk,
        true,
        false,
        caseLongWalkObservability,
        configureLongWalkController,
    });

    cases.push_back(CaseSpec{
        "long_walk_aggressive_diagnostic",
        "Historical 0.6 m/s sideways demand, retained as an explicit diagnostic rather than a healthy-walk gate.",
        long_walk_aggressive,
        true,
        false,
        caseLongWalkAggressiveDiagnostic,
        configureLongWalkController,
        true,
    });

    cases.push_back(CaseSpec{
        "long_walk_injected_tilt_safety",
        "Explicit-only measured-tilt safety detection probe under the exact long-walk controller configuration.",
        long_walk,
        true,
        false,
        caseLongWalkInjectedTiltSafety,
        configureLongWalkController,
        true,
        [](CapturingPhysicsSimBridge& bridge, const MotionPhase& phase, std::size_t step_in_phase) {
            if (phase.label == "long_walk_observability_phase_3"
                && step_in_phase == 300) {
                bridge.injectMeasuredRollForNextRead(0.90);
            }
            return true;
        },
    });

    cases.push_back(CaseSpec{
        "tilt_safety_trip",
        "A deliberately tightened tilt envelope should still trigger safety before the robot falls flat.",
        {
            makePhase("settle", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.12, 0.0, 0.0, 0.0}, 100),
            // Establish the required healthy travel before requesting a deliberately
            // unsafe manoeuvre. Safety must never wait for a distance quota. The
            // original case started unsafe and counted drift AFTER the fault toward
            // its supposedly pre-fault path gate.
            makePhase("safe_walk", ScenarioMotionIntent{true, RobotMode::WALK, GaitType::TRIPOD, 0.12, 0.08, 0.0, 0.0}, 150),
            makePhase("unsafe_walk", ScenarioMotionIntent{true, RobotMode::WALK, GaitType::TRIPOD, 0.12, 0.45, 1.57, 0.0}, 600),
        },
        false,
        true,
        caseTiltSafetyTrip,
        [](control_config::ControlConfig& cfg) {
            cfg.safety.max_tilt_rad = AngleRad{0.25};
            cfg.safety.rapid_body_rate_radps = 0.45;
            cfg.safety.rapid_body_rate_max_contacts = 4;
        },
    });

    // Preserve the original immediate-unsafe input as an independent safety
    // regression: it must trip even when no minimum travel has been earned.
    cases.push_back(CaseSpec{
        "tilt_safety_immediate",
        "An unsafe command from stand must trip without waiting for a travel quota.",
        {
            makePhase("settle", ScenarioMotionIntent{true, RobotMode::STAND, GaitType::TRIPOD, 0.12, 0.0, 0.0, 0.0}, 100),
            makePhase("unsafe_walk", ScenarioMotionIntent{true, RobotMode::WALK, GaitType::TRIPOD, 0.12, 0.45, 1.57, 0.0}, 600),
        },
        false,
        true,
        caseTiltSafetyImmediate,
        [](control_config::ControlConfig& cfg) {
            cfg.safety.max_tilt_rad = AngleRad{0.25};
            cfg.safety.rapid_body_rate_radps = 0.45;
            cfg.safety.rapid_body_rate_max_contacts = 4;
        },
    });
    return cases;
}

bool profileAllowsCase(const CaseProfile profile, const CaseSpec& spec) {
    if (spec.explicit_only) {
        return false;
    }
    switch (profile) {
    case CaseProfile::Canonical:
        return !spec.stress_case;
    case CaseProfile::Stress:
        return spec.stress_case;
    case CaseProfile::All:
        return true;
    }
    return true;
}

void writeBundleIndex(const std::filesystem::path& artifact_root, const std::vector<CaseResult>& results) {
    const std::filesystem::path path = artifact_root / "manifest.json";
    std::ofstream out(path);
    out << "{\n  \"cases\": [\n";
    for (std::size_t i = 0; i < results.size(); ++i) {
        if (i > 0) {
            out << ",\n";
        }
        out << "    " << caseResultSummaryJson(results[i]);
    }
    out << "\n  ]\n}\n";
}

} // namespace

int main(int argc, char** argv) {
#if !defined(__linux__)
    std::cout << "skip test_locomotion_regression_suite (Linux-only)\n";
    return 0;
#else
    std::optional<std::string> requested_case{};
    std::optional<std::filesystem::path> requested_artifact_dir{};
    std::optional<std::uint64_t> perturbation_seed{};
    const char* sim_exe = nullptr;
    CaseProfile requested_profile = CaseProfile::Canonical;
    PhysicsSimSolverSettings solver_settings =
        physics_sim_test_utils::productionProximalSolverSettings();
    bool emit_metrics_json = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--emit-metrics-json") {
            emit_metrics_json = true;
            continue;
        }
        if (arg == "--limits-manifest") {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for --limits-manifest\n";
                return EXIT_FAILURE;
            }
            ++i;
            continue;
        }
        if (arg == "--case") {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for --case\n";
                return EXIT_FAILURE;
            }
            requested_case = argv[++i];
            continue;
        }
        if (arg == "--perturbation-seed") {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for --perturbation-seed\n";
                return EXIT_FAILURE;
            }
            const std::string value = argv[++i];
            std::size_t parsed = 0;
            try {
                if (value.empty() || value.front() == '-') {
                    throw std::invalid_argument("negative or empty seed");
                }
                perturbation_seed = std::stoull(value, &parsed, 10);
            } catch (const std::exception&) {
                std::cerr << "Invalid --perturbation-seed: " << value << '\n';
                return EXIT_FAILURE;
            }
            if (parsed != value.size()
                || *perturbation_seed > std::numeric_limits<std::uint32_t>::max()) {
                std::cerr << "Invalid --perturbation-seed: " << value << '\n';
                return EXIT_FAILURE;
            }
            continue;
        }
        if (arg == "--artifact-dir") {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for --artifact-dir\n";
                return EXIT_FAILURE;
            }
            requested_artifact_dir = std::filesystem::path(argv[++i]);
            continue;
        }
        if (arg == "--profile") {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for --profile\n";
                return EXIT_FAILURE;
            }
            const std::string profile = argv[++i];
            if (profile == "canonical") {
                requested_profile = CaseProfile::Canonical;
            } else if (profile == "stress") {
                requested_profile = CaseProfile::Stress;
            } else if (profile == "all") {
                requested_profile = CaseProfile::All;
            } else {
                std::cerr << "Unknown profile '" << profile << "'\n";
                return EXIT_FAILURE;
            }
            continue;
        }
        if (arg == "--solver-mode") {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for --solver-mode\n";
                return EXIT_FAILURE;
            }
            const std::string mode = argv[++i];
            if (mode == "pinocchio-proximal") {
                solver_settings.mode = physics_sim::PhysicsSolverMode::PinocchioProximal;
            } else if (mode == "pinocchio-compliant") {
                solver_settings.mode = physics_sim::PhysicsSolverMode::PinocchioProximalCompliant;
            } else {
                std::cerr << "Unknown solver mode '" << mode << "'\n";
                return EXIT_FAILURE;
            }
            continue;
        }
        if (arg == "--sim") {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for --sim\n";
                return EXIT_FAILURE;
            }
            sim_exe = argv[++i];
            continue;
        }
        if (arg.rfind("--", 0) == 0) {
            std::cerr << "Unknown argument: " << arg << '\n';
            return EXIT_FAILURE;
        }
        if (sim_exe == nullptr) {
            sim_exe = argv[i];
        } else {
            std::cerr << "Unexpected positional argument: " << arg << '\n';
            return EXIT_FAILURE;
        }
    }

    std::string manifest_err;
    if (!test_limits::init(argc, argv, manifest_err)) {
        std::cerr << manifest_err << '\n';
        return 2;
    }

    if (sim_exe == nullptr) {
        sim_exe = std::getenv("HEXAPOD_PHYSICS_SIM_EXE");
    }
    if (sim_exe == nullptr || sim_exe[0] == '\0') {
        std::cout << "skip test_locomotion_regression_suite (pass sim path or HEXAPOD_PHYSICS_SIM_EXE)\n";
        return 0;
    }

    const std::filesystem::path artifact_root = requested_artifact_dir.has_value()
                                                    ? *requested_artifact_dir
                                                    : defaultArtifactRoot();
    std::filesystem::create_directories(artifact_root);

    std::vector<CaseSpec> cases = buildCaseCatalog();
    if (requested_case.has_value()) {
        const auto it = std::find_if(cases.begin(), cases.end(), [&](const CaseSpec& spec) {
            return spec.name == *requested_case;
        });
        if (it == cases.end()) {
            std::cerr << "Unknown case '" << *requested_case << "'\n";
            std::cerr << "Available cases:\n";
            for (const CaseSpec& spec : cases) {
                std::cerr << "  " << spec.name << '\n';
            }
            return EXIT_FAILURE;
        }
        cases = {*it};
    } else {
        std::vector<CaseSpec> filtered;
        filtered.reserve(cases.size());
        for (const CaseSpec& spec : cases) {
            if (profileAllowsCase(requested_profile, spec)) {
                filtered.push_back(spec);
            }
        }
        cases = std::move(filtered);
    }

    std::vector<CaseResult> results;
    results.reserve(cases.size());

    bool all_passed = true;
    for (const CaseSpec& spec : cases) {
        try {
            CaseResult result = runCase(
                sim_exe, artifact_root, spec, solver_settings, perturbation_seed);
            all_passed = all_passed && result.passed;
            std::cout << spec.name
                      << " passed=" << (result.passed ? 1 : 0)
                      << " perturbation_seed="
                      << (perturbation_seed.has_value() ? std::to_string(*perturbation_seed) : "none")
                      << " solver_mode=" << result.solver_mode
                      << " compliant_override=" << (result.compliant_experiment_override ? 1 : 0)
                      << " samples=" << result.metrics.sample_count
                      << " stride_count=" << result.metrics.stride_count
                      << " path_m=" << formatDouble(result.metrics.path_length_m)
                      << " disp_m=" << formatDouble(result.metrics.net_displacement_m)
                      << " roll_max=" << formatDouble(result.metrics.max_abs_roll_rad)
                      << " pitch_max=" << formatDouble(result.metrics.max_abs_pitch_rad)
                      << " min_trust=" << formatDouble(result.metrics.min_model_trust)
                      << " min_scale=" << formatDouble(result.metrics.min_command_scale)
                      << " min_cadence=" << formatDouble(result.metrics.min_cadence_scale)
                      << " fault=" << faultName(result.metrics.final_fault)
                      << '\n';
            {
                const auto& m = result.metrics;
                std::cout << spec.name << " recover_census"
                          << " first_fault=" << faultName(m.first_fault)
                          << " first_fault_step=" << m.first_fault_step
                          << " first_read_fail=" << (m.first_read_fail ? 1 : 0)
                          << " solver_status="
                          << (m.first_failed_solver_status < 0
                                  ? "none"
                                  : solverStatusName(static_cast<physics_sim::SolverStatus>(
                                        m.first_failed_solver_status)))
                          << " failure_reason="
                          << (m.first_failed_failure_reason < 0
                                  ? "none"
                                  : solverFailureReasonName(
                                        static_cast<physics_sim::SolverFailureReason>(
                                            m.first_failed_failure_reason)))
                          << " speed_limit_frame="
                          << speedLimitFrameName(static_cast<std::uint8_t>(
                                 std::max(0, m.first_failed_speed_limit_frame)))
                          << " speed_limit_support="
                          << speedLimitSupportName(static_cast<std::uint8_t>(
                                 std::max(0, m.first_failed_speed_limit_support)))
                          << " chassis_w=" << formatDouble(m.first_failed_chassis_w)
                          << " max_link_w=" << formatDouble(m.first_failed_max_link_w)
                          << " retry_count=" << m.first_failed_retry_count
                          << " held_state_count=" << m.first_failed_held_state_count
                          << " solver_held_steps=" << m.solver_held_steps
                          << " ncp_holds=" << m.solver_held_solver_not_converged_steps
                          << " speed_limit_steps=" << m.solver_speed_limit_steps
                          << " peak_impulse=" << formatDouble(m.peak_solver_normal_impulse)
                          << " max_pen=" << formatDouble(m.max_solver_contact_penetration)
                          << " p99_proj=" << formatDouble(m.p99_solver_compliant_projected_residual)
                          << '\n';
            }
            if (emit_metrics_json) {
                std::cout << "{\"suite\":\"locomotion_regression\",\"name\":\"" << jsonEscape(spec.name) << "\",\"passed\":"
                          << (result.passed ? "true" : "false")
                          << ",\"perturbation_seed\":";
                if (perturbation_seed.has_value()) {
                    std::cout << *perturbation_seed;
                } else {
                    std::cout << "null";
                }
                std::cout
                          << ",\"solver_mode\":" << result.solver_mode
                          << ",\"compliant_experiment_override\":"
                          << (result.compliant_experiment_override ? "true" : "false")
                          << ",\"prefault_path_length_m\":"
                          << formatDouble(pathBeforeFirstFaultM(result.samples, result.metrics.sample_period_s))
                          << ",\"limits_applied\":"
                          << locomotionRegressionLimitsAppliedJson(spec.name, result.metrics) << ",\"metrics\":"
                          << metricsToJson(result.metrics) << "}\n";
            }
            if (!result.passed) {
                std::cerr << spec.name << ": " << result.failure_reason << '\n';
                std::cerr << spec.name << " metrics: first_fault=" << faultName(result.metrics.first_fault)
                          << " first_fault_step=" << result.metrics.first_fault_step
                          << " max_body_rate_radps=" << formatDouble(result.metrics.max_body_rate_radps)
                          << " max_abs_roll_rad=" << formatDouble(result.metrics.max_abs_roll_rad)
                          << " max_abs_pitch_rad=" << formatDouble(result.metrics.max_abs_pitch_rad) << '\n';
            }
            results.push_back(std::move(result));
        } catch (const std::exception& ex) {
            std::cerr << spec.name << ": exception: " << ex.what() << '\n';
            all_passed = false;
        }
    }

    writeBundleIndex(artifact_root, results);

    if (!all_passed) {
        std::cerr << "locomotion regression artifacts: " << artifact_root << '\n';
        std::cerr << "To replay one case in the visualiser:\n";
        std::cerr << "  python3 scripts/replay_locomotion_bundle.py --geometry "
                  << (artifact_root / "CASE/geometry.json") << " --replay "
                  << (artifact_root / "CASE/replay.ndjson") << " --udp-port 9870\n";
        return EXIT_FAILURE;
    }

    std::cout << "locomotion regression artifacts: " << artifact_root << '\n';
    return EXIT_SUCCESS;
#endif
}
