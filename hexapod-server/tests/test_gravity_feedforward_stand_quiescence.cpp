/**
 * Stand quiescence: compare metrics with gravity feedforward off vs on.
 * Linux + HEXAPOD_PHYSICS_SIM_EXE (or argv --sim); otherwise skip exit 0.
 *
 * Metrics (raw sim bridge state after each bus read):
 * - max_abs_body_world_z_m — drift of chassis world Z vs reference (sim maps body_position into server frame).
 * - rms_joint_vel_radps — RMS joint velocity over stance legs (femur/tibia/coxa).
 * - rms_femur_tibia_tracking_rad — RMS |cmd−meas| on femur/tibia for stance legs (cmd from last bus write).
 *
 * Optional env (harness / sweeps):
 * - HEXAPOD_FF_SCALE_FEMUR, HEXAPOD_FF_SCALE_TIBIA (default tuned 0.30)
 * - HEXAPOD_FF_STIFFNESS_GAIN_SCALE (default 0.62)
 * - HEXAPOD_FF_DELTA_LPF_TAU_S (default 0.08)
 * - HEXAPOD_FF_USE_CODE_DEFAULTS — if set, use struct defaults (1,1,1,0 LPF) instead of harness tuning
 * - HEXAPOD_FF_CSV — print one CSV summary line to stderr
 */

#include "control_config.hpp"
#include "kinematics/math_types.hpp"
#include "motion_intent_utils.hpp"
#include "physics_sim_estimator.hpp"
#include "physics_sim_test_argv.hpp"
#include "physics_sim_test_utils.hpp"
#include "physics_sim_bridge.hpp"
#include "robot_runtime.hpp"
#include "scenario_driver.hpp"
#include "telemetry_json.hpp"
#include "test_limits_manifest.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <limits>
#include <optional>
#include <string>
#include <thread>

#if defined(__linux__)
#include <csignal>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace {

bool expect(bool condition, const std::string& message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
    }
    return condition;
}

struct MeasureWindow {
    bool active{false};
    double sum_sq_femur_tibia_tracking{0.0};
    int n_femur_tibia_tracking{0};
    bool dump_pending{false};
};

PhysicsSimSolverSettings standSolverSettings(int iterations) {
    auto settings = physics_sim_test_utils::productionProximalSolverSettings();
    settings.iterations = iterations;
    return settings;
}

class StandQuiescenceBridge final : public IHardwareBridge {
public:
    StandQuiescenceBridge(std::string host,
                          int port,
                          int bus_loop_period_us,
                          int physics_solver_iterations,
                          MeasureWindow* measure)
        : inner_(std::move(host), port, bus_loop_period_us,
                 standSolverSettings(physics_solver_iterations), nullptr),
          measure_(measure) {}

    bool init() override { return inner_.init(); }

    bool read(RobotState& out) override {
        const bool ok = inner_.read(out);
        if (ok) {
            last_state_ = out;
            if (measure_ != nullptr && measure_->active && have_last_cmd_) {
                for (int leg = 0; leg < kNumLegs; ++leg) {
                    if (!out.foot_contacts[static_cast<std::size_t>(leg)]) {
                        continue;
                    }
                    // Compare in the production proximal plant. The old PGS
                    // constructor produced a collapsed 0.033 m stand and a
                    // spurious ~1.5 rad command/measurement offset here.
                    for (const int j : {FEMUR, TIBIA}) {
                        const double cmd =
                            last_cmd_.leg_states[static_cast<std::size_t>(leg)]
                                .joint_state[static_cast<std::size_t>(j)]
                                .pos_rad.value;
                        const double meas =
                            out.leg_states[static_cast<std::size_t>(leg)]
                                .joint_state[static_cast<std::size_t>(j)]
                                .pos_rad.value;
                        const double e = std::abs(shortestAngleDeltaRad(cmd, meas));
                        measure_->sum_sq_femur_tibia_tracking += e * e;
                        ++measure_->n_femur_tibia_tracking;
                        if (measure_->dump_pending && leg == 0) {
                            std::cerr << "[ff-track] leg=" << leg << " joint=" << j
                                      << " cmd=" << cmd << " meas=" << meas << " err=" << e << '\n';
                            if (j == TIBIA) {
                                measure_->dump_pending = false;
                            }
                        }
                    }
                }
            }
        }
        return ok;
    }

    bool write(const JointTargets& in) override {
        last_cmd_ = in;
        have_last_cmd_ = true;
        return inner_.write(in);
    }

    std::optional<BridgeCommandResultMetadata> last_bridge_result() const override {
        return inner_.last_bridge_result();
    }

    const std::optional<RobotState>& last_state() const { return last_state_; }

private:
    PhysicsSimBridge inner_;
    std::optional<RobotState> last_state_{};
    JointTargets last_cmd_{};
    bool have_last_cmd_{false};
    MeasureWindow* measure_{nullptr};
};

void runControlLoopStep(RobotRuntime& runtime, const ScenarioMotionIntent& motion) {
    runtime.setMotionIntent(makeMotionIntent(motion));
    runtime.busStep();
    runtime.estimatorStep();
    runtime.safetyStep();
    runtime.controlStep();
}

struct StandMetrics {
    double max_abs_body_world_z_m{0.0};
    double min_body_world_z_m{std::numeric_limits<double>::infinity()};
    double max_body_world_z_m{-std::numeric_limits<double>::infinity()};
    double rms_joint_vel_radps{0.0};
    double rms_femur_tibia_tracking_rad{0.0};
    int measured_steps{0};
    int min_support_contacts{kNumLegs};
};

double envDouble(const char* key, double fallback) {
    const char* s = std::getenv(key);
    if (s == nullptr || s[0] == '\0') {
        return fallback;
    }
    char* end = nullptr;
    const double v = std::strtod(s, &end);
    if (end == s) {
        return fallback;
    }
    return v;
}

bool envFlag(const char* key) {
    const char* s = std::getenv(key);
    return s != nullptr && s[0] != '\0' && std::strcmp(s, "0") != 0;
}

void applyHarnessFfTuning(control_config::GravityFeedforwardConfig& g) {
    if (envFlag("HEXAPOD_FF_USE_CODE_DEFAULTS")) {
        return;
    }
    g.scale_coxa = 0.0;
    g.scale_femur = envDouble("HEXAPOD_FF_SCALE_FEMUR", 0.30);
    g.scale_tibia = envDouble("HEXAPOD_FF_SCALE_TIBIA", 0.30);
    g.stiffness_gain_scale = envDouble("HEXAPOD_FF_STIFFNESS_GAIN_SCALE", 0.62);
    g.delta_lpf_tau_s = envDouble("HEXAPOD_FF_DELTA_LPF_TAU_S", 0.08);
}

StandMetrics measureStandQuiescence(const std::string& sim_exe,
                                    bool gravity_ff_enabled,
                                    int port,
                                    const physics_sim_test_utils::HarnessSettings& harness) {
    StandMetrics out{};
#if !defined(__linux__)
    (void)sim_exe;
    (void)gravity_ff_enabled;
    (void)port;
    (void)harness;
    return out;
#else
    pid_t pid = ::fork();
    if (pid < 0) {
        return out;
    }
    if (pid == 0) {
        physics_sim_test_utils::quietChildProcessStdIo();
        const std::string port_str = std::to_string(port);
        ::execl(sim_exe.c_str(), sim_exe.c_str(), "--serve", "--serve-port", port_str.c_str(), nullptr);
        std::perror("execl");
        _exit(127);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds{250});

    MeasureWindow measure{};
    auto bridge = std::make_unique<StandQuiescenceBridge>(
        "127.0.0.1", port, harness.bus_loop_period_us, harness.physics_solver_iterations, &measure);
    StandQuiescenceBridge* bridge_ptr = bridge.get();

    control_config::ControlConfig cfg = harness.control_cfg;
    cfg.freshness.estimator.max_allowed_age_us = DurationUs{10'000'000};
    cfg.freshness.intent.max_allowed_age_us = DurationUs{10'000'000};
    cfg.gravity_feedforward.enabled = gravity_ff_enabled;
    cfg.gravity_feedforward.include_foot_reaction = true;
    cfg.gravity_feedforward.include_self_weight = false;
    if (gravity_ff_enabled) {
        applyHarnessFfTuning(cfg.gravity_feedforward);
    }

    RobotRuntime runtime(std::move(bridge), std::make_unique<PhysicsSimEstimator>(), nullptr, cfg,
                         telemetry::makeNoopTelemetryPublisher());
    if (!runtime.init()) {
        ::kill(pid, SIGTERM);
        ::waitpid(pid, nullptr, 0);
        return out;
    }

    const ScenarioMotionIntent stand{true, RobotMode::STAND, GaitType::TRIPOD, 0.14, 0.0, 0.0, 0.0};
    const int warm =
        static_cast<int>(physics_sim_test_utils::scaledLegacyStepCount(240, harness.bus_loop_period_us));
    const int measure_steps =
        static_cast<int>(physics_sim_test_utils::scaledLegacyStepCount(800, harness.bus_loop_period_us));

    for (int i = 0; i < warm; ++i) {
        runControlLoopStep(runtime, stand);
    }

    double ref_z = 0.0;
    if (bridge_ptr->last_state().has_value() && bridge_ptr->last_state()->has_body_twist_state) {
        ref_z = bridge_ptr->last_state()->body_twist_state.body_trans_m.z;
    }

    measure.active = true;
    measure.dump_pending = envFlag("HEXAPOD_FF_TRACK_DUMP");
    double sum_sq_vel = 0.0;
    int n_vel = 0;
    for (int i = 0; i < measure_steps; ++i) {
        runControlLoopStep(runtime, stand);
        if (!bridge_ptr->last_state().has_value()) {
            continue;
        }
        const RobotState& st = *bridge_ptr->last_state();
        ++out.measured_steps;
        if (st.has_body_twist_state) {
            const double z = st.body_twist_state.body_trans_m.z;
            out.max_abs_body_world_z_m = std::max(out.max_abs_body_world_z_m, std::abs(z - ref_z));
            out.min_body_world_z_m = std::min(out.min_body_world_z_m, z);
            out.max_body_world_z_m = std::max(out.max_body_world_z_m, z);
        }
        int support_contacts = 0;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (!st.foot_contacts[static_cast<std::size_t>(leg)]) {
                continue;
            }
            ++support_contacts;
            for (int j = 0; j < kJointsPerLeg; ++j) {
                const double v = st.leg_states[static_cast<std::size_t>(leg)].joint_state[static_cast<std::size_t>(j)]
                                     .vel_radps.value;
                sum_sq_vel += v * v;
                ++n_vel;
            }
        }
        out.min_support_contacts = std::min(out.min_support_contacts, support_contacts);
    }
    measure.active = false;
    if (n_vel > 0) {
        out.rms_joint_vel_radps = std::sqrt(sum_sq_vel / static_cast<double>(n_vel));
    }
    if (measure.n_femur_tibia_tracking > 0) {
        out.rms_femur_tibia_tracking_rad =
            std::sqrt(measure.sum_sq_femur_tibia_tracking / static_cast<double>(measure.n_femur_tibia_tracking));
    }

    ::kill(pid, SIGTERM);
    ::waitpid(pid, nullptr, 0);
    return out;
#endif
}

} // namespace

int main(int argc, char** argv) {
#if !defined(__linux__)
    std::cout << "skip test_gravity_feedforward_stand_quiescence (Linux-only)\n";
    return 0;
#else
    bool emit_metrics_json = false;
    const char* sim_exe_c = nullptr;
    physics_sim_test_argv::parse(argc, argv, emit_metrics_json, sim_exe_c);
    std::string manifest_err;
    if (!test_limits::init(argc, argv, manifest_err)) {
        std::cerr << manifest_err << '\n';
        return 2;
    }
    if (sim_exe_c == nullptr || sim_exe_c[0] == '\0') {
        sim_exe_c = std::getenv("HEXAPOD_PHYSICS_SIM_EXE");
    }
    if (sim_exe_c == nullptr || sim_exe_c[0] == '\0') {
        std::cout << "skip test_gravity_feedforward_stand_quiescence (pass sim path or HEXAPOD_PHYSICS_SIM_EXE)\n";
        return 0;
    }
    const std::string sim_exe{sim_exe_c};

    const auto harness = physics_sim_test_utils::loadHarnessSettings();
    const int port = 28000 + (static_cast<int>(::getpid()) % 3000);

    const StandMetrics off = measureStandQuiescence(sim_exe, false, port, harness);
    const StandMetrics on = measureStandQuiescence(sim_exe, true, port + 17, harness);

    constexpr const char* kSuite = "gravity_feedforward_stand";
    constexpr const char* kCase = "stand_compare";
    const double max_tracking =
        test_limits::getDouble(kSuite, kCase, "", "max_tracking_rms_rad", 0.08);
    const double max_tracking_regression_frac =
        test_limits::getDouble(kSuite, kCase, "", "max_tracking_regression_frac", 0.05);
    const double max_joint_velocity =
        test_limits::getDouble(kSuite, kCase, "", "max_joint_velocity_rms_radps", 0.004);
    const double max_vertical_drift =
        test_limits::getDouble(kSuite, kCase, "", "max_vertical_drift_m", 0.0001);
    const double min_body_height =
        test_limits::getDouble(kSuite, kCase, "", "min_body_height_m", 0.12);

    const auto healthyStand = [&](const StandMetrics& m) {
        return m.measured_steps >= 0.95 * physics_sim_test_utils::scaledLegacyStepCount(
                   800, harness.bus_loop_period_us)
            && m.min_support_contacts >= 3
            && m.min_body_world_z_m >= min_body_height
            && m.rms_femur_tibia_tracking_rad <= max_tracking
            && m.rms_joint_vel_radps <= max_joint_velocity
            && m.max_abs_body_world_z_m <= max_vertical_drift;
    };

    if (envFlag("HEXAPOD_FF_CSV")) {
        std::cerr << "ff,rms_track,rms_vel,max_z_drift,min_body_z,min_contacts,steps\n";
        for (const auto& [enabled, m] : {std::pair{0, off}, std::pair{1, on}}) {
            std::cerr << enabled << ',' << m.rms_femur_tibia_tracking_rad << ',' << m.rms_joint_vel_radps
                      << ',' << m.max_abs_body_world_z_m << ',' << m.min_body_world_z_m << ','
                      << m.min_support_contacts << ',' << m.measured_steps << '\n';
        }
    }

    // A quiet proximal stand has little motion left for feedforward to reduce.
    // Keep the experimental, default-off path bounded; do not claim an
    // improvement when its steady tracking is measurably worse than off.
    if (!expect(healthyStand(off) && healthyStand(on)
                    && on.rms_femur_tibia_tracking_rad
                           <= off.rms_femur_tibia_tracking_rad * (1.0 + max_tracking_regression_frac),
                "both proximal stands must remain quiet, with bounded feedforward tracking regression")) {
        std::cerr << "healthy_off=" << healthyStand(off) << " healthy_on=" << healthyStand(on)
                  << " rms_track_off=" << off.rms_femur_tibia_tracking_rad
                  << " rms_track_on=" << on.rms_femur_tibia_tracking_rad << " max_z_off=" << off.max_abs_body_world_z_m
                  << " max_z_on=" << on.max_abs_body_world_z_m << " vel_off=" << off.rms_joint_vel_radps
                  << " vel_on=" << on.rms_joint_vel_radps << " min_body_z_off=" << off.min_body_world_z_m
                  << " min_body_z_on=" << on.min_body_world_z_m << " contacts_off=" << off.min_support_contacts
                  << " contacts_on=" << on.min_support_contacts << " steps_off=" << off.measured_steps
                  << " steps_on=" << on.measured_steps << '\n';
        return 1;
    }

    (void)emit_metrics_json;
    return 0;
#endif
}
