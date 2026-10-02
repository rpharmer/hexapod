#include "async_observe_only_bridge.hpp"
#include "estimator.hpp"
#include "protocol_codec.hpp"
#include "robot_runtime.hpp"
#include "sim_hardware_bridge.hpp"

#include <array>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

bool expect(bool condition, const std::string& message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        return false;
    }
    return true;
}

class ScriptedEstimator final : public IEstimator {
public:
    void enqueue(const RobotState& sample) {
        queue_.push_back(sample);
    }

    RobotState update(const RobotState& raw) override {
        if (!queue_.empty()) {
            last_ = queue_.front();
            queue_.erase(queue_.begin());
            return last_;
        }

        if (last_.timestamp_us.isZero()) {
            last_.sample_id = raw.sample_id;
            last_.timestamp_us = raw.timestamp_us;
            last_.foot_contacts = raw.foot_contacts;
            for (int leg = 0; leg < kNumLegs; ++leg) {
                for (int joint = 0; joint < kJointsPerLeg; ++joint) {
                    last_.leg_states[leg].joint_state[joint].pos_rad =
                        raw.leg_states[leg].joint_state[joint].pos_rad;
                }
            }
        }
        return last_;
    }

private:
    std::vector<RobotState> queue_{};
    RobotState last_{};
};

class CountingEstimator final : public IEstimator {
public:
    RobotState update(const RobotState& raw) override {
        ++updates;
        return raw;
    }
    int updates{0};
};

class FakeReadOnlyAsyncBridge final : public IHardwareBridge {
public:
    bool init() override { return true; }
    bool read(RobotState&) override { ++sync_reads; return false; }
    bool write(const JointTargets&) override { ++writes; return false; }
    bool isReadOnlyAsyncStateSource() const override { return true; }
    AsyncStatePollResult pollReadOnlyAsyncState() override {
        if (pending.empty()) return {};
        const auto result = pending.front();
        pending.erase(pending.begin());
        return result;
    }
    void enqueue(const RobotState& state, TimePointUs expires_at_us) {
        pending.push_back({AsyncStatePollStatus::NewSample, state, expires_at_us});
    }
    void wait() { pending.push_back({AsyncStatePollStatus::Waiting, {}, {}}); }
    void fault() { pending.push_back({AsyncStatePollStatus::Fault, {}, {}}); }
    std::vector<AsyncStatePollResult> pending{};
    int sync_reads{0};
    int writes{0};
};

class FakeDrivingAsyncBridge final : public IHardwareBridge {
public:
    bool init() override { return true; }
    bool read(RobotState&) override { ++sync_reads; return false; }
    bool write(const JointTargets&) override { ++sync_writes; return false; }
    bool isAsyncDrivingStateSource() const override { return true; }
    AsyncStatePollResult pollAsyncDrivingState() override {
        if (pending.empty()) return {AsyncStatePollStatus::Waiting, {}, {}};
        const auto result = pending.front();
        pending.erase(pending.begin());
        return result;
    }
    bool submitAsyncJointTargets(const JointTargets&) override {
        ++submissions;
        return true;
    }
    void stopAsyncDriving() override { ++stops; }
    void enqueue(const RobotState& state, TimePointUs expiry) {
        pending.push_back({AsyncStatePollStatus::NewSample, state, expiry});
    }
    std::vector<AsyncStatePollResult> pending{};
    int submissions{0};
    int sync_reads{0};
    int sync_writes{0};
    int stops{0};
};

class CountingTelemetryPublisher final : public telemetry::ITelemetryPublisher {
public:
    void publishGeometry(const HexapodGeometry&) override {
        ++geometry_count;
    }

    void publishControlStep(const telemetry::ControlStepTelemetry& telemetry) override {
        ++control_step_count;
        last_control_step = telemetry;
    }

    telemetry::TelemetryPublishCounters counters() const override {
        telemetry::TelemetryPublishCounters value{};
        value.packets_sent = static_cast<uint64_t>(geometry_count + control_step_count);
        return value;
    }

    size_t geometry_count{0};
    size_t control_step_count{0};
    telemetry::ControlStepTelemetry last_control_step{};
};

class CountingReplayLogger final : public replay::IReplayLogger {
public:
    void write(const replay_json::ReplayTelemetryRecord& record) override {
        ++write_count;
        last_sample_id = record.sample_id;
        saw_matrix_lidar = record.estimated_state.has_matrix_lidar;
        saw_terrain = record.terrain_snapshot.has_observations;
    }

    size_t write_count{0};
    uint64_t last_sample_id{0};
    bool saw_matrix_lidar{false};
    bool saw_terrain{false};
};

struct FlagScenario {
    const char* name;
    bool require_timestamp;
    bool require_nonzero_sample_id;
    bool require_monotonic_sample_id;
};

control_config::ControlConfig makeConfigFor(const FlagScenario& scenario) {
    control_config::ControlConfig cfg{};
    cfg.freshness.estimator.max_allowed_age_us = DurationUs{10'000'000};
    cfg.freshness.intent.max_allowed_age_us = DurationUs{10'000'000};

    cfg.freshness.estimator.require_timestamp = scenario.require_timestamp;
    cfg.freshness.estimator.require_nonzero_sample_id = scenario.require_nonzero_sample_id;
    cfg.freshness.estimator.require_monotonic_sample_id = scenario.require_monotonic_sample_id;

    cfg.freshness.intent.require_timestamp = scenario.require_timestamp;
    cfg.freshness.intent.require_nonzero_sample_id = scenario.require_nonzero_sample_id;
    cfg.freshness.intent.require_monotonic_sample_id = scenario.require_monotonic_sample_id;
    return cfg;
}

bool runControlStep(RobotRuntime& runtime) {
    runtime.busStep();
    runtime.estimatorStep();
    runtime.safetyStep();
    runtime.controlStep();
    return true;
}

RobotState makeEstimatorSample(uint64_t sample_id, TimePointUs timestamp_us) {
    RobotState est{};
    est.sample_id = sample_id;
    est.timestamp_us = timestamp_us;
    return est;
}

MotionIntent makeIntentSample(uint64_t sample_id, TimePointUs timestamp_us) {
    MotionIntent intent{};
    intent.requested_mode = RobotMode::WALK;
    intent.sample_id = sample_id;
    intent.timestamp_us = timestamp_us;
    return intent;
}

bool runEstimatorInvalidCase(const FlagScenario& scenario,
                             const RobotState& invalid_estimator,
                             const std::string& reason_label) {
    auto bridge = std::make_unique<SimHardwareBridge>();
    auto estimator = std::make_unique<ScriptedEstimator>();
    auto* scripted = estimator.get();
    RobotRuntime runtime(std::move(bridge), std::move(estimator), nullptr, makeConfigFor(scenario));

    if (!expect(runtime.init(), std::string{"init should succeed (estimator "} + scenario.name + ")")) {
        return false;
    }

    scripted->enqueue(makeEstimatorSample(100, now_us()));
    runtime.setMotionIntent(makeIntentSample(100, now_us()));
    runControlStep(runtime);

    const ControlStatus baseline = runtime.getStatus();
    if (!expect(baseline.active_mode == RobotMode::WALK,
                std::string{"baseline should allow WALK (estimator "} + scenario.name + ")")) {
        return false;
    }

    scripted->enqueue(invalid_estimator);
    runtime.setMotionIntent(makeIntentSample(101, now_us()));
    runControlStep(runtime);

    const ControlStatus rejected = runtime.getStatus();
    return expect(rejected.active_mode == RobotMode::SAFE_IDLE,
                  std::string{"invalid estimator should force SAFE_IDLE for "} + reason_label) &&
           expect(rejected.active_fault == FaultCode::ESTIMATOR_INVALID,
                  std::string{"invalid estimator should report ESTIMATOR_INVALID for "} + reason_label);
}

bool runIntentInvalidCase(const FlagScenario& scenario,
                          const MotionIntent& baseline_intent,
                          const MotionIntent& invalid_intent,
                          const std::string& reason_label) {
    auto bridge = std::make_unique<SimHardwareBridge>();
    auto estimator = std::make_unique<ScriptedEstimator>();
    auto* scripted = estimator.get();
    RobotRuntime runtime(std::move(bridge), std::move(estimator), nullptr, makeConfigFor(scenario));

    if (!expect(runtime.init(), std::string{"init should succeed (intent "} + scenario.name + ")")) {
        return false;
    }

    scripted->enqueue(makeEstimatorSample(200, now_us()));
    runtime.setMotionIntentForTest(baseline_intent);
    runControlStep(runtime);

    const ControlStatus baseline = runtime.getStatus();
    if (!expect(baseline.active_mode == RobotMode::WALK,
                std::string{"baseline should allow WALK (intent "} + scenario.name + ")")) {
        return false;
    }

    scripted->enqueue(makeEstimatorSample(201, now_us()));
    runtime.setMotionIntentForTest(invalid_intent);
    runControlStep(runtime);

    const ControlStatus rejected = runtime.getStatus();
    return expect(rejected.active_mode == RobotMode::SAFE_IDLE,
                  std::string{"invalid intent should force SAFE_IDLE for "} + reason_label) &&
           expect(rejected.active_fault == FaultCode::COMMAND_TIMEOUT,
                  std::string{"invalid intent should report COMMAND_TIMEOUT for "} + reason_label);
}

bool runTelemetryCadenceSuccessCase() {
    auto bridge = std::make_unique<SimHardwareBridge>();
    auto estimator = std::make_unique<ScriptedEstimator>();
    auto* scripted = estimator.get();
    auto telemetry = std::make_unique<CountingTelemetryPublisher>();
    auto* telemetry_raw = telemetry.get();

    control_config::ControlConfig cfg{};
    cfg.telemetry.enabled = true;
    cfg.telemetry.publish_period = std::chrono::milliseconds{200};
    cfg.telemetry.geometry_refresh_period = std::chrono::milliseconds{500};
    cfg.freshness.estimator.max_allowed_age_us = DurationUs{10'000'000};
    cfg.freshness.intent.max_allowed_age_us = DurationUs{10'000'000};
    RobotRuntime runtime(std::move(bridge), std::move(estimator), nullptr, cfg, std::move(telemetry));

    if (!expect(runtime.init(), "init should succeed (telemetry success cadence)")) {
        return false;
    }

    runtime.startTelemetry();
    if (!expect(telemetry_raw->geometry_count == 1, "startTelemetry should publish geometry once")) {
        return false;
    }

    scripted->enqueue(makeEstimatorSample(500, now_us()));
    runtime.setMotionIntent(makeIntentSample(500, now_us()));
    runControlStep(runtime);

    if (!expect(telemetry_raw->control_step_count == 1,
                "first successful control step should publish telemetry") ||
        !expect(telemetry_raw->last_control_step.epoch.control_seq_id == 1,
                "telemetry should expose the control snapshot sequence") ||
        !expect(telemetry_raw->last_control_step.epoch.est_seq_id == 500,
                "telemetry should expose the estimator sample used by the control step") ||
        !expect(telemetry_raw->last_control_step.epoch.intent_seq_id == 500,
                "telemetry should expose the intent sample used by the control step") ||
        !expect(telemetry_raw->last_control_step.estimated_state.sample_id == 500,
                "telemetry estimated state should come from the control snapshot")) {
        return false;
    }

    scripted->enqueue(makeEstimatorSample(501, now_us()));
    runtime.setMotionIntent(makeIntentSample(501, now_us()));
    runControlStep(runtime);

    return expect(telemetry_raw->control_step_count == 1,
                  "second successful control step inside publish period should not publish telemetry") &&
           expect(telemetry_raw->geometry_count == 1,
                  "geometry should not refresh before geometry refresh period elapses");
}

bool runTelemetryCadenceRejectCase() {
    auto bridge = std::make_unique<SimHardwareBridge>();
    auto estimator = std::make_unique<ScriptedEstimator>();
    auto* scripted = estimator.get();
    auto telemetry = std::make_unique<CountingTelemetryPublisher>();
    auto* telemetry_raw = telemetry.get();

    control_config::ControlConfig cfg{};
    cfg.telemetry.enabled = true;
    cfg.telemetry.publish_period = std::chrono::milliseconds{200};
    cfg.telemetry.geometry_refresh_period = std::chrono::milliseconds{500};
    cfg.freshness.estimator.max_allowed_age_us = DurationUs{10'000'000};
    cfg.freshness.intent.max_allowed_age_us = DurationUs{10'000'000};
    cfg.freshness.intent.require_timestamp = true;
    RobotRuntime runtime(std::move(bridge), std::move(estimator), nullptr, cfg, std::move(telemetry));

    if (!expect(runtime.init(), "init should succeed (telemetry reject cadence)")) {
        return false;
    }

    runtime.startTelemetry();
    if (!expect(telemetry_raw->geometry_count == 1, "startTelemetry should publish geometry once")) {
        return false;
    }

    scripted->enqueue(makeEstimatorSample(600, now_us()));
    runtime.setMotionIntentForTest(makeIntentSample(600, TimePointUs{}));
    runControlStep(runtime);

    if (!expect(telemetry_raw->control_step_count == 1,
                "first rejected control step should publish telemetry") ||
        !expect(telemetry_raw->last_control_step.epoch.control_seq_id == 1,
                "rejected telemetry should expose the control snapshot sequence") ||
        !expect(telemetry_raw->last_control_step.epoch.est_seq_id == 600,
                "rejected telemetry should expose the estimator sample used by the control step") ||
        !expect(telemetry_raw->last_control_step.epoch.intent_seq_id == 600,
                "rejected telemetry should expose the intent sample used by the freshness gate") ||
        !expect(!telemetry_raw->last_control_step.epoch.intent_valid,
                "rejected telemetry should expose intent freshness failure")) {
        return false;
    }

    scripted->enqueue(makeEstimatorSample(601, now_us()));
    runtime.setMotionIntentForTest(makeIntentSample(601, TimePointUs{}));
    runControlStep(runtime);

    return expect(telemetry_raw->control_step_count == 1,
                  "second rejected control step inside publish period should not publish telemetry") &&
           expect(telemetry_raw->geometry_count == 1,
                  "rejected control steps should keep geometry refresh cadence");
}

bool runReplayLoggingCase() {
    auto bridge = std::make_unique<SimHardwareBridge>();
    auto estimator = std::make_unique<ScriptedEstimator>();
    auto* scripted = estimator.get();
    auto replay_logger = std::make_unique<CountingReplayLogger>();
    auto* replay_raw = replay_logger.get();

    control_config::ControlConfig cfg{};
    cfg.freshness.estimator.max_allowed_age_us = DurationUs{10'000'000};
    cfg.freshness.intent.max_allowed_age_us = DurationUs{10'000'000};
    RobotRuntime runtime(std::move(bridge),
                         std::move(estimator),
                         nullptr,
                         cfg,
                         telemetry::makeNoopTelemetryPublisher(),
                         std::move(replay_logger));

    if (!expect(runtime.init(), "init should succeed (replay logging case)")) {
        return false;
    }

    scripted->enqueue(makeEstimatorSample(700, now_us()));
    runtime.setMotionIntent(makeIntentSample(700, now_us()));
    runControlStep(runtime);

    return expect(replay_raw->write_count == 1,
                  "control step should emit one replay record") &&
           expect(replay_raw->last_sample_id == 700,
                  "replay record should preserve the current sample id") &&
           expect(replay_raw->saw_matrix_lidar == false,
                  "replay record should reflect the estimator's lidar availability") &&
           expect(replay_raw->saw_terrain == false,
                  "replay record should still serialize an empty terrain snapshot");
}

bool runReadOnlyAsyncCadenceCase() {
    auto bridge = std::make_unique<FakeReadOnlyAsyncBridge>();
    auto* source = bridge.get();
    auto estimator = std::make_unique<CountingEstimator>();
    auto* counting = estimator.get();
    RobotRuntime runtime(std::move(bridge), std::move(estimator), nullptr);
    if (!expect(runtime.init(), "async observe-only init should succeed") ||
        !expect(!runtime.estimatedSnapshot().bus_ok,
                "async startup must not invent a healthy observation")) return false;

    source->wait();
    runtime.busStep();
    runtime.estimatorStep();
    if (!expect(counting->updates == 0 && !runtime.rawSnapshot().bus_ok,
                "waiting before the first sample is not a measurement")) return false;

    RobotState sample{};
    sample.bus_ok = true;
    sample.valid = true;
    sample.has_valid_flag = true;
    sample.sample_id = 42;
    sample.timestamp_us = TimePointUs{now_us().value - 10'000};
    source->enqueue(sample, TimePointUs{now_us().value + 100'000});
    runtime.busStep();
    runtime.estimatorStep();
    if (!expect(counting->updates == 1 && runtime.estimatedSnapshot().sample_id == 42 &&
                runtime.estimatedSnapshot().timestamp_us.value == sample.timestamp_us.value,
                "async sample id and acquisition age must survive estimator handoff")) return false;

    for (int i = 0; i < 12; ++i) {
        source->wait();
        runtime.busStep();
        runtime.estimatorStep();
    }
    std::this_thread::sleep_for(std::chrono::milliseconds{25});
    source->wait();
    runtime.busStep();
    runtime.estimatorStep();
    if (!expect(counting->updates == 1 && runtime.rawSnapshot().bus_ok,
                "a 20 ms state interval must neither re-estimate nor report a bus failure")) return false;

    source->enqueue(sample, TimePointUs{now_us().value + 100'000});
    runtime.busStep();
    runtime.estimatorStep();
    if (!expect(counting->updates == 1 && !runtime.rawSnapshot().bus_ok,
                "duplicate sample id must fail closed")) return false;

    sample.sample_id = 43;
    sample.timestamp_us = now_us();
    source->enqueue(sample, TimePointUs{now_us().value + 20'000});
    runtime.busStep();
    runtime.estimatorStep();
    if (!expect(counting->updates == 2 && runtime.rawSnapshot().bus_ok,
                "newer sample may recover after a rejected duplicate")) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds{25});
    source->wait();
    runtime.busStep();
    runtime.estimatorStep();
    if (!expect(!runtime.rawSnapshot().bus_ok && counting->updates == 2,
                "expired lease must mark bus unhealthy without re-estimation")) return false;

    sample.sample_id = 44;
    sample.timestamp_us = now_us();
    source->enqueue(sample, TimePointUs{now_us().value + 100'000});
    runtime.busStep();
    runtime.estimatorStep();
    source->fault();
    runtime.busStep();
    if (!expect(!runtime.rawSnapshot().bus_ok, "source fault must invalidate the cached sample")) return false;

    sample.sample_id = 45;
    sample.timestamp_us = TimePointUs{now_us().value - 290'000};
    source->enqueue(sample, TimePointUs{now_us().value + 100'000});
    runtime.busStep();
    if (!expect(runtime.rawSnapshot().bus_ok, "valid but old sample should initially be accepted"))
        return false;
    std::this_thread::sleep_for(std::chrono::milliseconds{20});
    source->wait();
    runtime.busStep();
    if (!expect(!runtime.rawSnapshot().bus_ok,
                "estimator age limit must fault before a longer wire lease ends")) return false;

    runtime.setMotionIntent(makeIntentSample(90, now_us()));
    runtime.safetyStep();
    runtime.controlStep();
    return expect(runtime.effectiveMotionIntentSnapshot().requested_mode == RobotMode::SAFE_IDLE,
                  "observe-only source must suppress motion requests") &&
           expect(source->sync_reads == 0 && source->writes == 0,
                  "observe-only source must never use synchronous reads or writes");
}

bool runDrivingAsyncControlGenerationCase() {
    SimHardwareBridge seed;
    if (!seed.init()) return false;
    RobotState sample{};
    if (!seed.read(sample)) return false;
    sample.sample_id = 1;
    sample.timestamp_us = now_us();

    auto bridge = std::make_unique<FakeDrivingAsyncBridge>();
    auto* source = bridge.get();
    auto estimator = std::make_unique<CountingEstimator>();
    RobotRuntime runtime(std::move(bridge), std::move(estimator), nullptr);
    if (!expect(runtime.init(), "async driving runtime initializes")) return false;
    runtime.busStep();
    if (!expect(source->submissions == 0,
                "async driving must not send default zero targets before state/control")) return false;
    source->enqueue(sample, TimePointUs{now_us().value + 100'000});
    runtime.busStep();
    if (!expect(source->submissions == 0,
                "first state alone cannot arm default targets")) return false;
    runtime.estimatorStep();
    runtime.setMotionIntent(makeIntentSample(1, now_us()));
    runtime.safetyStep();
    runtime.controlStep();
    runtime.busStep();
    const int after_control = source->submissions;
    for (int i = 0; i < 5; ++i) runtime.busStep();
    if (!expect(after_control == 1,
                "one fresh control generation submits one async target") ||
        !expect(source->submissions == 1,
                "bus polling must not replay a stalled control target") ||
        !expect(source->sync_reads == 0 && source->sync_writes == 0,
                "async driving never uses blocking synchronous bridge methods")) return false;
    source->pending.push_back({AsyncStatePollStatus::Fault, {}, {}});
    runtime.busStep();
    return expect(source->stops >= 1 && !runtime.rawSnapshot().bus_ok,
                  "async source fault stops queued driving and invalidates bus");
}

bool runDrivingAsyncStartupSafetyCase() {
    auto bridge = std::make_unique<FakeDrivingAsyncBridge>();
    auto* source = bridge.get();
    RobotRuntime runtime(std::move(bridge), std::make_unique<CountingEstimator>(), nullptr);
    if (!expect(runtime.init(), "async startup runtime initializes")) return false;
    runtime.safetyStep();
    if (!expect(runtime.getSafetyState().active_fault == FaultCode::NONE &&
                runtime.getSafetyState().inhibit_motion,
                "before first sample, startup stays inhibited without a false bus latch")) return false;
    source->pending.push_back({AsyncStatePollStatus::Fault, {}, {}});
    runtime.busStep();
    runtime.safetyStep();
    if (!expect(runtime.getSafetyState().active_fault == FaultCode::BUS_TIMEOUT &&
                runtime.getSafetyState().torque_cut,
                "actual async transport fault immediately latches BUS_TIMEOUT")) return false;
    runtime.busStep();
    if (!expect(source->stops >= 1,
                "first-sample transport fault releases the async Pi session")) return false;

    auto silent_bridge = std::make_unique<FakeDrivingAsyncBridge>();
    auto* silent_source = silent_bridge.get();
    RobotRuntime silent(std::move(silent_bridge), std::make_unique<CountingEstimator>(), nullptr);
    if (!expect(silent.init(), "silent async startup initializes")) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(1050));
    silent.safetyStep();
    if (!expect(silent.getSafetyState().active_fault == FaultCode::BUS_TIMEOUT &&
                silent.getSafetyState().torque_cut,
                "missing first sample latches BUS_TIMEOUT after one-second deadline")) return false;
    silent.busStep();
    return expect(silent_source->stops >= 1,
                  "first-sample timeout releases the async Pi session");
}

bool runAsyncSampleDecodeCase() {
    protocol::FullHardwareState payload{};
    payload.joint_positions_rad[0] = 0.42f;
    payload.foot_contacts[1] = 1;
    payload.voltage = 5.0f;
    hexapod_bridge::async_link::StateSample sample{};
    sample.message.kind = hexapod_bridge::async_link::Kind::State;
    sample.message.epoch = 1;
    sample.message.sequence = 77;
    sample.message.created_unix_us = 1;
    sample.message.valid_for_us = 100'000;
    sample.message.payload = protocol::encode_full_hardware_state(payload);
    sample.received_monotonic_us = 1'000'000;
    sample.expires_monotonic_us = 1'080'000;

    const auto decoded = AsyncObserveOnlyBridge::decodeSample(sample);
    if (!expect(decoded.status == AsyncStatePollStatus::NewSample &&
                decoded.state.sample_id == 77 &&
                decoded.state.timestamp_us.value == 980'000 &&
                decoded.expires_at_us.value == 1'080'000 &&
                decoded.state.joint_state_quality[0].source == JointStateSource::CommandEcho &&
                decoded.state.joint_state_quality[0].age_us == 20'000 &&
                decoded.state.foot_contacts[1],
                "wire state must retain conservative acquisition age and command-echo label"))
        return false;

    sample.message.payload.pop_back();
    if (!expect(AsyncObserveOnlyBridge::decodeSample(sample).status ==
                    AsyncStatePollStatus::Fault,
                "malformed wire payload must fail closed")) return false;
    sample.message.payload = protocol::encode_full_hardware_state(payload);
    sample.expires_monotonic_us = 1'100'001;
    return expect(AsyncObserveOnlyBridge::decodeSample(sample).status ==
                      AsyncStatePollStatus::Fault,
                  "a lease longer than the wire validity must fail closed");
}

} // namespace

int main() {
    const std::array<FlagScenario, 3> scenarios{{
        {"require_timestamp", true, false, false},
        {"require_nonzero_sample_id", false, true, false},
        {"require_monotonic_sample_id", false, false, true},
    }};

    for (const FlagScenario& scenario : scenarios) {
        if (scenario.require_timestamp) {
            if (!runEstimatorInvalidCase(
                    scenario,
                    makeEstimatorSample(101, TimePointUs{}),
                    "zero estimator timestamp")) {
                return EXIT_FAILURE;
            }

            if (!runIntentInvalidCase(
                    scenario,
                    makeIntentSample(100, now_us()),
                    makeIntentSample(101, TimePointUs{}),
                    "zero intent timestamp")) {
                return EXIT_FAILURE;
            }
        }

        if (scenario.require_nonzero_sample_id) {
            if (!runEstimatorInvalidCase(
                    scenario,
                    makeEstimatorSample(0, now_us()),
                    "zero estimator sample_id")) {
                return EXIT_FAILURE;
            }

            if (!runIntentInvalidCase(
                    scenario,
                    makeIntentSample(100, now_us()),
                    makeIntentSample(0, now_us()),
                    "zero intent sample_id")) {
                return EXIT_FAILURE;
            }
        }

        if (scenario.require_monotonic_sample_id) {
            if (!runEstimatorInvalidCase(
                    scenario,
                    makeEstimatorSample(99, now_us()),
                    "decreasing estimator sample_id")) {
                return EXIT_FAILURE;
            }

            if (!runIntentInvalidCase(
                    scenario,
                    makeIntentSample(100, now_us()),
                    makeIntentSample(99, now_us()),
                    "decreasing intent sample_id")) {
                return EXIT_FAILURE;
            }
        }
    }

    if (!runTelemetryCadenceSuccessCase()) {
        return EXIT_FAILURE;
    }

    if (!runTelemetryCadenceRejectCase()) {
        return EXIT_FAILURE;
    }

    if (!runReplayLoggingCase()) {
        return EXIT_FAILURE;
    }

    if (!runReadOnlyAsyncCadenceCase()) {
        return EXIT_FAILURE;
    }
    if (!runDrivingAsyncControlGenerationCase()) {
        return EXIT_FAILURE;
    }
    if (!runDrivingAsyncStartupSafetyCase()) {
        return EXIT_FAILURE;
    }
    if (!runAsyncSampleDecodeCase()) {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
