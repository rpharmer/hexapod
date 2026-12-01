#include "robot_control.hpp"
#include "sonar_observer.hpp"
#include "optical_flow_observer.hpp"
#include "body_imu_observer.hpp"

namespace {

control_config::ControlConfig prepareRuntimeConfig(control_config::ControlConfig config) {
    if(config.telemetry.enabled&&config.telemetry.body_imu.enabled()&&!config.telemetry.body_imu_observer)
        config.telemetry.body_imu_observer=std::make_shared<BodyImuObserver>(config.telemetry.body_imu);
    if (config.telemetry.enabled && config.telemetry.sonar_observation.enabled() &&
        !config.telemetry.sonar_observer)
        config.telemetry.sonar_observer = std::make_shared<SonarObserver>(config.telemetry.sonar_observation);
    if(config.telemetry.enabled&&config.telemetry.optical_flow.enabled()&&!config.telemetry.optical_flow_observer)
        config.telemetry.optical_flow_observer=std::make_shared<OpticalFlowObserver>(config.telemetry.optical_flow);
    return config;
}

std::unique_ptr<telemetry::ITelemetryPublisher> makeRuntimeTelemetryPublisher(
    const control_config::ControlConfig& config,
    const std::shared_ptr<logging::AsyncLogger>& logger) {
    if (!config.telemetry.enabled) {
        return telemetry::makeNoopTelemetryPublisher();
    }

    telemetry::TelemetryPublisherConfig telemetry_config{};
    telemetry_config.relative_navigation_shadow=config.telemetry.relative_navigation_shadow;
    telemetry_config.practical_local_observer=config.telemetry.practical_local_observer;
    telemetry_config.native_set_observer=config.telemetry.native_set_observer;
    telemetry_config.enabled = config.telemetry.enabled;
    telemetry_config.udp_host = config.telemetry.udp_host;
    telemetry_config.udp_port = config.telemetry.udp_port;
    telemetry_config.publish_period_ms = static_cast<int>(config.telemetry.publish_period.count());
    telemetry_config.geometry_refresh_period_ms =
        static_cast<int>(config.telemetry.geometry_refresh_period.count());
    telemetry_config.sonar_observation = config.telemetry.sonar_observation;
    telemetry_config.optical_flow = config.telemetry.optical_flow;
    telemetry_config.optical_flow_observer = config.telemetry.optical_flow_observer;
    telemetry_config.body_imu=config.telemetry.body_imu;
    telemetry_config.body_imu_observer=config.telemetry.body_imu_observer;
    telemetry_config.sonar_observer = config.telemetry.sonar_observer;
    return telemetry::makeUdpTelemetryPublisher(telemetry_config, logger);
}

} // namespace

RobotControl::RobotControl(std::unique_ptr<IHardwareBridge> hw,
                           std::unique_ptr<IEstimator> estimator,
                           std::shared_ptr<logging::AsyncLogger> logger,
                           control_config::ControlConfig config,
                           std::unique_ptr<replay::IReplayLogger> replay_logger)
    : config_(prepareRuntimeConfig(std::move(config))),
      runtime_(std::move(hw),
               std::move(estimator),
               logger,
               config_,
               makeRuntimeTelemetryPublisher(config_, logger),
               std::move(replay_logger)),
      logger_(std::move(logger)) {}

RobotControl::~RobotControl() {
    stop();
}

bool RobotControl::init() {
    // Independent periodic threads cannot satisfy the single-owner phase API.
    if (config_.native_completed_control.phased_timing) {
        if (logger_) LOG_ERROR(logger_, "Phased native fusion needs a simulation coordinator");
        return false;
    }
    return runtime_.init();
}

void RobotControl::start() {
    if (running_.exchange(true)) return;

    if (logger_) {
        LOG_INFO(logger_, "Starting robot control loops");
    }

    runtime_.startTelemetry();

    loops_.start(
        {
            {.label = "bus",
             .period = config_.loop_timing.bus_loop_period,
             .step = [this]() { runtime_.busStep(); }},
            {.label = "estimator",
             .period = config_.loop_timing.estimator_loop_period,
             .step = [this]() { runtime_.estimatorStep(); }},
            {.label = "control",
             .period = config_.loop_timing.control_loop_period,
             .step = [this]() { runtime_.controlStep(); }},
            {.label = "safety",
             .period = config_.loop_timing.safety_loop_period,
             .step = [this]() { runtime_.safetyStep(); }},
            {.label = "diagnostics",
             .period = config_.loop_timing.diagnostics_period,
             .step = [this]() { runtime_.diagnosticsStep(); }},
        },
        running_);
}

void RobotControl::stop() {
    if (!running_.exchange(false)) return;

    if (logger_) {
        LOG_INFO(logger_, "Stopping robot control loops");
    }

    loops_.stop();
}

void RobotControl::setMotionIntent(const MotionIntent& intent) {
    runtime_.setMotionIntent(intent);
}

bool RobotControl::setSimFaultToggles(const SimHardwareFaultToggles& toggles) {
    return runtime_.setSimFaultToggles(toggles);
}

void RobotControl::setSafetyLegEnabledTestMask(std::optional<std::array<bool, kNumLegs>> mask) {
    runtime_.setSafetyLegEnabledTestMask(std::move(mask));
}

void RobotControl::setNavigationManager(std::unique_ptr<NavigationManager> navigation_manager) {
    runtime_.setNavigationManager(std::move(navigation_manager));
}

void RobotControl::setCommandAuthorityTelemetry(
    const telemetry::ControlStepTelemetry::CommandAuthorityTelemetry& authority) {
    runtime_.setCommandAuthorityTelemetry(authority);
}

ControlStatus RobotControl::getStatus() const {
    return runtime_.getStatus();
}

SafetyState RobotControl::getSafetyState() const {
    return runtime_.getSafetyState();
}
