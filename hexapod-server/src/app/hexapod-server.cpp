#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include "control_config.hpp"
#include "observation/probabilistic_replay_source.hpp"
#include "estimator.hpp"
#include "geometry_config.hpp"
#include "hardware_bridge.hpp"
#include "async_drive_bridge.hpp"
#include "hexapod-server.hpp"
#include "logger.hpp"
#include "mode_runners.hpp"
#include "navigation_manager.hpp"
#include "replay_logger.hpp"
#include "robot_control.hpp"
#include "runtime_teardown.hpp"
#include "physics_sim_bridge.hpp"
#include "physics_sim_estimator.hpp"
#include "matrix_lidar_local_map_source.hpp"
#include "physics_sim_local_map_source.hpp"
#include "sim_hardware_bridge.hpp"
#include "tcp_packet_endpoint.hpp"
#include "toml_parser.hpp"

using namespace logging;

static std::atomic<bool> g_exit{false};

namespace {

int telemetryPublishPeriodMsFromRateHz(double publish_rate_hz)
{
  return std::max(1, static_cast<int>(std::lround(1000.0 / std::max(publish_rate_hz, 0.1))));
}

int telemetryGeometryRefreshPeriodMsFromSeconds(double geometry_resend_interval_sec)
{
  return std::max(1, static_cast<int>(std::lround(geometry_resend_interval_sec * 1000.0)));
}

void syncTelemetryCompatibilityFields(ParsedToml& config)
{
  if (config.telemetryHost.empty()) {
    config.telemetryHost = "127.0.0.1";
  }
  config.telemetryUdpHost = config.telemetryHost;
  config.telemetryUdpPort = config.telemetryPort;
  config.telemetryPublishPeriodMs = telemetryPublishPeriodMsFromRateHz(config.telemetryPublishRateHz);
  config.telemetryGeometryRefreshPeriodMs =
      telemetryGeometryRefreshPeriodMsFromSeconds(config.telemetryGeometryResendIntervalSec);
}

std::shared_ptr<AsyncLogger> makeLogger(bool enableFileLogging,
                                        const std::string& logFilePath,
                                        const std::shared_ptr<AsyncLogger>& fallbackLogger = nullptr)
{
  auto logger = std::make_shared<AsyncLogger>("app", LogLevel::Debug, 10000);
  logger->AddSink(
      std::make_shared<LevelFilterSink>(std::make_shared<ConsoleSink>(), LogLevel::Info));
  if (enableFileLogging) {
    try {
      logger->AddSink(
          std::make_shared<LevelFilterSink>(std::make_shared<FileSink>(logFilePath), LogLevel::Debug));
    } catch (const std::exception& ex) {
      if (fallbackLogger) {
        LOG_WARN(fallbackLogger,
                 "Failed to initialize file logging at '",
                 logFilePath,
                 "'. Falling back to console-only logging: ",
                 ex.what());
      }
    }
  }
  return logger;
}

std::unique_ptr<IHardwareBridge> makeHardwareBridge(const ParsedToml& config,
                                                    const std::shared_ptr<AsyncLogger>& logger,
                                                    const CliOptions& options)
{
  if ((options.hardwareLink == "wifi" || options.hardwareLink == "wifi-async") &&
      config.runtimeMode != "serial") {
    LOG_ERROR(logger, "Wi-Fi hardware link requires Runtime.Mode=serial");
    return nullptr;
  }
  if (config.runtimeMode == "sim") {
    SimHardwareFaultToggles sim_faults{};
    sim_faults.nominal_voltage = static_cast<float>(config.simInitialVoltageV);
    sim_faults.nominal_current = static_cast<float>(config.simInitialCurrentA);
    sim_faults.drop_bus = config.simDropBus;
    sim_faults.low_voltage = config.simLowVoltage;
    sim_faults.high_current = config.simHighCurrent;
    sim_faults.low_voltage_value = std::max(0.0f, sim_faults.nominal_voltage * 0.5f);
    sim_faults.high_current_value =
        std::max(sim_faults.nominal_current * 2.0f, sim_faults.nominal_current + 1.0f);

    const double read_period_s = 1.0 / std::max(config.simResponseRateHz, 1.0);
    return std::make_unique<SimHardwareBridge>(sim_faults, DurationSec{read_period_s},
                                               DurationSec{0.08});
  }

  if (config.runtimeMode == "physics-sim") {
    PhysicsSimSolverSettings solver_settings{};
    solver_settings.mode = static_cast<physics_sim::PhysicsSolverMode>(config.physicsSimSolverMode);
    solver_settings.iterations = config.physicsSimSolverIterations;
    solver_settings.proximal_mu = static_cast<float>(config.physicsSimProximalMu);
    solver_settings.absolute_tolerance = static_cast<float>(config.physicsSimAbsoluteTolerance);
    solver_settings.relative_tolerance = static_cast<float>(config.physicsSimRelativeTolerance);
    solver_settings.contact_regularization = static_cast<float>(config.physicsSimContactRegularization);
    return std::make_unique<PhysicsSimBridge>(config.physicsSimHost, config.physicsSimPort,
                                              config.busLoopPeriodUs, solver_settings,
                                              logger);
  }

  if (options.hardwareLink == "tcp-loopback") {
    auto endpoint = TcpPacketEndpoint::connect_loopback(
        static_cast<uint16_t>(*options.hardwarePort), config.timeout);
    if (!endpoint) {
      LOG_ERROR(logger, "Bench TCP link to 127.0.0.1:", *options.hardwarePort,
                " failed or timed out");
      return nullptr;
    }
    return std::make_unique<SimpleHardwareBridge>(std::move(endpoint), config.timeout,
                                                  config.minMaxPulses, logger,
                                                  options.armServosAfterFirstTarget);
  }
  if (options.hardwareLink == "wifi" || options.hardwareLink == "wifi-async") {
    auto endpoint = TcpPacketEndpoint::connect_authenticated(
        options.hardwareHost, static_cast<uint16_t>(*options.hardwarePort),
        config.timeout, options.hardwareCaFile, options.hardwareClientCertFile,
        options.hardwareClientKeyFile);
    if (!endpoint) {
      LOG_ERROR(logger, "Authenticated Wi-Fi bridge unavailable at ",
                options.hardwareHost, ":", *options.hardwarePort,
                "; refusing to start control loops");
      return nullptr;
    }
    if (options.hardwareLink == "wifi-async")
      return std::make_unique<AsyncDriveBridge>(
          std::move(endpoint), static_cast<uint32_t>(options.hardwareClockBoundUs));
    return std::make_unique<SimpleHardwareBridge>(std::move(endpoint), config.timeout,
                                                  config.minMaxPulses, logger,
                                                  options.armServosAfterFirstTarget);
  }
  return std::make_unique<SimpleHardwareBridge>(config.serialDevice, config.baudRate,
                                                config.timeout, config.minMaxPulses, logger,
                                                options.armServosAfterFirstTarget);
}

void applyTelemetryCliOverrides(ParsedToml& config,
                                const CliOptions& options,
                                const std::shared_ptr<AsyncLogger>& logger)
{
  if (options.telemetryEnabledOverride.has_value()) {
    config.telemetryEnabled = options.telemetryEnabledOverride.value();
  }
  if (options.telemetryHostOverride.has_value()) {
    config.telemetryHost = options.telemetryHostOverride.value();
  }
  if (options.telemetryPortOverride.has_value()) {
    config.telemetryPort = options.telemetryPortOverride.value();
  }
  if (options.telemetryPublishRateHzOverride.has_value()) {
    config.telemetryPublishRateHz = options.telemetryPublishRateHzOverride.value();
  }
  if (options.telemetryGeometryResendIntervalSecOverride.has_value()) {
    config.telemetryGeometryResendIntervalSec =
        options.telemetryGeometryResendIntervalSecOverride.value();
  }

  if (config.telemetryHost.empty()) {
    LOG_WARN(logger, "Runtime.Telemetry.Host effective value was empty, using 127.0.0.1");
    config.telemetryHost = "127.0.0.1";
  }
  if (config.telemetryPort < 1 || config.telemetryPort > 65535) {
    LOG_WARN(logger,
             "Runtime.Telemetry.Port effective value out of range (1..65535): ",
             config.telemetryPort,
             ", using 9870");
    config.telemetryPort = 9870;
  }
  if (config.telemetryPublishRateHz < 0.1 || config.telemetryPublishRateHz > 1000.0) {
    LOG_WARN(logger,
             "Runtime.Telemetry.PublishRateHz effective value out of range (0.1..1000): ",
             config.telemetryPublishRateHz,
             ", using 30.0");
    config.telemetryPublishRateHz = 30.0;
  }
  if (config.telemetryGeometryResendIntervalSec < 0.1 ||
      config.telemetryGeometryResendIntervalSec > 3600.0) {
    LOG_WARN(logger,
             "Runtime.Telemetry.GeometryResendIntervalSec effective value out of range (0.1..3600): ",
             config.telemetryGeometryResendIntervalSec,
             ", using 1.0");
    config.telemetryGeometryResendIntervalSec = 1.0;
  }

  syncTelemetryCompatibilityFields(config);
}

void applyInvestigationCliOverrides(ParsedToml& config, const CliOptions& options)
{
  if (options.investigationDisableTerrainStanceBiasOverride.has_value()) {
    config.investigationDisableTerrainStanceBias =
        options.investigationDisableTerrainStanceBiasOverride.value();
  }
  if (options.investigationDisableTerrainSwingClearanceOverride.has_value()) {
    config.investigationDisableTerrainSwingClearance =
        options.investigationDisableTerrainSwingClearanceOverride.value();
  }
  if (options.investigationDisableTerrainSwingXYNudgeOverride.has_value()) {
    config.investigationDisableTerrainSwingXYNudge =
        options.investigationDisableTerrainSwingXYNudgeOverride.value();
  }
  if (options.investigationDisableStanceTiltLevelingOverride.has_value()) {
    config.investigationDisableStanceTiltLeveling =
        options.investigationDisableStanceTiltLevelingOverride.value();
  }
  if (options.investigationSuppressFusionCorrectionsOverride.has_value()) {
    config.investigationSuppressFusionCorrections =
        options.investigationSuppressFusionCorrectionsOverride.value();
  }
  if (options.investigationSuppressFusionResetsOverride.has_value()) {
    config.investigationSuppressFusionResets =
        options.investigationSuppressFusionResetsOverride.value();
  }
}

} // namespace

void signalHandler(int)
{
  g_exit.store(true);
}

int main(int argc, char** argv)
{
  // A disconnected TLS telemetry peer must produce a diagnostic fault, not
  // terminate the robot server while OpenSSL writes to its closed socket.
  std::signal(SIGPIPE, SIG_IGN);
  std::signal(SIGINT, signalHandler);
  std::signal(SIGTERM, signalHandler);

  CliOptions options;
  std::string cli_error;
  if (!parseCliOptions(argc, argv, options, cli_error)) {
    std::cerr << "CLI error: " << cli_error << '\n';
    return 1;
  }

  auto bootstrapLogger = makeLogger(false, "");
  SetDefaultLogger(bootstrapLogger);

  const std::string effectiveConfigPath =
      options.configFile.empty() ? std::string("config.txt") : options.configFile;

  ParsedToml config;
  if (!tomlParser(effectiveConfigPath, config)) {
    bootstrapLogger->Flush();
    bootstrapLogger->Stop();
    return 1;
  }
  if ((options.armServosAfterFirstTarget || options.hardwareLink != "usb") &&
      config.runtimeMode != "serial") {
    std::cerr << "Hardware-link and servo-arm options require Runtime.Mode=serial\n";
    bootstrapLogger->Flush();
    bootstrapLogger->Stop();
    return 1;
  }

  const std::string effectiveLogPath =
      options.logFilePath.empty() ? config.logFilePath : options.logFilePath;
  const bool enableFileLogging = config.logToFile && !options.consoleOnlyLogging;

  auto logger = makeLogger(enableFileLogging, effectiveLogPath, bootstrapLogger);
  SetDefaultLogger(logger);
  bootstrapLogger->Flush();
  bootstrapLogger->Stop();

  applyTelemetryCliOverrides(config, options, logger);
  applyInvestigationCliOverrides(config, options);

  control_config::ControlConfig control_cfg = control_config::fromParsedToml(config);
  const bool physics_scenario = config.runtimeMode == "physics-sim" &&
      options.mode == ServerMode::Scenario && !options.lintScenarioOnly;
  const bool explicit_native = options.nativeFusionMode == NativeFusionMode::Lockstep ||
      options.nativeFusionMode == NativeFusionMode::Pipelined;
  if (explicit_native || (physics_scenario && options.nativeFusionMode == NativeFusionMode::Automatic)) {
    std::string reason;
    ScenarioDefinition scenario;
    constexpr auto period = std::chrono::microseconds{native_completed_state::PhasedCycle::PeriodUs};
    const auto& loops = control_cfg.loop_timing;
    if (!physics_scenario || config.physicsSimHost != "127.0.0.1" ||
        config.physicsSimSolverMode != static_cast<int>(physics_sim::PhysicsSolverMode::PinocchioProximal) ||
        config.physicsSimSolverIterations != 24 ||
        loops.bus_loop_period != period || loops.estimator_loop_period != period ||
        loops.control_loop_period != period || loops.safety_loop_period != period ||
        options.hardwareLink!="usb" || options.armServosAfterFirstTarget || options.operatorArmAsync ||
        options.commandEnabledOverride.value_or(false) || options.sonarObservation.enabled() ||
        options.opticalFlow.enabled() || options.bodyImu.enabled() || options.sonarHeightAid.enabled ||
        options.flowVelocityAid.enabled || options.bodyImuShadow.enabled ||
        !options.probabilisticObserveReplay.empty() || options.probabilisticObserveInterval ||
        options.probabilisticObserveTilt99 || options.probabilisticObserveCollect20ms ||
        control_cfg.replay_log.enabled) {
      reason = "requires a motion scenario with loopback physics-sim, proximal solver cap 24, "
               "5 ms loops, and no competing sensor, command, hardware or replay mode";
    } else if (loadNativeFusionScenario(options.scenarioFile, scenario, reason)) {
      const auto timing = options.nativeFusionMode == NativeFusionMode::Pipelined
          ? native_completed_state::Timing::Pipelined : native_completed_state::Timing::Lockstep;
      geometry_config::loadFromParsedToml(config);
      auto hardware = makeHardwareBridge(config, logger, options);
      const int rc = runNativeFusionScenario(std::move(hardware), scenario, timing,
                                             std::move(control_cfg), logger, g_exit);
      logger->Flush();
      logger->Stop();
      return rc;
    }
    if (explicit_native) {
      LOG_ERROR(logger, "Native fusion selection rejected: ", reason);
      logger->Flush();
      return 1;
    }
    LOG_INFO(logger, "Physics-sim scenario fusion policy=legacy. Native selection unavailable: ", reason);
  } else if (physics_scenario) {
    LOG_INFO(logger, "Physics-sim scenario fusion policy=legacy (explicit selection)");
  }
  if(options.probabilisticObserveCollect20ms&&!options.probabilisticObserveInterval){
    LOG_ERROR(logger,"20 ms collection requires the explicit completed-interval replay profile; no hardware opened");return 1;
  }
  if((options.probabilisticObserveTilt99||options.probabilisticObserveInterval||options.probabilisticObserveCollect20ms)&&options.probabilisticObserveReplay.empty()){
    LOG_ERROR(logger,"Tilt99/interval observation requires an explicit public probabilistic replay; no hardware opened");return 1;
  }
  if(!options.probabilisticObserveReplay.empty()){
    if(config.runtimeMode!="sim"||!control_cfg.telemetry.enabled||options.sonarObservation.enabled()||options.opticalFlow.enabled()||options.bodyImu.enabled()){
      LOG_ERROR(logger,"Probabilistic replay requires Runtime.Mode=sim, telemetry, and no live/physics sensor options; no hardware opened");return 1;
    }
    try{
      auto source=std::make_shared<probabilistic_observer::ReplayInputSource>(options.probabilisticObserveReplay,
        options.probabilisticObserveInterval?probabilistic_observer::Profile::DeclaredSyntheticCompletedInterval:
          probabilistic_observer::Profile::DeclaredSyntheticPointImuFlowRange);
      control_cfg.probabilistic_observation=source->settings();control_cfg.probabilistic_input=source;
      control_cfg.probabilistic_observation.tilt99_observation=options.probabilisticObserveTilt99;
      control_cfg.probabilistic_observation.collect_interval_endpoints=options.probabilisticObserveCollect20ms;
      LOG_WARN(logger,"Probabilistic observation replay trial=",source->trial()," input_sha256=",source->inputSha256()," original_start_us=",source->originalStartUs(),
               "; sensor timestamps rebased by one constant, independent of simulated body; observe-only, unqualified, no control authority");
    }catch(const std::exception& e){LOG_ERROR(logger,"Probabilistic replay rejected before hardware init: ",e.what());return 1;}
  }
  if(options.bodyImu.enabled()&&!control_cfg.telemetry.enabled){
    LOG_ERROR(logger,"Body IMU diagnostics requires telemetry; no hardware connection started");return 1;
  }
  control_cfg.telemetry.body_imu=options.bodyImu;
  control_cfg.body_imu_shadow=options.bodyImuShadow;
  if(options.bodyImuShadow.enabled)
    LOG_WARN(logger,"Experimental mapped IMU/relative odometry shadow only; no control, heading or navigation authority");
  if (options.sonarObservation.enabled() && !control_cfg.telemetry.enabled) {
    LOG_ERROR(logger, "Sonar diagnostics requires telemetry enabled; no hardware connection started");
    return 1;
  }
  control_cfg.telemetry.sonar_observation = options.sonarObservation;
  if(options.opticalFlow.enabled() && !control_cfg.telemetry.enabled) {
    LOG_ERROR(logger,"Optical-flow observation requires telemetry; no hardware connection started");
    return 1;
  }
  if(options.opticalFlow.physics_sim && (config.runtimeMode!="physics-sim" ||
      config.physicsSimHost!="127.0.0.1" || options.opticalFlow.port!=config.physicsSimPort)) {
    LOG_ERROR(logger,"Simulated flow must use this runtime's loopback physics-sim endpoint");
    return 1;
  }
  control_cfg.telemetry.optical_flow=options.opticalFlow;
  if(options.flowVelocityAid.enabled &&
      config.runtimeMode!=(options.opticalFlow.physics_sim?"physics-sim":"serial")){
    LOG_ERROR(logger,"Velocity fusion source must match physical serial or simulated physics runtime");
    return 1;
  }
  if(options.flowVelocityAid.apply_to_estimate&&!options.opticalFlow.physics_sim){
    LOG_ERROR(logger,"Physical velocity aiding awaits qualified mapped IMU/flow timing and calibration; use shadow only");
    return 1; // Before any motor transport or sensor connection.
  }
  control_cfg.flow_velocity_aid=options.flowVelocityAid;
  if(options.flowVelocityAid.enabled)
    LOG_WARN(logger,"Experimental planar flow ",options.flowVelocityAid.apply_to_estimate?"aiding":"shadow",
             "; conditional assumed uncertainty; not position or heading fusion");
  control_cfg.sonar_height_aid = options.sonarHeightAid;
  if (options.sonarHeightAid.enabled &&
      config.runtimeMode != (options.sonarObservation.physics_sim ? "physics-sim" : "serial")) {
    LOG_ERROR(logger, "Height aiding requires physical sonar with serial runtime, or simulated sonar with physics-sim runtime");
    return 1;
  }
  if (options.sonarHeightAid.enabled) {
    LOG_WARN(logger, "Experimental sonar height aid enabled: ",
        options.sonarHeightAid.walking_enabled ? "STAND and guarded WALK" : "stationary STAND",
        "/flat ground; mount and return are operator assertions");
  }
  if (options.sonarObservation.physics_sim &&
      (config.runtimeMode != "physics-sim" || config.physicsSimHost != "127.0.0.1" ||
       options.sonarObservation.port != config.physicsSimPort)) {
    LOG_ERROR(logger, "Simulated sonar must use this runtime's loopback physics-sim endpoint");
    return 1;
  }
  control_cfg.control_loop_trace_enabled = options.traceControlLoop;
  geometry_config::loadFromParsedToml(config);

  LOG_INFO(logger, "Runtime.Mode=", config.runtimeMode);
  LOG_INFO(logger, "Logging.FileEnabled=", enableFileLogging, ", Path=", effectiveLogPath);
  if (config.runtimeMode == "physics-sim") {
    LOG_INFO(logger,
             "Runtime.PhysicsSim.Host=",
             config.physicsSimHost,
             ", Port=",
             config.physicsSimPort,
             ", SolverIterations=",
             config.physicsSimSolverIterations);
  }
  LOG_INFO(logger,
           "Runtime.Telemetry.Enabled=",
           control_cfg.telemetry.enabled,
           ", Host=",
           control_cfg.telemetry.host,
           ", Port=",
           control_cfg.telemetry.port,
           ", PublishRateHz=",
           control_cfg.telemetry.publish_rate_hz,
           ", GeometryResendIntervalSec=",
           control_cfg.telemetry.geometry_resend_interval_sec);
  LOG_INFO(logger,
           "Runtime.ReplayLog.Enabled=",
           control_cfg.replay_log.enabled,
           ", Path=",
           control_cfg.replay_log.file_path);
  LOG_INFO(logger,
           "Runtime.Trace.ControlLoop=",
           control_cfg.control_loop_trace_enabled ? 1 : 0);
  LOG_INFO(logger,
           "Runtime.Investigation.TerrainStanceBiasEnabled=",
           control_cfg.foot_terrain.enable_stance_plane_bias,
           ", TerrainSwingClearanceEnabled=",
           control_cfg.foot_terrain.enable_swing_clearance,
           ", TerrainSwingXYNudgeEnabled=",
           control_cfg.foot_terrain.enable_swing_xy_nudge,
           ", StanceTiltLevelingEnabled=",
           control_cfg.foot_terrain.enable_stance_tilt_leveling,
           ", SuppressFusionCorrections=",
           !control_cfg.fusion.emit_physics_sim_corrections,
           ", SuppressFusionResets=",
           control_cfg.fusion.suppress_fusion_resets);
  LOG_INFO(logger,
           "Runtime.Freshness.CommandRefreshMs=",
           control_cfg.loop_timing.command_refresh_period.count(),
           ", IntentMaxAgeUs=",
           control_cfg.freshness.intent.max_allowed_age_us.value,
           ", EstimatorMaxAgeUs=",
           control_cfg.freshness.estimator.max_allowed_age_us.value,
           ", CommandTimeoutUs=",
           control_cfg.safety.command_timeout_us.value);

  if (options.armServosAfterFirstTarget) {
    LOG_WARN(logger,
             "Servo arming requested after first state/target; use only with firmware that boots servos disabled. "
             "Legacy USB firmware may already have enabled them.");
  }
  LOG_INFO(logger, "Hardware.Link=", options.hardwareLink,
           options.hardwareLink == "tcp-loopback" ? " (bench only, 127.0.0.1)" :
           (options.hardwareLink == "wifi" || options.hardwareLink == "wifi-async")
               ? " (mutual TLS)" : "");
  auto hw = makeHardwareBridge(config, logger, options);
  if (!hw) {
    LOG_ERROR(logger, "Hardware bridge unavailable; refusing to start control loops");
    logger->Flush();
    logger->Stop();
    return 1;
  }
  auto navigation_manager =
      std::make_unique<NavigationManager>(control_cfg.local_map, control_cfg.local_planner, control_cfg.nav_bridge);
  navigation_manager->addObservationSource(std::make_shared<MatrixLidarLocalMapObservationSource>());
  if (config.runtimeMode == "physics-sim") {
    if (auto* physics_sim_bridge = dynamic_cast<PhysicsSimBridge*>(hw.get())) {
      navigation_manager->addObservationSource(std::make_shared<PhysicsSimLocalMapObservationSource>(
          *physics_sim_bridge, std::max(0.02, control_cfg.local_map.resolution_m * 0.5)));
      LOG_INFO(logger, "Navigation.LocalMap.Sources=matrix-lidar,physics-sim-footprints");
    }
  } else {
    LOG_INFO(logger, "Navigation.LocalMap.Sources=matrix-lidar");
  }

  std::unique_ptr<IEstimator> estimator;
  if (config.runtimeMode == "physics-sim") {
    estimator = std::make_unique<PhysicsSimEstimator>();
  } else {
    estimator = std::make_unique<SimpleEstimator>();
  }
  auto replay_logger = control_cfg.replay_log.enabled
                           ? replay::makeFileReplayLogger(control_cfg.replay_log.file_path, logger)
                           : replay::makeNoopReplayLogger();
  RobotControl robot(std::move(hw), std::move(estimator), logger, control_cfg, std::move(replay_logger));

  if (!robot.init()) {
    return 1;
  }

  robot.setNavigationManager(std::move(navigation_manager));

  robot.start();

  int runner_rc = 0;
  if (options.mode == ServerMode::Scenario) {
    const ScenarioRunner runner;
    runner_rc = runner.run(robot, options, logger);
  } else {
    const InteractiveRunner runner;
    runner_rc = runner.run(robot, options, control_cfg, logger, g_exit);
  }

  app::runRuntimeTeardown(logger, [&robot]() { robot.stop(); }, runner_rc);

  logger->Flush();
  logger->Stop();

  return runner_rc;
}

bool tomlParser(std::string filename, ParsedToml& out)
{
  const TomlParser parser(GetDefaultLogger());
  return parser.parse(filename, out);
}
