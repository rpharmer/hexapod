#include "mode_runners.hpp"

#include <algorithm>
#include <cstdlib>
#include <string_view>
#include <thread>

#include "command_channel.hpp"
#include "evdev_gamepad_controller.hpp"
#include "geometry_config.hpp"
#include "geometry_profile_service.hpp"
#include "motion_intent_utils.hpp"
#include "physics_sim_bridge.hpp"
#include "physics_sim_estimator.hpp"
#include "simulation_runtime_clock.hpp"
#include "interactive_calibration_actions.hpp"
#include "interactive_input_mapper.hpp"
#include "status_reporter.hpp"
#include "xbox_controller.hpp"

using namespace logging;

namespace {

std::chrono::milliseconds interactiveRefreshPeriod(const control_config::ControlConfig& control_cfg,
                                                   const bool controller_enabled) {
  if (!controller_enabled) {
    return control_cfg.loop_timing.command_refresh_period;
  }

  constexpr auto kMaxInteractiveRefreshPeriod = std::chrono::milliseconds{20};
  return std::min(control_cfg.loop_timing.command_refresh_period, kMaxInteractiveRefreshPeriod);
}

}  // namespace

int ScenarioRunner::run(RobotControl& robot,
                        const CliOptions& options,
                        const std::shared_ptr<AsyncLogger>& logger) const
{
  ScenarioDefinition scenario{};
  std::string scenario_error;
  if (!ScenarioDriver::loadFromToml(options.scenarioFile, scenario, scenario_error,
                                    options.scenarioValidationMode)) {
    LOG_ERROR(logger, "Failed to load scenario file '", options.scenarioFile, "': ", scenario_error);
    return 1;
  }

  if (options.lintScenarioOnly) {
    LOG_INFO(logger, "Scenario lint passed: ", options.scenarioFile);
    return 0;
  }

  LOG_INFO(logger, "Running scenario: ", scenario.name);
  return ScenarioDriver::run(robot, scenario, logger) ? 0 : 1;
}

bool loadNativeFusionScenario(const std::string& path, ScenarioDefinition& scenario, std::string& error) {
  if (!ScenarioDriver::loadFromToml(path, scenario, error,
                                   ScenarioDriver::ValidationMode::Strict)) {
    return false;
  }
  if (!scenario.refresh_motion_intent || !scenario.initial_map_obstacles.empty() || scenario.duration_ms % 5 != 0 ||
      scenario.events.empty() || scenario.events.front().at_ms != 0 ||
      std::any_of(scenario.events.begin(), scenario.events.end(), [](const ScenarioEvent& e) {
        const auto mode = e.motion.mode;
        return e.at_ms % 5 != 0 || !e.motion.enabled || e.has_sensor_overrides || e.has_fault_overrides ||
               e.has_safety_overrides || e.has_navigation_command || e.has_map_observation_override ||
               (mode != RobotMode::SAFE_IDLE && mode != RobotMode::STAND && mode != RobotMode::WALK);
      })) {
    error = "requires a motion-only scenario starting at 0 ms, on a 5 ms grid, with intent refresh";
    return false;
  }
  return true;
}

int runNativeFusionScenario(std::unique_ptr<IHardwareBridge> hardware,
                            const ScenarioDefinition& scenario,
                            native_completed_state::Timing timing,
                            control_config::ControlConfig config,
                            const std::shared_ptr<AsyncLogger>& logger,
                            const std::atomic<bool>& exit_flag) {
  using native_completed_state::PhasedCycle;
  using native_completed_state::Timing;
  auto* bridge = dynamic_cast<PhysicsSimBridge*>(hardware.get());
  if (!bridge) return 1;

  class ScenarioClock final : public ISimulationRuntimeClock {
  public:
    TimePointUs now() const noexcept override { return TimePointUs{time_us.load()}; }
    std::atomic<uint64_t> time_us{1'000'000};
  };
  const auto clock = std::make_shared<ScenarioClock>();
  auto model = probabilistic_control::qualifiedSyntheticModel();
  model.gravity = 9.81;
  const auto source = std::make_shared<probabilistic_observer::PhysicsIntervalInputSource>(model, 1, true);
  bridge->setSimulationAcquisitionClock(clock);
  if (!source->beginEpoch(1) || !bridge->setIntervalObservationSource(source)) {
    LOG_ERROR(logger, "Native fusion could not bind simulator acquisition to the 5 ms clock");
    return 1;
  }
  config.simulation_clock = clock;
  config.fusion.emit_physics_sim_corrections = false;
  config.native_completed_control = {.enabled=true,.phased_timing=true,.timing=timing};
  config.probabilistic_input = source;
  config.probabilistic_observation = source->settings();
  config.probabilistic_observation.collect_interval_endpoints = false;

  telemetry::TelemetryPublisherConfig telemetry_config{};
  telemetry_config.enabled = config.telemetry.enabled;
  telemetry_config.udp_host = config.telemetry.udp_host;
  telemetry_config.udp_port = config.telemetry.udp_port;
  telemetry_config.publish_period_ms = static_cast<int>(config.telemetry.publish_period.count());
  telemetry_config.geometry_refresh_period_ms = static_cast<int>(config.telemetry.geometry_refresh_period.count());
  auto publisher = telemetry_config.enabled ? telemetry::makeUdpTelemetryPublisher(telemetry_config, logger) :
                                              telemetry::makeNoopTelemetryPublisher();
  RobotRuntime runtime(std::move(hardware), std::make_unique<PhysicsSimEstimator>(), logger, config,
                       std::move(publisher));
  if (!runtime.init()) return 1;
  runtime.startTelemetry();

  const bool lockstep = timing == Timing::Lockstep;
  const char* unpaced_option = std::getenv("HEXAPOD_NATIVE_UNPACED_LOCKSTEP");
  const bool unpaced = lockstep && unpaced_option && std::string_view(unpaced_option) == "1";
  constexpr auto period = std::chrono::microseconds(PhasedCycle::PeriodUs);
  auto release = PhasedCycle::Clock::now();
  LOG_INFO(logger, "Native fusion simulation scenario ", scenario.name, " timing=",
           native_completed_state::timingName(timing), " simulated_step_us=", PhasedCycle::PeriodUs,
           " unpaced=", unpaced);
  unsigned applied = 0;
  unsigned accepted_over_5ms = 0;
  std::size_t event_index = 0;
  TimePointUs previous_raw_time{};
  double previous_raw_planar_mps{};
  double stand_after_walk_peak_mps{};
  for (uint64_t elapsed_ms = 0; elapsed_ms < scenario.duration_ms && !exit_flag.load();
       elapsed_ms += PhasedCycle::PeriodUs / 1000) {
    if (!unpaced) std::this_thread::sleep_until(release);
    if (exit_flag.load()) break;
    const auto started = PhasedCycle::Clock::now();
    const auto query = 1'000'000 + elapsed_ms * 1000 + PhasedCycle::PeriodUs;
    clock->time_us.store(query);
    const bool dispatched = runtime.nativePhasedDispatch(lockstep ? std::nullopt : std::optional{release});
    const auto dispatch_finished = PhasedCycle::Clock::now();
    const auto raw = runtime.rawSnapshot();
    if (!dispatched || !raw.bus_ok || (lockstep && !runtime.nativePhasedAwaitReadyUs())) {
      LOG_ERROR(logger, "Native fusion dispatch/result unavailable at simulation ms=", elapsed_ms,
                " applied_steps=", applied);
      return 1;
    }
    if (lockstep) clock->time_us.store(query + PhasedCycle::PhaseUs);
    while (event_index + 1 < scenario.events.size() && scenario.events[event_index+1].at_ms <= elapsed_ms) {
      ++event_index;
    }
    auto intent = makeMotionIntent(scenario.events[event_index].motion);
    intent.timestamp_us = clock->now();
    runtime.setMotionIntent(intent);
    const bool committed = runtime.nativePhasedConsume();
    const auto estimated = runtime.estimatedSnapshot();
    const double raw_planar_mps = std::hypot(raw.body_twist_state.body_trans_mps.x,
                                            raw.body_twist_state.body_trans_mps.y);
    if (event_index && intent.requested_mode == RobotMode::STAND &&
        scenario.events[event_index-1].motion.mode == RobotMode::WALK) {
      stand_after_walk_peak_mps = std::max(stand_after_walk_peak_mps, raw_planar_mps);
    }
    const auto& aid = estimated.probabilistic_control;
    const auto fault = runtime.getStatus().active_fault;
    const bool warming_up = applied == 0 && !committed && elapsed_ms < 500 &&
                            fault == FaultCode::ESTIMATOR_INVALID;
    if (!warming_up && (!committed || fault != FaultCode::NONE)) {
      const auto observation = runtime.probabilisticObservationSnapshot();
      const auto exchange = bridge->nativeExchangeTiming();
      const auto origin = lockstep ? started : release;
      const auto dispatch_us = std::chrono::duration<double, std::micro>(dispatch_finished-origin).count();
      const auto elapsed_us = std::chrono::duration<double, std::micro>(PhasedCycle::Clock::now()-origin).count();
      LOG_ERROR(logger, "Native fusion stopped at simulation ms=", elapsed_ms, " applied_steps=", applied,
                " fault=", static_cast<int>(fault), " reason=", aid.reason,
                " observation=", probabilistic_observation::name(observation.health),
                " query_us=", observation.query_us, " completed_at_query=", observation.completed_at_query,
                " height=", observation.height_available, " velocity=", observation.velocity_available,
                " tilt=", observation.tilt_available, " flow_us=", observation.flow_us,
                " planar_mps=", std::hypot(observation.mean[1], observation.mean[2]),
                " raw_us=", raw.timestamp_us.value, " raw_planar_mps=", raw_planar_mps,
                " previous_raw_us=", previous_raw_time.value,
                " previous_raw_planar_mps=", previous_raw_planar_mps,
                " dispatch_us=", dispatch_us, " rejected_at_us=", elapsed_us,
                " step_exchange_us=", exchange.step_us, " sensor_exchange_us=", exchange.sensor_us,
                " last_handoff_us=", runtime.nativePhasedLastHandoffUs());
      return 1;
    }
    if (committed) {
      ++applied;
      accepted_over_5ms += runtime.nativePhasedLastHandoffUs() >= PhasedCycle::PeriodUs;
    }
    previous_raw_time = raw.timestamp_us;
    previous_raw_planar_mps = raw_planar_mps;
    // A slow preview step moves the next release with it. The real-time
    // candidate keeps the scheduled release lattice and has a separate wall fence.
    release = lockstep ? started + period : release + period;
  }
  LOG_INFO(logger, "Native fusion scenario finished applied_steps=", applied,
           " accepted_over_5ms=", accepted_over_5ms,
           " stand_after_walk_peak_mps=", stand_after_walk_peak_mps);
  return applied || exit_flag.load() ? 0 : 1;
}

int InteractiveRunner::run(RobotControl& robot,
                           const CliOptions& options,
                           const control_config::ControlConfig& control_cfg,
                           const std::shared_ptr<AsyncLogger>& logger,
                           const std::atomic<bool>& exit_flag) const
{
  std::unique_ptr<IControlDevice> controller;
  if (!options.controllerDevice.empty()) {
    controller = std::make_unique<EvdevGamepadController>(options.controllerDevice,
                                                           makeGenericGamepadMapping());
    if (!controller->start()) {
      LOG_WARN(logger, "Controller unavailable at ", options.controllerDevice,
               ", using fallback command loop");
      controller.reset();
    } else {
      LOG_INFO(logger, "Controller enabled from device ", options.controllerDevice);
    }
  }

  InteractiveControllerState state{};
  auto last_probe_log_at = std::chrono::steady_clock::time_point{};
  const auto refresh_period = interactiveRefreshPeriod(control_cfg, controller != nullptr);

  command_channel::CommandChannelConfig command_config{};
  if (options.commandEnabledOverride.has_value()) {
    command_config.enabled = options.commandEnabledOverride.value();
  }
  if (options.commandHostOverride.has_value()) {
    command_config.bind_host = options.commandHostOverride.value();
  }
  if (options.commandPortOverride.has_value()) {
    command_config.udp_port = options.commandPortOverride.value();
  }
  if (options.commandScenariosDirOverride.has_value()) {
    command_config.scenarios_dir = options.commandScenariosDirOverride.value();
  }

  std::unique_ptr<command_channel::CommandIngress> command_ingress;
  std::unique_ptr<command_channel::UdpCommandListener> command_listener;
  if (command_config.enabled) {
    command_ingress =
        std::make_unique<command_channel::CommandIngress>(command_config, logger);
    command_listener =
        std::make_unique<command_channel::UdpCommandListener>(command_config, *command_ingress, logger);
    if (!command_listener->start()) {
      LOG_WARN(logger, "Command channel requested but failed to start; continuing without it");
      command_listener.reset();
      command_ingress.reset();
    }
  }

  const auto publishCommandAuthority = [&]() {
    telemetry::ControlStepTelemetry::CommandAuthorityTelemetry authority{};
    if (command_ingress) {
      const command_channel::AuthoritySnapshot snap = command_ingress->authority(robot);
      authority.has_data = true;
      authority.level = static_cast<int>(snap.level);
      authority.scenario_name = snap.scenario_name;
      authority.nav_active = snap.nav_active;
    } else {
      authority.has_data = true;
      authority.nav_active = robot.navigationManager() != nullptr && robot.navigationManager()->active();
      authority.level = authority.nav_active ? 1 : 0;
    }
    robot.setCommandAuthorityTelemetry(authority);
  };

  if (logger) {
    LOG_INFO(logger,
             "Interactive command refresh period ms=",
             refresh_period.count(),
             " (configured=",
             control_cfg.loop_timing.command_refresh_period.count(),
             ")");
  }

  const auto maybeLogControllerProbe = [&]() {
    if (!logger || controller == nullptr) {
      return;
    }

    const auto now = std::chrono::steady_clock::now();
    if (last_probe_log_at != std::chrono::steady_clock::time_point{} &&
        now - last_probe_log_at < std::chrono::seconds(1)) {
      return;
    }
    last_probe_log_at = now;

    const MotionIntent intent = makeControllerMotionIntent(*controller, state);
    const ControlStatus status = robot.getStatus();
    const SafetyState safety = robot.getSafetyState();
    const RobotState est = robot.estimatedSnapshot();
    const auto intent_age_us =
        (intent.timestamp_us.isZero() || intent.timestamp_us.value > now_us().value)
            ? 0ULL
            : (now_us().value - intent.timestamp_us.value);
    const auto est_age_us =
        (est.timestamp_us.isZero() || est.timestamp_us.value > now_us().value)
            ? 0ULL
            : (now_us().value - est.timestamp_us.value);
    LOG_INFO(logger,
             "[probe] mode=",
             controllerInputModeName(state.input_mode),
             " walk_mode=",
             static_cast<int>(state.walk_mode),
             " gait=",
             static_cast<int>(state.gait),
             " lx=",
             controller->getLeftX(),
             " ly=",
             controller->getLeftY(),
             " rx=",
             controller->getRightX(),
             " ry=",
             controller->getRightY(),
             " cmd_vx=",
             intent.cmd_vx_mps.value,
             " cmd_vy=",
             intent.cmd_vy_mps.value,
             " cmd_yaw=",
             intent.cmd_yaw_radps.value,
             " intent_sid=",
             intent.sample_id,
             " intent_age_us=",
             intent_age_us,
             " est_sid=",
             est.sample_id,
             " est_age_us=",
             est_age_us,
             " status_mode=",
             static_cast<int>(status.active_mode),
             " status_fault=",
             static_cast<int>(status.active_fault),
             " safety_fault=",
             static_cast<int>(safety.active_fault),
             " safety_lifecycle=",
             static_cast<int>(safety.fault_lifecycle),
             " inhibit_motion=",
             safety.inhibit_motion ? 1 : 0,
             " est_valid=",
             status.estimator_valid ? 1 : 0,
             " bus_ok=",
             status.bus_ok ? 1 : 0);
  };

  const auto process_controller_events = [&](const bool allow_motion_update) {
    if (controller == nullptr) {
      return;
    }

    const bool gamepad_allowed =
        allow_motion_update && (command_ingress == nullptr || command_ingress->allowGamepadMotion());

    updateControllerDerivedState(*controller, state);
    if (gamepad_allowed) {
      robot.setMotionIntent(makeControllerMotionIntent(*controller, state));
    } else if (allow_motion_update && command_ingress != nullptr && !command_ingress->allowGamepadMotion()) {
      // Scenario owns intent; do not overwrite with gamepad or idle.
    } else {
      robot.setMotionIntent(makeMotionIntent(RobotMode::SAFE_IDLE, state.gait, state.walk_body_height_m));
    }

    bool saw_events = false;
    while (auto ev = controller->getQueue().pop()) {
      saw_events = true;
      const InteractiveButtonMappingResult event_result =
          mapInteractiveButtonEvent(*ev, state);
      if (event_result.info_log.has_value()) {
        LOG_INFO(logger, event_result.info_log.value());
      }
      executeCalibrationAction(event_result.calibration_action, logger);
    }

    if (gamepad_allowed && saw_events) {
      updateControllerDerivedState(*controller, state);
      robot.setMotionIntent(makeControllerMotionIntent(*controller, state));
    }
  };

  const auto settle_deadline = std::chrono::steady_clock::now() + control_cfg.loop_timing.stand_settling_delay;
  while (!exit_flag.load() && std::chrono::steady_clock::now() < settle_deadline) {
    if (command_ingress) {
      command_ingress->poll(robot);
    }
    process_controller_events(false);
    if (controller == nullptr) {
      if (command_ingress == nullptr || command_ingress->allowGamepadMotion()) {
        robot.setMotionIntent(makeMotionIntent(RobotMode::SAFE_IDLE, GaitType::TRIPOD, state.walk_body_height_m));
      }
    }
    else if (command_ingress == nullptr || command_ingress->allowGamepadMotion()) {
      robot.setMotionIntent(makeMotionIntent(RobotMode::SAFE_IDLE, state.gait, state.walk_body_height_m));
    }
    publishCommandAuthority();
    maybeLogControllerProbe();
    std::this_thread::sleep_for(refresh_period);
  }

  while (!exit_flag.load()) {
    if (command_ingress) {
      command_ingress->poll(robot);
    }
    if (controller != nullptr) {
      process_controller_events(true);
      maybeLogControllerProbe();
    } else if (command_ingress == nullptr || command_ingress->allowGamepadMotion()) {
      // With no controller attached, keep the robot in a neutral hold instead of
      // forcing a walk cycle that can fight the estimator/fusion stack.
      robot.setMotionIntent(makeMotionIntent(RobotMode::SAFE_IDLE, state.gait, state.walk_body_height_m));
    }
    publishCommandAuthority();

    std::this_thread::sleep_for(refresh_period);
  }

  if (command_listener) {
    command_listener->stop();
  }
  if (command_ingress) {
    command_ingress->stopScenario(robot);
  }

  if (controller != nullptr) {
    controller->stop();
  }

  return 0;
}
