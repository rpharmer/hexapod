#ifndef MODE_RUNNERS_HPP
#define MODE_RUNNERS_HPP

#include <atomic>
#include <memory>

#include "cli_options.hpp"
#include "control_config.hpp"
#include "logger.hpp"
#include "robot_control.hpp"

class ScenarioRunner
{
public:
  int run(RobotControl& robot, const CliOptions& options, const std::shared_ptr<logging::AsyncLogger>& logger) const;
};

class InteractiveRunner
{
public:
  int run(RobotControl& robot,
          const CliOptions& options,
          const control_config::ControlConfig& control_cfg,
          const std::shared_ptr<logging::AsyncLogger>& logger,
          const std::atomic<bool>& exit_flag) const;
};

bool loadNativeFusionScenario(const std::string& path, ScenarioDefinition& scenario, std::string& error);

int runNativeFusionScenario(std::unique_ptr<IHardwareBridge> hardware,
                            const ScenarioDefinition& scenario,
                            native_completed_state::Timing timing,
                            control_config::ControlConfig config,
                            const std::shared_ptr<logging::AsyncLogger>& logger,
                            const std::atomic<bool>& exit_flag);

#endif // MODE_RUNNERS_HPP
