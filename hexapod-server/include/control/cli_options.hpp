#ifndef CLI_OPTIONS_HPP
#define CLI_OPTIONS_HPP

#include <optional>
#include <string>

#include "scenario_driver.hpp"

enum class ServerMode
{
  Interactive,
  Scenario,
};

struct CliOptions
{
  ServerMode mode{ServerMode::Interactive};
  ScenarioDriver::ValidationMode scenarioValidationMode{ScenarioDriver::ValidationMode::Permissive};
  bool lintScenarioOnly{false};
  std::string configFile{"config.txt"};
  std::string scenarioFile;
  std::string controllerDevice;
  std::string logFilePath;
  bool consoleOnlyLogging{false};
  bool traceControlLoop{false};
  bool armServosAfterFirstTarget{false};
  bool operatorArmAsync{false};
  int hardwareClockBoundUs{0};
  std::string hardwareLink{"usb"};
  std::optional<int> hardwarePort;
  std::string hardwareHost;
  std::string hardwareCaFile;
  std::string hardwareClientCertFile;
  std::string hardwareClientKeyFile;
  std::optional<bool> telemetryEnabledOverride;
  std::optional<std::string> telemetryHostOverride;
  std::optional<int> telemetryPortOverride;
  std::optional<double> telemetryPublishRateHzOverride;
  std::optional<double> telemetryGeometryResendIntervalSecOverride;
  std::optional<bool> commandEnabledOverride;
  std::optional<std::string> commandHostOverride;
  std::optional<int> commandPortOverride;
  std::optional<std::string> commandScenariosDirOverride;
  std::optional<bool> investigationDisableTerrainStanceBiasOverride;
  std::optional<bool> investigationDisableTerrainSwingClearanceOverride;
  std::optional<bool> investigationDisableTerrainSwingXYNudgeOverride;
  std::optional<bool> investigationDisableStanceTiltLevelingOverride;
  std::optional<bool> investigationSuppressFusionCorrectionsOverride;
  std::optional<bool> investigationSuppressFusionResetsOverride;
};

bool parseCliOptions(int argc, char** argv, CliOptions& out, std::string& error);

#endif // CLI_OPTIONS_HPP
