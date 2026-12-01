#ifndef CLI_OPTIONS_HPP
#define CLI_OPTIONS_HPP

#include <optional>
#include <string>

#include "scenario_driver.hpp"
#include "sonar_observation.hpp"
#include "optical_flow_observation.hpp"
#include "sonar_height_aid.hpp"
#include "flow_velocity_aid.hpp"
#include "body_imu_shadow.hpp"

enum class ServerMode
{
  Interactive,
  Scenario,
};

enum class NativeFusionMode { Automatic, Legacy, Lockstep, Pipelined };

struct CliOptions
{
  ServerMode mode{ServerMode::Interactive};
  ScenarioDriver::ValidationMode scenarioValidationMode{ScenarioDriver::ValidationMode::Permissive};
  bool lintScenarioOnly{false};
  NativeFusionMode nativeFusionMode{NativeFusionMode::Automatic};
  std::string configFile{"config.txt"};
  std::string probabilisticObserveReplay;
  bool probabilisticObserveTilt99{false};
  bool probabilisticObserveInterval{false};
  bool probabilisticObserveCollect20ms{false};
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
  hexapod_bridge::sonar::Settings sonarObservation{};
  hexapod_bridge::flow::Settings opticalFlow{};
  hexapod_bridge::body_imu::Settings bodyImu{};
  server_imu::ShadowSettings bodyImuShadow{};
  server_flow::VelocityAidSettings flowVelocityAid{};
  server_sonar::HeightAidSettings sonarHeightAid{};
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
