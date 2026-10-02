#include "cli_options.hpp"

#include <cstdlib>

bool parseCliOptions(int argc, char** argv, CliOptions& out, std::string& error)
{
  const auto consumeRequiredValue = [&](int& index, const std::string& option, const std::string& reason) -> const char* {
    if (index + 1 >= argc || std::string(argv[index + 1]).rfind("--", 0) == 0) {
      error = option + " requires " + reason;
      return nullptr;
    }
    return argv[++index];
  };
  const auto consumeDoubleValue = [&](int& index,
                                      const std::string& option,
                                      const std::string& reason,
                                      double& parsed) -> bool {
    const char* value = consumeRequiredValue(index, option, reason);
    if (value == nullptr) {
      return false;
    }
    char* end = nullptr;
    const double converted = std::strtod(value, &end);
    if (end == value || (end != nullptr && *end != '\0')) {
      error = option + " requires " + reason;
      return false;
    }
    parsed = converted;
    return true;
  };

  const auto consumeIntValue = [&](int& index,
                                   const std::string& option,
                                   const std::string& reason,
                                   int& parsed) -> bool {
    double as_double = 0.0;
    if (!consumeDoubleValue(index, option, reason, as_double)) {
      return false;
    }
    if (static_cast<int>(as_double) != as_double) {
      error = option + " requires " + reason;
      return false;
    }
    parsed = static_cast<int>(as_double);
    return true;
  };

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--config") {
      const char* value = consumeRequiredValue(i, arg, "a file path");
      if (value == nullptr) {
        return false;
      }
      out.configFile = value;
    } else if (arg == "--scenario") {
      const char* value = consumeRequiredValue(i, arg, "a file path");
      if (value == nullptr) {
        return false;
      }
      out.scenarioFile = value;
      out.mode = ServerMode::Scenario;
    } else if (arg == "--scenario-strict") {
      out.scenarioValidationMode = ScenarioDriver::ValidationMode::Strict;
    } else if (arg == "--scenario-lint") {
      out.lintScenarioOnly = true;
      out.scenarioValidationMode = ScenarioDriver::ValidationMode::Strict;
      out.mode = ServerMode::Scenario;
    } else if (arg == "--xbox-device" || arg == "--controller-device") {
      const char* value = consumeRequiredValue(i, arg, "a device path");
      if (value == nullptr) {
        return false;
      }
      out.controllerDevice = value;
    } else if (arg == "--log-file") {
      if (i + 1 >= argc || std::string(argv[i + 1]).rfind("--", 0) == 0) {
        error = "--log-file requires a file path";
        return false;
      }
      out.logFilePath = argv[++i];
    } else if (arg == "--console-only") {
      out.consoleOnlyLogging = true;
    } else if (arg == "--trace-control-loop") {
      out.traceControlLoop = true;
    } else if (arg == "--arm-servos-after-first-target") {
      out.armServosAfterFirstTarget = true;
    } else if (arg == "--operator-arm-async") {
      out.operatorArmAsync = true;
    } else if (arg == "--hardware-clock-bound-us") {
      if (!consumeIntValue(i, arg, "a measured clock-error bound in microseconds",
                           out.hardwareClockBoundUs)) return false;
    } else if (arg == "--hardware-link") {
      const char* value = consumeRequiredValue(i, arg, "usb, tcp-loopback, wifi, or wifi-async");
      if (value == nullptr) {
        return false;
      }
      out.hardwareLink = value;
    } else if (arg == "--hardware-port") {
      int value = 0;
      if (!consumeIntValue(i, arg, "an integer TCP port", value)) {
        return false;
      }
      out.hardwarePort = value;
    } else if (arg == "--hardware-host") {
      const char* value = consumeRequiredValue(i, arg, "the bridge IPv4 address");
      if (value == nullptr) return false;
      out.hardwareHost = value;
    } else if (arg == "--hardware-ca-file") {
      const char* value = consumeRequiredValue(i, arg, "a CA PEM file");
      if (value == nullptr) return false;
      out.hardwareCaFile = value;
    } else if (arg == "--hardware-client-cert") {
      const char* value = consumeRequiredValue(i, arg, "a client certificate PEM file");
      if (value == nullptr) return false;
      out.hardwareClientCertFile = value;
    } else if (arg == "--hardware-client-key") {
      const char* value = consumeRequiredValue(i, arg, "a client private key PEM file");
      if (value == nullptr) return false;
      out.hardwareClientKeyFile = value;
    } else if (arg == "--telemetry-enable") {
      out.telemetryEnabledOverride = true;
    } else if (arg == "--telemetry-disable") {
      out.telemetryEnabledOverride = false;
    } else if (arg == "--telemetry-host") {
      const char* value = consumeRequiredValue(i, arg, "a host");
      if (value == nullptr) {
        return false;
      }
      out.telemetryHostOverride = std::string(value);
    } else if (arg == "--telemetry-port") {
      int value = 0;
      if (!consumeIntValue(i, arg, "an integer port", value)) {
        return false;
      }
      out.telemetryPortOverride = value;
    } else if (arg == "--telemetry-publish-hz") {
      double value = 0.0;
      if (!consumeDoubleValue(i, arg, "a numeric Hz value", value)) {
        return false;
      }
      out.telemetryPublishRateHzOverride = value;
    } else if (arg == "--telemetry-geometry-resend-sec") {
      double value = 0.0;
      if (!consumeDoubleValue(i, arg, "a numeric seconds value", value)) {
        return false;
      }
      out.telemetryGeometryResendIntervalSecOverride = value;
    } else if (arg == "--command-enable") {
      out.commandEnabledOverride = true;
    } else if (arg == "--command-disable") {
      out.commandEnabledOverride = false;
    } else if (arg == "--command-host") {
      const char* value = consumeRequiredValue(i, arg, "a host");
      if (value == nullptr) {
        return false;
      }
      out.commandHostOverride = std::string(value);
    } else if (arg == "--command-port") {
      int value = 0;
      if (!consumeIntValue(i, arg, "an integer port", value)) {
        return false;
      }
      out.commandPortOverride = value;
    } else if (arg == "--command-scenarios-dir") {
      const char* value = consumeRequiredValue(i, arg, "a directory path");
      if (value == nullptr) {
        return false;
      }
      out.commandScenariosDirOverride = std::string(value);
    } else if (arg == "--investigation-disable-terrain-stance-bias") {
      out.investigationDisableTerrainStanceBiasOverride = true;
    } else if (arg == "--investigation-disable-terrain-swing-clearance") {
      out.investigationDisableTerrainSwingClearanceOverride = true;
    } else if (arg == "--investigation-disable-terrain-swing-xy-nudge") {
      out.investigationDisableTerrainSwingXYNudgeOverride = true;
    } else if (arg == "--investigation-disable-stance-tilt-leveling") {
      out.investigationDisableStanceTiltLevelingOverride = true;
    } else if (arg == "--investigation-suppress-fusion-corrections") {
      out.investigationSuppressFusionCorrectionsOverride = true;
    } else if (arg == "--investigation-emit-fusion-corrections") {
      out.investigationSuppressFusionCorrectionsOverride = false;
    } else if (arg == "--investigation-suppress-fusion-resets") {
      out.investigationSuppressFusionResetsOverride = true;
    } else {
      if (arg.rfind("--", 0) == 0) {
        error = "Unknown option: " + arg;
      } else {
        error = "Unexpected positional argument: " + arg;
      }
      return false;
    }
  }

  if (out.mode == ServerMode::Scenario && out.scenarioFile.empty()) {
    error = "scenario mode selected but no --scenario <file> provided";
    return false;
  }

  if (out.hardwareLink != "usb" && out.hardwareLink != "tcp-loopback" &&
      out.hardwareLink != "wifi" && out.hardwareLink != "wifi-async") {
    error = "--hardware-link must be usb, tcp-loopback, wifi, or wifi-async";
    return false;
  }
  const bool wifi_options = !out.hardwareHost.empty() || !out.hardwareCaFile.empty() ||
      !out.hardwareClientCertFile.empty() || !out.hardwareClientKeyFile.empty();
  if (out.hardwareLink == "usb" && (out.hardwarePort.has_value() || wifi_options)) {
    error = "hardware network options require --hardware-link wifi or tcp-loopback";
    return false;
  }
  if (out.hardwareLink == "tcp-loopback" &&
      (!out.hardwarePort.has_value() || *out.hardwarePort < 1 || *out.hardwarePort > 65535 ||
       wifi_options)) {
    error = "--hardware-link tcp-loopback requires --hardware-port in 1..65535";
    return false;
  }
  if ((out.hardwareLink == "wifi" || out.hardwareLink == "wifi-async") &&
      (!out.hardwarePort.has_value() || *out.hardwarePort < 1 || *out.hardwarePort > 65535 ||
       out.hardwareHost.empty() || out.hardwareCaFile.empty() ||
       out.hardwareClientCertFile.empty() || out.hardwareClientKeyFile.empty())) {
    error = "Wi-Fi hardware link requires --hardware-host, --hardware-port, "
            "--hardware-ca-file, --hardware-client-cert, and --hardware-client-key";
    return false;
  }
  if (out.hardwareLink == "wifi-async" &&
      (!out.operatorArmAsync || out.armServosAfterFirstTarget ||
       out.hardwareClockBoundUs < 1 || out.hardwareClockBoundUs > 50'000)) {
    error = "wifi-async requires --operator-arm-async and a measured "
            "--hardware-clock-bound-us in 1..50000; do not combine legacy arming";
    return false;
  }
  if (out.hardwareLink != "wifi-async" &&
      (out.operatorArmAsync || out.hardwareClockBoundUs != 0)) {
    error = "async operator-arm and clock-bound options require wifi-async";
    return false;
  }

  return true;
}
