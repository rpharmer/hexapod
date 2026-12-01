#include "mode_runners.hpp"

#include <iostream>
#include <string>
#include <utility>
#include <vector>

namespace {

int g_failures = 0;

bool expect(bool cond, const std::string& message)
{
  if (!cond) {
    std::cerr << "[FAIL] " << message << '\n';
    ++g_failures;
    return false;
  }
  return true;
}

std::vector<char*> argvFrom(std::vector<std::string>& args)
{
  std::vector<char*> argv;
  argv.reserve(args.size());
  for (auto& arg : args) {
    argv.push_back(arg.data());
  }
  return argv;
}

bool testDefaultInteractiveMode()
{
  std::vector<std::string> args{"hexapod-server"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(ok, "default CLI should parse") &&
         expect(options.mode == ServerMode::Interactive, "default mode should be interactive") &&
         expect(options.nativeFusionMode == NativeFusionMode::Automatic, "fusion selection should default to automatic") &&
         expect(!options.armServosAfterFirstTarget, "servo arming must default off");
}

void testNativeFusionOptions()
{
  for (const auto& [name, mode] : {std::pair{"legacy", NativeFusionMode::Legacy},
                                  std::pair{"lockstep", NativeFusionMode::Lockstep},
                                  std::pair{"pipelined", NativeFusionMode::Pipelined}}) {
    std::vector<std::string> args{"hexapod-server", "--scenario", "test.toml", "--native-fusion", name};
    auto argv = argvFrom(args);
    CliOptions options{};
    std::string error;
    expect(parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error) &&
           options.nativeFusionMode == mode, "explicit fusion selection should parse");
    args.insert(args.end(), {"--native-fusion", "legacy"});
    argv = argvFrom(args);
    options = {};
    expect(!parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error),
           "duplicate fusion selectors must fail");
  }
}

bool testExplicitServoArmingOption()
{
  std::vector<std::string> args{"hexapod-server", "--arm-servos-after-first-target"};
  std::vector<char*> argv = argvFrom(args);
  CliOptions options{};
  std::string error;
  return expect(parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error),
                "explicit servo-arm option should parse") &&
         expect(options.armServosAfterFirstTarget, "explicit servo-arm option should persist");
}

bool testBenchTcpLinkOptions()
{
  std::vector<std::string> args{"hexapod-server", "--hardware-link", "tcp-loopback",
                                "--hardware-port", "9871"};
  std::vector<char*> argv = argvFrom(args);
  CliOptions options{};
  std::string error;
  if (!expect(parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error),
              "bench TCP options should parse") ||
      !expect(options.hardwareLink == "tcp-loopback" && options.hardwarePort == 9871,
              "bench TCP options should persist")) {
    return false;
  }
  args = {"hexapod-server", "--hardware-link", "tcp-loopback"};
  argv = argvFrom(args);
  options = {};
  error.clear();
  if (!expect(!parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error),
              "bench TCP without port must fail")) {
    return false;
  }
  args = {"hexapod-server", "--hardware-link", "wifi"};
  argv = argvFrom(args);
  options = {};
  error.clear();
  if (!expect(!parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error),
              "remote Wi-Fi mode without mutual-TLS credentials must fail")) {
    return false;
  }
  args = {"hexapod-server", "--hardware-link", "wifi",
          "--hardware-host", "192.0.2.20", "--hardware-port", "9872",
          "--hardware-ca-file", "ca.pem", "--hardware-client-cert", "client.pem",
          "--hardware-client-key", "client.key"};
  argv = argvFrom(args);
  options = {};
  error.clear();
  return expect(parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error),
                "fully specified mutual-TLS Wi-Fi mode should parse") &&
         expect(options.hardwareLink == "wifi" && options.hardwareHost == "192.0.2.20" &&
                    options.hardwarePort == 9872 && options.hardwareCaFile == "ca.pem",
                "Wi-Fi TLS options should persist");
}

bool testScenarioModeSelection()
{
  std::vector<std::string> args{"hexapod-server", "--scenario", "scenarios/test.toml", "--scenario-strict"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(ok, "scenario CLI should parse") &&
         expect(options.mode == ServerMode::Scenario, "mode should switch to scenario") &&
         expect(options.scenarioValidationMode == ScenarioDriver::ValidationMode::Strict,
                "strict flag should select strict scenario validation");
}

bool testScenarioLintRequiresScenarioFile()
{
  std::vector<std::string> args{"hexapod-server", "--scenario-lint"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(!ok, "scenario lint without file should fail") &&
         expect(error.find("--scenario") != std::string::npos,
                "missing scenario error should mention --scenario");
}

bool testUnknownFlagFails()
{
  std::vector<std::string> args{"hexapod-server", "--bogus"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(!ok, "unknown flag should fail") &&
         expect(error.find("Unknown option") != std::string::npos,
                "unknown option error should mention Unknown option");
}

bool testPositionalArgFails()
{
  std::vector<std::string> args{"hexapod-server", "orphan-positional"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(!ok, "unexpected positional arg should fail") &&
         expect(error.find("Unexpected positional argument") != std::string::npos,
                "positional arg error should mention unexpected positional argument");
}

bool testScenarioOptionRequiresNonFlagValue()
{
  std::vector<std::string> args{"hexapod-server", "--scenario", "--scenario-strict"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(!ok, "scenario followed by another flag should fail") &&
         expect(error.find("--scenario") != std::string::npos,
                "scenario missing value error should mention --scenario");
}


bool testControllerDeviceOption()
{
  std::vector<std::string> args{"hexapod-server", "--controller-device", "/dev/input/js0"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(ok, "controller-device CLI should parse") &&
         expect(options.mode == ServerMode::Interactive,
                "controller-device alone should keep interactive mode") &&
         expect(options.controllerDevice == "/dev/input/js0",
                "controller-device should be persisted");
}

bool testXboxDeviceOptionRequiresNonFlagValue()
{
  std::vector<std::string> args{"hexapod-server", "--xbox-device", "--scenario"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(!ok, "xbox-device followed by another flag should fail") &&
         expect(error.find("--xbox-device") != std::string::npos,
                "missing xbox-device value error should mention --xbox-device");
}

bool testControllerDeviceOptionRequiresNonFlagValue()
{
  std::vector<std::string> args{"hexapod-server", "--controller-device", "--scenario"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(!ok, "controller-device followed by another flag should fail") &&
         expect(error.find("--controller-device") != std::string::npos,
                "missing controller-device value error should mention --controller-device");
}

bool testScenarioOptionRequiresValueAtEndOfArgv()
{
  std::vector<std::string> args{"hexapod-server", "--scenario"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(!ok, "scenario at end-of-argv should fail") &&
         expect(error.find("--scenario") != std::string::npos,
                "missing scenario value error should mention --scenario");
}

bool testXboxDeviceOptionRequiresValueAtEndOfArgv()
{
  std::vector<std::string> args{"hexapod-server", "--xbox-device"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(!ok, "xbox-device at end-of-argv should fail") &&
         expect(error.find("--xbox-device") != std::string::npos,
                "missing xbox-device value error should mention --xbox-device");
}

bool testControllerDeviceOptionRequiresValueAtEndOfArgv()
{
  std::vector<std::string> args{"hexapod-server", "--controller-device"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(!ok, "controller-device at end-of-argv should fail") &&
         expect(error.find("--controller-device") != std::string::npos,
                "missing controller-device value error should mention --controller-device");
}

bool testConfigOptionPersistsPath()
{
  std::vector<std::string> args{"hexapod-server", "--config", "custom-config.txt"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(ok, "config CLI should parse") &&
         expect(options.configFile == "custom-config.txt", "config path should be persisted");
}

bool testConfigOptionRequiresValue()
{
  std::vector<std::string> args{"hexapod-server", "--config", "--scenario", "scenario.toml"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(!ok, "config without explicit value should fail") &&
         expect(error.find("--config") != std::string::npos,
                "missing config value error should mention --config");
}

bool testScenarioOptionRequiresExplicitValue()
{
  std::vector<std::string> args{"hexapod-server", "--scenario", "--scenario-strict"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(!ok, "scenario without explicit value should fail") &&
         expect(error.find("--scenario") != std::string::npos,
                "missing scenario value error should mention --scenario");
}

bool testControllerDeviceOptionRequiresExplicitValue()
{
  std::vector<std::string> args{"hexapod-server", "--xbox-device", "--scenario-lint"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(!ok, "controller-device without explicit value should fail") &&
         expect(error.find("--xbox-device") != std::string::npos,
                "missing controller-device value error should mention option name");
}

bool testConfigWithScenarioAndControllerOptions()
{
  std::vector<std::string> args{"hexapod-server",
                                "--config",
                                "custom-config.txt",
                                "--scenario",
                                "scenarios/test.toml",
                                "--xbox-device",
                                "/dev/input/js2"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(ok, "config + scenario + controller CLI should parse") &&
         expect(options.mode == ServerMode::Scenario, "scenario flag should set scenario mode") &&
         expect(options.configFile == "custom-config.txt", "config path should be persisted") &&
         expect(options.scenarioFile == "scenarios/test.toml", "scenario path should be persisted") &&
         expect(options.controllerDevice == "/dev/input/js2",
                "controller device should be persisted");
}


bool testLogFileOptionPersistsPath()
{
  std::vector<std::string> args{"hexapod-server", "--log-file", "custom-app.log"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(ok, "log-file CLI should parse") &&
         expect(options.logFilePath == "custom-app.log", "log-file path should be persisted");
}

bool testConsoleOnlyOptionSetsFlag()
{
  std::vector<std::string> args{"hexapod-server", "--console-only"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(ok, "console-only CLI should parse") &&
         expect(options.consoleOnlyLogging, "console-only flag should be persisted");
}

bool testLogFileOptionRequiresValue()
{
  std::vector<std::string> args{"hexapod-server", "--log-file", "--scenario", "scenario.toml"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(!ok, "log-file without explicit value should fail") &&
         expect(error.find("--log-file") != std::string::npos,
                "missing log-file value error should mention --log-file");
}

bool testTelemetryOverrideOptions()
{
  std::vector<std::string> args{"hexapod-server",
                                "--telemetry-enable",
                                "--telemetry-host",
                                "10.0.0.2",
                                "--telemetry-port",
                                "9999",
                                "--telemetry-publish-hz",
                                "45.0",
                                "--telemetry-geometry-resend-sec",
                                "2.5"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(ok, "telemetry override options should parse") &&
         expect(options.telemetryEnabledOverride.has_value() &&
                    options.telemetryEnabledOverride.value(),
                "telemetry-enable should set override true") &&
         expect(options.telemetryHostOverride.has_value() &&
                    options.telemetryHostOverride.value() == "10.0.0.2",
                "telemetry-host should persist host override") &&
         expect(options.telemetryPortOverride.has_value() &&
                    options.telemetryPortOverride.value() == 9999,
                "telemetry-port should persist port override") &&
         expect(options.telemetryPublishRateHzOverride.has_value() &&
                    options.telemetryPublishRateHzOverride.value() == 45.0,
                "telemetry-publish-hz should persist rate override") &&
         expect(options.telemetryGeometryResendIntervalSecOverride.has_value() &&
                    options.telemetryGeometryResendIntervalSecOverride.value() == 2.5,
                "telemetry-geometry-resend-sec should persist resend override");
}

bool testTelemetryPortRequiresInteger()
{
  std::vector<std::string> args{"hexapod-server", "--telemetry-port", "not-a-port"};
  std::vector<char*> argv = argvFrom(args);

  CliOptions options{};
  std::string error;
  const bool ok = parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error);
  return expect(!ok, "telemetry-port should reject non-integer value") &&
         expect(error.find("--telemetry-port") != std::string::npos,
                "telemetry-port parse failure should mention option name");
}

} // namespace

int main()
{
  {
    auto parse=[&](std::vector<std::string> args,bool expected) {
      auto av=argvFrom(args);CliOptions options{};std::string error;
      const bool ok=parseCliOptions(static_cast<int>(av.size()),av.data(),options,error);
      expect(ok==expected,"flow CLI validation");
      if(ok)expect(options.opticalFlow.enabled() && options.opticalFlow.physics_sim,"sim flow option missing");
    };
    const std::vector<std::string> base{"server","--flow-source","physics-sim",
      "--flow-position-m","0","0",".1","--flow-axis-x","1","0","0","--flow-axis-y","0","-1","0"};
    parse(base,true);
    parse({"server","--flow-source","physics-sim"},false);
    parse({"server","--flow-host","raspberrypi"},false);
    auto invalid=base;invalid.insert(invalid.end(),{"--flow-port","0"});parse(invalid,false);
    invalid=base;invalid.insert(invalid.end(),{"--flow-host","192.168.1.21"});parse(invalid,false);
    invalid=base;invalid.insert(invalid.end(),{"--flow-axis-y","1","0","0"});parse(invalid,false);
    invalid=base;invalid.insert(invalid.end(),{"--flow-axis-x","nan","0","0"});parse(invalid,false);
    invalid=base;invalid.insert(invalid.end(),{"--flow-ca-file","ca.pem"});parse(invalid,false);
    auto velocity=base;
    velocity.insert(velocity.end(),{"--flow-velocity-shadow","--confirm-flow-calibration",
        "--flow-rotation-model","uncorrected","--flow-ground-z-m","0"});
    parse(velocity,true);
    invalid=base;invalid.push_back("--flow-velocity-aid");parse(invalid,false);
    invalid=velocity;invalid.push_back("--flow-velocity-aid");parse(invalid,false);
    invalid=base;invalid.insert(invalid.end(),{"--flow-ground-z-m","0"});parse(invalid,false);
    invalid=velocity;invalid.insert(invalid.end(),{"--flow-scale","0","1"});parse(invalid,false);
    invalid=velocity;invalid.insert(invalid.end(),{"--flow-height-std-m","nan"});parse(invalid,false);
    invalid=velocity;invalid.insert(invalid.end(),{"--flow-min-quality","0"});parse(invalid,false);
    invalid=velocity;invalid.insert(invalid.end(),{"--flow-rotation-model","already-compensated"});parse(invalid,false);
  }
  {
    std::vector<std::string> args{"server", "--sonar-host", "raspberrypi", "--sonar-ca-file", "ca",
      "--sonar-client-cert", "cert", "--sonar-client-key", "key"};
    auto argv = argvFrom(args); CliOptions options{}; std::string error;
    expect(parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error), "complete sonar options rejected");
    expect(options.sonarObservation.enabled() && options.sonarObservation.port == 9874 &&
           !options.sonarObservation.push_stream && options.hardwareLink == "usb" && !options.armServosAfterFirstTarget,
           "sonar options changed hardware/arming defaults");
    args.insert(args.end(), {"--sonar-mode", "stream"}); argv = argvFrom(args);
    expect(parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error) &&
           options.sonarObservation.push_stream, "stream sonar options rejected");
  }
  for (auto args : std::vector<std::vector<std::string>>{
      {"server", "--sonar-host", "raspberrypi"}, {"server", "--sonar-port", "9874"},
      {"server", "--sonar-port", "nan"}, {"server", "--sonar-port", "0"},
      {"server", "--sonar-client-key"}, {"server", "--sonar-mode"},
      {"server", "--sonar-mode", "stream"}, {"server", "--sonar-mode", "invalid"}}) {
    auto argv = argvFrom(args); CliOptions options{}; std::string error;
    expect(!parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error), "incomplete/invalid sonar CLI accepted");
  }
  testDefaultInteractiveMode();
  {
    std::vector<std::string> args{"server", "--sonar-source", "physics-sim",
      "--sonar-position-m", "0", "0", "0.1", "--sonar-axis", "0", "0", "-2"};
    auto argv = argvFrom(args); CliOptions options{}; std::string error;
    expect(parseCliOptions(static_cast<int>(argv.size()), argv.data(), options, error), "simulated sonar rejected");
    expect(options.sonarObservation.physics_sim && options.sonarObservation.port == 9871 &&
           options.sonarObservation.mount.beam_axis[2] == -1 &&
           options.sonarObservation.host == "127.0.0.1", "simulated sonar defaults/frame wrong");
    for (const auto extra : std::vector<std::vector<std::string>>{
        {"--sonar-host", "192.168.1.21"}, {"--sonar-mode", "stream"}, {"--sonar-ca-file", "ca"},
        {"--sonar-axis", "0", "0", "0"}, {"--sonar-position-m", "2", "0", "0"},
        {"--sonar-position-m", "nan", "0", "0"}}) {
      auto bad = args; bad.insert(bad.end(), extra.begin(), extra.end()); auto av = argvFrom(bad);
      CliOptions rejected{};
      expect(!parseCliOptions(static_cast<int>(av.size()), av.data(), rejected, error), "invalid sim sonar/mount accepted");
    }
    for (auto bad : std::vector<std::vector<std::string>>{
      {"server", "--sonar-source", "physics-sim"},
      {"server", "--sonar-position-m", "0", "0", "0"},
      {"server", "--sonar-source", "garbage"}}) {
      auto av = argvFrom(bad); CliOptions rejected{};
      expect(!parseCliOptions(static_cast<int>(av.size()), av.data(), rejected, error), "incomplete sonar mount/source accepted");
    }
  }
  testExplicitServoArmingOption();
  {
    std::vector<std::string> args{"server", "--sonar-source", "physics-sim",
      "--sonar-position-m", "0", "0", ".1", "--sonar-axis", "0", "0", "-1"};
    for (const auto extra : std::vector<std::vector<std::string>>{
      {"--sonar-height-aid"}, {"--sonar-ground-z-m", "0"}, {"--confirm-sonar-ground-return"},
      {"--sonar-height-aid", "--sonar-ground-z-m", "0"},
      {"--sonar-height-aid", "--confirm-sonar-ground-return"},
      {"--sonar-height-aid", "--sonar-ground-z-m", "nan", "--confirm-sonar-ground-return"},
      {"--sonar-height-aid", "--sonar-ground-z-m", "11", "--confirm-sonar-ground-return"}}) {
      auto bad = args; bad.insert(bad.end(), extra.begin(), extra.end()); auto av = argvFrom(bad);
      CliOptions options{}; std::string error;
      expect(!parseCliOptions(static_cast<int>(av.size()), av.data(), options, error), "unsafe height-aid CLI accepted");
    }
    args.insert(args.end(), {"--sonar-height-aid", "--sonar-ground-z-m", "0", "--confirm-sonar-ground-return"});
    auto av = argvFrom(args); CliOptions options{}; std::string error;
    expect(parseCliOptions(static_cast<int>(av.size()), av.data(), options, error) &&
           options.sonarHeightAid.enabled && options.sonarHeightAid.valid(), "explicit height aid rejected");
    args.push_back("--sonar-walk-height-aid"); av = argvFrom(args); CliOptions walking{};
    expect(parseCliOptions(static_cast<int>(av.size()), av.data(), walking, error) &&
           walking.sonarHeightAid.walking_enabled && walking.sonarHeightAid.enabled, "walking height aid rejected");
    std::vector<std::string> invalid{"server", "--sonar-walk-height-aid"};
    auto bad = argvFrom(invalid); CliOptions rejected{};
    expect(!parseCliOptions(static_cast<int>(bad.size()), bad.data(), rejected, error), "walking opt-in without parent accepted");
  }
  testBenchTcpLinkOptions();
  testNativeFusionOptions();
  testScenarioModeSelection();
  testScenarioLintRequiresScenarioFile();
  testUnknownFlagFails();
  testPositionalArgFails();
  testScenarioOptionRequiresNonFlagValue();
  testControllerDeviceOption();
  testXboxDeviceOptionRequiresNonFlagValue();
  testControllerDeviceOptionRequiresNonFlagValue();
  testScenarioOptionRequiresValueAtEndOfArgv();
  testXboxDeviceOptionRequiresValueAtEndOfArgv();
  testControllerDeviceOptionRequiresValueAtEndOfArgv();
  testConfigOptionPersistsPath();
  testConfigOptionRequiresValue();
  testScenarioOptionRequiresExplicitValue();
  testControllerDeviceOptionRequiresExplicitValue();
  testConfigWithScenarioAndControllerOptions();
  testLogFileOptionPersistsPath();
  testConsoleOnlyOptionSetsFlag();
  testLogFileOptionRequiresValue();
  testTelemetryOverrideOptions();
  testTelemetryPortRequiresInteger();
  {
    const std::vector<std::string> source{"server","--body-imu-host","raspberrypi","--body-imu-ca-file","ca",
        "--body-imu-client-cert","cert","--body-imu-client-key","key"};
    auto args=source;auto av=argvFrom(args);CliOptions options;std::string error;
    expect(parseCliOptions(int(av.size()),av.data(),options,error)&&options.bodyImu.port==9876&&!options.bodyImuShadow.enabled,
        "IMU observe-only source/defaults rejected");
    args.insert(args.end(),{"--body-imu-shadow","--confirm-body-imu-mount","--body-imu-axis-x","-1","0","0",
        "--body-imu-axis-y","0","-1","0","--body-imu-quaternion-model","sensor-to-world-wxyz",
        "--body-imu-gyro-bias-radps","0","0","0"});
    av=argvFrom(args);options={};expect(parseCliOptions(int(av.size()),av.data(),options,error)&&options.bodyImuShadow.valid(),"explicit IMU shadow rejected");
    auto combined=args;combined.insert(combined.end(),{"--relative-position-shadow","--flow-velocity-shadow","--flow-host","pi",
        "--flow-ca-file","ca","--flow-client-cert","cert","--flow-client-key","key","--flow-position-m","0","0",".1",
        "--flow-axis-x","1","0","0","--flow-axis-y","0","-1","0","--flow-ground-z-m","0","--confirm-flow-calibration",
        "--flow-rotation-model","uncorrected"});
    auto combined_argv=argvFrom(combined);CliOptions full;
    expect(parseCliOptions(int(combined_argv.size()),combined_argv.data(),full,error)&&full.bodyImuShadow.position_enabled&&
        !full.flowVelocityAid.apply_to_estimate,"complete IMU/flow/position shadow rejected or promoted");
    for(const auto extra:std::vector<std::vector<std::string>>{{"--relative-position-shadow"},{"--flow-velocity-aid"},
        {"--body-imu-axis-y","-1","0","0"},{"--body-imu-gyro-bias-radps","nan","0","0"},
        {"--body-imu-gyro-std-radps","0"},{"--body-imu-quaternion-model","inverse"},{"--body-imu-port","0"}}){
      auto bad=args;bad.insert(bad.end(),extra.begin(),extra.end());auto argv=argvFrom(bad);CliOptions rejected;
      expect(!parseCliOptions(int(argv.size()),argv.data(),rejected,error),"invalid IMU shadow/position opt-in accepted");
    }
    for(auto bad:std::vector<std::vector<std::string>>{{"server","--body-imu-host","pi"},{"server","--body-imu-shadow"},
        {"server","--relative-position-shadow"},{"server","--body-imu-axis-x","1","0","0"}}){
      auto argv=argvFrom(bad);CliOptions rejected;expect(!parseCliOptions(int(argv.size()),argv.data(),rejected,error),"orphan IMU option accepted");
    }
  }

  if (g_failures != 0) {
    std::cerr << g_failures << " test(s) failed\n";
    return 1;
  }
  return 0;
}
