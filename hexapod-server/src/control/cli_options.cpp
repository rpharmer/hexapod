#include "cli_options.hpp"

#include <cstdlib>

bool parseCliOptions(int argc, char** argv, CliOptions& out, std::string& error)
{
  bool sonar_option_seen = false;
  bool flow_seen=false, flow_port_seen=false, flow_position_seen=false, flow_x_seen=false, flow_y_seen=false;
  bool flow_aid_seen=false,flow_shadow_seen=false,flow_aid_options=false;
  bool imu_seen=false,imu_x_seen=false,imu_y_seen=false,imu_shadow_options=false;
  bool sonar_position_seen = false, sonar_axis_seen = false, sonar_port_seen = false;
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
    } else if (arg == "--probabilistic-observe-interval") {
      if(out.probabilisticObserveInterval){error="duplicate probabilistic interval option";return false;}
      out.probabilisticObserveInterval=true;
    } else if (arg == "--probabilistic-observe-collect-20ms") {
      if(out.probabilisticObserveCollect20ms){error="duplicate probabilistic collection option";return false;}
      out.probabilisticObserveCollect20ms=true;
    } else if (arg == "--probabilistic-observe-tilt99") {
      if(out.probabilisticObserveTilt99){error="duplicate probabilistic tilt option";return false;}
      out.probabilisticObserveTilt99=true;
    } else if (arg == "--probabilistic-observe-replay") {
      const char* value=consumeRequiredValue(i,arg,"a public inputs.json path");
      if(!value)return false;
      if(!out.probabilisticObserveReplay.empty()){error="duplicate probabilistic replay option";return false;}
      out.probabilisticObserveReplay=value;
    } else if (arg == "--native-fusion") {
      const char* value = consumeRequiredValue(i, arg, "legacy, lockstep or pipelined");
      if (!value) return false;
      if (out.nativeFusionMode != NativeFusionMode::Automatic) {error="duplicate native fusion option";return false;}
      const std::string mode{value};
      if (mode=="legacy") out.nativeFusionMode=NativeFusionMode::Legacy;
      else if (mode=="lockstep") out.nativeFusionMode=NativeFusionMode::Lockstep;
      else if (mode=="pipelined") out.nativeFusionMode=NativeFusionMode::Pipelined;
      else {error="--native-fusion requires legacy, lockstep or pipelined";return false;}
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
    } else if (arg == "--body-imu-host" || arg == "--body-imu-ca-file" || arg == "--body-imu-client-cert" || arg == "--body-imu-client-key") {
      imu_seen=true;const char* value=consumeRequiredValue(i,arg,"a value");if(!value)return false;
      if(arg=="--body-imu-host")out.bodyImu.host=value;
      else if(arg=="--body-imu-ca-file")out.bodyImu.ca=value;
      else if(arg=="--body-imu-client-cert")out.bodyImu.cert=value;
      else out.bodyImu.key=value;
    } else if (arg == "--body-imu-port") {
      imu_seen=true;const char* value=consumeRequiredValue(i,arg,"an integer port");if(!value)return false;
      char* end=nullptr;long number=std::strtol(value,&end,10);
      if(!*value||*end||number<1||number>65535){error="invalid IMU port";return false;}
      out.bodyImu.port=uint16_t(number);
    } else if (arg == "--body-imu-shadow") {
      out.bodyImuShadow.enabled=true;
    } else if (arg == "--relative-position-shadow") {
      out.bodyImuShadow.position_enabled=true;
    } else if (arg == "--confirm-body-imu-mount") {
      imu_shadow_options=true;out.bodyImuShadow.mount_confirmed=true;
    } else if (arg == "--body-imu-quaternion-model") {
      imu_shadow_options=true;const char* value=consumeRequiredValue(i,arg,"sensor-to-world-wxyz");if(!value)return false;
      if(std::string(value)!="sensor-to-world-wxyz"){error="unsupported IMU quaternion convention";return false;}
      out.bodyImuShadow.quaternion_model_confirmed=true;
    } else if (arg == "--body-imu-axis-x" || arg == "--body-imu-axis-y" || arg == "--body-imu-gyro-bias-radps") {
      imu_shadow_options=true;
      auto& values=arg=="--body-imu-axis-x"?out.bodyImuShadow.x:arg=="--body-imu-axis-y"?out.bodyImuShadow.y:out.bodyImuShadow.gyro_bias_body_radps;
      for(auto& value:values)if(!consumeDoubleValue(i,arg,"three finite components",value))return false;
      if(arg=="--body-imu-axis-x")imu_x_seen=true;
      else if(arg=="--body-imu-axis-y")imu_y_seen=true;
      else out.bodyImuShadow.bias_set=true;
    } else if (arg == "--body-imu-gyro-std-radps") {
      imu_shadow_options=true;
      if(!consumeDoubleValue(i,arg,"declared gyro standard deviation",out.bodyImuShadow.gyro_std_radps))return false;
    } else if (arg == "--flow-velocity-aid" || arg == "--flow-velocity-shadow") {
      out.flowVelocityAid.enabled=true;
      if(arg=="--flow-velocity-aid"){flow_aid_seen=true;out.flowVelocityAid.apply_to_estimate=true;}
      else flow_shadow_seen=true;
    } else if (arg == "--confirm-flow-calibration") {
      flow_aid_options=true;out.flowVelocityAid.calibration_confirmed=true;
    } else if (arg == "--flow-rotation-model") {
      flow_aid_options=true;
      const char* value=consumeRequiredValue(i,arg,"uncorrected");if(!value)return false;
      if(std::string(value)!="uncorrected"){error="only explicitly uncorrected-image flow is supported";return false;}
      out.flowVelocityAid.rotation_model_confirmed=true;
    } else if (arg == "--flow-ground-z-m" || arg == "--flow-range-offset-m" ||
               arg == "--flow-std-at-1m-mps" || arg == "--flow-height-std-m" ||
               arg == "--flow-gyro-std-radps" || arg == "--flow-base-std-mps") {
      flow_aid_options=true;
      double* value=arg=="--flow-ground-z-m"?&out.flowVelocityAid.ground_z_m:
        arg=="--flow-range-offset-m"?&out.flowVelocityAid.range_offset_m:
        arg=="--flow-std-at-1m-mps"?&out.flowVelocityAid.flow_std_at_1m_mps:
        arg=="--flow-height-std-m"?&out.flowVelocityAid.height_std_m:
        arg=="--flow-gyro-std-radps"?&out.flowVelocityAid.gyro_std_radps:&out.flowVelocityAid.base_std_mps;
      if(!consumeDoubleValue(i,arg,"a finite value",*value))return false;
      if(!std::isfinite(*value)){error="nonfinite flow aiding setting";return false;}
      if(arg=="--flow-ground-z-m")out.flowVelocityAid.ground_reference_set=true;
    } else if (arg == "--flow-scale") {
      flow_aid_options=true;
      for(auto& value:out.flowVelocityAid.scale)
        if(!consumeDoubleValue(i,arg,"two signed calibration scales",value))return false;
    } else if (arg == "--flow-min-quality") {
      flow_aid_options=true;
      const char* value=consumeRequiredValue(i,arg,"an integer in 1..255");if(!value)return false;
      char* end=nullptr;const long parsed=std::strtol(value,&end,10);
      if(!*value||*end||parsed<1||parsed>255){error="invalid flow quality";return false;}
      out.flowVelocityAid.minimum_quality=uint8_t(parsed);
    } else if (arg == "--flow-host" || arg == "--flow-ca-file" ||
               arg == "--flow-client-cert" || arg == "--flow-client-key") {
      flow_seen=true; const char* value=consumeRequiredValue(i,arg,"a value"); if(!value)return false;
      if(arg=="--flow-host")out.opticalFlow.host=value;
      else if(arg=="--flow-ca-file")out.opticalFlow.ca=value;
      else if(arg=="--flow-client-cert")out.opticalFlow.cert=value;
      else out.opticalFlow.key=value;
    } else if (arg == "--flow-source") {
      flow_seen=true; const char* value=consumeRequiredValue(i,arg,"physical or physics-sim"); if(!value)return false;
      if(std::string(value)!="physical" && std::string(value)!="physics-sim"){error="invalid flow source";return false;}
      out.opticalFlow.physics_sim=std::string(value)=="physics-sim";
    } else if (arg == "--flow-port") {
      flow_seen=flow_port_seen=true; const char* value=consumeRequiredValue(i,arg,"a port"); if(!value)return false;
      char* end=nullptr; const long p=std::strtol(value,&end,10);
      if(!*value||*end||p<1||p>65535){error="invalid flow port";return false;}
      out.opticalFlow.port=uint16_t(p);
    } else if (arg == "--flow-position-m" || arg == "--flow-axis-x" || arg == "--flow-axis-y") {
      flow_seen=true;
      auto& values=arg=="--flow-position-m"?out.opticalFlow.mount.position_m:
          arg=="--flow-axis-x"?out.opticalFlow.mount.x:out.opticalFlow.mount.y;
      for(auto& c:values) {
        const char* value=consumeRequiredValue(i,arg,"three finite components"); if(!value)return false;
        char* end=nullptr;c=std::strtod(value,&end);
        if(!*value||*end||!std::isfinite(c)){error="invalid flow mount component";return false;}
      }
      if(arg=="--flow-position-m")flow_position_seen=true;
      else if(arg=="--flow-axis-x")flow_x_seen=true;else flow_y_seen=true;
    } else if (arg == "--sonar-host" || arg == "--sonar-ca-file" ||
               arg == "--sonar-client-cert" || arg == "--sonar-client-key") {
      sonar_option_seen = true;
      const char* value = consumeRequiredValue(i, arg, "a value");
      if (!value) return false;
      if (arg == "--sonar-host") out.sonarObservation.host = value;
      else if (arg == "--sonar-ca-file") out.sonarObservation.ca = value;
      else if (arg == "--sonar-client-cert") out.sonarObservation.cert = value;
      else out.sonarObservation.key = value;
    } else if (arg == "--sonar-height-aid") {
      out.sonarHeightAid.enabled = true;
    } else if (arg == "--sonar-walk-height-aid") {
      out.sonarHeightAid.walking_enabled = true;
    } else if (arg == "--confirm-sonar-ground-return") {
      out.sonarHeightAid.ground_return_confirmed = true;
    } else if (arg == "--sonar-ground-z-m") {
      if (!consumeDoubleValue(i, arg, "a finite ground-plane Z in metres", out.sonarHeightAid.ground_z_m)) return false;
      out.sonarHeightAid.ground_reference_set = true;
    } else if (arg == "--sonar-source") {
      sonar_option_seen = true;
      const char* value = consumeRequiredValue(i, arg, "physical or physics-sim");
      if (!value) return false;
      const std::string source = value;
      if (source != "physical" && source != "physics-sim") { error = "invalid sonar source"; return false; }
      out.sonarObservation.physics_sim = source == "physics-sim";
    } else if (arg == "--sonar-position-m" || arg == "--sonar-axis") {
      sonar_option_seen = true;
      auto& values = arg == "--sonar-position-m" ? out.sonarObservation.mount.position_m : out.sonarObservation.mount.beam_axis;
      for (auto& component : values) {
        const char* value = consumeRequiredValue(i, arg, "three finite components");
        if (!value) return false;
        char* end = nullptr; component = std::strtod(value, &end);
        if (!*value || *end || !std::isfinite(component)) { error = "invalid sonar mount component"; return false; }
      }
      if (arg == "--sonar-position-m") sonar_position_seen = true;
      else sonar_axis_seen = true;
    } else if (arg == "--sonar-mode") {
      sonar_option_seen = true;
      if (i + 1 >= argc) { error = "missing sonar mode"; return false; }
      const std::string mode = argv[++i];
      if (mode != "poll" && mode != "stream") { error = "sonar mode must be poll or stream"; return false; }
      out.sonarObservation.push_stream = mode == "stream";
    } else if (arg == "--sonar-port") {
      sonar_option_seen = true;
      sonar_port_seen = true;
      const char* value = consumeRequiredValue(i, arg, "an integer port in 1..65535");
      if (!value) return false;
      char* end = nullptr;
      const long parsed = std::strtol(value, &end, 10);
      if (!*value || *end || parsed < 1 || parsed > 65535) { error = "invalid sonar port"; return false; }
      out.sonarObservation.port = static_cast<uint16_t>(parsed);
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

  if(imu_seen&&(out.bodyImu.host.empty()||out.bodyImu.ca.empty()||out.bodyImu.cert.empty()||out.bodyImu.key.empty())){
    error="body IMU requires host, CA, client certificate and key";return false;
  }
  if(imu_shadow_options&&!out.bodyImuShadow.enabled){error="IMU mapping options require body IMU shadow";return false;}
  if(out.bodyImuShadow.enabled){
    if(!(imu_x_seen&&imu_y_seen)){error="IMU shadow requires both sensor axes";return false;}
    for(auto* axis:{&out.bodyImuShadow.x,&out.bodyImuShadow.y}){
      double norm=0;for(double value:*axis)norm+=value*value;
      if(!std::isfinite(norm)||norm<1e-12){error="invalid IMU axis";return false;}
      for(auto& value:*axis)value/=std::sqrt(norm);
    }
    if(!out.bodyImuShadow.valid()||!out.bodyImu.enabled()){
      error="IMU shadow requires complete source, mount confirmation, explicit gyro bias and quaternion model";return false;
    }
    if(out.flowVelocityAid.apply_to_estimate){error="body IMU shadow cannot enable control velocity aiding";return false;}
    if(out.flowVelocityAid.enabled&&out.opticalFlow.physics_sim){error="physical IMU shadow cannot replace simulated flow gyro";return false;}
  }
  if(out.bodyImuShadow.position_enabled&&(!out.bodyImuShadow.enabled||!out.flowVelocityAid.enabled||out.flowVelocityAid.apply_to_estimate)){
    error="relative position shadow requires body IMU shadow and flow velocity shadow";return false;
  }
  auto& flow=out.opticalFlow;
  if((flow_position_seen||flow_x_seen||flow_y_seen) && !(flow_position_seen&&flow_x_seen&&flow_y_seen)) {
    error="flow mount requires position and both sensor axes";return false;
  }
  if(flow_position_seen) {
    for(auto* axis:{&flow.mount.x,&flow.mount.y}) {
      double norm=0;for(double c:*axis)norm+=c*c;
      if(!std::isfinite(norm)||norm<1e-12){error="invalid flow axis";return false;}
      for(auto& c:*axis)c/=std::sqrt(norm);
    }
    flow.mount.configured=true;
    if(!hexapod_bridge::flow::valid_mount(flow.mount)){error="flow axes must be orthogonal and origin bounded";return false;}
  }
  if(flow.physics_sim) {
    if(flow.host.empty())flow.host="127.0.0.1";
    if(!flow_port_seen)flow.port=9871;
    if(flow.host!="127.0.0.1"||!flow.ca.empty()||!flow.cert.empty()||!flow.key.empty()||!flow.mount.configured) {
      error="simulated flow requires explicit mount, loopback and no TLS";return false;
    }
  } else if(flow_seen && (flow.host.empty()||flow.ca.empty()||flow.cert.empty()||flow.key.empty())) {
    error="physical flow requires host, CA, client certificate and key";return false;
  }
  if(flow_aid_seen&&flow_shadow_seen){error="choose flow shadow or aiding, not both";return false;}
  if(flow_aid_options&&!out.flowVelocityAid.enabled){error="flow fusion settings require shadow or aid";return false;}
  if(out.flowVelocityAid.enabled&&(!out.flowVelocityAid.valid()||!flow.enabled()||!flow.mount.configured)){
    error="flow velocity requires source/mount, explicit ground Z, calibration confirmation and uncorrected rotation model";
    return false;
  }
  auto& sonar = out.sonarObservation;
  if (sonar_position_seen != sonar_axis_seen) { error = "sonar mount requires both position and beam axis"; return false; }
  if (sonar_position_seen) {
    double norm = 0;
    for (const auto v : sonar.mount.beam_axis) norm += v * v;
    if (!std::isfinite(norm) || norm < 1e-12) { error = "invalid sonar beam axis"; return false; }
    for (auto& v : sonar.mount.beam_axis) v /= std::sqrt(norm);
    sonar.mount.configured = true;
    if (!hexapod_bridge::sonar::valid_mount(sonar.mount)) { error = "invalid sonar mount"; return false; }
  }
  const auto& aid = out.sonarHeightAid;
  if (aid.walking_enabled && !aid.enabled) {
    error = "--sonar-walk-height-aid requires --sonar-height-aid"; return false;
  }
  if ((aid.ground_reference_set || aid.ground_return_confirmed) && !aid.enabled) {
    error = "sonar ground-reference options require --sonar-height-aid"; return false;
  }
  if (aid.enabled && (!aid.valid() || !sonar.mount.configured)) {
    error = "sonar height aid requires explicit mount, --sonar-ground-z-m and --confirm-sonar-ground-return"; return false;
  }
  if (sonar.physics_sim) {
    if (sonar.host.empty()) sonar.host = "127.0.0.1";
    if (!sonar_port_seen) sonar.port = 9871;
    if (sonar.host != "127.0.0.1" || !sonar.ca.empty() || !sonar.cert.empty() ||
        !sonar.key.empty() || sonar.push_stream || !sonar.mount.configured) {
      error = "physics-sim sonar requires explicit mount, loopback, poll mode and no TLS options"; return false;
    }
    return true;
  }
  if ((sonar_option_seen || !sonar.host.empty() || !sonar.ca.empty() || !sonar.cert.empty() ||
       !sonar.key.empty() || sonar.port != 9874) &&
      (sonar.host.empty() || sonar.ca.empty() || sonar.cert.empty() || sonar.key.empty())) {
    error = "sonar observation requires --sonar-host, --sonar-ca-file, --sonar-client-cert and --sonar-client-key";
    return false;
  }
  if (aid.enabled && !sonar.enabled()) {
    error = "sonar height aid requires an explicit sonar source"; return false;
  }
  return true;
}
