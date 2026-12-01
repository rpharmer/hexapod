#ifndef FIRMWARE_CONTEXT_HPP
#define FIRMWARE_CONTEXT_HPP

#include "hexapod-client.hpp"
#include "client_link.hpp"
#include "framing.hpp"
#include "protocol_ids.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

inline constexpr int64_t kTargetWatchdogTimeoutUs = 250'000;

struct BenchNeutralState {
  bool enabled{false};
  bool primed{false};
  uint8_t stage{0};
  int64_t startedUs{0};
  int64_t changedUs{0};
};

struct TargetWatchdogState {
  bool enabled{false};
  bool hasTarget{false};
  bool faultLatched{false};
  int64_t lastTargetUs{0};
  int64_t commandReceivedUs{0};
};

#ifndef HEXAPOD_CLIENT_HOST_TEST

#include "servo2040.hpp"
#include "button.hpp"
#include "analog.hpp"
#include "analogmux.hpp"
#include "serialCommsClient.hpp"

using namespace plasma;
using namespace servo;

struct FirmwareContext {
  Analog sen_adc{servo2040::SHARED_ADC};
  Analog vol_adc{servo2040::SHARED_ADC, servo2040::VOLTAGE_GAIN};
  Analog cur_adc{servo2040::SHARED_ADC, servo2040::CURRENT_GAIN,
                 servo2040::SHUNT_RESISTOR, servo2040::CURRENT_OFFSET};

  AnalogMux mux{servo2040::ADC_ADDR_0, servo2040::ADC_ADDR_1, servo2040::ADC_ADDR_2,
                PIN_UNUSED, servo2040::SHARED_ADC};

  static constexpr int START_PIN = servo2040::SERVO_1;
  static constexpr int END_PIN = servo2040::SERVO_18;
  static constexpr int NUM_SERVOS = (END_PIN - START_PIN) + 1;
  static constexpr std::size_t NUM_LEDS = servo2040::NUM_LEDS;

  float minmaxCalibrations[kProtocolJointCount][kProtocolCalibrationPairsPerJoint] =
    {{1031, 2088}, {1003, 2016}, {958, 1990}, {941, 2022}, {986, 2039}, {958, 1988},
     {1007, 2048}, {976, 2019}, {1057, 2090}, {993, 2015}, {1011, 2013}, {956, 2000},
     {1040, 2055}, {983, 2057}, {959, 1995}, {1031, 1998}, {951, 1978}, {1035, 2027}};

  ServoCluster servos{pio0, 0, START_PIN, NUM_SERVOS};
  BenchNeutralState benchNeutral{};
  std::array<float, kProtocolJointCount> jointTargetPositionsRad{};
  uint8_t requestedCapabilities{0};
  bool softwareAngleFeedbackEstimatorEnabled{false};
  ClientLinkOwnership linkOwnership{};
  TargetWatchdogState targetWatchdog{};
  bool benchSingleServoMode{false};
  int benchServoIndex{-1};
  float benchInitialAngleRad{0.0f};
  bool benchServoPairMode{false};
  std::array<int, 2> benchPairIndices{{-1, -1}};
  std::array<float, 2> benchPairInitialAnglesRad{};
  SerialCommsClient serial{};
  WS2812 led_bar{servo2040::NUM_LEDS, pio1, 0, servo2040::LED_DATA};
  Button user_sw{servo2040::USER_SW};

  HexapodState state{HexapodState::OFF};
};

#else

namespace servo2040 {
constexpr int SENSOR_1_ADDR = 0;
constexpr int CURRENT_SENSE_ADDR = 10;
constexpr int VOLTAGE_SENSE_ADDR = 11;
constexpr std::size_t NUM_LEDS = kProtocolLedCount;
}

inline void gpio_put_masked(uint32_t, uint32_t) {}

struct Calibration {
  float first{0.0f};
  float last{0.0f};
  float first_value{0.0f};
  float last_value{0.0f};

  void apply_two_pairs(float first_pulse, float last_pulse,
                       float min_value, float max_value)
  {
    first = first_pulse;
    last = last_pulse;
    first_value = min_value;
    last_value = max_value;
  }

  float first_pulse() const { return first; }
  float last_pulse() const { return last; }
};

struct ServoCluster {
  std::array<float, kProtocolJointCount> values{};
  std::array<uint8_t, kProtocolJointCount> enabled{};
  std::array<Calibration, kProtocolJointCount> calibrations{};
  std::size_t loadCalls{0};

  void value(int idx, float val, bool load_now = true) {
    values[static_cast<std::size_t>(idx)] = val;
    enabled[static_cast<std::size_t>(idx)] = 1;
    if(load_now)
      load();
  }
  void load() { ++loadCalls; }
  float value(int idx) const { return values[static_cast<std::size_t>(idx)]; }
  Calibration& calibration(int idx) { return calibrations[static_cast<std::size_t>(idx)]; }

  void enable(int idx) { enabled[static_cast<std::size_t>(idx)] = 1; }
  void disable(int idx, bool = true) { enabled[static_cast<std::size_t>(idx)] = 0; }
  bool is_enabled(int idx) const { return enabled[static_cast<std::size_t>(idx)] != 0; }

  void all_to_mid()
  {
    for(float& value_ref : values)
      value_ref = 0.0f;
  }

  void disable_all()
  {
    for(uint8_t& enabled_ref : enabled)
      enabled_ref = 0;
  }

  void enable_all()
  {
    for(uint8_t& enabled_ref : enabled)
      enabled_ref = 1;
  }
};

struct Analog {
  float voltage{0.0f};
  float current{0.0f};

  float read_voltage() const { return voltage; }
  float read_current() const { return current; }
};

struct AnalogMux {
  int selected{-1};

  void select(int addr) { selected = addr; }
  void configure_pulls(int, bool, bool) {}
};

struct SerialCommsClient {
  struct SentPacket {
    uint16_t seq;
    uint8_t cmd;
    std::vector<uint8_t> payload;
    ClientPort port;
  };

  std::vector<SentPacket> sent_packets{};
  DualPortFramer framer{};
  ClientPort reply_port{ClientPort::Usb};

  void Open() {}
  void Close() {}
  void select_reply_port(ClientPort port) { reply_port = port; }

  void send_packet_to(ClientPort port, uint16_t seq, uint8_t cmd,
                      const std::vector<uint8_t>& payload)
  {
    sent_packets.push_back(SentPacket{seq, cmd, payload, port});
  }

  void send_packet(uint16_t seq, uint8_t cmd, const std::vector<uint8_t>& payload)
  {
    send_packet_to(reply_port, seq, cmd, payload);
  }

  void feed_byte(ClientPort port, uint8_t byte) { framer.feed(port, byte); }
  bool recv_packet(DecodedPacket& packet, ClientPort& source)
  {
    return framer.take_packet(packet, source);
  }
  bool recv_packet(DecodedPacket& packet)
  {
    ClientPort source = ClientPort::Usb;
    if(!recv_packet(packet, source))
      return false;
    reply_port = source;
    return true;
  }
  void clear_receive_buffers() { framer.clear(); }
};

struct WS2812 {
  std::array<uint8_t, kProtocolLedColorsPayloadBytes> rgb{};

  void start() {}
  void clear() {}
  void set_hsv(std::size_t, float, float, float) {}
  void set_rgb(std::size_t index, float r, float g, float b)
  {
    const std::size_t offset = index * kProtocolLedColorChannels;
    rgb[offset] = static_cast<uint8_t>(r);
    rgb[offset + 1] = static_cast<uint8_t>(g);
    rgb[offset + 2] = static_cast<uint8_t>(b);
  }
};

struct Button {};

struct FirmwareContext {
  static constexpr int NUM_SERVOS = static_cast<int>(kProtocolJointCount);
  static constexpr std::size_t NUM_LEDS = servo2040::NUM_LEDS;

  Analog sen_adc{};
  Analog vol_adc{};
  Analog cur_adc{};
  AnalogMux mux{};
  float minmaxCalibrations[kProtocolJointCount][kProtocolCalibrationPairsPerJoint]{};
  ServoCluster servos{};
  BenchNeutralState benchNeutral{};
  std::array<float, kProtocolJointCount> jointTargetPositionsRad{};
  uint8_t requestedCapabilities{0};
  bool softwareAngleFeedbackEstimatorEnabled{false};
  ClientLinkOwnership linkOwnership{};
  TargetWatchdogState targetWatchdog{};
  bool benchSingleServoMode{false};
  int benchServoIndex{-1};
  float benchInitialAngleRad{0.0f};
  bool benchServoPairMode{false};
  std::array<int, 2> benchPairIndices{{-1, -1}};
  std::array<float, 2> benchPairInitialAnglesRad{};
  SerialCommsClient serial{};
  WS2812 led_bar{};
  Button user_sw{};
  HexapodState state{HexapodState::OFF};
};

#endif

inline bool benchModeActive(const FirmwareContext& ctx)
{
  return ctx.benchSingleServoMode || ctx.benchServoPairMode || ctx.benchNeutral.enabled;
}

inline bool benchNeutralMaskMatches(const FirmwareContext& ctx)
{
  for(std::size_t n = 0; n < kBenchNeutralOrder.size(); ++n)
    if(ctx.servos.is_enabled(kBenchNeutralOrder[n]) != (n < ctx.benchNeutral.stage))
      return false;
  return true;
}

inline void showBenchNeutralStopped(FirmwareContext& ctx)
{
  if(ctx.benchNeutral.enabled)
    for(std::size_t i = 0; i < FirmwareContext::NUM_LEDS; ++i)
      ctx.led_bar.set_rgb(i, 64.0f, 0.0f, 0.0f);
}

inline bool targetWatchdogAllowsOutput(const FirmwareContext& ctx)
{
  if(!ctx.targetWatchdog.enabled)
    return true;
  return ctx.targetWatchdog.hasTarget &&
         ctx.targetWatchdog.commandReceivedUs >= ctx.targetWatchdog.lastTargetUs &&
         ctx.targetWatchdog.commandReceivedUs - ctx.targetWatchdog.lastTargetUs <
           kTargetWatchdogTimeoutUs;
}

FirmwareContext& firmware();

#endif
