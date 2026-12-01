#include "hexapod-common.hpp"
#include "protocol_codec.hpp"
#include "hexapod-client.hpp"
#include "firmware_context.hpp"
#include "framing.hpp"
#include "payload_decode.hpp"

static_assert(FirmwareContext::NUM_LEDS == kProtocolLedCount,
              "Protocol LED count must match firmware LED hardware count");
constexpr bool kHardwareAngleFeedbackAvailable = false;

namespace {

void nackInvalidPayloadLength(FirmwareContext& ctx, uint16_t seq, payload::DecodeStatus)
{
  ctx.serial.send_packet(seq, NACK, {INVALID_PAYLOAD_LENGTH});
}

} // namespace

void handleSetPowerRelayCommand(FirmwareContext& ctx, uint16_t seq, const std::vector<uint8_t>& payload)
{
  uint8_t relayOpen = 0;
  if(!payload::decode_scalar_exact_or_report(payload,
                                             relayOpen,
                                             [&](payload::DecodeStatus status) {
                                               nackInvalidPayloadLength(ctx, seq, status);
                                             }))
  {
    return;
  }

  if(relayOpen == 1 && !targetWatchdogAllowsOutput(ctx))
  {
    ctx.serial.send_packet(seq, NACK, {BUSY_NOT_READY});
    return;
  }
  if(relayOpen == 1 && benchModeActive(ctx))
  {
    // Baseline mode may power the rail with all PWM off, but only after a
    // selected bench target established the unchanged 250 ms watchdog.
    const bool baseline_requested =
      (ctx.requestedCapabilities & CAPABILITY_BENCH_POWERED_BASELINE) != 0;
    bool exactly_selected = ctx.benchServoPairMode
      ? ctx.benchPairIndices[0] >= 0 && ctx.benchPairIndices[1] >= 0
      : ctx.benchServoIndex >= 0;
    for(int index = 0; index < FirmwareContext::NUM_SERVOS; ++index)
    {
      const bool expected = ctx.benchServoPairMode
        ? index == ctx.benchPairIndices[0] || index == ctx.benchPairIndices[1]
        : index == ctx.benchServoIndex;
      if(!expected)
        exactly_selected &= !ctx.servos.is_enabled(index);
      else
        exactly_selected &= ctx.servos.is_enabled(index) || baseline_requested;
    }
    if(ctx.benchNeutral.enabled)
      exactly_selected = ctx.benchNeutral.primed && benchNeutralMaskMatches(ctx);
    if(!exactly_selected)
    {
      gpio_put_masked(A0_GPIO_MASK, GPIO_LOW_MASK);
      ctx.servos.disable_all();
      ctx.targetWatchdog.hasTarget = false;
      ctx.targetWatchdog.faultLatched = true;
      showBenchNeutralStopped(ctx);
      ctx.serial.send_packet(seq, NACK, {BUSY_NOT_READY});
      return;
    }
  }
  if(relayOpen == 1)
    gpio_put_masked(A0_GPIO_MASK, GPIO_HIGH_MASK);
  else if(relayOpen == 0)
  {
    gpio_put_masked(A0_GPIO_MASK, GPIO_LOW_MASK);
    if(ctx.benchNeutral.enabled && ctx.benchNeutral.primed)
    {
      ctx.servos.disable_all();
      ctx.targetWatchdog.hasTarget = false;
      ctx.targetWatchdog.faultLatched = true;
      showBenchNeutralStopped(ctx);
    }
  }
  else
  {
    ctx.serial.send_packet(seq, NACK, {INVALID_ARGUMENT});
    return;
  }
  ctx.serial.send_packet(seq, ACK, {});
}


void handleSetServosEnabledCommand(FirmwareContext& ctx, uint16_t seq, const std::vector<uint8_t>& payload)
{
  protocol::ServoEnabled enabled{};
  if(!payload::expect_payload_or_report(payload,
                                        kProtocolServoEnablePayloadBytes,
                                        enabled,
                                        protocol::decode_servo_enabled,
                                        [&](payload::DecodeStatus status) {
                                          nackInvalidPayloadLength(ctx, seq, status);
                                        }))
  {
    return;
  }

  for(uint8_t bit : enabled)
  {
    if(benchModeActive(ctx) && bit != 0)
    {
      ctx.serial.send_packet(seq, NACK, {BUSY_NOT_READY});
      return;
    }
    if(bit != 0 && !targetWatchdogAllowsOutput(ctx))
    {
      ctx.serial.send_packet(seq, NACK, {BUSY_NOT_READY});
      return;
    }
  }

  for(int s = 0; s < FirmwareContext::NUM_SERVOS; s++)
  {
    if(enabled[static_cast<std::size_t>(s)] != 0)
      ctx.servos.enable(s);
    else
      ctx.servos.disable(s);
  }
  if(ctx.benchNeutral.enabled && ctx.benchNeutral.primed)
  {
    gpio_put_masked(A0_GPIO_MASK, GPIO_LOW_MASK);
    ctx.targetWatchdog.hasTarget = false;
    ctx.targetWatchdog.faultLatched = true;
    showBenchNeutralStopped(ctx);
  }

  ctx.serial.send_packet(seq, ACK, {});
}


void handleGetServosEnabledCommand(FirmwareContext& ctx, uint16_t seq)
{
  protocol::ServoEnabled enabled{};

  for(int s = 0; s < FirmwareContext::NUM_SERVOS; s++)
  {
    enabled[static_cast<std::size_t>(s)] = ctx.servos.is_enabled(s) ? 1 : 0;
  }

  ctx.serial.send_packet(seq, ACK, protocol::encode_servo_enabled(enabled));
}


void handleSetServosToMidCommand(FirmwareContext& ctx, uint16_t seq)
{
  if(ctx.targetWatchdog.enabled)
  {
    ctx.serial.send_packet(seq, NACK, {BUSY_NOT_READY});
    return;
  }
  ctx.servos.all_to_mid();
  for (float& position_rad : ctx.jointTargetPositionsRad) {
    position_rad = 0.0f;
  }

  ctx.serial.send_packet(seq, ACK, {});
}

void handleGetLedInfoCommand(FirmwareContext& ctx, uint16_t seq)
{
  const protocol::LedInfo info{1, static_cast<uint8_t>(kProtocolLedCount)};
  ctx.serial.send_packet(seq, ACK, protocol::encode_led_info(info));
}

void handleSetLedColorsCommand(FirmwareContext& ctx, uint16_t seq, const std::vector<uint8_t>& payload)
{
  protocol::LedColors colors{};
  if(!payload::expect_payload_or_report(payload,
                                        kProtocolLedColorsPayloadBytes,
                                        colors,
                                        protocol::decode_led_colors,
                                        [&](payload::DecodeStatus status) {
                                          nackInvalidPayloadLength(ctx, seq, status);
                                        }))
  {
    return;
  }

  // A delayed cue cannot overwrite a neutral-mode shutdown indication.
  // Permit only the same red frame so host cleanup can reinforce it.
  if(ctx.benchNeutral.enabled && ctx.targetWatchdog.faultLatched)
  {
    for(std::size_t i = 0; i < colors.size(); ++i)
      if(colors[i] != (i % 3 == 0 ? 64 : 0))
      {
        showBenchNeutralStopped(ctx);
        ctx.serial.send_packet(seq, NACK, {BUSY_NOT_READY});
        return;
      }
  }
  for(std::size_t led_index = 0; led_index < kProtocolLedCount; ++led_index)
  {
    const std::size_t offset = led_index * kProtocolLedColorChannels;
    ctx.led_bar.set_rgb(led_index,
                        static_cast<float>(colors[offset]),
                        static_cast<float>(colors[offset + 1]),
                        static_cast<float>(colors[offset + 2]));
  }

  ctx.serial.send_packet(seq, ACK, {});
}

void handleGetBenchNeutralCueInfoCommand(FirmwareContext& ctx, uint16_t seq)
{
  if(!ctx.benchNeutral.enabled || !ctx.targetWatchdog.enabled ||
     ctx.targetWatchdog.faultLatched)
  {
    ctx.serial.send_packet(seq, NACK, {BUSY_NOT_READY});
    return;
  }
  // Version, LED count, firmware-local red override on neutral shutdown.
  // Read-only: deliberately does not refresh target freshness or arm outputs.
  ctx.serial.send_packet(seq, ACK, {1, static_cast<uint8_t>(kProtocolLedCount), 1});
}


void handleHeartbeatCommand(FirmwareContext& ctx, uint16_t seq)
{
  const uint8_t granted_caps =
    (kHardwareAngleFeedbackAvailable ? CAPABILITY_ANGULAR_FEEDBACK : 0) |
    (ctx.targetWatchdog.enabled ? CAPABILITY_TARGET_WATCHDOG : 0) |
    (ctx.benchSingleServoMode ? CAPABILITY_BENCH_SINGLE_SERVO : 0) |
    (ctx.benchServoPairMode ? CAPABILITY_BENCH_SERVO_PAIR : 0) |
    (ctx.benchNeutral.enabled ? CAPABILITY_BENCH_NEUTRAL_SEQUENCE : 0) |
    CAPABILITY_SAFE_BOOT_OUTPUTS_OFF;
  const protocol::HelloAck heartbeat{PROTOCOL_VERSION, STATUS_OK, DEVICE_ID, granted_caps};
  ctx.serial.send_packet(seq, ACK, protocol::encode_hello_ack(heartbeat));
}
