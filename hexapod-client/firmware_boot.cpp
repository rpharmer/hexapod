#ifndef HEXAPOD_CLIENT_HOST_TEST
#define TARGET_PICO
#include "pico/stdlib.h"
#endif

#include "hexapod-common.hpp"
#include "protocol_codec.hpp"
#include "hexapod-client.hpp"
#include "firmware_context.hpp"

namespace {
constexpr bool kHardwareAngleFeedbackAvailable = false;

#ifndef HEXAPOD_CLIENT_HOST_TEST
// The speed that the LEDs will cycle at
constexpr uint SPEED = 5;

// The brightness of the LEDs
constexpr float BRIGHTNESS = 0.4f;

// How many times the LEDs will be updated per second
constexpr uint UPDATES = 50;

void configureSensorAddressPulls(FirmwareContext& ctx)
{
  ctx.mux.configure_pulls(servo2040::SENSOR_1_ADDR, false, true);
  ctx.mux.configure_pulls(servo2040::SENSOR_2_ADDR, false, true);
  ctx.mux.configure_pulls(servo2040::SENSOR_3_ADDR, false, true);
  ctx.mux.configure_pulls(servo2040::SENSOR_4_ADDR, false, true);
  ctx.mux.configure_pulls(servo2040::SENSOR_5_ADDR, false, true);
  ctx.mux.configure_pulls(servo2040::SENSOR_6_ADDR, false, true);
}

void initializeRelayAddressLines()
{
  gpio_init_mask(A0_GPIO_MASK | A1_GPIO_MASK | A2_GPIO_MASK);
  gpio_set_dir_masked(A0_GPIO_MASK | A1_GPIO_MASK | A2_GPIO_MASK, GPIO_OUTPUT_MASK);
  gpio_put_masked(A0_GPIO_MASK | A1_GPIO_MASK | A2_GPIO_MASK, GPIO_LOW_MASK);
}

void showWaitForUsbAnimation(FirmwareContext& ctx)
{
  float offset = 0.0f;
  while(!stdio_usb_connected())
  {
    offset += (float)SPEED / 1000.0f;

    for(auto i = 0u; i < servo2040::NUM_LEDS; i++)
    {
      float hue = (float)i / (float)servo2040::NUM_LEDS;
      ctx.led_bar.set_hsv(i, hue + offset, 1.0f, BRIGHTNESS);
    }

    sleep_ms(1000 / UPDATES);
  }

  for(auto i = 0u; i < servo2040::NUM_LEDS; i++)
  {
    ctx.led_bar.set_rgb(i, 0.0f, 127.0f, 0.0f);
  }
}

void initializeHardware(FirmwareContext& ctx)
{
  ctx.state = HexapodState::BOOT;
  stdio_init_all();
  configureSensorAddressPulls(ctx);

  ctx.servos.init();
  ctx.servos.disable_all();
  initializeRelayAddressLines();
  calibServos(ctx, ctx.minmaxCalibrations);

  ctx.serial.Open();
  ctx.led_bar.start();
#if HEXAPOD_CLIENT_ENABLE_AUX_UART
  // Bench-only dual-port build: actuator arming requires the server's explicit
  // --arm-servos-after-first-target option after state and targets are ready.
  for(auto i = 0u; i < servo2040::NUM_LEDS; ++i)
    ctx.led_bar.set_rgb(i, 0.0f, 0.0f, 40.0f);
#else
  showWaitForUsbAnimation(ctx);
  // USB-only builds must also boot with outputs disabled.  A future HELLO
  // cannot retroactively make an earlier auto-enable safe; the host must
  // explicitly arm after a complete, acknowledged target.
#endif
}

void shutdownHardware(FirmwareContext& ctx)
{
  ctx.state = HexapodState::STOPPING;
  ctx.servos.disable_all();
  gpio_put_masked(A0_GPIO_MASK, GPIO_LOW_MASK);
  ctx.serial.Close();
  ctx.led_bar.clear();
  sleep_ms(100);
  ctx.state = HexapodState::OFF;
}
#endif

} // namespace

#ifndef HEXAPOD_CLIENT_HOST_TEST
int main()
{
  FirmwareContext& ctx = firmware();
  initializeHardware(ctx);
  runCommandLoop();
  shutdownHardware(ctx);
}
#endif

bool handleHandshake(uint16_t seq, const std::vector<uint8_t>& payload)
{
  return handleHandshake(firmware(), seq, payload);
}

bool handleHandshake(FirmwareContext& ctx, uint16_t seq, const std::vector<uint8_t>& payload)
{
  if(ctx.targetWatchdog.faultLatched)
  {
    ctx.serial.send_packet(seq, NACK, {BUSY_NOT_READY});
    return false;
  }
  protocol::HelloRequest request{};
  if(!protocol::decode_hello_request(payload, request))
  {
    ctx.serial.send_packet(seq, NACK, {INVALID_PAYLOAD_LENGTH});
    return false;
  }

  if(request.version == PROTOCOL_VERSION)
  {
    const bool bench_requested =
      (request.capabilities & CAPABILITY_BENCH_SINGLE_SERVO) != 0;
    const bool baseline_requested =
      (request.capabilities & CAPABILITY_BENCH_POWERED_BASELINE) != 0;
    const bool visible_step_requested =
      (request.capabilities & CAPABILITY_BENCH_VISIBLE_STEP) != 0;
    const bool pair_requested =
      (request.capabilities & CAPABILITY_BENCH_SERVO_PAIR) != 0;
    const bool neutral_requested =
      (request.capabilities & CAPABILITY_BENCH_NEUTRAL_SEQUENCE) != 0;
    if(neutral_requested && (bench_requested || pair_requested || baseline_requested ||
                            visible_step_requested ||
                            (request.capabilities & CAPABILITY_ANGULAR_FEEDBACK)))
    {
      ctx.serial.send_packet(seq, NACK, {INVALID_ARGUMENT});
      return false;
    }
    if((pair_requested && (bench_requested || baseline_requested)) ||
       (baseline_requested && !bench_requested) ||
       (visible_step_requested && !bench_requested && !pair_requested))
    {
      ctx.serial.send_packet(seq, NACK, {INVALID_ARGUMENT});
      return false;
    }
    if((bench_requested || pair_requested || neutral_requested) &&
       (request.capabilities & CAPABILITY_TARGET_WATCHDOG) == 0)
    {
      ctx.serial.send_packet(seq, NACK, {INVALID_ARGUMENT});
      return false;
    }
    ctx.requestedCapabilities = request.capabilities;
    ctx.benchNeutral = {};
    ctx.benchNeutral.enabled = neutral_requested;
    ctx.benchSingleServoMode = bench_requested;
    ctx.benchServoIndex = -1;
    ctx.benchInitialAngleRad = 0.0f;
    ctx.benchServoPairMode = pair_requested;
    ctx.benchPairIndices = {{-1, -1}};
    ctx.benchPairInitialAnglesRad = {};
    ctx.targetWatchdog.enabled =
      (request.capabilities & CAPABILITY_TARGET_WATCHDOG) != 0;
    ctx.targetWatchdog.hasTarget = false;
    ctx.targetWatchdog.lastTargetUs = 0;
    ctx.targetWatchdog.commandReceivedUs = 0;
    if(ctx.targetWatchdog.enabled)
    {
      // No output may be armed until a fresh target for the selected mode.
      ctx.servos.disable_all();
      gpio_put_masked(A0_GPIO_MASK, GPIO_LOW_MASK);
    }
    const uint8_t granted_caps =
      (kHardwareAngleFeedbackAvailable ? CAPABILITY_ANGULAR_FEEDBACK : 0) |
      (ctx.targetWatchdog.enabled ? CAPABILITY_TARGET_WATCHDOG : 0) |
      (ctx.benchSingleServoMode ? CAPABILITY_BENCH_SINGLE_SERVO : 0) |
      (baseline_requested ? CAPABILITY_BENCH_POWERED_BASELINE : 0) |
      (visible_step_requested ? CAPABILITY_BENCH_VISIBLE_STEP : 0) |
      (pair_requested ? CAPABILITY_BENCH_SERVO_PAIR : 0) |
      (neutral_requested ? CAPABILITY_BENCH_NEUTRAL_SEQUENCE : 0) |
      CAPABILITY_SAFE_BOOT_OUTPUTS_OFF;
    ctx.softwareAngleFeedbackEstimatorEnabled =
      ((request.capabilities & CAPABILITY_ANGULAR_FEEDBACK) != 0) && !kHardwareAngleFeedbackAvailable;
    const protocol::HelloAck ack{PROTOCOL_VERSION, STATUS_OK, DEVICE_ID, granted_caps};
    ctx.serial.send_packet(seq, ACK, protocol::encode_hello_ack(ack));
    return true;
  }

  ctx.serial.send_packet(seq, NACK, {VERSION_MISMATCH});
  return false;
}

#ifndef HEXAPOD_CLIENT_HOST_TEST
void echoLoop()
{
  while(1)
  {
    int input = getchar_timeout_us(100);
    if(input >= 0 && input <= 255)
      putchar_raw(input);
  }
}
#endif
