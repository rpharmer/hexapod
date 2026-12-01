#include "command_dispatch_internal.hpp"
#include "hexapod-client.hpp"
#include "firmware_context.hpp"
#include "protocol_codec.hpp"

#include <cstdlib>
#include <iostream>
#include <limits>
#include <vector>

namespace {

bool expect(bool condition, const char* message)
{
  if(!condition)
  {
    std::cerr << "FAIL: " << message << '\n';
    return false;
  }
  return true;
}

const SerialCommsClient::SentPacket* last_packet(const FirmwareContext& ctx)
{
  if(ctx.serial.sent_packets.empty())
    return nullptr;
  return &ctx.serial.sent_packets.back();
}

bool test_waiting_for_host_only_accepts_hello()
{
  FirmwareContext ctx{};
  ctx.state = HexapodState::WAITING_FOR_HOST;

  handleWaitingForHostPacket(ctx, DecodedPacket{1, as_u8(CommandCode::HEARTBEAT), {}});
  if(!expect(ctx.state == HexapodState::WAITING_FOR_HOST, "non-HELLO should be ignored in waiting state"))
    return false;
  if(!expect(ctx.serial.sent_packets.empty(), "non-HELLO should not emit replies in waiting state"))
    return false;

  const protocol::HelloRequest request{PROTOCOL_VERSION, 0};
  handleWaitingForHostPacket(ctx,
                             DecodedPacket{2, as_u8(CommandCode::HELLO), protocol::encode_hello_request(request)});

  if(!expect(ctx.state == HexapodState::ACTIVE, "HELLO should activate controller"))
    return false;
  if(!expect(ctx.linkOwnership.is_owner(ClientPort::Usb), "USB HELLO should own the client"))
    return false;

  const auto* packet = last_packet(ctx);
  return expect(packet != nullptr, "HELLO should produce ACK") &&
         expect(packet->cmd == ACK, "HELLO should ACK on successful handshake") &&
         expect(packet->port == ClientPort::Usb, "USB HELLO ACK should return on USB");
}

bool test_active_unknown_command_sends_unsupported_nack()
{
  FirmwareContext ctx{};
  ctx.state = HexapodState::ACTIVE;
  ctx.linkOwnership.claim(ClientPort::Usb);

  const bool keep_running = handleActivePacket(ctx, DecodedPacket{9, 0xFF, {}});
  if(!expect(keep_running, "unknown command should not terminate loop"))
    return false;

  const auto* packet = last_packet(ctx);
  return expect(packet != nullptr, "unknown command should send NACK") &&
         expect(packet->seq == 9, "NACK should preserve packet sequence") &&
         expect(packet->cmd == NACK, "unknown command should NACK") &&
         expect(packet->payload.size() == 1 && packet->payload[0] == UNSUPPORTED_COMMAND,
                "unknown command should use UNSUPPORTED_COMMAND");
}

bool test_host_liveness_timeout_transitions_to_safe_waiting_state()
{
  FirmwareContext ctx{};
  ctx.state = HexapodState::ACTIVE;
  ctx.linkOwnership.claim(ClientPort::Usb);
  ctx.servos.enable_all();

  int64_t last_host_activity_us = 100;
  enforceHostLivenessTimeout(ctx, 2000101, last_host_activity_us);

  if(!expect(ctx.state == HexapodState::WAITING_FOR_HOST, "timeout should transition to WAITING_FOR_HOST"))
    return false;
  if(!expect(!ctx.linkOwnership.has_owner(), "timeout should release link ownership"))
    return false;

  for(int i = 0; i < FirmwareContext::NUM_SERVOS; ++i)
  {
    if(!expect(!ctx.servos.is_enabled(i), "timeout should disable all servos"))
      return false;
  }

  return expect(last_host_activity_us == 2000101,
                "timeout enforcement should update last activity timestamp after transition");
}

bool test_independent_port_framing()
{
  DualPortFramer framer;
  const auto usb_frame = encodePacket(10, as_u8(CommandCode::HELLO),
                                      protocol::encode_hello_request({PROTOCOL_VERSION, 0}));
  const auto uart_frame = encodePacket(11, as_u8(CommandCode::HEARTBEAT), {});
  if(!expect(!usb_frame.empty() && !uart_frame.empty(), "test frames should encode"))
    return false;

  const std::size_t split = usb_frame.size() / 2;
  for(std::size_t i = 0; i < split; ++i)
    framer.feed(ClientPort::Usb, usb_frame[i]);
  for(uint8_t byte : uart_frame)
    framer.feed(ClientPort::Uart, byte);

  DecodedPacket packet;
  ClientPort source = ClientPort::Usb;
  if(!expect(framer.take_packet(packet, source), "complete UART frame should decode despite partial USB"))
    return false;
  if(!expect(source == ClientPort::Uart && packet.seq == 11,
             "partial USB bytes must not be mixed into UART packet"))
    return false;

  for(std::size_t i = split; i < usb_frame.size(); ++i)
    framer.feed(ClientPort::Usb, usb_frame[i]);
  if(!expect(framer.take_packet(packet, source), "completed USB frame should decode"))
    return false;
  if(!expect(source == ClientPort::Usb && packet.seq == 10,
             "USB packet should preserve its own sequence and source"))
    return false;

  auto corrupt = uart_frame;
  corrupt[4] ^= 0x01;
  for(uint8_t byte : corrupt)
    framer.feed(ClientPort::Uart, byte);
  for(uint8_t byte : usb_frame)
    framer.feed(ClientPort::Usb, byte);
  if(!expect(framer.take_packet(packet, source) && source == ClientPort::Usb && packet.seq == 10,
             "corrupt UART frame must not prevent USB decoding"))
    return false;

  framer.clear();
  for(uint8_t byte : usb_frame)
    framer.feed(ClientPort::Usb, byte);
  for(uint8_t byte : uart_frame)
    framer.feed(ClientPort::Uart, byte);
  if(!expect(framer.take_packet(packet, source) && source == ClientPort::Usb,
             "simultaneous complete frames should have deterministic USB tie-break"))
    return false;
  return expect(framer.take_packet(packet, source) && source == ClientPort::Uart,
                "UART frame should remain available after USB tie-break");
}

bool test_invalid_hello_does_not_claim_and_other_port_can_connect()
{
  FirmwareContext ctx{};
  ctx.state = HexapodState::WAITING_FOR_HOST;
  int64_t last_activity_us = 100;
  const protocol::HelloRequest bad_version{static_cast<uint8_t>(PROTOCOL_VERSION + 1), 0};
  processIncomingPacket(ctx,
                        DecodedPacket{1, as_u8(CommandCode::HELLO),
                                      protocol::encode_hello_request(bad_version)},
                        ClientPort::Usb, 200, last_activity_us);
  if(!expect(!ctx.linkOwnership.has_owner() && ctx.state == HexapodState::WAITING_FOR_HOST,
             "version mismatch must not claim ownership"))
    return false;
  if(!expect(last_activity_us == 100, "invalid HELLO must not refresh liveness"))
    return false;
  if(!expect(last_packet(ctx) != nullptr && last_packet(ctx)->port == ClientPort::Usb &&
             last_packet(ctx)->cmd == NACK, "version NACK must use requesting port"))
    return false;

  const protocol::HelloRequest good_version{PROTOCOL_VERSION, 0};
  processIncomingPacket(ctx,
                        DecodedPacket{2, as_u8(CommandCode::HELLO),
                                      protocol::encode_hello_request(good_version)},
                        ClientPort::Uart, 300, last_activity_us);
  return expect(ctx.linkOwnership.is_owner(ClientPort::Uart) && ctx.state == HexapodState::ACTIVE,
                "valid UART HELLO should own the client") &&
         expect(last_activity_us == 300, "successful HELLO should start liveness timer") &&
         expect(last_packet(ctx) != nullptr && last_packet(ctx)->port == ClientPort::Uart &&
                last_packet(ctx)->cmd == ACK, "UART HELLO ACK must return on UART");
}

bool test_inactive_port_cannot_command_or_keep_owner_alive()
{
  FirmwareContext ctx{};
  ctx.state = HexapodState::WAITING_FOR_HOST;
  int64_t last_activity_us = 0;
  const protocol::HelloRequest hello{PROTOCOL_VERSION, 0};
  processIncomingPacket(ctx,
                        DecodedPacket{1, as_u8(CommandCode::HELLO),
                                      protocol::encode_hello_request(hello)},
                        ClientPort::Usb, 10, last_activity_us);

  std::vector<uint8_t> angle_payload;
  append_scalar(angle_payload, static_cast<uint8_t>(0));
  append_scalar(angle_payload, 0.25f);
  processIncomingPacket(ctx,
                        DecodedPacket{2, as_u8(CommandCode::SET_TARGET_ANGLE), angle_payload},
                        ClientPort::Uart, 20, last_activity_us);
  if(!expect(ctx.servos.value(0) == 0.0f, "inactive port must not change a servo target"))
    return false;
  if(!expect(last_activity_us == 10, "inactive target must not refresh owner liveness"))
    return false;
  if(!expect(last_packet(ctx) != nullptr && last_packet(ctx)->port == ClientPort::Uart &&
             last_packet(ctx)->cmd == NACK && last_packet(ctx)->payload == std::vector<uint8_t>{ALREADY_PAIRED},
             "inactive target must receive busy NACK on its own port"))
    return false;

  processIncomingPacket(ctx, DecodedPacket{3, as_u8(CommandCode::HEARTBEAT), {}},
                        ClientPort::Uart, 30, last_activity_us);
  if(!expect(last_activity_us == 10, "inactive heartbeat must not refresh liveness"))
    return false;
  if(!expect(processIncomingPacket(ctx, DecodedPacket{4, as_u8(CommandCode::KILL), {}},
                                   ClientPort::Uart, 40, last_activity_us),
             "inactive KILL must not stop the owner's command loop"))
    return false;

  processIncomingPacket(ctx, DecodedPacket{5, as_u8(CommandCode::HEARTBEAT), {}},
                        ClientPort::Usb, 50, last_activity_us);
  if(!expect(last_activity_us == 50, "owner heartbeat should refresh liveness"))
    return false;
  if(!expect(last_packet(ctx) != nullptr && last_packet(ctx)->port == ClientPort::Usb &&
             last_packet(ctx)->cmd == ACK, "owner heartbeat ACK must return on owner port"))
    return false;

  enforceHostLivenessTimeout(ctx, 2000051, last_activity_us);
  if(!expect(!ctx.linkOwnership.has_owner() && ctx.state == HexapodState::WAITING_FOR_HOST,
             "owner timeout should release exclusive ownership"))
    return false;
  processIncomingPacket(ctx,
                        DecodedPacket{6, as_u8(CommandCode::SET_TARGET_ANGLE), angle_payload},
                        ClientPort::Usb, 2000055, last_activity_us);
  if(!expect(ctx.servos.value(0) == 0.0f && !ctx.linkOwnership.has_owner(),
             "old owner target after timeout must not be applied"))
    return false;
  processIncomingPacket(ctx,
                        DecodedPacket{7, as_u8(CommandCode::HELLO),
                                      protocol::encode_hello_request(hello)},
                        ClientPort::Uart, 2000060, last_activity_us);
  return expect(ctx.linkOwnership.is_owner(ClientPort::Uart),
                "other port may claim only after owner timeout and new HELLO");
}

bool test_opt_in_target_watchdog_ignores_state_reads_and_heartbeats()
{
  FirmwareContext ctx{};
  ctx.state = HexapodState::WAITING_FOR_HOST;
  ctx.servos.enable_all();
  int64_t last_activity_us = 0;
  auto send = [&](uint16_t seq, CommandCode command,
                  const std::vector<uint8_t>& payload, int64_t when_us) {
    return processIncomingPacket(ctx, DecodedPacket{seq, as_u8(command), payload},
                                 ClientPort::Usb, when_us, last_activity_us);
  };
  const protocol::HelloRequest hello{PROTOCOL_VERSION, CAPABILITY_TARGET_WATCHDOG};
  send(1, CommandCode::HELLO, protocol::encode_hello_request(hello), 1'000);
  protocol::HelloAck ack{};
  if(!expect(last_packet(ctx) != nullptr && last_packet(ctx)->cmd == ACK &&
             protocol::decode_hello_ack(last_packet(ctx)->payload, ack) &&
             (ack.capabilities & (CAPABILITY_TARGET_WATCHDOG |
                                  CAPABILITY_SAFE_BOOT_OUTPUTS_OFF)) ==
                 (CAPABILITY_TARGET_WATCHDOG | CAPABILITY_SAFE_BOOT_OUTPUTS_OFF),
             "opt-in HELLO must grant watchdog and safe-boot capability"))
    return false;
  for(int i = 0; i < FirmwareContext::NUM_SERVOS; ++i)
    if(!expect(!ctx.servos.is_enabled(i), "watchdog HELLO must start outputs disabled"))
      return false;

  protocol::ServoEnabled enabled{};
  enabled.fill(1);
  send(2, CommandCode::SET_SERVOS_ENABLED, protocol::encode_servo_enabled(enabled), 1'100);
  if(!expect(last_packet(ctx)->cmd == NACK &&
             last_packet(ctx)->payload == std::vector<uint8_t>{BUSY_NOT_READY},
             "no output enable before the first fresh complete target"))
    return false;
  send(21, CommandCode::SET_POWER_RELAY, {1}, 1'200);
  if(!expect(last_packet(ctx)->cmd == NACK &&
             last_packet(ctx)->payload == std::vector<uint8_t>{BUSY_NOT_READY},
             "relay enable must also wait for a fresh target"))
    return false;

  protocol::JointTargets targets{};
  targets.fill(0.2f);
  send(3, CommandCode::SET_JOINT_TARGETS, protocol::encode_joint_targets(targets), 2'000);
  if(!expect(last_packet(ctx)->cmd == ACK && ctx.targetWatchdog.hasTarget &&
             ctx.targetWatchdog.lastTargetUs == 2'000,
             "a real accepted joint target must start the independent timer"))
    return false;
  for(int i = 0; i < FirmwareContext::NUM_SERVOS; ++i)
    if(!expect(!ctx.servos.is_enabled(i),
               "watchdog target upload must not auto-enable PWM"))
      return false;
  send(4, CommandCode::SET_SERVOS_ENABLED, protocol::encode_servo_enabled(enabled), 2'100);
  if(!expect(last_packet(ctx)->cmd == ACK && ctx.servos.is_enabled(0),
             "fresh target may permit an explicit output enable"))
    return false;

  send(5, CommandCode::GET_FULL_HARDWARE_STATE, {}, 200'000);
  std::vector<uint8_t> single_angle;
  append_scalar(single_angle, static_cast<uint8_t>(0));
  append_scalar(single_angle, 0.1f);
  send(22, CommandCode::SET_TARGET_ANGLE, single_angle, 210'000);
  if(!expect(last_packet(ctx)->cmd == NACK &&
             ctx.targetWatchdog.lastTargetUs == 2'000,
             "single-angle command cannot bypass the complete-target timer"))
    return false;
  send(6, CommandCode::HEARTBEAT, {}, 249'999);
  if(!expect(ctx.state == HexapodState::ACTIVE && last_activity_us == 249'999 &&
             ctx.targetWatchdog.lastTargetUs == 2'000,
             "state reads and heartbeat refresh owner liveness but not target freshness"))
    return false;
  enforceTargetWatchdogTimeout(ctx, 251'999);
  if(!expect(ctx.state == HexapodState::ACTIVE, "watchdog must not expire early"))
    return false;
  enforceTargetWatchdogTimeout(ctx, 252'000);
  if(!expect(ctx.state == HexapodState::WAITING_FOR_HOST &&
             !ctx.linkOwnership.has_owner() && ctx.targetWatchdog.faultLatched,
             "target expiry must release ownership and latch the fault"))
    return false;
  for(int i = 0; i < FirmwareContext::NUM_SERVOS; ++i)
    if(!expect(!ctx.servos.is_enabled(i), "target expiry must disable all outputs"))
      return false;

  send(7, CommandCode::SET_JOINT_TARGETS, protocol::encode_joint_targets(targets), 252'001);
  if(!expect(!ctx.linkOwnership.has_owner() && ctx.targetWatchdog.lastTargetUs == 2'000,
             "a target after expiry cannot revive the old owner"))
    return false;
  send(8, CommandCode::HELLO, protocol::encode_hello_request(hello), 252'002);
  return expect(last_packet(ctx)->cmd == NACK &&
                  last_packet(ctx)->payload == std::vector<uint8_t>{BUSY_NOT_READY} &&
                  !ctx.linkOwnership.has_owner(),
                "watchdog fault requires a firmware reset, not automatic reconnect/re-arm");
}

bool test_watchdog_invalid_target_cannot_extend_deadline()
{
  FirmwareContext ctx{};
  ctx.state = HexapodState::WAITING_FOR_HOST;
  int64_t last_activity_us = 0;
  const auto hello = protocol::encode_hello_request(
      {PROTOCOL_VERSION, CAPABILITY_TARGET_WATCHDOG});
  processIncomingPacket(ctx, DecodedPacket{1, HELLO, hello}, ClientPort::Usb,
                        100, last_activity_us);
  protocol::JointTargets targets{};
  processIncomingPacket(ctx,
      DecodedPacket{2, SET_JOINT_TARGETS, protocol::encode_joint_targets(targets)},
      ClientPort::Usb, 1'000, last_activity_us);
  processIncomingPacket(ctx, DecodedPacket{3, SET_JOINT_TARGETS, {1, 2}},
                        ClientPort::Usb, 200'000, last_activity_us);
  if(!expect(last_packet(ctx)->cmd == NACK &&
             ctx.targetWatchdog.lastTargetUs == 1'000,
             "malformed target must not refresh target watchdog"))
    return false;
  targets[0] = std::numeric_limits<float>::quiet_NaN();
  processIncomingPacket(ctx,
      DecodedPacket{31, SET_JOINT_TARGETS, protocol::encode_joint_targets(targets)},
      ClientPort::Usb, 201'000, last_activity_us);
  if(!expect(last_packet(ctx)->cmd == NACK &&
             ctx.targetWatchdog.lastTargetUs == 1'000,
             "non-finite target cannot refresh the timer"))
    return false;
  targets[0] = 0.0f;
  processIncomingPacket(ctx,
      DecodedPacket{4, SET_JOINT_TARGETS, protocol::encode_joint_targets(targets)},
      ClientPort::Usb, 251'000, last_activity_us);
  return expect(ctx.state == HexapodState::WAITING_FOR_HOST &&
                  ctx.targetWatchdog.faultLatched &&
                  ctx.targetWatchdog.lastTargetUs == 1'000,
                "a target at the deadline must be rejected before dispatch");
}

bool test_legacy_hello_does_not_enable_target_watchdog()
{
  FirmwareContext ctx{};
  ctx.state = HexapodState::WAITING_FOR_HOST;
  ctx.servos.enable_all();
  int64_t last_activity_us = 0;
  processIncomingPacket(ctx,
      DecodedPacket{1, HELLO,
                    protocol::encode_hello_request({PROTOCOL_VERSION, 0})},
      ClientPort::Usb, 100, last_activity_us);
  enforceTargetWatchdogTimeout(ctx, 1'000'000);
  return expect(ctx.state == HexapodState::ACTIVE &&
                  ctx.linkOwnership.is_owner(ClientPort::Usb) &&
                  !ctx.targetWatchdog.enabled && !ctx.targetWatchdog.faultLatched &&
                  ctx.servos.is_enabled(0),
                "existing zero-capability USB link must not change behavior");
}

bool test_single_servo_bench_mode_is_isolated_and_watchdog_backed()
{
  FirmwareContext ctx{};
  ctx.state = HexapodState::WAITING_FOR_HOST;
  int64_t last_activity_us = 0;
  auto send = [&](uint16_t seq, CommandCode command,
                  const std::vector<uint8_t>& payload, int64_t when_us) {
    processIncomingPacket(ctx, DecodedPacket{seq, as_u8(command), payload},
                          ClientPort::Usb, when_us, last_activity_us);
  };
  send(1, CommandCode::HELLO,
       protocol::encode_hello_request({PROTOCOL_VERSION, CAPABILITY_BENCH_SINGLE_SERVO}),
       100);
  if(!expect(last_packet(ctx)->cmd == NACK && !ctx.linkOwnership.has_owner(),
             "bench mode must require the target watchdog"))
    return false;
  send(2, CommandCode::HELLO,
       protocol::encode_hello_request({PROTOCOL_VERSION,
                                       static_cast<uint8_t>(CAPABILITY_BENCH_SINGLE_SERVO |
                                                            CAPABILITY_TARGET_WATCHDOG)}),
       200);
  protocol::HelloAck ack{};
  if(!expect(last_packet(ctx)->cmd == ACK &&
             protocol::decode_hello_ack(last_packet(ctx)->payload, ack) &&
             (ack.capabilities & (CAPABILITY_BENCH_SINGLE_SERVO |
                                  CAPABILITY_TARGET_WATCHDOG |
                                  CAPABILITY_SAFE_BOOT_OUTPUTS_OFF)) ==
                 (CAPABILITY_BENCH_SINGLE_SERVO |
                  CAPABILITY_TARGET_WATCHDOG |
                  CAPABILITY_SAFE_BOOT_OUTPUTS_OFF),
             "bench HELLO must grant isolation, watchdog and safe boot"))
    return false;
  auto target = [](uint8_t index, float angle) {
    std::vector<uint8_t> data;
    append_scalar(data, index);
    append_scalar(data, angle);
    return data;
  };
  send(3, CommandCode::SET_BENCH_SERVO_TARGET, target(4, 0.1f), 1'000);
  if(!expect(last_packet(ctx)->cmd == ACK && ctx.targetWatchdog.hasTarget &&
             ctx.targetWatchdog.lastTargetUs == 1'000 && ctx.servos.is_enabled(4),
             "first bench target must arm only the selected servo"))
    return false;
  for(int i = 0; i < FirmwareContext::NUM_SERVOS; ++i)
    if(!expect(ctx.servos.is_enabled(i) == (i == 4),
               "bench target must leave the other 17 disabled"))
      return false;
  protocol::JointTargets all_targets{};
  send(4, CommandCode::SET_JOINT_TARGETS,
       protocol::encode_joint_targets(all_targets), 2'000);
  if(!expect(last_packet(ctx)->cmd == NACK &&
             last_packet(ctx)->payload == std::vector<uint8_t>{BUSY_NOT_READY},
             "all-joint target must be blocked in bench mode"))
    return false;
  send(5, CommandCode::SET_TARGET_ANGLE, target(5, 0.1f), 3'000);
  if(!expect(last_packet(ctx)->cmd == NACK && !ctx.servos.is_enabled(5),
             "legacy single-angle command must be blocked in bench mode"))
    return false;
  send(6, CommandCode::SET_BENCH_SERVO_TARGET, target(5, 0.1f), 4'000);
  if(!expect(last_packet(ctx)->cmd == NACK &&
             ctx.targetWatchdog.lastTargetUs == 1'000,
             "second bench channel must be blocked"))
    return false;
  send(7, CommandCode::SET_BENCH_SERVO_TARGET, target(4, 0.151f), 5'000);
  if(!expect(last_packet(ctx)->cmd == NACK &&
             ctx.targetWatchdog.lastTargetUs == 1'000,
             "other channel and excessive excursion must not refresh watchdog"))
    return false;
  protocol::ServoEnabled enabled{};
  enabled[5] = 1;
  send(8, CommandCode::SET_SERVOS_ENABLED,
       protocol::encode_servo_enabled(enabled), 6'000);
  if(!expect(last_packet(ctx)->cmd == NACK && !ctx.servos.is_enabled(5),
             "explicit second-channel enable must be blocked"))
    return false;
  send(81, CommandCode::SET_BENCH_SERVO_TARGET,
       target(4, std::numeric_limits<float>::quiet_NaN()), 6'500);
  if(!expect(last_packet(ctx)->cmd == NACK &&
             ctx.targetWatchdog.lastTargetUs == 1'000,
             "invalid bench target must not refresh watchdog"))
    return false;
  send(9, CommandCode::SET_BENCH_SERVO_TARGET, target(4, 0.13f), 7'000);
  if(!expect(last_packet(ctx)->cmd == ACK &&
             ctx.targetWatchdog.lastTargetUs == 7'000,
             "in-range bench target refreshes the watchdog"))
    return false;
  enforceTargetWatchdogTimeout(ctx, 257'000);
  if(!expect(ctx.targetWatchdog.faultLatched &&
             ctx.state == HexapodState::WAITING_FOR_HOST,
             "bench target expiry must latch safe state"))
    return false;
  for(int i = 0; i < FirmwareContext::NUM_SERVOS; ++i)
    if(!expect(!ctx.servos.is_enabled(i),
               "bench watchdog expiry must disable every output"))
      return false;
  return true;
}

bool test_bench_powered_baseline_is_opt_in_and_watchdog_bounded()
{
  for(bool baseline : {false, true})
  {
    FirmwareContext ctx{};
    ctx.state = HexapodState::WAITING_FOR_HOST;
    int64_t last_activity_us = 0;
    auto send = [&](uint16_t seq, CommandCode command,
                    const std::vector<uint8_t>& payload, int64_t when_us) {
      processIncomingPacket(ctx, DecodedPacket{seq, as_u8(command), payload},
                            ClientPort::Usb, when_us, last_activity_us);
    };
    if(baseline)
    {
      send(1, CommandCode::HELLO,
           protocol::encode_hello_request({PROTOCOL_VERSION,
             CAPABILITY_BENCH_POWERED_BASELINE}), 100);
      if(!expect(last_packet(ctx)->cmd == NACK && !ctx.linkOwnership.has_owner(),
                 "powered baseline must require bench and watchdog"))
        return false;
      send(2, CommandCode::HELLO,
           protocol::encode_hello_request({PROTOCOL_VERSION,
             static_cast<uint8_t>(CAPABILITY_BENCH_POWERED_BASELINE |
                                  CAPABILITY_BENCH_SINGLE_SERVO)}), 200);
      if(!expect(last_packet(ctx)->cmd == NACK && !ctx.linkOwnership.has_owner(),
                 "powered baseline must not disable the target watchdog"))
        return false;
    }
    const uint8_t caps = CAPABILITY_BENCH_SINGLE_SERVO | CAPABILITY_TARGET_WATCHDOG |
      (baseline ? CAPABILITY_BENCH_POWERED_BASELINE : 0);
    send(3, CommandCode::HELLO,
         protocol::encode_hello_request({PROTOCOL_VERSION, caps}), 300);
    protocol::HelloAck ack{};
    if(!expect(last_packet(ctx)->cmd == ACK &&
               protocol::decode_hello_ack(last_packet(ctx)->payload, ack) &&
               ((ack.capabilities & CAPABILITY_BENCH_POWERED_BASELINE) != 0) == baseline,
               "powered-baseline capability must only be granted when requested"))
      return false;
    send(4, CommandCode::SET_POWER_RELAY, {1}, 400);
    if(!expect(last_packet(ctx)->cmd == NACK,
               "baseline relay must still require a fresh selected target"))
      return false;
    std::vector<uint8_t> target;
    append_scalar(target, static_cast<uint8_t>(5));
    append_scalar(target, 0.0f);
    send(5, CommandCode::SET_BENCH_SERVO_TARGET, target, 1'000);
    protocol::ServoEnabled zeros{};
    send(6, CommandCode::SET_SERVOS_ENABLED, protocol::encode_servo_enabled(zeros), 2'000);
    send(7, CommandCode::SET_POWER_RELAY, {1}, 3'000);
    if(!expect(last_packet(ctx)->cmd == (baseline ? ACK : NACK),
               "all-off relay permission must be isolated to powered-baseline mode"))
      return false;
    for(int i = 0; i < FirmwareContext::NUM_SERVOS; ++i)
      if(!expect(!ctx.servos.is_enabled(i), "baseline must not enable PWM"))
        return false;
    if(baseline)
    {
      send(8, CommandCode::HEARTBEAT, {}, 100'000);
      if(!expect(ctx.targetWatchdog.lastTargetUs == 1'000,
                 "baseline reads/heartbeats must not refresh target freshness"))
        return false;
      enforceTargetWatchdogTimeout(ctx, 251'000);
      const auto packets_before_stale_target = ctx.serial.sent_packets.size();
      send(9, CommandCode::SET_BENCH_SERVO_TARGET, target, 252'000);
      if(!expect(ctx.targetWatchdog.faultLatched &&
                 ctx.serial.sent_packets.size() == packets_before_stale_target &&
                 !ctx.servos.is_enabled(5),
                 "expired baseline must not re-arm a servo"))
        return false;
    }
  }
  return true;
}

bool test_powered_baseline_rejects_wrong_channel()
{
  FirmwareContext ctx{};
  ctx.benchSingleServoMode = true;
  ctx.benchServoIndex = 5;
  ctx.requestedCapabilities = CAPABILITY_BENCH_POWERED_BASELINE;
  ctx.targetWatchdog.enabled = true;
  ctx.targetWatchdog.hasTarget = true;
  ctx.servos.enable(4);
  handleSetPowerRelayCommand(ctx, 1, {1});
  return expect(last_packet(ctx)->cmd == NACK && ctx.targetWatchdog.faultLatched &&
                !ctx.servos.is_enabled(4),
                "baseline must not permit a wrong-channel output");
}

bool test_visible_bench_step_requires_opt_in_and_keeps_isolation()
{
  for(bool visible : {false, true})
  {
    FirmwareContext ctx{};
    ctx.state = HexapodState::WAITING_FOR_HOST;
    int64_t last_activity_us = 0;
    auto send = [&](uint16_t seq, CommandCode command,
                    const std::vector<uint8_t>& payload, int64_t when_us) {
      processIncomingPacket(ctx, DecodedPacket{seq, as_u8(command), payload},
                            ClientPort::Usb, when_us, last_activity_us);
    };
    if(visible)
    {
      for(uint8_t caps : {CAPABILITY_BENCH_VISIBLE_STEP,
                         static_cast<uint8_t>(CAPABILITY_BENCH_VISIBLE_STEP |
                                              CAPABILITY_TARGET_WATCHDOG),
                         static_cast<uint8_t>(CAPABILITY_BENCH_VISIBLE_STEP |
                                              CAPABILITY_BENCH_SINGLE_SERVO)})
      {
        send(1, CommandCode::HELLO,
             protocol::encode_hello_request({PROTOCOL_VERSION, caps}), 100);
        if(!expect(last_packet(ctx)->cmd == NACK && !ctx.linkOwnership.has_owner(),
                   "visible step must require bench isolation and watchdog"))
          return false;
      }
    }
    const uint8_t caps = CAPABILITY_BENCH_SINGLE_SERVO | CAPABILITY_TARGET_WATCHDOG |
      (visible ? CAPABILITY_BENCH_VISIBLE_STEP : 0);
    send(2, CommandCode::HELLO,
         protocol::encode_hello_request({PROTOCOL_VERSION, caps}), 200);
    protocol::HelloAck ack{};
    if(!expect(protocol::decode_hello_ack(last_packet(ctx)->payload, ack) &&
               ((ack.capabilities & CAPABILITY_BENCH_VISIBLE_STEP) != 0) == visible,
               "visible-step grant must be explicit"))
      return false;
    auto target = [](uint8_t index, float angle) {
      std::vector<uint8_t> data;
      append_scalar(data, index);
      append_scalar(data, angle);
      return data;
    };
    send(3, CommandCode::SET_BENCH_SERVO_TARGET, target(5, 0.0f), 1'000);
    send(4, CommandCode::SET_BENCH_SERVO_TARGET, target(5, 0.122f), 2'000);
    if(!expect(last_packet(ctx)->cmd == (visible ? ACK : NACK),
               "seven-degree excursion must require visible-step capability"))
      return false;
    const auto last_fresh = ctx.targetWatchdog.lastTargetUs;
    send(5, CommandCode::SET_BENCH_SERVO_TARGET, target(5, 0.126f), 3'000);
    if(!expect(last_packet(ctx)->cmd == NACK &&
               ctx.targetWatchdog.lastTargetUs == last_fresh,
               "oversized visible step must not refresh watchdog"))
      return false;
    send(6, CommandCode::SET_BENCH_SERVO_TARGET, target(4, 0.01f), 4'000);
    if(!expect(last_packet(ctx)->cmd == NACK && !ctx.servos.is_enabled(4),
               "visible step must not enable another joint"))
      return false;
    send(7, CommandCode::SET_BENCH_SERVO_TARGET, target(5, 0.8f), 5'000);
    if(!expect(last_packet(ctx)->cmd == NACK &&
               ctx.targetWatchdog.lastTargetUs == last_fresh,
               "absolute calibration-angle bound must remain active"))
      return false;
    send(8, CommandCode::SET_BENCH_SERVO_TARGET, target(5, 0.0f), 6'000);
    if(!expect(last_packet(ctx)->cmd == ACK && ctx.servos.is_enabled(5),
               "visible step must allow return to initial target"))
      return false;
    for(int i = 0; i < FirmwareContext::NUM_SERVOS; ++i)
      if(!expect(ctx.servos.is_enabled(i) == (i == 5),
                 "visible step must keep other outputs disabled"))
        return false;
    enforceTargetWatchdogTimeout(ctx, 256'000);
    if(!expect(ctx.targetWatchdog.faultLatched && !ctx.servos.is_enabled(5),
               "visible step must retain the 250 ms fault-latching watchdog"))
      return false;
  }
  return true;
}

std::vector<uint8_t> pair_target(uint8_t first, float first_angle,
                                 uint8_t second, float second_angle)
{
  std::vector<uint8_t> data;
  append_scalar(data, first);
  append_scalar(data, first_angle);
  append_scalar(data, second);
  append_scalar(data, second_angle);
  return data;
}

bool test_pair_bench_negotiation_and_atomic_bounds()
{
  FirmwareContext ctx{};
  ctx.state = HexapodState::WAITING_FOR_HOST;
  int64_t last_activity_us = 0;
  auto send = [&](CommandCode command, const std::vector<uint8_t>& data, int64_t now) {
    processIncomingPacket(ctx, DecodedPacket{1, as_u8(command), data},
                          ClientPort::Usb, now, last_activity_us);
  };
  for(uint8_t caps : {CAPABILITY_BENCH_SERVO_PAIR,
      static_cast<uint8_t>(CAPABILITY_BENCH_SERVO_PAIR | CAPABILITY_BENCH_SINGLE_SERVO |
                           CAPABILITY_TARGET_WATCHDOG),
      static_cast<uint8_t>(CAPABILITY_BENCH_SERVO_PAIR | CAPABILITY_BENCH_POWERED_BASELINE |
                           CAPABILITY_TARGET_WATCHDOG)})
  {
    send(CommandCode::HELLO, protocol::encode_hello_request({PROTOCOL_VERSION, caps}), 100);
    if(!expect(last_packet(ctx)->cmd == NACK && !ctx.linkOwnership.has_owner(),
               "pair requires watchdog and rejects single/baseline modes"))
      return false;
  }
  const uint8_t caps = CAPABILITY_BENCH_SERVO_PAIR | CAPABILITY_TARGET_WATCHDOG |
                       CAPABILITY_BENCH_VISIBLE_STEP;
  send(CommandCode::HELLO, protocol::encode_hello_request({PROTOCOL_VERSION, caps}), 200);
  protocol::HelloAck ack{};
  if(!expect(protocol::decode_hello_ack(last_packet(ctx)->payload, ack) &&
             (ack.capabilities & caps) == caps &&
             !(ack.capabilities & CAPABILITY_BENCH_SINGLE_SERVO),
             "pair and visible capability must be explicitly granted"))
    return false;
  send(CommandCode::SET_POWER_RELAY, {1}, 500);
  if(!expect(last_packet(ctx)->cmd == NACK && !ctx.targetWatchdog.hasTarget,
             "pair relay cannot close before a complete fresh target"))
    return false;
  send(CommandCode::SET_BENCH_SERVO_PAIR_TARGET, pair_target(2, 0, 5, 0), 1'000);
  if(!expect(last_packet(ctx)->cmd == ACK && ctx.benchPairIndices[0] == 2 &&
             ctx.benchPairIndices[1] == 5 && ctx.targetWatchdog.lastTargetUs == 1'000 &&
             ctx.servos.loadCalls == 1,
             "first atomic pair must lock both channel indices"))
    return false;
  for(int i = 0; i < 18; ++i)
    if(!expect(ctx.servos.is_enabled(i) == (i == 2 || i == 5),
               "pair must leave other 16 outputs off"))
      return false;
  send(CommandCode::SET_POWER_RELAY, {1}, 2'000);
  if(!expect(last_packet(ctx)->cmd == ACK, "exact pair permits relay close"))
    return false;
  for(auto bad : {pair_target(2, .02f, 5, .126f), pair_target(2, .02f, 5, .8f),
                 pair_target(2, .02f, 5, std::numeric_limits<float>::quiet_NaN()),
                 pair_target(2, .02f, 5, std::numeric_limits<float>::infinity()),
                 pair_target(2, .02f, 6, 0), pair_target(5, 0, 2, .02f),
                 pair_target(2, .02f, 2, 0), pair_target(2, .02f, 18, 0)})
  {
    send(CommandCode::SET_BENCH_SERVO_PAIR_TARGET, bad, 3'000);
    if(!expect(last_packet(ctx)->cmd == NACK && ctx.servos.value(2) == 0 &&
               ctx.servos.value(5) == 0 && ctx.targetWatchdog.lastTargetUs == 1'000 &&
               ctx.servos.loadCalls == 1,
               "invalid second member must leave both targets/freshness untouched"))
      return false;
  }
  auto malformed = pair_target(2, 0, 5, 0);
  malformed.pop_back();
  send(CommandCode::SET_BENCH_SERVO_PAIR_TARGET, malformed, 3'000);
  if(!expect(last_packet(ctx)->payload == std::vector<uint8_t>{INVALID_PAYLOAD_LENGTH},
             "pair command requires exactly ten bytes"))
    return false;
  malformed.push_back(0);
  malformed.push_back(0);
  send(CommandCode::SET_BENCH_SERVO_PAIR_TARGET, malformed, 3'000);
  if(!expect(last_packet(ctx)->cmd == NACK && ctx.targetWatchdog.lastTargetUs == 1'000,
             "trailing payload must not refresh pair watchdog"))
    return false;
  protocol::ServoEnabled enables{};
  enables[2] = enables[5] = 1;
  for(CommandCode command : {CommandCode::SET_SERVOS_ENABLED,
                            CommandCode::SET_JOINT_TARGETS, CommandCode::SET_SERVOS_TO_MID,
                            CommandCode::SET_TARGET_ANGLE, CommandCode::SET_ANGLE_CALIBRATIONS,
                            CommandCode::SET_BENCH_SERVO_TARGET})
  {
    auto data = command == CommandCode::SET_SERVOS_ENABLED
      ? protocol::encode_servo_enabled(enables) : std::vector<uint8_t>{};
    if(command == CommandCode::SET_BENCH_SERVO_TARGET)
    {
      append_scalar(data, static_cast<uint8_t>(2));
      append_scalar(data, .01f);
    }
    send(command, data, 4'000);
    if(!expect(last_packet(ctx)->cmd == NACK && ctx.targetWatchdog.lastTargetUs == 1'000,
               "other drive paths must not bypass pair locking/freshness"))
      return false;
  }
  send(CommandCode::SET_BENCH_SERVO_PAIR_TARGET, pair_target(2, .122f, 5, -.122f), 5'000);
  if(!expect(last_packet(ctx)->cmd == ACK && ctx.servos.value(2) == .122f &&
             ctx.servos.value(5) == -.122f && ctx.servos.loadCalls == 2,
             "pair may move mirrored directions within individual bounds"))
    return false;
  send(CommandCode::SET_BENCH_SERVO_PAIR_TARGET, pair_target(2, 0, 5, 0), 6'000);
  send(CommandCode::HEARTBEAT, {}, 7'000);
  if(!expect(ctx.targetWatchdog.lastTargetUs == 6'000,
             "heartbeat cannot refresh pair freshness"))
    return false;
  enforceTargetWatchdogTimeout(ctx, 256'000);
  if(!expect(ctx.targetWatchdog.faultLatched && !ctx.targetWatchdog.hasTarget &&
             ctx.state == HexapodState::WAITING_FOR_HOST,
             "pair expires and latches at 250 ms"))
    return false;
  for(int i = 0; i < 18; ++i)
    if(!expect(!ctx.servos.is_enabled(i), "pair expiry disables every output"))
      return false;
  return true;
}

bool test_pair_wrong_output_or_missing_member_latches_shutdown()
{
  for(int injection : {0, 1, 2})
  {
    FirmwareContext ctx{};
    ctx.state = HexapodState::WAITING_FOR_HOST;
    int64_t activity = 0;
    auto send = [&](CommandCode cmd, const std::vector<uint8_t>& data, int64_t now) {
      processIncomingPacket(ctx, DecodedPacket{1, as_u8(cmd), data},
                            ClientPort::Usb, now, activity);
    };
    send(CommandCode::HELLO, protocol::encode_hello_request({PROTOCOL_VERSION,
         static_cast<uint8_t>(CAPABILITY_TARGET_WATCHDOG | CAPABILITY_BENCH_SERVO_PAIR)}), 100);
    send(CommandCode::SET_BENCH_SERVO_PAIR_TARGET, pair_target(2, 0, 5, 0), 1'000);
    if(injection == 1)
      ctx.servos.disable(5);
    else
      ctx.servos.enable(6);
    if(injection == 2)
      send(CommandCode::SET_BENCH_SERVO_PAIR_TARGET, pair_target(2, .01f, 5, .01f), 2'000);
    else
      send(CommandCode::SET_POWER_RELAY, {1}, 2'000);
    if(!expect(last_packet(ctx)->cmd == NACK && ctx.targetWatchdog.faultLatched &&
               !ctx.targetWatchdog.hasTarget, "wrong mask must latch pair shutdown"))
      return false;
    for(int i = 0; i < 18; ++i)
      if(!expect(!ctx.servos.is_enabled(i), "wrong mask disables all outputs"))
        return false;
    send(CommandCode::SET_BENCH_SERVO_PAIR_TARGET, pair_target(2, 0, 5, 0), 3'000);
    if(!expect(last_packet(ctx)->cmd == NACK && !ctx.servos.is_enabled(2),
               "latched pair cannot re-arm"))
      return false;
  }
  for(uint8_t caps : {static_cast<uint8_t>(0), CAPABILITY_TARGET_WATCHDOG,
                     static_cast<uint8_t>(CAPABILITY_TARGET_WATCHDOG | CAPABILITY_BENCH_SINGLE_SERVO),
                     static_cast<uint8_t>(CAPABILITY_TARGET_WATCHDOG | CAPABILITY_BENCH_SERVO_PAIR)})
  {
    FirmwareContext ctx{};
    ctx.state = HexapodState::WAITING_FOR_HOST;
    int64_t activity = 0;
    processIncomingPacket(ctx, DecodedPacket{1, HELLO,
      protocol::encode_hello_request({PROTOCOL_VERSION, caps})}, ClientPort::Usb, 100, activity);
    const auto data = pair_target(2, 0, 5, 0);
    processIncomingPacket(ctx, DecodedPacket{2, as_u8(CommandCode::SET_BENCH_SERVO_PAIR_TARGET), data},
                          ClientPort::Usb, 1'000, activity);
    if(!(caps & CAPABILITY_BENCH_SERVO_PAIR))
    {
      if(!expect(last_packet(ctx)->cmd == NACK && !ctx.servos.is_enabled(2),
                 "normal and single sessions must reject pair command"))
        return false;
    }
    else
    {
      processIncomingPacket(ctx, DecodedPacket{3, as_u8(CommandCode::SET_BENCH_SERVO_PAIR_TARGET),
                            pair_target(2, .051f, 5, 0)}, ClientPort::Usb, 2'000, activity);
      if(!expect(last_packet(ctx)->cmd == NACK && ctx.targetWatchdog.lastTargetUs == 1'000,
                 "pair without visible bit keeps ordinary excursion limit"))
        return false;
    }
  }
  return true;
}

bool test_bench_relay_requires_exactly_one_selected_output()
{
  FirmwareContext ctx{};
  ctx.state = HexapodState::WAITING_FOR_HOST;
  int64_t last_activity_us = 0;
  auto send = [&](uint16_t seq, CommandCode command,
                  const std::vector<uint8_t>& payload, int64_t when_us) {
    processIncomingPacket(ctx, DecodedPacket{seq, as_u8(command), payload},
                          ClientPort::Usb, when_us, last_activity_us);
  };
  send(1, CommandCode::HELLO,
       protocol::encode_hello_request({PROTOCOL_VERSION,
                                       static_cast<uint8_t>(CAPABILITY_BENCH_SINGLE_SERVO |
                                                            CAPABILITY_TARGET_WATCHDOG)}),
       100);
  std::vector<uint8_t> target;
  append_scalar(target, static_cast<uint8_t>(2));
  append_scalar(target, 0.0f);
  send(2, CommandCode::SET_BENCH_SERVO_TARGET, target, 1'000);
  ctx.servos.enable(3); // Inject a wrong-channel output before relay-on.
  send(3, CommandCode::SET_POWER_RELAY, {1}, 2'000);
  if(!expect(last_packet(ctx)->cmd == NACK &&
             ctx.targetWatchdog.faultLatched && !ctx.targetWatchdog.hasTarget,
             "unexpected bench output must latch a relay-on fault"))
    return false;
  for(int i = 0; i < FirmwareContext::NUM_SERVOS; ++i)
    if(!expect(!ctx.servos.is_enabled(i),
               "unexpected bench output must disable every channel"))
      return false;
  send(4, CommandCode::SET_BENCH_SERVO_TARGET, target, 3'000);
  return expect(last_packet(ctx)->cmd == NACK && !ctx.servos.is_enabled(2),
                "latched bench fault must not re-arm selected output");
}

bool test_neutral_sequence_is_zero_only_monotonic_and_fault_latched()
{
  for(uint8_t other : {uint8_t{0}, CAPABILITY_BENCH_SINGLE_SERVO,
                      CAPABILITY_BENCH_SERVO_PAIR, CAPABILITY_BENCH_VISIBLE_STEP,
                      CAPABILITY_BENCH_POWERED_BASELINE, CAPABILITY_ANGULAR_FEEDBACK})
  {
    FirmwareContext invalid{};
    const uint8_t caps = CAPABILITY_BENCH_NEUTRAL_SEQUENCE |
      (other ? CAPABILITY_TARGET_WATCHDOG : 0) | other;
    if(!expect(!handleHandshake(invalid, 1, protocol::encode_hello_request({PROTOCOL_VERSION, caps})),
               "neutral requires watchdog and forbids other bench/feedback flags"))
      return false;
  }
  FirmwareContext ctx{};
  ctx.state = HexapodState::WAITING_FOR_HOST;
  int64_t activity = 0;
  int64_t now = 1'000;
  auto send = [&](CommandCode cmd, const std::vector<uint8_t>& data) {
    processIncomingPacket(ctx, {1, as_u8(cmd), data}, ClientPort::Usb, now, activity);
  };
  send(CommandCode::HELLO, protocol::encode_hello_request({PROTOCOL_VERSION,
       uint8_t(CAPABILITY_BENCH_NEUTRAL_SEQUENCE | CAPABILITY_TARGET_WATCHDOG)}));
  if(!expect(last_packet(ctx)->cmd == ACK && last_packet(ctx)->payload.back() == 0x86,
             "neutral must negotiate exact capability")) return false;
  send(CommandCode::SET_BENCH_NEUTRAL_STAGE, {1});
  if(!expect(last_packet(ctx)->cmd == NACK && !ctx.targetWatchdog.hasTarget,
             "must prime zero-output stage before adding any joint")) return false;
  send(CommandCode::SET_BENCH_NEUTRAL_STAGE, {0});
  if(!expect(last_packet(ctx)->cmd == ACK && benchNeutralMaskMatches(ctx),
             "stage zero primes watchdog without PWM")) return false;
  send(CommandCode::SET_POWER_RELAY, {1});
  if(!expect(last_packet(ctx)->cmd == ACK, "neutral permits rail-only startup")) return false;
  const auto freshness = ctx.targetWatchdog.lastTargetUs;
  for(const auto& data : {std::vector<uint8_t>{}, std::vector<uint8_t>{1, 0},
                          std::vector<uint8_t>{1}, std::vector<uint8_t>{2},
                          std::vector<uint8_t>{19}})
  {
    send(CommandCode::SET_BENCH_NEUTRAL_STAGE, data);
    if(!expect(last_packet(ctx)->cmd == NACK && ctx.targetWatchdog.lastTargetUs == freshness &&
               ctx.servos.loadCalls == 0, "invalid/early/skipped stage cannot apply or refresh"))
      return false;
  }
  for(CommandCode blocked : {CommandCode::SET_JOINT_TARGETS, CommandCode::SET_TARGET_ANGLE,
                            CommandCode::SET_SERVOS_TO_MID, CommandCode::SET_ANGLE_CALIBRATIONS,
                            CommandCode::SET_BENCH_SERVO_TARGET, CommandCode::SET_BENCH_SERVO_PAIR_TARGET})
  {
    const auto* m = find_command_metadata(blocked);
    send(blocked, std::vector<uint8_t>(m->payload_bytes, 0));
    if(!expect(last_packet(ctx)->cmd == NACK, "neutral rejects other motion/calibration paths"))
      return false;
  }
  for(uint8_t stage = 1; stage <= 18; ++stage)
  {
    for(int tick = 0; tick < 5; ++tick)
    {
      now += 100'000;
      send(CommandCode::SET_BENCH_NEUTRAL_STAGE, {uint8_t(stage - 1)});
    }
    send(CommandCode::SET_BENCH_NEUTRAL_STAGE, {stage});
    if(!expect(last_packet(ctx)->cmd == ACK && benchNeutralMaskMatches(ctx) &&
               ctx.servos.loadCalls == stage &&
               ctx.servos.value(kBenchNeutralOrder[stage - 1]) == 0.0f,
               "each dwell adds exactly one zero target and one PWM load")) return false;
    send(CommandCode::SET_BENCH_NEUTRAL_STAGE, {stage});
    if(!expect(ctx.servos.loadCalls == stage, "stage repeat must not reload/re-arm outputs"))
      return false;
    send(CommandCode::SET_BENCH_NEUTRAL_STAGE, {uint8_t(stage - 1)});
    if(!expect(last_packet(ctx)->cmd == NACK, "stage rollback forbidden")) return false;
    send(CommandCode::SET_SERVOS_ENABLED, std::vector<uint8_t>(18, 1));
    if(!expect(last_packet(ctx)->cmd == NACK, "ordinary enable mask must not bypass staging"))
      return false;
  }
  send(CommandCode::SET_POWER_RELAY, {0});
  send(CommandCode::SET_BENCH_NEUTRAL_STAGE, {18});
  return expect(last_packet(ctx)->cmd == NACK && ctx.targetWatchdog.faultLatched &&
                !ctx.targetWatchdog.hasTarget, "relay shutdown latches against delayed re-arm");
}

bool test_neutral_sequence_wrong_mask_expiry_and_disable_stop()
{
  for(int scenario = 0; scenario < 7; ++scenario)
  {
    FirmwareContext ctx{};
    ctx.state = HexapodState::WAITING_FOR_HOST;
    int64_t activity = 0;
    int64_t now = 100;
    auto send = [&](CommandCode cmd, const std::vector<uint8_t>& data) {
      processIncomingPacket(ctx, {1, as_u8(cmd), data}, ClientPort::Usb, now, activity);
    };
    send(CommandCode::HELLO, protocol::encode_hello_request({PROTOCOL_VERSION, 0x82}));
    send(CommandCode::SET_BENCH_NEUTRAL_STAGE, {0});
    if(scenario >= 5)
    {
      for(int tick = 0; tick < 5; ++tick)
      {
        now += 100'000;
        send(CommandCode::SET_BENCH_NEUTRAL_STAGE, {0});
      }
      send(CommandCode::SET_BENCH_NEUTRAL_STAGE, {1});
      ctx.servos.disable(kBenchNeutralOrder[0]);
      send(scenario == 5 ? CommandCode::SET_BENCH_NEUTRAL_STAGE : CommandCode::SET_POWER_RELAY, {1});
    }
    else if(scenario == 4)
    {
      // A continuous stream cannot keep the supervised session powered indefinitely.
      for(int tick = 0; tick < 600; ++tick)
      {
        now += 100'000;
        send(CommandCode::SET_BENCH_NEUTRAL_STAGE, {0});
      }
    }
    else if(scenario == 2)
    {
      now += 250'000;
      send(CommandCode::SET_BENCH_NEUTRAL_STAGE, {0});
    }
    else if(scenario == 3)
      send(CommandCode::SET_SERVOS_ENABLED, std::vector<uint8_t>(18, 0));
    else
    {
      ctx.servos.enable(8); // Inject unexpected PWM.
      send(scenario == 0 ? CommandCode::SET_BENCH_NEUTRAL_STAGE : CommandCode::SET_POWER_RELAY,
           {uint8_t(scenario == 0 ? 0 : 1)});
    }
    if(!expect(ctx.targetWatchdog.faultLatched && !ctx.targetWatchdog.hasTarget,
               "wrong mask, expiry, budget and all-off command must latch shutdown")) return false;
    for(int i = 0; i < 18; ++i)
      if(!expect(!ctx.servos.is_enabled(i), "neutral fault must disable all outputs")) return false;
    send(CommandCode::SET_BENCH_NEUTRAL_STAGE, {0});
    if(!expect(!ctx.targetWatchdog.hasTarget, "neutral fault cannot re-arm")) return false;
  }
  return true;
}

} // namespace

bool test_neutral_cues_fail_closed_without_refreshing_targets()
{
  for(int scenario = 0; scenario < 5; ++scenario)
  {
    FirmwareContext ctx{};
    ctx.state = HexapodState::WAITING_FOR_HOST;
    int64_t activity = 0;
    int64_t now = 100;
    auto send = [&](CommandCode command, const std::vector<uint8_t>& data) {
      processIncomingPacket(ctx, DecodedPacket{1, as_u8(command), data}, ClientPort::Usb, now, activity);
    };
    send(CommandCode::HELLO, {PROTOCOL_VERSION,
         uint8_t(CAPABILITY_BENCH_NEUTRAL_SEQUENCE | CAPABILITY_TARGET_WATCHDOG)});
    send(CommandCode::GET_BENCH_NEUTRAL_CUE_INFO, {});
    if(!expect(last_packet(ctx)->cmd == ACK && last_packet(ctx)->payload == std::vector<uint8_t>({1, 6, 1}),
               "neutral cue contract must expose watchdog-red override")) return false;
    if(!expect(!ctx.targetWatchdog.hasTarget, "cue query must not prime targets")) return false;
    send(CommandCode::GET_BENCH_NEUTRAL_CUE_INFO, {1});
    if(!expect(last_packet(ctx)->cmd == NACK, "cue query rejects extra payload")) return false;
    send(CommandCode::SET_BENCH_NEUTRAL_STAGE, {0});
    const int64_t target_time = ctx.targetWatchdog.lastTargetUs;
    std::vector<uint8_t> green(18, 0), red(18, 0);
    for(std::size_t i = 0; i < 18; i += 3) { green[i + 1] = 64; red[i] = 64; }
    now += 100'000;
    send(CommandCode::SET_LED_COLORS, green);
    send(CommandCode::GET_BENCH_NEUTRAL_CUE_INFO, {});
    if(!expect(ctx.targetWatchdog.lastTargetUs == target_time,
               "LED changes and cue reads must not refresh watchdog")) return false;
    if(scenario == 0)
      enforceTargetWatchdogTimeout(ctx, target_time + kTargetWatchdogTimeoutUs);
    else if(scenario == 1)
      enforceHostLivenessTimeout(ctx, activity + 2'000'001, activity);
    else if(scenario == 2)
      send(CommandCode::SET_POWER_RELAY, {0});
    else if(scenario == 3)
      send(CommandCode::SET_SERVOS_ENABLED, std::vector<uint8_t>(18, 0));
    else
    {
      ctx.servos.enable(8);
      send(CommandCode::SET_BENCH_NEUTRAL_STAGE, {0});
    }
    if(!expect(ctx.targetWatchdog.faultLatched && ctx.led_bar.rgb ==
               protocol::LedColors{64,0,0,64,0,0,64,0,0,64,0,0,64,0,0,64,0,0},
               "every neutral shutdown must replace green with red")) return false;
    for(int i = 0; i < 18; ++i)
      if(!expect(!ctx.servos.is_enabled(i), "LED shutdown preserves all outputs off")) return false;
    // Exercise handler even when timeout released the link: a delayed cue
    // cannot overwrite red if a caller still routes it while active.
    handleSetLedColorsCommand(ctx, 3, green);
    if(!expect(last_packet(ctx)->cmd == NACK && ctx.led_bar.rgb[0] == 64 && ctx.led_bar.rgb[1] == 0,
               "latched neutral fault rejects delayed green")) return false;
    handleSetLedColorsCommand(ctx, 4, red);
    if(!expect(last_packet(ctx)->cmd == ACK, "red cleanup remains allowed")) return false;
  }
  FirmwareContext ordinary{};
  handleGetBenchNeutralCueInfoCommand(ordinary, 1);
  if(!expect(last_packet(ordinary)->cmd == NACK, "cue contract is neutral-mode only")) return false;
  handleSetLedColorsCommand(ordinary, 2, std::vector<uint8_t>(18, 3));
  return expect(last_packet(ordinary)->cmd == ACK && ordinary.led_bar.rgb[0] == 3,
                "ordinary LED control remains unchanged");
}

int main()
{
  if(!test_neutral_cues_fail_closed_without_refreshing_targets()) return EXIT_FAILURE;
  if(!test_neutral_sequence_is_zero_only_monotonic_and_fault_latched() ||
     !test_neutral_sequence_wrong_mask_expiry_and_disable_stop())
    return EXIT_FAILURE;
  if(!test_waiting_for_host_only_accepts_hello())
    return EXIT_FAILURE;
  if(!test_active_unknown_command_sends_unsupported_nack())
    return EXIT_FAILURE;
  if(!test_host_liveness_timeout_transitions_to_safe_waiting_state())
    return EXIT_FAILURE;
  if(!test_independent_port_framing())
    return EXIT_FAILURE;
  if(!test_invalid_hello_does_not_claim_and_other_port_can_connect())
    return EXIT_FAILURE;
  if(!test_inactive_port_cannot_command_or_keep_owner_alive())
    return EXIT_FAILURE;
  if(!test_opt_in_target_watchdog_ignores_state_reads_and_heartbeats())
    return EXIT_FAILURE;
  if(!test_watchdog_invalid_target_cannot_extend_deadline())
    return EXIT_FAILURE;
  if(!test_legacy_hello_does_not_enable_target_watchdog())
    return EXIT_FAILURE;
  if(!test_single_servo_bench_mode_is_isolated_and_watchdog_backed())
    return EXIT_FAILURE;
  if(!test_bench_relay_requires_exactly_one_selected_output())
    return EXIT_FAILURE;
  if(!test_bench_powered_baseline_is_opt_in_and_watchdog_bounded())
    return EXIT_FAILURE;
  if(!test_powered_baseline_rejects_wrong_channel())
    return EXIT_FAILURE;
  if(!test_visible_bench_step_requires_opt_in_and_keeps_isolation())
    return EXIT_FAILURE;
  if(!test_pair_bench_negotiation_and_atomic_bounds())
    return EXIT_FAILURE;
  if(!test_pair_wrong_output_or_missing_member_latches_shutdown())
    return EXIT_FAILURE;

  return EXIT_SUCCESS;
}
