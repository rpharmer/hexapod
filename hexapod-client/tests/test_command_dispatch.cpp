#include "command_dispatch_internal.hpp"
#include "hexapod-client.hpp"
#include "firmware_context.hpp"
#include "protocol_codec.hpp"

#include <cstdlib>
#include <iostream>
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

} // namespace

int main()
{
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

  return EXIT_SUCCESS;
}
