#include "bridge_session.hpp"

#include <cstdlib>
#include <iostream>

#include "protocol_codec.hpp"

// Run unchanged against both bridge front-ends' shared policy.
using hexapod_bridge::Action;
using hexapod_bridge::BridgeSession;
using hexapod_bridge::Destination;
using hexapod_bridge::TlsRecordDecoder;

namespace {

bool expect(bool condition, const char* message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
    }
    return condition;
}

Action network(BridgeSession& bridge, const std::vector<uint8_t>& frame,
               int64_t now_ms) {
    Action last{};
    for (uint8_t byte : frame) {
        auto action = bridge.network_byte(byte, now_ms);
        if (action.destination != Destination::None || action.close_connection) {
            last = std::move(action);
        }
    }
    return last;
}

Action uart(BridgeSession& bridge, const std::vector<uint8_t>& frame,
            int64_t now_ms) {
    Action last{};
    for (uint8_t byte : frame) {
        auto action = bridge.uart_byte(byte, now_ms);
        if (action.destination != Destination::None || action.close_connection) {
            last = std::move(action);
        }
    }
    return last;
}

std::vector<uint8_t> hello(uint16_t sequence) {
    return encodePacket(sequence, HELLO,
                        protocol::encode_hello_request({PROTOCOL_VERSION, 0}));
}

std::vector<uint8_t> hello_ack(uint16_t sequence) {
    return encodePacket(sequence, ACK,
                        protocol::encode_hello_ack({PROTOCOL_VERSION, STATUS_OK, 1, 0}));
}

bool pair(BridgeSession& bridge, int64_t now_ms) {
    if (!bridge.connect(now_ms)) {
        return false;
    }
    const auto out = network(bridge, hello(10), now_ms);
    if (out.destination != Destination::Uart || out.frame != hello(10)) {
        return false;
    }
    const auto reply = uart(bridge, hello_ack(10), now_ms + 1);
    return reply.destination == Destination::Network &&
           reply.frame == hello_ack(10) && bridge.paired();
}

bool test_ordered_pass_through() {
    BridgeSession bridge(/*allow_actuation=*/true);
    if (!expect(pair(bridge, 0), "HELLO must pair through Pico ACK")) {
        return false;
    }
    const auto target = encodePacket(11, SET_JOINT_TARGETS, {1, 2, 3});
    const auto sent = network(bridge, target, 5);
    if (!expect(sent.destination == Destination::Uart && sent.frame == target,
                "target should pass through once paired")) {
        return false;
    }
    const auto stale = uart(bridge, encodePacket(10, ACK, {}), 6);
    if (!expect(stale.destination == Destination::None,
                "wrong-sequence UART response must be discarded")) {
        return false;
    }
    const auto ack = encodePacket(11, ACK, {});
    const auto received = uart(bridge, ack, 7);
    return expect(received.destination == Destination::Network &&
                  received.frame == ack, "matching ACK should pass through") &&
           expect(bridge.counters().forwarded_requests == 2,
                  "bridge must not manufacture requests") &&
           expect(bridge.counters().discarded_uart_frames == 1,
                  "stale response should be counted") &&
           expect(bridge.epoch() == 1, "first session epoch should be one");
}

bool test_pre_pair_and_corruption() {
    BridgeSession bridge;
    if (!expect(bridge.connect(0), "session should connect")) {
        return false;
    }
    auto bad = hello(1);
    bad[bad.size() - 2] ^= 0x55;
    if (!expect(network(bridge, bad, 0).destination == Destination::None,
                "bad CRC must not reach UART")) {
        return false;
    }
    const auto non_hello = network(bridge, encodePacket(2, HEARTBEAT, {}), 1);
    if (!expect(non_hello.close_connection,
                "pre-pair heartbeat must close, not renew Pico ownership")) {
        return false;
    }
    bridge.disconnect(1);
    if (!expect(!bridge.connect(2000), "old Pico ownership must quarantine reconnect")) {
        return false;
    }
    if (!expect(bridge.connect(2201), "session may reconnect after quarantine")) {
        return false;
    }
    const auto old_uart = uart(bridge, hello_ack(1), 2201);
    return expect(old_uart.destination == Destination::None,
                  "old UART response must not enter the new session");
}

bool test_disconnect_clears_partial_and_waits_for_pico() {
    BridgeSession bridge(/*allow_actuation=*/true);
    if (!expect(pair(bridge, 0), "initial pair should work")) {
        return false;
    }
    auto command = encodePacket(15, SET_JOINT_TARGETS, {8});
    for (std::size_t i = 0; i < command.size() / 2; ++i) {
        bridge.network_byte(command[i], 1);
    }
    bridge.disconnect(1);
    if (!expect(!bridge.paired() && !bridge.connected(),
                "disconnect must discard ownership and buffers") ||
        !expect(!bridge.connect(2200), "reconnect before 2.2 s must fail") ||
        !expect(bridge.connect(2201), "reconnect at quarantine deadline must work")) {
        return false;
    }
    for (std::size_t i = command.size() / 2; i < command.size(); ++i) {
        const auto action = bridge.network_byte(command[i], 2201);
        if (!expect(action.destination == Destination::None,
                    "old partial target must not complete after reconnect")) {
            return false;
        }
    }
    return expect(network(bridge, hello(20), 2202).destination == Destination::Uart,
                  "fresh HELLO must still be accepted");
}

bool test_one_in_flight_and_timeout() {
    BridgeSession bridge;
    if (!expect(pair(bridge, 0), "initial pair should work")) {
        return false;
    }
    if (!expect(network(bridge, encodePacket(30, HEARTBEAT, {}), 10).destination ==
                    Destination::Uart,
                "one request should reach UART")) {
        return false;
    }
    const auto second = network(bridge, encodePacket(31, SET_JOINT_TARGETS, {0}), 11);
    if (!expect(second.close_connection,
                "second outstanding request must close instead of queueing motion")) {
        return false;
    }
    bridge.disconnect(11);
    if (!expect(pair(bridge, 2211), "new session should pair after quarantine")) {
        return false;
    }
    network(bridge, encodePacket(31, HEARTBEAT, {}), 2212);
    if (!expect(!bridge.tick(2361).close_connection,
                "response deadline should not fire early")) {
        return false;
    }
    return expect(bridge.tick(2362).close_connection,
                  "missing Pico response should close session") &&
           expect(bridge.counters().response_timeouts == 1,
                  "response timeout should be counted");
}

bool test_hello_nack_does_not_pair() {
    BridgeSession bridge;
    if (!expect(bridge.connect(0), "session should connect")) {
        return false;
    }
    network(bridge, hello(40), 0);
    const auto nack = uart(bridge, encodePacket(40, NACK, {ALREADY_PAIRED}), 1);
    return expect(nack.destination == Destination::Network && nack.close_connection,
                  "Pico HELLO NACK must be forwarded then close") &&
           expect(!bridge.paired(), "HELLO NACK must not pair");
}

bool test_late_reply_before_tick() {
    BridgeSession bridge;
    if (!pair(bridge, 0)) return false;
    network(bridge, encodePacket(41, HEARTBEAT, {}), 5);
    const auto action = bridge.uart_byte(STX, 155);
    return expect(action.close_connection && action.destination == Destination::None,
                  "late reply must close even before tick runs");
}

bool test_default_bench_policy_rejects_motion() {
    BridgeSession bridge;
    if (!expect(pair(bridge, 0), "diagnostic bench should pair")) {
        return false;
    }
    const auto read = network(bridge, encodePacket(41, GET_FULL_HARDWARE_STATE, {}), 1);
    if (!expect(read.destination == Destination::Uart,
                "bench diagnostic read should pass")) {
        return false;
    }
    uart(bridge, encodePacket(41, ACK, {}), 2);
    const uint8_t actuator_commands[]{SET_ANGLE_CALIBRATIONS, SET_TARGET_ANGLE,
        SET_POWER_RELAY, SET_SERVOS_ENABLED, SET_SERVOS_TO_MID, SET_JOINT_TARGETS,
        SET_LED_COLORS, 0xFE};
    uint16_t sequence = 42;
    for (uint8_t command : actuator_commands) {
        const auto motion = network(bridge, encodePacket(sequence++, command, {0}), 3);
        if (!expect(motion.close_connection &&
                    motion.destination == Destination::None,
                    "default bench policy must never forward actuator writes")) {
            return false;
        }
    }
    return true;
}

std::vector<uint8_t> tls_record(const std::vector<uint8_t>& frame,
                                uint64_t sent_ms) {
    std::vector<uint8_t> record{
        static_cast<uint8_t>(frame.size()),
        static_cast<uint8_t>(frame.size() >> 8)};
    for (unsigned i = 0; i < 8; ++i) {
        record.push_back(static_cast<uint8_t>(sent_ms >> (8 * i)));
    }
    record.insert(record.end(), frame.begin(), frame.end());
    return record;
}

TlsRecordDecoder::Result decode_record(TlsRecordDecoder& decoder,
                                       const std::vector<uint8_t>& record,
                                       uint64_t now_ms,
                                       std::vector<uint8_t>& output) {
    auto result = TlsRecordDecoder::Result::Incomplete;
    for (uint8_t byte : record) {
        result = decoder.byte(byte, now_ms, output);
        if (result != TlsRecordDecoder::Result::Incomplete) {
            break;
        }
    }
    return result;
}

bool test_authenticated_record_freshness() {
    TlsRecordDecoder decoder;
    const auto frame = hello(50);
    std::vector<uint8_t> output;
    const auto fresh = tls_record(frame, 999950);
    if (!expect(decode_record(decoder, fresh, 1000000, output) ==
                    TlsRecordDecoder::Result::Complete && output == frame,
                "fresh fragmented TLS record must decode unchanged")) {
        return false;
    }
    if (!expect(decode_record(decoder, tls_record(frame, 999899), 1000000,
                              output) == TlsRecordDecoder::Result::Reject,
                "a command older than 100 ms must be rejected")) {
        return false;
    }
    if (!expect(decode_record(decoder, tls_record(frame, 1000021), 1000000,
                              output) == TlsRecordDecoder::Result::Reject,
                "a future-dated command must be rejected")) {
        return false;
    }
    auto bad_length = fresh;
    bad_length[0] = 0xFF;
    bad_length[1] = 0xFF;
    if (!expect(decode_record(decoder, bad_length, 1000000, output) ==
                    TlsRecordDecoder::Result::Reject,
                "an invalid record length must close the session")) {
        return false;
    }
    auto corrupt = frame;
    corrupt[corrupt.size() - 2] ^= 0x55;
    if (!expect(decode_record(decoder, tls_record(corrupt, 999950), 1000000,
                             output) == TlsRecordDecoder::Result::Reject,
                "bad-CRC authenticated record must be rejected as a whole")) {
        return false;
    }
    std::vector<uint8_t> nested{STX, 0, 0, 0, HEARTBEAT};
    nested.insert(nested.end(), frame.begin(), frame.end());
    nested[1] = static_cast<uint8_t>(nested.size() - 5);
    if (!expect(decode_record(decoder, tls_record(nested, 999950), 1000000,
                             output) == TlsRecordDecoder::Result::Reject,
                "corrupt envelope must not resync to an embedded valid packet")) {
        return false;
    }
    decoder.reset();
    return expect(decode_record(decoder, fresh, 1000000, output) ==
                      TlsRecordDecoder::Result::Complete,
                  "decoder recovers after closing the invalid session");
}

}  // namespace

int main() {
    return test_ordered_pass_through() && test_pre_pair_and_corruption() &&
                   test_disconnect_clears_partial_and_waits_for_pico() &&
                   test_one_in_flight_and_timeout() &&
                   test_hello_nack_does_not_pair() &&
                   test_late_reply_before_tick() &&
                   test_default_bench_policy_rejects_motion() &&
                   test_authenticated_record_freshness()
               ? EXIT_SUCCESS : EXIT_FAILURE;
}
