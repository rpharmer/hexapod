#include "bridge_session.hpp"

#include "protocol_codec.hpp"

namespace hexapod_bridge {

TlsRecordDecoder::Result TlsRecordDecoder::byte(
    uint8_t value, uint64_t now_unix_ms, std::vector<uint8_t>& frame) {
    record_.push_back(value);
    if (record_.size() < 10) {
        return Result::Incomplete;
    }
    const auto length = static_cast<std::size_t>(record_[0]) |
                        (static_cast<std::size_t>(record_[1]) << 8);
    if (length < 8 || length > FRAME_LENGTH_FIELD_MAX + 5 ||
        record_.size() > length + 10) {
        reset();
        return Result::Reject;
    }
    if (record_.size() != length + 10) {
        return Result::Incomplete;
    }
    uint64_t sent_ms = 0;
    for (std::size_t i = 0; i < 8; ++i) {
        sent_ms |= static_cast<uint64_t>(record_[i + 2]) << (8 * i);
    }
    if (sent_ms > now_unix_ms + kFutureSkewMs ||
        (now_unix_ms > sent_ms && now_unix_ms - sent_ms > kMaxAgeMs) ||
        record_[10] != STX ||
        static_cast<std::size_t>(record_[11]) + 5 != length) {
        reset();
        return Result::Reject;
    }
    frame.assign(record_.begin() + 10, record_.end());
    // This envelope promises exactly one frame: do not let the rolling UART
    // decoder resynchronise to an embedded valid packet inside a corrupt one.
    const auto received_crc = static_cast<uint16_t>(frame[length - 3]) |
                              (static_cast<uint16_t>(frame[length - 2]) << 8);
    if (frame.back() != ETX ||
        crc16_ccitt(frame.data() + 1, length - 4) != received_crc) {
        frame.clear();
        reset();
        return Result::Reject;
    }
    auto checked = frame;
    DecodedPacket packet{};
    if (!tryDecodePacket(checked, packet) || !checked.empty()) {
        frame.clear();
        reset();
        return Result::Reject;
    }
    reset();
    return Result::Complete;
}

namespace {

bool is_bench_safe_command(uint8_t command) {
    switch (command) {
        case HELLO:
        case HEARTBEAT:
        case GET_ANGLE_CALIBRATIONS:
        case GET_CURRENT:
        case GET_VOLTAGE:
        case GET_SENSOR:
        case GET_FULL_HARDWARE_STATE:
        case GET_SERVOS_ENABLED:
        case GET_LED_INFO:
            return true;
        default:
            return false;
    }
}

}  // namespace

void BridgeSession::clear_buffers() {
    network_rx_.clear();
    uart_rx_.clear();
    awaiting_response_ = false;
    paired_ = false;
    pending_sequence_ = 0;
    pending_command_ = 0;
    response_deadline_ms_ = 0;
}

bool BridgeSession::connect(int64_t now_ms) {
    if (connected_ || now_ms < next_connect_ms_) {
        ++counters_.rejected_connections;
        return false;
    }
    clear_buffers();
    connected_ = true;
    ++epoch_;
    ++counters_.accepted_sessions;
    return true;
}

void BridgeSession::disconnect(int64_t now_ms) {
    if (connected_) {
        // Pico keeps the UART owner until its 2 s liveness timeout. Never
        // synthesize traffic to keep it alive or admit a new host before then.
        next_connect_ms_ = now_ms + kOwnerReleaseQuarantineMs;
    }
    connected_ = false;
    clear_buffers();
}

Action BridgeSession::network_byte(uint8_t byte, int64_t now_ms) {
    if (!connected_) {
        return {};
    }
    network_rx_.push_back(byte);
    trim_rx_buffer(network_rx_, MAX_TRANSPORT_RX_BUFFER_BYTES);
    DecodedPacket packet{};
    if (!tryDecodePacket(network_rx_, packet)) {
        return {};
    }
    if (awaiting_response_) {
        return Action{Destination::None, {}, true};
    }
    if (packet.cmd == ACK || packet.cmd == NACK) {
        return Action{Destination::None, {}, true};
    }
    if (!paired_) {
        if (packet.cmd != HELLO) {
            return Action{Destination::None, {}, true};
        }
        protocol::HelloRequest hello{};
        if (!protocol::decode_hello_request(packet.payload, hello) ||
            hello.version != PROTOCOL_VERSION) {
            return Action{Destination::None, {}, true};
        }
    } else if (packet.cmd == HELLO) {
        // Re-HELLO in an existing transport epoch could inherit Pico ownership.
        return Action{Destination::None, {}, true};
    }
    // An allowlist is intentional: a future protocol command must not become
    // motor-capable through the unauthenticated bench build by accident.
    if (!allow_actuation_ && !is_bench_safe_command(packet.cmd)) {
        return Action{Destination::None, {}, true};
    }
    awaiting_response_ = true;
    pending_sequence_ = packet.seq;
    pending_command_ = packet.cmd;
    response_deadline_ms_ = now_ms + kResponseDeadlineMs;
    ++counters_.forwarded_requests;
    return Action{Destination::Uart,
                  encodePacket(packet.seq, packet.cmd, packet.payload), false};
}

Action BridgeSession::uart_byte(uint8_t byte, int64_t now_ms) {
    // A late reply must not win a race against the next tick() call.
    if (connected_ && awaiting_response_ && now_ms >= response_deadline_ms_) {
        ++counters_.response_timeouts;
        return Action{Destination::None, {}, true};
    }
    uart_rx_.push_back(byte);
    trim_rx_buffer(uart_rx_, MAX_TRANSPORT_RX_BUFFER_BYTES);
    DecodedPacket packet{};
    if (!tryDecodePacket(uart_rx_, packet)) {
        return {};
    }
    if (!connected_ || !awaiting_response_ || packet.seq != pending_sequence_ ||
        (packet.cmd != ACK && packet.cmd != NACK)) {
        ++counters_.discarded_uart_frames;
        return {};
    }
    awaiting_response_ = false;
    bool close = false;
    if (pending_command_ == HELLO) {
        protocol::HelloAck hello{};
        if (packet.cmd != ACK ||
            !protocol::decode_hello_ack(packet.payload, hello) ||
            hello.version != PROTOCOL_VERSION || hello.status != STATUS_OK) {
            close = true;
        } else {
            paired_ = true;
        }
    }
    pending_command_ = 0;
    if (packet.cmd == ACK && close) {
        // Do not pass a malformed HELLO success back to the host.
        return Action{Destination::None, {}, true};
    }
    ++counters_.forwarded_responses;
    return Action{Destination::Network,
                  encodePacket(packet.seq, packet.cmd, packet.payload), close};
}

Action BridgeSession::tick(int64_t now_ms) {
    if (connected_ && awaiting_response_ && now_ms >= response_deadline_ms_) {
        ++counters_.response_timeouts;
        return Action{Destination::None, {}, true};
    }
    return {};
}

}  // namespace hexapod_bridge
