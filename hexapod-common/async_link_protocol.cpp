#include "async_link_protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <utility>

#include "framing.hpp"
#include "protocol_ids.hpp"

namespace hexapod_bridge::async_link {
namespace {

constexpr uint8_t kMagic[4] = {'H', 'X', 'A', '1'};
constexpr uint32_t kMaxValidityUs = 1'000'000;  // Format ceiling; policy must be tighter.
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
              "asynchronous link requires IEEE-754 binary32");

void append_le(std::vector<uint8_t>& bytes, uint64_t value, std::size_t width) {
    for (std::size_t i = 0; i < width; ++i)
        bytes.push_back(static_cast<uint8_t>(value >> (8 * i)));
}

uint64_t read_le(const std::vector<uint8_t>& bytes, std::size_t offset, std::size_t width) {
    uint64_t value = 0;
    for (std::size_t i = 0; i < width; ++i)
        value |= static_cast<uint64_t>(bytes[offset + i]) << (8 * i);
    return value;
}

bool valid_state(const std::vector<uint8_t>& payload) {
    if (payload.size() != kProtocolFullStatePayloadBytes) return false;
    auto finite_float = [&](std::size_t offset) {
        const uint32_t bits = static_cast<uint32_t>(read_le(payload, offset, 4));
        float value = 0;
        std::memcpy(&value, &bits, sizeof(value));
        return std::isfinite(value);
    };
    for (std::size_t i = 0; i < kProtocolJointCount; ++i)
        if (!finite_float(i * sizeof(float))) return false;
    const std::size_t contacts_offset = kProtocolJointCount * sizeof(float);
    for (std::size_t i = 0; i < kProtocolFootSensorCount; ++i)
        if (payload[contacts_offset + i] > 1) return false;
    const std::size_t sensors_offset = contacts_offset + kProtocolFootSensorCount;
    if (!finite_float(sensors_offset) || !finite_float(sensors_offset + sizeof(float)))
        return false;
    return true;
}

}  // namespace

std::vector<uint8_t> encode_target_payload(
    const std::array<float, kProtocolJointCount>& positions_rad) {
    std::vector<uint8_t> payload;
    payload.reserve(kProtocolJointCount * sizeof(float));
    for (float angle : positions_rad) {
        if (!std::isfinite(angle)) throw std::invalid_argument("non-finite target angle");
        uint32_t bits = 0;
        std::memcpy(&bits, &angle, sizeof(bits));
        append_le(payload, bits, sizeof(bits));
    }
    return payload;
}

bool decode_target_payload(const std::vector<uint8_t>& payload,
                           std::array<float, kProtocolJointCount>& positions_rad) {
    if (payload.size() != kProtocolJointCount * sizeof(float)) return false;
    for (std::size_t i = 0; i < positions_rad.size(); ++i) {
        const uint32_t bits = static_cast<uint32_t>(read_le(payload, i * sizeof(float), 4));
        std::memcpy(&positions_rad[i], &bits, sizeof(bits));
        if (!std::isfinite(positions_rad[i])) return false;
    }
    return true;
}

bool valid_message(const Message& message) {
    if (message.epoch == 0 || message.created_unix_us == 0 ||
        message.payload.size() > kMaxPayloadBytes) return false;
    switch (message.kind) {
        case Kind::Hello:
            return message.sequence == 0 && message.valid_for_us == 0 &&
                   message.payload.empty();
        case Kind::DriveHello:
            return message.sequence == 0 && message.valid_for_us == 0 &&
                   (message.payload.empty() ||
                    (message.payload.size() == 1 &&
                     message.payload[0] ==
                         (CAPABILITY_TARGET_WATCHDOG | CAPABILITY_SAFE_BOOT_OUTPUTS_OFF)));
        case Kind::Target: {
            std::array<float, kProtocolJointCount> positions{};
            return message.sequence != 0 && message.valid_for_us > 0 &&
                   message.valid_for_us <= kMaxValidityUs &&
                   decode_target_payload(message.payload, positions);
        }
        case Kind::State:
            return message.sequence != 0 && message.valid_for_us > 0 &&
                   message.valid_for_us <= kMaxValidityUs && valid_state(message.payload);
        case Kind::TargetAck:
            return message.sequence != 0 && message.valid_for_us == 0 &&
                   message.payload.size() == 1 &&
                   message.payload[0] >= static_cast<uint8_t>(TargetAckCode::Accepted) &&
                   message.payload[0] <= static_cast<uint8_t>(TargetAckCode::Rejected);
        case Kind::Fault:
            return message.sequence != 0 && message.valid_for_us == 0 &&
                   message.payload.size() == 1 && message.payload[0] != 0;
    }
    return false;
}

std::vector<uint8_t> encode(const Message& message) {
    if (!valid_message(message)) throw std::invalid_argument("invalid async-link message");
    std::vector<uint8_t> bytes;
    bytes.reserve(kHeaderBytes + message.payload.size() + kCrcBytes);
    for (const uint8_t byte : kMagic) bytes.push_back(byte);
    append_le(bytes, kVersion, 2);
    bytes.push_back(static_cast<uint8_t>(message.kind));
    bytes.push_back(0);  // Reserved flags; unknown flags must be rejected.
    append_le(bytes, message.payload.size(), 2);
    append_le(bytes, message.epoch, 8);
    append_le(bytes, message.sequence, 8);
    append_le(bytes, message.created_unix_us, 8);
    append_le(bytes, message.valid_for_us, 4);
    bytes.insert(bytes.end(), message.payload.begin(), message.payload.end());
    const uint16_t crc = crc16_ccitt(bytes.data(), bytes.size());
    append_le(bytes, crc, 2);
    return bytes;
}

bool decode(const std::vector<uint8_t>& frame, Message& message) {
    if (frame.size() < kHeaderBytes + kCrcBytes ||
        !std::equal(std::begin(kMagic), std::end(kMagic), frame.begin()) ||
        read_le(frame, 4, 2) != kVersion || frame[7] != 0) return false;
    const auto length = read_le(frame, 8, 2);
    if (length > kMaxPayloadBytes || frame.size() != kHeaderBytes + length + kCrcBytes ||
        read_le(frame, frame.size() - 2, 2) !=
            crc16_ccitt(frame.data(), frame.size() - 2)) return false;
    Message candidate{};
    candidate.kind = static_cast<Kind>(frame[6]);
    candidate.epoch = read_le(frame, 10, 8);
    candidate.sequence = read_le(frame, 18, 8);
    candidate.created_unix_us = read_le(frame, 26, 8);
    candidate.valid_for_us = static_cast<uint32_t>(read_le(frame, 34, 4));
    candidate.payload.assign(frame.begin() + kHeaderBytes, frame.end() - kCrcBytes);
    if (!valid_message(candidate)) return false;
    message = std::move(candidate);
    return true;
}

Decoder::Result Decoder::byte(uint8_t value, Message& message) {
    buffer_.push_back(value);
    if (buffer_.size() >= 4 &&
        !std::equal(std::begin(kMagic), std::end(kMagic), buffer_.begin())) {
        reset();
        return Result::Reject;
    }
    if (buffer_.size() < kHeaderBytes) return Result::Incomplete;
    const auto length = read_le(buffer_, 8, 2);
    if (length > kMaxPayloadBytes || buffer_.size() > kHeaderBytes + length + kCrcBytes) {
        reset();
        return Result::Reject;
    }
    if (buffer_.size() < kHeaderBytes + length + kCrcBytes) return Result::Incomplete;
    const bool valid = decode(buffer_, message);
    reset();
    return valid ? Result::Complete : Result::Reject;
}

std::optional<uint32_t> remaining_validity_us(const Message& message,
                                               uint64_t now_unix_us,
                                               uint32_t clock_uncertainty_us) {
    if (!valid_message(message) || message.valid_for_us == 0 ||
        clock_uncertainty_us >= message.valid_for_us) return std::nullopt;
    uint64_t worst_age = clock_uncertainty_us;
    if (now_unix_us >= message.created_unix_us) {
        const auto elapsed = now_unix_us - message.created_unix_us;
        if (elapsed >= message.valid_for_us) return std::nullopt;
        worst_age += elapsed;
    } else {
        const auto ahead = message.created_unix_us - now_unix_us;
        if (ahead > clock_uncertainty_us) return std::nullopt;
        worst_age -= ahead;
    }
    if (worst_age >= message.valid_for_us) return std::nullopt;
    return static_cast<uint32_t>(message.valid_for_us - worst_age);
}

}  // namespace hexapod_bridge::async_link
