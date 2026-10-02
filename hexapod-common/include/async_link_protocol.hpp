#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "protocol_layout.hpp"

namespace hexapod_bridge::async_link {

// Distinct from the synchronous TLS record and Pico protocol version. A peer
// must explicitly select this format; it is never inferred from old frames.
inline constexpr uint16_t kVersion = 1;
inline constexpr std::size_t kHeaderBytes = 38;
inline constexpr std::size_t kMaxPayloadBytes = 128;
inline constexpr std::size_t kCrcBytes = 2;

enum class Kind : uint8_t {
    Hello = 1, Target = 2, TargetAck = 3, State = 4, Fault = 5,
    DriveHello = 6,  // Explicit opt-in: empty request, watchdog-grant response.
};
enum class TargetAckCode : uint8_t { Accepted = 1, AppliedByPico = 2, Rejected = 3 };

struct Message {
    Kind kind{Kind::Hello};
    uint64_t epoch{};
    uint64_t sequence{};
    uint64_t created_unix_us{};  // Target creation or state acquisition time.
    uint32_t valid_for_us{};     // Zero for Hello/ACK/Fault.
    std::vector<uint8_t> payload{};
};

// All integer and IEEE-754 float fields are little-endian. Invalid messages
// are rejected; the codec does not authenticate, authorize, or send anything.
bool valid_message(const Message& message);
std::vector<uint8_t> encode(const Message& message);
bool decode(const std::vector<uint8_t>& frame, Message& message);

class Decoder {
public:
    enum class Result : uint8_t { Incomplete, Complete, Reject };
    Result byte(uint8_t value, Message& message);
    void reset() { buffer_.clear(); }

private:
    std::vector<uint8_t> buffer_{};
};

std::vector<uint8_t> encode_target_payload(
    const std::array<float, kProtocolJointCount>& positions_rad);
bool decode_target_payload(const std::vector<uint8_t>& payload,
                           std::array<float, kProtocolJointCount>& positions_rad);

// Caller must establish a conservative bound on host/Pi clock disagreement.
// Subtract that uncertainty from the lease instead of granting a full lease
// when a target arrives late or the sender's clock is ahead.
std::optional<uint32_t> remaining_validity_us(const Message& message,
                                               uint64_t now_unix_us,
                                               uint32_t clock_uncertainty_us);

}  // namespace hexapod_bridge::async_link
