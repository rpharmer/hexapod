#pragma once
#include "sonar_observation.hpp"

// Optional, versioned read-only UDP extension on the physics serve socket.
// Does not change the existing configuration/state packet sizes or revision.
namespace hexapod_bridge::sonar {
#pragma pack(push, 1)
struct SimQuery {
    uint8_t type{6}, version{1};
    uint16_t reserved{0};
    uint64_t nonce{0};
    std::array<float, 3> position_m{};
    std::array<float, 3> beam_axis{0, 0, -1};
};
struct SimReply {
    uint8_t type{7}, version{1};
    uint16_t reserved{0};
    std::array<uint8_t, kResponseBytes> observation{};
};
#pragma pack(pop)
static_assert(sizeof(SimQuery) == 36 && sizeof(SimReply) == 84);
inline bool decode_sim_query(const void* bytes, size_t n, SimQuery& q) {
    if (n != sizeof(q)) return false;
    SimQuery next; std::memcpy(&next, bytes, n);
    Mount mount; mount.configured = true;
    for (size_t i = 0; i < 3; ++i) {
        mount.position_m[i] = next.position_m[i]; mount.beam_axis[i] = next.beam_axis[i];
    }
    if (next.type != 6 || next.version != 1 || next.reserved || !next.nonce || !valid_mount(mount)) return false;
    q = next; return true;
}
inline bool decode_sim_reply(const void* bytes, size_t n, uint64_t nonce, Snapshot& s) {
    if (n != sizeof(SimReply)) return false;
    SimReply r; std::memcpy(&r, bytes, n);
    return r.type == 7 && r.version == 1 && r.reserved == 0 &&
        decode_response(std::vector<uint8_t>(r.observation.begin(), r.observation.end()), nonce, s);
}
} // namespace hexapod_bridge::sonar
