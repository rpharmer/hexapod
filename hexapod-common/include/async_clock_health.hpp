#pragma once

#include <algorithm>
#include <cstdint>
#include <optional>

namespace hexapod_bridge::async_clock_health {

// For an authenticated request/reply, the peer's reply timestamp lies between
// the local send and receive instants after accounting for clock offset. With
// no assumption about path symmetry, the larger endpoint difference bounds
// the absolute host-to-host clock offset. Peer processing time is included.
inline std::optional<uint64_t> round_trip_offset_bound_us(
    uint64_t local_send_unix_us, uint64_t peer_reply_unix_us,
    uint64_t local_receive_unix_us) {
    if (local_send_unix_us == 0 || peer_reply_unix_us == 0 ||
        local_receive_unix_us < local_send_unix_us)
        return std::nullopt;
    const auto difference = [](uint64_t a, uint64_t b) {
        return a >= b ? a - b : b - a;
    };
    return std::max(difference(peer_reply_unix_us, local_send_unix_us),
                    difference(peer_reply_unix_us, local_receive_unix_us));
}

// A local wall-clock step makes a previously measured cross-host bound
// obsolete. Compare elapsed wall time with elapsed monotonic time, including
// backward steps and suspend/resume; fail closed on invalid ordering.
inline bool wall_clock_continuous(uint64_t previous_unix_us,
                                  int64_t previous_monotonic_us,
                                  uint64_t current_unix_us,
                                  int64_t current_monotonic_us,
                                  uint32_t maximum_difference_us) {
    if (previous_unix_us == 0 || previous_monotonic_us < 0 ||
        current_unix_us < previous_unix_us ||
        current_monotonic_us < previous_monotonic_us)
        return false;
    const uint64_t wall_elapsed = current_unix_us - previous_unix_us;
    const uint64_t monotonic_elapsed =
        static_cast<uint64_t>(current_monotonic_us - previous_monotonic_us);
    return (wall_elapsed >= monotonic_elapsed
                ? wall_elapsed - monotonic_elapsed
                : monotonic_elapsed - wall_elapsed) <= maximum_difference_us;
}

inline bool probe_fresh(int64_t measured_monotonic_us,
                        int64_t current_monotonic_us,
                        int64_t maximum_age_us) {
    return measured_monotonic_us > 0 && current_monotonic_us >= measured_monotonic_us &&
           maximum_age_us > 0 &&
           current_monotonic_us - measured_monotonic_us <= maximum_age_us;
}

// The receiver may be configured with a smaller clock uncertainty than the
// sender measured. Shortening the wire lease by the full observed bound keeps
// the receiver's deadline conservative even if it adds no uncertainty at all.
inline std::optional<uint32_t> conservative_target_lease_us(
    uint32_t nominal_lease_us, uint64_t measured_offset_bound_us) {
    if (nominal_lease_us == 0 || measured_offset_bound_us >= nominal_lease_us)
        return std::nullopt;
    return nominal_lease_us - static_cast<uint32_t>(measured_offset_bound_us);
}

}  // namespace hexapod_bridge::async_clock_health
