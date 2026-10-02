#pragma once

#include <cstdint>

namespace hexapod_bridge {

// GET_FULL_HARDWARE_STATE has no Pico acquisition timestamp. The Pi's USB
// request start is therefore the earliest possible acquisition time. A reply
// may be published only while that original lease is still valid.
inline bool state_reply_within_lease(int64_t request_started_monotonic_us,
                                     int64_t reply_monotonic_us,
                                     uint32_t validity_us) {
    return request_started_monotonic_us >= 0 &&
           reply_monotonic_us >= request_started_monotonic_us &&
           validity_us > 0 &&
           reply_monotonic_us - request_started_monotonic_us < validity_us;
}

}  // namespace hexapod_bridge
