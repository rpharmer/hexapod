#include "async_state_timing.hpp"

#include <cstdint>
#include <iostream>
#include <limits>

int main() {
    using hexapod_bridge::state_reply_within_lease;
    const int64_t start = 5'000'000;
    const bool okay =
        state_reply_within_lease(start, start, 100'000) &&
        state_reply_within_lease(start, start + 99'999, 100'000) &&
        !state_reply_within_lease(start, start + 100'000, 100'000) &&
        !state_reply_within_lease(start, start + 150'000, 100'000) &&
        !state_reply_within_lease(start, start - 1, 100'000) &&
        !state_reply_within_lease(-1, 0, 100'000) &&
        !state_reply_within_lease(start, start, 0) &&
        state_reply_within_lease(0, std::numeric_limits<int64_t>::max(),
                                 std::numeric_limits<uint32_t>::max()) == false;
    if (!okay) std::cerr << "async state lease did not include USB acquisition age\n";
    return okay ? 0 : 1;
}
