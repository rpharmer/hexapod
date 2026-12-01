#pragma once
#include "types.hpp"

// Deterministic acquisition clock for explicitly coordinated simulation.
// Real/asynchronous bridges reject it before initialization.
// Implementations must be nonblocking, thread-safe and monotonically increasing.
class ISimulationRuntimeClock {
public:
    virtual ~ISimulationRuntimeClock() = default;
    virtual TimePointUs now() const noexcept = 0;
};
