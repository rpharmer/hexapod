#pragma once
#include "native_set_observation.hpp"

namespace telemetry {
// Separate from point/covariance observation sources: these are marginal outer
// intervals with distinct measurement/analysis/exposure times, not confidence
// ellipses. Consumers only read an owned cache; this interface has no producer,
// source-selection, estimator-state, target or control-authority method.
// Implementations must not perform inference or blocking I/O in snapshot().
class INativeSetObservationSource {
public:
    virtual ~INativeSetObservationSource()=default;
    virtual std::optional<hexapod::native_set_observation::Snapshot> snapshot()noexcept=0;
};
} // namespace telemetry
