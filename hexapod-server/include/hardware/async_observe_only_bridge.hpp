#pragma once

#include <memory>

#include "async_state_observer.hpp"
#include "hardware_bridge.hpp"

// Adapts the authenticated async-v1 state observer to RobotRuntime without
// granting it any actuation capability. It is not a driving hardware mode.
class AsyncObserveOnlyBridge final : public IHardwareBridge {
public:
    explicit AsyncObserveOnlyBridge(std::unique_ptr<AsyncStateObserver> observer);

    bool init() override;
    bool read(RobotState&) override { return false; }
    bool write(const JointTargets&) override { return false; }
    [[nodiscard]] bool isReadOnlyAsyncStateSource() const override { return true; }
    AsyncStatePollResult pollReadOnlyAsyncState() override;

    static AsyncStatePollResult decodeSample(
        const hexapod_bridge::async_link::StateSample& sample);

private:
    std::unique_ptr<AsyncStateObserver> observer_;
    bool started_{false};
};
