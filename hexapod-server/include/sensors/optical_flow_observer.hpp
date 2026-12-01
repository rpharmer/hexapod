#pragma once
#include "optical_flow_observation.hpp"
#include <atomic>
#include <mutex>
#include <thread>
class IOpticalFlowObservationSource {
public:
    virtual ~IOpticalFlowObservationSource()=default;
    virtual hexapod_bridge::flow::View snapshot()const=0;
};
// One background reader shared by telemetry and separately opted-in velocity aiding.
class OpticalFlowObserver final : public IOpticalFlowObservationSource {
public:
    explicit OpticalFlowObserver(hexapod_bridge::flow::Settings);
    ~OpticalFlowObserver() override;
    hexapod_bridge::flow::View snapshot()const override;
private:
    void run();
    void runSimulation();
    hexapod_bridge::flow::Settings settings_;
    std::atomic<bool> stopping_{false};
    mutable std::mutex mutex_;
    hexapod_bridge::flow::ReceiverState state_;
    std::thread worker_;
};
