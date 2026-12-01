#pragma once
#include "sonar_observation.hpp"
#include <atomic>
#include <mutex>
#include <thread>

class ISonarObservationSource {
public:
    virtual ~ISonarObservationSource() = default;
    virtual hexapod_bridge::sonar::View snapshot() const = 0;
};
// One background reader shared by telemetry and explicit height aiding.
// Network waits never run on the estimator/control/bus threads.
class SonarObserver final : public ISonarObservationSource {
public:
    explicit SonarObserver(hexapod_bridge::sonar::Settings settings);
    ~SonarObserver();
    hexapod_bridge::sonar::View snapshot() const override;
private:
    void run(hexapod_bridge::sonar::Settings settings);
    void runSimulation(const hexapod_bridge::sonar::Settings& settings);
    hexapod_bridge::sonar::Settings settings_;
    std::atomic<bool> stopping_{false};
    mutable std::mutex mutex_;
    hexapod_bridge::sonar::ReceiverState state_;
    std::thread worker_;
};
