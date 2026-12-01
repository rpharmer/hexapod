#pragma once
#include "body_imu_observation.hpp"
#include <atomic>
#include <mutex>
#include <thread>
class IBodyImuObservationSource {
public:
    virtual ~IBodyImuObservationSource()=default;
    virtual hexapod_bridge::body_imu::View snapshot()const=0;
};
class BodyImuObserver final:public IBodyImuObservationSource {
public:
    explicit BodyImuObserver(hexapod_bridge::body_imu::Settings);
    ~BodyImuObserver()override;
    hexapod_bridge::body_imu::View snapshot()const override;
private:
    void run();
    hexapod_bridge::body_imu::Settings settings_;
    std::atomic<bool> stopping_{false};mutable std::mutex mutex_;
    hexapod_bridge::body_imu::ReceiverState state_;std::thread worker_;
};
