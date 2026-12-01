#pragma once
#include "observation/probabilistic_observer.hpp"
#include "physics_sensor_acquisition_protocol.hpp"
#include <atomic>
#include <deque>
#include <mutex>

namespace probabilistic_observer {
// Sensor-only ingress. No body position, true velocity, joint command, contact
// oracle, RobotState or scoring reference can enter this interface.
struct NativeImuAcquisition {
    uint64_t native_sequence{},clock_domain{},start_us{},end_us{},delivered_us{};
    bool valid{};
    ImuSourceKind source{ImuSourceKind::Unknown};
    ImuAccelerationOperator op{ImuAccelerationOperator::Unknown};
    std::array<double,3> rpy{},gyro{},specific_force{},world_gravity{};
    bool operator==(const NativeImuAcquisition&)const=default;
};
// API-only observation. Optional range/flow must arrive as a step-identified
// acquisition bundle, never a pose, endpoint-flow proxy or receipt-age channel.
// This source is plant-coupled but cannot authorize even simulation control.
class PhysicsIntervalInputSource final:public IInputSource {
public:
    static constexpr size_t Capacity=64;
    explicit PhysicsIntervalInputSource(Model,uint64_t clock_domain,bool range_flow=false);
    Settings settings()const;
    const Model& model()const noexcept{return model_;}
    bool includesRangeFlow()const noexcept{return range_flow_;}
    uint64_t clockDomain()const noexcept{return domain_;}
    bool beginEpoch(uint64_t); // explicit configuration action, not auto-recovery
    bool publishNativeImu(const NativeImuAcquisition&)noexcept;
    bool publishNativeAcquisition(const NativeImuAcquisition&,const physics_sim::acquisition::Reply&)noexcept;
    void sourceLost()noexcept{if(!lost_.exchange(true))++losses_;}
    std::optional<Message> tryTake(uint64_t now_us)noexcept override;
    struct Stats {
        uint64_t published{},duplicates{},losses{},epoch{},ranges{},exposures{};size_t queue_peak{};
        std::array<double,2> peak_trapezoid_right_gap_rad{}; // diagnostic, NOT an integration-error bound
        physics_sim::acquisition::BootId native_boot{};uint64_t native_generation{};
        double initial_heading_rad{};
        uint64_t last_complete_us{},last_delivered_us{}; // atomic native bundle watermark, not receipt-age inference
        bool native_available{}; // current epoch has a complete bundle and no latched loss
    };
    Stats stats()const;
    std::optional<Stats> tryStats()const; // bounded consumer: never wait on the bus producer
private:
    const Model model_;const uint64_t domain_;const bool range_flow_;
    mutable std::mutex mutex_;std::deque<Message> queue_;
    std::atomic<bool> lost_{true},reported_{false};
    std::atomic<uint64_t> losses_{};
    uint64_t maximum_epoch_{},epoch_{},start_{},last_end_{};double initial_yaw_{};
    std::optional<NativeImuAcquisition> last_;Stats stats_;
    std::optional<physics_sim::acquisition::Reply> last_sensors_;
    bool publish(const NativeImuAcquisition&,const physics_sim::acquisition::Reply*)noexcept;
    Message tag(Message)const;
    bool rejectLocked();
};
} // namespace probabilistic_observer
