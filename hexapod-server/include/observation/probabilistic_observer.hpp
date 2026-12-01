#pragma once
#include "probabilistic_observation_contract.hpp"
#include "sensors/imu_source.hpp"
#include <chrono>
#include <functional>
#include <memory>
#include <optional>

namespace probabilistic_observer {
enum class Profile {Unknown,DeclaredSyntheticPointImuFlowRange,Physical,DeclaredSyntheticCompletedInterval};
enum class Kind:uint8_t {Imu,Range,Flow};
struct Event {
    Kind kind{};uint64_t sequence{},start_us{},end_us{},delivered_us{};
    std::array<double,9> values{}; // IMU RPY/rate/specific force; range m; flow integrated rad
};
struct Message {
    enum class Type {Reset,Event,SourceLost,End};
    Type type{Type::Event};uint64_t epoch{},start_us{};Event event{};
    // Required on interval resets and every interval event. No defaults imply
    // an acquisition operator or clock-domain registration.
    uint64_t clock_domain{};
    ImuSourceKind imu_source{ImuSourceKind::Unknown};
    ImuAccelerationOperator acceleration_operator{ImuAccelerationOperator::Unknown};
};
// One producer, nonblocking bounded reads; implementations must report source
// queue loss as SourceLost, not silently skip it. No RobotState/truth adapter.
class IInputSource {
public:virtual ~IInputSource()=default;
    // Live-in-simulation acquisition only; file replay is NOT coupled to the
    // controlled plant and must never grant this capability.
    virtual bool supportsSimulationControl()const noexcept{return false;}
    virtual std::optional<Message> tryTake(uint64_t now_us) noexcept=0;
};
struct Model {
    double gravity{9.80665},range_sd{.007071067811865476},range_bias_sd{.0017},flow_sd{.000015},accel_process_density{.03};
    std::array<double,3> camera{.035,.01,.04},sonar{.02,-.01,.015};
    std::array<double,9> persistent_sd{.001,.001,.001,.0005,.0005,.0005,.01,.01,.01};
    std::array<std::array<double,9>,9> white{};
};
struct Settings {
    bool enabled{};Profile profile{Profile::Unknown};std::optional<Model> model{};
    bool tilt99_observation{}; // explicit observe-only opt-in, never qualification/control
    bool collect_interval_endpoints{}; // fixed 20 ms collection; interval only, still observe-only
};
// Observation only. Owns the existing bounded asynchronous worker; never
// returns a RobotState, gait command, or qualification/control capability.
class Observer {
public:
    using Clock=std::function<uint64_t()>;
    Observer(Settings,std::shared_ptr<IInputSource>,Clock);
    ~Observer();
    Observer(const Observer&)=delete;Observer& operator=(const Observer&)=delete;
    void step(bool bus_ok); // single estimator-thread caller; never waits for results
    probabilistic_observation::Snapshot snapshot(uint64_t now)const;
    bool hasWorker()const;
    // Interval scheduler wake-up only; step() remains non-waiting for results.
    std::optional<std::chrono::steady_clock::time_point> waitForIntervalResult(
        uint64_t epoch,uint64_t query,std::chrono::steady_clock::time_point deadline);
private:struct Impl;std::unique_ptr<Impl> impl_;
};
} // namespace probabilistic_observer
