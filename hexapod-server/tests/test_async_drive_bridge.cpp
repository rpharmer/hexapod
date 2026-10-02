#include "async_drive_bridge.hpp"

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <thread>

int main(int argc, char** argv) {
    if (argc != 5) return 2;
    auto endpoint = TcpPacketEndpoint::connect_authenticated(
        "127.0.0.1", static_cast<uint16_t>(std::atoi(argv[1])),
        100, argv[2], argv[3], argv[4]);
    if (!endpoint) return 3;
    AsyncDriveBridge bridge(std::move(endpoint), 2'000);
    if (!bridge.init()) return 4;
    bool saw_state = false;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
        const auto sample = bridge.pollAsyncDrivingState();
        if (sample.status == AsyncStatePollStatus::Fault) return 5;
        if (sample.status == AsyncStatePollStatus::NewSample) {
            if (sample.state.sample_id != 1 || !sample.state.bus_ok) return 6;
            saw_state = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    if (!saw_state) return 7;
    JointTargets target{};
    for (auto& leg : target.leg_states)
        for (auto& joint : leg.joint_state)
            joint.pos_rad = AngleRad{0.1};
    if (!bridge.submitAsyncJointTargets(target)) return 8;
    while (std::chrono::steady_clock::now() < deadline) {
        if (bridge.faulted()) return 9;
        if (bridge.lastAppliedSequence() == 1) {
            std::cout << "applied=1\n";
            return 0;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return 10;
}
