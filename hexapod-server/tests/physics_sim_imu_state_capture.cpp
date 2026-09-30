// Test-only capture of completed physics-sim states. JSONL goes to stdout;
// it is simulator truth for generating synthetic observations, not a sensor.
#include "physics_sim_protocol.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

namespace {

struct Child {
    pid_t pid{-1};
    ~Child() {
        if (pid > 0) {
            ::kill(pid, SIGTERM);
            ::waitpid(pid, nullptr, 0);
        }
    }
};

template <std::size_t N>
void printArray(const std::array<float, N>& values) {
    std::cout << '[';
    for (std::size_t i = 0; i < N; ++i) {
        if (i != 0) std::cout << ',';
        std::cout << values[i];
    }
    std::cout << ']';
}

void printState(const physics_sim::StateResponse& state, double t_ms) {
    std::cout << "{\"acquisition_ms\":" << t_ms
              << ",\"sequence\":" << state.sequence_id
              << ",\"orientation_wxyz\":";
    printArray(state.body_orientation);
    std::cout << ",\"linear_velocity_sim_world_mps\":";
    printArray(state.body_linear_velocity);
    std::cout << ",\"angular_velocity_sim_world_radps\":";
    printArray(state.body_angular_velocity);
    std::cout << ",\"linear_acceleration_sim_world_mps2\":";
    printArray(state.body_linear_acceleration);
    std::cout << ",\"angular_acceleration_sim_world_radps2\":";
    printArray(state.body_angular_acceleration);
    std::cout << ",\"gravity_sim_world_mps2\":";
    printArray(state.world_gravity);
    std::cout << ",\"imu_kinematics_valid\":"
              << (state.imu_kinematics_valid == 1 ? "true" : "false")
              << ",\"solver_status\":\"";
    switch (state.solver_status) {
    case physics_sim::SolverStatus::Healthy: std::cout << "Healthy"; break;
    case physics_sim::SolverStatus::RecoveredRetry: std::cout << "RecoveredRetry"; break;
    case physics_sim::SolverStatus::HeldLastGood: std::cout << "HeldLastGood"; break;
    case physics_sim::SolverStatus::UnsupportedIsland: std::cout << "UnsupportedIsland"; break;
    default: std::cout << "UnsupportedIsland"; break;
    }
    std::cout << "\"}\n";
}

bool receiveState(int fd, physics_sim::StateResponse& state) {
    std::array<char, physics_sim::kStateResponseBytes> bytes{};
    return ::recv(fd, bytes.data(), bytes.size(), 0) == static_cast<ssize_t>(bytes.size())
        && physics_sim::tryDecodeStateResponse(bytes.data(), bytes.size(), state);
}

} // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "usage: physics_sim_imu_state_capture SIM_EXECUTABLE\n";
        return 2;
    }
    // Reserve a free loopback port, then release it for the child simulator.
    // The narrow release/start race fails at handshake; it never targets the
    // user's normal 9871 production stack.
    const int reservation = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (reservation < 0) return 3;
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = 0;
    if (::inet_pton(AF_INET, "127.0.0.1", &address.sin_addr) != 1
        || ::bind(reservation, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
        ::close(reservation);
        return 3;
    }
    socklen_t address_size = sizeof(address);
    if (::getsockname(reservation, reinterpret_cast<sockaddr*>(&address), &address_size) != 0) {
        ::close(reservation);
        return 3;
    }
    const std::string port = std::to_string(ntohs(address.sin_port));
    ::close(reservation);
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return 3;
    timeval timeout{5, 0};
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    if (::connect(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
        ::close(fd);
        return 3;
    }
    Child child;
    child.pid = ::fork();
    if (child.pid == 0) {
        if (::freopen("/dev/null", "w", stdout) == nullptr) _exit(127);
        ::execl(argv[1], argv[1], "--serve", "--serve-port", port.c_str(), nullptr);
        _exit(127);
    }
    if (child.pid < 0) {
        ::close(fd);
        return 3;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    physics_sim::ConfigCommand config{};
    config.gravity = {0.f, -9.80665f, 0.f};
    config.solver_mode = physics_sim::PhysicsSolverMode::PinocchioProximal;
    config.solver_iterations = 24;
    if (::send(fd, &config, sizeof(config), 0) != sizeof(config)) {
        ::close(fd);
        return 4;
    }
    std::array<char, physics_sim::kConfigAckBytes> ack_bytes{};
    physics_sim::ConfigAck ack{};
    if (::recv(fd, ack_bytes.data(), ack_bytes.size(), 0) != static_cast<ssize_t>(ack_bytes.size())
        || !physics_sim::tryDecodeConfigAck(ack_bytes.data(), ack_bytes.size(), ack)) {
        std::cerr << "physics-sim configuration handshake failed\n";
        ::close(fd);
        return 4;
    }
    physics_sim::StepCommand step{};
    step.sequence_id = 0;
    if (::send(fd, &step, sizeof(step), 0) != sizeof(step)) {
        ::close(fd);
        return 5;
    }
    physics_sim::StateResponse state{};
    if (!receiveState(fd, state)) {
        ::close(fd);
        return 5;
    }
    const auto targets = state.joint_angles;
    std::cout.precision(10);
    constexpr double dt = 1.0 / 240.0;
    for (std::uint32_t sequence = 1; sequence <= 480; ++sequence) {
        step.sequence_id = sequence;
        step.dt_seconds = static_cast<float>(dt);
        step.joint_targets = targets;
        if (::send(fd, &step, sizeof(step), 0) != sizeof(step)
            || !receiveState(fd, state)
            || state.sequence_id != sequence) {
            std::cerr << "physics-sim step/response failed at " << sequence << '\n';
            ::close(fd);
            return 6;
        }
        printState(state, sequence * dt * 1000);
    }
    ::close(fd);
    return 0;
}
