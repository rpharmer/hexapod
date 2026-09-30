#include "tcp_packet_endpoint.hpp"
#include "hardware_bridge.hpp"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <thread>
#include <vector>

#include "framing.hpp"
#include "hexapod-common.hpp"
#include "protocol_codec.hpp"

namespace {

bool expect(bool condition, const char* message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
    }
    return condition;
}

int listen_loopback(uint16_t& port) {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        return -1;
    }
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = 0;
    if (::bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0 ||
        ::listen(fd, 1) != 0) {
        ::close(fd);
        return -1;
    }
    socklen_t length = sizeof(address);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&address), &length) != 0) {
        ::close(fd);
        return -1;
    }
    port = ntohs(address.sin_port);
    return fd;
}

bool test_fragmented_and_coalesced_frames() {
    uint16_t port = 0;
    const int listener = listen_loopback(port);
    if (!expect(listener >= 0, "loopback listener should open")) {
        return false;
    }
    bool peer_ok = false;
    std::thread peer([&] {
        const int fd = ::accept(listener, nullptr, nullptr);
        if (fd < 0) {
            return;
        }
        uint8_t bytes[256]{};
        std::vector<uint8_t> received;
        DecodedPacket request{};
        for (int attempt = 0; attempt < 8 && !peer_ok; ++attempt) {
            const ssize_t count = ::recv(fd, bytes, sizeof(bytes), 0);
            if (count <= 0) {
                break;
            }
            received.insert(received.end(), bytes, bytes + count);
            peer_ok = tryDecodePacket(received, request);
        }
        peer_ok = peer_ok && request.seq == 7 &&
                  request.cmd == 9 && request.payload == std::vector<uint8_t>{1, 2, 3};
        const auto first = encodePacket(7, 0x80, {4, 5});
        const auto second = encodePacket(8, 0x80, {6});
        // Fragment the first frame; coalesce its tail with the next frame.
        ::send(fd, first.data(), 2, MSG_NOSIGNAL);
        std::vector<uint8_t> tail(first.begin() + 2, first.end());
        tail.insert(tail.end(), second.begin(), second.end());
        ::send(fd, tail.data(), tail.size(), MSG_NOSIGNAL);
        ::close(fd);
    });
    auto endpoint = TcpPacketEndpoint::connect_loopback(port, 200);
    bool ok = expect(static_cast<bool>(endpoint), "loopback endpoint should connect");
    if (endpoint) {
        endpoint->send_packet(7, 9, {1, 2, 3});
        DecodedPacket first{};
        DecodedPacket second{};
        ok = expect(endpoint->recv_packet(first), "fragmented frame should decode") &&
             expect(endpoint->recv_packet(second), "coalesced frame should decode") &&
             expect(first.seq == 7 && first.payload == std::vector<uint8_t>{4, 5},
                    "first response should match") &&
             expect(second.seq == 8 && second.payload == std::vector<uint8_t>{6},
                    "second response should match") && ok;
    }
    peer.join();
    ::close(listener);
    return expect(peer_ok, "peer should receive a valid request frame") && ok;
}

bool test_timeout_is_not_a_healthy_packet() {
    uint16_t port = 0;
    const int listener = listen_loopback(port);
    if (!expect(listener >= 0, "timeout listener should open")) {
        return false;
    }
    std::thread peer([&] {
        const int fd = ::accept(listener, nullptr, nullptr);
        if (fd >= 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(60));
            ::close(fd);
        }
    });
    auto endpoint = TcpPacketEndpoint::connect_loopback(port, 20);
    DecodedPacket packet{};
    const bool ok = expect(static_cast<bool>(endpoint), "timeout endpoint should connect") &&
                    expect(!endpoint->recv_packet(packet), "timeout must not publish a packet");
    peer.join();
    ::close(listener);
    return ok;
}

bool test_bridge_over_loopback() {
    uint16_t port = 0;
    const int listener = listen_loopback(port);
    if (!expect(listener >= 0, "bridge listener should open")) {
        return false;
    }
    bool peer_ok = false;
    std::thread peer([&] {
        const int fd = ::accept(listener, nullptr, nullptr);
        if (fd < 0) {
            return;
        }
        timeval receive_timeout{2, 0};
        ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &receive_timeout,
                     sizeof(receive_timeout));
        std::vector<uint8_t> pending;
        const std::vector<uint8_t> expected{HELLO, HEARTBEAT,
            GET_FULL_HARDWARE_STATE, SET_JOINT_TARGETS, SET_SERVOS_ENABLED};
        peer_ok = true;
        for (uint8_t expected_command : expected) {
            DecodedPacket request{};
            while (!tryDecodePacket(pending, request)) {
                uint8_t bytes[256]{};
                const ssize_t count = ::recv(fd, bytes, sizeof(bytes), 0);
                if (count <= 0) {
                    peer_ok = false;
                    break;
                }
                pending.insert(pending.end(), bytes, bytes + count);
            }
            if (!peer_ok || request.cmd != expected_command) {
                peer_ok = false;
                break;
            }
            std::vector<uint8_t> payload;
            if (expected_command == HELLO || expected_command == HEARTBEAT) {
                payload = protocol::encode_hello_ack(
                    protocol::HelloAck{PROTOCOL_VERSION, STATUS_OK, 1,
                                       CAPABILITY_ANGULAR_FEEDBACK});
            } else if (expected_command == GET_FULL_HARDWARE_STATE) {
                payload = protocol::encode_full_hardware_state(protocol::FullHardwareState{});
            } else if (expected_command == SET_SERVOS_ENABLED) {
                for (uint8_t byte : request.payload) {
                    peer_ok = peer_ok && byte == 1;
                }
                peer_ok = peer_ok && request.payload.size() == kNumJoints;
            }
            const auto response = encodePacket(request.seq, ACK, payload);
            if (::send(fd, response.data(), response.size(), MSG_NOSIGNAL) !=
                static_cast<ssize_t>(response.size())) {
                peer_ok = false;
                break;
            }
        }
        ::close(fd);
    });
    auto endpoint = TcpPacketEndpoint::connect_loopback(port, 200);
    bool ok = expect(static_cast<bool>(endpoint), "bridge endpoint should connect");
    if (endpoint) {
        SimpleHardwareBridge bridge(std::move(endpoint), 200, {}, nullptr, true);
        RobotState state{};
        JointTargets targets{};
        ok = expect(bridge.init(), "bridge HELLO over TCP should succeed") &&
             expect(bridge.read(state), "bridge state read over TCP should succeed") &&
             expect(bridge.write(targets), "bridge target and arm over TCP should succeed") && ok;
    }
    peer.join();
    ::close(listener);
    return expect(peer_ok, "TCP peer should see ordered handshake, read, target and arm") && ok;
}

}  // namespace

int main() {
    return test_fragmented_and_coalesced_frames() &&
                   test_timeout_is_not_a_healthy_packet() &&
                   test_bridge_over_loopback()
               ? EXIT_SUCCESS : EXIT_FAILURE;
}
