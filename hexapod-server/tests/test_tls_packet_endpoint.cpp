#include "tcp_packet_endpoint.hpp"

#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>

#include "hexapod-common.hpp"

int main(int argc, char** argv) {
    if (argc != 6) {
        std::cerr << "expected port, CA, client cert, client key, wrong CA\n";
        return EXIT_FAILURE;
    }
    const uint16_t port = static_cast<uint16_t>(std::stoi(argv[1]));
    const std::string ca = argv[2];
    const std::string cert = argv[3];
    const std::string key = argv[4];
    const std::string wrong_ca = argv[5];
    auto endpoint = TcpPacketEndpoint::connect_authenticated(
        "127.0.0.1", port, 2000, ca, cert, key);
    if (!endpoint) {
        std::cerr << "mutual-TLS connection failed\n";
        return EXIT_FAILURE;
    }
    endpoint->send_packet(7, HELLO, {1});
    DecodedPacket first{};
    if (!endpoint->recv_packet(first) || first.seq != 7 || first.cmd != HELLO ||
        first.payload != std::vector<uint8_t>{1}) {
        std::cerr << "first TLS frame did not round-trip\n";
        return EXIT_FAILURE;
    }
    DecodedPacket closed{};
    if (endpoint->recv_packet(closed)) {
        std::cerr << "closed TLS epoch published a packet\n";
        return EXIT_FAILURE;
    }
    endpoint->send_packet(8, SET_JOINT_TARGETS, {1});
    endpoint->send_packet(9, HELLO, {2});
    DecodedPacket second{};
    if (!endpoint->recv_packet(second) || second.seq != 9 ||
        second.cmd != HELLO || second.payload != std::vector<uint8_t>{2}) {
        std::cerr << "fresh HELLO did not reconnect cleanly\n";
        return EXIT_FAILURE;
    }
    endpoint.reset();
    if (TcpPacketEndpoint::connect_authenticated(
            "127.0.0.1", port, 2000, wrong_ca, cert, key)) {
        std::cerr << "wrong trust anchor was accepted\n";
        return EXIT_FAILURE;
    }
    if (TcpPacketEndpoint::connect_authenticated(
            "hostname.invalid", port, 2000, ca, cert, key)) {
        std::cerr << "non-numeric host was accepted\n";
        return EXIT_FAILURE;
    }
    std::cout << "PASS: mutual TLS, frame round-trip, HELLO-only reconnect, wrong CA\n";
    return EXIT_SUCCESS;
}
