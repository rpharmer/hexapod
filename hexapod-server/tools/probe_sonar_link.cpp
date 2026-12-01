#include "tcp_packet_endpoint.hpp"
#include "sonar_observation.hpp"
#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>
uint64_t mono_probe() { return std::chrono::duration_cast<std::chrono::microseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count(); }
int main(int argc, char** argv) {
    std::signal(SIGPIPE, SIG_IGN);
    if (argc != 6) { std::cerr << "probe_sonar_link HOST PORT CA CLIENT_CERT CLIENT_KEY\n"; return 2; }
    namespace s = hexapod_bridge::sonar;
    auto endpoint = TcpPacketEndpoint::connect_authenticated(argv[1], static_cast<uint16_t>(std::stoi(argv[2])),
        2000, argv[3], argv[4], argv[5]);
    if (!endpoint) { std::cerr << "authenticated connection failed\n"; return 2; }
    for (uint64_t nonce = 1; nonce <= 5; ++nonce) {
        const auto start = mono_probe();
        if (!endpoint->send_raw_tls(s::query(nonce))) return 2;
        std::vector<uint8_t> bytes;
        while (mono_probe() - start < 2'000'000 && bytes.size() < s::kResponseBytes) {
            auto chunk = endpoint->recv_raw_tls(100);
            if (!chunk) { std::cerr << "source disconnected at nonce " << nonce << '\n'; return 2; }
            bytes.insert(bytes.end(), chunk->begin(), chunk->end());
        }
        s::Snapshot sample;
        if (!s::decode_response(bytes, nonce, sample)) { std::cerr << "missing/invalid response\n"; return 2; }
        std::cout << "{\"nonce\":" << nonce << ",\"rtt_us\":" << mono_probe() - start
                  << ",\"source_age_us\":" << sample.age_us << ",\"source_sequence\":" << sample.sequence
                  << ",\"qualified_for_control\":false}" << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}
