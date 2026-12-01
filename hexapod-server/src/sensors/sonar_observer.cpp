#include "sonar_observer.hpp"
#include "tcp_packet_endpoint.hpp"
#include "sonar_sim_protocol.hpp"
#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <chrono>
#include <iostream>
#include <deque>
#include <cstdlib>

namespace {
uint64_t monotonic_us() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
}
SonarObserver::SonarObserver(hexapod_bridge::sonar::Settings s)
    : settings_(s), worker_([this, s] { run(s); }) {}
SonarObserver::~SonarObserver() { stopping_ = true; if (worker_.joinable()) worker_.join(); }
hexapod_bridge::sonar::View SonarObserver::snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto v = state_.view(monotonic_us()); v.mount = settings_.mount; v.simulated = settings_.physics_sim;
    return v;
}
void SonarObserver::runSimulation(const hexapod_bridge::sonar::Settings& settings) {
    namespace sonar = hexapod_bridge::sonar;
    const int fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    bool error = false;
    if (fd >= 0) {
        sockaddr_in peer{}; peer.sin_family = AF_INET; peer.sin_port = htons(settings.port);
        peer.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (::connect(fd, reinterpret_cast<sockaddr*>(&peer), sizeof(peer)) == 0) {
            for (uint64_t nonce = 1; !stopping_; ++nonce) {
                sonar::SimQuery query; query.nonce = nonce;
                for (size_t i = 0; i < 3; ++i) {
                    query.position_m[i] = static_cast<float>(settings.mount.position_m[i]);
                    query.beam_axis[i] = static_cast<float>(settings.mount.beam_axis[i]);
                }
                const auto sent = monotonic_us();
                if (::send(fd, &query, sizeof(query), 0) != sizeof(query)) break;
                bool received = false;
                while (!stopping_ && monotonic_us() - sent < sonar::kMaxReplyUs) {
                    pollfd p{fd, POLLIN, 0};
                    if (::poll(&p, 1, 10) < 0 || (p.revents & (POLLERR | POLLHUP | POLLNVAL))) break;
                    if (!(p.revents & POLLIN)) continue;
                    std::array<uint8_t, sizeof(sonar::SimReply) + 1> bytes{};
                    const auto n = ::recv(fd, bytes.data(), bytes.size(), 0);
                    sonar::Snapshot sample;
                    if (n < 0 || !sonar::decode_sim_reply(bytes.data(), static_cast<size_t>(n), nonce, sample)) { error = true; break; }
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (!state_.accept(sample, sent, monotonic_us())) { error = true; break; }
                    received = true; break;
                }
                if (!received || error) break;
                const auto next = monotonic_us() + 100'000;
                while (!stopping_ && monotonic_us() < next) std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        }
        ::close(fd);
    }
    std::lock_guard<std::mutex> lock(mutex_); state_.disconnect(error);
}
void SonarObserver::run(hexapod_bridge::sonar::Settings settings) {
    if (settings.physics_sim) { runSimulation(settings); return; }
    namespace sonar = hexapod_bridge::sonar;
    bool protocol_error = false;
    try {
        auto endpoint = TcpPacketEndpoint::connect_authenticated(settings.host, settings.port, 2000,
            settings.ca, settings.cert, settings.key);
        if (!endpoint) std::cerr << "sonar diagnostic TLS connection unavailable\n";
        if (endpoint) {
            endpoint->set_raw_tls_timeout_ms(1000);
            if (settings.push_stream) {
                std::deque<std::pair<uint64_t, uint64_t>> fences;
                std::vector<uint8_t> buffered;
                uint64_t nonce = 0, last_fence = 0, next_fence = 0;
                uint64_t last_reply = monotonic_us();
                while (!stopping_) {
                    if (monotonic_us() >= next_fence) {
                        const auto sent = monotonic_us();
                        if (!endpoint->send_raw_tls(sonar::subscribe(++nonce))) break;
                        fences.emplace_back(nonce, sent);
                        if (fences.size() > 32) fences.pop_front();
                        next_fence = monotonic_us() + 100'000;
                    }
                    auto chunk = endpoint->recv_raw_tls(10);
                    if (!chunk) break;
                    buffered.insert(buffered.end(), chunk->begin(), chunk->end());
                    // Fixed-size records can be split or coalesced by TLS/TCP.
                    while (buffered.size() >= sonar::kResponseBytes) {
                        std::vector<uint8_t> frame(buffered.begin(), buffered.begin() + sonar::kResponseBytes);
                        buffered.erase(buffered.begin(), buffered.begin() + sonar::kResponseBytes);
                        sonar::Snapshot sample; uint64_t fence = 0;
                        if (!sonar::decode_stream_response(frame, fence, sample) || fence < last_fence) {
                            protocol_error = true; break;
                        }
                        const auto marker = std::find_if(fences.begin(), fences.end(),
                            [fence](const auto& entry) { return entry.first == fence; });
                        const auto received = monotonic_us();
                        if (marker == fences.end() || received - marker->second > sonar::kMaxStreamFenceUs) {
                            if (fence <= nonce && (marker != fences.end() || fence < fences.front().first)) {
                                // Authenticated but expired history: discard, never
                                // refresh the cached sample or label it malformed.
                                last_reply = received; continue;
                            }
                            protocol_error = true; break;
                        }
                        {
                            std::lock_guard<std::mutex> lock(mutex_);
                            // Source receipt age plus the entire fence interval
                            // bounds age without cross-host clock subtraction.
                            if (!state_.accept(sample, marker->second, received, true)) {
                                protocol_error = true; break;
                            }
                        }
                        last_fence = fence; last_reply = received;
                        if (std::getenv("HEXAPOD_SONAR_TRACE"))
                            std::cerr << "{\"sonar_link\":\"receive\",\"stream\":true,\"fence\":" << fence
                                << ",\"sequence\":" << sample.sequence << ",\"fence_age_us\":" << received - marker->second
                                << ",\"source_receipt_age_us\":" << sample.age_us
                                << ",\"received_monotonic_us\":" << received << "}\n";
                    }
                    if (protocol_error || monotonic_us() - last_reply >= sonar::kMaxStreamFenceUs) break;
                }
            } else for (uint64_t nonce = 1; !stopping_; ++nonce) {
                const auto sent = monotonic_us();
                if (!endpoint->send_raw_tls(sonar::query(nonce))) {
                    std::cerr << "sonar diagnostic query send failed\n"; break;
                }
                std::vector<uint8_t> bytes;
                bool transport_ok = true;
                while (!stopping_ && monotonic_us() - sent < sonar::kMaxReplyUs && bytes.size() < sonar::kResponseBytes) {
                    const auto chunk = endpoint->recv_raw_tls(10);
                    if (!chunk) { transport_ok = false; break; }
                    bytes.insert(bytes.end(), chunk->begin(), chunk->end());
                    if (bytes.size() > sonar::kResponseBytes) { protocol_error = true; break; }
                }
                if (!transport_ok || stopping_ || bytes.empty()) {
                    if (!stopping_) std::cerr << "sonar diagnostic read "
                        << (!transport_ok ? "disconnected" : "deadline expired") << '\n';
                    break;
                }
                sonar::Snapshot sample;
                const auto received = monotonic_us();
                if (!sonar::decode_response(bytes, nonce, sample)) { protocol_error = true; break; }
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (!state_.accept(sample, sent, received)) { protocol_error = true; break; }
                }
                if (std::getenv("HEXAPOD_SONAR_TRACE"))
                    std::cerr << "{\"sonar_link\":\"receive\",\"stream\":false,\"fence\":" << nonce
                        << ",\"sequence\":" << sample.sequence << ",\"fence_age_us\":" << received - sent
                        << ",\"source_receipt_age_us\":" << sample.age_us
                        << ",\"received_monotonic_us\":" << received << "}\n";
                // No catch-up bursts; no work on the bus/control thread.
                const auto next = monotonic_us() + 100'000;
                while (!stopping_ && monotonic_us() < next)
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        }
    } catch (...) { protocol_error = true; }
    std::lock_guard<std::mutex> lock(mutex_); state_.disconnect(protocol_error);
    // Explicit restart required; no hidden reconnect or replay of last range.
}
