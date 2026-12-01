#pragma once
#include <atomic>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>
#include <algorithm>
#include <openssl/ssl.h>
#include <arpa/inet.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <poll.h>
#include <unistd.h>
#include <chrono>
#include <iostream>
#include <cstdlib>
#include <stdexcept>

namespace hexapod_bridge::diagnostics {
template<class Codec> class TlsService {
public:
    using Settings=typename Codec::Settings;
    using Snapshot=typename Codec::Snapshot;
    using Status=typename Codec::Status;
    TlsService(const Settings&, Snapshot);
    ~TlsService();
    TlsService(const TlsService&)=delete;
    void update(Snapshot,uint64_t);
    void stop();
private:
    static constexpr size_t kQueryBytes=Codec::kQueryBytes;
    static bool valid(const Snapshot& s){return Codec::valid(s);}
    static bool decode_query(const std::vector<uint8_t>& b,uint64_t& n){return Codec::decode_query(b,n);}
    static bool decode_subscribe(const std::vector<uint8_t>& b,uint64_t& n){return Codec::decode_subscribe(b,n);}
    static auto response(uint64_t n,const Snapshot& s){return Codec::response(n,s);}
    static auto stream_response(uint64_t n,const Snapshot& s){return Codec::stream_response(n,s);}
    void run();
    struct Resources;
    std::unique_ptr<Resources> resources_;
    std::mutex mutex_;
    Snapshot latest_;
    uint64_t receipt_{};
    std::atomic<bool> stopping_{false};
    std::thread worker_;
};

namespace {
inline uint64_t monotonic_us() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
struct Fd { int fd; ~Fd() { if (fd >= 0) close(fd); } };
inline bool wait_fd(int fd, short events, uint64_t deadline, const std::atomic<bool>& stop) {
    while (!stop && monotonic_us() < deadline) {
        pollfd p{fd, events, 0};
        const int rc = poll(&p, 1, 10);
        if (rc > 0) return (p.revents & events) != 0;
    }
    return false;
}
inline bool transfer(SSL* ssl, bool sending, std::vector<uint8_t>& bytes,
              const std::atomic<bool>& stop) {
    const auto deadline = monotonic_us() + 200'000;
    size_t at = 0;
    while (!stop && monotonic_us() < deadline && at < bytes.size()) {
        const int count = sending ? SSL_write(ssl, bytes.data() + at, int(bytes.size() - at)) :
                                    SSL_read(ssl, bytes.data() + at, int(bytes.size() - at));
        if (count > 0) { at += size_t(count); continue; }
        const auto err = SSL_get_error(ssl, count);
        const short events = err == SSL_ERROR_WANT_READ ? POLLIN :
                             err == SSL_ERROR_WANT_WRITE ? POLLOUT : 0;
        if (!events || !wait_fd(SSL_get_fd(ssl), events, deadline, stop)) return false;
    }
    return at == bytes.size();
}
}
template<class Codec>
struct TlsService<Codec>::Resources {
    SSL_CTX* context{};
    int listener{-1};
    ~Resources() { if (listener >= 0) close(listener); SSL_CTX_free(context); }
};
template<class Codec>
TlsService<Codec>::TlsService(const typename TlsService<Codec>::Settings& settings, typename TlsService<Codec>::Snapshot initial)
    : resources_(std::make_unique<Resources>()), latest_(initial) {
    if (!valid(initial) || initial.status != Status::Waiting || initial.sequence != 0 ||
        settings.host.empty() || !settings.port)
        throw std::invalid_argument("invalid observation service settings");
    struct stat key{};
    if (stat(settings.key.c_str(), &key) || !S_ISREG(key.st_mode) ||
        key.st_uid != geteuid() || (key.st_mode & 0077))
        throw std::runtime_error("sonar TLS key must be owner-only and owned by service user");
    auto*& ctx = resources_->context;
    ctx = SSL_CTX_new(TLS_server_method());
    if (!ctx || SSL_CTX_set_min_proto_version(ctx, TLS1_2_VERSION) != 1 ||
        SSL_CTX_load_verify_locations(ctx, settings.ca.c_str(), nullptr) != 1 ||
        SSL_CTX_use_certificate_chain_file(ctx, settings.cert.c_str()) != 1 ||
        SSL_CTX_use_PrivateKey_file(ctx, settings.key.c_str(), SSL_FILETYPE_PEM) != 1 ||
        SSL_CTX_check_private_key(ctx) != 1) throw std::runtime_error("invalid sonar TLS credentials");
    SSL_CTX_set_verify(ctx, SSL_VERIFY_PEER | SSL_VERIFY_FAIL_IF_NO_PEER_CERT, nullptr);
    SSL_CTX_set_options(ctx, SSL_OP_NO_TICKET | SSL_OP_NO_RENEGOTIATION);
    SSL_CTX_set_session_cache_mode(ctx, SSL_SESS_CACHE_OFF);
    // NO_TICKET alone still permits stateful TLS 1.3 tickets. This bounded
    // diagnostic service never resumes sessions; avoid unused post-handshake traffic.
    if (SSL_CTX_set_num_tickets(ctx, 0) != 1)
        throw std::runtime_error("cannot disable sonar TLS session tickets");
    sockaddr_in address{};
    address.sin_family = AF_INET; address.sin_port = htons(settings.port);
    if (inet_pton(AF_INET, settings.host.c_str(), &address.sin_addr) != 1)
        throw std::runtime_error("sonar listen address must be explicit IPv4");
    resources_->listener = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (resources_->listener < 0 || bind(resources_->listener, reinterpret_cast<sockaddr*>(&address), sizeof(address)) ||
        listen(resources_->listener, 2)) throw std::runtime_error("cannot bind sonar listener");
    worker_ = std::thread([this] { run(); });
}
template<class Codec>
TlsService<Codec>::~TlsService() { stop(); }
template<class Codec>
void TlsService<Codec>::stop() { stopping_ = true; if (worker_.joinable()) worker_.join(); }
template<class Codec>
void TlsService<Codec>::update(Snapshot sample, uint64_t receipt) {
    if (!valid(sample) || receipt > monotonic_us()) throw std::runtime_error("invalid sonar source snapshot");
    std::lock_guard<std::mutex> lock(mutex_);
    if (sample.stream != latest_.stream || sample.sequence <= latest_.sequence || receipt < receipt_)
        throw std::runtime_error("sonar source identity/sequence changed");
    latest_ = sample; receipt_ = receipt;
}
template<class Codec>
void TlsService<Codec>::run() {
    try {
        while (!stopping_) {
            if (!wait_fd(resources_->listener, POLLIN, monotonic_us() + 100'000, stopping_)) continue;
            Fd peer{accept4(resources_->listener, nullptr, nullptr, SOCK_CLOEXEC | SOCK_NONBLOCK)};
            if (peer.fd < 0) continue;
            const int no_delay = 1;
            if (setsockopt(peer.fd, IPPROTO_TCP, TCP_NODELAY, &no_delay, sizeof(no_delay))) continue;
            std::unique_ptr<SSL, decltype(&SSL_free)> ssl(SSL_new(resources_->context), SSL_free);
            if (!ssl || SSL_set_fd(ssl.get(), peer.fd) != 1) continue;
            const auto deadline = monotonic_us() + 1'000'000;
            bool authenticated = false;
            while (!stopping_ && monotonic_us() < deadline) {
                const auto rc = SSL_accept(ssl.get());
                if (rc == 1) { authenticated = SSL_get_verify_result(ssl.get()) == X509_V_OK; break; }
                const auto error = SSL_get_error(ssl.get(), rc);
                const short events = error == SSL_ERROR_WANT_READ ? POLLIN :
                                     error == SSL_ERROR_WANT_WRITE ? POLLOUT : 0;
                if (!events || !wait_fd(peer.fd, events, deadline, stopping_)) break;
            }
            if (!authenticated) continue;
            uint64_t last_nonce = 0;
            uint64_t fence_received = 0;
            uint64_t next_push = 0;
            bool streaming = false;
            while (!stopping_) {
                // OpenSSL may hold an unprocessed TLS record even when
                // SSL_pending reports no already-decrypted application bytes.
                const bool readable = SSL_has_pending(ssl.get()) ||
                    wait_fd(peer.fd, POLLIN, monotonic_us() + (streaming ? 10'000 : 100'000), stopping_);
                if (!readable) {
                    pollfd p{peer.fd, POLLIN, 0};
                    if (poll(&p, 1, 0) > 0 && (p.revents & (POLLERR | POLLHUP | POLLNVAL))) break;
                    if (!streaming) continue;
                }
                if (readable) {
                    std::vector<uint8_t> request(kQueryBytes);
                    uint64_t nonce = 0;
                    if (!transfer(ssl.get(), false, request, stopping_)) {
                        if (!stopping_) std::cerr << "sonar peer read failed or timed out\n";
                        break;
                    }
                    const bool push = decode_subscribe(request, nonce);
                    if ((!push && !decode_query(request, nonce)) || nonce <= last_nonce ||
                        (last_nonce && push != streaming)) break;
                    streaming = push; last_nonce = nonce; fence_received = monotonic_us();
                }
                if (streaming && monotonic_us() < next_push) continue;
                // One frozen in-flight record, latest cache for the next write.
                // No catch-up burst or queue of old observations.
                Snapshot s;
                {
                    std::lock_guard<std::mutex> lock(mutex_); s = latest_;
                    if (receipt_) s.age_us = std::min<uint64_t>(3'600'000'000ULL, latest_.age_us + monotonic_us() - receipt_);
                }
                auto bytes = streaming ? stream_response(last_nonce, s) : response(last_nonce, s);
                const auto write_started = monotonic_us();
                if (!transfer(ssl.get(), true, bytes, stopping_)) break;
                if (std::getenv(Codec::kTraceEnv)) {
                    tcp_info info{}; socklen_t size = sizeof(info);
                    const bool tcp_ok = getsockopt(peer.fd, IPPROTO_TCP, TCP_INFO, &info, &size) == 0;
                    std::cerr << "{\"" << Codec::kTraceField << "\":\"source_write\",\"stream\":" << (streaming ? "true" : "false")
                        << ",\"fence\":" << last_nonce << ",\"sequence\":" << s.sequence
                        << ",\"fence_received_monotonic_us\":" << fence_received
                        << ",\"write_started_monotonic_us\":" << write_started
                        << ",\"write_duration_us\":" << monotonic_us() - write_started
                        << ",\"source_receipt_age_us\":" << s.age_us
                        << ",\"tcp_info_valid\":" << (tcp_ok ? "true" : "false")
                        << ",\"tcp_rtt_us\":" << info.tcpi_rtt
                        << ",\"tcp_unacked\":" << info.tcpi_unacked
                        << ",\"tcp_total_retrans\":" << info.tcpi_total_retrans << "}\n";
                }
                next_push = monotonic_us() + Codec::kPushPeriodUs;
            }
        }
    } catch (const std::exception& e) {
        // No actuator action, recovery equation or GPIO ownership change.
        std::cerr << "sonar diagnostic listener stopped: " << e.what() << '\n';
    }
}
}
