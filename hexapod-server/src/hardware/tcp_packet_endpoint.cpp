#include "tcp_packet_endpoint.hpp"

#include <chrono>
#include <cerrno>
#include <climits>
#include <memory>
#include <sys/stat.h>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <openssl/x509v3.h>

#include "framing.hpp"
#include "hexapod-common.hpp"

namespace {

using Clock = std::chrono::steady_clock;

bool wait_for(int fd, short events, Clock::time_point deadline) {
    while (true) {
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now());
        if (remaining.count() < 0) {
            return false;
        }
        pollfd descriptor{fd, events, 0};
        const int result = ::poll(&descriptor, 1, static_cast<int>(remaining.count()));
        if (result > 0) {
            return (descriptor.revents & events) != 0;
        }
        if (result == 0) {
            return false;
        }
        if (errno != EINTR) {
            return false;
        }
    }
}

bool valid_dns_name(const std::string& host) {
    if (host.empty() || host.size() > 253) return false;
    std::size_t label_length = 0;
    char previous = '\0';
    for (const char ch : host) {
        if (ch == '.') {
            if (label_length == 0 || label_length > 63 || previous == '-') return false;
            label_length = 0;
        } else if ((ch >= 'a' && ch <= 'z') ||
                   (ch >= 'A' && ch <= 'Z') ||
                   (ch >= '0' && ch <= '9') || ch == '-') {
            if (label_length == 0 && ch == '-') return false;
            ++label_length;
        } else {
            return false;
        }
        previous = ch;
    }
    return label_length > 0 && label_length <= 63 && host.back() != '-';
}

}  // namespace

TcpPacketEndpoint::TcpPacketEndpoint(int fd, int timeout_ms)
    : fd_(fd), timeout_ms_(timeout_ms) {}

TcpPacketEndpoint::~TcpPacketEndpoint() {
    disconnect();
    SSL_CTX_free(tls_context_);
}

std::unique_ptr<TcpPacketEndpoint> TcpPacketEndpoint::connect_loopback(uint16_t port,
                                                                        int timeout_ms) {
    if (port == 0 || timeout_ms <= 0) {
        return nullptr;
    }
    const int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd < 0) {
        return nullptr;
    }
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    const int result = ::connect(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address));
    if (result != 0 && errno != EINPROGRESS) {
        ::close(fd);
        return nullptr;
    }
    if (result != 0) {
        const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
        if (!wait_for(fd, POLLOUT, deadline)) {
            ::close(fd);
            return nullptr;
        }
        int error = 0;
        socklen_t length = sizeof(error);
        if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &length) != 0 || error != 0) {
            ::close(fd);
            return nullptr;
        }
    }
    return std::unique_ptr<TcpPacketEndpoint>(new TcpPacketEndpoint(fd, timeout_ms));
}

std::unique_ptr<TcpPacketEndpoint> TcpPacketEndpoint::connect_authenticated(
    const std::string& host, uint16_t port, int timeout_ms,
    const std::string& ca_file, const std::string& client_cert_file,
    const std::string& client_key_file) {
    in_addr address{};
    struct stat key_stat{};
    const bool host_is_ipv4 = ::inet_pton(AF_INET, host.c_str(), &address) == 1;
    if (port == 0 || timeout_ms <= 0 ||
        (!host_is_ipv4 && !valid_dns_name(host)) ||
        ca_file.empty() || client_cert_file.empty() || client_key_file.empty() ||
        ::stat(client_key_file.c_str(), &key_stat) != 0 ||
        !S_ISREG(key_stat.st_mode) || (key_stat.st_mode & 0077) != 0) {
        return nullptr;
    }
    auto endpoint = std::unique_ptr<TcpPacketEndpoint>(
        new TcpPacketEndpoint(-1, timeout_ms));
    endpoint->tls_context_ = SSL_CTX_new(TLS_client_method());
    if (!endpoint->tls_context_ ||
        SSL_CTX_set_min_proto_version(endpoint->tls_context_, TLS1_2_VERSION) != 1 ||
        SSL_CTX_load_verify_locations(endpoint->tls_context_, ca_file.c_str(), nullptr) != 1 ||
        SSL_CTX_use_certificate_file(endpoint->tls_context_, client_cert_file.c_str(),
                                     SSL_FILETYPE_PEM) != 1 ||
        SSL_CTX_use_PrivateKey_file(endpoint->tls_context_, client_key_file.c_str(),
                                    SSL_FILETYPE_PEM) != 1 ||
        SSL_CTX_check_private_key(endpoint->tls_context_) != 1) {
        return nullptr;
    }
    SSL_CTX_set_verify(endpoint->tls_context_, SSL_VERIFY_PEER, nullptr);
    endpoint->host_ = host;
    endpoint->host_is_ipv4_ = host_is_ipv4;
    endpoint->port_ = port;
    endpoint->tls_mode_ = true;
    if (!endpoint->connect_tls()) {
        return nullptr;
    }
    return endpoint;
}

bool TcpPacketEndpoint::connect_tls() {
    if (!tls_mode_ || !tls_context_) {
        return false;
    }
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms_);
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo* raw_addresses = nullptr;
    if (::getaddrinfo(host_.c_str(), nullptr, &hints, &raw_addresses) != 0) {
        return false;
    }
    std::unique_ptr<addrinfo, decltype(&::freeaddrinfo)> addresses(
        raw_addresses, ::freeaddrinfo);
    bool connected = false;
    for (const addrinfo* candidate = addresses.get(); candidate != nullptr;
         candidate = candidate->ai_next) {
        if (candidate->ai_family != AF_INET ||
            candidate->ai_addrlen < sizeof(sockaddr_in) ||
            Clock::now() >= deadline) continue;
        fd_ = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
        if (fd_ < 0) continue;
        const int no_delay = 1;
        if (::setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &no_delay,
                         sizeof(no_delay)) != 0) {
            disconnect();
            continue;
        }
        sockaddr_in address = *reinterpret_cast<const sockaddr_in*>(candidate->ai_addr);
        address.sin_port = htons(port_);
        const int result = ::connect(fd_, reinterpret_cast<sockaddr*>(&address),
                                     sizeof(address));
        if (result == 0) {
            connected = true;
            break;
        }
        if (errno == EINPROGRESS && wait_for(fd_, POLLOUT, deadline)) {
            int error = 0;
            socklen_t length = sizeof(error);
            if (::getsockopt(fd_, SOL_SOCKET, SO_ERROR, &error, &length) == 0 &&
                error == 0) {
                connected = true;
                break;
            }
        }
        disconnect();
    }
    if (!connected) return false;
    tls_session_ = SSL_new(tls_context_);
    if (!tls_session_ || SSL_set_fd(tls_session_, fd_) != 1) {
        disconnect();
        return false;
    }
    X509_VERIFY_PARAM* verify = SSL_get0_param(tls_session_);
    if (host_is_ipv4_) {
        if (X509_VERIFY_PARAM_set1_ip_asc(verify, host_.c_str()) != 1) {
            disconnect();
            return false;
        }
    } else {
        X509_VERIFY_PARAM_set_hostflags(verify, X509_CHECK_FLAG_NO_WILDCARDS);
        if (X509_VERIFY_PARAM_set1_host(verify, host_.c_str(), 0) != 1 ||
            SSL_set_tlsext_host_name(tls_session_, host_.c_str()) != 1) {
            disconnect();
            return false;
        }
    }
    while (true) {
        const int handshake = SSL_connect(tls_session_);
        if (handshake == 1) {
            X509* peer = SSL_get1_peer_certificate(tls_session_);
            const bool verified = peer != nullptr &&
                                  SSL_get_verify_result(tls_session_) == X509_V_OK;
            X509_free(peer);
            if (verified) {
                return true;
            }
            break;
        }
        const int error = SSL_get_error(tls_session_, handshake);
        const short events = error == SSL_ERROR_WANT_READ ? POLLIN :
                             error == SSL_ERROR_WANT_WRITE ? POLLOUT : 0;
        if (events == 0 || !wait_for(fd_, events, deadline)) {
            break;
        }
    }
    disconnect();
    return false;
}

void TcpPacketEndpoint::disconnect() {
    if (tls_session_) {
        SSL_free(tls_session_);
        tls_session_ = nullptr;
    }
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    rx_buffer_.clear();
}

void TcpPacketEndpoint::send_packet(uint16_t seq, uint8_t cmd,
                                    const std::vector<uint8_t>& payload) {
    // A broken authenticated link may only be reopened for a fresh HELLO.
    // Never replay a target or heartbeat into a newly established TLS epoch.
    if (fd_ < 0 && tls_mode_ && cmd == HELLO) {
        connect_tls();
    }
    if (fd_ < 0) {
        return;
    }
    const auto frame = encodePacket(seq, cmd, payload);
    if (frame.empty()) {
        disconnect();
        return;
    }
    std::vector<uint8_t> wire;
    if (tls_mode_) {
        const auto unix_ms = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count());
        wire.reserve(frame.size() + 10);
        wire.push_back(static_cast<uint8_t>(frame.size()));
        wire.push_back(static_cast<uint8_t>(frame.size() >> 8));
        for (unsigned i = 0; i < 8; ++i) {
            wire.push_back(static_cast<uint8_t>(unix_ms >> (8 * i)));
        }
        wire.insert(wire.end(), frame.begin(), frame.end());
    } else {
        wire = frame;
    }
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms_);
    std::size_t written = 0;
    while (written < wire.size()) {
        if (!wait_for(fd_, POLLOUT, deadline)) {
            disconnect();
            return;
        }
        const ssize_t count = tls_mode_
            ? SSL_write(tls_session_, wire.data() + written,
                        static_cast<int>(wire.size() - written))
            : ::send(fd_, wire.data() + written, wire.size() - written,
                     MSG_NOSIGNAL);
        if (count > 0) {
            written += static_cast<std::size_t>(count);
        } else if (tls_mode_) {
            const int error = SSL_get_error(tls_session_, static_cast<int>(count));
            if (error != SSL_ERROR_WANT_READ && error != SSL_ERROR_WANT_WRITE) {
                disconnect();
                return;
            }
            if (!wait_for(fd_, error == SSL_ERROR_WANT_READ ? POLLIN : POLLOUT,
                          deadline)) {
                disconnect();
                return;
            }
        } else if (count == 0 || (errno != EINTR && errno != EAGAIN)) {
            disconnect();
            return;
        }
    }
}

bool TcpPacketEndpoint::recv_packet(DecodedPacket& packet) {
    if (fd_ < 0) {
        return false;
    }
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms_);
    while (!tryDecodePacket(rx_buffer_, packet)) {
        if ((!tls_mode_ || SSL_pending(tls_session_) == 0) &&
            !wait_for(fd_, POLLIN, deadline)) {
            disconnect();
            return false;
        }
        uint8_t bytes[256]{};
        const ssize_t count = tls_mode_
            ? SSL_read(tls_session_, bytes, sizeof(bytes))
            : ::recv(fd_, bytes, sizeof(bytes), 0);
        if (count > 0) {
            rx_buffer_.insert(rx_buffer_.end(), bytes, bytes + count);
            trim_rx_buffer(rx_buffer_, MAX_TRANSPORT_RX_BUFFER_BYTES);
        } else if (count == 0) {
            disconnect();
            return false;
        } else if (tls_mode_) {
            const int error = SSL_get_error(tls_session_, static_cast<int>(count));
            if (error != SSL_ERROR_WANT_READ && error != SSL_ERROR_WANT_WRITE) {
                disconnect();
                return false;
            }
            if (!wait_for(fd_, error == SSL_ERROR_WANT_READ ? POLLIN : POLLOUT,
                          deadline)) {
                disconnect();
                return false;
            }
        } else if (errno != EINTR && errno != EAGAIN) {
            disconnect();
            return false;
        }
    }
    return true;
}

bool TcpPacketEndpoint::send_raw_tls(const std::vector<uint8_t>& bytes) {
    if (!tls_mode_ || fd_ < 0 || bytes.empty()) return false;
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms_);
    std::size_t offset = 0;
    while (offset < bytes.size()) {
        if (!wait_for(fd_, POLLOUT, deadline)) break;
        const int count = SSL_write(tls_session_, bytes.data() + offset,
                                    static_cast<int>(bytes.size() - offset));
        if (count > 0) {
            offset += static_cast<std::size_t>(count);
            continue;
        }
        const int error = SSL_get_error(tls_session_, count);
        if ((error != SSL_ERROR_WANT_READ && error != SSL_ERROR_WANT_WRITE) ||
            !wait_for(fd_, error == SSL_ERROR_WANT_READ ? POLLIN : POLLOUT,
                      deadline)) break;
    }
    if (offset == bytes.size()) return true;
    disconnect();
    return false;
}

bool TcpPacketEndpoint::set_raw_tls_timeout_ms(int timeout_ms) {
    if (!tls_mode_ || timeout_ms < 1 || timeout_ms > 2000) return false;
    timeout_ms_ = timeout_ms;
    return true;
}

std::optional<std::vector<uint8_t>> TcpPacketEndpoint::recv_raw_tls(int timeout_ms) {
    if (!tls_mode_ || fd_ < 0 || timeout_ms < 0) return std::nullopt;
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    while (true) {
        if (SSL_has_pending(tls_session_) == 0 && !wait_for(fd_, POLLIN, deadline))
            return std::vector<uint8_t>{};  // No new bytes; not a fresh state.
        uint8_t bytes[256]{};
        const int count = SSL_read(tls_session_, bytes, sizeof(bytes));
        if (count > 0) return std::vector<uint8_t>(bytes, bytes + count);
        const int error = SSL_get_error(tls_session_, count);
        if (error != SSL_ERROR_WANT_READ && error != SSL_ERROR_WANT_WRITE) break;
        if (!wait_for(fd_, error == SSL_ERROR_WANT_READ ? POLLIN : POLLOUT,
                      deadline)) return std::vector<uint8_t>{};
    }
    disconnect();
    return std::nullopt;
}
