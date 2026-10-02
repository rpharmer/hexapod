#include "tcp_packet_endpoint.hpp"

#include <chrono>
#include <cerrno>
#include <climits>
#include <sys/stat.h>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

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
    const std::string& ipv4_host, uint16_t port, int timeout_ms,
    const std::string& ca_file, const std::string& client_cert_file,
    const std::string& client_key_file) {
    in_addr address{};
    struct stat key_stat{};
    if (port == 0 || timeout_ms <= 0 ||
        ::inet_pton(AF_INET, ipv4_host.c_str(), &address) != 1 ||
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
    endpoint->ipv4_host_ = ipv4_host;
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
    fd_ = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd_ < 0) {
        return false;
    }
    const int no_delay = 1;
    if (::setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &no_delay, sizeof(no_delay)) != 0) {
        disconnect();
        return false;
    }
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port_);
    if (::inet_pton(AF_INET, ipv4_host_.c_str(), &address.sin_addr) != 1) {
        disconnect();
        return false;
    }
    const int result = ::connect(fd_, reinterpret_cast<sockaddr*>(&address), sizeof(address));
    if (result != 0 && errno != EINPROGRESS) {
        disconnect();
        return false;
    }
    if (result != 0) {
        if (!wait_for(fd_, POLLOUT, deadline)) {
            disconnect();
            return false;
        }
        int error = 0;
        socklen_t length = sizeof(error);
        if (::getsockopt(fd_, SOL_SOCKET, SO_ERROR, &error, &length) != 0 || error != 0) {
            disconnect();
            return false;
        }
    }
    tls_session_ = SSL_new(tls_context_);
    if (!tls_session_ || SSL_set_fd(tls_session_, fd_) != 1 ||
        X509_VERIFY_PARAM_set1_ip_asc(SSL_get0_param(tls_session_),
                                       ipv4_host_.c_str()) != 1) {
        disconnect();
        return false;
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

std::optional<std::vector<uint8_t>> TcpPacketEndpoint::recv_raw_tls(int timeout_ms) {
    if (!tls_mode_ || fd_ < 0 || timeout_ms < 0) return std::nullopt;
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    while (true) {
        if (SSL_pending(tls_session_) == 0 && !wait_for(fd_, POLLIN, deadline))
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
