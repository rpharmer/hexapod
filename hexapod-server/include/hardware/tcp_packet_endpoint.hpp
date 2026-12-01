#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <openssl/ssl.h>

#include "hardware_bridge.hpp"

// Loopback bench transport or authenticated remote hardware transport.
class TcpPacketEndpoint final : public IPacketEndpoint {
public:
    static std::unique_ptr<TcpPacketEndpoint> connect_loopback(uint16_t port,
                                                                int timeout_ms);
    static std::unique_ptr<TcpPacketEndpoint> connect_authenticated(
        const std::string& host, uint16_t port, int timeout_ms,
        const std::string& ca_file, const std::string& client_cert_file,
        const std::string& client_key_file);
    ~TcpPacketEndpoint() override;

    TcpPacketEndpoint(const TcpPacketEndpoint&) = delete;
    TcpPacketEndpoint& operator=(const TcpPacketEndpoint&) = delete;

    void send_packet(uint16_t seq, uint8_t cmd,
                     const std::vector<uint8_t>& payload) override;
    bool recv_packet(DecodedPacket& packet) override;

    // Separate async-v1 diagnostic consumer only. These methods do not add
    // legacy Pico framing or replay bytes across a TLS reconnect.
    bool send_raw_tls(const std::vector<uint8_t>& bytes);
    std::optional<std::vector<uint8_t>> recv_raw_tls(int timeout_ms);
    // Single-owner diagnostic users may separate handshake and I/O budgets.
    bool set_raw_tls_timeout_ms(int timeout_ms);

private:
    TcpPacketEndpoint(int fd, int timeout_ms);
    bool connect_tls();
    void disconnect();

    int fd_{-1};
    int timeout_ms_{100};
    bool tls_mode_{false};
    std::string host_{};
    bool host_is_ipv4_{false};
    uint16_t port_{0};
    SSL_CTX* tls_context_{nullptr};
    SSL* tls_session_{nullptr};
    std::vector<uint8_t> rx_buffer_{};
};
