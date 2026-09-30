#include <openssl/ssl.h>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstring>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include "bridge_session.hpp"

namespace {
volatile std::sig_atomic_t stopping = 0;
void stop(int) { stopping = 1; }
int64_t monotonic_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
uint64_t unix_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
}
bool wait_for(int fd, short events, int64_t deadline) {
    while (!stopping && monotonic_ms() < deadline) {
        const int64_t remaining = deadline - monotonic_ms();
        if (remaining <= 0) return false;
        pollfd entry{fd, events, 0};
        const int result = poll(&entry, 1, static_cast<int>(remaining));
        if (result > 0) return (entry.revents & events) != 0;
        if (result == 0 || errno != EINTR) return false;
    }
    return false;
}
struct Fd {
    int value{-1};
    bool serial_owned{false};
    explicit Fd(int fd, bool is_serial = false) : value(fd), serial_owned(is_serial) {}
    ~Fd() {
        if (value >= 0) {
            if (serial_owned) {
                tcflush(value, TCIOFLUSH);
                ioctl(value, TIOCNXCL);
            }
            close(value);
        }
    }
    Fd(const Fd&) = delete;
    Fd& operator=(const Fd&) = delete;
};
struct Peer {
    Fd fd;
    std::unique_ptr<SSL, decltype(&SSL_free)> ssl;
    hexapod_bridge::TlsRecordDecoder decoder;
    int64_t last_record_ms{monotonic_ms()};
    Peer(int socket, SSL_CTX* context)
        : fd(socket), ssl(SSL_new(context), SSL_free) {
        const int no_delay = 1;
        if (setsockopt(socket, IPPROTO_TCP, TCP_NODELAY, &no_delay, sizeof(no_delay)) != 0)
            throw std::runtime_error("cannot configure TCP latency");
        if (!ssl || SSL_set_fd(ssl.get(), socket) != 1)
            throw std::runtime_error("cannot allocate TLS session");
    }
};
struct Options {
    std::string serial, ca, cert, key, listen{"0.0.0.0"};
    int port{9872};
    bool allow_actuation{false};
};
Options options(int argc, char** argv) {
    Options result;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help") {
            std::cout << "hexapod-pi-bridge --serial-device PATH --client-ca PEM "
                         "--bridge-cert PEM --bridge-key PEM [--listen IPv4] "
                         "[--port 9872] [--allow-actuation]\n"
                         "Default: authenticated diagnostics only. No sensor drivers yet.\n";
            std::exit(0);
        }
        if (arg == "--allow-actuation") { result.allow_actuation = true; continue; }
        if (++i >= argc) throw std::runtime_error("missing option value");
        const std::string value = argv[i];
        if (arg == "--serial-device") result.serial = value;
        else if (arg == "--client-ca") result.ca = value;
        else if (arg == "--bridge-cert") result.cert = value;
        else if (arg == "--bridge-key") result.key = value;
        else if (arg == "--listen") result.listen = value;
        else if (arg == "--port") {
            std::size_t end = 0;
            result.port = std::stoi(value, &end);
            if (end != value.size()) throw std::runtime_error("invalid port");
        } else throw std::runtime_error("unknown option: " + arg);
    }
    in_addr address{};
    if (result.serial.empty() || result.ca.empty() || result.cert.empty() ||
        result.key.empty() || result.port < 1 || result.port > 65535 ||
        inet_pton(AF_INET, result.listen.c_str(), &address) != 1)
        throw std::runtime_error("serial device, TLS credentials and a valid IPv4 listener/port are required");
    return result;
}
int serial_open(const std::string& path) {
    const int fd = open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) throw std::runtime_error(errno == EBUSY
        ? "serial device is busy" : "cannot open serial device");
    termios config{};
    if (flock(fd, LOCK_EX | LOCK_NB) != 0 || ioctl(fd, TIOCEXCL) != 0) {
        close(fd);
        throw std::runtime_error("serial device is busy or not a tty");
    }
    if (tcgetattr(fd, &config) != 0) {
        ioctl(fd, TIOCNXCL);
        close(fd);
        throw std::runtime_error("cannot read serial settings");
    }
    cfmakeraw(&config);
    config.c_cflag |= CLOCAL | CREAD;
    config.c_cflag &= ~CRTSCTS;
    cfsetispeed(&config, B115200);
    cfsetospeed(&config, B115200);
    config.c_cc[VMIN] = 0;
    config.c_cc[VTIME] = 0;
    if (tcsetattr(fd, TCSANOW, &config) != 0 || tcflush(fd, TCIOFLUSH) != 0) {
        ioctl(fd, TIOCNXCL);
        close(fd);
        throw std::runtime_error("cannot configure serial device");
    }
    return fd;
}
bool handshake(Peer& peer) {
    const int64_t deadline = monotonic_ms() + 1000;
    while (!stopping) {
        const int result = SSL_accept(peer.ssl.get());
        if (result == 1)
            return SSL_get_verify_result(peer.ssl.get()) == X509_V_OK;
        const int error = SSL_get_error(peer.ssl.get(), result);
        const short events = error == SSL_ERROR_WANT_READ ? POLLIN :
                             error == SSL_ERROR_WANT_WRITE ? POLLOUT : 0;
        if (!events || !wait_for(peer.fd.value, events, deadline)) return false;
    }
    return false;
}
bool send_frame(int serial, Peer& peer, const hexapod_bridge::Action& action) {
    const int64_t deadline = monotonic_ms() + 100;
    std::size_t offset = 0;
    while (offset < action.frame.size()) {
        if (stopping || monotonic_ms() >= deadline) return false;
        const bool to_serial = action.destination == hexapod_bridge::Destination::Uart;
        const int count = to_serial
            ? static_cast<int>(write(serial, action.frame.data() + offset,
                                     action.frame.size() - offset))
            : SSL_write(peer.ssl.get(), action.frame.data() + offset,
                        static_cast<int>(action.frame.size() - offset));
        if (count > 0) { offset += count; continue; }
        short events = POLLOUT;
        if (to_serial) {
            if (count == 0 || (errno != EAGAIN && errno != EINTR)) return false;
        } else {
            const int error = SSL_get_error(peer.ssl.get(), count);
            if (error == SSL_ERROR_WANT_READ) events = POLLIN;
            else if (error != SSL_ERROR_WANT_WRITE) return false;
        }
        if (!wait_for(to_serial ? serial : peer.fd.value, events, deadline)) return false;
    }
    return !action.close_connection;
}
void run(const Options& opts) {
    if (unix_ms() < 1704067200000ULL)
        throw std::runtime_error("valid wall clock required for certificates and command age");
    struct stat key{};
    if (stat(opts.key.c_str(), &key) != 0 || !S_ISREG(key.st_mode) ||
        key.st_uid != geteuid() || (key.st_mode & 0077) != 0)
        throw std::runtime_error("bridge private key must be owner-only and owned by this service user");
    std::unique_ptr<SSL_CTX, decltype(&SSL_CTX_free)> context(
        SSL_CTX_new(TLS_server_method()), SSL_CTX_free);
    if (!context || SSL_CTX_set_min_proto_version(context.get(), TLS1_2_VERSION) != 1 ||
        SSL_CTX_load_verify_locations(context.get(), opts.ca.c_str(), nullptr) != 1 ||
        SSL_CTX_use_certificate_chain_file(context.get(), opts.cert.c_str()) != 1 ||
        SSL_CTX_use_PrivateKey_file(context.get(), opts.key.c_str(), SSL_FILETYPE_PEM) != 1 ||
        SSL_CTX_check_private_key(context.get()) != 1)
        throw std::runtime_error("invalid TLS credentials");
    SSL_CTX_set_verify(context.get(), SSL_VERIFY_PEER | SSL_VERIFY_FAIL_IF_NO_PEER_CERT, nullptr);
    SSL_CTX_set_options(context.get(), SSL_OP_NO_TICKET | SSL_OP_NO_RENEGOTIATION);
    SSL_CTX_set_session_cache_mode(context.get(), SSL_SESS_CACHE_OFF);
    Fd serial(serial_open(opts.serial), true);
    Fd listener(socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0));
    const int reuse = 1;
    setsockopt(listener.value, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(opts.port);
    inet_pton(AF_INET, opts.listen.c_str(), &address.sin_addr);
    if (listener.value < 0 || bind(listener.value, reinterpret_cast<sockaddr*>(&address),
                                   sizeof(address)) != 0 || listen(listener.value, 4) != 0)
        throw std::runtime_error("cannot open listener");
    hexapod_bridge::BridgeSession session(opts.allow_actuation);
    std::unique_ptr<Peer> peer;
    // A restarted daemon must not inherit a still-live Pico USB owner.
    const int64_t startup_release = monotonic_ms() + session.kOwnerReleaseQuarantineMs;
    auto disconnect = [&](const char* reason) {
        if (!peer) return;
        shutdown(peer->fd.value, SHUT_RDWR);
        peer.reset();
        session.disconnect(monotonic_ms());
        tcflush(serial.value, TCIOFLUSH);
        const auto& count = session.counters();
        std::cerr << "epoch=" << session.epoch() << " closed=" << reason
                  << " requests=" << count.forwarded_requests
                  << " replies=" << count.forwarded_responses
                  << " stale=" << count.discarded_uart_frames
                  << " timeouts=" << count.response_timeouts << '\n';
    };
    auto apply = [&](const hexapod_bridge::Action& action) {
        if (peer && !send_frame(serial.value, *peer, action)) disconnect("protocol-or-write");
    };
    std::cerr << "listening=" << opts.listen << ':' << opts.port
              << " mutual-tls mode=" << (opts.allow_actuation ? "actuation-opt-in" : "diagnostics-only")
              << " startup-quarantine-ms=" << session.kOwnerReleaseQuarantineMs << std::endl;
    while (!stopping) {
        pollfd fds[]{{listener.value, POLLIN, 0}, {serial.value, POLLIN, 0},
                     {peer ? peer->fd.value : -1, POLLIN, 0}};
        const int result = poll(fds, 3, 2);
        if (result < 0 && errno == EINTR) continue;
        if (result < 0) throw std::runtime_error("poll failed");
        if (fds[1].revents & (POLLERR | POLLHUP | POLLNVAL)) {
            disconnect("usb-lost");
            throw std::runtime_error("USB serial device disconnected; restarting required");
        }
        if (fds[2].revents & (POLLERR | POLLHUP | POLLNVAL)) disconnect("network-lost");
        if (fds[0].revents & POLLIN) {
            const int incoming = accept4(listener.value, nullptr, nullptr, SOCK_CLOEXEC | SOCK_NONBLOCK);
            if (incoming >= 0) {
                if (peer || monotonic_ms() < startup_release) close(incoming);
                else {
                    auto candidate = std::make_unique<Peer>(incoming, context.get());
                    if (handshake(*candidate) && session.connect(monotonic_ms())) {
                        tcflush(serial.value, TCIOFLUSH);
                        peer = std::move(candidate);
                        std::cerr << "epoch=" << session.epoch() << " authenticated\n";
                    } else std::cerr << "connection rejected: authentication or owner quarantine\n";
                }
            }
        }
        if (peer && ((fds[2].revents & POLLIN) || SSL_pending(peer->ssl.get()) > 0)) {
            uint8_t bytes[512];
            const int count = SSL_read(peer->ssl.get(), bytes, sizeof(bytes));
            if (count <= 0) {
                const int error = SSL_get_error(peer->ssl.get(), count);
                if (error != SSL_ERROR_WANT_READ && error != SSL_ERROR_WANT_WRITE)
                    disconnect("tls-read");
            } else {
                for (int i = 0; i < count && peer; ++i) {
                    std::vector<uint8_t> frame;
                    const auto decoded = peer->decoder.byte(bytes[i], unix_ms(), frame);
                    if (decoded == hexapod_bridge::TlsRecordDecoder::Result::Reject)
                        disconnect("stale-or-invalid-record");
                    else if (decoded == hexapod_bridge::TlsRecordDecoder::Result::Complete) {
                        peer->last_record_ms = monotonic_ms();
                        for (const auto byte : frame) {
                            if (!peer) break;
                            apply(session.network_byte(byte, monotonic_ms()));
                        }
                    }
                }
            }
        }
        if (fds[1].revents & POLLIN) {
            uint8_t bytes[512];
            const int count = static_cast<int>(read(serial.value, bytes, sizeof(bytes)));
            if (count < 0 && errno != EAGAIN && errno != EINTR) {
                disconnect("usb-read");
                throw std::runtime_error("USB serial read failed");
            }
            for (int i = 0; i < count; ++i) apply(session.uart_byte(bytes[i], monotonic_ms()));
        }
        if (peer) {
            apply(session.tick(monotonic_ms()));
            if (peer && monotonic_ms() - peer->last_record_ms >= 2000)
                disconnect("idle-no-heartbeat");
        }
    }
    disconnect("service-stop");
}
} // namespace

int main(int argc, char** argv) {
    signal(SIGINT, stop);
    signal(SIGTERM, stop);
    signal(SIGPIPE, SIG_IGN);
    try { run(options(argc, argv)); return 0; }
    catch (const std::exception& error) {
        std::cerr << "bridge stopped: " << error.what() << '\n';
        return 1;
    }
}
