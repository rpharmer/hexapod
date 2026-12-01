#include <openssl/ssl.h>

#include <arpa/inet.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstring>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "async_link_protocol.hpp"
#include "async_clock_health.hpp"
#include "async_outbound_queue.hpp"
#include "async_state_timing.hpp"
#include "async_usb_work_coordinator.hpp"
#include "bridge_session.hpp"
#include "protocol_codec.hpp"

namespace {
volatile std::sig_atomic_t stopping = 0;
void stop(int) { stopping = 1; }
int64_t monotonic_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
int64_t monotonic_us() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
uint64_t unix_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
}
uint64_t unix_us() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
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
    hexapod_bridge::async_link::Decoder async_decoder;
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
    std::string serial, ca, cert, key, listen{"0.0.0.0"}, listen_interface, rearm_file;
    int port{9872};
    bool allow_actuation{false};
    bool async_readonly{false};
    bool async_drive{false};
    uint32_t clock_uncertainty_us{0};
};
Options options(int argc, char** argv) {
    Options result;
    bool listen_option_seen = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help") {
            std::cout << "hexapod-pi-bridge --serial-device PATH --client-ca PEM "
                         "--bridge-cert PEM --bridge-key PEM "
                         "[--listen IPv4 | --listen-interface NAME] "
                         "[--port 9872] [--allow-actuation] [--async-readonly | "
                         "--async-drive --rearm-file PATH --clock-uncertainty-us N]\n"
                         "Default: authenticated diagnostics only. No sensor drivers yet.\n";
            std::exit(0);
        }
        if (arg == "--allow-actuation") { result.allow_actuation = true; continue; }
        if (arg == "--async-readonly") { result.async_readonly = true; continue; }
        if (arg == "--async-drive") { result.async_drive = true; continue; }
        if (++i >= argc) throw std::runtime_error("missing option value");
        const std::string value = argv[i];
        if (arg == "--serial-device") result.serial = value;
        else if (arg == "--client-ca") result.ca = value;
        else if (arg == "--bridge-cert") result.cert = value;
        else if (arg == "--bridge-key") result.key = value;
        else if (arg == "--listen") {
            result.listen = value;
            listen_option_seen = true;
        }
        else if (arg == "--listen-interface") result.listen_interface = value;
        else if (arg == "--rearm-file") result.rearm_file = value;
        else if (arg == "--clock-uncertainty-us") {
            std::size_t end = 0;
            const auto parsed = std::stoull(value, &end);
            if (end != value.size() || parsed > 50'000)
                throw std::runtime_error("clock uncertainty must be 0..50000 us");
            result.clock_uncertainty_us = static_cast<uint32_t>(parsed);
        }
        else if (arg == "--port") {
            std::size_t end = 0;
            result.port = std::stoi(value, &end);
            if (end != value.size()) throw std::runtime_error("invalid port");
        } else throw std::runtime_error("unknown option: " + arg);
    }
    in_addr address{};
    if (!result.listen_interface.empty()) {
        if (listen_option_seen || result.listen_interface.size() >= IFNAMSIZ ||
            result.listen_interface.find_first_not_of(
                "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.-")
                != std::string::npos)
            throw std::runtime_error("invalid or conflicting listener interface");
    }
    if (result.async_readonly && (result.allow_actuation || result.async_drive))
        throw std::runtime_error("--async-readonly cannot be combined with --allow-actuation");
    if (result.async_drive && (!result.allow_actuation || result.rearm_file.empty() ||
                               result.clock_uncertainty_us == 0))
        throw std::runtime_error("--async-drive requires --allow-actuation, --rearm-file and a measured clock bound");
    if (!result.async_drive && !result.rearm_file.empty())
        throw std::runtime_error("--rearm-file is only valid with --async-drive");
    if (result.serial.empty() || result.ca.empty() || result.cert.empty() ||
        result.key.empty() || result.port < 1 || result.port > 65535 ||
        inet_pton(AF_INET, result.listen.c_str(), &address) != 1)
        throw std::runtime_error("serial device, TLS credentials and a valid IPv4 listener/port are required");
    return result;
}

std::string interface_ipv4(const std::string& name) {
    ifaddrs* raw = nullptr;
    if (getifaddrs(&raw) != 0)
        throw std::runtime_error("cannot inspect listener interface");
    std::unique_ptr<ifaddrs, decltype(&freeifaddrs)> addresses(raw, freeifaddrs);
    std::string selected;
    for (const ifaddrs* entry = addresses.get(); entry != nullptr; entry = entry->ifa_next) {
        if (!entry->ifa_addr || name != entry->ifa_name ||
            entry->ifa_addr->sa_family != AF_INET || !(entry->ifa_flags & IFF_UP))
            continue;
        char buffer[INET_ADDRSTRLEN]{};
        const auto* address = reinterpret_cast<const sockaddr_in*>(entry->ifa_addr);
        if (!inet_ntop(AF_INET, &address->sin_addr, buffer, sizeof(buffer)))
            throw std::runtime_error("cannot format listener interface IPv4");
        if (name == "lo" && std::strcmp(buffer, "127.0.0.1") != 0)
            continue;
        if (!selected.empty() && selected != buffer)
            throw std::runtime_error("listener interface has multiple IPv4 addresses");
        selected = buffer;
    }
    if (selected.empty()) throw std::runtime_error("listener interface has no active IPv4");
    return selected;
}

void check_interface_unchanged(const Options& opts, int64_t& last_check_ms) {
    if (opts.listen_interface.empty()) return;
    const int64_t now = monotonic_ms();
    if (last_check_ms != 0 && now - last_check_ms < 1000) return;
    last_check_ms = now;
    if (interface_ipv4(opts.listen_interface) != opts.listen)
        throw std::runtime_error("listener interface IPv4 changed; fresh session required");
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
bool send_frame(int serial, Peer& peer, const hexapod_bridge::Action& action,
                int64_t earlier_deadline_ms = 0) {
    const int64_t deadline = earlier_deadline_ms > 0
        ? std::min(monotonic_ms() + 100, earlier_deadline_ms)
        : monotonic_ms() + 100;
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

// An operator provisions this owner-only file for one session. Consuming it
// prevents a supervised daemon restart or reconnect from silently re-arming.
bool consume_rearm_file(const std::string& path) {
    if (path.empty() || path.front() != '/') return false;
    const auto separator = path.find_last_of('/');
    const std::string directory = separator == 0 ? "/" : path.substr(0, separator);
    struct stat parent{};
    if (stat(directory.c_str(), &parent) != 0 || !S_ISDIR(parent.st_mode) ||
        parent.st_uid != geteuid() || (parent.st_mode & 0022) != 0) return false;
    Fd token(open(path.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW));
    if (token.value < 0) return false;
    struct stat opened{}, named{};
    if (fstat(token.value, &opened) != 0 || lstat(path.c_str(), &named) != 0 ||
        !S_ISREG(opened.st_mode) || !S_ISREG(named.st_mode) ||
        opened.st_uid != geteuid() || (opened.st_mode & 0077) != 0 ||
        opened.st_dev != named.st_dev || opened.st_ino != named.st_ino ||
        opened.st_size != 15) return false;
    const uint64_t modified_us =
        static_cast<uint64_t>(opened.st_mtim.tv_sec) * 1'000'000ULL +
        static_cast<uint64_t>(opened.st_mtim.tv_nsec) / 1000ULL;
    const uint64_t now_us = unix_us();
    if (now_us < modified_us || now_us - modified_us > 60'000'000ULL)
        return false;
    char contents[16]{};
    if (read(token.value, contents, 15) != 15 ||
        std::memcmp(contents, "REARM_ASYNC_V1\n", 15) != 0) return false;
    return unlink(path.c_str()) == 0;
}

// Separate async-v1 path; read-only mode never sends a target or enable.
void run_async_link(const Options& opts, int serial, int listener, SSL_CTX* context) {
    namespace link = hexapod_bridge::async_link;
    const bool drive = opts.async_drive;
    const bool trace_usb = std::getenv("HEXAPOD_ASYNC_USB_TRACE") != nullptr;
    constexpr int64_t kOwnerQuarantineMs = 2200;
    constexpr int64_t kResponseDeadlineMs = 150;
    constexpr int64_t kStatePeriodMs = 20;
    constexpr uint32_t kStateValidityUs = 100'000;
    constexpr int64_t kMaximumTargetLeaseUs = 100'000;
    // Leave margin inside the async-v1 100 ms state validity window.
    constexpr int64_t kNetworkSendBudgetMs = 90;
    std::unique_ptr<Peer> peer;
    hexapod_bridge::AsyncOutboundQueue outbound;
    hexapod_bridge::AsyncUsbWorkCoordinator coordinator(
        20'000, 180'000, 100'000, kStateValidityUs,
        2'000, kMaximumTargetLeaseUs);
    std::vector<uint8_t> usb_rx;
    int64_t next_connect_ms = monotonic_ms() + kOwnerQuarantineMs;
    int64_t hello_deadline_ms = 0;
    int64_t next_state_ms = 0;
    int64_t response_deadline_ms = 0;
    uint16_t pico_sequence = 0;
    uint16_t pending_sequence = 0;
    uint8_t pending_command = 0;
    uint64_t pending_started_unix_us = 0;
    int64_t pending_started_monotonic_us = 0;
    uint64_t epoch = 0;
    uint64_t state_sequence = 0;
    uint64_t pending_work_id = 0;
    uint64_t pending_target_ack_sequence = 0;
    int64_t pending_target_expires_us = 0;
    bool rearm_consumed = false;
    bool servo_armed = false;
    bool ready = false;
    bool tls_write_wants_read = false;
    uint64_t previous_clock_wall_us = 0;
    int64_t previous_clock_monotonic_us = 0;
    int64_t last_health_log_ms = 0;
    auto disconnect = [&](const char* reason) {
        if (!peer) return;
        shutdown(peer->fd.value, SHUT_RDWR);
        peer.reset();
        outbound.clear();
        coordinator.disconnect();
        tls_write_wants_read = false;
        tcflush(serial, TCIOFLUSH);
        usb_rx.clear();
        pending_command = 0;
        pending_started_unix_us = 0;
        pending_started_monotonic_us = 0;
        ready = false;
        epoch = 0;
        state_sequence = 0;
        pending_work_id = 0;
        pending_target_ack_sequence = 0;
        pending_target_expires_us = 0;
        servo_armed = false;
        next_connect_ms = monotonic_ms() + kOwnerQuarantineMs;
        std::cerr << (drive ? "async-drive" : "async-readonly")
                  << " closed=" << reason << '\n';
        if (drive && rearm_consumed) stopping = 1;
    };
    auto send = [&](hexapod_bridge::Destination destination,
                    const std::vector<uint8_t>& bytes,
                    int64_t state_deadline_ms) {
        if (!peer) return false;
        if (destination == hexapod_bridge::Destination::Network) {
            const int64_t now_ms = monotonic_ms();
            const bool queued = bytes.size() > 6 &&
                ((bytes[6] == static_cast<uint8_t>(link::Kind::Hello) ||
                  bytes[6] == static_cast<uint8_t>(link::Kind::DriveHello))
                    ? outbound.enqueue_hello(bytes, now_ms + kNetworkSendBudgetMs)
                    : bytes[6] == static_cast<uint8_t>(link::Kind::State) &&
                      state_deadline_ms > now_ms &&
                      outbound.enqueue_state(bytes,
                          std::min(now_ms + kNetworkSendBudgetMs, state_deadline_ms)));
            if (!queued && drive && bytes.size() > 6 &&
                bytes[6] == static_cast<uint8_t>(link::Kind::TargetAck) &&
                outbound.enqueue_control(bytes, now_ms + kNetworkSendBudgetMs))
                return true;
            if (queued) return true;
        } else if (destination == hexapod_bridge::Destination::Uart &&
                   send_frame(serial, *peer, {destination, bytes, false},
                              state_deadline_ms)) {
            return true;
        }
        disconnect("write-failed");
        return false;
    };
    auto request = [&](uint8_t command, const std::vector<uint8_t>& payload,
                       int64_t serial_deadline_ms = 0) {
        if (!peer || pending_command != 0) return false;
        // Begin the acquisition bound before any potentially blocking USB write.
        const uint64_t request_unix_us = unix_us();
        const int64_t request_monotonic_us = monotonic_us();
        const int64_t request_monotonic_ms = monotonic_ms();
        if (++pico_sequence == 0) ++pico_sequence;
        const auto bytes = encodePacket(pico_sequence, command, payload);
        if (!send(hexapod_bridge::Destination::Uart, bytes,
                  serial_deadline_ms)) return false;
        pending_sequence = pico_sequence;
        pending_command = command;
        pending_started_unix_us = request_unix_us;
        pending_started_monotonic_us = request_monotonic_us;
        response_deadline_ms = request_monotonic_ms + kResponseDeadlineMs;
        if (trace_usb) std::cerr << "async-usb request command=" << unsigned(command)
            << " sequence=" << pending_sequence << " started-us=" << request_monotonic_us << '\n';
        return true;
    };
    auto send_target_ack = [&](uint64_t sequence, link::TargetAckCode code) {
        return send(hexapod_bridge::Destination::Network,
                    link::encode({link::Kind::TargetAck, epoch, sequence,
                                  unix_us(), 0, {static_cast<uint8_t>(code)}}), 0);
    };
    std::cerr << "listening=" << opts.listen << ':' << opts.port
              << " mutual-tls mode=" << (drive ? "async-drive" : "async-readonly")
              << " startup-quarantine-ms="
              << kOwnerQuarantineMs << std::endl;
    int64_t last_interface_check_ms = 0;
    while (!stopping) {
        check_interface_unchanged(opts, last_interface_check_ms);
        if (drive) {
            const int64_t now_mono_us = monotonic_us();
            const uint64_t now_wall_us = unix_us();
            if (previous_clock_monotonic_us != 0 &&
                !hexapod_bridge::async_clock_health::wall_clock_continuous(
                    previous_clock_wall_us, previous_clock_monotonic_us,
                    now_wall_us, now_mono_us, opts.clock_uncertainty_us)) {
                disconnect("local-clock-step");
                throw std::runtime_error("async drive clock changed beyond measured bound");
            }
            previous_clock_wall_us = now_wall_us;
            previous_clock_monotonic_us = now_mono_us;
        }
        pollfd fds[]{{listener, POLLIN, 0}, {serial, POLLIN, 0},
                     {peer ? peer->fd.value : -1,
                      static_cast<short>(POLLIN |
                          (outbound.front() && !tls_write_wants_read ? POLLOUT : 0)), 0}};
        const int result = poll(fds, 3, 2);
        if (result < 0 && errno == EINTR) continue;
        if (result < 0) throw std::runtime_error("async-readonly poll failed");
        if (fds[1].revents & (POLLERR | POLLHUP | POLLNVAL)) {
            disconnect("usb-lost");
            throw std::runtime_error("USB serial device disconnected; restarting required");
        }
        if (fds[2].revents & (POLLERR | POLLHUP | POLLNVAL))
            disconnect("network-lost");
        if (fds[0].revents & POLLIN) {
            const int incoming = accept4(listener, nullptr, nullptr,
                                         SOCK_CLOEXEC | SOCK_NONBLOCK);
            if (incoming >= 0) {
                if (peer || monotonic_ms() < next_connect_ms) close(incoming);
                else {
                    auto candidate = std::make_unique<Peer>(incoming, context);
                    if (handshake(*candidate)) {
                        tcflush(serial, TCIOFLUSH);
                        usb_rx.clear();
                        peer = std::move(candidate);
                        hello_deadline_ms = monotonic_ms() + 1000;
                        std::cerr << (drive ? "async-drive" : "async-readonly")
                                  << " authenticated\n";
                    } else std::cerr << (drive ? "async-drive" : "async-readonly")
                                     << " authentication rejected\n";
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
                    link::Message message{};
                    const auto decoded = peer->async_decoder.byte(bytes[i], message);
                    if (decoded == link::Decoder::Result::Reject) {
                        disconnect("invalid-async-frame");
                    } else if (decoded == link::Decoder::Result::Complete) {
                        const uint64_t now_us = unix_ms() * 1000;
                        if (epoch == 0) {
                            if (message.kind != (drive ? link::Kind::DriveHello
                                                       : link::Kind::Hello) ||
                                !message.payload.empty() ||
                                message.created_unix_us > now_us + 20'000 ||
                                (now_us > message.created_unix_us &&
                                 now_us - message.created_unix_us > 100'000)) {
                                disconnect("unexpected-or-stale-async-hello");
                            } else {
                                epoch = message.epoch;
                                request(HELLO, protocol::encode_hello_request(
                                    {PROTOCOL_VERSION,
                                     drive ? uint8_t(CAPABILITY_TARGET_WATCHDOG |
                                                     CAPABILITY_SAFE_BOOT_OUTPUTS_OFF)
                                           : uint8_t{0}}));
                            }
                        } else if (drive && ready &&
                                   coordinator.state_sample_fresh(monotonic_us()) &&
                                   message.kind == link::Kind::Target &&
                                   message.epoch == epoch) {
                            const auto lease = link::remaining_validity_us(
                                message, unix_us(), opts.clock_uncertainty_us);
                            if (trace_usb) std::cerr << "async-target ingress sequence=" << message.sequence
                                << " wire-lease-us=" << message.valid_for_us
                                << " remaining-lease-us=" << (lease ? *lease : 0)
                                << " clock-budget-us=" << opts.clock_uncertainty_us << '\n';
                            std::array<float, kProtocolJointCount> positions{};
                            if (!lease || !link::decode_target_payload(message.payload, positions)) {
                                disconnect("invalid-or-expired-target");
                            } else {
                                const auto offered = coordinator.offer_target(
                                    epoch, message.sequence, positions, *lease,
                                    monotonic_us());
                                if (offered != hexapod_bridge::TargetOfferResult::Accepted &&
                                    offered != hexapod_bridge::TargetOfferResult::ReplacedPending)
                                    disconnect("invalid-or-expired-target");
                                else send_target_ack(message.sequence,
                                                     link::TargetAckCode::Accepted);
                            }
                        } else {
                            disconnect("unexpected-async-message");
                        }
                    }
                }
            }
        }
        if (fds[1].revents & POLLIN) {
            uint8_t bytes[512];
            const int count = static_cast<int>(read(serial, bytes, sizeof(bytes)));
            if (count < 0 && errno != EAGAIN && errno != EINTR) {
                disconnect("usb-read");
                throw std::runtime_error("USB serial read failed");
            }
            if (count > 0 && peer) {
                if (trace_usb) std::cerr << "async-usb receive bytes=" << count
                    << " pending-command=" << unsigned(pending_command)
                    << " pending-sequence=" << pending_sequence
                    << " request-age-us=" << monotonic_us()-pending_started_monotonic_us << '\n';
                usb_rx.insert(usb_rx.end(), bytes, bytes + count);
                trim_rx_buffer(usb_rx, MAX_TRANSPORT_RX_BUFFER_BYTES);
                DecodedPacket packet{};
                while (peer && tryDecodePacket(usb_rx, packet)) {
                    if (trace_usb) std::cerr << "async-usb decoded command=" << unsigned(packet.cmd)
                        << " sequence=" << packet.seq << " payload-bytes=" << packet.payload.size() << '\n';
                    if (pending_command == 0 || packet.seq != pending_sequence)
                        continue;  // Old response, never forwarded as a new sample.
                    const uint8_t completed = pending_command;
                    const uint64_t completed_work_id = pending_work_id;
                    const uint64_t completed_started_unix_us = pending_started_unix_us;
                    const int64_t completed_started_monotonic_us = pending_started_monotonic_us;
                    pending_command = 0;
                    pending_work_id = 0;
                    pending_started_unix_us = 0;
                    pending_started_monotonic_us = 0;
                    if (packet.cmd != ACK || monotonic_ms() >= response_deadline_ms) {
                        disconnect("pico-nack-or-timeout");
                        break;
                    }
                    if (completed == HELLO) {
                        protocol::HelloAck hello{};
                        if (!protocol::decode_hello_ack(packet.payload, hello) ||
                            hello.version != PROTOCOL_VERSION ||
                            hello.status != STATUS_OK ||
                            (drive && (hello.capabilities &
                                (CAPABILITY_TARGET_WATCHDOG | CAPABILITY_SAFE_BOOT_OUTPUTS_OFF)) !=
                                (CAPABILITY_TARGET_WATCHDOG | CAPABILITY_SAFE_BOOT_OUTPUTS_OFF))) {
                            disconnect("pico-version-or-status");
                            break;
                        }
                        request(GET_SERVOS_ENABLED, {});
                    } else if (completed == GET_SERVOS_ENABLED) {
                        protocol::ServoEnabled enabled{};
                        if (!protocol::decode_servo_enabled(packet.payload, enabled)) {
                            disconnect("invalid-servo-output-readback");
                            break;
                        }
                        if (ready && drive && pending_target_ack_sequence != 0) {
                            if (!std::all_of(enabled.begin(), enabled.end(),
                                             [](uint8_t bit) { return bit == 1; }) ||
                                monotonic_us() >= pending_target_expires_us ||
                                !coordinator.check_deadlines(monotonic_us())) {
                                disconnect("servo-enable-readback-or-target-expired");
                                break;
                            }
                            servo_armed = true;
                            if (!send_target_ack(pending_target_ack_sequence,
                                                 link::TargetAckCode::AppliedByPico)) break;
                            pending_target_ack_sequence = 0;
                        } else {
                            const bool all_disabled = std::all_of(
                                enabled.begin(), enabled.end(),
                                [](uint8_t bit) { return bit == 0; });
                            if (!all_disabled) {
                                disconnect("servo-output-not-disabled");
                                break;
                            }
                            if (drive && !consume_rearm_file(opts.rearm_file)) {
                                disconnect("servo-output-or-operator-rearm-failed");
                                break;
                            }
                            if (drive) {
                                rearm_consumed = true;
                                coordinator.begin_epoch(epoch, monotonic_us());
                                if (coordinator.faulted() ||
                                    !coordinator.authorize_epoch(epoch, {
                                        uint8_t(CAPABILITY_TARGET_WATCHDOG |
                                                CAPABILITY_SAFE_BOOT_OUTPUTS_OFF),
                                        true, true})) {
                                    disconnect("drive-authorization-failed");
                                    break;
                                }
                            }
                            const link::Message hello{
                                drive ? link::Kind::DriveHello : link::Kind::Hello,
                                epoch, 0, unix_us(), 0,
                                drive ? std::vector<uint8_t>{uint8_t(
                                    CAPABILITY_TARGET_WATCHDOG |
                                    CAPABILITY_SAFE_BOOT_OUTPUTS_OFF)}
                                      : std::vector<uint8_t>{}};
                            if (!send(hexapod_bridge::Destination::Network,
                                      link::encode(hello), 0)) break;
                            ready = true;
                            next_state_ms = monotonic_ms();
                        }
                    } else if (completed == GET_FULL_HARDWARE_STATE) {
                        if (drive) {
                            const auto result = coordinator.complete(
                                completed_work_id, true, monotonic_us());
                            if (!result || result->kind !=
                                               hexapod_bridge::AsyncUsbWorkKind::ReadState) {
                                disconnect("state-work-mismatch");
                                break;
                            }
                            state_sequence = result->state_sequence - 1;
                        }
                        if (!hexapod_bridge::state_reply_within_lease(
                                completed_started_monotonic_us, monotonic_us(),
                                kStateValidityUs)) {
                            disconnect("stale-pico-state");
                            break;
                        }
                        const link::Message sample{link::Kind::State, epoch,
                                                   ++state_sequence,
                                                   completed_started_unix_us,
                                                   kStateValidityUs,
                                                   packet.payload};
                        if (!link::valid_message(sample)) {
                            disconnect("invalid-pico-state");
                            break;
                        }
                        if (!send(hexapod_bridge::Destination::Network,
                                  link::encode(sample),
                                  (completed_started_monotonic_us + kStateValidityUs) /
                                      1000)) break;
                        next_state_ms = monotonic_ms() + kStatePeriodMs;
                    } else if (drive && completed == SET_JOINT_TARGETS) {
                        const auto result = coordinator.complete(
                            completed_work_id, true, monotonic_us());
                        if (!result || result->kind !=
                                           hexapod_bridge::AsyncUsbWorkKind::ApplyTarget ||
                            result->applied_target_sequence == 0) {
                            disconnect("target-work-mismatch");
                            break;
                        }
                        pending_target_ack_sequence = result->applied_target_sequence;
                        if (!servo_armed) {
                            if (monotonic_us() + 20'000 >= pending_target_expires_us) {
                                disconnect("target-too-old-to-arm");
                                break;
                            }
                            protocol::ServoEnabled enable{};
                            enable.fill(1);
                            request(SET_SERVOS_ENABLED,
                                    protocol::encode_servo_enabled(enable));
                        } else {
                            if (!send_target_ack(pending_target_ack_sequence,
                                                 link::TargetAckCode::AppliedByPico)) break;
                            pending_target_ack_sequence = 0;
                        }
                    } else if (drive && completed == SET_SERVOS_ENABLED) {
                        request(GET_SERVOS_ENABLED, {});
                    } else {
                        disconnect("unexpected-pico-reply");
                        break;
                    }
                }
            }
        }
        if (peer && pending_command != 0 && monotonic_ms() >= response_deadline_ms)
            disconnect("pico-timeout");
        if (peer && epoch == 0 && monotonic_ms() >= hello_deadline_ms)
            disconnect("async-hello-timeout");
        if (peer && ready && drive && !coordinator.check_deadlines(monotonic_us()))
            disconnect("async-work-or-target-deadline");
        if (peer && ready && pending_command == 0) {
            if (drive) {
                const auto work = coordinator.next(monotonic_us());
                if (work && work->kind == hexapod_bridge::AsyncUsbWorkKind::ApplyTarget &&
                    work->target) {
                    if (request(SET_JOINT_TARGETS,
                                protocol::encode_joint_targets(work->target->positions_rad),
                                work->target->expires_at_us / 1000)) {
                        pending_work_id = work->id;
                        pending_target_expires_us = work->target->expires_at_us;
                    }
                } else if (work && work->kind ==
                                     hexapod_bridge::AsyncUsbWorkKind::ReadState) {
                    if (request(GET_FULL_HARDWARE_STATE, {})) pending_work_id = work->id;
                }
                if (peer && coordinator.faulted()) disconnect("async-work-fault");
            } else if (monotonic_ms() >= next_state_ms) {
                request(GET_FULL_HARDWARE_STATE, {});
            }
        }
        if (peer && !outbound.prune(monotonic_ms()))
            disconnect("stale-network-output");
        if (peer && outbound.front() &&
            ((fds[2].revents & POLLOUT) ||
             (tls_write_wants_read && (fds[2].revents & POLLIN)))) {
            const auto* frame = outbound.front();
            outbound.mark_attempted();
            const int count = SSL_write(peer->ssl.get(),
                                        frame->bytes.data() + frame->offset,
                                        static_cast<int>(frame->bytes.size() - frame->offset));
            if (count > 0) {
                outbound.advance(static_cast<std::size_t>(count));
                tls_write_wants_read = false;
            } else {
                const int error = SSL_get_error(peer->ssl.get(), count);
                if (error == SSL_ERROR_WANT_READ) tls_write_wants_read = true;
                else if (error != SSL_ERROR_WANT_WRITE) disconnect("tls-write");
            }
        }
        if (drive && peer && ready &&
            (last_health_log_ms == 0 || monotonic_ms() - last_health_log_ms >= 1000)) {
            last_health_log_ms = monotonic_ms();
            std::cerr << "async-drive-pi health clock-budget-us="
                      << opts.clock_uncertainty_us << " states="
                      << coordinator.state_sequence() << " applied-target-seq="
                      << coordinator.last_applied_target_sequence()
                      << " expired-targets=" << coordinator.expired_target_count()
                      << " replaced-states=" << outbound.replaced_states()
                      << " pending-target-lease-left-us="
                      << (pending_target_expires_us > monotonic_us()
                              ? pending_target_expires_us - monotonic_us() : 0)
                      << '\n';
        }
    }
    disconnect("service-stop");
}

void run(const Options& configured) {
    Options opts = configured;
    if (!opts.listen_interface.empty())
        opts.listen = interface_ipv4(opts.listen_interface);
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
    if (opts.async_readonly || opts.async_drive) {
        run_async_link(opts, serial.value, listener.value, context.get());
        return;
    }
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
    int64_t last_interface_check_ms = 0;
    while (!stopping) {
        check_interface_unchanged(opts, last_interface_check_ms);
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
