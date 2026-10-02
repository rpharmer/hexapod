#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include "async_state_observer.hpp"
#include "protocol_codec.hpp"

namespace {

struct Options {
    std::string host, ca, cert, key;
    int port{0};
    int samples{10};
};

Options parse(int argc, char** argv) {
    Options result;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help") {
            std::cout << "hexapod-async-state-observer --host IPv4 --port N "
                         "--ca PEM --cert PEM --key PEM [--samples N]\n"
                         "Observe-only async-v1 diagnostic; sends HELLO only.\n";
            std::exit(0);
        }
        if (++i >= argc) throw std::invalid_argument("missing option value");
        const std::string value = argv[i];
        if (arg == "--host") result.host = value;
        else if (arg == "--ca") result.ca = value;
        else if (arg == "--cert") result.cert = value;
        else if (arg == "--key") result.key = value;
        else if (arg == "--port") result.port = std::stoi(value);
        else if (arg == "--samples") result.samples = std::stoi(value);
        else throw std::invalid_argument("unknown option: " + arg);
    }
    if (result.host.empty() || result.ca.empty() || result.cert.empty() ||
        result.key.empty() || result.port < 1 || result.port > 65535 ||
        result.samples < 1 || result.samples > 1000)
        throw std::invalid_argument("host, port, TLS credentials and 1..1000 samples required");
    return result;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const auto options = parse(argc, argv);
        auto endpoint = TcpPacketEndpoint::connect_authenticated(
            options.host, static_cast<uint16_t>(options.port), 1000,
            options.ca, options.cert, options.key);
        if (!endpoint) throw std::runtime_error("authenticated async connection failed");
        AsyncStateObserver observer(std::move(endpoint));
        if (!observer.start()) throw std::runtime_error("async HELLO send failed");
        const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::milliseconds(3000 + options.samples * 100);
        int received = 0;
        while (received < options.samples && std::chrono::steady_clock::now() < deadline) {
            if (!observer.poll_once(100))
                throw std::runtime_error("async state stream rejected or disconnected");
            const auto sample = observer.take_fresh();
            if (!sample) continue;
            protocol::FullHardwareState state{};
            if (!protocol::decode_full_hardware_state(sample->message.payload, state))
                throw std::runtime_error("invalid state payload");
            uint32_t contacts = 0;
            for (std::size_t i = 0; i < state.foot_contacts.size(); ++i)
                contacts |= static_cast<uint32_t>(state.foot_contacts[i]) << i;
            const auto now_monotonic_us = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            const auto age_us = now_monotonic_us - sample->received_monotonic_us;
            const auto remaining_us = std::max<int64_t>(
                0, sample->expires_monotonic_us - now_monotonic_us);
            const auto max_sample_age_us = static_cast<int64_t>(
                sample->message.valid_for_us) - remaining_us;
            std::cout << "{\"sample_id\":" << sample->message.sequence
                      << ",\"age_since_receipt_us\":" << age_us
                      << ",\"max_sample_age_us\":" << max_sample_age_us
                      << ",\"contact_mask\":" << contacts
                      << ",\"voltage\":" << state.voltage
                      << ",\"current\":" << state.current
                      << ",\"joint_source\":\"command_echo\"}\n";
            ++received;
        }
        if (received != options.samples)
            throw std::runtime_error("fresh async state sample deadline exceeded");
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "async state observer: " << error.what() << '\n';
        return 1;
    }
}
