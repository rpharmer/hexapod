#include "sonar_tls_service.hpp"
#include "sonar_observer.hpp"
#include "tcp_packet_endpoint.hpp"
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>

namespace s = hexapod_bridge::sonar;
uint64_t mono() { return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
void check(bool v, const char* msg) { if (!v) throw std::runtime_error(msg); }
template<class F> void eventually(F f, const char* msg) {
    const auto until = mono() + 800'000;
    while (mono() < until) { if (f()) return; std::this_thread::sleep_for(std::chrono::milliseconds(5)); }
    throw std::runtime_error(msg);
}
int main(int argc, char** argv) {
    std::signal(SIGPIPE, SIG_IGN);
    if (argc != 5 && argc != 6) return 2;
    try {
        s::Settings cfg; cfg.host = "127.0.0.1"; cfg.ca = cfg.cert = argv[1]; cfg.key = argv[2];
        const std::string wrong_ca = argv[3];
        cfg.port = static_cast<uint16_t>(std::stoi(argv[4]));
        s::Snapshot initial; initial.stream[0] = 7;
        s::TlsService service(cfg, initial);
        auto good = initial; good.sequence = 1; good.status = s::Status::Plausible;
        good.pulse_ns = 1'028'908; good.distance_m = good.pulse_ns * good.sound_speed_mps / 2e9;
        if (argc == 6) {
            // Test-only synthetic source: never compiled into the GPIO executable.
            std::cout << "synthetic sonar ready\n" << std::flush;
            const auto start = mono();
            while (mono() - start < 4'000'000) {
                ++good.sequence;
                if (mono() - start > 2'000'000) { good.status = s::Status::NoEcho; good.pulse_ns = 0; good.distance_m = 0; }
                service.update(good, mono());
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
            return 0;
        }
        check(!TcpPacketEndpoint::connect_authenticated(cfg.host, cfg.port, 200, wrong_ca, cfg.cert, cfg.key), "wrong CA accepted");
        {
            auto peer = TcpPacketEndpoint::connect_authenticated(cfg.host, cfg.port, 200, cfg.ca, cfg.cert, cfg.key);
            check(bool(peer), "malformed-message test TLS connection failed");
            auto bad = s::query(1); bad[4] = 2;
            check(peer->send_raw_tls(bad), "malformed-message test send failed");
            const auto reply = peer->recv_raw_tls(200);
            check(!reply || reply->empty(), "unknown protocol version got a response");
        }
        {
            auto peer = TcpPacketEndpoint::connect_authenticated(cfg.host, cfg.port, 200, cfg.ca, cfg.cert, cfg.key);
            check(bool(peer), "nonce test TLS connection failed");
            check(peer->send_raw_tls(s::query(7)), "nonce send failed");
            const auto first = peer->recv_raw_tls(200);
            s::Snapshot waiting;
            check(first && s::decode_response(*first, 7, waiting) && waiting.status == s::Status::Waiting,
                  "source waiting state missing");
            check(peer->send_raw_tls(s::query(7)), "duplicate nonce send failed");
            const auto repeated = peer->recv_raw_tls(200);
            check(!repeated || repeated->empty(), "duplicate query nonce accepted");
        }
        service.update(good, mono());
        {
            SonarObserver observer(cfg);
            eventually([&] { return observer.snapshot().fresh; }, "authenticated sonar did not become fresh");
            auto view = observer.snapshot();
            check(view.sample.distance_m == good.distance_m && view.age_upper_us.has_value(), "distance or age mismatch");
            eventually([&] { return observer.snapshot().health == "stale"; }, "stalled source stayed fresh");
            check(s::json(observer.snapshot()).find("\"beam_distance_m\":null") != std::string::npos, "stale distance leaked");
            auto fault = good; fault.sequence = 2; fault.status = s::Status::NoEcho; fault.pulse_ns = 0; fault.distance_m = 0;
            service.update(fault, mono());
            eventually([&] { return observer.snapshot().health == "fault"; }, "source fault not propagated");
            good.sequence = 3; service.update(good, mono());
            eventually([&] { return observer.snapshot().fresh; }, "new sample did not recover diagnostics");
        }
        cfg.push_stream = true;
        {
            SonarObserver observer(cfg);
            eventually([&] { return observer.snapshot().fresh; }, "stream did not become fresh");
            check(observer.snapshot().push_stream, "stream mislabeled as round trip");
            eventually([&] { return observer.snapshot().health == "stale"; }, "stream refenced an old sample as fresh");
            auto fault = good; fault.sequence = 4; fault.status = s::Status::NoEcho; fault.pulse_ns = 0; fault.distance_m = 0;
            service.update(fault, mono());
            eventually([&] { return observer.snapshot().health == "fault"; }, "stream fault lost");
            good.sequence = 5; service.update(good, mono());
            eventually([&] { return observer.snapshot().fresh; }, "stream did not recover after new sample");
            service.stop();
            eventually([&] { return observer.snapshot().health == "disconnected"; }, "disconnect retained fresh data");
        }
        std::cout << "sonar mutual-TLS fresh/stale/fault/disconnect checks passed\n";
        return 0;
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
