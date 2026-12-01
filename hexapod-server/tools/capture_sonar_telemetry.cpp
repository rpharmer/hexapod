// Local UDP recording only; never starts a server, opens GPIO or sends commands.
#include <arpa/inet.h>
#include <sys/socket.h>
#include <poll.h>
#include <unistd.h>
#include <chrono>
#include <iostream>
#include <string>
#include <stdexcept>

int integer(const char* text, int maximum) {
    size_t end = 0; const auto v = std::stoi(text, &end);
    if (end != std::string(text).size() || v < 1 || v > maximum) throw std::runtime_error("invalid bounded argument");
    return v;
}
int main(int argc, char** argv) {
    if (argc != 3) { std::cerr << "usage: capture_sonar_telemetry PORT DURATION_S (1..300)\n"; return 2; }
    int fd = -1;
    try {
        const int port = integer(argv[1], 65535), duration = integer(argv[2], 300);
        fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
        sockaddr_in address{}; address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK); address.sin_port = htons(port);
        if (fd < 0 || bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)))
            throw std::runtime_error("cannot bind loopback telemetry port");
        const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(duration);
        std::cerr << "loopback capture ready\n" << std::flush;
        while (std::chrono::steady_clock::now() < end) {
            pollfd item{fd, POLLIN, 0};
            if (poll(&item, 1, 50) <= 0) continue;
            char data[65536];
            const auto n = recv(fd, data, sizeof(data), MSG_DONTWAIT);
            if (n <= 0) continue;
            const std::string packet(data, static_cast<size_t>(n));
            if (packet.find("\"sonar_observation\":") != std::string::npos)
                std::cout << packet << '\n' << std::flush;
        }
        close(fd); return 0;
    } catch (const std::exception& e) { if (fd >= 0) close(fd); std::cerr << e.what() << '\n'; return 2; }
}
