#include "telemetry_publisher.hpp"
#include "telemetry_json.hpp"
#include "sonar_observer.hpp"
#include "optical_flow_observer.hpp"
#include "body_imu_observer.hpp"
#include "native_set_observation_source.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <sstream>
#include <sys/socket.h>
#include <unistd.h>

namespace telemetry {

namespace {

class NoopTelemetryPublisher final : public ITelemetryPublisher {
public:
    void publishGeometry(const HexapodGeometry&) override {}
    void publishControlStep(const ControlStepTelemetry&) override {}
    TelemetryPublishCounters counters() const override {
        return {};
    }
};

class UdpTelemetryPublisher final : public ITelemetryPublisher {
public:
    UdpTelemetryPublisher(const TelemetryPublisherConfig& config,
                          std::shared_ptr<logging::AsyncLogger> logger)
        : logger_(std::move(logger)) {
        socket_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (socket_fd_ < 0) {
            if (logger_) {
                LOG_WARN(logger_, "telemetry publisher disabled: failed to create UDP socket");
            }
            return;
        }

        const int flags = ::fcntl(socket_fd_, F_GETFL, 0);
        if (flags >= 0) {
            (void)::fcntl(socket_fd_, F_SETFL, flags | O_NONBLOCK);
        }

        std::memset(&destination_, 0, sizeof(destination_));
        destination_.sin_family = AF_INET;
        destination_.sin_port = htons(static_cast<uint16_t>(config.udp_port));
        if (::inet_pton(AF_INET, config.udp_host.c_str(), &destination_.sin_addr) != 1) {
            if (logger_) {
                LOG_WARN(logger_, "telemetry publisher disabled: invalid UDP host '", config.udp_host, "'");
            }
            ::close(socket_fd_);
            socket_fd_ = -1;
            return;
        }
        if (config.sonar_observer) sonar_ = config.sonar_observer;
        else if (config.sonar_observation.enabled())
            sonar_ = std::make_shared<SonarObserver>(config.sonar_observation);
        if(config.optical_flow_observer) flow_=config.optical_flow_observer;
        else if(config.optical_flow.enabled()) flow_=std::make_shared<OpticalFlowObserver>(config.optical_flow);
        if(config.body_imu_observer) imu_=config.body_imu_observer;
        else if(config.body_imu.enabled()) imu_=std::make_shared<BodyImuObserver>(config.body_imu);
        shadow_=config.relative_navigation_shadow;
        practical_=config.practical_local_observer;
        native_set_=config.native_set_observer;
    }

    ~UdpTelemetryPublisher() override {
        if (socket_fd_ >= 0) {
            ::close(socket_fd_);
        }
    }

    void publishGeometry(const HexapodGeometry& geometry) override {
        if (socket_fd_ < 0) {
            return;
        }
        send(telemetry_json::serializeGeometryPacket(geometry));
    }

    void publishControlStep(const ControlStepTelemetry& telemetry) override {
        if (socket_fd_ < 0) {
            return;
        }
        if (sonar_ || flow_ || imu_ || shadow_ || practical_ || native_set_) {
            auto observed = telemetry;
            if (sonar_) observed.sonar_observation = sonar_->snapshot();
            if (flow_) observed.optical_flow = flow_->snapshot();
            if (imu_) observed.body_imu=imu_->snapshot();
            if (shadow_) observed.relative_navigation_shadow=shadow_->snapshotHealth();
            if (practical_) observed.practical_local_observation=practical_->trySnapshotObservation();
            if (native_set_) observed.native_set_observation=native_set_->snapshot();
            send(telemetry_json::serializeControlStepPacket(observed));
        } else {
            send(telemetry_json::serializeControlStepPacket(telemetry));
        }
    }

private:
    void send(const std::string& payload) {
        const ssize_t sent = ::sendto(socket_fd_,
                                      payload.data(),
                                      payload.size(),
                                      MSG_DONTWAIT,
                                      reinterpret_cast<const sockaddr*>(&destination_),
                                      sizeof(destination_));
        if (sent >= 0) {
            send_error_count_ = 0;
            ++packets_sent_count_;
            last_successful_send_timestamp_us_ = now_us().value;
            return;
        }

        ++send_error_count_;
        ++socket_send_failures_;
        if (logger_ && send_error_count_ == 1) {
            LOG_WARN(logger_, "telemetry UDP send failed; dropping frame (errno=", errno, ")");
        }
    }

public:
    TelemetryPublishCounters counters() const override {
        return TelemetryPublishCounters{
            packets_sent_count_,
            socket_send_failures_,
            TimePointUs{last_successful_send_timestamp_us_},
        };
    }

private:
    int socket_fd_{-1};
    std::shared_ptr<ISonarObservationSource> sonar_;
    std::shared_ptr<IOpticalFlowObservationSource> flow_;
    std::shared_ptr<IBodyImuObservationSource> imu_;
    std::shared_ptr<server_shadow::IObservationSessionHealthSource> shadow_;
    std::shared_ptr<IPracticalLocalObservationSource> practical_;
    std::shared_ptr<INativeSetObservationSource> native_set_;
    sockaddr_in destination_{};
    std::shared_ptr<logging::AsyncLogger> logger_;
    uint64_t send_error_count_{0};
    uint64_t packets_sent_count_{0};
    uint64_t socket_send_failures_{0};
    uint64_t last_successful_send_timestamp_us_{0};
};

} // namespace

std::unique_ptr<ITelemetryPublisher> makeNoopTelemetryPublisher() {
    return std::make_unique<NoopTelemetryPublisher>();
}

std::unique_ptr<ITelemetryPublisher> makeUdpTelemetryPublisher(
    const TelemetryPublisherConfig& config,
    std::shared_ptr<logging::AsyncLogger> logger) {
    return std::make_unique<UdpTelemetryPublisher>(config, std::move(logger));
}

} // namespace telemetry
