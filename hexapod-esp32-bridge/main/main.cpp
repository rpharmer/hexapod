#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <string>
#include <utility>

#include <arpa/inet.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include "driver/uart.h"
#include "esp_event.h"
#include "esp_flash_encrypt.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_system.h"
#include "esp_secure_boot.h"
#include "esp_timer.h"
#include "esp_tls.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "nvs.h"

#include "bridge_session.hpp"

#if !CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
#error "Route the application console to USB Serial/JTAG, never the P2 UART pins"
#endif

namespace {

constexpr char kTag[] = "hexapod-bridge";
constexpr uart_port_t kPicoUart = UART_NUM_1;
constexpr int kP2TxGpio = 43;
constexpr int kP2RxGpio = 44;
constexpr int kUartRxRingBytes = 2048;

#if CONFIG_HEXAPOD_BRIDGE_ENABLE_INSECURE_BENCH_TCP || CONFIG_HEXAPOD_BRIDGE_ENABLE_PRODUCTION_TLS
constexpr int kSocketPollUs = 2000;
constexpr int kWriteTimeoutMs = 100;
constexpr EventBits_t kWifiReadyBit = BIT0;

EventGroupHandle_t wifi_events = nullptr;
std::atomic<uint32_t> wifi_epoch{0};
esp_timer_handle_t reconnect_timer = nullptr;
uint32_t reconnect_delay_ms = 250;

int64_t now_ms() {
    return esp_timer_get_time() / 1000;
}

void retry_wifi(void*) {
    esp_wifi_connect();
}

void wifi_event(void*, esp_event_base_t base, int32_t event_id, void* data) {
    if (base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(wifi_events, kWifiReadyBit);
        wifi_epoch.fetch_add(1);
        if (reconnect_timer != nullptr) {
            esp_timer_stop(reconnect_timer);
            esp_timer_start_once(reconnect_timer,
                                 static_cast<uint64_t>(reconnect_delay_ms) * 1000);
            reconnect_delay_ms = std::min<uint32_t>(reconnect_delay_ms * 2, 5000);
        }
    } else if (base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        const auto* event = static_cast<const ip_event_got_ip_t*>(data);
        if (event != nullptr && event->ip_changed) {
            wifi_epoch.fetch_add(1);
        }
        if (reconnect_timer != nullptr) {
            esp_timer_stop(reconnect_timer);
        }
        reconnect_delay_ms = 250;
        xEventGroupSetBits(wifi_events, kWifiReadyBit);
    }
}

bool start_wifi(const char* ssid, const char* password
#if CONFIG_HEXAPOD_BRIDGE_ENABLE_PRODUCTION_TLS
                , const char* ntp_host
#endif
) {
    wifi_config_t config{};
    if (ssid == nullptr || password == nullptr || std::strlen(ssid) == 0) {
        ESP_LOGE(kTag, "Wi-Fi SSID is empty; listener stays disabled");
        return false;
    }
    if (std::strlen(ssid) >= sizeof(config.sta.ssid) ||
        std::strlen(password) >= sizeof(config.sta.password)) {
        ESP_LOGE(kTag, "Wi-Fi credentials exceed station buffer limits");
        return false;
    }
    wifi_events = xEventGroupCreate();
    if (wifi_events == nullptr) {
        return false;
    }
    const esp_timer_create_args_t timer_config{
        .callback = retry_wifi,
        .arg = nullptr,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "wifi_retry",
        .skip_unhandled_events = true,
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_config, &reconnect_timer));
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
#if CONFIG_HEXAPOD_BRIDGE_ENABLE_PRODUCTION_TLS
    const esp_sntp_config_t time_config =
        ESP_NETIF_SNTP_DEFAULT_CONFIG(ntp_host);
    ESP_ERROR_CHECK(esp_netif_sntp_init(&time_config));
#endif
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               wifi_event, nullptr));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               wifi_event, nullptr));
    std::strncpy(reinterpret_cast<char*>(config.sta.ssid),
                 ssid, sizeof(config.sta.ssid) - 1);
    std::strncpy(reinterpret_cast<char*>(config.sta.password),
                 password, sizeof(config.sta.password) - 1);
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &config));
    ESP_ERROR_CHECK(esp_wifi_start());
    return true;
}

#if CONFIG_HEXAPOD_BRIDGE_ENABLE_PRODUCTION_TLS
struct ProductionCredentials {
    std::string wifi_ssid;
    std::string wifi_password;
    std::string ntp_host;
    std::string server_ca;
    std::string bridge_cert;
    std::string bridge_key;
};

bool read_credential(nvs_handle_t handle, const char* key, std::size_t max_size,
                     std::string& output) {
    size_t size = 0;
    if (nvs_get_str(handle, key, nullptr, &size) != ESP_OK ||
        size < 2 || size > max_size) {
        return false;
    }
    std::string value(size, '\0');
    if (nvs_get_str(handle, key, value.data(), &size) != ESP_OK ||
        value.back() != '\0') {
        return false;
    }
    value.pop_back();
    output = std::move(value);
    return true;
}

bool load_production_credentials(ProductionCredentials& credentials) {
    nvs_handle_t handle = 0;
    if (nvs_open("bridge", NVS_READONLY, &handle) != ESP_OK) {
        ESP_LOGE(kTag, "bridge credentials not provisioned in NVS");
        return false;
    }
    const bool valid =
        read_credential(handle, "wifi_ssid", 33, credentials.wifi_ssid) &&
        read_credential(handle, "wifi_pass", 65, credentials.wifi_password) &&
        read_credential(handle, "ntp_host", 128, credentials.ntp_host) &&
        read_credential(handle, "server_ca", 4096, credentials.server_ca) &&
        read_credential(handle, "bridge_cert", 4096, credentials.bridge_cert) &&
        read_credential(handle, "bridge_key", 4096, credentials.bridge_key);
    nvs_close(handle);
    if (!valid) {
        ESP_LOGE(kTag, "incomplete bridge credentials; no listener will open");
    }
    return valid;
}
#endif
#endif

void start_uart() {
    uart_config_t config{};
    config.baud_rate = CONFIG_HEXAPOD_BRIDGE_UART_BAUD;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_param_config(kPicoUart, &config));
    ESP_ERROR_CHECK(uart_set_pin(kPicoUart, kP2TxGpio, kP2RxGpio,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(kPicoUart, kUartRxRingBytes, 0, 0,
                                        nullptr, 0));
    ESP_ERROR_CHECK(uart_flush_input(kPicoUart));
}

#if CONFIG_HEXAPOD_BRIDGE_ENABLE_INSECURE_BENCH_TCP || CONFIG_HEXAPOD_BRIDGE_ENABLE_PRODUCTION_TLS
struct NetworkPeer {
    int fd{-1};
    esp_tls_t* tls{nullptr};
    hexapod_bridge::TlsRecordDecoder record{};
};

uint64_t unix_time_ms() {
    timeval now{};
    gettimeofday(&now, nullptr);
    return static_cast<uint64_t>(now.tv_sec) * 1000 + now.tv_usec / 1000;
}

bool send_all(const NetworkPeer& peer, const std::vector<uint8_t>& frame) {
    std::size_t written = 0;
    const int64_t deadline_ms = esp_timer_get_time() / 1000 + kWriteTimeoutMs;
    while (written < frame.size()) {
        const int count = peer.tls
            ? esp_tls_conn_write(peer.tls, frame.data() + written,
                                 frame.size() - written)
            : ::send(peer.fd, frame.data() + written,
                     frame.size() - written, 0);
        if (count <= 0) {
#if CONFIG_HEXAPOD_BRIDGE_ENABLE_PRODUCTION_TLS
            if (peer.tls &&
                (count == ESP_TLS_ERR_SSL_WANT_READ ||
                 count == ESP_TLS_ERR_SSL_WANT_WRITE) &&
                esp_timer_get_time() / 1000 < deadline_ms) {
                vTaskDelay(pdMS_TO_TICKS(1));
                continue;
            }
#endif
            return false;
        }
        written += static_cast<std::size_t>(count);
    }
    return true;
}

bool perform_action(const hexapod_bridge::Action& action,
                    const NetworkPeer& peer) {
    if (action.destination == hexapod_bridge::Destination::Uart) {
        if (uart_write_bytes(kPicoUart, action.frame.data(), action.frame.size()) !=
            static_cast<int>(action.frame.size())) {
            return false;
        }
    } else if (action.destination == hexapod_bridge::Destination::Network) {
        if (!send_all(peer, action.frame)) {
            return false;
        }
    }
    return !action.close_connection;
}

int make_listener() {
    const int fd = ::socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (fd < 0) {
        return -1;
    }
    const int reuse = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(CONFIG_HEXAPOD_BRIDGE_TCP_PORT);
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    if (::bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0 ||
        ::listen(fd, 1) != 0) {
        ::close(fd);
        return -1;
    }
    return fd;
}

void close_client(NetworkPeer& peer, hexapod_bridge::BridgeSession& session) {
    if (peer.fd >= 0) {
        ::shutdown(peer.fd, SHUT_RDWR);
        if (peer.tls != nullptr) {
            esp_tls_server_session_delete(peer.tls);
            peer.tls = nullptr;
        }
        ::close(peer.fd);
        peer.fd = -1;
    }
    peer.record.reset();
    session.disconnect(now_ms());
    // The Pico's owner will expire independently; discard bytes from the old
    // request/response epoch before another server can establish a HELLO.
    uart_flush_input(kPicoUart);
    const auto& counters = session.counters();
    ESP_LOGW(kTag,
             "epoch=%llu closed; request=%llu response=%llu stale_uart=%llu timeout=%llu; Pico owner quarantine",
             static_cast<unsigned long long>(session.epoch()),
             static_cast<unsigned long long>(counters.forwarded_requests),
             static_cast<unsigned long long>(counters.forwarded_responses),
             static_cast<unsigned long long>(counters.discarded_uart_frames),
             static_cast<unsigned long long>(counters.response_timeouts));
}

void run_listener(
#if CONFIG_HEXAPOD_BRIDGE_ENABLE_PRODUCTION_TLS
    const ProductionCredentials* credentials
#else
    const void*
#endif
) {
#if CONFIG_HEXAPOD_BRIDGE_ENABLE_PRODUCTION_TLS
    constexpr bool kAuthenticated = true;
#else
    constexpr bool kAuthenticated = false;
#endif
    hexapod_bridge::BridgeSession session(kAuthenticated);
    int listener_fd = -1;
    NetworkPeer peer{};
#if CONFIG_HEXAPOD_BRIDGE_ENABLE_PRODUCTION_TLS
    esp_tls_cfg_server_t tls_config{};
    tls_config.cacert_buf = reinterpret_cast<const unsigned char*>(
        credentials->server_ca.c_str());
    tls_config.cacert_bytes = credentials->server_ca.size() + 1;
    tls_config.servercert_buf = reinterpret_cast<const unsigned char*>(
        credentials->bridge_cert.c_str());
    tls_config.servercert_bytes = credentials->bridge_cert.size() + 1;
    tls_config.serverkey_buf = reinterpret_cast<const unsigned char*>(
        credentials->bridge_key.c_str());
    tls_config.serverkey_bytes = credentials->bridge_key.size() + 1;
    tls_config.tls_handshake_timeout_ms = 3000;
#endif
    uint32_t last_wifi_wait_log_ms = 0;
    uint32_t observed_wifi_epoch = wifi_epoch.load();
    while (true) {
        const uint32_t current_wifi_epoch = wifi_epoch.load();
        if (current_wifi_epoch != observed_wifi_epoch) {
            observed_wifi_epoch = current_wifi_epoch;
            if (peer.fd >= 0) {
                close_client(peer, session);
            }
            if (listener_fd >= 0) {
                ::close(listener_fd);
                listener_fd = -1;
            }
        }
        const bool wifi_ready =
            (xEventGroupGetBits(wifi_events) & kWifiReadyBit) != 0;
        if (!wifi_ready) {
            if (peer.fd >= 0) {
                close_client(peer, session);
            }
            if (listener_fd >= 0) {
                ::close(listener_fd);
                listener_fd = -1;
            }
            if (static_cast<uint32_t>(now_ms()) - last_wifi_wait_log_ms > 5000) {
                ESP_LOGI(kTag, "waiting for Wi-Fi IP; no socket is open");
                last_wifi_wait_log_ms = static_cast<uint32_t>(now_ms());
            }
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
#if CONFIG_HEXAPOD_BRIDGE_ENABLE_PRODUCTION_TLS
        // MbedTLS must not authenticate peers against an unsynchronised clock.
        // A site-local NTP server can be provisioned for an isolated robot LAN.
        if (std::time(nullptr) < 1704067200) {
            if (esp_netif_sntp_sync_wait(pdMS_TO_TICKS(5000)) != ESP_OK ||
                std::time(nullptr) < 1704067200) {
                ESP_LOGW(kTag, "waiting for valid time; TLS listener closed");
                continue;
            }
        }
#endif
        if (listener_fd < 0) {
            listener_fd = make_listener();
            if (listener_fd < 0) {
                ESP_LOGE(kTag, "could not open network listener");
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
            if (kAuthenticated) {
                ESP_LOGI(kTag, "mutual-TLS listener port=%d",
                         CONFIG_HEXAPOD_BRIDGE_TCP_PORT);
            } else {
                ESP_LOGW(kTag, "UNAUTHENTICATED BENCH TCP port=%d; no servos or motor supply",
                         CONFIG_HEXAPOD_BRIDGE_TCP_PORT);
            }
        }

        fd_set readable;
        FD_ZERO(&readable);
        FD_SET(listener_fd, &readable);
        int max_fd = listener_fd;
        if (peer.fd >= 0) {
            FD_SET(peer.fd, &readable);
            max_fd = std::max(max_fd, peer.fd);
        }
        timeval timeout{0, kSocketPollUs};
        const int ready = ::select(max_fd + 1, &readable, nullptr, nullptr, &timeout);
        if (ready < 0) {
            if (peer.fd >= 0) {
                close_client(peer, session);
            }
            ::close(listener_fd);
            listener_fd = -1;
            continue;
        }
        if (ready > 0 && FD_ISSET(listener_fd, &readable)) {
            const int incoming = ::accept(listener_fd, nullptr, nullptr);
            if (incoming >= 0) {
                if (peer.fd >= 0) {
                    ::close(incoming);
                } else {
                    bool authenticated = true;
#if CONFIG_HEXAPOD_BRIDGE_ENABLE_PRODUCTION_TLS
                    peer.tls = esp_tls_init();
                    authenticated = peer.tls != nullptr &&
                        esp_tls_server_session_create(&tls_config, incoming,
                                                      peer.tls) == 0;
#endif
                    if (!authenticated) {
                        ESP_LOGW(kTag, "client TLS authentication failed");
                        if (peer.tls != nullptr) {
                            esp_tls_server_session_delete(peer.tls);
                            peer.tls = nullptr;
                        }
                        ::close(incoming);
                        continue;
                    }
                    if (!session.connect(now_ms())) {
                        if (peer.tls != nullptr) {
                            esp_tls_server_session_delete(peer.tls);
                            peer.tls = nullptr;
                        }
                        ::close(incoming);
                        continue;
                    }
                    uart_flush_input(kPicoUart);
                    timeval send_timeout{0, kWriteTimeoutMs * 1000};
                    ::setsockopt(incoming, SOL_SOCKET, SO_SNDTIMEO,
                                 &send_timeout, sizeof(send_timeout));
                    peer.fd = incoming;
                    ESP_LOGI(kTag, "network epoch=%llu connected",
                             static_cast<unsigned long long>(session.epoch()));
                }
            }
        }
        if (peer.fd >= 0 &&
            ((ready > 0 && FD_ISSET(peer.fd, &readable)) ||
             (peer.tls != nullptr && esp_tls_get_bytes_avail(peer.tls) > 0))) {
            uint8_t bytes[256]{};
            const int count = peer.tls
                ? esp_tls_conn_read(peer.tls, bytes, sizeof(bytes))
                : ::recv(peer.fd, bytes, sizeof(bytes), 0);
            if (peer.tls != nullptr &&
                (count == ESP_TLS_ERR_SSL_WANT_READ ||
                 count == ESP_TLS_ERR_SSL_WANT_WRITE)) {
                continue;
            }
            if (count <= 0) {
                close_client(peer, session);
            } else {
                for (int i = 0; i < count && peer.fd >= 0; ++i) {
                    if (wifi_epoch.load() != observed_wifi_epoch ||
                        (xEventGroupGetBits(wifi_events) & kWifiReadyBit) == 0) {
                        close_client(peer, session);
                        break;
                    }
                    if (peer.tls == nullptr) {
                        if (!perform_action(session.network_byte(bytes[i], now_ms()),
                                            peer)) {
                            close_client(peer, session);
                        }
                        continue;
                    }
                    std::vector<uint8_t> frame;
                    const auto result = peer.record.byte(bytes[i], unix_time_ms(),
                                                         frame);
                    if (result == hexapod_bridge::TlsRecordDecoder::Result::Reject) {
                        ESP_LOGW(kTag, "stale or malformed TLS command record");
                        close_client(peer, session);
                        break;
                    }
                    if (result == hexapod_bridge::TlsRecordDecoder::Result::Complete) {
                        for (const uint8_t frame_byte : frame) {
                            if (!perform_action(
                                    session.network_byte(frame_byte, now_ms()),
                                    peer)) {
                                close_client(peer, session);
                                break;
                            }
                        }
                    }
                }
            }
        }
        uint8_t uart_bytes[256]{};
        const int uart_count = uart_read_bytes(kPicoUart, uart_bytes,
                                               sizeof(uart_bytes), 0);
        for (int i = 0; i < uart_count; ++i) {
            const auto action = session.uart_byte(uart_bytes[i], now_ms());
            if (peer.fd >= 0 && !perform_action(action, peer)) {
                close_client(peer, session);
            }
        }
        if (peer.fd >= 0 &&
            !perform_action(session.tick(now_ms()), peer)) {
            close_client(peer, session);
        }
    }
}
#endif

}  // namespace

extern "C" void app_main(void) {
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_LOGI(kTag, "boot reset_reason=%d", static_cast<int>(esp_reset_reason()));
    start_uart();
#if CONFIG_HEXAPOD_BRIDGE_ENABLE_PRODUCTION_TLS
    if (!esp_secure_boot_enabled() || !esp_flash_encryption_enabled()) {
        ESP_LOGE(kTag, "hardware secure boot and flash encryption are required; TLS listener and motion remain disabled");
    } else {
        ProductionCredentials credentials{};
        if (load_production_credentials(credentials) &&
            start_wifi(credentials.wifi_ssid.c_str(),
                       credentials.wifi_password.c_str(),
                       credentials.ntp_host.c_str())) {
            run_listener(&credentials);
        }
    }
#elif CONFIG_HEXAPOD_BRIDGE_ENABLE_INSECURE_BENCH_TCP
    if (start_wifi(CONFIG_HEXAPOD_BRIDGE_WIFI_SSID,
                   CONFIG_HEXAPOD_BRIDGE_WIFI_PASSWORD)) {
        run_listener(nullptr);
    }
#else
    ESP_LOGW(kTag, "TCP listener disabled by default; firmware is bench-only and cannot drive Wi-Fi motion");
#endif
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
