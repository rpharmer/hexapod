#include "pico/stdlib.h"
#include "serialCommsClient.hpp"

#include <cstddef>

#if HEXAPOD_CLIENT_ENABLE_AUX_UART
#include "hardware/uart.h"
#include "servo2040.hpp"
#endif

namespace {

constexpr std::size_t kMaxBytesPerPortPoll = 64;

#if HEXAPOD_CLIENT_ENABLE_AUX_UART
// Servo 2040's otherwise unused Qw/ST GPIO20/21 can be muxed to UART1.
// The 1 Mbaud setting is a bench candidate, not a qualified cable speed.
constexpr uint kUartBaud = 1000000;
static_assert(servo::servo2040::I2C_SDA == 20 && servo::servo2040::I2C_SCL == 21,
              "Servo 2040 auxiliary UART requires GPIO20 TX and GPIO21 RX");
#endif

void write_usb_bytes(const uint8_t* bytes, std::size_t size) {
  for (std::size_t i = 0; i < size; ++i) {
    putchar_raw(static_cast<char>(bytes[i]));
  }
}

} // namespace


// constructor
SerialCommsClient::SerialCommsClient()
{
  _timeout_ms = 100;
}
// opens COM port for use, must be called before you configure port
void SerialCommsClient::Open()
{
#if HEXAPOD_CLIENT_ENABLE_AUX_UART
  gpio_set_function(servo::servo2040::I2C_SDA, GPIO_FUNC_UART);
  gpio_set_function(servo::servo2040::I2C_SCL, GPIO_FUNC_UART);
  uart_init(uart1, kUartBaud);
  uart_set_fifo_enabled(uart1, true);
#endif
}
// closes COM port
void SerialCommsClient::Close()
{
#if HEXAPOD_CLIENT_ENABLE_AUX_UART
  uart_deinit(uart1);
#endif
}
// Retained for API compatibility; receive polling is deliberately nonblocking.
void SerialCommsClient::SetTimeout(int32_t timeout_ms){_timeout_ms = timeout_ms;}


void SerialCommsClient::send_packet_to(ClientPort port, uint16_t seq, uint8_t cmd,
                                       const std::vector<uint8_t>& payload)
{
  const std::vector<uint8_t> frame = encodePacket(seq, cmd, payload);
  if(frame.empty())
    return;

  if(port == ClientPort::Usb)
  {
    if(stdio_usb_connected())
      write_usb_bytes(frame.data(), frame.size());
    return;
  }

#if HEXAPOD_CLIENT_ENABLE_AUX_UART
  uart_write_blocking(uart1, frame.data(), frame.size());
#endif
}

void SerialCommsClient::send_packet(uint16_t seq, uint8_t cmd, const std::vector<uint8_t>& payload)
{
  send_packet_to(reply_port_, seq, cmd, payload);
}

bool SerialCommsClient::recv_packet(DecodedPacket& packet)
{
  ClientPort source = ClientPort::Usb;
  if(!recv_packet(packet, source))
    return false;
  reply_port_ = source;
  return true;
}

bool SerialCommsClient::recv_packet(DecodedPacket& packet, ClientPort& source)
{
  if(framer_.take_packet(packet, source))
    return true;

  for(std::size_t i = 0; i < kMaxBytesPerPortPoll; ++i)
  {
    const int ch = getchar_timeout_us(0);
    if(ch < 0)
      break;
    framer_.feed(ClientPort::Usb, static_cast<uint8_t>(ch));
  }

#if HEXAPOD_CLIENT_ENABLE_AUX_UART
  for(std::size_t i = 0; i < kMaxBytesPerPortPoll && uart_is_readable(uart1); ++i)
  {
    framer_.feed(ClientPort::Uart, uart_getc(uart1));
  }
#endif

  return framer_.take_packet(packet, source);
}

void SerialCommsClient::clear_receive_buffers()
{
  framer_.clear();
  for(std::size_t i = 0; i < MAX_TRANSPORT_RX_BUFFER_BYTES; ++i)
  {
    if(getchar_timeout_us(0) < 0)
      break;
  }
#if HEXAPOD_CLIENT_ENABLE_AUX_UART
  for(std::size_t i = 0; i < MAX_TRANSPORT_RX_BUFFER_BYTES && uart_is_readable(uart1); ++i)
    (void)uart_getc(uart1);
#endif
}
