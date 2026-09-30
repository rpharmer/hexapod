#ifndef HEXAPOD_CLIENT_LINK_HPP
#define HEXAPOD_CLIENT_LINK_HPP

#include "framing.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

enum class ClientPort : uint8_t { Usb = 0, Uart = 1 };

constexpr std::size_t clientPortIndex(ClientPort port)
{
  return static_cast<std::size_t>(port);
}

// The two physical byte streams must never share a partial frame.
class DualPortFramer {
public:
  void feed(ClientPort port, uint8_t byte)
  {
    auto& buffer = buffers_[clientPortIndex(port)];
    buffer.push_back(byte);
    trim_rx_buffer(buffer, MAX_TRANSPORT_RX_BUFFER_BYTES);
  }

  bool take_packet(DecodedPacket& packet, ClientPort& source)
  {
    for(std::size_t offset = 0; offset < buffers_.size(); ++offset)
    {
      const std::size_t index = (next_port_ + offset) % buffers_.size();
      if(tryDecodePacket(buffers_[index], packet))
      {
        source = static_cast<ClientPort>(index);
        next_port_ = (index + 1) % buffers_.size();
        return true;
      }
    }
    return false;
  }

  void clear()
  {
    for(auto& buffer : buffers_)
      buffer.clear();
    next_port_ = 0;
  }

private:
  std::array<std::vector<uint8_t>, 2> buffers_{};
  std::size_t next_port_{0};
};

class ClientLinkOwnership {
public:
  bool claim(ClientPort port)
  {
    if(owned_)
      return false;
    owner_ = port;
    owned_ = true;
    return true;
  }

  bool is_owner(ClientPort port) const { return owned_ && owner_ == port; }
  bool has_owner() const { return owned_; }
  void release() { owned_ = false; }

private:
  ClientPort owner_{ClientPort::Usb};
  bool owned_{false};
};

#endif
