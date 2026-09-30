#ifndef HEXAPOD_COMMS_CLIENT_H
#define HEXAPOD_COMMS_CLIENT_H

#include <stdint.h>
#include "client_link.hpp"
#include "serial_comms.hpp"

// Concrete class derived from SerialComms defining which communication functions
class SerialCommsClient : public SerialComms
{
private:
    int32_t _timeout_ms;
    ClientPort reply_port_{ClientPort::Usb};
    DualPortFramer framer_{};
public:
    // constructor
    SerialCommsClient();

    // opens COM port for use, must be called before you configure port
    void Open();
    // closes COM port
    void Close();
    // Kept for compatibility with SerialComms callers; both ports are polled
    // without blocking so that one link cannot starve the other or the watchdog.
    void SetTimeout(int32_t timeout_ms);

    // framed protocol helpers
    void select_reply_port(ClientPort port) { reply_port_ = port; }
    void send_packet_to(ClientPort port, uint16_t seq, uint8_t cmd,
                        const std::vector<uint8_t>& payload);
    void send_packet(uint16_t seq, uint8_t cmd, const std::vector<uint8_t>& payload) override;
    bool recv_packet(DecodedPacket& packet) override;
    bool recv_packet(DecodedPacket& packet, ClientPort& source);
    void clear_receive_buffers();
};

#endif
