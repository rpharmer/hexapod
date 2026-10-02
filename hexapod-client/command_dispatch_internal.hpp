#ifndef COMMAND_DISPATCH_INTERNAL_HPP
#define COMMAND_DISPATCH_INTERNAL_HPP

#include "framing.hpp"
#include "client_link.hpp"

#include <cstdint>

struct FirmwareContext;

bool handleWaitingForHostPacket(FirmwareContext& ctx, const DecodedPacket& packet,
                                ClientPort source = ClientPort::Usb);
bool handleActivePacket(FirmwareContext& ctx, const DecodedPacket& packet,
                        ClientPort source = ClientPort::Usb);
bool processIncomingPacket(FirmwareContext& ctx, const DecodedPacket& packet, ClientPort source,
                           int64_t now_us, int64_t& last_host_activity_us);
void enforceHostLivenessTimeout(FirmwareContext& ctx, int64_t now_us, int64_t& last_host_activity_us);
void enforceTargetWatchdogTimeout(FirmwareContext& ctx, int64_t now_us);

#endif
