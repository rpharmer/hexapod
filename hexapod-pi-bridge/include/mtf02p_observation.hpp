#pragma once
#include "optical_flow_observation.hpp"
#include <optional>
namespace hexapod_bridge::flow {
// Receive-only bounded parser. No serial writes, network, GPIO or actuator dependency.
class Decoder {
    Snapshot latest_;
    std::vector<uint8_t> bytes_;
    uint64_t range_receipt_{},flow_receipt_{},last_receipt_{};
    std::optional<uint32_t> sensor_ms_;
    uint64_t unwrapped_ms_{};
    bool time_fault_{false};
    void consume(const std::vector<uint8_t>&,uint64_t);
public:
    uint64_t bad_frames{},ignored_frames{},duplicate_times{};
    Decoder(Protocol protocol,std::array<uint8_t,16> stream);
    bool feed(const uint8_t*,size_t,uint64_t);
    Snapshot snapshot(uint64_t) const;
    size_t buffered()const{return bytes_.size();}
};
}
