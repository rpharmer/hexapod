#pragma once
#include "body_imu_observation.hpp"
namespace hexapod_bridge::body_imu {
class Decoder {
    Snapshot latest_{};std::vector<uint8_t> buffer_;std::array<uint64_t,4> receipts_{};uint64_t last_receipt_{};
public:
    uint64_t bad_frames{},unknown_frames{};
    explicit Decoder(std::array<uint8_t,16> stream,bool recorded=false){latest_.stream=stream;latest_.recorded=recorded;}
    bool feed(const uint8_t* bytes,size_t count,uint64_t now);
    Snapshot snapshot(uint64_t now)const;
    size_t buffered()const{return buffer_.size();}
};
}
