#pragma once
#include "sensor_capture.hpp"
#include <algorithm>
#include <array>
#include <stdexcept>
#include <utility>

namespace hexapod_bridge::body_imu::configuration {
struct FirmwareReplies {
    uint64_t count{};bool conflicting{};std::array<uint8_t,3> version{};
    std::string status()const {
        return !count?"firmware_reply_missing":conflicting?"firmware_reply_conflict":"firmware_reply_observed";
    }
    std::string json()const {
        std::string result="{\"record\":\"firmware_reply\",\"count\":"+std::to_string(count)+
            ",\"conflicting\":"+(conflicting?"true":"false")+",\"version\":";
        if(!count||conflicting)result+="null";
        else result+="["+std::to_string(version[0])+","+std::to_string(version[1])+","+std::to_string(version[2])+"]";
        return result+",\"evidence\":\"post_transmit_host_receipt_only\"}";
    }
};
// Complete-stream scan preserves first-byte receipt across phase boundaries.
// A post-write receipt is still not an authenticated transaction or an
// acquisition timestamp: older device/USB-buffered data cannot be ruled out.
inline FirmwareReplies firmwareReplies(const capture::Recording& recording,uint64_t sentAt) {
    FirmwareReplies result;std::vector<std::pair<uint8_t,uint64_t>> buffer;
    for(const auto& chunk:recording.chunks)for(auto byte:chunk.bytes) {
        buffer.emplace_back(byte,chunk.elapsed_us);
        while(!buffer.empty()) {
            if(buffer[0].first!=0x7e||(buffer.size()>1&&buffer[1].first!=0x23)) {buffer.erase(buffer.begin());continue;}
            if(buffer.size()<4)break;
            const auto length=buffer[2].first;
            if(length<5||length>23) {buffer.erase(buffer.begin());continue;}
            if(buffer.size()<length)break;
            uint8_t sum=0;for(size_t n=0;n<length-1U;++n)sum=uint8_t(sum+buffer[n].first);
            if(sum!=buffer[length-1].first) {buffer.erase(buffer.begin());continue;}
            if(buffer[3].first==1&&length==8&&buffer[0].second>sentAt) {
                const std::array<uint8_t,3> version{buffer[4].first,buffer[5].first,buffer[6].first};
                if(result.count&&result.version!=version)result.conflicting=true;
                if(!result.count)result.version=version;
                ++result.count;
            }
            buffer.erase(buffer.begin(),buffer.begin()+length);
        }
    }
    return result;
}
}
