#pragma once
#include <native_set_observation.hpp>
#include <chrono>
#include <string_view>

namespace visualiser::robot {
inline uint64_t NativeObservationNowUs(){return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());}
struct NativeSetObservationView {
    bool present{},valid{};uint64_t received_local_us{};
    std::optional<hexapod::native_set_observation::Snapshot> observation{};
    // DISPLAY TTL only. Preserve source timestamps; do not compare unrelated
    // viewer uptime with sender acquisition times or qualify network transit.
    bool displayRecent(size_t output,uint64_t now=NativeObservationNowUs())const{
        if(!valid||!observation||!received_local_us||now<received_local_us||output>2)return false;
        const auto& s=*observation;const auto elapsed=now-received_local_us;
        if(s.evaluated_us>s.sampled_us||s.sampled_us-s.evaluated_us>50000)return false;
        uint64_t remaining=50000-(s.sampled_us-s.evaluated_us);
        const auto include=[&](uint64_t source,uint64_t age){
            if(!source||source>s.sampled_us||s.sampled_us-source>age){remaining=0;return false;}
            remaining=std::min(remaining,age-(s.sampled_us-source));return true;};
        if(output==0){if(!s.height||!include(s.height->support[0].earliest_end_us,150000))return false;}
        if(output==1){if(!s.vertical||!include(s.vertical->raw_support_us,50000)||!include(s.vertical->attitude_support_us,50000)||!include(s.vertical->range_support_us,150000))return false;}
        if(output==2){if(!s.planar||!include(s.planar->oldest_fast_us,50000)||!include(s.planar->oldest_range_us,150000))return false;}
        return elapsed<=remaining;
    }
};
bool ParseNativeSetObservation(std::string_view packet,NativeSetObservationView& out,uint64_t now=NativeObservationNowUs());
} // namespace visualiser::robot
