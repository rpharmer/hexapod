#pragma once
#include <cstdint>
#include <limits>

// Optional observation telemetry only. No control/estimator or wire-protocol
// authority is defined here. All times use one declared host monotonic epoch.
namespace hexapod::practical_observation {
struct HeadingTiming {
    uint64_t estimate_us{},oldest_fast_us{},oldest_range_us{};
    uint64_t fast_age_us{},range_age_us{},sequence{},epoch{};
    uint32_t exposure_us{};
};
inline bool consistent(const HeadingTiming& t) noexcept {
    if(!t.sequence||!t.epoch||!t.estimate_us||!t.oldest_fast_us||!t.oldest_range_us||
       !t.exposure_us||t.exposure_us>40000)return false;
    const uint64_t half_up=(uint64_t(t.exposure_us)+1)/2,half_down=t.exposure_us/2;
    if(t.estimate_us<=half_up||t.oldest_fast_us>t.estimate_us-half_up||t.oldest_range_us>t.estimate_us||
       t.oldest_fast_us>std::numeric_limits<uint64_t>::max()-t.fast_age_us||
       t.estimate_us>std::numeric_limits<uint64_t>::max()-half_down)return false;
    const uint64_t now=t.oldest_fast_us+t.fast_age_us;
    return now>=t.estimate_us+half_down&&now>=t.oldest_range_us&&now-t.oldest_range_us==t.range_age_us;
}
inline bool fresh(const HeadingTiming& t) noexcept {
    return consistent(t)&&t.fast_age_us<=50000&&t.range_age_us<=150000;
}
} // namespace hexapod::practical_observation
