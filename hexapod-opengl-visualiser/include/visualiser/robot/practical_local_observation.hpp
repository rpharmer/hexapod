#pragma once
#include <array>
#include <cstdint>
#include <chrono>
#include <string>
#include <string_view>
#include "practical_block_observation_contract.hpp"
#include <optional>

namespace visualiser::robot {
inline uint64_t PracticalObservationNowUs(){return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());}
struct PracticalLocalObservationView {
    bool present{},available{},joint_ci{},local_heading_exposure{};
    double height_m{},variance_m2{},age_us{};
    std::array<double,2> world_velocity_mps{};
    std::array<double,2> body_heading_velocity_mps{};
    std::array<double,9> joint_covariance{};
    uint64_t estimate_time_us{},oldest_fast_time_us{},oldest_range_time_us{},range_age_us{};
    uint32_t exposure_us{};
    uint64_t received_local_us{};
    std::optional<hexapod::practical_observation::BlockRegions> block_regions{};
    std::string reason{};
    // Display timeout only, not qualified cross-host acquisition freshness.
    // Unknown network transit is not subtracted using unrelated host clocks.
    bool displayRecent(uint64_t now=PracticalObservationNowUs()) const {
        if(!present||!available||now<received_local_us||age_us<0||age_us>50000)return false;
        const uint64_t elapsed=now-received_local_us;
        if(block_regions){
            if(oldest_fast_time_us>UINT64_MAX-uint64_t(age_us))return false;
            const auto publisher_now=oldest_fast_time_us+uint64_t(age_us);
            if(publisher_now<block_regions->episode_start_us||publisher_now-block_regions->episode_start_us>6000000||
               elapsed>6000000-(publisher_now-block_regions->episode_start_us))return false;
        }
        return double(elapsed)<=50000-age_us&&(!local_heading_exposure||
            (range_age_us<=150000&&elapsed<=150000-range_age_us));
    }
};
bool ParsePracticalLocalObservation(std::string_view payload,PracticalLocalObservationView& out,uint64_t now_us=PracticalObservationNowUs());
}
