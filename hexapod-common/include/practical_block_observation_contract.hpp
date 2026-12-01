#pragma once
#include "practical_observation_contract.hpp"
#include <array>
#include <cmath>

namespace hexapod::practical_observation {
// Metadata for the frozen block-v1 observation, NOT a control credential.
// These prepared quantiles describe the declared synthetic six-second contract
// only. Native provenance, conditional/path coverage and continuous operation
// are deliberately not admitted by this version.
struct BlockRegions {
    uint64_t version{1},model_signature{},samples{},rank{},groups{},episode_start_us{},queue_us{},compute_us{};
    std::array<double,3> thresholds{};
    std::array<double,6> half_width{}; // marginal H,Vx,Vy, then joint H,Vx,Vy
    bool declared_synthetic_contract{};
};
inline constexpr uint64_t kBlockSignature=4505889458552089144ULL;
inline constexpr std::array<double,3> kBlockThresholds{
    1.554571260603625,2.6482562807648193,3.5710694878461777};
inline bool validBlockRegions(const BlockRegions& b,const HeadingTiming& t,
                              const std::array<double,9>& c) noexcept {
    if(!fresh(t)||!b.declared_synthetic_contract||b.version!=1||
       b.model_signature!=kBlockSignature||b.samples!=2048||b.rank!=1947||b.groups!=3||
       t.epoch!=1||!b.episode_start_us||b.thresholds!=kBlockThresholds||
       b.queue_us>50000||b.compute_us>50000-b.queue_us)return false;
    const uint64_t now=t.oldest_fast_us+t.fast_age_us; // fresh() checked overflow
    if(now<b.episode_start_us||now-b.episode_start_us<400000||now-b.episode_start_us>6000000||
       t.estimate_us<b.episode_start_us||t.oldest_fast_us<b.episode_start_us||t.oldest_range_us<b.episode_start_us)return false;
    for(double x:c)if(!std::isfinite(x))return false;
    if(std::abs(c[1]-c[3])>1e-12||std::abs(c[2]-c[6])>1e-12||std::abs(c[5]-c[7])>1e-12||
       !(c[0]>0&&c[4]>0&&c[8]>0&&c[0]*c[4]-c[1]*c[3]>0&&
         c[0]*(c[4]*c[8]-c[5]*c[7])-c[1]*(c[3]*c[8]-c[5]*c[6])+c[2]*(c[3]*c[7]-c[4]*c[6])>0)||
       c[0]>.02*.02||c[4]>.06*.06||c[8]>.06*.06)return false;
    const std::array<double,6> caps{1.959963984540054*.02,std::sqrt(5.991464547107979)*.06,
        std::sqrt(5.991464547107979)*.06,std::sqrt(7.814727903251179)*.02,
        std::sqrt(7.814727903251179)*.06,std::sqrt(7.814727903251179)*.06};
    for(size_t i=0;i<6;++i){const double expected=b.thresholds[i<3?(i==0?0:1):2]*std::sqrt(c[(i%3)*4]);
        if(!std::isfinite(b.half_width[i])||b.half_width[i]<=0||b.half_width[i]>caps[i]||
           std::abs(b.half_width[i]-expected)>1e-12)return false;}
    return true;
}
} // namespace hexapod::practical_observation
