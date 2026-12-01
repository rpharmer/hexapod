#pragma once
#include <algorithm>
#include <array>
#include <cstdint>

namespace hexapod_bridge::timing {
using Id=std::array<uint8_t,16>;
enum class Basis:uint8_t { Unknown, HostChunkReceipt, AcquisitionBoundsUnqualified, SyntheticExact };
enum class Role:uint8_t { Flow=1, Sonar, ImuRaw, ImuQuaternion, VerticalPrior };
inline constexpr uint32_t kVersion=1,kMaxIntegrationUs=40000;
struct Evidence {
    uint32_t version{kVersion};
    Id clock_domain{},stream{};
    uint64_t sequence{},earliest_end_us{},latest_end_us{};
    uint32_t integration_us{};
    Basis basis{Basis::Unknown};
    Role role{Role::Flow};
};
inline bool nonzero(const Id& id){return std::any_of(id.begin(),id.end(),[](uint8_t x){return x!=0;});}
// Integrity/domain validation only. In particular, valid bounded acquisition
// metadata is NOT calibrated timing, authentication or control qualification.
inline bool valid(const Evidence& e){
    if(e.version!=kVersion||!nonzero(e.clock_domain)||!nonzero(e.stream)||!e.sequence||
       uint8_t(e.basis)>uint8_t(Basis::SyntheticExact)||uint8_t(e.role)<1||uint8_t(e.role)>5||
       e.integration_us>kMaxIntegrationUs)return false;
    if(e.basis==Basis::Unknown)return !e.earliest_end_us&&!e.latest_end_us&&!e.integration_us;
    if(!e.earliest_end_us||e.latest_end_us<e.earliest_end_us||e.earliest_end_us<=e.integration_us)return false;
    if(e.basis==Basis::HostChunkReceipt)return e.earliest_end_us==e.latest_end_us&&!e.integration_us;
    if(e.basis==Basis::SyntheticExact)return e.earliest_end_us==e.latest_end_us;
    return true;
}
inline bool exactReplay(const Evidence& e,Role role,const Id& domain,const Id& stream,
                        uint64_t sequence,uint64_t now){
    return valid(e)&&e.basis==Basis::SyntheticExact&&e.role==role&&e.clock_domain==domain&&
        nonzero(domain)&&e.stream==stream&&e.sequence==sequence&&e.latest_end_us<=now;
}
} // namespace hexapod_bridge::timing
