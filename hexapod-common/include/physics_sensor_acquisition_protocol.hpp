#pragma once
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

// Opt-in native sensor acquisition, independent of the legacy state and
// endpoint-rate flow packets. All times are simulation microseconds relative
// to Start's endpoint. Axes are server body (+X forward,+Y left,+Z up).
// Sonar looks -Z; image x is +X and image y is -Y. Flow is integrated angular
// image motion in radians, NOT integer counts or an endpoint velocity.
namespace physics_sim::acquisition {
enum class Action : uint8_t { Start=1, Read=2 };
enum class Status : uint8_t { Ok, StaleStep, EpochMismatch, Incomplete, InvalidCadence, NotStarted };
enum class Validity : uint8_t { Absent, Valid, NoEcho, OutOfRange, DynamicHit, Invalid };
using BootId=std::array<uint8_t,16>;
#pragma pack(push,1)
struct alignas(8) Query {
    uint8_t type{10},version{1};Action action{Action::Start};uint8_t reserved{};
    uint64_t session{};uint32_t step{};uint64_t generation{};BootId boot{};
    std::array<double,3> sonar_m{},camera_m{};
};
struct alignas(8) Reply {
    uint8_t type{11},version{1};Status status{Status::NotStarted};uint8_t reserved{};
    uint64_t session{};uint32_t step{};uint64_t generation{};BootId boot{};
    uint64_t endpoint_us{},flow_start_us{},flow_end_us{};
    Validity range{Validity::Absent},flow{Validity::Absent};uint16_t substeps{};uint32_t reserved2{};
    double distance_m{};std::array<double,2> image_motion_rad{},trapezoid_minus_right_rad{};
    double min_depth_m{},max_depth_m{};
};
#pragma pack(pop)
static_assert(sizeof(Query)==88 && sizeof(Reply)==128);
static_assert(offsetof(Query,camera_m)%alignof(double)==0&&offsetof(Reply,image_motion_rad)%alignof(double)==0);
inline bool valid_mount(const std::array<double,3>& p){
    for(double x:p)if(!std::isfinite(x)||std::abs(x)>1)return false;
    return true;
}
inline bool decode_query(const void* data,size_t size,Query& out){
    if(size!=sizeof(Query))return false;
    Query q;std::memcpy(&q,data,size);
    if(q.type!=10||q.version!=1||q.reserved||!q.session||!q.step||
       (q.action!=Action::Start&&q.action!=Action::Read)||!valid_mount(q.sonar_m)||!valid_mount(q.camera_m))return false;
    if(q.action==Action::Start&&(q.generation||q.boot!=BootId{}))return false;
    if(q.action==Action::Read&&(!q.generation||q.boot==BootId{}))return false;
    out=q;return true;
}
inline bool decode_reply(const void* data,size_t size,Reply& out){
    if(size!=sizeof(Reply))return false;
    Reply r;std::memcpy(&r,data,size);
    if(r.type!=11||r.version!=1||r.reserved||r.reserved2||!r.session||!r.step||!r.generation||r.boot==BootId{}||
       uint8_t(r.status)>uint8_t(Status::NotStarted)||uint8_t(r.range)>uint8_t(Validity::Invalid)||
       uint8_t(r.flow)>uint8_t(Validity::Invalid))return false;
    for(double x:{r.distance_m,r.image_motion_rad[0],r.image_motion_rad[1],
                  r.trapezoid_minus_right_rad[0],r.trapezoid_minus_right_rad[1],r.min_depth_m,r.max_depth_m})
        if(!std::isfinite(x))return false;
    if(r.status==Status::Ok){
        if(r.endpoint_us%5000)return false;
        if((r.range!=Validity::Absent)!=(r.endpoint_us%100000==0))return false;
        const bool due=r.endpoint_us&&r.endpoint_us%20000==0;
        if((r.flow!=Validity::Absent)!=due)return false;
        if(r.range==Validity::Valid&&(r.distance_m<.02||r.distance_m>4))return false;
        if(due&&(r.flow_end_us!=r.endpoint_us||r.flow_end_us-r.flow_start_us!=20000||!r.substeps))return false;
        if(r.flow==Validity::Valid&&(r.min_depth_m<.08||r.max_depth_m>6||r.max_depth_m<r.min_depth_m))return false;
        if(!due&&(r.flow_start_us||r.flow_end_us||r.substeps))return false;
    }
    out=r;return true;
}
} // namespace physics_sim::acquisition
