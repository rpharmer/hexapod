#pragma once
#include <cstdint>

// Test-local publication contract. Completion, not dequeue/query time, decides
// freshness. This does not model a production worker or grant any authority.
namespace practical_probabilistic {
inline bool publication_fresh(uint64_t acquired,uint64_t query,uint64_t completed,uint64_t maximum_age){
    return acquired&&acquired<=query&&query<=completed&&completed-acquired<=maximum_age;
}
struct Publication {
    bool height{},velocity{},tilt{};
    uint64_t fast{};
};
inline Publication publication(uint64_t query,uint64_t completed,uint64_t imu,uint64_t range,uint64_t flow,
                               bool height_candidate,bool velocity_candidate,bool tilt_candidate){
    Publication out;
    if(completed<query||completed-query>50000)return out;
    const bool fast=publication_fresh(imu,query,completed,50000);
    const bool slow=publication_fresh(range,query,completed,150000);
    out.height=height_candidate&&fast&&slow;
    out.velocity=velocity_candidate&&fast&&slow&&publication_fresh(flow,query,completed,50000);
    out.tilt=tilt_candidate&&fast;
    // The existing single fast-evidence field must cover BOTH required fast
    // sources whenever velocity claims valid; missing flow need not hide tilt.
    out.fast=out.velocity?(imu<flow?imu:flow):imu;
    return out;
}
} // namespace practical_probabilistic
