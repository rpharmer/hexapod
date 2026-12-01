#pragma once
#include "optical_flow_observation.hpp"
namespace hexapod_bridge::flow {
#pragma pack(push,1)
struct SimQuery { uint8_t type{8},version{1};uint16_t reserved{};uint64_t nonce{};
    std::array<float,3> position_m{},x{1,0,0},y{0,-1,0}; };
struct SimReply { uint8_t type{9},version{1};uint16_t reserved{};
    std::array<uint8_t,kResponseBytes> observation{}; };
#pragma pack(pop)
static_assert(sizeof(SimQuery)==48 && sizeof(SimReply)==132);
inline bool decode_sim_query(const void* data,size_t n,SimQuery& q){
    if(n!=sizeof(q))return false;
    SimQuery p;std::memcpy(&p,data,n);Mount m;m.configured=true;
    for(size_t i=0;i<3;++i){m.position_m[i]=p.position_m[i];m.x[i]=p.x[i];m.y[i]=p.y[i];}
    if(p.type!=8||p.version!=1||p.reserved||!p.nonce||!valid_mount(m))return false;
    q=p;return true;
}
inline bool decode_sim_reply(const void* data,size_t n,uint64_t nonce,Snapshot& s){
    if(n!=sizeof(SimReply))return false;
    SimReply r;std::memcpy(&r,data,n);
    return r.type==9&&r.version==1&&!r.reserved&&decode_response({r.observation.begin(),r.observation.end()},nonce,s);
}
}
