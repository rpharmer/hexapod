#pragma once
#include "optical_flow_observation.hpp"
#include "observation_tls_service.hpp"
namespace hexapod_bridge::flow {
struct TlsCodec {
    using Settings=flow::Settings;
    using Snapshot=flow::Snapshot;
    using Status=flow::Status;
    static constexpr size_t kQueryBytes=flow::kQueryBytes;
    static constexpr uint64_t kPushPeriodUs=20000;
    static constexpr const char* kTraceEnv="HEXAPOD_FLOW_TRACE";
    static constexpr const char* kTraceField="flow_link";
    static bool valid(const Snapshot& s){return flow::valid(s);}
    static bool decode_query(const std::vector<uint8_t>& b,uint64_t& n){return flow::decode_query(b,n);}
    static bool decode_subscribe(const std::vector<uint8_t>& b,uint64_t& n){return flow::decode_subscribe(b,n);}
    static auto response(uint64_t n,const Snapshot& s){return flow::response(n,s);}
    static auto stream_response(uint64_t n,const Snapshot& s){return flow::stream_response(n,s);}
};
using TlsService=diagnostics::TlsService<TlsCodec>;
}
