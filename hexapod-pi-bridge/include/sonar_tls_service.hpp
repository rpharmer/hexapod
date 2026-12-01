#pragma once
#include "sonar_observation.hpp"
#include "observation_tls_service.hpp"
namespace hexapod_bridge::sonar {
struct TlsCodec {
    using Settings=sonar::Settings;
    using Snapshot=sonar::Snapshot;
    using Status=sonar::Status;
    static constexpr size_t kQueryBytes=sonar::kQueryBytes;
    static constexpr uint64_t kPushPeriodUs=100000;
    static constexpr const char* kTraceEnv="HEXAPOD_SONAR_TRACE";
    static constexpr const char* kTraceField="sonar_link";
    static bool valid(const Snapshot& s){return sonar::valid(s);}
    static bool decode_query(const std::vector<uint8_t>& b,uint64_t& n){return sonar::decode_query(b,n);}
    static bool decode_subscribe(const std::vector<uint8_t>& b,uint64_t& n){return sonar::decode_subscribe(b,n);}
    static auto response(uint64_t n,const Snapshot& s){return sonar::response(n,s);}
    static auto stream_response(uint64_t n,const Snapshot& s){return sonar::stream_response(n,s);}
};
using TlsService=diagnostics::TlsService<TlsCodec>;
}
