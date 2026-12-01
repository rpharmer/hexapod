#pragma once
#include "body_imu_observation.hpp"
#include "observation_tls_service.hpp"
namespace hexapod_bridge::body_imu {
struct TlsCodec {
    using Settings=body_imu::Settings;using Snapshot=body_imu::Snapshot;using Status=body_imu::Status;
    static constexpr size_t kQueryBytes=body_imu::kQueryBytes;
    static constexpr uint64_t kPushPeriodUs=10000;
    static constexpr const char* kTraceEnv="HEXAPOD_BODY_IMU_TRACE";
    static constexpr const char* kTraceField="body_imu_link";
    static bool valid(const Snapshot& s){return body_imu::valid(s);}
    static bool decode_query(const std::vector<uint8_t>& b,uint64_t& n){return body_imu::decode_query(b,n);}
    static bool decode_subscribe(const std::vector<uint8_t>& b,uint64_t& n){return body_imu::decode_subscribe(b,n);}
    static auto response(uint64_t n,const Snapshot& s){return body_imu::response(n,s);}
    static auto stream_response(uint64_t n,const Snapshot& s){return body_imu::stream_response(n,s);}
};
using TlsService=diagnostics::TlsService<TlsCodec>;
}
