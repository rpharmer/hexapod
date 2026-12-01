#pragma once
#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>

// Deliberate bench commands only. No generic opcode/raw-write escape hatch.
namespace hexapod_bridge::body_imu::configuration {
enum class Operation { ReportRate, Algorithm, FirmwareQuery };
inline const char* name(Operation operation) {
    switch(operation) {
    case Operation::ReportRate:return "report_rate_hz";
    case Operation::Algorithm:return "algorithm";
    case Operation::FirmwareQuery:return "firmware_query";
    }
    throw std::invalid_argument("unknown IMU operation");
}
inline bool changesSetting(Operation operation) {return operation!=Operation::FirmwareQuery;}
inline std::array<uint8_t,7> command(Operation operation,int value=0) {
    std::array<uint8_t,7> bytes{0x7e,0x23,7,0,0,0x5f,0};
    switch(operation) {
    case Operation::ReportRate:
        if(value<10||value>100)throw std::invalid_argument("report rate must be 10..100 integer Hz");
        bytes[3]=0x60;bytes[4]=uint8_t(value);break;
    case Operation::Algorithm:
        if(value!=6&&value!=9)throw std::invalid_argument("algorithm must be 6 or 9; requires a 9/10-axis module");
        bytes[3]=0x61;bytes[4]=uint8_t(value);break;
    case Operation::FirmwareQuery:
        if(value)throw std::invalid_argument("firmware query has no configurable parameter");
        bytes[3]=0x80;bytes[4]=1;bytes[5]=0;break;
    default:throw std::invalid_argument("unknown IMU operation");
    }
    for(size_t n=0;n<6;++n)bytes[6]=uint8_t(bytes[6]+bytes[n]);
    return bytes;
}
inline std::string capabilities() {
    return R"({"schema_version":1,"status":"capabilities_only","operations":[{"name":"report_rate_hz","minimum":10,"maximum":100,"changes_setting":true,"serial_readback_available":false},{"name":"algorithm","values":[6,9],"requires":"9_or_10_axis_module","changes_setting":true,"serial_readback_available":false,"heading_impact_requires_review":true},{"name":"firmware_query","changes_setting":false,"reply_kind":1}],"excluded":["calibration","calibration_clear","temperature_correction","reset","baud_rate","sensor_range","arbitrary_scaling","raw_commands"],"hardware_opened":false,"transmits":false,"qualified_for_control":false})";
}
// Shared Linux transport; the legacy entry point remains strictly rate-only.
int run(int argc,char** argv,bool rateOnly);
}
