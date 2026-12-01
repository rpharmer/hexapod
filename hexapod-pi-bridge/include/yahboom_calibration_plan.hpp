#pragma once
#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace hexapod_bridge::body_imu::calibration {
enum class Kind { GyroAccelerometer,Magnetometer };
inline uint8_t function(Kind kind) {
    switch(kind){case Kind::GyroAccelerometer:return 0x70;case Kind::Magnetometer:return 0x71;}
    throw std::invalid_argument("unsupported calibration kind");
}
// Start only. There is deliberately no parameter for clear/reset/value=0.
inline std::array<uint8_t,7> startCommand(Kind kind) {
    std::array<uint8_t,7> b{0x7e,0x23,7,function(kind),1,0x5f,0};
    for(size_t n=0;n<6;++n)b[6]=uint8_t(b[6]+b[n]);
    return b;
}
struct Reply {std::array<uint8_t,7> bytes{};uint64_t first_receipt_us{},complete_receipt_us{};};
struct StatusAudit {
    uint64_t matching{},successes{},failures{},invalid{},stale{},unrelated{};
    const char* result()const {
        if(invalid||(successes&&failures))return "invalid_or_conflicting";
        if(failures)return "reported_failure";
        if(successes)return "reported_success";
        return "missing";
    }
    static constexpr bool calibration_accuracy_qualified=false,control_authority=false;
};
// Pure offline status oracle for a FUTURE separately supervised workflow.
// Supplied receipt bounds/transaction time are not authenticated proof of TX.
inline StatusAudit audit(const std::vector<Reply>& replies,Kind kind,uint64_t transmitted_us) {
    const auto expected=function(kind);StatusAudit out;
    if(!transmitted_us||replies.size()>128)throw std::invalid_argument("invalid/bounded calibration audit input");
    for(const auto& reply:replies){const auto& b=reply.bytes;
        uint8_t sum=0;for(size_t n=0;n<6;++n)sum=uint8_t(sum+b[n]);
        if(!reply.first_receipt_us||reply.complete_receipt_us<reply.first_receipt_us||
           b[0]!=0x7e||b[1]!=0x23||b[2]!=7||b[3]!=0x81||sum!=b[6]){++out.invalid;continue;}
        if(reply.first_receipt_us<=transmitted_us){++out.stale;continue;}
        if(b[4]!=expected){++out.unrelated;continue;}
        ++out.matching;
        if(b[5]==1)++out.successes;
        else if(b[5]==0)++out.failures; // Zero is failure, NOT an in-progress state.
        else ++out.invalid;
    }
    return out;
}
inline std::string preview(Kind kind,unsigned seconds) {
    if(!seconds||seconds>600)throw std::invalid_argument("capture plan duration must be 1..600 seconds");
    const auto command=startCommand(kind);std::string hex;constexpr char digits[]="0123456789abcdef";
    for(auto b:command){hex+=digits[b>>4];hex+=digits[b&15];}
    const bool magnetic=kind==Kind::Magnetometer;
    return "{\"schema_version\":1,\"format\":\"yahboom_calibration_procedure_preview\",\"kind\":\""+
        std::string(magnetic?"magnetometer":"gyro_accelerometer")+"\",\"command_hex\":\""+hex+
        "\",\"capture_duration_s\":"+std::to_string(seconds)+",\"expected_reply_kind\":129,\"expected_status_function\":"+
        std::to_string(function(kind))+",\"success_status\":1,\"failure_status\":0,\"operator_action\":\""+
        (magnetic?"review_vendor_rotation_procedure_away_from_magnetic_interference":"review_vendor_stationary_pose_and_keep_still")+
        "\",\"stored_corrections_may_change\":true,\"coefficient_backup_available\":false,\"capture_expiry_cancels_calibration\":false,"
        "\"requires_separate_operator_authorization\":true,\"clear_reset_available\":false,\"execute_available\":false,"
        "\"hardware_opened\":false,\"transmits\":false,\"calibration_accuracy_qualified\":false,\"qualified_for_control\":false}";
}
}
