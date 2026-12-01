#include "yahboom_calibration_plan.hpp"
#include <iostream>
namespace c=hexapod_bridge::body_imu::calibration;
int checks=0;void check(bool ok){++checks;if(!ok)throw std::runtime_error("calibration preparation check failed");}
c::Reply reply(uint8_t function,uint8_t status,uint64_t time=21){c::Reply r;
    r.bytes={0x7e,0x23,7,0x81,function,status,0};
    for(size_t n=0;n<6;++n)r.bytes[6]=uint8_t(r.bytes[6]+r.bytes[n]);
    r.first_receipt_us=time;r.complete_receipt_us=time+1;return r;}
int main(){try {
    check(c::startCommand(c::Kind::GyroAccelerometer)==std::array<uint8_t,7>{0x7e,0x23,7,0x70,1,0x5f,0x78});
    check(c::startCommand(c::Kind::Magnetometer)==std::array<uint8_t,7>{0x7e,0x23,7,0x71,1,0x5f,0x79});
    for(auto kind:{c::Kind::GyroAccelerometer,c::Kind::Magnetometer}){
        const auto good=reply(c::function(kind),1),bad=reply(c::function(kind),0);
        check(std::string(c::audit({},kind,20).result())=="missing");
        const auto success=c::audit({good},kind,20);
        check(std::string(success.result())=="reported_success"&&!success.calibration_accuracy_qualified&&!success.control_authority);
        check(std::string(c::audit({bad},kind,20).result())=="reported_failure");
        check(std::string(c::audit({good,bad},kind,20).result())=="invalid_or_conflicting");
        check(c::audit({reply(c::function(kind),1,19)},kind,20).stale==1);
        auto partial=good;partial.first_receipt_us=19;partial.complete_receipt_us=22;
        check(c::audit({partial},kind,20).stale==1);
        check(c::audit({reply(0x60,1)},kind,20).unrelated==1);
        check(std::string(c::audit({reply(c::function(kind),2)},kind,20).result())=="invalid_or_conflicting");
        auto corrupt=good;corrupt.bytes[6]^=1;check(c::audit({corrupt},kind,20).invalid==1);
        check(c::preview(kind,60).find("\"execute_available\":false")!=std::string::npos);
    }
    bool failed=false;try{c::startCommand(static_cast<c::Kind>(3));}catch(...){failed=true;}check(failed);
    failed=false;try{c::preview(c::Kind::Magnetometer,0);}catch(...){failed=true;}check(failed);
    std::cout<<"write-free calibration plan/status checks="<<checks<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
