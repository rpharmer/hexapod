#include "yahboom_rate_audit.hpp"
#include <iostream>
namespace i=hexapod_bridge::body_imu;
namespace a=i::rate_audit;
int main(){try {
    auto check=[](bool ok){if(!ok)throw std::runtime_error("rate audit check failed");};
    for(int hz=10;hz<=100;++hz) {
        auto cmd=a::command(hz);unsigned sum=0;
        for(size_t n=0;n<6;++n)sum+=cmd[n];
        check(cmd[3]==0x60&&cmd[4]==hz&&cmd[5]==0x5f&&cmd[6]==(sum&255));
    }
    for(int hz:{-1,0,9,101,1000}) {
        bool failed=false;try{a::command(hz);}catch(const std::invalid_argument&){failed=true;}check(failed);
    }
    check(a::command(100)==std::array<uint8_t,7>{0x7e,0x23,7,0x60,0x64,0x5f,0xcb});
    a::Window window(0,1000000);i::Wire raw{};
    raw[0]=0x7e;raw[1]=0x23;raw[2]=23;raw[3]=4;
    for(size_t n=0;n<22;++n)raw[22]=uint8_t(raw[22]+raw[n]);
    for(uint64_t t:{10000,10000,20000,40000})window.feed(raw.data(),23,t);
    auto json=window.json();
    check(json.find("\"frames\":4")!=std::string::npos);
    check(json.find("\"receipt_groups\":3,\"same_receipt_frames\":1")!=std::string::npos);
    check(json.find("\"interval_p50_us\":10000,\"interval_p95_us\":20000")!=std::string::npos);
    check(json.find("\"max_silence_us\":960000")!=std::string::npos);
    check(!window.ready());
    bool failed=false;try{window.feed(raw.data(),23,39999);}catch(...){failed=true;}check(failed);
    raw[22]^=1;window.feed(raw.data(),23,50000);
    check(window.json().find("\"bad_frames\":1")!=std::string::npos);
    a::Window missing(1,1000000);
    check(missing.json().find("\"span_rate_hz\":null")!=std::string::npos);
    check(missing.json().find("\"max_silence_us\":999999")!=std::string::npos);
    std::cout<<"91 rate encodings, bounds, batched receipts, percentiles, silence, checksum, ordering passed\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
