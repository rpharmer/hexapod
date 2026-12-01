#include "yahboom_configuration.hpp"
#include "yahboom_configuration_audit.hpp"
#include <iostream>
namespace c=hexapod_bridge::body_imu::configuration;
namespace cap=hexapod_bridge::capture;
int checks=0;
void check(bool ok){++checks;if(!ok)throw std::runtime_error("configuration check failed");}
std::vector<uint8_t> reply(uint8_t kind,std::vector<uint8_t> payload) {
    std::vector<uint8_t> b{0x7e,0x23,uint8_t(payload.size()+5),kind};b.insert(b.end(),payload.begin(),payload.end());
    uint8_t sum=0;for(auto x:b)sum=uint8_t(sum+x);b.push_back(sum);return b;
}
int main(){try {
    check(c::command(c::Operation::Algorithm,6)==std::array<uint8_t,7>{0x7e,0x23,7,0x61,6,0x5f,0x6e});
    check(c::command(c::Operation::Algorithm,9)==std::array<uint8_t,7>{0x7e,0x23,7,0x61,9,0x5f,0x71});
    check(c::command(c::Operation::FirmwareQuery)==std::array<uint8_t,7>{0x7e,0x23,7,0x80,1,0,0x29});
    for(int value:{-1,0,7,10,100}) {
        bool failed=false;try{c::command(c::Operation::Algorithm,value);}catch(...){failed=true;}check(failed);
    }
    bool failed=false;try{c::command(static_cast<c::Operation>(999),0);}catch(...){failed=true;}check(failed);
    failed=false;try{c::command(c::Operation::FirmwareQuery,1);}catch(...){failed=true;}check(failed);
    check(!c::changesSetting(c::Operation::FirmwareQuery));
    cap::Recording recording;const auto version=reply(1,{1,0,0});
    recording.chunks.push_back({10,version});
    check(c::firmwareReplies(recording,20).count==0);
    // Header/first payload before transmission must not become a fresh reply
    // when its final bytes arrive after transmission.
    recording.chunks.push_back({19,{version.begin(),version.begin()+5}});
    recording.chunks.push_back({21,{version.begin()+5,version.end()}});
    check(c::firmwareReplies(recording,20).count==0);
    recording.chunks.push_back({22,reply(0x81,{0x61,1})});
    recording.chunks.push_back({23,reply(1,{1,0})});
    auto bad=version;bad.back()^=1;recording.chunks.push_back({24,bad});
    check(c::firmwareReplies(recording,20).status()=="firmware_reply_missing");
    recording.chunks.push_back({25,{version.begin(),version.begin()+3}});
    recording.chunks.push_back({26,{version.begin()+3,version.end()}});
    auto result=c::firmwareReplies(recording,20);
    check(result.count==1&&!result.conflicting&&result.version==std::array<uint8_t,3>{1,0,0});
    check(result.json().find("\"version\":[1,0,0]")!=std::string::npos);
    recording.chunks.push_back({27,version});
    check(c::firmwareReplies(recording,20).count==2);
    recording.chunks.push_back({28,reply(1,{2,0,1})});
    result=c::firmwareReplies(recording,20);
    check(result.conflicting&&result.status()=="firmware_reply_conflict");
    check(result.json().find("\"version\":null")!=std::string::npos);
    std::cout<<"Configuration allowlist and complete-stream firmware audit: "<<checks<<" checks passed\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
