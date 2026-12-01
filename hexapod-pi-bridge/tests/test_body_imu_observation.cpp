#include "yahboom_observation.hpp"
#include <iostream>
#include <stdexcept>
#include <limits>
namespace i=hexapod_bridge::body_imu;
int checks=0;void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
i::Wire frame(size_t channel){
    i::Wire w{};w[0]=0x7e;w[1]=0x23;w[2]=uint8_t(i::kLengths[channel]);w[3]=i::kKinds[channel];
    if(channel==0){w[8]=0;w[9]=8;} // ~1 g on sensor Z.
    else{const float value=channel==1?1:0;uint32_t bits;std::memcpy(&bits,&value,4);
        for(size_t b=0;b<4;++b)w[4+b]=uint8_t(bits>>(8*b));}
    for(size_t b=0;b<i::kLengths[channel]-1;++b)w[i::kLengths[channel]-1]=uint8_t(w[i::kLengths[channel]-1]+w[b]);
    return w;
}
int main(){try{
    std::array<uint8_t,16> id{};id[0]=7;i::Decoder decoder(id);
    auto raw=frame(0);check(i::valid_wire(raw,0),"raw frame checksum");
    check(!decoder.feed(raw.data(),5,1000)&&decoder.buffered()==5,"fragment buffering");
    check(decoder.feed(raw.data()+5,18,1000),"fragment decode");
    auto s=decoder.snapshot(1000);check(i::valid(s)&&s.channel_sequence[0]==1,"snapshot identity");
    check(std::abs(i::decode_channel(raw,0).values[2]-2048.0*16/32767*9.80665)<1e-12,"raw SI scaling");
    for(size_t c=1;c<4;++c){auto w=frame(c);check(decoder.feed(w.data(),i::kLengths[c],1100+c),"channel decode");}
    s=decoder.snapshot(1200);check(s.channel_sequence[0]==1&&s.channel_age_us[0]==200,"other channels renewed gyro");
    auto response=i::response(3,s);i::Snapshot decoded;
    check(i::decode_response(response,3,decoded)&&decoded.wire==s.wire,"wire schema round trip");
    check(!i::decode_response(response,4,decoded),"nonce mismatch");response.back()=1;
    check(!i::decode_response(response,3,decoded),"reserved bytes");
    i::ReceiverState receiver;check(receiver.accept(s,1200,1300),"first receiver sample");
    check(receiver.view(1300).fresh[0]&&receiver.view(1300).peer_authenticated,"fresh authenticated view");
    auto repeat=s;repeat.age_us=0;repeat.channel_age_us.fill(0);
    check(receiver.accept(repeat,10000,10001),"duplicate legitimate snapshot");
    check(*receiver.view(10001).age_upper_us[0]>=9001,"duplicate revived gyro age");
    check(!receiver.view(300000).fresh[0],"stale gyro survived");
    repeat.wire[0][4]=1;repeat.wire[0][22]=uint8_t(repeat.wire[0][22]+1);
    check(!receiver.accept(repeat,11000,11001),"same ID changed contents");
    repeat=s;repeat.stream[0]=8;check(!receiver.accept(repeat,11000,11001),"source replacement accepted");
    repeat=s;repeat.sequence=3;check(!receiver.accept(repeat,11000,11001),"aggregate sequence regressed");
    receiver.disconnect();check(!receiver.view(13000).fresh[0]&&!receiver.view(13000).peer_authenticated,"disconnect retained authority");
    auto bad=raw;bad[22]^=1;const auto before=decoder.snapshot(1200).sequence;
    decoder.feed(bad.data(),23,1300);check(decoder.snapshot(1300).sequence==before&&decoder.bad_frames,"bad checksum refreshed source");
    std::vector<uint8_t> noise(100000,0x7e);decoder.feed(noise.data(),noise.size(),1400);check(decoder.buffered()<=23,"unbounded parser allocation");
    bool time_error=false;try{decoder.snapshot(1300);}catch(...){time_error=true;}check(time_error,"reversed source clock");
    auto zero=frame(1);std::fill(zero.begin()+4,zero.begin()+20,0);zero[20]=0;
    for(size_t b=0;b<20;++b)zero[20]=uint8_t(zero[20]+zero[b]);
    check(!i::decode_channel(zero,1).valid,"zero quaternion accepted");
    const float nan=std::numeric_limits<float>::quiet_NaN();uint32_t bits;std::memcpy(&bits,&nan,4);
    auto nonfinite=frame(2);for(size_t b=0;b<4;++b)nonfinite[4+b]=uint8_t(bits>>(8*b));nonfinite[16]=0;
    for(size_t b=0;b<16;++b)nonfinite[16]=uint8_t(nonfinite[16]+nonfinite[b]);
    check(i::valid_wire(nonfinite,2)&&!i::decode_channel(nonfinite,2).valid,"nonfinite orientation promoted");
    check(i::valid(decoder.snapshot(4000000000ULL)),"old optional channel broke continuous source schema");
    std::cout<<"IMU protocol/decoder checks: "<<checks<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
