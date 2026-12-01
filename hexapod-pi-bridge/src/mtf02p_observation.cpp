#include "mtf02p_observation.hpp"
#include <stdexcept>
namespace hexapod_bridge::flow {
namespace {
uint32_t u32(const std::vector<uint8_t>& b,size_t p){return uint32_t(b[p])|uint32_t(b[p+1])<<8|uint32_t(b[p+2])<<16|uint32_t(b[p+3])<<24;}
int32_t i32(const std::vector<uint8_t>& b,size_t p){auto u=u32(b,p);int32_t s;std::memcpy(&s,&u,4);return s;}
int16_t i16(const std::vector<uint8_t>& b,size_t p){uint16_t u=b[p]|uint16_t(b[p+1])<<8;int16_t s;std::memcpy(&s,&u,2);return s;}
uint8_t crc(const std::vector<uint8_t>& b){uint8_t c=0;for(size_t i=3;i+1<b.size();++i){c^=b[i];for(int j=0;j<8;++j)c=uint8_t((c<<1)^((c&128)?0xd5:0));}return c;}
}
Decoder::Decoder(Protocol protocol,std::array<uint8_t,16> stream){
    latest_.protocol=protocol;latest_.stream=stream;
    if(protocol==Protocol::IdealSim||!valid(latest_))throw std::invalid_argument("invalid physical flow decoder identity");
}
void Decoder::consume(const std::vector<uint8_t>& b,uint64_t now){
    if(latest_.protocol==Protocol::Micolink){
        if(b[3]!=0x51||b[5]!=20){++ignored_frames;return;}
        const auto stamp=u32(b,6);
        if(time_fault_){++ignored_frames;return;}
        if(sensor_ms_){
            const uint32_t delta=stamp-*sensor_ms_;
            if(!delta){++duplicate_times;return;}
            if(delta>=0x80000000U){time_fault_=true;++latest_.sequence;latest_.status=Status::TimeFault;return;}
            unwrapped_ms_+=delta;
        }else unwrapped_ms_=stamp;
        sensor_ms_=stamp;
        ++latest_.sequence;latest_.range_sequence=latest_.flow_sequence=latest_.sequence;
        latest_.has_sensor_time=true;latest_.sensor_ms=unwrapped_ms_;
        latest_.distance_m=u32(b,10)*.001;latest_.strength=b[14];latest_.precision=b[15];
        latest_.range_status=b[16];latest_.raw_x=i16(b,18);latest_.raw_y=i16(b,20);
        latest_.quality=b[22];latest_.flow_status=b[23];
        range_receipt_=flow_receipt_=now;
    }else{
        const auto id=uint16_t(b[4])|uint16_t(b[5])<<8;
        const auto len=uint16_t(b[6])|uint16_t(b[7])<<8;
        if(b[3] || !((id==0x1f01&&len==5)||(id==0x1f02&&len==9))){++ignored_frames;return;}
        ++latest_.sequence;
        if(id==0x1f01){
            latest_.range_sequence=latest_.sequence;latest_.range_quality=b[8];
            const auto mm=i32(b,9);latest_.distance_m=mm<0?0:mm*.001;
            latest_.range_status=mm<0?255:0;range_receipt_=now;
        }else{
            latest_.flow_sequence=latest_.sequence;latest_.quality=b[8];
            latest_.raw_x=i32(b,9);latest_.raw_y=i32(b,13);flow_receipt_=now;
        }
    }
    latest_.status=Status::Receiving;
}
bool Decoder::feed(const uint8_t* data,size_t n,uint64_t now){
    if(!now||now<last_receipt_)throw std::invalid_argument("flow host clock regressed");
    last_receipt_=now;const auto prior=latest_.sequence;
    for(size_t i=0;i<n;++i){
        bytes_.push_back(data[i]);
        while(!bytes_.empty()){
            const bool mic=latest_.protocol==Protocol::Micolink;
            if(mic){
                if(bytes_[0]!=0xef){bytes_.erase(bytes_.begin());continue;}
                if(bytes_.size()<6)break;
                if(bytes_[5]>64){++bad_frames;bytes_.erase(bytes_.begin());continue;}
                const size_t size=7+bytes_[5];if(bytes_.size()<size)break;
                std::vector<uint8_t> frame(bytes_.begin(),bytes_.begin()+size);
                uint8_t sum=0;for(size_t j=0;j+1<size;++j)sum+=frame[j];
                if(sum!=frame.back()){++bad_frames;bytes_.erase(bytes_.begin());continue;}
                bytes_.erase(bytes_.begin(),bytes_.begin()+size);consume(frame,now);
            }else{
                if(bytes_[0]!='$'||(bytes_.size()>1&&bytes_[1]!='X')||(bytes_.size()>2&&bytes_[2]!='<')){
                    bytes_.erase(bytes_.begin());continue;
                }
                if(bytes_.size()<8)break;
                const size_t len=uint16_t(bytes_[6])|uint16_t(bytes_[7])<<8;
                if(len>64){++bad_frames;bytes_.erase(bytes_.begin());continue;}
                const size_t size=9+len;if(bytes_.size()<size)break;
                std::vector<uint8_t> frame(bytes_.begin(),bytes_.begin()+size);
                if(crc(frame)!=frame.back()){++bad_frames;bytes_.erase(bytes_.begin());continue;}
                bytes_.erase(bytes_.begin(),bytes_.begin()+size);consume(frame,now);
            }
        }
    }
    return latest_.sequence!=prior;
}
Snapshot Decoder::snapshot(uint64_t now)const{
    if(now<last_receipt_)throw std::invalid_argument("flow snapshot clock regressed");
    auto s=latest_;
    if(s.range_sequence)s.range_age_us=std::min<uint64_t>(3600000000ULL,now-range_receipt_);
    if(s.flow_sequence)s.flow_age_us=std::min<uint64_t>(3600000000ULL,now-flow_receipt_);
    return s;
}
}
