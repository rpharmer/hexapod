#include "yahboom_observation.hpp"
namespace hexapod_bridge::body_imu {
bool Decoder::feed(const uint8_t* bytes,size_t count,uint64_t now){
    if(now<last_receipt_)throw std::invalid_argument("IMU receipt time reversed");
    last_receipt_=now;bool changed=false;
    // Consume byte-wise; hostile noise cannot allocate an unbounded buffer.
    for(size_t index=0;index<count;++index){
        buffer_.push_back(bytes[index]);
        while(!buffer_.empty()){
            if(buffer_[0]!=0x7e||(buffer_.size()>1&&buffer_[1]!=0x23)){buffer_.erase(buffer_.begin());continue;}
            if(buffer_.size()<4)break;
            const size_t length=buffer_[2];const auto kind=buffer_[3];
            const auto found=std::find(kKinds.begin(),kKinds.end(),kind);
            if(length<5||length>23||(found!=kKinds.end()&&length!=kLengths[size_t(found-kKinds.begin())])){
                ++bad_frames;buffer_.erase(buffer_.begin());continue;
            }
            if(buffer_.size()<length)break;
            uint8_t sum=0;for(size_t i=0;i<length-1;++i)sum=uint8_t(sum+buffer_[i]);
            if(sum!=buffer_[length-1]){++bad_frames;buffer_.erase(buffer_.begin());continue;}
            if(found!=kKinds.end()){
                const auto channel=size_t(found-kKinds.begin());Wire wire{};
                std::copy_n(buffer_.begin(),length,wire.begin());latest_.wire[channel]=wire;
                latest_.channel_sequence[channel]=++latest_.sequence;receipts_[channel]=now;
                latest_.status=Status::Receiving;changed=true;
            }else ++unknown_frames;
            buffer_.erase(buffer_.begin(),buffer_.begin()+length);
        }
    }
    return changed;
}
Snapshot Decoder::snapshot(uint64_t now)const{
    if(now<last_receipt_)throw std::invalid_argument("IMU receipt time reversed");
    auto s=latest_;
    for(size_t i=0;i<4;++i)if(s.channel_sequence[i])
        s.channel_age_us[i]=std::min<uint64_t>(3600000000ULL,now-receipts_[i]);
    return s;
}
}
