#pragma once
#include "yahboom_observation.hpp"
#include "yahboom_configuration.hpp"
#include <sstream>
#include <iomanip>

// Bench-only receipt statistics. These are not acquisition timestamps, a
// packet-loss detector (the wire has no sequence), or a configuration getter.
namespace hexapod_bridge::body_imu::rate_audit {
inline std::array<uint8_t,7> command(int hz) {
    return configuration::command(configuration::Operation::ReportRate,hz);
}
inline uint64_t quantile(std::vector<uint64_t> x,double p) {
    if(x.empty())return 0;
    std::sort(x.begin(),x.end());
    return x[size_t(std::ceil(p*double(x.size())))-1];
}
class Window {
    Decoder decoder_;
    std::array<std::vector<uint64_t>,4> times_{};
    std::array<uint64_t,4> invalid_{};
    uint64_t start_,end_,last_;
public:
    Window(uint64_t start,uint64_t end):decoder_({1},true),start_(start),end_(end),last_(start) {
        if(end<=start)throw std::invalid_argument("invalid rate window");
    }
    void feed(const uint8_t* data,size_t count,uint64_t receipt) {
        if(receipt<last_||receipt<start_||receipt>end_)throw std::invalid_argument("rate window receipt ordering");
        last_=receipt;
        // Feed byte-wise so multiple same-channel frames in a USB batch are
        // counted, rather than collapsed into the decoder's latest snapshot.
        for(size_t n=0;n<count;++n)if(decoder_.feed(data+n,1,receipt)) {
            const auto snapshot=decoder_.snapshot(receipt);
            for(size_t c=0;c<4;++c)if(snapshot.channel_sequence[c]==snapshot.sequence) {
                if(times_[c].size()>=100000)throw std::runtime_error("bounded rate audit exceeded");
                times_[c].push_back(receipt);
                if(!decode_channel(snapshot.wire[c],c).valid)++invalid_[c];
            }
        }
    }
    bool ready(size_t required=4)const {
        if(!required||required>4)throw std::invalid_argument("invalid required-channel count");
        for(size_t c=0;c<required;++c)
            if(times_[c].size()<3||invalid_[c]||times_[c].front()==times_[c].back()||end_-times_[c].back()>200000)return false;
        return decoder_.bad_frames==0;
    }
    std::string json(size_t required=4)const {
        std::ostringstream out;out<<std::setprecision(12);
        out<<"{\"start_us\":"<<start_<<",\"end_us\":"<<end_
           <<",\"bad_frames\":"<<decoder_.bad_frames<<",\"unknown_frames\":"<<decoder_.unknown_frames
           <<",\"partial_bytes\":"<<decoder_.buffered()<<",\"channels\":[";
        for(size_t c=0;c<4;++c) {
            if(c)out<<',';
            const auto& times=times_[c];std::vector<uint64_t> intervals,group_gaps;
            size_t groups=0;uint64_t previous=0;
            for(size_t n=0;n<times.size();++n) {
                if(n)intervals.push_back(times[n]-times[n-1]);
                if(!n||times[n]!=previous) {
                    if(n)group_gaps.push_back(times[n]-previous);
                    ++groups;previous=times[n];
                }
            }
            out<<"{\"kind\":"<<unsigned(kKinds[c])<<",\"frames\":"<<times.size()
               <<",\"invalid_frames\":"<<invalid_[c]<<",\"receipt_groups\":"<<groups
               <<",\"same_receipt_frames\":"<<times.size()-groups
               <<",\"window_rate_hz\":"<<double(times.size())*1e6/double(end_-start_)
               <<",\"span_rate_hz\":";
            if(times.size()>1&&times.back()>times.front())out<<double(times.size()-1)*1e6/double(times.back()-times.front());
            else out<<"null";
            out<<",\"first_receipt_us\":";
            if(times.empty())out<<"null";else out<<times.front();
            out<<",\"last_receipt_us\":";
            if(times.empty())out<<"null";else out<<times.back();
            out<<",\"max_silence_us\":";
            uint64_t silence=times.empty()?end_-start_:std::max(times.front()-start_,end_-times.back());
            for(auto gap:group_gaps)silence=std::max(silence,gap);
            out<<silence<<",\"interval_p50_us\":"<<quantile(intervals,.5)
               <<",\"interval_p95_us\":"<<quantile(intervals,.95)
               <<",\"interval_p99_us\":"<<quantile(intervals,.99)
               <<",\"group_gap_max_us\":"<<quantile(group_gaps,1)<<'}';
        }
        out<<"],\"valid_baseline\":"<<(ready(required)?"true":"false")<<'}';return out.str();
    }
};
}
