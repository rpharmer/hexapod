#pragma once
#include "sonar_observation.hpp"

// HXI2 is a new, read-only C++ side channel. It is deliberately not the
// legacy Python length-prefixed JSON protocol or an actuator message.
namespace hexapod_bridge::body_imu {
using sonar::put;
using sonar::get;
inline constexpr size_t kQueryBytes=16, kResponseBytes=208;
inline constexpr uint64_t kFreshAgeUs=200000, kMaxStreamFenceUs=3200000;
inline constexpr std::array<uint8_t,4> kKinds{0x04,0x16,0x26,0x32};
inline constexpr std::array<size_t,4> kLengths{23,21,17,21};
enum class Status : uint8_t { Waiting, Receiving, Stopped, SourceFault, TimeFault };
using Wire=std::array<uint8_t,23>;
struct Snapshot {
    std::array<uint8_t,16> stream{};
    uint64_t sequence{},age_us{};
    std::array<uint64_t,4> channel_sequence{},channel_age_us{};
    std::array<Wire,4> wire{};
    Status status{Status::Waiting};
    bool recorded{false};
};
struct Settings {
    std::string host,ca,cert,key;
    uint16_t port{9876};
    bool enabled()const{return !host.empty();}
};
inline bool valid_wire(const Wire& w,size_t channel){
    if(channel>=4)return false;
    const auto n=kLengths[channel];uint8_t sum=0;
    for(size_t i=0;i<n-1;++i)sum=uint8_t(sum+w[i]);
    return w[0]==0x7e&&w[1]==0x23&&w[2]==n&&w[3]==kKinds[channel]&&sum==w[n-1]&&
        std::all_of(w.begin()+n,w.end(),[](uint8_t c){return !c;});
}
struct Channel { std::array<double,9> values{};size_t count{};bool valid{false}; };
inline Channel decode_channel(const Wire& w,size_t channel){
    Channel result;if(!valid_wire(w,channel))return result;
    result.count=channel==0?9:channel==2?3:4;
    if(channel==0){
        constexpr double pi=3.14159265358979323846;
        const std::array<double,3> scale{16.0/32767*9.80665,2000.0/32767*pi/180,800.0/32767};
        for(size_t i=0;i<9;++i){
            const uint16_t bits=uint16_t(w[4+2*i])|(uint16_t(w[5+2*i])<<8);
            int16_t signed_bits;std::memcpy(&signed_bits,&bits,2);result.values[i]=signed_bits*scale[i/3];
        }
    }else for(size_t i=0;i<result.count;++i){
        uint32_t bits=0;for(size_t b=0;b<4;++b)bits|=uint32_t(w[4+4*i+b])<<(8*b);
        float value;std::memcpy(&value,&bits,4);result.values[i]=value;
    }
    result.valid=std::all_of(result.values.begin(),result.values.end(),[](double x){return std::isfinite(x);});
    if(channel==1){
        double norm=0;for(size_t i=0;i<4;++i)norm+=result.values[i]*result.values[i];
        result.valid=result.valid&&norm>=.25&&norm<=2.25;
    }
    return result;
}
inline bool valid(const Snapshot& s){
    if(std::all_of(s.stream.begin(),s.stream.end(),[](uint8_t c){return !c;})||uint8_t(s.status)>4||s.age_us>3600000000ULL)
        return false;
    if((s.status==Status::Waiting)!=(s.sequence==0))return false;
    for(size_t i=0;i<4;++i){
        if(s.channel_sequence[i]>s.sequence||s.channel_age_us[i]>3600000000ULL)return false;
        if(s.channel_sequence[i]){if(!valid_wire(s.wire[i],i))return false;}
        else if(s.channel_age_us[i]||std::any_of(s.wire[i].begin(),s.wire[i].end(),[](uint8_t c){return c;}))return false;
    }
    return true;
}
inline std::vector<uint8_t> header(size_t size,uint8_t kind,uint64_t nonce){
    if(!nonce)throw std::invalid_argument("zero IMU nonce");
    std::vector<uint8_t> bytes(size);bytes[0]='H';bytes[1]='X';bytes[2]='I';bytes[3]='2';bytes[4]=2;bytes[6]=kind;put(bytes,8,nonce);return bytes;
}
inline bool check_header(const std::vector<uint8_t>& b,size_t size,uint8_t kind){
    return b.size()==size&&b[0]=='H'&&b[1]=='X'&&b[2]=='I'&&b[3]=='2'&&b[4]==2&&b[5]==0&&b[6]==kind&&b[7]==0&&get(b,8);
}
inline auto query(uint64_t n){return header(kQueryBytes,1,n);}
inline auto subscribe(uint64_t n){return header(kQueryBytes,3,n);}
inline bool decode_query(const std::vector<uint8_t>& b,uint64_t& n){if(!check_header(b,kQueryBytes,1))return false;n=get(b,8);return true;}
inline bool decode_subscribe(const std::vector<uint8_t>& b,uint64_t& n){if(!check_header(b,kQueryBytes,3))return false;n=get(b,8);return true;}
inline std::vector<uint8_t> response(uint64_t n,const Snapshot& s){
    if(!valid(s))throw std::invalid_argument("invalid IMU snapshot");
    auto b=header(kResponseBytes,2,n);std::copy(s.stream.begin(),s.stream.end(),b.begin()+16);put(b,32,s.sequence);put(b,40,s.age_us);
    size_t offset=114;
    for(size_t i=0;i<4;++i){put(b,48+8*i,s.channel_sequence[i]);put(b,80+8*i,s.channel_age_us[i]);
        std::copy_n(s.wire[i].begin(),kLengths[i],b.begin()+offset);offset+=kLengths[i];}
    b[112]=uint8_t(s.status);b[113]=s.recorded;return b;
}
inline bool decode_response(const std::vector<uint8_t>& b,uint64_t n,Snapshot& s){
    if(!check_header(b,kResponseBytes,2)||get(b,8)!=n||b[113]>1||
        std::any_of(b.begin()+196,b.end(),[](uint8_t c){return c;}))return false;
    Snapshot p;std::copy_n(b.begin()+16,16,p.stream.begin());p.sequence=get(b,32);p.age_us=get(b,40);
    p.status=Status(b[112]);p.recorded=b[113];size_t offset=114;
    for(size_t i=0;i<4;++i){p.channel_sequence[i]=get(b,48+8*i);p.channel_age_us[i]=get(b,80+8*i);
        std::copy_n(b.begin()+offset,kLengths[i],p.wire[i].begin());offset+=kLengths[i];}
    if(!valid(p))return false;
    s=p;return true;
}
inline auto stream_response(uint64_t n,const Snapshot& s){auto b=response(n,s);b[6]=4;return b;}
inline bool decode_stream_response(const std::vector<uint8_t>& b,uint64_t& n,Snapshot& s){
    if(!check_header(b,kResponseBytes,4))return false;
    auto p=b;p[6]=2;n=get(b,8);return decode_response(p,n,s);
}
struct View {
    Snapshot sample{};std::string health{"waiting"};
    bool peer_authenticated{false};
    std::array<std::optional<uint64_t>,4> age_upper_us{};
    std::array<bool,4> fresh{};
};
class ReceiverState {
    Snapshot last_{};bool have_{false},down_{false},error_{false};uint64_t received_{};
    std::array<uint64_t,4> upper_{};
public:
    bool accept(const Snapshot& s,uint64_t sent,uint64_t received){
        if(down_||!valid(s)||received<sent||received-sent>kMaxStreamFenceUs)return false;
        auto upper=upper_;
        if(have_&&(s.stream!=last_.stream||s.recorded!=last_.recorded||s.sequence<last_.sequence||received<received_))return false;
        for(size_t i=0;i<4;++i){
            upper[i]=s.age_us+s.channel_age_us[i]+received-sent;
            if(have_){
                if(s.channel_sequence[i]<last_.channel_sequence[i]||
                   (s.sequence==last_.sequence&&s.channel_sequence[i]!=last_.channel_sequence[i]))return false;
                if(s.channel_sequence[i]==last_.channel_sequence[i]){
                    if(s.wire[i]!=last_.wire[i])return false;
                    upper[i]=std::max(upper[i],upper_[i]+received-received_);
                }
            }
        }
        if(have_&&s.sequence==last_.sequence&&s.status!=last_.status)return false;
        last_=s;upper_=upper;received_=received;have_=true;return true;
    }
    void disconnect(bool error=false){down_=true;error_=error;}
    View view(uint64_t now)const{
        View v;v.sample=last_;v.peer_authenticated=have_&&!down_;
        if(down_){v.health=error_?"protocol_error":"disconnected";return v;}
        if(!have_)return v;
        if(now<received_){v.health="protocol_error";return v;}
        for(size_t i=0;i<4;++i)if(last_.channel_sequence[i])v.age_upper_us[i]=upper_[i]+now-received_;
        if(last_.status==Status::Waiting)return v;
        if(last_.status!=Status::Receiving){v.health=last_.status==Status::Stopped?"stopped":"fault";return v;}
        for(size_t i=0;i<4;++i)v.fresh[i]=v.age_upper_us[i]&&*v.age_upper_us[i]<=kFreshAgeUs&&decode_channel(last_.wire[i],i).valid;
        v.health=std::any_of(v.fresh.begin(),v.fresh.end(),[](bool x){return x;})?"fresh_unqualified":"stale";return v;
    }
};
inline std::string json(const View& v){
    std::ostringstream o;o<<std::setprecision(12);
    o<<"{\"schema_version\":2,\"sensor\":\"yahboom\",\"frame\":\"sensor_unmapped\",\"qualified_for_control\":false,\"timing_qualified\":false,\"peer_authenticated\":"<<(v.peer_authenticated?"true":"false")
        <<",\"provenance\":\""<<(v.sample.recorded?"recorded":"physical_unqualified")<<"\",\"health\":\""<<v.health<<"\",\"sample_sequence\":"<<v.sample.sequence<<",\"source_stream\":\"";
    for(auto c:v.sample.stream)o<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(c);
    o<<std::dec<<"\",\"channels\":[";
    for(size_t i=0;i<4;++i){if(i)o<<',';const auto decoded=decode_channel(v.sample.wire[i],i);
        const bool fresh=v.fresh[i]&&v.age_upper_us[i]&&*v.age_upper_us[i]<=kFreshAgeUs&&decoded.valid&&v.health=="fresh_unqualified";
        o<<"{\"kind\":"<<unsigned(kKinds[i])<<",\"sequence\":"<<v.sample.channel_sequence[i]<<",\"fresh\":"<<(fresh?"true":"false")<<",\"age_upper_us\":";
        if(v.age_upper_us[i])o<<*v.age_upper_us[i];else o<<"null";
        o<<",\"values\":";if(fresh){o<<'[';for(size_t j=0;j<decoded.count;++j){if(j)o<<',';o<<decoded.values[j];}o<<']';}else o<<"null";
        o<<'}';
    }
    o<<"],\"acquisition_timestamp_available\":false}";return o.str();
}
}
