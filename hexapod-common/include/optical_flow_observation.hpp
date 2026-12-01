#pragma once
#include "sonar_observation.hpp"

// Read-only observation side channel; never a RobotState or actuator packet.
namespace hexapod_bridge::flow {
using sonar::put;
using sonar::get;
inline constexpr size_t kQueryBytes=16, kResponseBytes=128;
inline constexpr uint64_t kFreshAgeUs=200000, kMaxReplyUs=1000000, kMaxStreamFenceUs=3200000;
enum class Protocol : uint8_t { Micolink=1, MspV2=2, IdealSim=3 };
enum class Status : uint8_t { Waiting, Receiving, Stopped, SourceFault, TimeFault };
struct Mount {
    bool configured{false};
    std::array<double,3> position_m{0,0,0};
    // Sensor X/Y in server body forward/left/up; Z = X cross Y.
    std::array<double,3> x{1,0,0}, y{0,-1,0};
};
inline std::array<double,3> beam(const Mount& m) {
    return {m.x[1]*m.y[2]-m.x[2]*m.y[1],m.x[2]*m.y[0]-m.x[0]*m.y[2],m.x[0]*m.y[1]-m.x[1]*m.y[0]};
}
inline bool valid_mount(const Mount& m) {
    double xx=0, yy=0, xy=0;
    for(size_t i=0;i<3;++i) {
        if(!std::isfinite(m.position_m[i]) || std::abs(m.position_m[i])>1 ||
           !std::isfinite(m.x[i]) || !std::isfinite(m.y[i])) return false;
        xx+=m.x[i]*m.x[i]; yy+=m.y[i]*m.y[i]; xy+=m.x[i]*m.y[i];
    }
    return std::abs(xx-1)<1e-6 && std::abs(yy-1)<1e-6 && std::abs(xy)<1e-6;
}
struct Settings {
    std::string host, ca, cert, key;
    uint16_t port{9875};
    bool physics_sim{false};
    Mount mount{};
    bool enabled() const { return !host.empty(); }
};
struct Snapshot {
    std::array<uint8_t,16> stream{};
    uint64_t sequence{}, age_us{};
    uint64_t range_sequence{}, flow_sequence{}, range_age_us{}, flow_age_us{};
    uint64_t sensor_ms{}; // Opaque device clock, never subtracted from host time.
    double distance_m{};
    int32_t raw_x{}, raw_y{};
    uint8_t quality{}, range_quality{}, range_status{}, flow_status{}, strength{}, precision{};
    bool has_sensor_time{false};
    Protocol protocol{Protocol::Micolink};
    Status status{Status::Waiting};
};
inline bool valid(const Snapshot& s) {
    if(std::all_of(s.stream.begin(),s.stream.end(),[](uint8_t c){return !c;}) ||
       uint8_t(s.protocol)<1 || uint8_t(s.protocol)>3 || uint8_t(s.status)>4 ||
       s.age_us>3600000000ULL || s.range_age_us>3600000000ULL || s.flow_age_us>3600000000ULL ||
       !std::isfinite(s.distance_m) || s.distance_m<0 || s.distance_m>4294967.295 ||
       s.range_sequence>s.sequence || s.flow_sequence>s.sequence ||
       (s.has_sensor_time && s.protocol!=Protocol::Micolink) ||
       (!s.has_sensor_time && s.sensor_ms) ||
       (!s.range_sequence && (s.distance_m || s.range_age_us || s.range_quality || s.range_status || s.strength || s.precision)) ||
       (!s.flow_sequence && (s.raw_x || s.raw_y || s.flow_age_us || s.quality || s.flow_status))) return false;
    return s.status==Status::Waiting ? s.sequence==0 : s.sequence>0;
}
inline std::vector<uint8_t> header(size_t n,uint8_t kind,uint64_t nonce) {
    if(!nonce) throw std::invalid_argument("zero flow nonce");
    std::vector<uint8_t> b(n); b[0]='H';b[1]='X';b[2]='F';b[3]='1';b[4]=1;b[6]=kind;put(b,8,nonce);return b;
}
inline bool check_header(const std::vector<uint8_t>& b,size_t n,uint8_t kind) {
    return b.size()==n && b[0]=='H'&&b[1]=='X'&&b[2]=='F'&&b[3]=='1'&&b[4]==1&&
        b[5]==0&&b[6]==kind&&b[7]==0&&get(b,8);
}
inline std::vector<uint8_t> query(uint64_t n){return header(kQueryBytes,1,n);}
inline std::vector<uint8_t> subscribe(uint64_t n){return header(kQueryBytes,3,n);}
inline bool decode_query(const std::vector<uint8_t>& b,uint64_t& n) {
    if(!check_header(b,kQueryBytes,1)) return false;
    n=get(b,8);return true;
}
inline bool decode_subscribe(const std::vector<uint8_t>& b,uint64_t& n) {
    if(!check_header(b,kQueryBytes,3)) return false;
    n=get(b,8);return true;
}
inline std::vector<uint8_t> response(uint64_t n,const Snapshot& s) {
    if(!valid(s)) throw std::invalid_argument("invalid flow snapshot");
    auto b=header(kResponseBytes,2,n);std::copy(s.stream.begin(),s.stream.end(),b.begin()+16);
    put(b,32,s.sequence);put(b,40,s.age_us);put(b,48,s.range_sequence);put(b,56,s.flow_sequence);
    put(b,64,s.range_age_us);put(b,72,s.flow_age_us);put(b,80,s.sensor_ms);
    uint64_t bits;std::memcpy(&bits,&s.distance_m,8);put(b,88,bits);
    put(b,96,uint32_t(s.raw_x),4);put(b,100,uint32_t(s.raw_y),4);
    b[104]=s.quality;b[105]=s.range_quality;b[106]=s.range_status;b[107]=s.flow_status;
    b[108]=s.strength;b[109]=s.precision;b[110]=s.has_sensor_time;b[111]=uint8_t(s.protocol);b[112]=uint8_t(s.status);
    return b;
}
inline bool decode_response(const std::vector<uint8_t>& b,uint64_t n,Snapshot& s) {
    if(!check_header(b,kResponseBytes,2)||get(b,8)!=n||b[110]>1||
       !std::all_of(b.begin()+113,b.end(),[](uint8_t c){return !c;})) return false;
    Snapshot p;std::copy(b.begin()+16,b.begin()+32,p.stream.begin());
    p.sequence=get(b,32);p.age_us=get(b,40);p.range_sequence=get(b,48);p.flow_sequence=get(b,56);
    p.range_age_us=get(b,64);p.flow_age_us=get(b,72);p.sensor_ms=get(b,80);
    auto bits=get(b,88);std::memcpy(&p.distance_m,&bits,8);
    auto x=uint32_t(get(b,96,4)),y=uint32_t(get(b,100,4));
    std::memcpy(&p.raw_x,&x,4);std::memcpy(&p.raw_y,&y,4);
    p.quality=b[104];p.range_quality=b[105];p.range_status=b[106];p.flow_status=b[107];
    p.strength=b[108];p.precision=b[109];p.has_sensor_time=b[110];
    p.protocol=Protocol(b[111]);p.status=Status(b[112]);if(!valid(p)) return false;s=p;return true;
}
inline std::vector<uint8_t> stream_response(uint64_t n,const Snapshot& s){auto b=response(n,s);b[6]=4;return b;}
inline bool decode_stream_response(const std::vector<uint8_t>& b,uint64_t& n,Snapshot& s){
    if(!check_header(b,kResponseBytes,4)) return false;
    auto p=b;p[6]=2;n=get(b,8);return decode_response(p,n,s);
}
struct View {
    Snapshot sample{};
    std::string health{"waiting"};
    std::optional<uint64_t> range_age_upper_us, flow_age_upper_us;
    bool range_fresh{false},flow_fresh{false},simulated{false};
    Mount mount{};
};
class ReceiverState {
    Snapshot s_{};bool have_{false},down_{false},error_{false};
    uint64_t received_{},range_upper_{},flow_upper_{};
public:
    bool accept(const Snapshot& s,uint64_t sent,uint64_t received,bool stream=true) {
        if(down_||!valid(s)||received<sent||received-sent>(stream?kMaxStreamFenceUs:kMaxReplyUs))return false;
        uint64_t ru=s.age_us+s.range_age_us+received-sent,fu=s.age_us+s.flow_age_us+received-sent;
        if(have_) {
            if(s.sequence==s_.sequence && (s.range_sequence!=s_.range_sequence || s.flow_sequence!=s_.flow_sequence))
                return false;
            if(s.stream!=s_.stream||s.protocol!=s_.protocol||s.sequence<s_.sequence||received<received_||
               s.range_sequence<s_.range_sequence||s.flow_sequence<s_.flow_sequence)return false;
            if(s.range_sequence==s_.range_sequence) {
                if(s.distance_m!=s_.distance_m||s.range_quality!=s_.range_quality||s.range_status!=s_.range_status||
                   s.strength!=s_.strength||s.precision!=s_.precision)return false;
                ru=std::max(ru,range_upper_+received-received_);
            }
            if(s.flow_sequence==s_.flow_sequence) {
                if(s.raw_x!=s_.raw_x||s.raw_y!=s_.raw_y||s.quality!=s_.quality||s.flow_status!=s_.flow_status)return false;
                fu=std::max(fu,flow_upper_+received-received_);
            }
            if(s.sequence==s_.sequence && (s.status!=s_.status||s.sensor_ms!=s_.sensor_ms||s.has_sensor_time!=s_.has_sensor_time))
                return false;
        }
        s_=s;range_upper_=ru;flow_upper_=fu;received_=received;have_=true;return true;
    }
    void disconnect(bool error=false){down_=true;error_=error;}
    View view(uint64_t now)const {
        View v;v.sample=s_;if(down_){v.health=error_?"protocol_error":"disconnected";return v;}
        if(!have_)return v;
        if(now<received_){v.health="protocol_error";return v;}
        if(s_.range_sequence)v.range_age_upper_us=range_upper_+now-received_;
        if(s_.flow_sequence)v.flow_age_upper_us=flow_upper_+now-received_;
        if(s_.status==Status::Waiting)return v;
        if(s_.status!=Status::Receiving){v.health=s_.status==Status::Stopped?"stopped":"fault";return v;}
        v.range_fresh=v.range_age_upper_us && *v.range_age_upper_us<=kFreshAgeUs;
        v.flow_fresh=v.flow_age_upper_us && *v.flow_age_upper_us<=kFreshAgeUs;
        v.health=(v.range_fresh||v.flow_fresh)?"fresh_unqualified":"stale";return v;
    }
};
inline const char* protocol_name(Protocol p){return p==Protocol::Micolink?"micolink":p==Protocol::MspV2?"msp-v2":"ideal-sim";}
inline std::string json(const View& v) {
    const bool range=v.range_fresh&&v.range_age_upper_us&&*v.range_age_upper_us<=kFreshAgeUs&&valid(v.sample)&&v.health=="fresh_unqualified";
    const bool flow=v.flow_fresh&&v.flow_age_upper_us&&*v.flow_age_upper_us<=kFreshAgeUs&&valid(v.sample)&&v.health=="fresh_unqualified";
    const bool candidate=range&&flow&&v.sample.quality>0&&v.sample.distance_m>=.08&&v.sample.distance_m<=6&&v.sample.protocol!=Protocol::MspV2;
    std::ostringstream o;o<<std::setprecision(12);
    o<<"{\"schema_version\":1,\"sensor\":\"mtf02p\",\"frame\":\"sensor_unmapped\",\"qualified_for_control\":false,\"timing_qualified\":false,"
     <<"\"provenance\":\""<<(v.simulated?"simulated":"physical_unqualified")<<"\",\"protocol\":\""<<protocol_name(v.sample.protocol)<<"\","
     <<"\"health\":\""<<v.health<<"\",\"range_fresh\":"<<(range?"true":"false")<<",\"flow_fresh\":"<<(flow?"true":"false")
     <<",\"sample_sequence\":"<<v.sample.sequence<<",\"range_sequence\":"<<v.sample.range_sequence<<",\"flow_sequence\":"<<v.sample.flow_sequence;
    o<<",\"range_age_upper_us\":";if(v.range_age_upper_us)o<<*v.range_age_upper_us;else o<<"null";
    o<<",\"flow_age_upper_us\":";if(v.flow_age_upper_us)o<<*v.flow_age_upper_us;else o<<"null";
    o<<",\"source_stream\":\"";
    for(auto c:v.sample.stream)o<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(c);
    o<<std::dec<<"\",\"source_status\":"<<unsigned(v.sample.status);
    o<<",\"observed_axes\":\"sensor_xy\",\"vertical_velocity_observed\":false";
    o<<",\"range_plausible\":"<<(range&&v.sample.distance_m>=.02&&v.sample.distance_m<=6?"true":"false");
    o<<",\"range_m\":";if(range)o<<v.sample.distance_m;else o<<"null";
    o<<",\"flow_raw\":";if(flow)o<<'['<<v.sample.raw_x<<','<<v.sample.raw_y<<']';else o<<"null";
    o<<",\"flow_quality\":";if(flow)o<<unsigned(v.sample.quality);else o<<"null";
    o<<",\"raw_units\":\""<<(v.sample.protocol==Protocol::MspV2?"unverified_msp_motion":"cm_s_at_1m")<<"\",\"velocity_candidate_sensor_mps\":";
    if(candidate)o<<'['<<v.sample.raw_x*v.sample.distance_m/100<<','<<v.sample.raw_y*v.sample.distance_m/100<<']';else o<<"null";
    o<<",\"gyro_compensated\":false,\"range_status\":"<<unsigned(v.sample.range_status)<<",\"flow_status\":"<<unsigned(v.sample.flow_status)
     <<",\"sensor_time_ms\":";if(v.sample.has_sensor_time)o<<v.sample.sensor_ms;else o<<"null";
    o<<",\"mount_configured\":"<<(v.mount.configured&&valid_mount(v.mount)?"true":"false");
    if(v.mount.configured&&valid_mount(v.mount)){
        o<<",\"mount_position_m\":["<<v.mount.position_m[0]<<','<<v.mount.position_m[1]<<','<<v.mount.position_m[2]
         <<"],\"sensor_x_body\":["<<v.mount.x[0]<<','<<v.mount.x[1]<<','<<v.mount.x[2]
         <<"],\"sensor_y_body\":["<<v.mount.y[0]<<','<<v.mount.y[1]<<','<<v.mount.y[2]<<']';
    }
    o<<'}';return o.str();
}
} // namespace hexapod_bridge::flow
