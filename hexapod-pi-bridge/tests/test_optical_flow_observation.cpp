#include "mtf02p_observation.hpp"
#include "optical_flow_sim_protocol.hpp"
#include <iostream>
#include <stdexcept>
namespace f=hexapod_bridge::flow;
int checks=0;
void check(bool ok,const char* label){++checks;if(!ok)throw std::runtime_error(label);}
std::vector<uint8_t> mic(uint32_t ms,int16_t x=-25,int16_t y=50){
    std::vector<uint8_t> b(27);b[0]=0xef;b[1]=1;b[3]=0x51;b[5]=20;
    f::put(b,6,ms,4);f::put(b,10,174,4);b[14]=42;b[15]=7;b[16]=2;
    f::put(b,18,uint16_t(x),2);f::put(b,20,uint16_t(y),2);b[22]=80;b[23]=3;
    for(size_t i=0;i+1<b.size();++i)b.back()+=b[i];
    return b;
}
std::vector<uint8_t> msp(bool range,int32_t x=-123,int32_t y=456){
    std::vector<uint8_t> b(range?14:18);b[0]='$';b[1]='X';b[2]='<';
    f::put(b,4,range?0x1f01:0x1f02,2);f::put(b,6,range?5:9,2);b[8]=88;
    f::put(b,9,uint32_t(range?174:x),4);if(!range)f::put(b,13,uint32_t(y),4);
    uint8_t crc=0;for(size_t i=3;i+1<b.size();++i){crc^=b[i];for(int j=0;j<8;++j)crc=uint8_t((crc<<1)^((crc&128)?0xd5:0));}b.back()=crc;return b;
}
int main(){try{
    std::array<uint8_t,16> id{};id[0]=7;
    f::Decoder d(f::Protocol::Micolink,id);auto packet=mic(100);
    for(auto byte:packet)d.feed(&byte,1,1000);
    auto s=d.snapshot(1000);
    check(s.sequence==1&&s.range_sequence==1&&s.flow_sequence==1,"fragmented mic sequence");
    check(s.raw_x==-25&&s.raw_y==50&&s.quality==80&&s.strength==42&&s.precision==7,"mic signed/raw fields");
    check(s.range_status==2&&s.flow_status==3&&s.sensor_ms==100&&std::abs(s.distance_m-.174)<1e-12,"mic range/time/status");
    f::ReceiverState candidate_rx;candidate_rx.accept(s,1000,1100);auto candidate_view=candidate_rx.view(1200);
    auto candidate_json=f::json(candidate_view);
    check(candidate_json.find("\"velocity_candidate_sensor_mps\":[-0.0435,0.087]")!=std::string::npos,"Micolink candidate scaling");
    candidate_view.sample.quality=0;
    check(f::json(candidate_view).find("\"velocity_candidate_sensor_mps\":null")!=std::string::npos,"zero-quality candidate");
    candidate_view.sample.quality=80;candidate_view.sample.distance_m=.07;
    check(f::json(candidate_view).find("\"velocity_candidate_sensor_mps\":null")!=std::string::npos,"below working height candidate");
    candidate_view.sample.distance_m=6.1;
    check(f::json(candidate_view).find("\"velocity_candidate_sensor_mps\":null")!=std::string::npos,"out-of-range candidate");
    check(candidate_json.find("\"vertical_velocity_observed\":false")!=std::string::npos,"invented vertical velocity");
    check(d.buffered()==0,"parser retains complete packet");
    check(!d.feed(packet.data(),packet.size(),2000)&&d.duplicate_times==1,"duplicate device time renewed");
    auto corrupt=mic(101);corrupt.back()^=1;d.feed(corrupt.data(),corrupt.size(),3000);
    check(d.bad_frames>0&&d.snapshot(3000).sequence==1,"bad checksum accepted");
    packet=mic(101);d.feed(packet.data(),packet.size(),4000);
    check(d.snapshot(4000).sequence==2,"checksum recovery");
    auto reversed=mic(50);d.feed(reversed.data(),reversed.size(),5000);
    check(d.snapshot(5000).status==f::Status::TimeFault,"reversed clock not latched");
    packet=mic(200);check(!d.feed(packet.data(),packet.size(),6000),"time fault recovered silently");
    f::Decoder wrap(f::Protocol::Micolink,id);packet=mic(0xfffffff0U);wrap.feed(packet.data(),packet.size(),1000);
    packet=mic(10);wrap.feed(packet.data(),packet.size(),2000);
    check(wrap.snapshot(2000).sensor_ms==0x10000000aULL,"device time wrap");
    bool threw=false;try{wrap.snapshot(100);}catch(...){threw=true;}check(threw,"host clock reversal");
    f::Snapshot decoded;auto encoded=f::response(9,s);
    check(encoded.size()==128&&f::decode_response(encoded,9,decoded),"wire roundtrip");
    check(decoded.raw_x==s.raw_x&&decoded.distance_m==s.distance_m,"wire value loss");
    check(!f::decode_response(encoded,8,decoded),"nonce mismatch");
    encoded[4]=2;check(!f::decode_response(encoded,9,decoded),"schema mismatch");
    encoded=f::response(9,s);encoded[127]=1;check(!f::decode_response(encoded,9,decoded),"reserved bytes");
    s.distance_m=std::numeric_limits<double>::quiet_NaN();check(!f::valid(s),"nonfinite distance");
    s=d.snapshot(6000);s.status=f::Status::Receiving;s.sequence=4;s.range_sequence=s.flow_sequence=4;
    f::ReceiverState rx;check(rx.accept(s,10000,11000),"initial accept");
    auto v=rx.view(12000);check(v.range_fresh&&v.flow_fresh,"fresh independent channels");
    check(rx.accept(s,210000,211000),"duplicate poll");
    check(!rx.view(212000).flow_fresh,"duplicate freshness renewal");
    auto mutation=s;mutation.raw_x++;check(!rx.accept(mutation,212000,213000),"changed duplicate raw");
    mutation=s;mutation.stream[0]++;check(!rx.accept(mutation,212000,213000),"source change");
    mutation=s;mutation.range_sequence--;check(!rx.accept(mutation,212000,213000),"channel id regression");
    rx.disconnect();check(rx.view(213000).health=="disconnected"&&!rx.view(213000).flow_fresh,"disconnect cache");
    f::Decoder md(f::Protocol::MspV2,id);auto range=msp(true),flow=msp(false);
    md.feed(range.data(),range.size(),1000);md.feed(flow.data(),flow.size(),2000);
    auto ms=md.snapshot(2000);check(ms.raw_x==-123&&ms.raw_y==456&&!ms.has_sensor_time,"MSP motion/time");
    f::ReceiverState mx;check(mx.accept(ms,2000,2100),"MSP receiver");
    md.feed(range.data(),range.size(),250000);ms=md.snapshot(250000);
    check(mx.accept(ms,250000,250100),"MSP range update");
    v=mx.view(250200);check(v.range_fresh&&!v.flow_fresh,"range-only traffic refreshes flow");
    auto json=f::json(v);check(json.find("\"flow_raw\":null")!=std::string::npos,"stale raw leaked");
    md.feed(flow.data(),flow.size(),260000);ms=md.snapshot(260000);mx.accept(ms,260000,260100);
    v=mx.view(260200);check(v.flow_fresh&&f::json(v).find("\"velocity_candidate_sensor_mps\":null")!=std::string::npos,"MSP fabricated velocity");
    md.feed(flow.data(),flow.size(),500000);ms=md.snapshot(500000);mx.accept(ms,500000,500100);
    v=mx.view(500200);check(v.flow_fresh&&!v.range_fresh,"flow-only traffic refreshes range");
    flow.back()^=1;check(!md.feed(flow.data(),flow.size(),510000),"MSP CRC accepted");
    std::vector<uint8_t> junk(10000,0xaa);md.feed(junk.data(),junk.size(),520000);check(md.buffered()<73,"unbounded parser");
    f::SimQuery q;q.nonce=1;f::SimQuery parsed;
    check(f::decode_sim_query(&q,sizeof(q),parsed),"sim query");
    q.y=q.x;check(!f::decode_sim_query(&q,sizeof(q),parsed),"nonorthogonal sim mount");
    q={};q.nonce=1;q.type=6;check(!f::decode_sim_query(&q,sizeof(q),parsed),"sonar query misclassified");
    std::cout<<"optical-flow decoder/protocol checks: "<<checks<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
