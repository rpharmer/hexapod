#include "optical_flow_tls_service.hpp"
#include "optical_flow_observer.hpp"
#include "tcp_packet_endpoint.hpp"
#include <chrono>
#include <thread>
#include <csignal>
#include <iostream>
namespace f=hexapod_bridge::flow;
uint64_t mono(){return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
void check(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
template<class F>void eventually(F f,const char* message){
    const auto end=mono()+1000000;while(mono()<end){if(f())return;std::this_thread::sleep_for(std::chrono::milliseconds(5));}
    throw std::runtime_error(message);
}
int main(int argc,char** argv){
    std::signal(SIGPIPE,SIG_IGN);if(argc!=5&&argc!=6)return 2;
    try{
        f::Settings cfg;cfg.host="127.0.0.1";cfg.ca=cfg.cert=argv[1];cfg.key=argv[2];cfg.port=uint16_t(std::stoi(argv[4]));
        f::Snapshot initial;initial.stream[0]=7;f::TlsService service(cfg,initial);
        auto s=initial;s.sequence=s.range_sequence=s.flow_sequence=1;s.status=f::Status::Receiving;
        s.distance_m=.174;s.raw_x=40;s.raw_y=-20;s.quality=80;
        if(argc==6){
            std::cout<<"synthetic flow ready\n"<<std::flush;const auto start=mono();auto last_flow=start;
            while(mono()-start<4500000){
                const auto now=mono(),age=now-start;++s.sequence;s.range_sequence=s.sequence;
                s.range_age_us=0;s.flow_age_us=now-last_flow;
                if(age<1500000||age>=3500000){s.flow_sequence=s.sequence;s.flow_age_us=0;last_flow=now;}
                s.status=age>=2500000&&age<3500000?f::Status::SourceFault:f::Status::Receiving;
                service.update(s,now);std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
            return 0;
        }
        check(!TcpPacketEndpoint::connect_authenticated(cfg.host,cfg.port,200,argv[3],cfg.cert,cfg.key),"wrong CA accepted");
        {
            auto peer=TcpPacketEndpoint::connect_authenticated(cfg.host,cfg.port,300,cfg.ca,cfg.cert,cfg.key);check(bool(peer),"TLS connection");
            auto b=f::query(1);b[4]=2;check(peer->send_raw_tls(b),"bad query send");const auto reply=peer->recv_raw_tls(250);
            check(!reply||reply->empty(),"unknown version response");
        }
        {
            auto peer=TcpPacketEndpoint::connect_authenticated(cfg.host,cfg.port,300,cfg.ca,cfg.cert,cfg.key);check(bool(peer),"nonce peer");
            check(peer->send_raw_tls(f::query(1)),"query send");auto reply=peer->recv_raw_tls(250);f::Snapshot waiting;
            check(reply&&f::decode_response(*reply,1,waiting)&&waiting.status==f::Status::Waiting,"waiting response");
            check(peer->send_raw_tls(f::query(1)),"repeat query");reply=peer->recv_raw_tls(250);check(!reply||reply->empty(),"replayed nonce accepted");
        }
        service.update(s,mono());
        OpticalFlowObserver reader(cfg);
        eventually([&]{return reader.snapshot().flow_fresh;},"no fresh authenticated flow");
        eventually([&]{return reader.snapshot().health=="stale";},"re-fenced source stayed fresh");
        check(f::json(reader.snapshot()).find("\"flow_raw\":null")!=std::string::npos,"stale values published");
        auto now=mono();++s.sequence;s.range_sequence=s.sequence;s.range_age_us=0;s.flow_age_us=500000;
        service.update(s,now);
        eventually([&]{auto v=reader.snapshot();return v.range_fresh&&!v.flow_fresh;},"range traffic renewed flow");
        ++s.sequence;s.flow_sequence=s.sequence;s.flow_age_us=0;s.range_age_us=0;service.update(s,mono());
        eventually([&]{return reader.snapshot().flow_fresh;},"new flow did not recover");
        ++s.sequence;s.status=f::Status::SourceFault;service.update(s,mono());
        eventually([&]{return reader.snapshot().health=="fault";},"fault not propagated");
        service.stop();eventually([&]{return reader.snapshot().health=="disconnected";},"disconnected cache usable");
        std::cout<<"flow mutual-TLS/freshness/nonce/fault/disconnect checks passed\n";return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
