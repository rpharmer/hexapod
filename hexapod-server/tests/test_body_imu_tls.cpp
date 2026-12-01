#include "body_imu_observer.hpp"
#include "body_imu_tls_service.hpp"
#include "tcp_packet_endpoint.hpp"
#include <chrono>
#include <thread>
#include <iostream>
#include <stdexcept>
namespace i=hexapod_bridge::body_imu;
uint64_t mono(){return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
void check(bool value,const char* why){if(!value)throw std::runtime_error(why);}
i::Wire wire(size_t channel){
    i::Wire w{};w[0]=0x7e;w[1]=0x23;w[2]=uint8_t(i::kLengths[channel]);w[3]=i::kKinds[channel];
    if(channel==0)w[9]=8;
    else{const float value=channel==1?1:0;uint32_t bits;std::memcpy(&bits,&value,4);for(size_t b=0;b<4;++b)w[4+b]=uint8_t(bits>>(8*b));}
    for(size_t b=0;b<i::kLengths[channel]-1;++b)w[i::kLengths[channel]-1]=uint8_t(w[i::kLengths[channel]-1]+w[b]);
    return w;
}
int main(int argc,char** argv){try{
    check(argc==5||argc==6,"arguments");i::Settings settings;settings.host="127.0.0.1";settings.ca=argv[1];settings.cert=argv[1];settings.key=argv[2];settings.port=uint16_t(std::stoi(argv[4]));
    i::Snapshot initial;initial.stream[0]=1;i::TlsService service(settings,initial);
    i::Snapshot sample=initial;sample.status=i::Status::Receiving;sample.sequence=4;
    for(size_t c=0;c<4;++c){sample.channel_sequence[c]=c+1;sample.wire[c]=wire(c);}
    const auto started=mono();service.update(sample,started);
    if(argc==6){
        std::cout<<"synthetic body IMU ready"<<std::endl;
        for(int n=0;n<100;++n){std::this_thread::sleep_for(std::chrono::milliseconds(20));
            sample.sequence+=4;for(size_t c=0;c<4;++c)sample.channel_sequence[c]=sample.sequence-3+c;
            service.update(sample,mono());}
        sample.status=i::Status::SourceFault;++sample.sequence;service.update(sample,mono());
        std::this_thread::sleep_for(std::chrono::milliseconds(300));service.stop();return 0;
    }
    check(!TcpPacketEndpoint::connect_authenticated(settings.host,settings.port,500,argv[3],settings.cert,settings.key),"wrong CA accepted");
    BodyImuObserver observer(settings);i::View view;
    const auto until=mono()+1000000;
    while(mono()<until){view=observer.snapshot();if(view.fresh[0])break;std::this_thread::sleep_for(std::chrono::milliseconds(2));}
    check(view.peer_authenticated&&view.fresh[0]&&view.fresh[1],"authenticated reader never received channels");
    std::this_thread::sleep_for(std::chrono::milliseconds(250));view=observer.snapshot();
    check(!view.fresh[0]&&view.age_upper_us[0]&&*view.age_upper_us[0]>200000,"repeated stream revived stale gyro");
    sample.channel_age_us.fill(mono()-started);sample.channel_age_us[3]=0;
    sample.channel_sequence[3]=++sample.sequence;service.update(sample,mono());
    const auto baro_until=mono()+500000;
    while(mono()<baro_until){view=observer.snapshot();if(view.fresh[3])break;std::this_thread::sleep_for(std::chrono::milliseconds(2));}
    check(view.fresh[3]&&!view.fresh[0],"barometer refreshed independent gyro channel");
    service.stop();const auto stop_until=mono()+1000000;
    while(mono()<stop_until){view=observer.snapshot();if(view.health=="disconnected")break;std::this_thread::sleep_for(std::chrono::milliseconds(2));}
    check(view.health=="disconnected"&&!view.fresh[0]&&!view.peer_authenticated,"disconnect retained authority");
    std::cout<<"body IMU mutual-TLS / independent expiry / duplicate / disconnect checks passed\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
