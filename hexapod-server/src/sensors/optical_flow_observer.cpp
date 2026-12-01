#include "optical_flow_observer.hpp"
#include "optical_flow_sim_protocol.hpp"
#include "tcp_packet_endpoint.hpp"
#include <arpa/inet.h>
#include <sys/socket.h>
#include <poll.h>
#include <unistd.h>
#include <chrono>
#include <deque>
namespace {
uint64_t mono(){return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
}
namespace f=hexapod_bridge::flow;
OpticalFlowObserver::OpticalFlowObserver(f::Settings s):settings_(std::move(s)),worker_([this]{run();}){}
OpticalFlowObserver::~OpticalFlowObserver(){stopping_=true;if(worker_.joinable())worker_.join();}
f::View OpticalFlowObserver::snapshot()const{
    std::lock_guard<std::mutex> lock(mutex_);auto v=state_.view(mono());v.simulated=settings_.physics_sim;v.mount=settings_.mount;return v;
}
void OpticalFlowObserver::runSimulation(){
    const int fd=socket(AF_INET,SOCK_DGRAM|SOCK_CLOEXEC,0);bool error=false;
    if(fd>=0){
        sockaddr_in peer{};peer.sin_family=AF_INET;peer.sin_port=htons(settings_.port);peer.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
        if(connect(fd,reinterpret_cast<sockaddr*>(&peer),sizeof(peer))==0){
            for(uint64_t nonce=1;!stopping_;++nonce){
                f::SimQuery query;query.nonce=nonce;
                for(size_t i=0;i<3;++i){query.position_m[i]=float(settings_.mount.position_m[i]);query.x[i]=float(settings_.mount.x[i]);query.y[i]=float(settings_.mount.y[i]);}
                const auto sent=mono();
                if(send(fd,&query,sizeof(query),0)!=sizeof(query))break;
                bool received=false;
                while(!stopping_&&mono()-sent<f::kMaxReplyUs){
                    pollfd p{fd,POLLIN,0};if(poll(&p,1,10)<0||p.revents&(POLLERR|POLLHUP|POLLNVAL))break;
                    if(!(p.revents&POLLIN))continue;
                    std::array<uint8_t,sizeof(f::SimReply)+1> bytes{};
                    const auto n=recv(fd,bytes.data(),bytes.size(),0);f::Snapshot s;
                    if(n<0||!f::decode_sim_reply(bytes.data(),size_t(n),nonce,s)||s.protocol!=f::Protocol::IdealSim){error=true;break;}
                    std::lock_guard<std::mutex> lock(mutex_);
                    if(!state_.accept(s,sent,mono(),false)){error=true;break;}received=true;break;
                }
                if(!received||error)break;
                const auto next=mono()+20000;
                while(!stopping_&&mono()<next)std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        }
        close(fd);
    }
    std::lock_guard<std::mutex> lock(mutex_);state_.disconnect(error);
}
void OpticalFlowObserver::run(){
    if(settings_.physics_sim){runSimulation();return;}
    bool error=false;
    try{
        auto peer=TcpPacketEndpoint::connect_authenticated(settings_.host,settings_.port,2000,settings_.ca,settings_.cert,settings_.key);
        if(peer){
            peer->set_raw_tls_timeout_ms(1000);
            std::deque<std::pair<uint64_t,uint64_t>> fences;std::vector<uint8_t> buffered;
            uint64_t nonce=0,last_fence=0,next_fence=0,last_reply=mono();
            while(!stopping_){
                if(mono()>=next_fence){
                    const auto sent=mono();if(!peer->send_raw_tls(f::subscribe(++nonce)))break;
                    fences.emplace_back(nonce,sent);if(fences.size()>32)fences.pop_front();next_fence=mono()+100000;
                }
                auto chunk=peer->recv_raw_tls(10);if(!chunk)break;
                buffered.insert(buffered.end(),chunk->begin(),chunk->end());
                while(buffered.size()>=f::kResponseBytes){
                    std::vector<uint8_t> bytes(buffered.begin(),buffered.begin()+f::kResponseBytes);
                    buffered.erase(buffered.begin(),buffered.begin()+f::kResponseBytes);
                    f::Snapshot s;uint64_t fence=0;
                    if(!f::decode_stream_response(bytes,fence,s)||fence<last_fence||s.protocol==f::Protocol::IdealSim){error=true;break;}
                    const auto now=mono();
                    const auto found=std::find_if(fences.begin(),fences.end(),[&](const auto& p){return p.first==fence;});
                    if(found==fences.end()||now-found->second>f::kMaxStreamFenceUs){
                        if(fence<=nonce&&(found!=fences.end()||fence<fences.front().first)){last_reply=now;continue;}
                        error=true;break;
                    }
                    {std::lock_guard<std::mutex> lock(mutex_);if(!state_.accept(s,found->second,now)){error=true;break;}}
                    last_reply=now;last_fence=fence;
                }
                if(error||mono()-last_reply>=f::kMaxStreamFenceUs)break;
            }
        }
    }catch(...){error=true;}
    std::lock_guard<std::mutex> lock(mutex_);state_.disconnect(error);
}
