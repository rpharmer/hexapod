#include "body_imu_observer.hpp"
#include "tcp_packet_endpoint.hpp"
#include <chrono>
#include <deque>
namespace {uint64_t mono(){return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}}
namespace i=hexapod_bridge::body_imu;
BodyImuObserver::BodyImuObserver(i::Settings s):settings_(std::move(s)),worker_([this]{run();}){}
BodyImuObserver::~BodyImuObserver(){stopping_=true;if(worker_.joinable())worker_.join();}
i::View BodyImuObserver::snapshot()const{std::lock_guard<std::mutex> lock(mutex_);return state_.view(mono());}
void BodyImuObserver::run(){
    bool error=false;
    try{
        auto peer=TcpPacketEndpoint::connect_authenticated(settings_.host,settings_.port,2000,settings_.ca,settings_.cert,settings_.key);
        if(peer){
            peer->set_raw_tls_timeout_ms(1000);
            std::deque<std::pair<uint64_t,uint64_t>> fences;std::vector<uint8_t> buffered;
            uint64_t nonce=0,last_fence=0,next_fence=0,last_reply=mono();
            while(!stopping_){
                if(mono()>=next_fence){
                    const auto sent=mono();if(!peer->send_raw_tls(i::subscribe(++nonce)))break;
                    fences.emplace_back(nonce,sent);if(fences.size()>32)fences.pop_front();next_fence=mono()+10000;
                }
                auto chunk=peer->recv_raw_tls(5);if(!chunk)break;
                buffered.insert(buffered.end(),chunk->begin(),chunk->end());
                while(buffered.size()>=i::kResponseBytes){
                    std::vector<uint8_t> bytes(buffered.begin(),buffered.begin()+i::kResponseBytes);
                    buffered.erase(buffered.begin(),buffered.begin()+i::kResponseBytes);
                    i::Snapshot s;uint64_t fence=0;
                    if(!i::decode_stream_response(bytes,fence,s)||fence<last_fence){error=true;break;}
                    const auto now=mono();
                    const auto found=std::find_if(fences.begin(),fences.end(),[&](const auto& p){return p.first==fence;});
                    if(found==fences.end()||now-found->second>i::kMaxStreamFenceUs){
                        if(fence<=nonce&&(found!=fences.end()||(!fences.empty()&&fence<fences.front().first))){last_reply=now;continue;}
                        error=true;break;
                    }
                    {std::lock_guard<std::mutex> lock(mutex_);if(!state_.accept(s,found->second,now)){error=true;break;}}
                    last_reply=now;last_fence=fence;
                }
                if(error||mono()-last_reply>=i::kMaxStreamFenceUs)break;
            }
        }
    }catch(...){error=true;}
    std::lock_guard<std::mutex> lock(mutex_);state_.disconnect(error);
}
