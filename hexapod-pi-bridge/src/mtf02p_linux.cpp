#include "mtf02p_observation.hpp"
#include "optical_flow_tls_service.hpp"
#include "sensor_capture.hpp"
#include <openssl/rand.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <termios.h>
#include <poll.h>
#include <unistd.h>
#include <csignal>
#include <chrono>
#include <iostream>
namespace f=hexapod_bridge::flow;
namespace {
volatile std::sig_atomic_t stopping=0;
void interrupted(int){stopping=1;}
uint64_t mono(){return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
struct Fd{int value{-1};~Fd(){if(value>=0)close(value);}};
}
int main(int argc,char** argv){
    std::signal(SIGPIPE,SIG_IGN);std::signal(SIGINT,interrupted);std::signal(SIGTERM,interrupted);
    try{
        f::Settings settings;std::string device,protocol,capture_file;
        bool serve=false,capture=false,reviewed=false,continuous=false,test_pty=false;int duration=30;
        for(int i=1;i<argc;++i){
            const std::string a=argv[i];
            auto value=[&](){if(i+1>=argc)throw std::invalid_argument("missing argument");return std::string(argv[++i]);};
            if(a=="--serve")serve=true;
            else if(a=="--capture")capture=true;
            else if(a=="--capture-file")capture_file=value();
            else if(a=="--confirm-uart-reviewed")reviewed=true;
            else if(a=="--continuous")continuous=true;
            else if(a=="--test-pty")test_pty=true;
            else if(a=="--serial-device")device=value();
            else if(a=="--protocol")protocol=value();
            else if(a=="--listen")settings.host=value();
            else if(a=="--ca-file")settings.ca=value();
            else if(a=="--server-cert")settings.cert=value();
            else if(a=="--server-key")settings.key=value();
            else if(a=="--port"||a=="--duration-s"){
                const auto v=value();size_t used=0;int parsed=std::stoi(v,&used);
                if(used!=v.size()||parsed<1||parsed>(a=="--port"?65535:600))throw std::invalid_argument("invalid numeric option");
                if(a=="--port")settings.port=uint16_t(parsed);else duration=parsed;
            }else throw std::invalid_argument("unknown flow reader option");
        }
        if(serve&&capture)throw std::invalid_argument("choose serve or capture-only mode");
        if((capture&&capture_file.empty())||(!capture_file.empty()&&(!serve&&!capture))||(!capture_file.empty()&&continuous))
            throw std::invalid_argument("capture file requires explicit bounded capture or serve mode");
        if(!serve&&!capture){std::cout<<"{\"hardware_opened\":false,\"network_started\":false,\"qualified_for_control\":false}\n";return 0;}
        if(!reviewed||device.empty()||(protocol!="micolink"&&protocol!="msp-v2")||
           (serve&&(settings.host.empty()||settings.ca.empty()||settings.cert.empty()||settings.key.empty())))
            throw std::invalid_argument("capture/serve requires reviewed UART/device/protocol; serve additionally requires listen and complete TLS credentials");
        if(test_pty && (continuous||device.rfind("/dev/pts/",0)!=0))
            throw std::invalid_argument("test PTY must be bounded and under /dev/pts");
        if(!test_pty && device!="/dev/ttyAMA0"&&device.rfind("/dev/serial/by-id/",0)!=0)
            throw std::invalid_argument("use explicit /dev/ttyAMA0 or /dev/serial/by-id path; run UART preflight first");
        std::array<uint8_t,16> stream{};if(RAND_bytes(stream.data(),stream.size())!=1)throw std::runtime_error("cannot create flow identity");
        f::Decoder decoder(protocol=="micolink"?f::Protocol::Micolink:f::Protocol::MspV2,stream);
        // Validate credentials before touching UART. Listener never has actuator access.
        std::unique_ptr<f::TlsService> service;
        if(serve)service=std::make_unique<f::TlsService>(settings,decoder.snapshot(0));
        std::unique_ptr<hexapod_bridge::capture::Writer> recording;
        const auto start=mono();
        if(!capture_file.empty())recording=std::make_unique<hexapod_bridge::capture::Writer>(capture_file,"mtf02p",protocol,stream,test_pty,start);
        Fd serial;serial.value=open(device.c_str(),O_RDONLY|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
        if(serial.value<0||flock(serial.value,LOCK_EX|LOCK_NB))throw std::runtime_error("UART missing or already locked");
        termios tty{};if(tcgetattr(serial.value,&tty))throw std::runtime_error("not a UART");
        cfmakeraw(&tty);cfsetispeed(&tty,B115200);cfsetospeed(&tty,B115200);
        tty.c_cflag|=CLOCAL|CREAD;tty.c_cflag&=~(CRTSCTS|HUPCL);
        if(tcsetattr(serial.value,TCSANOW,&tty)||tcflush(serial.value,TCIFLUSH))throw std::runtime_error("cannot set receive-only UART");
        std::array<uint8_t,4096> bytes{};
        while(!stopping&&(continuous||mono()-start<uint64_t(duration)*1000000)){
            pollfd p{serial.value,POLLIN,0};const int rc=poll(&p,1,20);
            if(rc<0){if(errno==EINTR)continue;throw std::runtime_error("UART poll failed");}
            if(p.revents&(POLLERR|POLLHUP|POLLNVAL))throw std::runtime_error("UART disconnected");
            if(!(p.revents&POLLIN))continue;
            const auto n=read(serial.value,bytes.data(),bytes.size());
            if(n<0){if(errno==EAGAIN||errno==EINTR)continue;throw std::runtime_error("UART read failed");}
            if(!n)throw std::runtime_error("UART EOF");
            const auto now=mono();if(recording)recording->append(bytes.data(),size_t(n),now-start);
            if(decoder.feed(bytes.data(),size_t(n),now)&&service)service->update(decoder.snapshot(now),now);
        }
        if(recording)recording->finish(stopping?"interrupted":"complete",mono()-start);
        if(service){auto final=decoder.snapshot(mono());++final.sequence;final.status=f::Status::Stopped;service->update(final,mono());service->stop();}
        std::cout<<"{\"status\":\"stopped\",\"bad_frames\":"<<decoder.bad_frames<<",\"qualified_for_control\":false}\n";return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
