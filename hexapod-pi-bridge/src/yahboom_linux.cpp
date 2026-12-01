#include "yahboom_observation.hpp"
#include "body_imu_tls_service.hpp"
#include "sensor_capture.hpp"
#include <openssl/rand.h>
#include <sys/file.h>
#include <fcntl.h>
#include <termios.h>
#include <poll.h>
#include <unistd.h>
#include <csignal>
#include <chrono>
#include <iostream>
namespace i=hexapod_bridge::body_imu;
namespace {
volatile std::sig_atomic_t stopping=0;
void interrupted(int){stopping=1;}
uint64_t mono(){return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
struct Fd{int value{-1};~Fd(){if(value>=0)close(value);}};
}
int main(int argc,char** argv){
    std::signal(SIGPIPE,SIG_IGN);std::signal(SIGINT,interrupted);std::signal(SIGTERM,interrupted);
    try{
        i::Settings settings;std::string device,capture_file;bool serve=false,capture=false,reviewed=false,test=false,continuous=false;int duration=30;
        for(int index=1;index<argc;++index){
            const std::string option=argv[index];
            auto value=[&](){if(index+1>=argc)throw std::invalid_argument("missing argument");return std::string(argv[++index]);};
            if(option=="--serve")serve=true;
            else if(option=="--capture")capture=true;
            else if(option=="--capture-file")capture_file=value();
            else if(option=="--confirm-imu-reviewed")reviewed=true;
            else if(option=="--test-pty")test=true;
            else if(option=="--continuous")continuous=true;
            else if(option=="--serial-device")device=value();
            else if(option=="--listen")settings.host=value();
            else if(option=="--ca-file")settings.ca=value();
            else if(option=="--server-cert")settings.cert=value();
            else if(option=="--server-key")settings.key=value();
            else if(option=="--duration-s"||option=="--port"){
                const auto text=value();size_t used=0;int number=std::stoi(text,&used);
                if(used!=text.size()||number<1||number>(option=="--port"?65535:600))throw std::invalid_argument("invalid IMU numeric setting");
                if(option=="--port")settings.port=uint16_t(number);else duration=number;
            }else throw std::invalid_argument("unknown IMU reader option");
        }
        if(serve&&capture)throw std::invalid_argument("choose serve or capture-only mode");
        if((capture&&capture_file.empty())||(!capture_file.empty()&&(!serve&&!capture))||(!capture_file.empty()&&continuous))
            throw std::invalid_argument("capture file requires explicit bounded capture or serve mode");
        if(!serve&&!capture){std::cout<<"{\"hardware_opened\":false,\"network_started\":false,\"qualified_for_control\":false}\n";return 0;}
        if(!reviewed||device.empty()||(serve&&(settings.host.empty()||settings.ca.empty()||settings.cert.empty()||settings.key.empty())))
            throw std::invalid_argument("capture/serve requires reviewed IMU/device; serve additionally requires listen and complete TLS credentials");
        if(test&&(continuous||device.rfind("/dev/pts/",0)!=0))throw std::invalid_argument("test PTY must be bounded under /dev/pts");
        if(!test&&device.rfind("/dev/serial/by-id/",0)!=0)throw std::invalid_argument("IMU requires an explicit /dev/serial/by-id path");
        std::array<uint8_t,16> stream{};if(RAND_bytes(stream.data(),stream.size())!=1)throw std::runtime_error("IMU identity unavailable");
        i::Decoder decoder(stream,test);
        std::unique_ptr<i::TlsService> service;
        if(serve)service=std::make_unique<i::TlsService>(settings,decoder.snapshot(0)); // Credentials before serial access.
        std::unique_ptr<hexapod_bridge::capture::Writer> recording;
        const auto start=mono();
        if(!capture_file.empty())recording=std::make_unique<hexapod_bridge::capture::Writer>(capture_file,"yahboom","yahboom",stream,test,start);
        Fd serial;serial.value=open(device.c_str(),O_RDONLY|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
        if(serial.value<0||flock(serial.value,LOCK_EX|LOCK_NB))throw std::runtime_error("IMU serial missing or already locked");
        termios tty{};if(tcgetattr(serial.value,&tty))throw std::runtime_error("not an IMU TTY");
        cfmakeraw(&tty);cfsetispeed(&tty,B115200);cfsetospeed(&tty,B115200);tty.c_cflag|=CLOCAL|CREAD;tty.c_cflag&=~(CRTSCTS|HUPCL);
        if(tcsetattr(serial.value,TCSANOW,&tty)||tcflush(serial.value,TCIFLUSH))throw std::runtime_error("cannot configure receive-only IMU TTY");
        std::array<uint8_t,4096> bytes{};
        while(!stopping&&(continuous||mono()-start<uint64_t(duration)*1000000)){
            pollfd p{serial.value,POLLIN,0};const auto rc=poll(&p,1,20);
            if(rc<0){if(errno==EINTR)continue;throw std::runtime_error("IMU poll failed");}
            if(p.revents&(POLLERR|POLLHUP|POLLNVAL))throw std::runtime_error("IMU disconnected");
            if(!(p.revents&POLLIN))continue;
            const auto n=read(serial.value,bytes.data(),bytes.size());
            if(n<0){if(errno==EAGAIN||errno==EINTR)continue;throw std::runtime_error("IMU read failed");}
            if(!n)throw std::runtime_error("IMU EOF");
            const auto now=mono();if(recording)recording->append(bytes.data(),size_t(n),now-start);
            if(decoder.feed(bytes.data(),size_t(n),now)&&service)service->update(decoder.snapshot(now),now);
        }
        if(recording)recording->finish(stopping?"interrupted":"complete",mono()-start);
        if(service){auto final=decoder.snapshot(mono());++final.sequence;final.status=i::Status::Stopped;service->update(final,mono());service->stop();}
        std::cout<<"{\"status\":\"stopped\",\"bad_frames\":"<<decoder.bad_frames<<",\"qualified_for_control\":false}\n";return 0;
    }catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}
