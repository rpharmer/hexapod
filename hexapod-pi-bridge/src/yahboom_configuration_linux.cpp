// Explicit, one-shot bench operation. Never called by the receive-only service.
#include "yahboom_rate_audit.hpp"
#include "yahboom_configuration_audit.hpp"
#include "sensor_capture.hpp"
#include <openssl/rand.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <termios.h>
#include <poll.h>
#include <unistd.h>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>

namespace a=hexapod_bridge::body_imu::rate_audit;
namespace c=hexapod_bridge::capture;
namespace config=hexapod_bridge::body_imu::configuration;
namespace {
volatile std::sig_atomic_t stopping=0;
void stop(int){stopping=1;}
uint64_t now(){return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
struct Fd {int fd{-1};~Fd(){if(fd>=0)close(fd);} };
struct Serial:Fd {bool exclusive=false;~Serial(){if(exclusive)ioctl(fd,TIOCNXCL);} };
class Report:public Fd {
public:
    explicit Report(const std::string& path) {
        fd=open(path.c_str(),O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW|O_CLOEXEC,0600);
        if(fd<0)throw std::runtime_error("report must be a new file, never a symlink/overwrite");
    }
    void line(const std::string& text) {
        const std::string bytes=text+'\n';size_t offset=0;
        while(offset<bytes.size()) {
            const auto n=write(fd,bytes.data()+offset,bytes.size()-offset);
            if(n<0&&errno==EINTR)continue;
            if(n<=0)throw std::runtime_error("audit report write failed");
            offset+=size_t(n);
        }
        if(fsync(fd))throw std::runtime_error("audit report sync failed");
    }
};
int integer(const std::string& value) {
    if(value.empty()||value.find_first_not_of("0123456789")!=std::string::npos)
        throw std::invalid_argument("settings must be unsigned decimal integers");
    return std::stoi(value);
}
// A CH340 bridge is not a unique IMU identity. In addition to this hardware
// restriction, require a healthy required-channel baseline before any write.
dev_t checkDevice(const std::string& device,bool test) {
    const std::filesystem::path path(device);
    struct stat identity{};
    if(stat(device.c_str(),&identity)||!S_ISCHR(identity.st_mode))throw std::invalid_argument("device is not an existing character device");
    if(test) {
        if(path.parent_path()!="/dev/pts"||path.filename().string().find_first_not_of("0123456789")!=std::string::npos)
            throw std::invalid_argument("test device must be a direct numeric /dev/pts path");
        return identity.st_rdev;
    }
    if(path.parent_path()!="/dev/serial/by-id")throw std::invalid_argument("explicit IMU by-id path required");
    const auto resolved=std::filesystem::canonical(path);
    if(resolved.parent_path()!="/dev"||resolved.filename().string().rfind("ttyUSB",0)!=0)
        throw std::invalid_argument("configuration tool only supports the reviewed CH340 USB IMU");
    auto node=std::filesystem::canonical(std::filesystem::path("/sys/class/tty")/resolved.filename()/"device");
    while(node!=node.root_path()) {
        std::ifstream vendor(node/"idVendor"),product(node/"idProduct");std::string vid,pid;
        if(vendor>>vid&&product>>pid) {
            if(vid!="1a86"||pid!="7523")throw std::invalid_argument("not the reviewed CH340 VID/PID");
            return identity.st_rdev;
        }
        node=node.parent_path();
    }
    throw std::invalid_argument("USB identity unavailable");
}
}
int config::run(int argc,char** argv,bool rateOnly) {
    std::signal(SIGPIPE,SIG_IGN);std::signal(SIGINT,stop);std::signal(SIGTERM,stop);
    std::unique_ptr<Report> report;std::unique_ptr<c::Writer> capture;
    uint64_t origin=0;size_t sent=0;bool changesSetting=false;
    try {
        int requested=rateOnly?100:0,before=5000,settle=2000,after=10000,selections=0;
        auto operation=Operation::ReportRate;
        bool execute=false,confirmed=false,test=false,moduleConfirmed=false,headingReviewed=false,capabilitiesOnly=false,queryReviewed=false;
        std::string device,capturePath,reportPath;
        std::vector<std::string> seen;
        for(int index=1;index<argc;++index) {
            const std::string option=argv[index];
            if(std::find(seen.begin(),seen.end(),option)!=seen.end())throw std::invalid_argument("duplicate option");
            seen.push_back(option);
            auto value=[&](){if(index+1>=argc)throw std::invalid_argument("missing option value");return std::string(argv[++index]);};
            if(option=="--execute")execute=true;
            else if(option==(rateOnly?"--confirm-rate-change":"--confirm-setting-change"))confirmed=true;
            else if(!rateOnly&&option=="--confirm-9-or-10-axis")moduleConfirmed=true;
            else if(!rateOnly&&option=="--confirm-heading-impact")headingReviewed=true;
            else if(!rateOnly&&option=="--capabilities")capabilitiesOnly=true;
            else if(!rateOnly&&option=="--confirm-imu-reviewed")queryReviewed=true;
            else if(!rateOnly&&option=="--query-firmware") {requested=0;operation=Operation::FirmwareQuery;++selections;}
            else if(option=="--test-pty")test=true;
            else if(option=="--report-rate-hz") {requested=integer(value());operation=Operation::ReportRate;++selections;}
            else if(!rateOnly&&option=="--algorithm") {requested=integer(value());operation=Operation::Algorithm;++selections;}
            else if(option=="--baseline-ms")before=integer(value());
            else if(option=="--settle-ms")settle=integer(value());
            else if(option=="--after-ms")after=integer(value());
            else if(option=="--serial-device")device=value();
            else if(option=="--capture-file")capturePath=value();
            else if(option=="--report-file")reportPath=value();
            else throw std::invalid_argument("unknown configuration-tool option");
        }
        if(!rateOnly&&(capabilitiesOnly||selections==0)) {
            if(execute||(!seen.empty()&&!(capabilitiesOnly&&seen.size()==1)))
                throw std::invalid_argument("select exactly one operation; capabilities cannot be combined with execution/settings");
            std::cout<<capabilities()<<'\n';return 0;
        }
        if(selections>1)throw std::invalid_argument("select exactly one operation per trial");
        if((operation==Operation::FirmwareQuery&&confirmed)||(operation!=Operation::FirmwareQuery&&queryReviewed))
            throw std::invalid_argument("firmware query uses confirm-imu-reviewed, not setting-change consent");
        if(operation!=Operation::Algorithm&&(moduleConfirmed||headingReviewed))throw std::invalid_argument("algorithm assertions only apply to algorithm changes");
        const auto command=config::command(operation,requested);changesSetting=config::changesSetting(operation);
        const size_t requiredChannels=rateOnly?4:3; // Barometer is optional on 9-axis modules.
        if(before<100||before>60000||after<100||after>60000||settle<0||settle>10000)
            throw std::invalid_argument("bounded windows: baseline/after 100..60000 ms, settle 0..10000 ms");
        if(!test&&(before<2000||after<2000))throw std::invalid_argument("hardware windows must be at least 2000 ms");
        const std::string identity=rateOnly?
            "{\"schema_version\":1,\"format\":\"hexapod_yahboom_rate_trial\",\"requested_hz\":"+std::to_string(requested):
            "{\"schema_version\":1,\"format\":\"hexapod_yahboom_configuration_trial\",\"operation\":\""+std::string(name(operation))+
            "\",\"requested_value\":"+std::to_string(requested)+",\"module_requirement\":\""+
            (operation==Operation::Algorithm?"9_or_10_axis_module":"reviewed_yahboom_CH340")+
            "\",\"module_requirement_confirmed\":"+(moduleConfirmed?"true":"false")+
            ",\"heading_impact_reviewed\":"+(headingReviewed?"true":"false")+
            ",\"reply_kind\":"+(operation==Operation::FirmwareQuery?"1":"null")+
            ",\"required_channels\":[4,22,38]";
        const std::string request=identity+
            ",\"command_hex\":\""+c::hex(command.data(),command.size())+"\",\"baseline_ms\":"+std::to_string(before)+
            ",\"settle_ms\":"+std::to_string(settle)+",\"after_ms\":"+std::to_string(after)+
            ",\"simulated\":"+(test?"true":"false")+
            ",\"time_basis\":\"host_chunk_receipt_not_acquisition\",\"acknowledgement_available\":false,\"readback_available\":false,\"qualified_for_control\":false";
        if(!execute) {
            std::cout<<request<<",\"status\":\"dry_run\",\"hardware_opened\":false,\"transmits\":false}\n";return 0;
        }
        if(!(operation==Operation::FirmwareQuery?queryReviewed:confirmed)||device.empty()||capturePath.empty()||reportPath.empty()||selections!=1)
            throw std::invalid_argument("execute requires explicit operation/confirmation, serial-device and new capture/report files");
        if(operation==Operation::Algorithm&&(!moduleConfirmed||!headingReviewed))
            throw std::invalid_argument("algorithm changes require confirmed 9/10-axis module and heading-impact review");
        const auto expectedDevice=checkDevice(device,test);
        // Reserve both evidence outputs before touching the device. Any failure
        // here cannot result in a command without a corresponding audit file.
        report=std::make_unique<Report>(reportPath);
        report->line(request+",\"record\":\"request\",\"status\":\"not_transmitted\"}");
        origin=now();std::array<uint8_t,16> stream{};
        if(RAND_bytes(stream.data(),stream.size())!=1)throw std::runtime_error("stream identity unavailable");
        capture=std::make_unique<c::Writer>(capturePath,"yahboom","yahboom",stream,test,origin);
        Serial serial;serial.fd=open(device.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
        struct stat info{};
        if(serial.fd<0||fstat(serial.fd,&info)||!S_ISCHR(info.st_mode)||info.st_rdev!=expectedDevice||flock(serial.fd,LOCK_EX|LOCK_NB))
            throw std::runtime_error("IMU missing, not a character device, or already locked");
        if(ioctl(serial.fd,TIOCEXCL))throw std::runtime_error("IMU exclusive ownership failed");
        serial.exclusive=true;
        termios tty{};if(tcgetattr(serial.fd,&tty))throw std::runtime_error("not an IMU TTY");
        cfmakeraw(&tty);cfsetispeed(&tty,B115200);cfsetospeed(&tty,B115200);
        tty.c_cflag=(tty.c_cflag&~(CRTSCTS|HUPCL|PARENB|CSTOPB|CSIZE))|CLOCAL|CREAD|CS8;
        tty.c_cc[VMIN]=0;tty.c_cc[VTIME]=0;
        if(tcsetattr(serial.fd,TCSANOW,&tty))throw std::runtime_error("cannot configure IMU serial");
        int modem=TIOCM_DTR|TIOCM_RTS;
        if(ioctl(serial.fd,TIOCMBIC,&modem)&&!(test&&errno==ENOTTY))throw std::runtime_error("cannot clear IMU modem controls");
        if(tcflush(serial.fd,TCIFLUSH))throw std::runtime_error("cannot clear pre-trial receive backlog");
        auto collect=[&](int ms) {
            const auto start=now()-origin,end=start+uint64_t(ms)*1000;
            a::Window window(start,end);
            while(true) {
                if(stopping)throw std::runtime_error("interrupted");
                const auto clock=now()-origin;
                if(clock>=end)break;
                const auto remaining=end-clock;
                pollfd p{serial.fd,POLLIN,0};const auto rc=poll(&p,1,int(std::min<uint64_t>(20,(remaining+999)/1000)));
                if(rc<0) {if(errno==EINTR)continue;throw std::runtime_error("IMU poll failed");}
                if(p.revents&(POLLERR|POLLHUP|POLLNVAL))throw std::runtime_error("IMU disconnected");
                if(!(p.revents&POLLIN))continue;
                std::array<uint8_t,4096> bytes{};const auto n=read(serial.fd,bytes.data(),bytes.size());
                if(n<0) {if(errno==EAGAIN||errno==EINTR)continue;throw std::runtime_error("IMU read failed");}
                if(!n)throw std::runtime_error("IMU EOF");
                const auto receipt=now()-origin;capture->append(bytes.data(),size_t(n),receipt);
                // A boundary-crossing chunk is kept raw but not attributed to
                // the preceding statistics window. No byte is flushed here.
                if(receipt<=end)window.feed(bytes.data(),size_t(n),receipt);
            }
            return window;
        };
        const auto baseline=collect(before);
        report->line("{\"record\":\"baseline\",\"statistics\":"+baseline.json(requiredChannels)+"}");
        if(!baseline.ready(requiredChannels))throw std::runtime_error("healthy required-channel Yahboom baseline required; nothing transmitted");
        if(stopping)throw std::runtime_error("interrupted before command");
        report->line("{\"record\":\"command_intent\",\"elapsed_us\":"+std::to_string(now()-origin)+"}");
        const auto deadline=now()+1000000;
        while(sent<command.size()) {
            if(stopping||now()>=deadline)throw std::runtime_error("command interrupted/timeout; no retry or automatic restore");
            const auto n=write(serial.fd,command.data()+sent,command.size()-sent);
            if(n<0&&(errno==EAGAIN||errno==EINTR)) {
                pollfd p{serial.fd,POLLOUT,0};poll(&p,1,10);continue;
            }
            if(n<=0)throw std::runtime_error("command write failed; no retry or automatic restore");
            sent+=size_t(n);
        }
        const auto transmittedAt=now()-origin;
        const std::string sentStatus=changesSetting?"requested_unconfirmed":"query_sent";
        report->line("{\"record\":\"command_transmitted\",\"elapsed_us\":"+std::to_string(transmittedAt)+
            ",\"bytes_written\":"+std::to_string(sent)+",\"status\":\""+sentStatus+"\"}");
        if(settle) {
            const auto transition=collect(settle);
            report->line("{\"record\":\"transition\",\"statistics\":"+transition.json(requiredChannels)+"}");
        }
        const auto post=collect(after);
        report->line("{\"record\":\"after\",\"statistics\":"+post.json(requiredChannels)+"}");
        capture->finish("complete",now()-origin);capture.reset();
        const auto raw=c::read(capturePath);
        const auto replies=operation==Operation::FirmwareQuery?firmwareReplies(raw,transmittedAt):FirmwareReplies{};
        if(operation==Operation::FirmwareQuery)report->line(replies.json());
        const std::string status=changesSetting?"requested_unconfirmed":replies.status();
        const std::string final="{\"record\":\"end\",\"status\":\""+status+"\",\"capture_sha256\":\""+raw.checksum+
            "\",\"source_stream\":\""+c::hex(stream.data(),stream.size())+"\",\"clock_domain\":\""+raw.clock_domain+
            "\",\"start_monotonic_us\":"+std::to_string(origin)+",\"bytes_written\":"+std::to_string(sent)+
            ",\"after_stream_healthy\":"+(post.ready(requiredChannels)?"true":"false")+
            (rateOnly?"":",\"operation_effect_confirmed\":false,\"active_algorithm_known\":false")+
            ",\"persistence_verified\":false,\"timing_qualified\":false,\"qualified_for_control\":false}";
        report->line(final);std::cout<<final<<'\n';
        return post.ready(requiredChannels)&&(changesSetting||(replies.count&&!replies.conflicting))?0:2;
    } catch(const std::exception& error) {
        if(capture) {try {capture->finish(stopping?"interrupted":"source_fault",now()-origin);}catch(...){}capture.reset();}
        if(report) {try {report->line("{\"record\":\"end\",\"status\":\"trial_failed\",\"bytes_written\":"+std::to_string(sent)+
            ",\"setting_may_have_changed\":"+(sent&&changesSetting?"true":"false")+",\"qualified_for_control\":false}");}catch(...) {}}
        std::cerr<<error.what()<<'\n';return 1;
    }
}
