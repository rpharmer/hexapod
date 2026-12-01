#include "sensor_capture.hpp"
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <algorithm>
#include <cerrno>
#include <memory>
#include <limits>
#include <fstream>
#include <regex>
#include <stdexcept>
namespace hexapod_bridge::capture {
namespace {
bool protocolValid(const std::string& sensor,const std::string& protocol){
    return (sensor=="yahboom"&&protocol=="yahboom")||(sensor=="mtf02p"&&(protocol=="micolink"||protocol=="msp-v2"));
}
bool statusValid(const std::string& status){return status=="complete"||status=="interrupted"||status=="source_fault";}
std::string checksum(EVP_MD_CTX* digest){
    std::array<uint8_t,EVP_MAX_MD_SIZE> bytes{};unsigned n=0;
    if(EVP_DigestFinal_ex(digest,bytes.data(),&n)!=1||n!=32)throw std::runtime_error("capture digest failed");
    return hex(bytes.data(),n);
}
std::vector<uint8_t> unhex(const std::string& text){
    if(text.size()%2)throw std::runtime_error("odd capture hex length");
    std::vector<uint8_t> bytes;
    auto digit=[](char c)->unsigned{return c<='9'?unsigned(c-'0'):unsigned(c-'a'+10);};
    for(size_t i=0;i<text.size();i+=2)bytes.push_back(uint8_t(digit(text[i])*16+digit(text[i+1])));
    return bytes;
}
uint64_t integer(const std::ssub_match& text){
    const auto s=text.str();if(s.size()>1&&s[0]=='0')throw std::runtime_error("noncanonical capture integer");
    size_t used=0;const auto n=std::stoull(s,&used);if(used!=s.size())throw std::runtime_error("capture integer invalid");return n;
}
struct Fd {int value{-1};~Fd(){if(value>=0)close(value);}};
std::string clockDomain(){
    std::ifstream boot("/proc/sys/kernel/random/boot_id");std::string identity;std::getline(boot,identity);
    std::array<char,128> ns{};const auto n=readlink("/proc/self/ns/time",ns.data(),ns.size());
    if(!std::regex_match(identity,std::regex("[0-9a-f-]{36}"))||n<=0||size_t(n)>=ns.size())
        throw std::runtime_error("capture clock domain unavailable");
    identity.append(ns.data(),size_t(n));std::array<uint8_t,EVP_MAX_MD_SIZE> digest{};unsigned length=0;
    if(EVP_Digest(identity.data(),identity.size(),digest.data(),&length,EVP_sha256(),nullptr)!=1||length!=32)
        throw std::runtime_error("capture clock-domain digest failed");
    return hex(digest.data(),16);
}
}
std::string hex(const uint8_t* bytes,size_t count){
    constexpr char digits[]="0123456789abcdef";std::string out;out.reserve(count*2);
    for(size_t i=0;i<count;++i){out+=digits[bytes[i]>>4];out+=digits[bytes[i]&15];}return out;
}
Writer::Writer(const std::string& path,const std::string& sensor,const std::string& protocol,
               const std::array<uint8_t,16>& stream,bool recorded,uint64_t start){
    if(!start||!protocolValid(sensor,protocol)||std::all_of(stream.begin(),stream.end(),[](uint8_t x){return !x;}))
        throw std::invalid_argument("invalid capture sensor/identity");
    const auto domain=clockDomain();
    fd_=open(path.c_str(),O_WRONLY|O_CREAT|O_EXCL|O_CLOEXEC|O_NOFOLLOW,0600);
    if(fd_<0)throw std::runtime_error("capture must be a new regular file; no overwrite or symlink");
    try{
        struct stat info{};if(fstat(fd_,&info)||!S_ISREG(info.st_mode)||info.st_uid!=geteuid()||fchmod(fd_,0600))
            throw std::runtime_error("capture file ownership/type invalid");
        digest_=EVP_MD_CTX_new();if(!digest_||EVP_DigestInit_ex(digest_,EVP_sha256(),nullptr)!=1)throw std::runtime_error("capture hash unavailable");
        line("{\"schema_version\":1,\"format\":\"hexapod_sensor_capture\",\"sensor\":\""+sensor+"\",\"protocol\":\""+protocol+
             "\",\"source_stream\":\""+hex(stream.data(),stream.size())+"\",\"clock_domain\":\""+domain+
             "\",\"start_monotonic_us\":"+std::to_string(start)+",\"recorded\":"+(recorded?"true":"false")+
             ",\"time_basis\":\"host_chunk_receipt_not_acquisition\",\"qualified_for_control\":false}",true);
    }catch(...){close(fd_);fd_=-1;EVP_MD_CTX_free(digest_);digest_=nullptr;throw;}
}
Writer::~Writer(){
    if(!finished_&&!failed_write_&&fd_>=0){try{finish("source_fault",last_time_);}catch(...){}}
    if(fd_>=0)close(fd_);
    EVP_MD_CTX_free(digest_);
}
void Writer::line(const std::string& text,bool hashed){
    const std::string bytes=text+'\n';size_t at=0;
    while(at<bytes.size()){
        const auto n=write(fd_,bytes.data()+at,bytes.size()-at);
        if(n<0&&errno==EINTR)continue;
        if(n<=0){failed_write_=true;throw std::runtime_error("capture write failed");}
        at+=size_t(n);
    }
    file_bytes_+=bytes.size();
    if(hashed&&EVP_DigestUpdate(digest_,bytes.data(),bytes.size())!=1)throw std::runtime_error("capture hash failed");
}
void Writer::append(const uint8_t* bytes,size_t count,uint64_t elapsed){
    if(finished_||!count||count>kMaxChunkBytes||elapsed<last_time_||elapsed>3600000000ULL)
        throw std::invalid_argument("capture chunk ordering/dimensions invalid");
    const auto text="{\"record\":\"chunk\",\"sequence\":"+std::to_string(records_+1)+",\"elapsed_us\":"+std::to_string(elapsed)+",\"hex\":\""+hex(bytes,count)+"\"}";
    if(records_>=kMaxRecords||file_bytes_+text.size()+1024>kMaxFileBytes)throw std::runtime_error("bounded capture limit reached");
    line(text,true);++records_;bytes_+=count;last_time_=elapsed;
}
void Writer::finish(const std::string& status,uint64_t elapsed){
    if(finished_||failed_write_||!statusValid(status)||elapsed<last_time_||elapsed>3600000000ULL)throw std::runtime_error("invalid capture end");
    finished_=true;const auto digest=checksum(digest_);
    line("{\"record\":\"end\",\"sequence\":"+std::to_string(records_+1)+",\"elapsed_us\":"+std::to_string(elapsed)+
         ",\"status\":\""+status+"\",\"sha256\":\""+digest+"\",\"byte_count\":"+std::to_string(bytes_)+
         ",\"chunk_count\":"+std::to_string(records_)+",\"qualified_for_control\":false}",false);
    if(fsync(fd_))throw std::runtime_error("capture sync failed");
}
Recording read(const std::string& path,bool allow_failed){
    Fd file{open(path.c_str(),O_RDONLY|O_CLOEXEC|O_NOFOLLOW)};struct stat info{};
    if(file.value<0||fstat(file.value,&info)||!S_ISREG(info.st_mode)||info.st_size<=0||uint64_t(info.st_size)>kMaxFileBytes)
        throw std::runtime_error("capture input must be a bounded regular file");
    std::string content;content.reserve(size_t(info.st_size));std::array<char,4096> buffer{};
    while(true){
        const auto n=::read(file.value,buffer.data(),buffer.size());if(n<0&&errno==EINTR)continue;
        if(n<0)throw std::runtime_error("capture read failed");
        if(!n)break;
        content.append(buffer.data(),size_t(n));if(content.size()>kMaxFileBytes)throw std::runtime_error("capture grew beyond bound");
    }
    const std::regex header(R"rx(\{"schema_version":1,"format":"hexapod_sensor_capture","sensor":"(yahboom|mtf02p)","protocol":"(yahboom|micolink|msp-v2)","source_stream":"([0-9a-f]{32})","clock_domain":"([0-9a-f]{32})","start_monotonic_us":([0-9]{1,20}),"recorded":(true|false),"time_basis":"host_chunk_receipt_not_acquisition","qualified_for_control":false\})rx");
    const std::regex chunk(R"rx(\{"record":"chunk","sequence":([0-9]{1,6}),"elapsed_us":([0-9]{1,10}),"hex":"([0-9a-f]{2,8192})"\})rx");
    const std::regex end(R"rx(\{"record":"end","sequence":([0-9]{1,6}),"elapsed_us":([0-9]{1,10}),"status":"(complete|interrupted|source_fault)","sha256":"([0-9a-f]{64})","byte_count":([0-9]{1,9}),"chunk_count":([0-9]{1,6}),"qualified_for_control":false\})rx");
    std::unique_ptr<EVP_MD_CTX,decltype(&EVP_MD_CTX_free)> digest(EVP_MD_CTX_new(),EVP_MD_CTX_free);
    if(!digest||EVP_DigestInit_ex(digest.get(),EVP_sha256(),nullptr)!=1)throw std::runtime_error("capture hash unavailable");
    Recording result;bool have_header=false,have_end=false;size_t offset=0;
    while(offset<content.size()){
        const auto newline=content.find('\n',offset);
        if(newline==std::string::npos||newline-offset>kMaxLineBytes||have_end)throw std::runtime_error("incomplete/oversize/trailing capture record");
        const std::string line=content.substr(offset,newline-offset);std::smatch match;
        if(!have_header){
            if(!std::regex_match(line,match,header))throw std::runtime_error("capture schema/header invalid");
            result.sensor=match[1];result.protocol=match[2];result.clock_domain=match[4];result.start_monotonic_us=integer(match[5]);result.captured_recorded=match[6]=="true";
            const auto identity=unhex(match[3]);std::copy(identity.begin(),identity.end(),result.stream.begin());
            if(!result.start_monotonic_us||result.clock_domain==std::string(32,'0')||!protocolValid(result.sensor,result.protocol)||std::all_of(result.stream.begin(),result.stream.end(),[](uint8_t x){return !x;}))throw std::runtime_error("capture sensor/identity mismatch");
            have_header=true;
        }else if(std::regex_match(line,match,chunk)){
            const auto sequence=integer(match[1]),time=integer(match[2]);
            if(sequence!=result.chunks.size()+1||result.chunks.size()>=kMaxRecords||time<result.elapsed_us||time>3600000000ULL)
                throw std::runtime_error("capture chunk ordering invalid");
            auto bytes=unhex(match[3]);result.byte_count+=bytes.size();result.elapsed_us=time;result.chunks.push_back({time,std::move(bytes)});
        }else if(std::regex_match(line,match,end)){
            if(integer(match[1])!=result.chunks.size()+1||integer(match[2])<result.elapsed_us||integer(match[2])>3600000000ULL||
               integer(match[5])!=result.byte_count||integer(match[6])!=result.chunks.size())throw std::runtime_error("capture end counts/time mismatch");
            result.elapsed_us=integer(match[2]);result.status=match[3];result.checksum=match[4];
            if(result.checksum!=checksum(digest.get()))throw std::runtime_error("capture checksum mismatch");
            if(!allow_failed&&result.status!="complete")throw std::runtime_error("capture did not complete; explicit allow-failed needed for diagnosis");
            have_end=true;
        }else throw std::runtime_error("noncanonical/duplicate/unknown capture fields");
        if(!have_end&&EVP_DigestUpdate(digest.get(),content.data()+offset,newline+1-offset)!=1)throw std::runtime_error("capture hash failed");
        offset=newline+1;
    }
    if(!have_end)throw std::runtime_error("capture end missing");
    if(result.start_monotonic_us>std::numeric_limits<uint64_t>::max()-result.elapsed_us)
        throw std::runtime_error("capture clock offset overflow");
    return result;
}
}
