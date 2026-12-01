#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>
#include <openssl/evp.h>
namespace hexapod_bridge::capture {
inline constexpr size_t kMaxFileBytes=32*1024*1024,kMaxChunkBytes=4096,kMaxRecords=100000,kMaxLineBytes=9000;
struct Chunk { uint64_t elapsed_us{};std::vector<uint8_t> bytes; };
struct Recording {
    std::string sensor,protocol,status,checksum;
    std::string clock_domain;uint64_t start_monotonic_us{};
    std::array<uint8_t,16> stream{};
    bool captured_recorded{false};uint64_t elapsed_us{},byte_count{};
    std::vector<Chunk> chunks;
};
// Exclusive owner-only file, original bytes and host receipt offsets only.
// SHA256 detects corruption, not authentication or physical qualification.
class Writer {
public:
    Writer(const std::string& path,const std::string& sensor,const std::string& protocol,
           const std::array<uint8_t,16>& stream,bool recorded,uint64_t start_monotonic_us);
    ~Writer();
    Writer(const Writer&)=delete;Writer& operator=(const Writer&)=delete;
    void append(const uint8_t*,size_t,uint64_t elapsed_us);
    void finish(const std::string& status,uint64_t elapsed_us);
private:
    void line(const std::string&,bool hashed);
    int fd_{-1};EVP_MD_CTX* digest_{};
    size_t file_bytes_{},records_{};uint64_t bytes_{},last_time_{};bool finished_{false},failed_write_{false};
};
Recording read(const std::string& path,bool allow_failed=false);
std::string hex(const uint8_t*,size_t);
}
