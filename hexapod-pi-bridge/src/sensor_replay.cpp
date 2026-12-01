#include "sensor_capture.hpp"
#include "yahboom_observation.hpp"
#include "mtf02p_observation.hpp"
#include <iostream>
#include <iomanip>
#include <stdexcept>
int main(int argc,char** argv){try{
    if(argc<2||argc>3||(argc==3&&std::string(argv[2])!="--allow-failed"))throw std::invalid_argument("usage: hexapod-sensor-replay CAPTURE [--allow-failed]");
    namespace c=hexapod_bridge::capture;const auto recording=c::read(argv[1],argc==3);
    uint64_t sequence=0,bad=0;
    std::cout<<std::setprecision(12)<<"{\"schema_version\":1,\"provenance\":\"recorded\",\"qualified_for_control\":false,\"timing_qualified\":false,\"opens_serial_or_network\":false,\"sensor\":\""
        <<recording.sensor<<"\",\"protocol\":\""<<recording.protocol<<"\",\"capture_status\":\""<<recording.status<<"\",\"capture_sha256\":\""<<recording.checksum
        <<"\",\"source_stream\":\""<<c::hex(recording.stream.data(),recording.stream.size())
        <<"\",\"captured_provenance\":\""<<(recording.captured_recorded?"recorded":"hardware_unqualified")
        <<"\",\"clock_domain\":\""<<recording.clock_domain<<"\",\"original_start_monotonic_us\":"<<recording.start_monotonic_us
        <<",\"duration_us\":"<<recording.elapsed_us<<",\"chunks\":"<<recording.chunks.size()<<",\"byte_count\":"<<recording.byte_count;
    if(recording.sensor=="yahboom"){
        namespace i=hexapod_bridge::body_imu;i::Decoder decoder(recording.stream,true);
        for(const auto& chunk:recording.chunks)decoder.feed(chunk.bytes.data(),chunk.bytes.size(),chunk.elapsed_us);
        const auto s=decoder.snapshot(recording.elapsed_us);sequence=s.sequence;bad=decoder.bad_frames;
        std::cout<<",\"channels\":[";
        for(size_t k=0;k<4;++k){if(k)std::cout<<',';const auto channel=i::decode_channel(s.wire[k],k);
            std::cout<<"{\"kind\":"<<unsigned(i::kKinds[k])<<",\"sequence\":"<<s.channel_sequence[k]<<",\"age_us\":"<<s.channel_age_us[k]<<",\"values\":";
            if(s.channel_sequence[k]&&channel.valid){std::cout<<'[';for(size_t j=0;j<channel.count;++j){if(j)std::cout<<',';std::cout<<channel.values[j];}std::cout<<']';}else std::cout<<"null";
            std::cout<<'}';
        }
        std::cout<<']';
    }else{
        namespace f=hexapod_bridge::flow;f::Decoder decoder(recording.protocol=="micolink"?f::Protocol::Micolink:f::Protocol::MspV2,recording.stream);
        for(const auto& chunk:recording.chunks)decoder.feed(chunk.bytes.data(),chunk.bytes.size(),chunk.elapsed_us);
        const auto s=decoder.snapshot(recording.elapsed_us);sequence=s.sequence;bad=decoder.bad_frames;
        std::cout<<",\"range_sequence\":"<<s.range_sequence<<",\"flow_sequence\":"<<s.flow_sequence<<",\"source_status\":"<<unsigned(s.status)
            <<",\"range_age_us\":"<<s.range_age_us<<",\"flow_age_us\":"<<s.flow_age_us<<",\"range_m\":"<<s.distance_m
            <<",\"flow_raw\":["<<s.raw_x<<','<<s.raw_y<<"],\"quality\":"<<unsigned(s.quality);
    }
    std::cout<<",\"decoded_sequence\":"<<sequence<<",\"bad_frames\":"<<bad<<"}\n";
    return sequence?0:2;
}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}
