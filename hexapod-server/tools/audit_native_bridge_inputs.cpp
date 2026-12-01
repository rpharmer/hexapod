// Offline capability regression against the actual production wire decoders.
// This executable never opens a serial port, socket, sensor or actuator.
#include "observation/experimental/native_bridge_input_audit.hpp"
#include "yahboom_observation.hpp"
#include "mtf02p_observation.hpp"
#include <nlohmann/json.hpp>
#include <iostream>
#include <stdexcept>
namespace i=hexapod_bridge::body_imu;namespace f=hexapod_bridge::flow;
namespace {
void require(bool value,const char* why){if(!value)throw std::runtime_error(why);}
i::Wire imuFrame(size_t channel){
    i::Wire w{};w[0]=0x7e;w[1]=0x23;w[2]=uint8_t(i::kLengths[channel]);w[3]=i::kKinds[channel];
    if(channel==0)w[9]=8;
    else {const float one=1;uint32_t bits;std::memcpy(&bits,&one,4);
        for(size_t k=0;k<4;++k)w[4+k]=uint8_t(bits>>(8*k));}
    for(size_t k=0;k+1<i::kLengths[channel];++k)w[i::kLengths[channel]-1]+=w[k];
    return w;
}
std::vector<uint8_t> micFrame(uint32_t ms){
    std::vector<uint8_t> b(27);b[0]=0xef;b[1]=1;b[3]=0x51;b[5]=20;
    f::put(b,6,ms,4);f::put(b,10,174,4);b[22]=80;
    for(size_t k=0;k+1<b.size();++k)b.back()+=b[k];
    return b;
}
}
int main(int argc,char** argv){try{
    if(argc!=2||std::string(argv[1])!="--emit-json")throw std::invalid_argument("usage: audit_native_bridge_inputs --emit-json (offline synthetic frames only)");
    std::array<uint8_t,16> id{};id[0]=7;i::Decoder imu(id);id[0]=8;f::Decoder flow(f::Protocol::Micolink,id);
    auto empty=practical_native::experimental::auditBridgeInputs(imu.snapshot(1000000),flow.snapshot(1000000));
    require(!empty.imu_raw_point&&!empty.flow_raw,"waiting packet became evidence");
    for(size_t channel=0;channel<4;++channel){auto w=imuFrame(channel);require(imu.feed(w.data(),i::kLengths[channel],1000000),"IMU decode failed");}
    for(uint32_t ms:{100U,120U}){auto b=micFrame(ms);require(flow.feed(b.data(),b.size(),1000000+1000*ms),"flow decode failed");}
    i::Snapshot decoded_imu;f::Snapshot decoded_flow;
    require(i::decode_response(i::response(1,imu.snapshot(1200000)),1,decoded_imu),"IMU wire roundtrip failed");
    require(f::decode_response(f::response(1,flow.snapshot(1200000)),1,decoded_flow),"flow wire roundtrip failed");
    const auto a=practical_native::experimental::auditBridgeInputs(decoded_imu,decoded_flow);
    require(a.imu_packet_valid&&a.flow_packet_valid&&a.imu_raw_point&&a.imu_attitude_point&&a.flow_raw&&a.opaque_device_time,"packet capability lost");
    require(!a.force_integrals&&!a.imu_acquisition_bounds&&!a.flow_exposure_duration&&!a.flow_angular_integral&&!a.augmented_endpoint_inputs_complete,"point/tick promoted into exposure");
    auto broken=decoded_imu;broken.wire[0][22]^=1;
    require(!practical_native::experimental::auditBridgeInputs(broken,decoded_flow).imu_raw_point,"bad checksum passed audit");
    auto stopped=decoded_flow;stopped.status=f::Status::Stopped;
    require(!practical_native::experimental::auditBridgeInputs(decoded_imu,stopped).flow_raw,"stopped input passed audit");
    nlohmann::json report={{"schema_version",1},{"experiment","offline_production_wire_capabilities"},
        {"input_provenance","synthetic_frames_through_real_decoders_not_live_data"},
        {"imu",{{"wire","HXI2"},{"point_force_gyro",a.imu_raw_point},{"attitude_point",a.imu_attitude_point},
            {"acquisition_bounds",a.imu_acquisition_bounds},{"force_integrals",a.force_integrals},{"force_integral_error_model",a.force_integral_error_model}}},
        {"flow",{{"wire","HXF1"},{"raw_motion",a.flow_raw},{"opaque_device_time",a.opaque_device_time},
            {"acquisition_bounds",a.flow_acquisition_bounds},{"exposure_duration",a.flow_exposure_duration},{"angular_integral",a.flow_angular_integral}}},
        {"augmented_endpoint_inputs_complete",a.augmented_endpoint_inputs_complete},{"control_authority",false},
        {"decision","retain_observation_only_missing_acquisition_and_measured_integral_contracts"}};
    std::cout<<report.dump(2)<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
