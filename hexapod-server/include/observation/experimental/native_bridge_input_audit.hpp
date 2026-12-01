#pragma once
#include "body_imu_observation.hpp"
#include "optical_flow_observation.hpp"

namespace practical_native::experimental {
// Capability of the EXISTING HXI2/HXF1 wire representations, not sensor
// qualification or a claim that an observed packet is fresh/authenticated.
struct BridgeInputAudit {
    bool imu_packet_valid{},flow_packet_valid{};
    bool imu_raw_point{},imu_attitude_point{},flow_raw{},opaque_device_time{};
    static constexpr bool imu_acquisition_bounds=false,force_integrals=false,
        force_integral_error_model=false,flow_acquisition_bounds=false,
        flow_exposure_duration=false,flow_angular_integral=false,
        augmented_endpoint_inputs_complete=false,control_authority=false;
};
inline BridgeInputAudit auditBridgeInputs(const hexapod_bridge::body_imu::Snapshot& imu,
    const hexapod_bridge::flow::Snapshot& flow){
    namespace i=hexapod_bridge::body_imu;namespace f=hexapod_bridge::flow;
    BridgeInputAudit out;out.imu_packet_valid=i::valid(imu);out.flow_packet_valid=f::valid(flow);
    if(out.imu_packet_valid&&imu.status==i::Status::Receiving){
        out.imu_raw_point=imu.channel_sequence[0]&&i::decode_channel(imu.wire[0],0).valid;
        out.imu_attitude_point=imu.channel_sequence[1]&&i::decode_channel(imu.wire[1],1).valid;}
    if(out.flow_packet_valid&&flow.status==f::Status::Receiving){
        out.flow_raw=bool(flow.flow_sequence);out.opaque_device_time=flow.has_sensor_time;}
    // Receipt ages, a device-clock tick or differences between two ticks do
    // not establish physical acquisition bounds or a measured exposure span.
    return out;
}
} // namespace practical_native::experimental
