// C1 read-only compiled inventory. Never evaluates an observer or changes a model.
#include "support/native_qualification_adapter.hpp"
#include <nlohmann/json.hpp>
#include <iostream>
#include <stdexcept>
#include <string>
using Json=nlohmann::json;
int main(int argc,char** argv){try{
    if(argc!=2||(std::string(argv[1])!="--development-only"&&std::string(argv[1])!="--self-test"))
        throw std::runtime_error("usage: export_native_contract --development-only | --self-test");
    const auto m=native_qualification::candidate(false,true);
    const auto& t=m.temporal;const auto& g=m.geometry;const auto& i=m.inertial;
    const Json errors{{"attitude_base_error_rad",t.attitude_base_error_rad},
        {"reference_angle_error_rad",g.reference_angle_error_rad},{"gyro_base_error_radps",t.gyro_base_error_radps},
        {"force_base_error_mps2",t.force_base_error_mps2},{"bias_norm_error_mps2",i.bias_norm_error_mps2},
        {"range_base_error_m",t.range_base_error_m},{"range_bias_error_m",g.range_bias_error_m},
        {"flow_integral_error_rad",g.flow_integral_error_rad},
        {"imu_mount_angle_error_rad",g.imu_mount_angle_error_rad},{"sonar_mount_angle_error_rad",g.sonar_mount_angle_error_rad},
        {"camera_mount_angle_error_rad",g.camera_mount_angle_error_rad},
        {"imu_origin_error_m",i.imu_origin_error_m},{"sonar_origin_error_m",g.sonar_origin_error_m},
        {"camera_origin_error_m",g.camera_origin_error_m}};
    const Json geometry{{"imu_origin_body_m",i.imu_origin_body},{"sonar_origin_body_m",g.sonar_origin_body},
        {"camera_origin_body_m",g.camera_origin_body},{"body_from_imu_wxyz",g.body_from_imu},
        {"body_from_camera_wxyz",g.body_from_camera},{"body_from_sonar_wxyz",g.body_from_sonar},
        {"range_bias_m",g.range_bias_m},{"raw_to_angular_integral",g.raw_to_angular_integral},
        {"gravity_magnitude_mps2",{i.gravity_magnitude_mps2.lower,i.gravity_magnitude_mps2.upper}}};
    if(errors.at("attitude_base_error_rad")!=.004||errors.at("flow_integral_error_rad")!=Json::array({3e-6,3e-6}))
        throw std::runtime_error("frozen inventory sanity check failed");
    const Json result{{"schema_version",1},{"kind","C1_compiled_synthetic_candidate_inventory_not_qualification"},
        {"candidate_source_sha256",NATIVE_CONTRACT_ADAPTER_SHA256},{"candidate_profile_revision",m.descriptor.profile_revision},
        {"errors",errors},{"geometry",geometry},
        {"candidate_default_motion_bounds",{{"force_rate_mps3",t.force_rate_mps3},{"gyro_rate_radps2",t.gyro_rate_radps2},
            {"attitude_rate_radps",t.attitude_rate_radps},{"range_rate_mps",t.range_rate_mps},
            {"planar_component_acceleration_mps2",g.planar_acceleration_bound_mps2}}},
        {"retained_effective_motion_requires_separate_source_declaration",true},
        {"explicit_flow_scale_uncertainty_parameter",false},{"physical_calibration",false},
        {"observer_invoked",false},{"control_admission",false},{"physical_operations",false}};
    std::cout<<result.dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
