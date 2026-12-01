#include "support/native_qualification_adapter.hpp"
#include "observation/experimental/native_geometry_counterfactual.hpp"
#include <iostream>

namespace n=practical_native;namespace e=n::experimental;
int main(){unsigned checks=0;const auto check=[&](bool yes,const char* why){++checks;if(!yes)throw std::runtime_error(why);};
try{const auto original=native_qualification::candidate(false,true);n::Hash id{};id[0]=0x98;
    const auto result=e::exactRigidGeometryCounterfactual(original,1103,id);check(result.has_value(),"diagnostic clone unavailable");const auto& m=result->model;
    check(!result->original_model_bound&&!result->control_authority&&!result->native_qualified&&!result->uncertainty_qualified,"diagnostic grants authority");
    check(original.geometry.imu_mount_angle_error_rad==.001&&original.geometry.range_bias_error_m==.0005&&original.inertial.imu_origin_error_m==.0005,"original model mutated");
    check(m.descriptor.profile_revision==1103&&m.vertical.descriptor.profile_revision==1103&&m.vertical.initial.profile_revision==1103,"new profile missing");
    for(const auto hash:{m.geometry.evidence.artifact_sha256,m.temporal.evidence.artifact_sha256,m.inertial.evidence.artifact_sha256,m.vertical.geometry_sha256,m.vertical.temporal_sha256,m.vertical.inertial_sha256,m.vertical.initial.evidence.artifact_sha256})check(hash==id,"old identity relabelled");
    const auto& g=m.geometry;const auto& b=original.geometry;
    check(g.imu_mount_angle_error_rad==0&&g.sonar_mount_angle_error_rad==0&&g.camera_mount_angle_error_rad==0&&g.sonar_origin_error_m==0&&g.camera_origin_error_m==0&&g.range_bias_error_m==0&&g.plane_height_error_m==0&&m.inertial.imu_origin_error_m==0,"eligible budget not exact");
    check(g.body_from_imu==b.body_from_imu&&g.body_from_sonar==b.body_from_sonar&&g.body_from_camera==b.body_from_camera&&g.local_from_vendor==b.local_from_vendor,"nominal axes changed");
    check(g.sonar_origin_body==b.sonar_origin_body&&g.camera_origin_body==b.camera_origin_body&&m.inertial.imu_origin_body==original.inertial.imu_origin_body&&m.inertial.imu_origin_body[0]!=0,"lever removed or moved");
    check(g.range_bias_m==b.range_bias_m&&g.raw_to_angular_integral==b.raw_to_angular_integral&&g.flow_integral_error_rad==b.flow_integral_error_rad&&g.projection_error_radps==b.projection_error_radps&&g.reference_angle_error_rad==b.reference_angle_error_rad,"noneligible geometry errors changed");
    check(m.inertial.bias_norm_error_mps2==original.inertial.bias_norm_error_mps2&&m.inertial.accelerometer_bias_sensor==original.inertial.accelerometer_bias_sensor&&m.inertial.gravity_magnitude_mps2.lower==original.inertial.gravity_magnitude_mps2.lower&&m.inertial.gravity_magnitude_mps2.upper==original.inertial.gravity_magnitude_mps2.upper,"bias/gravity model changed");
    check(m.temporal.force_base_error_mps2==original.temporal.force_base_error_mps2&&m.temporal.gyro_base_error_radps==original.temporal.gyro_base_error_radps&&m.temporal.attitude_base_error_rad==original.temporal.attitude_base_error_rad&&m.temporal.range_base_error_m==original.temporal.range_base_error_m,"per-packet errors zeroed");
    check(m.temporal.force_rate_mps3==original.temporal.force_rate_mps3&&m.temporal.gyro_rate_radps2==original.temporal.gyro_rate_radps2&&m.temporal.attitude_rate_radps==original.temporal.attitude_rate_radps&&m.temporal.range_rate_mps==original.temporal.range_rate_mps&&g.planar_acceleration_bound_mps2==b.planar_acceleration_bound_mps2&&m.inertial.angular_acceleration_bound_radps2==original.inertial.angular_acceleration_bound_radps2,"motion bounds tightened");
    check(m.descriptor.source_epoch==original.descriptor.source_epoch&&m.descriptor.streams==original.descriptor.streams&&m.descriptor.clock_domain==original.descriptor.clock_domain&&m.schedule==original.schedule,"source or schedule changed");
    check(!e::exactRigidGeometryCounterfactual(original,original.descriptor.profile_revision,id),"old revision reused");
    check(!e::exactRigidGeometryCounterfactual(original,1103,original.geometry.evidence.artifact_sha256),"old model hash reused");
    check(!e::exactRigidGeometryCounterfactual(original,1103,{}),"zero hash admitted");
    auto bad=original;bad.geometry.profile_revision++;check(!e::exactRigidGeometryCounterfactual(bad,1103,id),"inconsistent old context admitted");
    for(unsigned variant=0;variant<5;++variant){bad=original;
        if(variant==0)bad.inertial.source_epoch++;
        if(variant==1)bad.temporal.clock_domain[0]++;
        if(variant==2)bad.inertial.streams[0][0]++;
        if(variant==3)bad.vertical.geometry_sha256[0]++;
        if(variant==4)bad.vertical.initial.source_epoch++;
        check(!e::exactRigidGeometryCounterfactual(bad,1103,id),"source inconsistency hidden by retagging");}
    bad=original;bad.geometry.range_bias_error_m=NAN;check(!e::exactRigidGeometryCounterfactual(bad,1103,id),"invalid original budget hidden by zeroing");
    bad=original;bad.inertial.imu_origin_error_m=-1;check(!e::exactRigidGeometryCounterfactual(bad,1103,id),"negative original budget hidden by zeroing");
    std::cout<<"native_geometry_counterfactual checks="<<checks<<" original_model_bound=false qualification_admitted=false hardware_io=false\n";return 0;
}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}
