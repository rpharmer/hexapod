#pragma once
#include "probabilistic_observation_contract.hpp"
#include <iomanip>
#include <locale>
#include <sstream>

namespace probabilistic_observation {
inline std::string serialize(Snapshot s,uint64_t now){
    refresh(s,now);
    if(!finite(s)){s.mean={};s.covariance={};s.tilt_rp={};s.tilt_covariance={};s.height_available=s.velocity_available=s.tilt_available=false;s.health=Health::Unavailable;}
    std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(17);
    out<<"{\"schema\":1,\"role\":\"observed\",\"active\":false,\"control_authority\":false"
       <<",\"software_qualified\":false,\"uncertainty_qualified\":false,\"hardware_qualified\":false"
       <<",\"profile\":\""<<(s.completed_interval?"world_mean_imu_endpoint_body_reconstruction_v1":"declared_point_imu_integrated_flow_range_v1")<<"\",\"provenance\":\"declared_synthetic_only\""
       <<",\"frame\":\"local_gravity_aligned_initial_heading\",\"kind\":\""<<(s.completed_interval?"completed_interval_state":"current_prediction")<<"\""
       <<",\"uncertainty_scope\":\"approximate_marginal_covariance_not_hard_bounds\""
       <<",\"health\":\""<<name(s.health)<<"\",\"height_available\":"<<(s.height_available?"true":"false")
       <<",\"velocity_available\":"<<(s.velocity_available?"true":"false")
       <<",\"epoch\":"<<s.epoch<<",\"estimate_us\":"<<s.estimate_us<<",\"completed_us\":"<<s.completed_us
       <<",\"sampled_us\":"<<s.sampled_us<<",\"imu_us\":"<<s.imu_us<<",\"range_us\":"<<s.range_us<<",\"flow_us\":"<<s.flow_us
       <<",\"mean_h_vx_vy\":[";
    for(size_t i=0;i<3;++i){if(i)out<<',';out<<s.mean[i];}out<<"],\"covariance_h_vx_vy\":[";
    for(size_t i=0;i<9;++i){if(i)out<<',';out<<s.covariance[i];}
    out<<"],\"overflows\":"<<s.overflows<<",\"deadline_misses\":"<<s.deadline_misses<<",\"rejected\":"<<s.rejected<<",\"resets\":"<<s.resets;
    if(s.completed_interval)out<<",\"query_us\":"<<s.query_us<<",\"clock_domain\":"<<s.clock_domain<<",\"input_revision\":"<<s.input_revision
        <<",\"collection_allowance_us\":"<<s.collection_allowance_us<<",\"data_ready_us\":"<<s.data_ready_us
        <<",\"max_assimilated_end_us\":"<<s.max_assimilated_end_us
        <<",\"completed_at_query\":"<<(s.completed_at_query?"true":"false")
        <<",\"acceleration_operator\":\"physics_world_mean_endpoint_body_at_com\",\"future_prediction\":false"
        <<",\"tilt_qualified\":false,\"joint_package_admission\":false";
    if(s.tilt99_enabled){
        out<<",\"tilt99\":{\"available\":"<<(s.tilt_available?"true":"false")
           <<",\"probability\":0.99,\"chi2_limit\":"<<(-2*std::log1p(-.99))
           <<",\"profile\":\"nominal_gaussian_99_not_certified_coverage\",\"qualified\":false,\"control_authority\":false"
           <<",\"mean_rp_rad\":["<<s.tilt_rp[0]<<','<<s.tilt_rp[1]<<"],\"covariance_rp\":[";
        for(size_t i=0;i<4;++i){if(i)out<<',';out<<s.tilt_covariance[i];}out<<"]}";
    }
    out<<'}';
    return out.str();
}
} // namespace probabilistic_observation
