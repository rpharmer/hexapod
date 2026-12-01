#pragma once
#include "probabilistic_observation_contract.hpp"
#include "visualiser/parsing/json_extract.hpp"
#include <chrono>

namespace visualiser::robot {
inline uint64_t ProbabilisticNowUs(){return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());}
struct ProbabilisticObservationView {
    bool present{},valid{};uint64_t received_us{};
    probabilistic_observation::Snapshot value{};
    bool displayRecent(uint64_t now=ProbabilisticNowUs())const{
        if(!valid||now<received_us||value.sampled_us<value.estimate_us)return false;
        const auto age=value.sampled_us-value.estimate_us;
        return age<=50000&&now-received_us<=50000-age;
    }
};
inline bool ParseProbabilisticObservation(std::string_view payload,ProbabilisticObservationView& out,uint64_t now=ProbabilisticNowUs()){
    namespace w=probabilistic_observation;using namespace parsing;
    out={};const auto object=ExtractObjectField(payload,"probabilistic_observation");if(!object)return false;
    out.present=true;out.received_us=now;out.value.health=w::Health::Unavailable;
    const auto profile=ExtractStringField(*object,"profile");
    const bool interval=profile=="world_mean_imu_endpoint_body_reconstruction_v1";
    if(ExtractUint64Field(*object,"schema")!=1||ExtractStringField(*object,"role")!="observed"||
       (!interval&&profile!="declared_point_imu_integrated_flow_range_v1")||
       ExtractStringField(*object,"provenance")!="declared_synthetic_only"||
       ExtractStringField(*object,"frame")!="local_gravity_aligned_initial_heading"||
       ExtractStringField(*object,"kind")!=(interval?"completed_interval_state":"current_prediction")||
       ExtractStringField(*object,"uncertainty_scope")!="approximate_marginal_covariance_not_hard_bounds")return true;
    for(const char* flag:{"active","control_authority","software_qualified","uncertainty_qualified","hardware_qualified"})
        if(ExtractBoolField(*object,flag)!=false)return true;
    w::Snapshot s;
    const auto health=ExtractStringField(*object,"health");bool known=false;
    for(auto h:{w::Health::Disabled,w::Health::Unsupported,w::Health::Waiting,w::Health::Ready,w::Health::Unavailable,w::Health::Stale,
                w::Health::DeadlineMiss,w::Health::RestartRequired,w::Health::BusUnavailable,w::Health::Stopped})
        if(health==w::name(h)){s.health=h;known=true;}
    if(!known)return true;
    const auto read=[&](const char* key,uint64_t& dest){auto n=ExtractUint64Field(*object,key);if(!n)return false;dest=*n;return true;};
    if(interval){
        s.completed_interval=true;const auto complete=ExtractBoolField(*object,"completed_at_query");
        if(!complete||!read("query_us",s.query_us)||!read("clock_domain",s.clock_domain)||
           ExtractStringField(*object,"acceleration_operator")!="physics_world_mean_endpoint_body_at_com"||
           ExtractBoolField(*object,"future_prediction")!=false||ExtractBoolField(*object,"tilt_qualified")!=false||
           ExtractBoolField(*object,"joint_package_admission")!=false)return true;
        s.completed_at_query=*complete;
        if(const auto revision=ExtractUint64Field(*object,"input_revision"))s.input_revision=*revision;
        if(object->find("\"collection_allowance_us\"")!=std::string_view::npos||
           object->find("\"data_ready_us\"")!=std::string_view::npos||object->find("\"max_assimilated_end_us\"")!=std::string_view::npos){
            if(!read("collection_allowance_us",s.collection_allowance_us)||!read("data_ready_us",s.data_ready_us)||
               !read("max_assimilated_end_us",s.max_assimilated_end_us))return true;
        }
    }
    if(!read("epoch",s.epoch)||!read("estimate_us",s.estimate_us)||!read("completed_us",s.completed_us)||!read("sampled_us",s.sampled_us)||
       !read("imu_us",s.imu_us)||!read("range_us",s.range_us)||!read("flow_us",s.flow_us)||!read("overflows",s.overflows)||
       !read("deadline_misses",s.deadline_misses)||!read("rejected",s.rejected)||!read("resets",s.resets))return true;
    const auto height=ExtractBoolField(*object,"height_available"),velocity=ExtractBoolField(*object,"velocity_available");
    const auto mean=ExtractDoubleArrayField(*object,"mean_h_vx_vy"),cov=ExtractDoubleArrayField(*object,"covariance_h_vx_vy");
    if(!height||!velocity||!mean||mean->size()!=3||!cov||cov->size()!=9)return true;
    for(size_t i=0;i<3;++i)s.mean[i]=(*mean)[i];
    for(size_t i=0;i<9;++i)s.covariance[i]=(*cov)[i];
    if(!w::finite(s))return true;
    s.height_available=*height;s.velocity_available=*velocity;
    if(const auto t=ExtractObjectField(*object,"tilt99")){
        const auto probability=ExtractDoubleField(*t,"probability"),limit=ExtractDoubleField(*t,"chi2_limit");
        const auto available=ExtractBoolField(*t,"available");
        const auto angle=ExtractDoubleArrayField(*t,"mean_rp_rad"),p=ExtractDoubleArrayField(*t,"covariance_rp");
        if(!probability||*probability!=.99||!limit||!std::isfinite(*limit)||std::abs(*limit+2*std::log1p(-.99))>1e-12||
           ExtractStringField(*t,"profile")!="nominal_gaussian_99_not_certified_coverage"||
           ExtractBoolField(*t,"qualified")!=false||ExtractBoolField(*t,"control_authority")!=false||
           !available||!angle||angle->size()!=2||!p||p->size()!=4)return true;
        s.tilt99_enabled=true;s.tilt_available=*available;
        for(size_t i=0;i<2;++i)s.tilt_rp[i]=(*angle)[i];
        for(size_t i=0;i<4;++i)s.tilt_covariance[i]=(*p)[i];
        if(!w::finite(s))return true;
    }
    if((*height||*velocity||s.tilt_available)&&(!s.epoch||s.health!=w::Health::Ready))return true;
    if(!w::finite(s))return true;
    w::refresh(s,s.sampled_us);out.value=s;out.valid=true;return true;
}
} // namespace visualiser::robot
