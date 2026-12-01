#include "visualiser/robot/practical_local_observation.hpp"
#include "visualiser/parsing/json_extract.hpp"
#include "practical_observation_contract.hpp"
#include <cmath>
#include <algorithm>

namespace visualiser::robot {
bool ParsePracticalLocalObservation(std::string_view payload,PracticalLocalObservationView& out,uint64_t now_us) {
    using namespace parsing;
    out={};
    const auto object=ExtractObjectField(payload,"practical_local_observation");
    if(!object)return false;
    out.present=true;out.reason="invalid_observation";
    if(ExtractStringField(*object,"role")!="observed"||ExtractBoolField(*object,"active")!=false||
       ExtractBoolField(*object,"control_qualified")!=false||ExtractBoolField(*object,"confidence_qualified")!=false||
       ExtractBoolField(*object,"uncertainty_qualified")!=false)return true;
    const auto height=ExtractDoubleField(*object,"height_m"),variance=ExtractDoubleField(*object,"variance_m2"),age=ExtractDoubleField(*object,"age_us");
    const auto available=ExtractBoolField(*object,"available");
    if(!height||!variance||!age||!available||!std::isfinite(*height)||!std::isfinite(*variance)||!std::isfinite(*age)||*variance<0||*age<0)return true;
    const auto scope=ExtractStringField(*object,"uncertainty_scope");
    out.joint_ci=scope=="local_joint_exposure_ci";
    out.local_heading_exposure=scope=="local_heading_exposure_bound";
    const bool heading=out.local_heading_exposure;
    if(!out.joint_ci&&!heading&&scope!="scalar_height_at_assumed_5mm")return true;
    if(out.joint_ci||heading) {
        const auto velocity=ExtractDoubleArrayField(*object,heading?"body_heading_velocity_mps":"world_velocity_mps"),covariance=ExtractDoubleArrayField(*object,"joint_covariance");
        if(ExtractStringField(*object,"height_frame")!="ground_clearance"||
           ExtractStringField(*object,"velocity_frame")!=(heading?"gravity_aligned_body_heading_at_exposure_midpoint":"world_xy")||
           !velocity||velocity->size()!=2||!covariance||covariance->size()!=9)return true;
        auto& target=heading?out.body_heading_velocity_mps:out.world_velocity_mps;
        for(size_t i=0;i<2;++i){if(!std::isfinite((*velocity)[i]))return true;target[i]=(*velocity)[i];}
        for(size_t i=0;i<9;++i){if(!std::isfinite((*covariance)[i]))return true;out.joint_covariance[i]=(*covariance)[i];}
        const auto& c=out.joint_covariance;
        if(std::abs(c[1]-c[3])>1e-10||std::abs(c[2]-c[6])>1e-10||std::abs(c[5]-c[7])>1e-10||
           !(c[0]>0&&c[0]*c[4]-c[1]*c[3]>0&&
             c[0]*(c[4]*c[8]-c[5]*c[7])-c[1]*(c[3]*c[8]-c[5]*c[6])+c[2]*(c[3]*c[7]-c[4]*c[6])>0)||
           std::abs(*variance-c[0])>1e-9)return true;
    }
    bool fresh=*age<=50000,envelope=true;
    if(heading){
        if(ExtractArrayField(*object,"world_velocity_mps"))return true;
        const auto estimate=ExtractUint64Field(*object,"estimate_time_us"),fast=ExtractUint64Field(*object,"oldest_fast_time_us"),range=ExtractUint64Field(*object,"oldest_range_time_us"),
            range_age=ExtractUint64Field(*object,"range_age_us"),fast_age=ExtractUint64Field(*object,"age_us"),exposure=ExtractUint64Field(*object,"exposure_us"),
            sequence=ExtractUint64Field(*object,"sequence"),epoch=ExtractUint64Field(*object,"epoch");
        if(!estimate||!fast||!range||!range_age||!fast_age||!exposure||*exposure>40000||!sequence||!epoch)return true;
        const hexapod::practical_observation::HeadingTiming timing{*estimate,*fast,*range,*fast_age,*range_age,*sequence,*epoch,uint32_t(*exposure)};
        if(!hexapod::practical_observation::consistent(timing))return true;
        fresh=hexapod::practical_observation::fresh(timing);
        out.estimate_time_us=*estimate;out.oldest_fast_time_us=*fast;out.oldest_range_time_us=*range;out.range_age_us=*range_age;out.exposure_us=uint32_t(*exposure);
        const auto& c=out.joint_covariance;
        envelope=*height>=.05&&*height<=.35&&std::hypot(out.body_heading_velocity_mps[0],out.body_heading_velocity_mps[1])<=.25&&
            c[0]<=.02*.02&&c[4]<=.06*.06&&c[8]<=.06*.06;
    }
    // Presence is checked independently of successful object parsing: malformed
    // block metadata must not silently downgrade to the old covariance view.
    if(object->find("\"calibrated_region\"")!=std::string_view::npos){
        const auto once=[](std::string_view text,std::string_view key){
            const std::string token="\""+std::string(key)+"\"";const auto at=text.find(token);
            return at!=std::string_view::npos&&text.find(token,at+token.size())==std::string_view::npos;};
        if(!once(*object,"calibrated_region"))return true;
        const auto region=ExtractObjectField(*object,"calibrated_region");
        if(!heading||!region||ExtractBoolField(*region,"valid")!=true||
           ExtractStringField(*region,"method")!="block_maximum_v1"||
           ExtractStringField(*region,"provenance")!="declared_synthetic_contract"||
           ExtractStringField(*region,"coverage_scope")!="independent_uniform_query_400_6000_ms"||
           ExtractBoolField(*region,"native_qualified")!=false||ExtractBoolField(*region,"control_authority")!=false)return true;
        for(const auto key:{"valid","version","method","provenance","coverage_scope","native_qualified","control_authority",
                            "model_signature","samples","rank","groups","episode_start_us","queue_us","compute_us","thresholds","half_width"})
            if(!once(*region,key))return true;
        hexapod::practical_observation::BlockRegions b;
        const auto version=ExtractUint64Field(*region,"version"),signature=ExtractUint64Field(*region,"model_signature"),
            samples=ExtractUint64Field(*region,"samples"),rank=ExtractUint64Field(*region,"rank"),groups=ExtractUint64Field(*region,"groups"),
            start=ExtractUint64Field(*region,"episode_start_us"),queue=ExtractUint64Field(*region,"queue_us"),compute=ExtractUint64Field(*region,"compute_us");
        const auto thresholds=ExtractDoubleArrayField(*region,"thresholds"),widths=ExtractDoubleArrayField(*region,"half_width");
        if(!version||!signature||!samples||!rank||!groups||!start||!queue||!compute||!thresholds||thresholds->size()!=3||!widths||widths->size()!=6)return true;
        b.version=*version;b.model_signature=*signature;b.samples=*samples;b.rank=*rank;b.groups=*groups;b.episode_start_us=*start;b.declared_synthetic_contract=true;
        b.queue_us=*queue;b.compute_us=*compute;
        std::copy(thresholds->begin(),thresholds->end(),b.thresholds.begin());std::copy(widths->begin(),widths->end(),b.half_width.begin());
        const auto sequence=ExtractUint64Field(*object,"sequence"),epoch=ExtractUint64Field(*object,"epoch");
        const hexapod::practical_observation::HeadingTiming timing{out.estimate_time_us,out.oldest_fast_time_us,out.oldest_range_time_us,
            uint64_t(*age),out.range_age_us,sequence.value_or(0),epoch.value_or(0),out.exposure_us};
        if(!hexapod::practical_observation::validBlockRegions(b,timing,out.joint_covariance))return true;
        out.block_regions=b;
    }
    out.height_m=*height;out.variance_m2=*variance;out.age_us=*age;
    out.received_local_us=now_us;
    out.available=*available&&fresh&&envelope;
    out.reason=ExtractStringField(*object,"reason").value_or("unavailable");
    if(!envelope)out.reason="uncertainty_or_motion_envelope";
    if(!fresh)out.reason="stale_observation";
    return true;
}
}
