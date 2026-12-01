#pragma once
// OFFLINE exporter support. No numerical optimizer or feedback to a pipeline.
#include "observation/experimental/native_coupled_motion.hpp"
#include <nlohmann/json.hpp>
#include <map>

namespace native_rotation_graph {
namespace n=practical_native;
using Json=nlohmann::json;
using Sources=std::map<std::pair<unsigned,uint64_t>,n::HistorySample>;
inline void require(bool value,const char* text){if(!value)throw std::runtime_error(text);}
inline Json boxes(auto values){Json result=Json::array();for(auto x:values){require(n::geometry_detail::valid(x),"invalid rotation graph box");result.push_back({x.lower,x.upper});}return result;}
inline Json stamp(const auto& e){return {{"role",unsigned(e.role)},{"sequence",e.sequence},{"stream",e.stream},
    {"clock_domain",e.clock_domain},{"earliest_end_us",e.earliest_end_us},{"latest_end_us",e.latest_end_us}};}
inline const n::HistorySample& lookup(const Sources& sources,const auto& evidence){
    auto found=sources.find({unsigned(evidence.role),evidence.sequence});
    require(found!=sources.end()&&n::sameTiming(found->second.timing,evidence),"rotation graph missing/conflicting original sample");
    return found->second;
}
struct NodeRotation {
    std::array<n::NativeEnclosure,3> gyro{};
    std::array<n::NativeEnclosure,6> lever_map{}; // local planar rows, body-gyro columns
};
inline NodeRotation node(const n::NativeEstimatorModel& model,const n::HistorySample& raw,const n::HistorySample& attitude,
    uint64_t at,uint64_t now){
    using namespace n::geometry_detail;using namespace n::physical_detail;
    const auto& t=model.temporal;const auto& g=model.geometry;const auto& i=model.inertial;NodeRotation out;
    const auto original=n::experimental::projectImuLever(model.descriptor,raw,attitude,model.descriptor.source_epoch,now,at,at,t,g,i,true);
    require(original.available,"invalid original node lever proof");
    Vector w{};for(size_t k=0;k<3;++k)w[k]=raw.values[k+3];
    const double error=up(n::temporalRadius(t.gyro_rate_radps2,separation(raw.timing,at,at),t.gyro_base_error_radps)+up(norm(w)*chord(g.imu_mount_angle_error_rad)));
    out.gyro=enclosing(rotate(normalized(g.body_from_imu),w),error);
    for(auto& x:out.gyro){x=n::experimental::exposure_detail::intersect(x,{-t.attitude_rate_radps,t.attitude_rate_radps});require(valid(x),"empty node gyro");}
    const auto R=localBody(g,attitude);
    const double angle=up(up(n::temporalRadius(t.attitude_rate_radps,separation(attitude.timing,at,at),t.attitude_base_error_rad)+g.imu_mount_angle_error_rad)+g.reference_angle_error_rad);
    std::array<std::array<Interval,3>,3> columns{};
    for(size_t k=0;k<3;++k){Vector axis{};axis[k]=1;columns[k]=rotationEnclosure(rotate(R,axis),angle);}
    const auto origin=enclosing(i.imu_origin_body,i.imu_origin_error_m);
    for(size_t k=0;k<3;++k){std::array<Interval,3> basis{};basis[k]={1,1};const auto v=cross(basis,origin);
        for(size_t row=0;row<2;++row)for(size_t j=0;j<3;++j)out.lever_map[3*row+k]=out.lever_map[3*row+k]+columns[j][row]*v[j];}
    return out;
}
inline void enrich(Json& frame,const n::experimental::CoupledBodyMotionIntegral& motion,
    const n::experimental::SharedBodyFlowIntegral& offset,const n::NativeEstimatorModel& model,const Sources& sources){
    require(motion.available&&offset.available&&motion.count==offset.count&&
        n::sameTiming(motion.equation.original_flow,offset.equation.original_flow),"mismatched rotation/motion graph");
    require(motion.equation.original_flow.earliest_end_us==motion.equation.original_flow.latest_end_us,"uncertain rotation graph timing unsupported");
    frame["kind"]="E16_rotation_exposure";frame["gyro_integral"]=boxes(offset.exposure_gyro_integral_rad);
    frame["gyro_attitude_support"]=Json::array();for(const auto& e:offset.original_attitude_integral.original_attitude)frame["gyro_attitude_support"].push_back(stamp(e));
    frame["angular_acceleration_bound_radps2"]=model.temporal.gyro_rate_radps2;
    for(size_t k=0;k<=motion.count;++k){auto& output=frame["nodes"][k];const auto& evidence=motion.original_levers[k].source.evidence;
        const auto& raw=lookup(sources,evidence[0]);const auto& attitude=lookup(sources,evidence[1]);
        const auto proof=node(model,raw,attitude,output.at("time_us").get<uint64_t>(),motion.equation.evaluated_us);
        output["gyro"]=boxes(proof.gyro);output["lever_map"]=boxes(proof.lever_map);
        output["gyro_source"]=stamp(raw.timing);output["attitude_source"]=stamp(attitude.timing);}
    for(size_t k=0;k<motion.count;++k){auto& output=frame["edges"][k];const auto& proof=motion.original_geometry[k];
        output["gyro"]=boxes(proof.body_gyro_radps);output["gyro_coefficient"]=boxes(proof.gyro_coefficient);
        output["nongyro_offset"]=boxes(proof.nongyro_offset_radps);
        output["gyro_source"]=stamp(proof.body.original_support[1]);output["attitude_source"]=stamp(proof.body.original_support[2]);}
}
} // namespace native_rotation_graph
