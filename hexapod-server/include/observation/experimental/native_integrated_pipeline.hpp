#pragma once
// Offline/test-local candidate only. Reuses the existing history, physical
// projectors and joint vertical set; never selects itself in an app or worker.
// Separate orchestration preserves the historically frozen pipeline unchanged.
#include "observation/native_estimator_pipeline.hpp"
#include "native_flow_span_producer.hpp"
#include "native_range_kinematics.hpp"
#include "native_acceleration_support.hpp"
#include "native_imu_point.hpp"
#include "native_shared_gyro_flow.hpp"
#include "native_coupled_motion.hpp"
#include <functional>

namespace practical_native::experimental {
enum class IntegratedVerticalStrategy:uint8_t {JointSet,RangeRateIntersection};
struct IntegratedSpanPolicy {uint64_t partition_us{5000};bool multiple_acceleration_support{},imu_point{},recenter_point_flow{},shared_gyro{},shared_height{},coupled_motion{},integrated_impulse{};};
struct IntegratedEstimatorView {
    struct SpanWidths {double planar_acceleration_mps2{},camera_matrix_per_m{},camera_offset_radps{},height_m{},vertical_velocity_mps{};} span_widths{};
    NativeEstimatorView observations{};
    TransportedVelocity current_planar{};
    ImuPointVelocity imu_point_velocity{};
    TransportedVelocity independent_body_constraint{};
    ImuLeverSpan imu_to_body{};
    bool shared_offset_available{};
    std::array<hexapod_bridge::timing::Evidence,2> shared_attitude_endpoints{};
    std::array<NativeEnclosure,2> shared_offset_integral_rad{},direct_offset_integral_rad{};
    bool coupled_motion_available{};size_t coupled_motion_passes{},contracted_body_nodes{};
    size_t inertial_edge_axes{},redundant_inertial_edge_axes{};double max_inertial_over_body_delta_width{};
    std::array<NativeEnclosure,2> original_motion_integral_rad{},coupled_motion_integral_rad{};
    GeometryError span_error{GeometryError::HistoryUnavailable};
    size_t geometry_spans{},acceleration_spans{};
    size_t planar_model_intersections{};
    std::array<hexapod_bridge::timing::Evidence,64> original_acceleration_support{};
    size_t original_acceleration_support_count{},acceleration_premise_count{};
    RangeKinematicSpan range_vertical{};
    std::array<NativeEnclosure,2> selected_vertical_state{};
    bool selected_vertical_available{},joint_intersection_used{};
    bool reused_same_time_evaluation{};
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
class NativeIntegratedPipeline {
public:
    using CoupledMotionAudit=std::function<void(const CoupledBodyMotionIntegral&,const SharedBodyFlowIntegral&,const TransportedVelocity&)>;
    // Offline diagnostic hook only; no return value can select an estimate.
    void setCoupledMotionAudit(CoupledMotionAudit audit){coupled_audit_=std::move(audit);}
    explicit NativeIntegratedPipeline(NativeEstimatorModel model,IntegratedVerticalStrategy strategy=IntegratedVerticalStrategy::JointSet,bool intersect_motion_models=false,bool reuse_same_time=true,bool contract_linear_system=false,IntegratedSpanPolicy spans={}):model_(model),strategy_(strategy),intersect_motion_models_(intersect_motion_models),reuse_same_time_(reuse_same_time),contract_linear_system_(contract_linear_system),spans_(spans),history_(model.descriptor,HistoryAdmission::IdentityOnly),vertical_(model.vertical),origin_(model.vertical.initial.time_us){
        const auto& d=model_.descriptor;const auto& v=model_.vertical;
        if((spans_.integrated_impulse&&!spans_.coupled_motion)||(spans_.coupled_motion&&(!spans_.shared_gyro||spans_.shared_height))||(spans_.shared_height&&!spans_.shared_gyro)||(spans_.shared_gyro&&(spans_.imu_point||spans_.multiple_acceleration_support||spans_.partition_us!=1000||!intersect_motion_models_||!contract_linear_system_||strategy_!=IntegratedVerticalStrategy::RangeRateIntersection))||
            (spans_.recenter_point_flow&&!spans_.imu_point)||(spans_.imu_point&&(spans_.multiple_acceleration_support||spans_.partition_us!=1000||!intersect_motion_models_||!contract_linear_system_||strategy_!=IntegratedVerticalStrategy::RangeRateIntersection))||
            (spans_.partition_us!=1000&&spans_.partition_us!=5000)||uint8_t(model_.schedule)>1||uint8_t(strategy_)>1||d.profile_revision!=v.descriptor.profile_revision||d.source_epoch!=v.descriptor.source_epoch||
            d.clock_domain!=v.descriptor.clock_domain||d.streams!=v.descriptor.streams||v.geometry_sha256!=model_.geometry.evidence.artifact_sha256||
            v.temporal_sha256!=model_.temporal.evidence.artifact_sha256||v.inertial_sha256!=model_.inertial.evidence.artifact_sha256||
            (intersect_motion_models_&&(!std::isfinite(model_.geometry.planar_acceleration_bound_mps2)||model_.geometry.planar_acceleration_bound_mps2<0)))sourceFault();
    }
    void sourceFault(){faulted_=true;cached_.reset();history_.sourceFault();vertical_.sourceFault();}
    IntegratedEstimatorView process(const async::Input& input,uint64_t host,uint64_t now){
        IntegratedEstimatorView out;
        if(faulted_||!host||now<host||now<last_now_||input.epoch!=model_.descriptor.source_epoch||uint8_t(input.kind)>2){sourceFault();out.observations.vertical.status=VerticalStatus::SourceFault;return out;}
        last_now_=now;
        if(input.kind==async::Kind::SourceFault){sourceFault();out.observations.vertical.status=VerticalStatus::SourceFault;return out;}
        if(input.kind==async::Kind::Evidence){const auto role=historyRole(input.sample.timing.role);
            if(!role||!nativeStamp(model_.descriptor,input.sample.timing,*role,input.epoch,host)){sourceFault();out.observations.vertical.status=VerticalStatus::SourceFault;return out;}
            if(host-input.sample.timing.earliest_end_us<=(*role==0?150000:50000)){
                const auto inserted=history_.insert(input.sample,input.epoch,host);
                if(inserted!=HistoryError::None&&inserted!=HistoryError::Evicted&&inserted!=HistoryError::NotConfigured){sourceFault();out.observations.vertical.status=VerticalStatus::SourceFault;return out;}}
            if(model_.schedule==NativeEvaluationSchedule::AnalysisTickAndFlow&&*role!=3)return out;
        }
        const auto revision=history_.statistics().inserted;
        if(reuse_same_time_&&cached_&&cached_time_==now&&cached_revision_==revision){out=*cached_;
            out.reused_same_time_evaluation=true;out.observations.new_flow_evidence=false;out.observations.history=history_.statistics();return out;}
        out=evaluate(input.epoch,now);cached_=out;cached_time_=now;cached_revision_=revision;return out;
    }
private:
    IntegratedEstimatorView evaluate(uint64_t epoch,uint64_t now){
        IntegratedEstimatorView out;
        auto& result=out.observations;result.evaluated_us=now;
        for(size_t k=0;k<history_.count(0);++k){const auto range=history_.at(0,k),attitude=history_.closest(2,range->timing.earliest_end_us,range->timing.latest_end_us);
            if(!attitude)continue;
            const auto proof=projectNativeHeight(model_.descriptor,*range,*attitude,epoch,now,model_.temporal,model_.geometry,EvidenceUse::RetainedHistory);
            if(k+1==history_.count(0))result.height=proof;
            if(proof.available)vertical_.addHeight(proof,now);}
        const auto replay=vertical_.replayStart();
        if(origin_&&replay>=origin_&&now>=replay){auto start=origin_+(replay-origin_)/NativeVerticalProvider::kStepUs*NativeVerticalProvider::kStepUs;
            for(size_t count=0;start<now&&count<64;++count){const auto end=std::min(now,start+NativeVerticalProvider::kStepUs);
                bool existing=false;for(size_t k=0;k<vertical_.accelerationCount();++k){const auto span=*vertical_.accelerationSpan(k);existing=existing||(span[0]==start&&span[1]==end);}
                if(end>replay){const auto raw=history_.closest(1,start,end),att=history_.closest(2,start,end);const auto use=existing?EvidenceUse::RetainedHistory:EvidenceUse::CurrentObservation;
                    if(raw&&att){const auto a=projectNativeAcceleration(model_.descriptor,*raw,*att,epoch,now,start,end,model_.temporal,model_.geometry,model_.inertial,use);
                        if(a.available)vertical_.addAcceleration(a,now,use);}}
                start=end;}}
        result.vertical=vertical_.advance(now);result.history=history_.statistics();
        out.selected_vertical_state=result.vertical.state;out.selected_vertical_available=result.vertical.available;
        if(strategy_==IntegratedVerticalStrategy::RangeRateIntersection){
            const auto status=result.vertical.status;
            if(status==VerticalStatus::Inconsistent||status==VerticalStatus::SourceFault||status==VerticalStatus::ClockReversed||status==VerticalStatus::ReplayLimit||status==VerticalStatus::InvalidInput)return out;
            out.range_vertical=rangeSpan(now,now,now);out.selected_vertical_available=out.range_vertical.available;
            if(out.range_vertical.available){out.selected_vertical_state={out.range_vertical.height_m,out.range_vertical.vertical_velocity_mps};
                if(result.vertical.feasible){for(size_t k=0;k<2;++k)out.selected_vertical_state[k]=exposure_detail::intersect(out.selected_vertical_state[k],result.vertical.state[k]);
                    out.joint_intersection_used=true;}
                for(const auto v:out.selected_vertical_state)out.selected_vertical_available=out.selected_vertical_available&&geometry_detail::valid(v);}
        }
        if(!out.selected_vertical_available)return out;
        const auto flow=history_.latest(3);if(!flow)return out;
        const auto start=flow->timing.earliest_end_us-flow->timing.integration_us,end=flow->timing.latest_end_us;
        if(now<end||now-start>50000){out.current_planar.error=TransportError::Stale;return out;}
        std::array<NativeAccelerationObservation,64> acceleration{};std::array<DeclaredFlowGeometrySpan,64> geometry{};
        std::optional<std::array<AccelerationSupportSpan,64>> multiple;
        if(spans_.multiple_acceleration_support)multiple.emplace();
        std::optional<std::array<ImuPointAccelerationSpan,64>> point_acceleration;
        std::optional<std::array<ImuPointFlowSpan,64>> point_geometry;
        if(spans_.imu_point){point_acceleration.emplace();point_geometry.emplace();}
        std::optional<std::array<SharedBodyFlowSpan,64>> shared_geometry;
        if(spans_.shared_gyro)shared_geometry.emplace();
        size_t ac=0,gc=0;
        // Numerical partition only. Every proof still encloses its ENTIRE
        // span using original sensor timestamps and the declared motion bounds.
        for(auto l=start;l<now;){const auto r=std::min(now,l+spans_.partition_us);
            if(ac==acceleration.size())return out;
            std::array<NativeEnclosure,3> bounds{};
            if(multiple){auto& witnesses=(*multiple)[ac];witnesses=buildAccelerationSupport(model_.descriptor,history_,now,l,r,model_.temporal,model_.geometry,model_.inertial);
                const auto combined=intersectAccelerationSupport(model_.descriptor,witnesses,model_.inertial.evidence.artifact_sha256,model_.temporal.evidence.artifact_sha256,model_.geometry,now,intersect_motion_models_);
                if(!combined.available){out.current_planar.error=TransportError::Invalid;return out;}bounds=combined.bounds;
                out.acceleration_premise_count+=witnesses.count;
                for(size_t p=0;p<witnesses.count;++p)for(const auto& source:witnesses.premises[p].evidence){bool seen=false;
                    for(size_t k=0;k<out.original_acceleration_support_count;++k)seen=seen||sameTiming(source,out.original_acceleration_support[k]);
                    if(!seen){if(out.original_acceleration_support_count==out.original_acceleration_support.size())return out;
                        out.original_acceleration_support[out.original_acceleration_support_count++]=source;}}
            }else{const auto raw=history_.closest(1,l,r),att=history_.closest(2,l,r);if(!raw||!att)return out;
                NativeAccelerationObservation proof;
                if(point_acceleration){auto& point=(*point_acceleration)[ac];point=projectImuPointAcceleration(model_.descriptor,*raw,*att,epoch,now,l,r,model_.temporal,model_.geometry,model_.inertial);
                    if(!point.available)return out;
                    proof=point.body_premise;}
                else proof=projectNativeAcceleration(model_.descriptor,*raw,*att,epoch,now,l,r,model_.temporal,model_.geometry,model_.inertial);
                if(!proof.available)return out;
            // Both premises already belong to this model. This is an
            // intersection of hard bounds, not clipping a corrupt velocity.
            if(intersect_motion_models_)for(size_t k=0;k<2;++k){const double limit=model_.geometry.planar_acceleration_bound_mps2;
                proof.acceleration_local_mps2[k]=exposure_detail::intersect(proof.acceleration_local_mps2[k],{-limit,limit});
                if(!geometry_detail::valid(proof.acceleration_local_mps2[k])){out.current_planar.error=TransportError::Invalid;return out;}
                ++out.planar_model_intersections;}
                acceleration[ac]=proof;bounds=proof.acceleration_local_mps2;}
            for(size_t k=0;k<2;++k)out.span_widths.planar_acceleration_mps2=std::max(out.span_widths.planar_acceleration_mps2,bounds[k].upper-bounds[k].lower);
            ++ac;l=r;}
        for(auto l=start;l<end;){const auto r=std::min(end,l+spans_.partition_us);
            if(gc==geometry.size())return out;
            std::array<HistorySample,4> samples{};samples[3]=*flow;
            for(size_t role=0;role<3;++role){const auto sample=history_.closest(role,l,r);if(!sample)return out;samples[role]=*sample;}
            auto v=vertical_.exposure(l,r,now);auto h=vertical_.exposureHeight(l,r,now);
            if(strategy_==IntegratedVerticalStrategy::RangeRateIntersection){const auto derived=rangeSpan(l,r,now);if(!derived.available)return out;
                const auto old_v=v;const auto old_h=h;v.evidence=model_.temporal.evidence;v.profile_revision=model_.descriptor.profile_revision;
                v.source_epoch=epoch;v.clock_domain=model_.descriptor.clock_domain;v.earliest_start_us=l;v.latest_end_us=r;v.local_vertical_velocity_mps=derived.vertical_velocity_mps;
                h.evidence=v.evidence;h.profile_revision=v.profile_revision;h.source_epoch=v.source_epoch;h.clock_domain=v.clock_domain;
                h.geometry_sha256=model_.geometry.evidence.artifact_sha256;h.earliest_start_us=l;h.latest_end_us=r;h.body_height_m=derived.height_m;
                if(geometry_detail::supported(old_v.evidence))v.local_vertical_velocity_mps=exposure_detail::intersect(v.local_vertical_velocity_mps,old_v.local_vertical_velocity_mps);
                if(geometry_detail::supported(old_h.evidence))h.body_height_m=exposure_detail::intersect(h.body_height_m,old_h.body_height_m);
            }
            const auto proof=projectSensorFlowSpan(model_.descriptor,samples,epoch,now,l,r,model_.temporal,model_.geometry,v,h,intersect_motion_models_);
            out.span_error=proof.error;if(!proof.available)return out;
            if(shared_geometry){(*shared_geometry)[gc]=projectSharedBodyFlowSpan(model_.descriptor,samples,epoch,now,l,r,model_.temporal,model_.geometry,v,h);
                if(!(*shared_geometry)[gc].available)return out;}
            if(point_geometry){if(spans_.recenter_point_flow)(*point_geometry)[gc]=projectRecenteredImuPointFlowSpan(model_.descriptor,samples,epoch,now,l,r,model_.temporal,model_.geometry,model_.inertial,v,h);
                else{const auto lever=projectImuLever(model_.descriptor,samples[1],samples[2],epoch,now,l,r,model_.temporal,model_.geometry,model_.inertial,true);
                    (*point_geometry)[gc]=makeImuPointFlowSpan(proof,lever);}
                if(!(*point_geometry)[gc].available)return out;}
            for(const auto x:proof.equation.matrix_rad_per_m)out.span_widths.camera_matrix_per_m=std::max(out.span_widths.camera_matrix_per_m,x.upper-x.lower);
            for(const auto x:proof.equation.offset_radps)out.span_widths.camera_offset_radps=std::max(out.span_widths.camera_offset_radps,x.upper-x.lower);
            out.span_widths.height_m=std::max(out.span_widths.height_m,h.body_height_m.upper-h.body_height_m.lower);
            out.span_widths.vertical_velocity_mps=std::max(out.span_widths.vertical_velocity_mps,v.local_vertical_velocity_mps.upper-v.local_vertical_velocity_mps.lower);
            geometry[gc++]=proof.equation;l=r;}
        ExposureMean identity;identity.available=true;identity.flow=flow->timing;identity.epoch=epoch;
        identity.geometry_sha256=model_.geometry.evidence.artifact_sha256;identity.temporal_sha256=model_.temporal.evidence.artifact_sha256;
        std::array<NativeEnclosure,2> integral{};using namespace geometry_detail;
        for(size_t k=0;k<2;++k){const auto& K=model_.geometry.raw_to_angular_integral;
            integral[k]=Interval{K[k][0],K[k][0]}*Interval{flow->values[0],flow->values[0]}+Interval{K[k][1],K[k][1]}*Interval{flow->values[1],flow->values[1]}+enclose(0,model_.geometry.flow_integral_error_rad[k]);}
        out.geometry_spans=gc;out.acceleration_spans=ac;
        if(multiple)out.current_planar=solveWithAccelerationSupport(model_.descriptor,identity,model_.inertial.evidence.artifact_sha256,model_.geometry,integral,
            std::span<const DeclaredFlowGeometrySpan>{geometry.data(),gc},std::span<const AccelerationSupportSpan>{multiple->data(),ac},now,intersect_motion_models_,contract_linear_system_);
        else out.current_planar=solveIntegratedPointFlow(model_.descriptor,identity,model_.inertial.evidence.artifact_sha256,integral,
            std::span<const DeclaredFlowGeometrySpan>{geometry.data(),gc},std::span<const NativeAccelerationObservation>{acceleration.data(),ac},now,contract_linear_system_);
        if(shared_geometry){out.independent_body_constraint=out.current_planar;
            const auto first=history_.closest(2,start,start),last=history_.closest(2,flow->timing.earliest_end_us,flow->timing.earliest_end_us);
            TransportedVelocity combined;combined.at_us=now;combined.original_flow=identity.flow;
            if(first&&last){std::optional<NativeHeightDifference> height_difference;
                if(spans_.shared_height){height_difference.emplace();const auto range=history_.closest(0,start,end);
                    if(range)*height_difference=projectNativeHeightDifference(model_.descriptor,*range,*first,*last,epoch,now,start,flow->timing.earliest_end_us,
                        flow->timing.latest_end_us-flow->timing.earliest_end_us,model_.temporal,model_.geometry);}
                const auto shared=projectSharedBodyFlowIntegral(model_.descriptor,identity,std::span<const SharedBodyFlowSpan>{shared_geometry->data(),gc},
                    *first,*last,now,model_.temporal,model_.geometry,height_difference?&*height_difference:nullptr);
                out.shared_offset_available=shared.available;out.shared_attitude_endpoints=shared.original_attitude_integral.original_attitude;
                out.shared_offset_integral_rad=shared.equation.angular_integral_rad;out.direct_offset_integral_rad=shared.direct_offset_integral_rad;
                combined=solveWithSharedBodyFlowIntegral(model_.descriptor,identity,model_.inertial.evidence.artifact_sha256,integral,shared,
                    std::span<const NativeAccelerationObservation>{acceleration.data(),ac},now);
                if(spans_.coupled_motion){const auto uncoupled=combined;out.original_motion_integral_rad=uncoupled.algebra_budget.motion;
                    std::array<ImuPointAccelerationSpan,64> point_spans{};std::array<ImuLeverSpan,65> nodes{};
                    std::optional<std::array<ImuPointImpulseSpan,64>> impulses;if(spans_.integrated_impulse)impulses.emplace();
                    for(size_t k=0;k<gc;++k){const auto& g=geometry[k];const auto raw=history_.closest(1,g.start_us,g.end_us),attitude=history_.closest(2,g.start_us,g.end_us);
                        if(raw&&attitude){if(impulses){(*impulses)[k]=projectImuPointImpulse(model_.descriptor,*raw,*attitude,epoch,now,g.start_us,g.end_us,model_.temporal,model_.geometry,model_.inertial);point_spans[k]=(*impulses)[k].original;}
                            else point_spans[k]=projectImuPointAcceleration(model_.descriptor,*raw,*attitude,epoch,now,g.start_us,g.end_us,model_.temporal,model_.geometry,model_.inertial);}}
                    for(size_t k=0;k<=gc;++k){const auto at=k==gc?end:geometry[k].start_us;const auto raw=history_.closest(1,at,at),attitude=history_.closest(2,at,at);
                        if(raw&&attitude)nodes[k]=projectImuLever(model_.descriptor,*raw,*attitude,epoch,now,at,at,model_.temporal,model_.geometry,model_.inertial,true);}
                    const auto motion=projectCoupledBodyMotion(model_.descriptor,identity,model_.inertial.evidence.artifact_sha256,std::span<const SharedBodyFlowSpan>{shared_geometry->data(),gc},
                        std::span<const ImuPointAccelerationSpan>{point_spans.data(),gc},std::span<const ImuLeverSpan>{nodes.data(),gc+1},model_.geometry,now,
                        impulses?std::span<const ImuPointImpulseSpan>{impulses->data(),gc}:std::span<const ImuPointImpulseSpan>{});
                    out.coupled_motion_available=motion.available;out.coupled_motion_passes=motion.passes;out.contracted_body_nodes=motion.contracted_body_nodes;
                    out.inertial_edge_axes=motion.inertial_edge_axes;out.redundant_inertial_edge_axes=motion.redundant_inertial_edge_axes;out.max_inertial_over_body_delta_width=motion.max_inertial_over_body_delta_width;
                    combined=solveWithCoupledBodyMotion(model_.descriptor,identity,model_.inertial.evidence.artifact_sha256,integral,shared,motion,std::span<const NativeAccelerationObservation>{acceleration.data(),ac},now);
                    if(coupled_audit_&&motion.available&&combined.available)coupled_audit_(motion,shared,combined);
                    out.coupled_motion_integral_rad=combined.algebra_budget.motion;
                    if(!uncoupled.available)combined.available=false;
                    if(combined.available)for(size_t k=0;k<2;++k){combined.local_velocity_mps[k]=exposure_detail::intersect(combined.local_velocity_mps[k],uncoupled.local_velocity_mps[k]);
                        if(!geometry_detail::valid(combined.local_velocity_mps[k]))combined.available=false;}}
            }
            if(!out.independent_body_constraint.available)combined.available=false;
            if(combined.available)for(size_t k=0;k<2;++k){combined.local_velocity_mps[k]=exposure_detail::intersect(combined.local_velocity_mps[k],out.independent_body_constraint.local_velocity_mps[k]);
                if(!geometry_detail::valid(combined.local_velocity_mps[k]))combined.available=false;}
            if(!combined.available)combined.error=TransportError::Invalid;
            out.current_planar=combined;}
        if(point_acceleration){out.independent_body_constraint=out.current_planar;
            out.imu_point_velocity=solveImuPointFlow(model_.descriptor,identity,model_.inertial.evidence.artifact_sha256,integral,
                std::span<const ImuPointFlowSpan>{point_geometry->data(),gc},std::span<const ImuPointAccelerationSpan>{point_acceleration->data(),ac},now,contract_linear_system_);
            const auto raw=history_.closest(1,now,now),attitude=history_.closest(2,now,now);
            if(raw&&attitude)out.imu_to_body=projectImuLever(model_.descriptor,*raw,*attitude,epoch,now,now,now,model_.temporal,model_.geometry,model_.inertial,true);
            // Both independently valid constraints are mandatory. A failed
            // point solve/conversion is unavailable, never a hidden fallback.
            out.current_planar=chassisVelocityFromImuPoint(model_.descriptor,out.imu_point_velocity,out.imu_to_body,out.independent_body_constraint,now);}
        // Deliberately do not fill the old exposure-MEAN flow field with this
        // CURRENT velocity. A consumer must choose the new semantics explicitly.
        result.flow_sequence=flow->timing.sequence;result.new_flow_evidence=out.current_planar.available&&result.flow_sequence!=last_flow_;
        if(out.current_planar.available)last_flow_=result.flow_sequence;
        return out;
    }
private:
    RangeKinematicSpan rangeSpan(uint64_t start,uint64_t end,uint64_t now)const{
        std::array<HistorySample,3> samples{};for(size_t k=0;k<3;++k){const auto sample=history_.closest(k,start,end);if(!sample)return {};samples[k]=*sample;}
        return projectRangeKinematics(model_.descriptor,samples,model_.descriptor.source_epoch,now,start,end,model_.temporal,model_.geometry,intersect_motion_models_);
    }
    const NativeEstimatorModel model_;const IntegratedVerticalStrategy strategy_;const bool intersect_motion_models_,reuse_same_time_,contract_linear_system_;const IntegratedSpanPolicy spans_;NativeHistory<32> history_;NativeVerticalProvider vertical_;
    uint64_t origin_{},last_now_{},last_flow_{};bool faulted_{};
    std::optional<IntegratedEstimatorView> cached_{};uint64_t cached_time_{},cached_revision_{};
    CoupledMotionAudit coupled_audit_{};
};
} // namespace practical_native::experimental
