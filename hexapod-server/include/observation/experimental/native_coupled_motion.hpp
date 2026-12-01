#pragma once
// Test-local coupled increment constraints, not a new point estimate. Body
// and IMU acceleration bounds belong to DIFFERENT physical points. Only the
// rigid lever identity relates them. No body cap is applied to IMU force.
#include "native_imu_point.hpp"
#include "native_shared_gyro_flow.hpp"

namespace practical_native::experimental {
struct CoupledBodyMotionIntegral {
    DeclaredBodyFlowMotionIntegral equation{};
    std::array<SharedBodyFlowSpan,64> original_geometry{};
    std::array<ImuPointAccelerationSpan,64> original_acceleration{};
    std::array<ImuLeverSpan,65> original_levers{};
    std::optional<std::array<ImuPointImpulseSpan,64>> original_impulses{};
    size_t count{},passes{},contracted_body_nodes{};
    size_t inertial_edge_axes{},redundant_inertial_edge_axes{};
    double max_inertial_over_body_delta_width{};
    double original_body_acceleration_cap_mps2{};
    std::array<std::array<NativeEnclosure,2>,65> body_increment{},imu_increment{},lever_velocity{};
    bool available{},requires_impulses{};
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
inline bool validCoupledPremises(const Descriptor& d,const ExposureMean& identity,const Hash& inertial,
    std::span<const SharedBodyFlowSpan> geometry,std::span<const ImuPointAccelerationSpan> acceleration,
    std::span<const ImuLeverSpan> levers,uint64_t now){
    using namespace geometry_detail;
    if(!identity.available||!nativeStamp(d,identity.flow,3,identity.epoch,now)||!identity.flow.integration_us||identity.flow.earliest_end_us<=identity.flow.integration_us||
        geometry.empty()||geometry.size()>64||geometry.size()!=acceleration.size()||levers.size()!=geometry.size()+1)return false;
    uint64_t cursor=identity.flow.earliest_end_us-identity.flow.integration_us;
    if(identity.flow.latest_end_us>now||now-cursor>50000)return false;
    for(size_t k=0;k<geometry.size();++k){const auto& g=geometry[k];const auto& a=acceleration[k];
        if(!validSharedBodyFlowSpan(d,g,identity,now)||g.body.equation.start_us!=cursor||g.body.equation.end_us<=cursor||g.body.equation.end_us>identity.flow.latest_end_us||
            !a.available||a.error!=PhysicalError::None||!imu_point_detail::validSource(d,a.body_premise,identity.geometry_sha256,identity.temporal_sha256,inertial,now)||
            a.body_premise.earliest_us!=cursor||a.body_premise.latest_us!=g.body.equation.end_us)return false;
        for(const auto x:a.imu_acceleration_mps2)if(!valid(x))return false;
        for(const auto x:g.body.equation.matrix_rad_per_m)if(!valid(x))return false;
        cursor=g.body.equation.end_us;
    }
    if(cursor!=identity.flow.latest_end_us)return false;
    for(size_t k=0;k<levers.size();++k){const auto& p=levers[k];const auto time=k==geometry.size()?cursor:geometry[k].body.equation.start_us;
        if(!p.available||p.error!=PhysicalError::None||!imu_point_detail::validSource(d,p.source,identity.geometry_sha256,identity.temporal_sha256,inertial,now,true)||p.source.earliest_us!=time||p.source.latest_us!=time)return false;
        for(const auto x:p.local_velocity_mps)if(!valid(x))return false;}
    return true;
}
inline CoupledBodyMotionIntegral projectCoupledBodyMotion(const Descriptor& d,const ExposureMean& identity,const Hash& inertial,
    std::span<const SharedBodyFlowSpan> geometry,std::span<const ImuPointAccelerationSpan> acceleration,
    std::span<const ImuLeverSpan> levers,const NativeGeometryProfile& model,uint64_t now,std::span<const ImuPointImpulseSpan> impulses={}){
    using namespace geometry_detail;using namespace exposure_detail;CoupledBodyMotionIntegral out;
    auto& equation=out.equation;equation.original_flow=identity.flow;equation.epoch=identity.epoch;equation.evaluated_us=now;
    equation.geometry_sha256=identity.geometry_sha256;equation.temporal_sha256=identity.temporal_sha256;equation.inertial_sha256=inertial;
    if(!physical_detail::modelIdentity(d,model,NativeOutput::PlanarVelocity)||!supported(model.evidence)||model.evidence.artifact_sha256!=identity.geometry_sha256||
        !std::isfinite(model.planar_acceleration_bound_mps2)||model.planar_acceleration_bound_mps2<0||!validCoupledPremises(d,identity,inertial,geometry,acceleration,levers,now))return out;
    const size_t n=geometry.size();out.count=n;out.original_body_acceleration_cap_mps2=model.planar_acceleration_bound_mps2;
    if(!impulses.empty()){if(impulses.size()!=n)return out;out.original_impulses.emplace();out.requires_impulses=true;
        for(size_t k=0;k<n;++k){const auto& p=impulses[k];
            if(!p.available||!p.original.available||p.original.error!=PhysicalError::None||!imu_point_detail::validSource(d,p.original.body_premise,identity.geometry_sha256,identity.temporal_sha256,inertial,now)||
                p.original.body_premise.earliest_us!=acceleration[k].body_premise.earliest_us||p.original.body_premise.latest_us!=acceleration[k].body_premise.latest_us)return out;
            for(size_t role=0;role<2;++role)if(!sameTiming(p.original.body_premise.evidence[role],acceleration[k].body_premise.evidence[role]))return out;
            for(const auto x:p.delta_velocity_mps)if(!valid(x))return out;
            for(const auto x:p.original.imu_acceleration_mps2)if(!valid(x))return out;
            (*out.original_impulses)[k]=p;}}
    std::array<std::array<Interval,2>,64> body_a{},body_delta{},imu_delta{};
    for(size_t k=0;k<n;++k){out.original_geometry[k]=geometry[k];out.original_acceleration[k]=acceleration[k];
        const auto dt=seconds(geometry[k].body.equation.end_us-geometry[k].body.equation.start_us);
        for(size_t axis=0;axis<2;++axis){body_a[k][axis]=intersect(acceleration[k].body_premise.acceleration_local_mps2[axis],{-model.planar_acceleration_bound_mps2,model.planar_acceleration_bound_mps2});
            if(!valid(body_a[k][axis]))return out;
            body_delta[k][axis]=body_a[k][axis]*dt;imu_delta[k][axis]=acceleration[k].imu_acceleration_mps2[axis]*dt;
            if(!impulses.empty())imu_delta[k][axis]=intersect(imu_delta[k][axis],impulses[k].delta_velocity_mps[axis]);
            if(!valid(imu_delta[k][axis]))return out;}}
    for(size_t k=0;k<=n;++k){out.original_levers[k]=levers[k];for(size_t axis=0;axis<2;++axis)out.lever_velocity[k][axis]=levers[k].local_velocity_mps[axis];}
    for(size_t k=0;k<n;++k)for(size_t axis=0;axis<2;++axis){const auto candidate=body_delta[k][axis]+out.lever_velocity[k+1][axis]-out.lever_velocity[k][axis];
        ++out.inertial_edge_axes;out.redundant_inertial_edge_axes+=imu_delta[k][axis].lower<=candidate.lower&&imu_delta[k][axis].upper>=candidate.upper;
        const double width=body_delta[k][axis].upper-body_delta[k][axis].lower;
        if(width>0)out.max_inertial_over_body_delta_width=std::max(out.max_inertial_over_body_delta_width,(imu_delta[k][axis].upper-imu_delta[k][axis].lower)/width);}
    // x_i=v_B(t_i)-v_B(e_hi), y_i=v_I(t_i)-v_I(e_hi).
    // x_n=y_n=0. Every node retains y_i=x_i+ell_i-ell_n.
    for(size_t k=n;k-->0;)for(size_t axis=0;axis<2;++axis)out.body_increment[k][axis]=out.body_increment[k+1][axis]-body_delta[k][axis];
    const auto original_body=out.body_increment;
    for(size_t k=0;k<n;++k)for(size_t axis=0;axis<2;++axis)out.imu_increment[k][axis]=out.body_increment[k][axis]+out.lever_velocity[k][axis]-out.lever_velocity[n][axis];
    const auto narrow=[](Interval& target,Interval constraint){target=intersect(target,constraint);return valid(target);};
    // A finite number of interval-consistency passes still gives valid outer
    // sets. Failure to reach a fixed point is not authority to drop a premise.
    for(unsigned pass=0;pass<16;++pass){++out.passes;
        for(size_t axis=0;axis<2;++axis){
            for(size_t k=0;k<n;++k){auto& x=out.body_increment[k][axis];auto& y=out.imu_increment[k][axis];auto& ell=out.lever_velocity[k][axis];auto& last=out.lever_velocity[n][axis];
                if(!narrow(x,y-ell+last)||!narrow(y,x+ell-last)||!narrow(ell,y-x+last)||!narrow(last,ell-y+x))return out;}
            for(size_t k=0;k<n;++k){if(!narrow(out.body_increment[k+1][axis],out.body_increment[k][axis]+body_delta[k][axis])||
                !narrow(out.imu_increment[k+1][axis],out.imu_increment[k][axis]+imu_delta[k][axis]))return out;}
            for(size_t k=n;k-->0;){if(!narrow(out.body_increment[k][axis],out.body_increment[k+1][axis]-body_delta[k][axis])||
                !narrow(out.imu_increment[k][axis],out.imu_increment[k+1][axis]-imu_delta[k][axis]))return out;}
        }
    }
    for(size_t k=0;k<n;++k)for(size_t axis=0;axis<2;++axis)out.contracted_body_nodes+=out.body_increment[k][axis].lower>original_body[k][axis].lower||out.body_increment[k][axis].upper<original_body[k][axis].upper;
    const auto elo=identity.flow.earliest_end_us,ehi=identity.flow.latest_end_us,shi=ehi-identity.flow.integration_us;
    std::array<Interval,2> exposure_end_increment{},integrated_Ax{};std::array<Interval,4> integrated_A{};
    // x(e)=-integral_e^e_hi a_B. Preserve the union over every allowed e.
    for(size_t k=0;k<n;++k){const auto& g=geometry[k].body.equation;const auto l=std::max(g.start_us,elo),r=std::min(g.end_us,ehi);
        if(r>l)for(size_t axis=0;axis<2;++axis)exposure_end_increment[axis]=exposure_end_increment[axis]-body_a[k][axis]*Interval{0,seconds(r-l).upper};}
    for(size_t k=0;k<n;++k){const auto& g=geometry[k].body.equation;const auto dt=seconds(g.end_us-g.start_us),dt2=dt*dt/Interval{2,2};
        const auto l=std::max(g.start_us,shi),r=std::min(g.end_us,elo);const Interval length{r>l?seconds(r-l).lower:0,dt.upper};
        const bool full=g.start_us>=shi&&g.end_us<=elo;std::array<Interval,2> point{},integral{};
        for(size_t axis=0;axis<2;++axis){point[axis]=intersect(out.body_increment[k][axis]+body_a[k][axis]*Interval{0,dt.upper},out.body_increment[k+1][axis]-body_a[k][axis]*Interval{0,dt.upper});
            integral[axis]=full?intersect(out.body_increment[k][axis]*dt+body_a[k][axis]*dt2,out.body_increment[k+1][axis]*dt-body_a[k][axis]*dt2):point[axis]*length;
            if(!valid(point[axis])||!valid(integral[axis]))return out;}
        for(size_t row=0;row<2;++row)for(size_t axis=0;axis<2;++axis){const auto a=g.matrix_rad_per_m[2*row+axis];const double mid=center(a);const Interval reference{mid,mid};
            integrated_A[2*row+axis]=integrated_A[2*row+axis]+a*length;
            // Integral A*x != box(A)*integral(x) when x changes sign. The
            // changing-matrix remainder is mandatory, even on full spans.
            integrated_Ax[row]=integrated_Ax[row]+reference*integral[axis]+(a-reference)*point[axis]*length;}
    }
    for(size_t row=0;row<2;++row){equation.angular_integral_rad[row]=integrated_A[2*row]*exposure_end_increment[0]+integrated_A[2*row+1]*exposure_end_increment[1]-integrated_Ax[row];
        if(!valid(equation.angular_integral_rad[row]))return out;}
    equation.available=true;out.available=true;return out;
}
inline TransportedVelocity solveWithCoupledBodyMotion(const Descriptor& d,const ExposureMean& identity,const Hash& inertial,
    const std::array<NativeEnclosure,2>& angle,const SharedBodyFlowIntegral& offset,const CoupledBodyMotionIntegral& motion,
    std::span<const NativeAccelerationObservation> acceleration,uint64_t now){
    TransportedVelocity invalid;invalid.at_us=now;invalid.original_flow=identity.flow;
    if(!motion.available||motion.requires_impulses!=motion.original_impulses.has_value()||!motion.equation.available||motion.count==0||motion.count>64||motion.passes!=16||
        !std::isfinite(motion.original_body_acceleration_cap_mps2)||motion.original_body_acceleration_cap_mps2<0||
        !validCoupledPremises(d,identity,inertial,std::span<const SharedBodyFlowSpan>{motion.original_geometry.data(),motion.count},
            std::span<const ImuPointAccelerationSpan>{motion.original_acceleration.data(),motion.count},std::span<const ImuLeverSpan>{motion.original_levers.data(),motion.count+1},now))return invalid;
    for(size_t k=0;k<=motion.count;++k)for(size_t axis=0;axis<2;++axis)if(!geometry_detail::valid(motion.body_increment[k][axis])||
        !geometry_detail::valid(motion.imu_increment[k][axis])||!geometry_detail::valid(motion.lever_velocity[k][axis]))return invalid;
    if(motion.original_impulses)for(size_t k=0;k<motion.count;++k){const auto& p=(*motion.original_impulses)[k];const auto& a=motion.original_acceleration[k];
        if(!p.available||!p.original.available||p.original.error!=PhysicalError::None||!imu_point_detail::validSource(d,p.original.body_premise,identity.geometry_sha256,identity.temporal_sha256,inertial,now)||
            p.original.body_premise.earliest_us!=a.body_premise.earliest_us||p.original.body_premise.latest_us!=a.body_premise.latest_us)return invalid;
        for(size_t role=0;role<2;++role)if(!sameTiming(p.original.body_premise.evidence[role],a.body_premise.evidence[role]))return invalid;
        for(const auto x:p.delta_velocity_mps)if(!geometry_detail::valid(x))return invalid;
        for(const auto x:p.original.imu_acceleration_mps2)if(!geometry_detail::valid(x))return invalid;}
    return solveWithSharedBodyFlowIntegral(d,identity,inertial,angle,offset,acceleration,now,&motion.equation);
}
} // namespace practical_native::experimental
