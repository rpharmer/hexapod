#pragma once
// E21 TEST-LOCAL: an additional measurement, not a reinterpretation of raw
// acceleration. No runtime/worker/configuration entry point exists.
#include "native_force_exposure.hpp"
#include "native_shared_gyro_flow.hpp"
#include <vector>

namespace practical_native::experimental {
struct ForceExposureCell {
    SpecificForceExposure exposure{};
    HistorySample raw_start{},attitude_start{},raw_end{},attitude_end{};
    SharedBodyFlowSpan geometry{};
};
struct BodyExposureIncrement {
    ImuVelocityIncrement measured{};
    ImuPointImpulseSpan raw{};
    ImuLeverSpan first{},last{};
    std::array<NativeEnclosure,2> body_delta_mps{};
    bool available{};
    static constexpr MotionPoint point=MotionPoint::BodyOrigin;
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
inline BodyExposureIncrement projectBodyExposureIncrement(const ForceExposureContract& c,
    const ForceExposureCell& cell,const NativeEstimatorModel& m,uint64_t now){
    using namespace geometry_detail;using namespace exposure_detail;
    BodyExposureIncrement out;const auto& p=cell.exposure;const auto& d=m.descriptor;
    if(!std::isfinite(m.geometry.planar_acceleration_bound_mps2)||m.geometry.planar_acceleration_bound_mps2<0)return out;
    out.measured=projectForceExposure(c,p,cell.attitude_start,m,now);
    if(!out.measured.available)return out;
    out.raw=projectImuPointImpulse(d,cell.raw_start,cell.attitude_start,d.source_epoch,now,p.start_us,p.end_us,m.temporal,m.geometry,m.inertial);
    out.first=projectImuLever(d,cell.raw_start,cell.attitude_start,d.source_epoch,now,p.start_us,p.start_us,m.temporal,m.geometry,m.inertial,true);
    out.last=projectImuLever(d,cell.raw_end,cell.attitude_end,d.source_epoch,now,p.end_us,p.end_us,m.temporal,m.geometry,m.inertial,true);
    if(!out.raw.available||!out.first.available||!out.last.available)return out;
    const auto dt=seconds(p.end_us-p.start_us);
    for(size_t axis=0;axis<2;++axis){
        // Same physical constraints, intersected without independence or
        // averaging assumptions. Never apply a chassis cap to IMU force.
        const auto imu=intersect(out.measured.local_delta_velocity_mps[axis],out.raw.delta_velocity_mps[axis]);
        const auto a=intersect(out.raw.original.body_premise.acceleration_local_mps2[axis],
            {-m.geometry.planar_acceleration_bound_mps2,m.geometry.planar_acceleration_bound_mps2});
        out.body_delta_mps[axis]=intersect(imu-out.last.local_velocity_mps[axis]+out.first.local_velocity_mps[axis],a*dt);
        if(!valid(imu)||!valid(a)||!valid(out.body_delta_mps[axis]))return out;
    }
    out.available=true;return out;
}
struct ForceExposureFlowResult {
    std::vector<BodyExposureIncrement> original{};
    std::vector<NativeAccelerationObservation> original_after{};
    SharedBodyFlowIntegral original_offset{};
    DeclaredBodyFlowMotionIntegral motion{};
    TransportedVelocity instantaneous{},with_exposure{};
    bool available{};
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
inline ForceExposureFlowResult solveForceExposureFlow(const NativeEstimatorModel& m,const ForceExposureContract& contract,
    const ExposureMean& identity,const std::array<NativeEnclosure,2>& angle,
    std::span<const ForceExposureCell> cells,std::span<const NativeAccelerationObservation> after,uint64_t now){
    using namespace geometry_detail;using namespace exposure_detail;
    ForceExposureFlowResult out;const auto& d=m.descriptor;
    if(!validForceExposureContract(contract,m)||!identity.available||cells.empty()||cells.size()>64||
        !nativeStamp(d,identity.flow,3,identity.epoch,now)||identity.flow.earliest_end_us!=identity.flow.latest_end_us||
        !identity.flow.integration_us||identity.flow.integration_us>=identity.flow.earliest_end_us||
        identity.geometry_sha256!=m.geometry.evidence.artifact_sha256||identity.temporal_sha256!=m.temporal.evidence.artifact_sha256||
        !std::isfinite(m.geometry.planar_acceleration_bound_mps2)||m.geometry.planar_acceleration_bound_mps2<0)return out;
    const auto start=identity.flow.latest_end_us-identity.flow.integration_us,end=identity.flow.latest_end_us;
    std::vector<DeclaredFlowGeometrySpan> geometry;std::vector<NativeAccelerationObservation> acceleration;
    std::vector<std::array<Interval,2>> a(cells.size()),x(cells.size()+1);
    ForceExposureSession session(contract,m);uint64_t cursor=start;
    std::vector<SharedBodyFlowSpan> shared_geometry;
    for(size_t k=0;k<cells.size();++k){const auto& cell=cells[k];const auto& g=cell.geometry.body;
        if(cell.exposure.start_us!=cursor||cell.exposure.end_us>end||!g.available||g.error!=GeometryError::None||
            !g.evaluated_us||g.evaluated_us>now||g.equation.start_us!=cursor||g.equation.end_us!=cell.exposure.end_us||
            g.equation.geometry_sha256!=identity.geometry_sha256||g.equation.temporal_sha256!=identity.temporal_sha256||
            !sameTiming(g.original_support[3],identity.flow)||!sameTiming(g.original_support[1],cell.raw_start.timing)||
            !sameTiming(g.original_support[2],cell.attitude_start.timing)||!validSharedBodyFlowSpan(d,cell.geometry,identity,now))return out;
        for(size_t role=0;role<4;++role)if(!nativeStamp(d,g.original_support[role],role,identity.epoch,now)||
            now-g.original_support[role].earliest_end_us>(role==0?150000:50000))return out;
        // Adjacent endpoints are the SAME evidence, not independently chosen
        // copies with identical timestamps but different values.
        if(k&&(!sameSample(cells[k-1].raw_end,cell.raw_start)||!sameSample(cells[k-1].attitude_end,cell.attitude_start)))return out;
        if(!session.process(cell.exposure,cell.attitude_start,now).available)return out;
        auto p=projectBodyExposureIncrement(contract,cell,m,now);if(!p.available)return out;
        for(size_t axis=0;axis<2;++axis){a[k][axis]=intersect(p.raw.original.body_premise.acceleration_local_mps2[axis],
            {-m.geometry.planar_acceleration_bound_mps2,m.geometry.planar_acceleration_bound_mps2});if(!valid(a[k][axis]))return out;}
        auto numerical=p.raw.original.body_premise;
        for(size_t axis=0;axis<2;++axis)numerical.acceleration_local_mps2[axis]=a[k][axis];
        acceleration.push_back(numerical);geometry.push_back(g.equation);shared_geometry.push_back(cell.geometry);out.original.push_back(p);cursor=cell.exposure.end_us;
    }
    if(cursor!=end)return out;
    // No gap or partial exposure is integrated implicitly. The existing
    // transport validator also validates the complete end-to-query support.
    for(const auto& p:after){if(p.earliest_us!=cursor||p.latest_us<=cursor||p.latest_us>now)return out;
        out.original_after.push_back(p);auto numerical=p;
        for(size_t axis=0;axis<2;++axis){numerical.acceleration_local_mps2[axis]=intersect(p.acceleration_local_mps2[axis],
            {-m.geometry.planar_acceleration_bound_mps2,m.geometry.planar_acceleration_bound_mps2});
            if(!valid(numerical.acceleration_local_mps2[axis]))return out;}
        acceleration.push_back(numerical);cursor=p.latest_us;}
    if(cursor!=now)return out;
    out.original_offset=projectSharedBodyFlowIntegral(d,identity,shared_geometry,cells.front().attitude_start,cells.back().attitude_end,now,m.temporal,m.geometry);
    if(!out.original_offset.available)return out;
    for(size_t k=cells.size();k-->0;)for(size_t axis=0;axis<2;++axis)x[k][axis]=x[k+1][axis]-out.original[k].body_delta_mps[axis];
    auto& motion=out.motion;motion.original_flow=identity.flow;motion.epoch=identity.epoch;motion.evaluated_us=now;
    motion.geometry_sha256=identity.geometry_sha256;motion.temporal_sha256=identity.temporal_sha256;motion.inertial_sha256=m.inertial.evidence.artifact_sha256;
    for(size_t k=0;k<cells.size();++k){const auto dt=seconds(cells[k].exposure.end_us-cells[k].exposure.start_us);
        std::array<Interval,2> integral{},point{};
        for(size_t axis=0;axis<2;++axis){
            const auto bounds=a[k][axis];const double mid=center(bounds);
            const auto radius=enclose(0,std::max(std::abs((bounds-Interval{mid,mid}).lower),std::abs((bounds-Interval{mid,mid}).upper)));
            // Peano identity: integral(v)-h*(v0+v1)/2 =
            // integral((h/2-s)*a(s))ds. Constant acceleration cancels;
            // integral|h/2-s|ds=h^2/4. No sampled quadrature certificate.
            integral[axis]=(x[k][axis]+x[k+1][axis])*dt/Interval{2,2}+radius*dt*dt/Interval{4,4};
            integral[axis]=intersect(integral[axis],intersect(x[k][axis]*dt+bounds*dt*dt/Interval{2,2},x[k+1][axis]*dt-bounds*dt*dt/Interval{2,2}));
            point[axis]=intersect(x[k][axis]+bounds*Interval{0,dt.upper},x[k+1][axis]-bounds*Interval{0,dt.upper});
            if(!valid(integral[axis])||!valid(point[axis]))return out;
        }
        for(size_t row=0;row<2;++row)for(size_t axis=0;axis<2;++axis){const auto A=geometry[k].matrix_rad_per_m[2*row+axis];
            if(!valid(A))return out;
            const Interval anchor{center(A),center(A)};
            // Changing A(t) cannot be pulled outside the motion integral.
            motion.angular_integral_rad[row]=motion.angular_integral_rad[row]-anchor*integral[axis]-(A-anchor)*point[axis]*dt;}
    }
    motion.available=true;
    out.instantaneous=solveWithSharedBodyFlowIntegral(d,identity,m.inertial.evidence.artifact_sha256,angle,out.original_offset,acceleration,now);
    out.with_exposure=solveWithSharedBodyFlowIntegral(d,identity,m.inertial.evidence.artifact_sha256,angle,out.original_offset,acceleration,now,&motion);
    if(!out.instantaneous.available||!out.with_exposure.available)return out;
    for(size_t axis=0;axis<2;++axis){out.with_exposure.local_velocity_mps[axis]=intersect(out.with_exposure.local_velocity_mps[axis],out.instantaneous.local_velocity_mps[axis]);
        if(!valid(out.with_exposure.local_velocity_mps[axis]))return out;}
    out.available=true;return out;
}
} // namespace practical_native::experimental
