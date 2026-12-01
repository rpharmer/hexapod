#pragma once
// D4 bounded-acquisition-time DEVELOPMENT component. Not selected by any app,
// worker or frozen observer. A mean flow velocity is NOT an endpoint velocity.
// Input acceleration proofs are full-span outer bounds; shared uncertainty is
// retained by interval sums, never reduced as if the samples were independent.
#include "observation/native_physical_observations.hpp"
#include <span>

namespace practical_native::experimental {
struct ExposureMean {
    std::array<NativeEnclosure,2> local_velocity_mps{};
    hexapod_bridge::timing::Evidence flow{};
    Hash geometry_sha256{},temporal_sha256{};
    uint64_t epoch{};
    bool available{};
};
enum class TransportError:uint8_t {None,MissingModel,Identity,UncertainAcquisition,Stale,Invalid,MissingSpan};
struct IntegratedFlowBudget {
    std::array<NativeEnclosure,4> matrix{};
    std::array<NativeEnclosure,2> angle{},offset{},motion{},after{};
    bool available{};
    static constexpr bool diagnostic_only=true,control_authority=false;
};
struct TransportedVelocity {
    std::array<NativeEnclosure,2> local_velocity_mps{},increment_mps{};
    hexapod_bridge::timing::Evidence original_flow{};
    uint64_t at_us{},exposure_start_us{};
    TransportError error{TransportError::Invalid};bool available{};
    IntegratedFlowBudget algebra_budget{};
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
inline TransportedVelocity transportExposure(const Descriptor& descriptor,const ExposureMean& mean,
    const Hash& inertial_hash,std::span<const NativeAccelerationObservation> spans,uint64_t now){
    using namespace geometry_detail;TransportedVelocity out;out.original_flow=mean.flow;out.at_us=now;
    const auto reject=[&](TransportError error){out.error=error;return out;};
    if(!mean.available||!nonzero(mean.geometry_sha256)||!nonzero(mean.temporal_sha256)||!nonzero(inertial_hash)||
       !assessNativeOutput(descriptor,NativeOutput::PlanarVelocity).prerequisites_supported)return reject(TransportError::MissingModel);
    if(!nativeStamp(descriptor,mean.flow,3,mean.epoch,now))return reject(TransportError::Identity);
    const uint64_t end=mean.flow.latest_end_us,duration=mean.flow.integration_us;
    if(!duration||mean.flow.earliest_end_us<=duration||end>now)return reject(TransportError::Invalid);
    const uint64_t start=mean.flow.earliest_end_us-duration;out.exposure_start_us=start;
    if(now-start>50000)return reject(TransportError::Stale);
    if(spans.empty()||spans.size()>64)return reject(TransportError::MissingSpan);
    for(const auto v:mean.local_velocity_mps)if(!valid(v))return reject(TransportError::Invalid);
    uint64_t cursor=start,previous_end=0;
    for(const auto& proof:spans){
        if(!proof.available||proof.error!=PhysicalError::None||proof.epoch!=mean.epoch||
           proof.inertial_sha256!=inertial_hash||proof.geometry_sha256!=mean.geometry_sha256||proof.temporal_sha256!=mean.temporal_sha256||
           !proof.evaluated_us||proof.evaluated_us>now)return reject(TransportError::Identity);
        for(size_t role=0;role<2;++role)if(!nativeStamp(descriptor,proof.evidence[role],role+1,proof.epoch,now)||
            now-proof.evidence[role].earliest_end_us>50000)return reject(TransportError::Stale);
        if(!proof.earliest_us||proof.latest_us<=proof.earliest_us||proof.latest_us>now||
           (previous_end&&proof.earliest_us!=previous_end))return reject(TransportError::MissingSpan);
        previous_end=proof.latest_us;
        for(const auto a:proof.acceleration_local_mps2)if(!valid(a))return reject(TransportError::Invalid);
        const auto l=std::max(start,proof.earliest_us),r=std::min(now,proof.latest_us);
        if(r<=l)continue;
        if(l!=cursor)return reject(TransportError::MissingSpan);
        // v(now)-mean[v(s..e)] = integral_s^e (u-s)/(e-s)*a(u)du
        //                         + integral_e^now a(u)du.
        // The nonnegative weight admits outer interval integration with no
        // distribution/independence assumption. Integer differences precede
        // floating arithmetic, so large absolute clocks lose no microseconds.
        const auto integralWeight=[&](uint64_t exposure_end){const uint64_t exposure_start=exposure_end-duration;Interval weight{};
            const auto from=std::max(l,exposure_start),to=std::min(r,exposure_end);
            if(from<to){const Interval width{double(to-from),double(to-from)};
                const Interval sum{double((to-exposure_start)+(from-exposure_start)),double((to-exposure_start)+(from-exposure_start))};
                const Interval divisor{double(2*duration),double(2*duration)};
                weight=weight+width*sum/divisor/Interval{1000000,1000000};}
            if(r>exposure_end){const double us=double(r-std::max(l,exposure_end));weight=weight+Interval{us,us}/Interval{1000000,1000000};}
            return weight;};
        // w(u;e)=clamp((u-(e-T))/T,0,1) is monotone DECREASING in e.
        // These endpoint integrals enclose every acquisition time in the
        // original interval. No midpoint selection or hypothesis is dropped.
        const auto minimum=integralWeight(mean.flow.latest_end_us),maximum=integralWeight(mean.flow.earliest_end_us);
        const Interval weight{std::max(0.,minimum.lower),std::max(0.,maximum.upper)};
        for(size_t k=0;k<2;++k)out.increment_mps[k]=out.increment_mps[k]+proof.acceleration_local_mps2[k]*weight;
        cursor=r;
    }
    if(cursor!=now)return reject(TransportError::MissingSpan);
    for(size_t k=0;k<2;++k){out.local_velocity_mps[k]=mean.local_velocity_mps[k]+out.increment_mps[k];
        if(!valid(out.local_velocity_mps[k]))return reject(TransportError::Invalid);}
    out.available=true;out.error=TransportError::None;return out;
}

// Test-only proof boundary for time-local camera geometry. Each A/c interval
// must enclose the ENTIRE indicated span in the SAME local gravity frame:
// image_rate(t)=A(t)*planar_velocity(t)+c(t). No physical producer is supplied
// here; a point attitude/height at one instant is not such a proof.
struct DeclaredFlowGeometrySpan {
    std::array<NativeEnclosure,4> matrix_rad_per_m{};
    std::array<NativeEnclosure,2> offset_radps{};
    Hash geometry_sha256{},temporal_sha256{};
    uint64_t start_us{},end_us{};
};
// A WHOLE-exposure body-origin camera offset, not a pointwise offset/rate.
// Source factories must retain/validate their premises before this numerical
// boundary. Every allowed exposure endpoint must be enclosed by this value.
struct DeclaredBodyFlowOffsetIntegral {
    std::array<NativeEnclosure,2> angular_integral_rad{};
    hexapod_bridge::timing::Evidence original_flow{};
    Hash geometry_sha256{},temporal_sha256{};
    uint64_t epoch{},evaluated_us{};bool available{};
};
// Distinct whole-exposure BODY motion term H=integral A(t)*(v(e)-v(t))dt.
// Not an acceleration sample, offset, IMU-point state or current velocity.
struct DeclaredBodyFlowMotionIntegral {
    std::array<NativeEnclosure,2> angular_integral_rad{};
    hexapod_bridge::timing::Evidence original_flow{};
    Hash geometry_sha256{},temporal_sha256{},inertial_sha256{};
    uint64_t epoch{},evaluated_us{};bool available{};
};
namespace exposure_detail {
using namespace geometry_detail;
inline Interval seconds(uint64_t us){return Interval{double(us),double(us)}/Interval{1000000,1000000};}
inline Interval intersect(Interval a,Interval b){return {std::max(a.lower,b.lower),std::min(a.upper,b.upper)};}
inline double center(Interval x){return x.lower*.5+x.upper*.5;}
// A numerical contractor, not a point estimate or independent-error model.
// Every actual A*x=b in the original box also solves (R*A)*x=R*b for
// this constant nonsingular R. Each row intersection therefore preserves it.
inline std::array<Interval,2> contractLinearSystem(const std::array<Interval,4>& A,const std::array<Interval,2>& b,std::array<Interval,2> x){
    std::array<double,4> mid{};for(size_t k=0;k<4;++k){if(!valid(A[k]))return x;mid[k]=center(A[k]);}
    const double det=mid[0]*mid[3]-mid[1]*mid[2];if(!std::isfinite(det)||det==0)return x;
    const std::array<double,4> R{mid[3]/det,-mid[1]/det,-mid[2]/det,mid[0]/det};
    for(const auto value:R)if(!std::isfinite(value))return x;
    // A floating inverse need not be the exact inverse. It only needs to be
    // nonsingular; even a singular R gives necessary (weaker) equations.
    std::array<Interval,4> B{};std::array<Interval,2> c{};
    for(size_t i=0;i<2;++i)for(size_t k=0;k<2;++k){const Interval r{R[2*i+k],R[2*i+k]};c[i]=c[i]+r*b[k];
        for(size_t j=0;j<2;++j)B[2*i+j]=B[2*i+j]+r*A[2*k+j];}
    for(unsigned pass=0;pass<8;++pass)for(size_t i=0;i<2;++i){const auto diagonal=B[2*i+i];
        if(!valid(diagonal)||(diagonal.lower<=0&&diagonal.upper>=0))continue;
        const size_t other=1-i;const auto row=(c[i]-B[2*i+other]*x[other])/diagonal;
        if(valid(row))x[i]=intersect(x[i],row);
        if(!valid(x[i]))return x;
    }
    return x;
}
// Area of {(t,u): l<=t<=r, a<=u<=b, t<=u<=end}; units seconds^2.
inline Interval area(uint64_t l,uint64_t r,uint64_t a,uint64_t b,uint64_t end){
    if(r<=l)return {};
    const auto from=std::max(a,l),to=std::min(b,end);if(to<=from)return {};
    Interval value{};const auto split=std::min(to,r);
    if(from<split){const Interval width{double(split-from),double(split-from)},sum{double((split-l)+(from-l)),double((split-l)+(from-l))};
        value=value+width*sum/Interval{2e12,2e12};}
    if(to>r){const Interval width{double(to-std::max(from,r)),double(to-std::max(from,r))},height{double(r-l),double(r-l)};
        value=value+width*height/Interval{1e12,1e12};}
    return {std::max(0.,value.lower),std::max(0.,value.upper)};
}
inline TransportedVelocity uncertainIntegrated(const ExposureMean& identity,
    const std::array<NativeEnclosure,2>& angle,std::span<const DeclaredFlowGeometrySpan> geometry,
    std::span<const NativeAccelerationObservation> acceleration,uint64_t now,TransportedVelocity out,bool contract_linear_system,
    const DeclaredBodyFlowOffsetIntegral* body_offset=nullptr,const DeclaredBodyFlowMotionIntegral* body_motion=nullptr){
    const auto reject=[&](TransportError error){out.available=false;out.error=error;return out;};
    const auto elo=identity.flow.earliest_end_us,ehi=identity.flow.latest_end_us,T=uint64_t(identity.flow.integration_us);
    const auto slo=elo-T,shi=ehi-T;
    if(geometry.empty()||geometry.size()>64)return reject(TransportError::MissingSpan);
    for(const auto v:angle)if(!valid(v))return reject(TransportError::Invalid);
    std::array<Interval,4> A{},Ac{};std::array<Interval,2> C{},Cc{},H{},Hc{},after{},afterc{};
    std::array<Interval,4> ar{};std::array<Interval,2> cr{},acc_ref{};
    for(size_t k=0;k<4;++k){if(!valid(geometry.front().matrix_rad_per_m[k]))return reject(TransportError::Invalid);
        const double x=center(geometry.front().matrix_rad_per_m[k]);ar[k]={x,x};Ac[k]=ar[k]*seconds(T);}
    for(size_t k=0;k<2;++k){if(!valid(geometry.front().offset_radps[k]))return reject(TransportError::Invalid);
        const double x=center(geometry.front().offset_radps[k]),a=center(acceleration.front().acceleration_local_mps2[k]);cr[k]={x,x};acc_ref[k]={a,a};
        Cc[k]=cr[k]*seconds(T);Hc[k]=(ar[2*k]*acc_ref[0]+ar[2*k+1]*acc_ref[1])*seconds(T)*seconds(T)/Interval{2,2};
        afterc[k]=acc_ref[k]*Interval{seconds(now-ehi).lower,seconds(now-elo).upper};}
    uint64_t cursor=slo;
    for(const auto& g:geometry){
        if(g.start_us!=cursor||g.end_us<=g.start_us||g.end_us>ehi)return reject(TransportError::MissingSpan);
        if(g.geometry_sha256!=identity.geometry_sha256||g.temporal_sha256!=identity.temporal_sha256)return reject(TransportError::Identity);
        for(const auto v:g.matrix_rad_per_m)if(!valid(v))return reject(TransportError::Invalid);
        for(const auto v:g.offset_radps)if(!valid(v))return reject(TransportError::Invalid);
        const auto li=std::max(g.start_us,shi),ri=std::min(g.end_us,elo),lo=std::max(g.start_us,slo),ro=std::min(g.end_us,ehi);
        const Interval length{ri>li?seconds(ri-li).lower:0,ro>lo?seconds(ro-lo).upper:0};
        for(size_t k=0;k<4;++k){A[k]=A[k]+g.matrix_rad_per_m[k]*length;Ac[k]=Ac[k]+(g.matrix_rad_per_m[k]-ar[k])*length;}
        const Interval total_area{area(li,ri,slo,ehi,elo).lower,area(lo,ro,slo,ehi,ehi).upper};
        for(size_t k=0;k<2;++k){C[k]=C[k]+g.offset_radps[k]*length;Cc[k]=Cc[k]+(g.offset_radps[k]-cr[k])*length;
            Hc[k]=Hc[k]+((g.matrix_rad_per_m[2*k]-ar[2*k])*acc_ref[0]+(g.matrix_rad_per_m[2*k+1]-ar[2*k+1])*acc_ref[1])*total_area;}
        for(const auto& p:acceleration){const Interval weight{area(li,ri,p.earliest_us,p.latest_us,elo).lower,area(lo,ro,p.earliest_us,p.latest_us,ehi).upper};
            for(size_t k=0;k<2;++k){H[k]=H[k]+(g.matrix_rad_per_m[2*k]*p.acceleration_local_mps2[0]+g.matrix_rad_per_m[2*k+1]*p.acceleration_local_mps2[1])*weight;
                Hc[k]=Hc[k]+(g.matrix_rad_per_m[2*k]*(p.acceleration_local_mps2[0]-acc_ref[0])+g.matrix_rad_per_m[2*k+1]*(p.acceleration_local_mps2[1]-acc_ref[1]))*weight;}}
        cursor=g.end_us;
    }
    if(cursor!=ehi)return reject(TransportError::MissingSpan);
    for(const auto& p:acceleration){const auto l=std::max(p.earliest_us,ehi),r=std::min(p.latest_us,now),lo=std::max(p.earliest_us,elo);
        const Interval length{r>l?seconds(r-l).lower:0,r>lo?seconds(r-lo).upper:0};
        for(size_t k=0;k<2;++k){after[k]=after[k]+p.acceleration_local_mps2[k]*length;
            afterc[k]=afterc[k]+(p.acceleration_local_mps2[k]-acc_ref[k])*length;}}
    // Both the direct and recentered integrals are valid outer enclosures of
    // the same quantities. Intersect without any independence assumption.
    for(size_t k=0;k<4;++k){A[k]=intersect(A[k],Ac[k]);if(!valid(A[k]))return reject(TransportError::Invalid);}
    std::array<Interval,2> rhs{};for(size_t k=0;k<2;++k){C[k]=intersect(C[k],Cc[k]);H[k]=intersect(H[k],Hc[k]);after[k]=intersect(after[k],afterc[k]);
        if(body_offset)C[k]=intersect(C[k],body_offset->angular_integral_rad[k]);
        if(body_motion)H[k]=intersect(H[k],body_motion->angular_integral_rad[k]);
        if(!valid(C[k])||!valid(H[k])||!valid(after[k]))return reject(TransportError::Invalid);
        rhs[k]=angle[k]-C[k]+H[k];}
    const auto determinant=A[0]*A[3]-A[1]*A[2];if(!valid(determinant)||(determinant.lower<=0&&determinant.upper>=0))return reject(TransportError::Invalid);
    std::array<Interval,2> endpoint{(A[3]*rhs[0]-A[1]*rhs[1])/determinant,(A[0]*rhs[1]-A[2]*rhs[0])/determinant};
    if(contract_linear_system)endpoint=contractLinearSystem(A,rhs,endpoint);
    for(const auto x:endpoint)if(!valid(x))return reject(TransportError::Invalid);
    out.local_velocity_mps={endpoint[0]+after[0],endpoint[1]+after[1]};
    for(const auto v:out.local_velocity_mps)if(!valid(v))return reject(TransportError::Invalid);
    out.algebra_budget={A,angle,C,H,after,true};
    out.increment_mps={};return out;
}
} // namespace exposure_detail
inline TransportedVelocity solveIntegratedPointFlow(const Descriptor& descriptor,
    const ExposureMean& identity,const Hash& inertial_hash,
    const std::array<NativeEnclosure,2>& angular_integral_rad,
    std::span<const DeclaredFlowGeometrySpan> geometry,
    std::span<const NativeAccelerationObservation> acceleration,uint64_t now,bool contract_linear_system=false,
    const DeclaredBodyFlowOffsetIntegral* body_offset=nullptr,const DeclaredBodyFlowMotionIntegral* body_motion=nullptr){
    using namespace geometry_detail;
    // Validation consumes the original stamp and full acceleration support,
    // not a new synthetic timestamp. This zero mean is not a measurement.
    auto marker=identity;marker.local_velocity_mps={Interval{},Interval{}};
    auto out=transportExposure(descriptor,marker,inertial_hash,acceleration,now);
    if(!out.available)return out;
    const auto reject=[&](TransportError error){out.available=false;out.error=error;return out;};
    if(body_offset){if(!body_offset->available||body_offset->epoch!=identity.epoch||!body_offset->evaluated_us||body_offset->evaluated_us>now||
        !sameTiming(body_offset->original_flow,identity.flow)||body_offset->geometry_sha256!=identity.geometry_sha256||body_offset->temporal_sha256!=identity.temporal_sha256)
            return reject(TransportError::Identity);
        for(const auto c:body_offset->angular_integral_rad)if(!valid(c))return reject(TransportError::Invalid);}
    if(body_motion){if(!body_motion->available||body_motion->epoch!=identity.epoch||!body_motion->evaluated_us||body_motion->evaluated_us>now||
        !sameTiming(body_motion->original_flow,identity.flow)||body_motion->geometry_sha256!=identity.geometry_sha256||body_motion->temporal_sha256!=identity.temporal_sha256||body_motion->inertial_sha256!=inertial_hash)
            return reject(TransportError::Identity);
        for(const auto h:body_motion->angular_integral_rad)if(!valid(h))return reject(TransportError::Invalid);}
    if(identity.flow.earliest_end_us!=identity.flow.latest_end_us)
        return exposure_detail::uncertainIntegrated(identity,angular_integral_rad,geometry,acceleration,now,out,contract_linear_system,body_offset,body_motion);
    const auto start=out.exposure_start_us,end=identity.flow.latest_end_us;
    if(geometry.empty()||geometry.size()>64)return reject(TransportError::MissingSpan);
    for(const auto f:angular_integral_rad)if(!valid(f))return reject(TransportError::Invalid);
    std::array<Interval,4> integrated_a{};std::array<Interval,2> integrated_c{},motion{};
    uint64_t cursor=start;
    for(const auto& span:geometry){
        if(span.start_us!=cursor||span.end_us<=span.start_us||span.end_us>end)return reject(TransportError::MissingSpan);
        if(span.geometry_sha256!=identity.geometry_sha256||span.temporal_sha256!=identity.temporal_sha256)return reject(TransportError::Identity);
        for(const auto a:span.matrix_rad_per_m)if(!valid(a))return reject(TransportError::Invalid);
        for(const auto c:span.offset_radps)if(!valid(c))return reject(TransportError::Invalid);
        const auto l=span.start_us,r=span.end_us;const Interval us{double(r-l),double(r-l)};
        const auto dt=us/Interval{1000000,1000000};std::array<Interval,2> backwards_velocity_integral{};
        for(const auto& proof:acceleration){
            const auto a=std::max(l,proof.earliest_us),b=std::min(end,proof.latest_us);if(b<=a)continue;
            Interval weight{};const auto split=std::min(b,r);
            if(a<split){const Interval width{double(split-a),double(split-a)},sum{double((split-l)+(a-l)),double((split-l)+(a-l))};
                weight=weight+width*sum/Interval{2e12,2e12};}
            if(b>r){const double after=double(b-std::max(a,r));weight=weight+us*Interval{after,after}/Interval{1e12,1e12};}
            for(size_t k=0;k<2;++k)backwards_velocity_integral[k]=backwards_velocity_integral[k]+proof.acceleration_local_mps2[k]*weight;
        }
        for(size_t k=0;k<4;++k)integrated_a[k]=integrated_a[k]+span.matrix_rad_per_m[k]*dt;
        for(size_t k=0;k<2;++k){integrated_c[k]=integrated_c[k]+span.offset_radps[k]*dt;
            motion[k]=motion[k]+span.matrix_rad_per_m[2*k]*backwards_velocity_integral[0]+span.matrix_rad_per_m[2*k+1]*backwards_velocity_integral[1];}
        cursor=r;
    }
    if(cursor!=end)return reject(TransportError::MissingSpan);
    const auto determinant=integrated_a[0]*integrated_a[3]-integrated_a[1]*integrated_a[2];
    if(!valid(determinant)||(determinant.lower<=0&&determinant.upper>=0))return reject(TransportError::Invalid);
    std::array<Interval,2> rhs{},after{};
    if(body_motion)for(size_t k=0;k<2;++k){motion[k]=exposure_detail::intersect(motion[k],body_motion->angular_integral_rad[k]);
        if(!valid(motion[k]))return reject(TransportError::Invalid);}
    if(body_offset)for(size_t k=0;k<2;++k){integrated_c[k]=exposure_detail::intersect(integrated_c[k],body_offset->angular_integral_rad[k]);
        if(!valid(integrated_c[k]))return reject(TransportError::Invalid);}
    for(size_t k=0;k<2;++k)rhs[k]=angular_integral_rad[k]-integrated_c[k]+motion[k];
    for(const auto& proof:acceleration){const auto a=std::max(end,proof.earliest_us),b=std::min(now,proof.latest_us);if(b<=a)continue;
        const double us=double(b-a);const auto dt=Interval{us,us}/Interval{1000000,1000000};
        for(size_t k=0;k<2;++k)after[k]=after[k]+proof.acceleration_local_mps2[k]*dt;}
    std::array<Interval,2> endpoint{(integrated_a[3]*rhs[0]-integrated_a[1]*rhs[1])/determinant,
        (integrated_a[0]*rhs[1]-integrated_a[2]*rhs[0])/determinant};
    if(contract_linear_system)endpoint=exposure_detail::contractLinearSystem(integrated_a,rhs,endpoint);
    for(const auto x:endpoint)if(!valid(x))return reject(TransportError::Invalid);
    out.local_velocity_mps={endpoint[0]+after[0],endpoint[1]+after[1]};
    for(const auto v:out.local_velocity_mps)if(!valid(v))return reject(TransportError::Invalid);
    out.algebra_budget={integrated_a,angular_integral_rad,integrated_c,motion,after,true};
    // No unique additive increment exists when A(t) changes: do not report
    // the validation marker's mean-to-current increment as a measured update.
    out.increment_mps={};return out;
}
} // namespace practical_native::experimental
