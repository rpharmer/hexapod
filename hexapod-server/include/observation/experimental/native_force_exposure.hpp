#pragma once
// E20 TEST-LOCAL measurement semantics. No wire adapter, raw-sample cast,
// device capability claim, worker integration or runtime selection exists.
#include "native_imu_point.hpp"

namespace practical_native::experimental {
enum class ForceExposureSemantics:uint8_t {Unknown,UniformSensorAxisIntegral};
enum class ForceExposureUnits:uint8_t {Unknown,MetresPerSecond};
enum class ForceExposureError:uint8_t {None,Contract,Identity,Timing,Stale,Invalid,SourceFault,Disjoint};
struct ForceExposureContract {
    Descriptor descriptor{};
    hexapod_bridge::timing::Id stream{};
    Hash declaration_sha256{},geometry_sha256{},temporal_sha256{},inertial_sha256{};
    ForceExposureSemantics semantics{ForceExposureSemantics::Unknown};
    ForceExposureUnits units{ForceExposureUnits::Unknown};
    MotionPoint point{MotionPoint::ImuOrigin};
    // Explicit NEW measurement-model assumptions, never inferred from an
    // instantaneous packet or borrowed from its pointwise error allowance.
    double integral_norm_error_mps{},true_specific_force_norm_bound_mps2{};
    uint64_t maximum_duration_us{},maximum_age_us{};
};
struct SpecificForceExposure {
    hexapod_bridge::timing::Id stream{},clock_domain{};
    Hash declaration_sha256{};
    uint64_t profile_revision{},epoch{},sequence{},start_us{},end_us{},received_us{},acquisition_uncertainty_us{};
    ForceExposureSemantics semantics{ForceExposureSemantics::Unknown};
    ForceExposureUnits units{ForceExposureUnits::Unknown};
    MotionPoint point{MotionPoint::ImuOrigin};
    std::array<double,3> sensor_axis_integral_mps{};
};
struct ImuVelocityIncrement {
    SpecificForceExposure original{};
    hexapod_bridge::timing::Evidence attitude_support{};
    Hash geometry_sha256{},temporal_sha256{},inertial_sha256{};
    std::array<NativeEnclosure,3> local_delta_velocity_mps{};
    double changing_rotation_error_mps{},measurement_and_bias_error_mps{};
    ForceExposureError error{ForceExposureError::Contract};bool available{};
    static constexpr MotionPoint point=MotionPoint::ImuOrigin;
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
inline bool validForceExposureContract(const ForceExposureContract& c,const NativeEstimatorModel& model){
    const auto& d=model.descriptor;using namespace geometry_detail;
    if(!assessNativeOutput(d,NativeOutput::AccelerationObservation).prerequisites_supported||c.descriptor.schema_version!=d.schema_version||
        c.semantics!=ForceExposureSemantics::UniformSensorAxisIntegral||c.units!=ForceExposureUnits::MetresPerSecond||c.point!=MotionPoint::ImuOrigin||
        c.descriptor.profile_revision!=d.profile_revision||c.descriptor.source_epoch!=d.source_epoch||c.descriptor.clock_domain!=d.clock_domain||
        c.descriptor.streams!=d.streams||!hexapod_bridge::timing::nonzero(c.stream)||!nonzero(c.declaration_sha256)||
        c.geometry_sha256!=model.geometry.evidence.artifact_sha256||c.temporal_sha256!=model.temporal.evidence.artifact_sha256||
        c.inertial_sha256!=model.inertial.evidence.artifact_sha256||!c.maximum_duration_us||c.maximum_duration_us>40000||
        !c.maximum_age_us||c.maximum_age_us>50000||c.maximum_duration_us>c.maximum_age_us||
        !physical_detail::nonnegative({c.integral_norm_error_mps,c.true_specific_force_norm_bound_mps2})||c.true_specific_force_norm_bound_mps2<=0)return false;
    for(const auto& stream:d.streams)if(c.stream==stream)return false; // distinct semantics require distinct stream
    for(size_t k=0;k<kPremises;++k)if(c.descriptor.evidence[k].state!=d.evidence[k].state||
        c.descriptor.evidence[k].artifact_sha256!=d.evidence[k].artifact_sha256)return false;
    return true;
}
inline ImuVelocityIncrement projectForceExposure(const ForceExposureContract& contract,const SpecificForceExposure& sample,
    const HistorySample& attitude,const NativeEstimatorModel& model,uint64_t now){
    using namespace geometry_detail;using namespace physical_detail;using namespace exposure_detail;
    ImuVelocityIncrement out;out.original=sample;out.attitude_support=attitude.timing;
    out.geometry_sha256=contract.geometry_sha256;out.temporal_sha256=contract.temporal_sha256;out.inertial_sha256=contract.inertial_sha256;
    const auto reject=[&](ForceExposureError why){out.error=why;return out;};
    if(!validForceExposureContract(contract,model))return out;
    const auto& d=model.descriptor;const auto& g=model.geometry;const auto& t=model.temporal;const auto& i=model.inertial;
    if(sample.stream!=contract.stream||sample.clock_domain!=d.clock_domain||sample.profile_revision!=d.profile_revision||sample.epoch!=d.source_epoch||
        sample.declaration_sha256!=contract.declaration_sha256||sample.semantics!=contract.semantics||sample.units!=contract.units||sample.point!=contract.point||
        !nativeStamp(d,attitude.timing,2,d.source_epoch,now))return reject(ForceExposureError::Identity);
    if(!now||!sample.sequence||!sample.start_us||sample.end_us<=sample.start_us||sample.end_us-sample.start_us>contract.maximum_duration_us||
        sample.acquisition_uncertainty_us||sample.received_us<sample.end_us||sample.received_us>now||sample.end_us>now)return reject(ForceExposureError::Timing);
    if(now-sample.start_us>contract.maximum_age_us||now-attitude.timing.earliest_end_us>50000)return reject(ForceExposureError::Stale);
    if(!validSample(attitude)||!finite(sample.sensor_axis_integral_mps)||!referenceValid(g)||!finite(i.accelerometer_bias_sensor)||
        !supported(g.evidence)||!supported(t.evidence)||!supported(i.evidence)||!supported(i.gravity_evidence)||
        !modelIdentity(d,g,NativeOutput::AccelerationObservation)||!modelIdentity(d,t,NativeOutput::AccelerationObservation)||
        !modelIdentity(d,i.profile_revision,i.source_epoch,i.clock_domain)||
        i.streams!=std::array<hexapod_bridge::timing::Id,2>{d.streams[1],d.streams[2]}||
        !valid(i.gravity_magnitude_mps2)||i.gravity_magnitude_mps2.lower<=0||
        !nonnegative({t.attitude_rate_radps,t.attitude_base_error_rad,g.reference_angle_error_rad,i.bias_norm_error_mps2}))return reject(ForceExposureError::Invalid);
    Quaternion q{};for(size_t k=0;k<4;++k)q[k]=attitude.values[k];
    const auto local_from_sensor=normalized(multiply(normalized(g.local_from_vendor),normalized(q)));
    const auto dt=seconds(sample.end_us-sample.start_us);
    std::array<Interval,3> corrected{};
    for(size_t k=0;k<3;++k)corrected[k]=Interval{sample.sensor_axis_integral_mps[k],sample.sensor_axis_integral_mps[k]}-
        Interval{i.accelerometer_bias_sensor[k],i.accelerometer_bias_sensor[k]}*dt;
    const auto measurement_error=Interval{contract.integral_norm_error_mps,contract.integral_norm_error_mps}+
        Interval{i.bias_norm_error_mps2,i.bias_norm_error_mps2}*dt;
    const auto possible=Interval{contract.true_specific_force_norm_bound_mps2,contract.true_specific_force_norm_bound_mps2}*dt+measurement_error;
    for(const auto component:corrected)if(component.lower>possible.upper||component.upper<-possible.upper)return reject(ForceExposureError::Invalid);
    // The fixed matrix may rotate the integrated force, but replacing R(t)
    // by R_anchor without the following remainder would be invalid. The
    // changing-rotation terms retain the true force norm even if forces cancel.
    const double angle=up(temporalRadius(t.attitude_rate_radps,separation(attitude.timing,sample.start_us,sample.end_us),t.attitude_base_error_rad)+g.reference_angle_error_rad);
    const auto maximum_rotation_error=Interval{chord(angle),chord(angle)}*
        Interval{contract.true_specific_force_norm_bound_mps2,contract.true_specific_force_norm_bound_mps2}*dt;
    // E23: chord(theta)<=theta. For an uncertain attitude acquisition time,
    // d(t)=max(|t-e_lo|,|t-e_hi|) is convex; its endpoint trapezoid bounds
    // its integral from above. Integrate base_angle+W*d(t), rather than
    // multiplying the largest rotation error by the entire exposure. This
    // retains arbitrary changing axes, the true force-norm bound and all
    // original timing/base errors; it is not a frozen-rotation assumption.
    const auto distance_area=dt*(seconds(separation(attitude.timing,sample.start_us,sample.start_us))+
        seconds(separation(attitude.timing,sample.end_us,sample.end_us)))/Interval{2,2};
    const double base_angle=up(t.attitude_base_error_rad+g.reference_angle_error_rad);
    const auto accumulated_rotation_error=Interval{contract.true_specific_force_norm_bound_mps2,contract.true_specific_force_norm_bound_mps2}*
        (Interval{base_angle,base_angle}*dt+Interval{t.attitude_rate_radps,t.attitude_rate_radps}*distance_area);
    double rotation_error=std::min(maximum_rotation_error.upper,accumulated_rotation_error.upper);
    // E26: fixed-anchor uncertainty multiplies the true integrated resultant,
    // unlike changing rotation, which can act on cancellation-small forces.
    // ||integral f|| <= ||corrected measurement|| + integrated error, and
    // independently <= F_max*dt. Do NOT use this resultant for the drift term.
    const auto force_area=Interval{contract.true_specific_force_norm_bound_mps2,contract.true_specific_force_norm_bound_mps2}*dt;
    Interval squared{};
    for(const auto component:corrected){const double magnitude=std::max(std::abs(component.lower),std::abs(component.upper));
        squared=squared+Interval{magnitude,magnitude}*Interval{magnitude,magnitude};}
    double resultant=force_area.upper;
    if(valid(squared)&&squared.lower>=0){const double magnitude=up(std::sqrt(squared.upper));
        const auto candidate=Interval{magnitude,magnitude}+measurement_error;
        if(valid(candidate))resultant=std::min(resultant,candidate.upper);}
    const auto anchor_error=Interval{chord(base_angle),chord(base_angle)}*Interval{resultant,resultant};
    const auto drift_error=Interval{contract.true_specific_force_norm_bound_mps2,contract.true_specific_force_norm_bound_mps2}*
        Interval{t.attitude_rate_radps,t.attitude_rate_radps}*distance_area;
    const auto separated_error=anchor_error+drift_error;
    if(valid(separated_error))rotation_error=std::min(rotation_error,separated_error.upper);
    out.changing_rotation_error_mps=rotation_error;out.measurement_and_bias_error_mps=measurement_error.upper;
    // Interval coefficients cover rounding of bias*time and summation; a
    // rotationEnclosure also retains its normal arithmetic error allowance.
    std::array<std::array<Interval,3>,3> columns{};
    for(size_t k=0;k<3;++k){Vector axis{};axis[k]=1;columns[k]=rotationEnclosure(rotate(local_from_sensor,axis),0);}
    for(size_t axis=0;axis<3;++axis){Interval value{};
        for(size_t k=0;k<3;++k)value=value+columns[k][axis]*corrected[k];
        value=value+enclose(0,up(measurement_error.upper+rotation_error));
        if(axis==2)value=value-i.gravity_magnitude_mps2*dt;
        if(!valid(value))return reject(ForceExposureError::Invalid);
        out.local_delta_velocity_mps[axis]=value;}
    out.available=true;out.error=ForceExposureError::None;return out;
}
// E27: two existing, separately identified endpoint observations constrain
// the SAME impulse. Intersection is a necessary bound, not an independence
// assumption, virtual midpoint attitude or shared nonlinear feasibility proof.
struct TwoAnchorImuVelocityIncrement {
    std::array<ImuVelocityIncrement,2> anchors{};
    std::array<NativeEnclosure,3> local_delta_velocity_mps{};
    ForceExposureError error{ForceExposureError::Contract};bool available{};
    static constexpr MotionPoint point=MotionPoint::ImuOrigin;
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
inline TwoAnchorImuVelocityIncrement projectForceExposureAnchors(const ForceExposureContract& contract,
    const SpecificForceExposure& sample,const HistorySample& start,const HistorySample& end,
    const NativeEstimatorModel& model,uint64_t now){
    TwoAnchorImuVelocityIncrement out;
    // This experiment supports actual exact-acquisition endpoint packets only.
    // It must not shift a stamp or borrow one observation as both endpoints.
    if(start.timing.earliest_end_us!=sample.start_us||start.timing.latest_end_us!=sample.start_us||
        end.timing.earliest_end_us!=sample.end_us||end.timing.latest_end_us!=sample.end_us||
        !start.timing.sequence||end.timing.sequence<=start.timing.sequence){out.error=ForceExposureError::Timing;return out;}
    out.anchors={projectForceExposure(contract,sample,start,model,now),projectForceExposure(contract,sample,end,model,now)};
    for(const auto& anchor:out.anchors)if(!anchor.available){out.error=anchor.error;return out;}
    for(size_t k=0;k<3;++k){const auto a=out.anchors[0].local_delta_velocity_mps[k],b=out.anchors[1].local_delta_velocity_mps[k];
        const NativeEnclosure joint{std::max(a.lower,b.lower),std::min(a.upper,b.upper)};
        if(!geometry_detail::valid({joint.lower,joint.upper})){out.error=ForceExposureError::Disjoint;return out;}
        out.local_delta_velocity_mps[k]=joint;}
    out.available=true;out.error=ForceExposureError::None;return out;
}
class ForceExposureSession {
public:
    ForceExposureSession(ForceExposureContract contract,NativeEstimatorModel model):contract_(contract),model_(model){faulted_=!validForceExposureContract(contract_,model_);}
    ImuVelocityIncrement process(const SpecificForceExposure& sample,const HistorySample& attitude,uint64_t now){
        if(faulted_||now<last_now_||sample.sequence<=last_sequence_||(last_end_&&sample.start_us<last_end_)){
            faulted_=true;ImuVelocityIncrement out;out.error=ForceExposureError::SourceFault;return out;}
        const auto out=projectForceExposure(contract_,sample,attitude,model_,now);
        if(!out.available){faulted_=true;return out;}
        last_now_=now;last_sequence_=sample.sequence;last_end_=sample.end_us;return out;
    }
    // No automatic re-arm/reset/context migration or previous-valid fallback.
private:
    ForceExposureContract contract_;NativeEstimatorModel model_;
    uint64_t last_now_{},last_sequence_{},last_end_{};bool faulted_{};
};
} // namespace practical_native::experimental
