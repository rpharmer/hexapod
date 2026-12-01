#pragma once
#include "native_history.hpp"

namespace practical_native {
namespace geometry_detail {
using Vector=std::array<double,3>;using Quaternion=std::array<double,4>;
constexpr double kPi=3.14159265358979323846;
inline double down(double x){return std::nextafter(x,-std::numeric_limits<double>::infinity());}
inline double up(double x){return std::nextafter(x,std::numeric_limits<double>::infinity());}
struct Interval {double lower{},upper{};};
inline bool valid(Interval x){return std::isfinite(x.lower)&&std::isfinite(x.upper)&&x.lower<=x.upper;}
inline Interval enclose(double x,double radius){return {down(x-radius),up(x+radius)};}
inline Interval operator+(Interval a,Interval b){return {down(a.lower+b.lower),up(a.upper+b.upper)};}
inline Interval operator-(Interval a){return {-a.upper,-a.lower};}
inline Interval operator-(Interval a,Interval b){return a+-b;}
inline Interval operator*(Interval a,Interval b){const std::array<double,4> p{a.lower*b.lower,a.lower*b.upper,a.upper*b.lower,a.upper*b.upper};
    return {down(*std::min_element(p.begin(),p.end())),up(*std::max_element(p.begin(),p.end()))};}
inline Interval operator/(Interval a,Interval b){
    if(b.lower<=0&&b.upper>=0)return {NAN,NAN};
    return a*Interval{down(1/b.upper),up(1/b.lower)};
}
inline double magnitude(Interval x){return std::max(std::abs(x.lower),std::abs(x.upper));}
inline double norm(const Vector& x){return std::hypot(x[0],x[1],x[2]);}
inline bool finite(const Vector& x){for(double v:x)if(!std::isfinite(v))return false;return std::isfinite(norm(x));}
inline bool rotation(Quaternion q){double norm=0;for(double v:q){if(!std::isfinite(v))return false;norm=std::hypot(norm,v);}
    return std::abs(norm-1)<1e-10;}
inline Quaternion normalized(Quaternion q){double norm=0;for(double v:q)norm=std::hypot(norm,v);for(double& v:q)v/=norm;return q;}
inline Quaternion inverse(Quaternion q){return {q[0],-q[1],-q[2],-q[3]};}
inline Quaternion multiply(const Quaternion& a,const Quaternion& b){return {
    a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
    a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]};}
inline Vector rotate(Quaternion q,Vector v){const auto p=multiply(multiply(q,{0,v[0],v[1],v[2]}),inverse(q));return {p[1],p[2],p[3]};}
// Roundoff guard for the short unit-quaternion algebra, not sensor variance or
// a tuned physical error floor. Interval operations themselves round outward.
inline double chord(double angle){return up(2*std::sin(std::min(kPi,angle)/2)+128*std::numeric_limits<double>::epsilon());}
using IVector=std::array<Interval,3>;
inline IVector enclosing(Vector x,double radius){return {enclose(x[0],radius),enclose(x[1],radius),enclose(x[2],radius)};}
inline IVector rotationEnclosure(Vector nominal,double angle,double norm_error=0){
    // For a vector rotated by phi <= angle, one component changes by at most
    // |component|*(1-cos(phi)) + perpendicular_norm*|sin(phi)|. The elementary
    // bounds below hold for ALL angles, not just a small-angle approximation.
    // Unlike a uniform ||v||*angle box, vertical gravity leakage is quadratic
    // near level. Additional norm error stays arbitrary/correlated.
    IVector out;const double length=norm(nominal);
    const double cosine_loss=std::min(2.,up(up(angle*angle)/2));
    const double sine=std::min(1.,angle);
    for(size_t k=0;k<3;++k){const double perpendicular=up(std::hypot(nominal[(k+1)%3],nominal[(k+2)%3]));
        const double directional=up(up(std::abs(nominal[k])*cosine_loss)+up(perpendicular*sine));
        const double uniform=up(length*chord(angle));
        const double roundoff=up(128*std::numeric_limits<double>::epsilon()*length);
        out[k]=enclose(nominal[k],up(up(std::min(uniform,directional)+roundoff)+norm_error));}
    return out;
}
inline IVector cross(const IVector& a,const IVector& b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
inline Interval dot(const IVector& a,const IVector& b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
inline bool supported(const Evidence& e){return e.state==State::Supported&&nonzero(e.artifact_sha256);}
} // namespace geometry_detail
using NativeEnclosure=geometry_detail::Interval;
enum class NativeRangeGeometry:uint8_t {Unknown,RayOnHorizontalPlane};
enum class NativeFlowGeometry:uint8_t {Unknown,NormalizedPointFlowAngularIntegral};
struct NativeGeometryProfile {
    Evidence evidence{},flat_horizontal_plane{},flow_calibration{};
    uint64_t profile_revision{},source_epoch{};
    hexapod_bridge::timing::Id clock_domain{};
    std::array<hexapod_bridge::timing::Id,4> streams{};
    // A sonar first return is NOT automatically a central ray. This explicit
    // model needs reviewed beam/surface error evidence for a physical module.
    NativeRangeGeometry range_geometry{NativeRangeGeometry::Unknown};
    NativeFlowGeometry flow_geometry{NativeFlowGeometry::Unknown};
    // q_A_from_B rotates B coordinates into A. Local is a reviewed gravity-
    // aligned reference, NOT an inferred magnetic/absolute world yaw.
    geometry_detail::Quaternion body_from_imu{1,0,0,0},local_from_vendor{1,0,0,0};
    geometry_detail::Quaternion body_from_sonar{1,0,0,0},body_from_camera{1,0,0,0};
    // Sonar local beam is -Z. Camera basis is +X,+Y,+Z (Z optical forward).
    geometry_detail::Vector sonar_origin_body{},camera_origin_body{};
    double imu_mount_angle_error_rad{},reference_angle_error_rad{},sonar_mount_angle_error_rad{},camera_mount_angle_error_rad{};
    double sonar_origin_error_m{},camera_origin_error_m{},plane_height_error_m{};
    double range_bias_m{},range_bias_error_m{};
    // The matrix MUST be explicitly calibrated to angular INTEGRAL radians;
    // no assumption is made about MTF protocol raw units/signs or rate vs sum.
    std::array<std::array<double,2>,2> raw_to_angular_integral{};
    std::array<double,2> flow_integral_error_rad{};
    double planar_acceleration_bound_mps2{},projection_error_radps{};
    uint8_t minimum_flow_quality{1};
};
struct NativeVerticalMotion {
    Evidence evidence{};
    uint64_t profile_revision{},source_epoch{},earliest_start_us{},latest_end_us{};
    hexapod_bridge::timing::Id clock_domain{};
    NativeEnclosure local_vertical_velocity_mps{};
    // A reviewed bound over the whole possible exposure, NOT a commanded joint
    // echo, foot contact/no-slip assumption or a zero default.
    bool command_echo_as_measurement{};
};
struct NativeExposureHeight {
    Evidence evidence{};
    Hash geometry_sha256{};
    uint64_t profile_revision{},source_epoch{},earliest_start_us{},latest_end_us{};
    hexapod_bridge::timing::Id clock_domain{};
    NativeEnclosure body_height_m{};
};
enum class GeometryError:uint8_t {None,HistoryUnavailable,MissingModel,ProfileMismatch,InvalidModel,
    MissingVerticalMotion,GeometryDomain,UnboundedArithmetic};
inline const char* name(GeometryError error){constexpr std::array<const char*,8> names{
    "none","native_history_unavailable","native_geometry_model_missing","native_geometry_profile_mismatch",
    "native_geometry_model_invalid","native_vertical_motion_missing","native_geometry_domain","native_geometry_unbounded"};
    return size_t(error)<names.size()?names[size_t(error)]:"native_geometry_invalid_error";}
struct NativeGeometryObservation {
    // Height above a locally horizontal plane; exposure-MEAN local horizontal
    // velocity, not instantaneous velocity, body-frame speed or global pose.
    std::array<NativeEnclosure,3> enclosure{};
    std::array<hexapod_bridge::timing::Evidence,4> evidence{};
    Hash geometry_model_sha256{},temporal_model_sha256{},vertical_model_sha256{};
    uint64_t epoch{},flow_sequence{},exposure_earliest_start_us{},exposure_latest_end_us{},oldest_fast_us{},oldest_range_us{};
    GeometryError error{GeometryError::HistoryUnavailable};bool available{};
    static constexpr bool native_qualified=false,uncertainty_qualified=false,control_authority=false;
};
inline NativeGeometryObservation projectNativeGeometry(const Descriptor& descriptor,const HistoryView& history,
    const NativeGeometryProfile& model,const NativeVerticalMotion& vertical,const NativeExposureHeight* exposure_height=nullptr) {
    using namespace geometry_detail;NativeGeometryObservation out;
    const auto reject=[&](GeometryError e){out.error=e;return out;};
    if(!history.available||!history.intervals.prepared)return out;
    const auto& p=history.intervals;const auto& raw=p.original_payload;
    if(!assessPacket(descriptor,Outputs::HeightAndPlanarVelocity,Session::Continuous,p.original_timing,
        history.epoch,history.evaluated_us).prerequisites_supported||
       p.exposure_earliest_start_us!=p.original_timing[3].earliest_end_us-p.original_timing[3].integration_us||
       p.exposure_latest_end_us!=p.original_timing[3].latest_end_us||
       history.evaluated_us-p.exposure_earliest_start_us>50000||history.flow_sequence!=p.original_timing[3].sequence)
        return out;
    for(double radius:{p.range_radius_m,p.force_norm_radius_mps2,p.gyro_norm_radius_radps,p.attitude_rotation_radius_rad})
        if(!std::isfinite(radius)||radius<0)return reject(GeometryError::InvalidModel);
    double quaternion_norm=0;for(double value:raw.quaternion_vendor)quaternion_norm=std::hypot(quaternion_norm,value);
    if(!finite(raw.specific_force_sensor_mps2)||!finite(raw.gyro_sensor_radps)||!std::isfinite(raw.range_m)||raw.range_m<=0||
       !std::isfinite(raw.flow_raw[0])||!std::isfinite(raw.flow_raw[1])||!std::isfinite(quaternion_norm)||quaternion_norm<.5||quaternion_norm>1.5)
        return reject(GeometryError::InvalidModel);
    out.evidence=p.original_timing;out.epoch=history.epoch;out.flow_sequence=history.flow_sequence;
    out.exposure_earliest_start_us=p.exposure_earliest_start_us;out.exposure_latest_end_us=p.exposure_latest_end_us;
    out.oldest_fast_us=std::min({p.original_timing[1].earliest_end_us,p.original_timing[2].earliest_end_us,p.exposure_earliest_start_us});
    out.oldest_range_us=p.original_timing[0].earliest_end_us;
    if(!nonzero(history.temporal_model_sha256)||!supported(model.evidence)||!supported(model.flat_horizontal_plane)||!supported(model.flow_calibration)||
       model.range_geometry!=NativeRangeGeometry::RayOnHorizontalPlane||
       model.flow_geometry!=NativeFlowGeometry::NormalizedPointFlowAngularIntegral)return reject(GeometryError::MissingModel);
    if(model.profile_revision!=descriptor.profile_revision||model.source_epoch!=descriptor.source_epoch||history.epoch!=descriptor.source_epoch||
       model.clock_domain!=descriptor.clock_domain||model.streams!=descriptor.streams)return reject(GeometryError::ProfileMismatch);
    const std::array<double,13> nonnegative{model.imu_mount_angle_error_rad,model.reference_angle_error_rad,model.sonar_mount_angle_error_rad,
        model.camera_mount_angle_error_rad,model.sonar_origin_error_m,model.camera_origin_error_m,model.plane_height_error_m,model.range_bias_error_m,
        model.flow_integral_error_rad[0],model.flow_integral_error_rad[1],model.planar_acceleration_bound_mps2,model.projection_error_radps,0};
    for(double x:nonnegative)if(!std::isfinite(x)||x<0)return reject(GeometryError::InvalidModel);
    if(!rotation(model.body_from_imu)||!rotation(model.local_from_vendor)||!rotation(model.body_from_sonar)||!rotation(model.body_from_camera)||
       !finite(model.sonar_origin_body)||!finite(model.camera_origin_body)||!std::isfinite(model.range_bias_m)||!model.minimum_flow_quality)
        return reject(GeometryError::InvalidModel);
    for(const auto& row:model.raw_to_angular_integral)for(double x:row)if(!std::isfinite(x))return reject(GeometryError::InvalidModel);
    const auto& k=model.raw_to_angular_integral;
    const double calibration_determinant=k[0][0]*k[1][1]-k[0][1]*k[1][0];
    if(!std::isfinite(calibration_determinant)||calibration_determinant==0)return reject(GeometryError::InvalidModel);
    if(!supported(vertical.evidence)||vertical.command_echo_as_measurement||!valid(vertical.local_vertical_velocity_mps)||
       vertical.profile_revision!=descriptor.profile_revision||vertical.source_epoch!=descriptor.source_epoch||vertical.clock_domain!=descriptor.clock_domain||
       !vertical.earliest_start_us||vertical.earliest_start_us>p.exposure_earliest_start_us||vertical.latest_end_us<p.exposure_latest_end_us)
        return reject(GeometryError::MissingVerticalMotion);
    out.geometry_model_sha256=model.evidence.artifact_sha256;out.temporal_model_sha256=history.temporal_model_sha256;out.vertical_model_sha256=vertical.evidence.artifact_sha256;
    // Normalization is explicit orientation algebra; the original vendor
    // quaternion remains preserved in history and is never rewritten.
    const auto body_imu=normalized(model.body_from_imu),reference=normalized(model.local_from_vendor);
    const auto local_body=normalized(multiply(multiply(reference,normalized(raw.quaternion_vendor)),inverse(body_imu)));
    const double attitude_error=up(up(p.attitude_rotation_radius_rad+model.imu_mount_angle_error_rad)+model.reference_angle_error_rad);
    const double rchord=chord(attitude_error);
    const auto sonar_axis=rotate(normalized(model.body_from_sonar),{0,0,-1});
    const auto sonar_world=enclosing(rotate(local_body,sonar_axis),chord(up(attitude_error+model.sonar_mount_angle_error_rad)));
    const auto sonar_origin=enclosing(rotate(local_body,model.sonar_origin_body),up(model.sonar_origin_error_m+up(norm(model.sonar_origin_body)*rchord)));
    const auto distance=enclose(raw.range_m-model.range_bias_m,up(p.range_radius_m+model.range_bias_error_m));
    if(!valid(distance)||distance.lower<=0||!valid(sonar_world[2])||sonar_world[2].upper>=0||raw.flow_quality<model.minimum_flow_quality)
        return reject(GeometryError::GeometryDomain);
    auto height=-(sonar_origin[2]+distance*sonar_world[2])+enclose(0,model.plane_height_error_m);
    if(exposure_height){const auto& h=*exposure_height;
        if(!supported(h.evidence)||h.geometry_sha256!=model.evidence.artifact_sha256||h.profile_revision!=descriptor.profile_revision||
           h.source_epoch!=descriptor.source_epoch||h.clock_domain!=descriptor.clock_domain||!h.earliest_start_us||
           h.earliest_start_us>p.exposure_earliest_start_us||h.latest_end_us<p.exposure_latest_end_us||!valid(h.body_height_m))return reject(GeometryError::MissingModel);
        // Both are hard outer bounds on the SAME physical height with shared
        // inputs. Intersection assumes neither independence nor extra samples.
        height={std::max(height.lower,h.body_height_m.lower),std::min(height.upper,h.body_height_m.upper)};
    }
    const auto camera=normalized(model.body_from_camera);
    const auto cx=rotate(camera,{1,0,0}),cy=rotate(camera,{0,1,0}),cb=rotate(camera,{0,0,1});
    const double camera_chord=chord(up(attitude_error+model.camera_mount_angle_error_rad));
    const auto wx=enclosing(rotate(local_body,cx),camera_chord),wy=enclosing(rotate(local_body,cy),camera_chord),camera_beam=enclosing(rotate(local_body,cb),camera_chord);
    const auto camera_origin_world=enclosing(rotate(local_body,model.camera_origin_body),up(model.camera_origin_error_m+up(norm(model.camera_origin_body)*rchord)));
    const auto depth=(height+camera_origin_world[2])/(-camera_beam[2]);
    if(!valid(height)||height.lower<=0||camera_beam[2].upper>=0||!valid(depth)||depth.lower<=0)return reject(GeometryError::GeometryDomain);
    const auto gyro=enclosing(rotate(body_imu,raw.gyro_sensor_radps),up(p.gyro_norm_radius_radps+up(norm(raw.gyro_sensor_radps)*chord(model.imu_mount_angle_error_rad))));
    const auto bx=enclosing(cx,chord(model.camera_mount_angle_error_rad)),by=enclosing(cy,chord(model.camera_mount_angle_error_rad));
    const auto beam=enclosing(cb,chord(model.camera_mount_angle_error_rad));
    const auto origin=enclosing(model.camera_origin_body,model.camera_origin_error_m);
    const auto spin=cross(gyro,beam),lever=cross(gyro,origin);
    const std::array<Interval,4> a{wx[0]/depth,wx[1]/depth,wy[0]/depth,wy[1]/depth};
    const std::array<Interval,2> c{dot(spin,bx)+(dot(lever,bx)+wx[2]*vertical.local_vertical_velocity_mps)/depth,
        dot(spin,by)+(dot(lever,by)+wy[2]*vertical.local_vertical_velocity_mps)/depth};
    const double duration=double(p.original_timing[3].integration_us)/1000000.;
    const Interval dt{down(duration),up(duration)};
    std::array<Interval,2> z;
    for(size_t i=0;i<2;++i){
        z[i]=(Interval{k[i][0],k[i][0]}*Interval{raw.flow_raw[0],raw.flow_raw[0]}+
            Interval{k[i][1],k[i][1]}*Interval{raw.flow_raw[1],raw.flow_raw[1]}+enclose(0,model.flow_integral_error_rad[i]))/dt;
        // avg(A*v) differs from avg(A)*avg(v) under changing motion.
        // |v(t)-avg(v)| <= acceleration_bound * exposure_duration. Bound
        // that residual without assuming independent segment/shared errors.
        const double variation=up(up(model.planar_acceleration_bound_mps2*dt.upper)*up(magnitude(a[2*i])+magnitude(a[2*i+1])));
        z[i]=z[i]-c[i]+enclose(0,up(variation+model.projection_error_radps));
    }
    const auto determinant=a[0]*a[3]-a[1]*a[2];
    if(!valid(determinant)||(determinant.lower<=0&&determinant.upper>=0))return reject(GeometryError::GeometryDomain);
    const std::array<Interval,3> result{height,(a[3]*z[0]-a[1]*z[1])/determinant,(a[0]*z[1]-a[2]*z[0])/determinant};
    for(auto value:result)if(!valid(value))return reject(GeometryError::UnboundedArithmetic);
    out.enclosure=result;out.available=true;out.error=GeometryError::None;return out;
}
} // namespace practical_native
