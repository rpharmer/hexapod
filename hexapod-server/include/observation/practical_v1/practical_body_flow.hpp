// Versioned observation-only copy of the frozen block-v1 processing kernel.
// Original files/qualification remain immutable. Only namespaces are relocated;
// historical test-local comments below describe the preserved synthetic scope.
#pragma once
#include "practical_joint_geometry.hpp"
#include "practical_multirate_height.hpp"

// Test-local exposure observation. "Body heading" is a level frame at the
// midpoint, NOT the tilted body frame or the world frame. No absolute yaw is
// consumed and no temporal fusion across different heading frames is implied.
namespace practical_observation_v1::body_flow {
namespace j=joint;
enum Input:size_t {
    Height,Roll,Pitch,RelativeHeading,GyroX,GyroY,GyroZ,VerticalVelocity,
    FlowX,FlowY,ScaleX,ScaleY,UnusedX,UnusedY,UnusedZ,CameraX,CameraY,CameraZ
};
struct Bundle {
    j::InputVector mean{};j::InputCovariance covariance{};
    j::Vector camera_x{1,0,0},camera_y{0,-1,0};
    std::array<j::Segment,j::kMaxSegments> segments{};
    size_t segment_count{1};
    uint64_t sequence{},epoch{},exposure_end_us{};
};
struct Observation {
    j::Observation value{};
    const char* frame{"gravity_aligned_body_heading_at_exposure_midpoint"};
    bool available{};
    bool control_authority{false},uncertainty_qualified{false};
};
inline Observation project(const Bundle& b){
    Observation out;
    const auto reject=[&](const char* why){out.value.reason=why;return out;};
    if(!b.epoch)return reject("invalid_epoch");
    // These slots were sonar mount coordinates in the older range projector.
    // Reject rather than silently discard unused evidence/covariance.
    for(size_t i=UnusedX;i<=UnusedZ;++i){
        if(b.mean[i]!=0)return reject("unexpected_sonar_input");
        for(size_t k=0;k<j::kInputs;++k)if(b.covariance[i][k]!=0||b.covariance[k][i]!=0)
            return reject("unexpected_sonar_covariance");
    }
    // Mean heading is a gauge choice. Uncertainty here, if supplied, describes
    // relative exposure registration error, never an absolute world heading.
    if(b.mean[RelativeHeading]!=0)return reject("reference_heading_not_zero");
    j::Bundle raw;
    raw.mean=b.mean;raw.covariance=b.covariance;raw.camera_x=b.camera_x;raw.camera_y=b.camera_y;
    raw.segments=b.segments;raw.segment_count=b.segment_count;
    raw.sequence=b.sequence;raw.epoch=b.epoch;raw.exposure_end_us=b.exposure_end_us;
    raw.independent_segment_errors=false; // history samples share filter errors
    out.value=j::projectGeometry(raw,j::ClearanceInput::BodyOriginHeight);
    if(out.value.valid){
        out.available=out.value.covariance[0][0]<=.02*.02&&
            out.value.covariance[1][1]<=.06*.06&&out.value.covariance[2][2]<=.06*.06;
        out.value.reason=out.available?"local_heading_exposure_velocity_observation":"uncertainty_envelope";
    }
    return out;
}

// All six attitude/rate errors may be correlated with one another. Their
// correlation with the height filter is unknown. 2*diag(P_height,P_context)
// is an upper covariance bound for arbitrary cross-block correlation. The
// projection separately bounds arbitrary cross-segment correlation by Cauchy.
struct Context {
    std::array<double,6> mean{}; // roll, pitch, relative heading, body gyro XYZ
    std::array<std::array<double,6>,6> covariance{};
    uint64_t time_us{},oldest_input_us{},epoch{};
    bool synthetic_exact{};
};
inline bool setSegment(Bundle& b,size_t index,const multirate::View& height,const Context& c){
    if(!b.sequence||!b.epoch||!b.segment_count||b.segment_count>j::kMaxSegments||index>=b.segment_count||
       !height.available||height.epoch!=b.epoch||c.epoch!=b.epoch||!c.synthetic_exact||
       !multirate::positive(height.state.covariance))return false;
    uint64_t duration=0,before=0;
    for(size_t k=0;k<b.segment_count;++k){
        if(!b.segments[k].duration_us)return false;
        duration+=b.segments[k].duration_us;
        if(k<index)before+=b.segments[k].duration_us;
    }
    if(duration>40000||b.exposure_end_us<=duration)return false;
    const uint64_t midpoint=b.exposure_end_us-duration+before+b.segments[index].duration_us/2;
    const auto& s=height.state;
    if(s.time_us!=midpoint||c.time_us!=midpoint||!c.oldest_input_us||c.oldest_input_us>midpoint||
       midpoint-c.oldest_input_us>50000||!s.imu_time_us||s.imu_time_us>midpoint||
       midpoint-s.imu_time_us>multirate::Estimator::kImuFreshUs||!s.range_time_us||
       s.range_time_us>midpoint||midpoint-s.range_time_us>multirate::Estimator::kRangeAgeUs||
       !j::detail::unit(b.camera_x)||!j::detail::unit(b.camera_y))return false;
    for(double value:c.mean)if(!std::isfinite(value))return false;
    for(double value:s.mean)if(!std::isfinite(value))return false;
    for(size_t i=0;i<6;++i)if(c.covariance[i][i]<0)return false;
    if(!practical_observation_v1::covariance_detail::covariancePsd(c.covariance,6))return false;
    auto segment=b.segments[index];segment.covariance={};
    segment.offset[0]=s.mean[0]-b.mean[Height];
    segment.offset[7]=s.mean[1]-b.mean[VerticalVelocity];
    for(size_t i=0;i<6;++i)segment.offset[i+1]=c.mean[i]-b.mean[i+1];
    segment.covariance[0][0]=2*s.covariance[0][0];
    segment.covariance[7][7]=2*s.covariance[1][1];
    segment.covariance[0][7]=segment.covariance[7][0]=2*s.covariance[0][1];
    for(size_t i=0;i<6;++i)for(size_t k=0;k<6;++k)segment.covariance[i+1][k+1]=2*c.covariance[i][k];
    b.segments[index]=segment;return true;
}
} // namespace practical_observation_v1::body_flow
