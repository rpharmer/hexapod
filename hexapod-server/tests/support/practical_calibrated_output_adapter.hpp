#pragma once
#include "practical_calibrated_outputs.hpp"
#include "practical_body_flow_worker.hpp"

namespace practical_local::tail {
// Test-only description of new prediction regions on an unchanged worker
// payload. A cached read performs NO density scoring, fitting, prediction or
// device I/O. The original point/covariance/times are retained, never refreshed.
struct CalibratedView {
    body_flow::async::Payload observation{};
    std::array<double,3> thresholds{};
    uint64_t density_signature{};
    size_t calibration_samples{},calibration_rank{};
    size_t calibration_groups{};JointScore method{JointScore::Density};RegionExtent extent{};
    bool available{};
    static constexpr bool control_authority=false,uncertainty_qualified=false;
    const char* reason{"uninitialized"};
};
inline CalibratedView describeRegions(const body_flow::async::Payload& observation,const OutputRegions& calibration,
                                     const Density& shape,CalibrationContext context,uint64_t now){
    CalibratedView out;out.observation=observation;
    const auto reject=[&](const char* why){out.reason=why;return out;};
    if(!calibration.matches(shape,context)||context.source_epoch!=observation.epoch)return reject("calibration_scope_mismatch");
    if(!observation.available||observation.control_authority||observation.uncertainty_qualified)return reject("observation_not_unqualified_available");
    if(observation.frame!=body_flow::async::Frame::GravityAlignedBodyHeadingAtExposureMidpoint)return reject("wrong_frame");
    if(!observation.flow_sequence||!observation.time_us||!observation.exposure_start_us||!observation.exposure_us||observation.exposure_us>40000||
       observation.exposure_start_us>UINT64_MAX-observation.exposure_us||observation.exposure_start_us+observation.exposure_us>now||
       observation.time_us!=observation.exposure_start_us+observation.exposure_us/2)return reject("inconsistent_exposure_time");
    if(!observation.oldest_fast_us||!observation.oldest_range_us||now<observation.oldest_fast_us||now<observation.oldest_range_us||
       now-observation.oldest_fast_us>50000||now-observation.oldest_range_us>150000)return reject("evidence_expired");
    if(observation.queue_us>50000||observation.compute_us>50000-observation.queue_us)return reject("worker_deadline_miss");
    for(double value:observation.mean)if(!std::isfinite(value))return reject("invalid_point_estimate");
    if(observation.covariance[0][0]>.02*.02||observation.covariance[1][1]>.06*.06||observation.covariance[2][2]>.06*.06||
       !standardizedError({},observation.covariance))return reject("covariance_or_std_envelope");
    out.thresholds=calibration.thresholds();out.calibration_samples=calibration.samples();out.calibration_rank=calibration.rank();
    out.method=calibration.method();out.calibration_groups=calibration.groups();
    if(calibration.method()==JointScore::BlockMaximum){const auto extent=blockExtent(calibration,observation.covariance);
        if(extent)out.extent=*extent;if(!extent||!extent->useful)return reject("prediction_region_too_wide");}
    out.density_signature=shape.signature();out.available=true;out.reason="test_only_calibrated_exposure_regions";return out;
}
} // namespace practical_local::tail
