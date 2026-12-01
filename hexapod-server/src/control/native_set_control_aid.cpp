#include "native_set_control_aid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace native_control {
namespace {
using Interval = observation::Interval;
double down(double x) { return std::nextafter(x, -std::numeric_limits<double>::infinity()); }
double up(double x) { return std::nextafter(x, std::numeric_limits<double>::infinity()); }
Interval add(Interval a, Interval b) { return {down(a.lower + b.lower), up(a.upper + b.upper)}; }
Interval scale(Interval a, double s) {
    return s >= 0 ? Interval{down(a.lower*s), up(a.upper*s)} : Interval{down(a.upper*s), up(a.lower*s)};
}
Interval multiply(Interval a, Interval b) {
    const std::array<double,4> products{a.lower*b.lower,a.lower*b.upper,a.upper*b.lower,a.upper*b.upper};
    return {down(*std::min_element(products.begin(),products.end())),up(*std::max_element(products.begin(),products.end()))};
}
Interval widen(Interval a, double e) { return add(a, {-e,e}); }
bool sameContext(const observation::Context& a, const observation::Context& b) {
    return a.profile_revision == b.profile_revision && a.source_epoch == b.source_epoch &&
        a.clock_domain == b.clock_domain && a.streams == b.streams && a.model_sha256 == b.model_sha256 &&
        a.initial_prior_sha256 == b.initial_prior_sha256 && a.frame == b.frame && a.provenance == b.provenance;
}
bool positive(double x) { return std::isfinite(x) && x > 0; }
bool nonnegative(double x) { return std::isfinite(x) && x >= 0; }
bool narrow(Interval x, double width) {
    return observation::valid(x) && up(x.upper-x.lower) <= width;
}
uint64_t expiry(uint64_t time, uint64_t age) {
    return time > std::numeric_limits<uint64_t>::max()-age ? std::numeric_limits<uint64_t>::max() : time+age;
}
}

bool Settings::valid() const {
    if (!enabled) return true;
    if (!simulation || recovery_samples < 2 || recovery_samples > 100 ||
        (simulation->point_velocity_frame!=PointVelocityFrame::World && simulation->point_velocity_frame!=PointVelocityFrame::Body)) return false;
    const auto& p=*simulation;const auto& c=p.expected;
    if (!c.profile_revision || !c.source_epoch || !observation::timing::nonzero(c.clock_domain) ||
        c.frame != observation::Frame::ReviewedLocalGravityAligned ||
        c.provenance != observation::Provenance::DeclaredSyntheticModel || !observation::nonzero(c.initial_prior_sha256)) return false;
    for (size_t k=0;k<4;++k)
        if (!observation::timing::nonzero(c.streams[k]) || !observation::nonzero(c.model_sha256[k])) return false;
    return std::isfinite(p.world_from_local_yaw_rad) && std::abs(p.world_from_local_yaw_rad)<=3.14159265358979323846 && std::isfinite(p.ground_world_z_m) &&
        nonnegative(p.horizontal_acceleration_bound_mps2) && nonnegative(p.vertical_acceleration_bound_mps2) &&
        positive(p.max_height_width_m) && positive(p.max_vertical_velocity_width_mps) && positive(p.max_planar_velocity_width_mps) &&
        p.max_planar_prediction_us<=150000;
}

void SimulationIntervalAid::reset() {
    last_now_=last_raw_=last_analysis_=last_revision_=last_flow_=0;consistent_=0;
    last_accepted_flow_.reset();last_flow_analysis_us_=0;
}
void SimulationIntervalAid::reject(RobotState& estimated, const char* reason) {
    consistent_=0;estimated.native_set_control={};
    estimated.native_set_control.planar_measurement_analysis_us=last_flow_analysis_us_;
    if(last_accepted_flow_) estimated.native_set_control.flow_sequence=last_accepted_flow_->support[3].sequence;
    last_accepted_flow_.reset();last_flow_analysis_us_=0;
    estimated.native_set_control.enabled=true;estimated.native_set_control.reason=reason;
    estimated.valid=false;estimated.has_valid_flag=true;
    // Not a measured velocity, even in this simulation experiment.
    estimated.estimation_evidence.planar_velocity_aided=false;
}
void SimulationIntervalAid::busUnavailable(RobotState& estimated) {
    if (settings_.enabled) reject(estimated,"bus_unavailable");
}

void SimulationIntervalAid::apply(const RobotState& raw, RobotState& est,
    const std::optional<observation::Snapshot>& value, TimePointUs now) {
    if (!settings_.enabled) return; // Byte/semantic compatibility for the default path.
    if (!settings_.valid()) return reject(est,"invalid_settings");
    if (!now.value || now.value<last_now_ || raw.timestamp_us.value<last_raw_) return reject(est,"clock_reversal");
    last_now_=now.value;last_raw_=raw.timestamp_us.value;
    if (!raw.bus_ok) return reject(est,"bus_unavailable");
    if (!raw.estimation_evidence.simulated || !est.estimation_evidence.simulated) return reject(est,"not_simulated");
    if (!raw.valid || !est.valid || !est.has_body_twist_state || !raw.sample_id || !raw.timestamp_us.value || raw.timestamp_us.value>now.value ||
        est.timestamp_us.value!=raw.timestamp_us.value || est.sample_id!=raw.sample_id)
        return reject(est,"base_unavailable");
    if (!value) return reject(est,"missing_observation");
    const auto& o=*value;const auto& p=*settings_.simulation;
    if (!sameContext(o.context,p.expected)) return reject(est,"context_mismatch");
    for (auto reason:o.reasons)
        if (reason==observation::Reason::SourceFault || reason==observation::Reason::QueueLoss ||
            reason==observation::Reason::DeadlineMiss || reason==observation::Reason::Invalid)
            return reject(est,"source_unavailable");
    // A cached observation must be valid at its actual sampling time. Validate
    // current vertical support independently; an expired flow observation may
    // NOT masquerade as a new measurement just because raw bus/IMU is fresh.
    if (!observation::validAt(o,o.sampled_us) || o.sampled_us>now.value) return reject(est,"invalid_or_stale");
    if (!o.vertical) return reject(est,"missing_output");
    auto vertical_only=o;vertical_only.height.reset();vertical_only.planar.reset();
    vertical_only.reasons[0]=vertical_only.reasons[2]=observation::Reason::MissingInput;
    if (!observation::validAt(vertical_only,now.value)) return reject(est,"invalid_or_stale");
    const bool fresh_flow=o.planar && observation::fresh(o.planar->oldest_fast_us,now.value,50000) &&
        observation::fresh(o.planar->oldest_range_us,now.value,150000);
    // The observer can report HistoryUnavailable as MissingInput before it
    // constructs an expired exposure. Current vertical support must still pass;
    // missing model, explicit faults and queue/deadline fences never coast.
    const bool flow_gap=(o.planar && !fresh_flow) || (!o.planar &&
        (o.reasons[2]==observation::Reason::Stale || o.reasons[2]==observation::Reason::MissingInput));
    const bool predicted=!fresh_flow && flow_gap && last_accepted_flow_ && p.max_planar_prediction_us &&
        observation::fresh(last_flow_analysis_us_,raw.timestamp_us.value,p.max_planar_prediction_us);
    if (!fresh_flow && !predicted) return reject(est,flow_gap?"prediction_unavailable":"missing_output");
    const auto& v=*o.vertical;const auto f=fresh_flow?*o.planar:*last_accepted_flow_;
    // Even when using a stored state, a source's newer packet may not rewind IDs.
    if (o.planar && o.planar->support[3].sequence<last_flow_) return reject(est,"reordered_observation");
    if (v.analysis_us>raw.timestamp_us.value || f.latest_end_us>raw.timestamp_us.value) return reject(est,"future_observation");
    if (o.evaluated_us<last_analysis_ || v.revision<last_revision_ || f.support[3].sequence<last_flow_)
        return reject(est,"reordered_observation");

    const double elapsed=double(raw.timestamp_us.value-v.analysis_us)*1e-6;
    const Interval duration{std::max(0.,down(elapsed)),up(elapsed)};
    const double dt=duration.upper;
    const double az=p.vertical_acceleration_bound_mps2;
    const auto height=add(widen(add(v.height_m,multiply(v.speed_mps,duration)),up(.5*az*dt*dt)),{p.ground_world_z_m,p.ground_world_z_m});
    const auto vz=widen(v.speed_mps,up(az*dt));
    // The oldest possible exposure start is a conservative bound on the
    // distance from the mean to the endpoint. Never relabel an exposure mean
    // as instantaneous velocity. Acceleration is declared in the fixed local frame.
    const double age=up(double(raw.timestamp_us.value-f.earliest_start_us)*1e-6);
    const double e=up(p.horizontal_acceleration_bound_mps2*age);
    const auto lx=widen(f.mean_velocity_mps[0],e),ly=widen(f.mean_velocity_mps[1],e);
    const double c=std::cos(p.world_from_local_yaw_rad),s=std::sin(p.world_from_local_yaw_rad);
    // Enclose elementary trig rounding as well as arithmetic rounding.
    const double trig_error=up(8*std::numeric_limits<double>::epsilon()*(std::max(std::abs(lx.lower),std::abs(lx.upper))+std::max(std::abs(ly.lower),std::abs(ly.upper))));
    const std::array<Interval,2> velocity{
        widen(add(scale(lx,c),scale(ly,-s)),trig_error),widen(add(scale(lx,s),scale(ly,c)),trig_error)};
    if (!narrow(height,p.max_height_width_m) || !narrow(vz,p.max_vertical_velocity_width_mps) ||
        !narrow(velocity[0],p.max_planar_velocity_width_mps) || !narrow(velocity[1],p.max_planar_velocity_width_mps))
        return reject(est,"bounds_too_wide");
    auto& body=est.body_twist_state;
    for (double x:{body.body_trans_m.z,body.body_trans_mps.x,body.body_trans_mps.y,body.body_trans_mps.z,
                  body.twist_pos_rad.x,body.twist_pos_rad.y,body.twist_pos_rad.z})
        if (!std::isfinite(x)) return reject(est,"nonfinite_base");
    std::array<Interval,3> control_velocity{velocity[0],velocity[1],vz};
    if (p.point_velocity_frame==PointVelocityFrame::Body) {
        const auto& angle=body.twist_pos_rad;
        const auto body_from_world=(Mat3::rotZ(angle.z)*Mat3::rotY(angle.y)*Mat3::rotX(angle.x)).transpose();
        const auto world=control_velocity;
        for (size_t row=0;row<3;++row) {
            control_velocity[row]={0,0};
            double magnitude=0;
            for (size_t col=0;col<3;++col) {
                control_velocity[row]=add(control_velocity[row],scale(world[col],body_from_world.m[row][col]));
                magnitude+=std::max(std::abs(world[col].lower),std::abs(world[col].upper));
            }
            control_velocity[row]=widen(control_velocity[row],up(32*std::numeric_limits<double>::epsilon()*magnitude));
            if (!narrow(control_velocity[row],row==2?p.max_vertical_velocity_width_mps:p.max_planar_velocity_width_mps))
                return reject(est,"body_bounds_too_wide");
        }
    }
    uint64_t expires=expiry(o.evaluated_us,50000);
    for (uint64_t t:{v.raw_support_us,v.attitude_support_us}) expires=std::min(expires,expiry(t,50000));
    expires=std::min(expires,expiry(v.range_support_us,150000));
    if (fresh_flow) {
        expires=std::min(expires,expiry(f.oldest_fast_us,50000));
        expires=std::min(expires,expiry(f.oldest_range_us,150000));
        if (!last_accepted_flow_ || f.support[3].sequence>last_flow_) {
            last_accepted_flow_=f;last_flow_analysis_us_=o.evaluated_us;
        }
    } else {
        expires=std::min(expires,expiry(last_flow_analysis_us_,p.max_planar_prediction_us));
    }
    const bool advancing=o.evaluated_us>last_analysis_ && v.revision>last_revision_ && f.support[3].sequence>last_flow_;
    if (advancing) consistent_=std::min(settings_.recovery_samples,consistent_+1);
    last_analysis_=o.evaluated_us;last_revision_=v.revision;last_flow_=f.support[3].sequence;
    est.native_set_control={true,false,"warming",consistent_,o.evaluated_us,raw.timestamp_us.value,expires,
                            f.support[3].sequence,height,vz,velocity};
    est.native_set_control.planar_predicted=predicted;
    est.native_set_control.planar_measurement_analysis_us=last_flow_analysis_us_;
    if (consistent_<settings_.recovery_samples) {
        est.valid=false;est.has_valid_flag=true;est.estimation_evidence.planar_velocity_aided=false;return;
    }
    // Deliberately named nearest-point policy. No posterior or confidence claim.
    body.body_trans_m.z=std::clamp(body.body_trans_m.z,height.lower,height.upper);
    body.body_trans_mps.z=std::clamp(body.body_trans_mps.z,control_velocity[2].lower,control_velocity[2].upper);
    body.body_trans_mps.x=std::clamp(body.body_trans_mps.x,control_velocity[0].lower,control_velocity[0].upper);
    body.body_trans_mps.y=std::clamp(body.body_trans_mps.y,control_velocity[1].lower,control_velocity[1].upper);
    est.native_set_control.applied=true;est.native_set_control.reason=predicted?"simulation_predicted":"simulation_projected";
    est.estimation_evidence.planar_velocity_aided=true;
}
} // namespace native_control
