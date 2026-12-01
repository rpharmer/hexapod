#include "sonar_height_aid.hpp"
#include "geometry_config.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string_view>

namespace server_sonar {
namespace {
constexpr double kMaxInnovationM = .050, kConsistencyM = .010;
constexpr double kBlend = .25, kMaxCorrectionM = .020, kCorrectionRateMps = .010;
constexpr uint64_t kMaxAidAgeUs = 150000, kMaxStateAgeUs = 100000;
constexpr uint32_t kRequiredDistinctSamples = 3;
constexpr uint64_t kHistoryWindowUs = 500000, kPhysicalReadBudgetUs = 30000, kSupportHandoverUs = 250000;
constexpr double kWalkPlanarRateMps = .25, kWalkVerticalRateMps = .10, kWalkAngularRateRadps = .35;
constexpr double kMaxTemporalSpanM = .010, kLegVetoRadiusM = .030;
bool finite(const Vec3& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
double dot(const Vec3& a, const Vec3& b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
bool walkMotionSafe(const RobotState& est) {
    const auto v = est.body_twist_state.body_trans_mps.raw();
    return std::hypot(v.x, v.y) <= kWalkPlanarRateMps && std::abs(v.z) <= kWalkVerticalRateMps &&
        vecNorm(est.body_twist_state.twist_vel_radps.raw()) <= kWalkAngularRateRadps;
}
Mat3 rotation(const Vec3& angles) {
    BodyPose pose; pose.roll = AngleRad{angles.x}; pose.pitch = AngleRad{angles.y}; pose.yaw = AngleRad{angles.z};
    return pose.rotationBodyToWorld();
}
}
double predictedLegReturn(const RobotState& state, const hexapod_bridge::sonar::Mount& mount,
                          const HexapodGeometry& geometry) {
    if (!mount.configured || !hexapod_bridge::sonar::valid_mount(mount)) return 0;
    const Vec3 origin{mount.position_m[0], mount.position_m[1], mount.position_m[2]};
    const Vec3 ray{mount.beam_axis[0]*4, mount.beam_axis[1]*4, mount.beam_axis[2]*4};
    double nearest = -1;
    for (size_t leg = 0; leg < state.leg_states.size(); ++leg) {
        const auto& g = geometry.legGeometry[leg];
        const auto joints = g.servo.toJointAngles(state.leg_states[leg]);
        const double q1 = joints.joint_state[COXA].pos_rad.value;
        const double q2 = joints.joint_state[FEMUR].pos_rad.value;
        const double q3 = joints.joint_state[TIBIA].pos_rad.value;
        if (!std::isfinite(q1) || !std::isfinite(q2) || !std::isfinite(q3) ||
            !(g.coxaLength.value > 0) || !(g.femurLength.value > 0) || !(g.tibiaLength.value > 0)) return 0;
        const Mat3 r = bodyFromLegFrame(g);
        auto point = [&](double reach, double z) {
            return g.bodyCoxaOffset.raw() + r * Vec3{reach*std::cos(q1), reach*std::sin(q1), z};
        };
        const Vec3 hip = g.bodyCoxaOffset.raw();
        const Vec3 coxa = point(g.coxaLength.value, 0);
        const Vec3 knee = point(g.coxaLength.value + g.femurLength.value*std::cos(q2), g.femurLength.value*std::sin(q2));
        const Vec3 foot = point(g.coxaLength.value + g.femurLength.value*std::cos(q2) +
            g.tibiaLength.value*std::cos(q2+q3), g.femurLength.value*std::sin(q2) + g.tibiaLength.value*std::sin(q2+q3));
        const std::array<Vec3, 4> points{hip, coxa, knee, foot};
        for (size_t j = 0; j < 3; ++j) {
            const Vec3 segment = points[j+1] - points[j], delta = origin - points[j];
            const double a = dot(ray, ray), b = dot(ray, segment), c = dot(segment, segment);
            const double d = dot(ray, delta), e = dot(segment, delta), denom = a*c-b*b;
            double u = denom > 1e-12 ? std::clamp((b*e-c*d)/denom, 0.0, 1.0) : 0;
            double t = c > 1e-12 ? (b*u+e)/c : 0;
            if (c <= 1e-12 || t < 0) { t = 0; u = std::clamp(-d/a, 0.0, 1.0); }
            else if (t > 1) { t = 1; u = std::clamp((b-d)/a, 0.0, 1.0); }
            if (!finite(points[j]) || !finite(points[j+1])) return 0;
            if (vecNorm(delta + ray*u - segment*t) <= kLegVetoRadiusM) {
                const double along = std::max(0.0, 4*u-kLegVetoRadiusM);
                if (nearest < 0 || along < nearest) nearest = along;
            }
        }
    }
    return nearest;
}
void HeightAid::walkingInnovation(const hexapod_bridge::sonar::View& v, uint64_t now) {
    if (v.sample.stream == walking_stream_ && v.sample.sequence == walking_sequence_) return;
    walking_stream_ = v.sample.stream; walking_sequence_ = v.sample.sequence;
    walking_cache_valid_ = walking_bound_valid_ = false; walking_reason_ = "motion_history_unavailable";
    const uint64_t age = *v.age_upper_us + (v.simulated ? 0 : kPhysicalReadBudgetUs);
    if (now < age || history_.empty() || history_.front().time_us > now-age) return;
    const uint64_t earliest = now-age;
    double lo = std::numeric_limits<double>::infinity(), hi = -lo;
    for (size_t i = 0; i < history_.size(); ++i) {
        const auto& p = history_[i];
        if (i+1 < history_.size() && history_[i+1].time_us < earliest) continue;
        if (p.support < 3) { walking_reason_ = "motion_history_unsupported"; return; }
        if (!p.walk_motion_safe) { walking_reason_ = "motion_history_fast"; return; }
        if (p.leg_return_m >= 0 && p.leg_return_m <= v.sample.distance_m+kLegVetoRadiusM) {
            walking_reason_ = "predicted_leg_obstruction"; return;
        }
        const Mat3 r = rotation(p.orientation);
        const auto offset = r * Vec3{v.mount.position_m[0], v.mount.position_m[1], v.mount.position_m[2]};
        const auto axis = r * Vec3{v.mount.beam_axis[0], v.mount.beam_axis[1], v.mount.beam_axis[2]};
        if (!finite(offset) || !finite(axis) || axis.z > -std::cos(.35)) {
            walking_reason_ = "motion_attitude_rejected"; return;
        }
        const double innovation = settings_.ground_z_m-offset.z-v.sample.distance_m*axis.z-p.position.z;
        lo = std::min(lo, innovation); hi = std::max(hi, innovation);
    }
    if (!std::isfinite(lo) || !std::isfinite(hi)) return;
    // No invented exact acquisition time. Cover motion after the latest
    // robot-state timestamp with the admitted vertical/angular rate envelope.
    const double tail_s = static_cast<double>(now-history_.back().time_us)*1e-6;
    const double lever = std::sqrt(v.mount.position_m[0]*v.mount.position_m[0] +
        v.mount.position_m[1]*v.mount.position_m[1] + v.mount.position_m[2]*v.mount.position_m[2]) + v.sample.distance_m;
    const double pad = (kWalkVerticalRateMps+kWalkAngularRateRadps*lever)*tail_s;
    lo -= pad; hi += pad;
    walking_uncertainty_ = hi-lo; walking_bound_valid_ = true;
    if (walking_uncertainty_ > kMaxTemporalSpanM) { walking_reason_ = "motion_time_ambiguous"; return; }
    if (std::max(std::abs(lo), std::abs(hi)) > kMaxInnovationM) { walking_reason_ = "innovation_rejected"; return; }
    walking_innovation_ = (lo+hi)*.5; walking_cache_valid_ = true; walking_reason_ = "accepted";
}
void HeightAid::reset() {
    last_update_ = {}; stream_ = {}; sequence_ = pulse_ns_ = 0; consistent_ = 0;
    last_height_ = correction_ = 0;
    history_.clear(); last_mode_ = RobotMode::SAFE_IDLE; last_good_sample_us_ = walking_sequence_ = 0;
    walking_stream_ = {}; walking_cache_valid_ = walking_bound_valid_ = false;
}
void HeightAid::apply(const RobotState& raw, RobotState& est,
                      const hexapod_bridge::sonar::View& v, RobotMode mode, TimePointUs now) {
    namespace s = hexapod_bridge::sonar;
    auto& d = est.sonar_height_aid; d = {}; d.enabled = settings_.enabled;
    d.walking_enabled = settings_.walking_enabled;
    const bool walking = settings_.walking_enabled && mode == RobotMode::WALK;
    d.walking = walking;
    if (!settings_.enabled) return;
    d.reason = "invalid_configuration";
    if (!settings_.valid()) { reset(); return; }
    const bool continuous = last_update_.value && now.value > last_update_.value &&
        now.value - last_update_.value <= 100000;
    const double dt = continuous ? (now.value - last_update_.value) * 1e-6 : 0;
    if (!continuous) {
        consistent_ = 0;
        // A clock discontinuity cannot release an old correction as a jump.
        // No aid is applied to this invalid timing sample.
        correction_ = 0;
        history_.clear(); walking_cache_valid_ = false; walking_sequence_ = 0; walking_stream_ = {};
    }
    last_update_ = now;
    d.reason = "invalid_state";
    const bool state_ok = raw.bus_ok && est.bus_ok && est.valid && est.has_body_twist_state &&
        (!raw.has_valid_flag || raw.valid) &&
        raw.timestamp_us.value && now.value >= raw.timestamp_us.value &&
        now.value - raw.timestamp_us.value <= kMaxStateAgeUs &&
        finite(est.body_twist_state.body_trans_m.raw()) &&
        finite(est.body_twist_state.body_trans_mps.raw()) &&
        finite(est.body_twist_state.twist_pos_rad.raw()) &&
        finite(est.body_twist_state.twist_vel_radps.raw());
    if (!state_ok) {
        consistent_ = 0; correction_ = 0; history_.clear();
        walking_cache_valid_ = false; walking_sequence_ = 0; walking_stream_ = {}; return;
    }

    bool eligible = continuous;
    if (!continuous) d.reason = "timing_reset";
    if (settings_.walking_enabled && mode != last_mode_) {
        consistent_ = 0; walking_cache_valid_ = false; walking_sequence_ = 0; walking_stream_ = {};
    }
    last_mode_ = mode;
    if (eligible && mode != RobotMode::STAND && !walking) { eligible = false; d.reason = "stand_only"; }
    int support = 0;
    for (size_t i = 0; i < raw.foot_contacts.size(); ++i)
        if (raw.foot_contacts[i] && est.foot_contacts[i] &&
            est.foot_contact_fusion[i].phase == ContactPhase::ConfirmedStance &&
            est.foot_contact_fusion[i].confidence >= .8f) ++support;
    d.support_count = static_cast<uint32_t>(support);
    double leg_return = -1;
    if (settings_.walking_enabled) {
        if (v.mount.configured && s::valid_mount(v.mount))
            leg_return = predictedLegReturn(raw, v.mount, geometry_config::activeHexapodGeometry());
        PoseSample pose{raw.timestamp_us.value, est.body_twist_state.body_trans_m.raw(),
            est.body_twist_state.twist_pos_rad.raw(), support, walkMotionSafe(est), leg_return};
        if (history_.empty() || pose.time_us > history_.back().time_us) history_.push_back(pose);
        else if (pose.time_us == history_.back().time_us) history_.back() = pose;
        else { history_.clear(); walking_cache_valid_ = false; walking_sequence_ = 0; walking_stream_ = {}; history_.push_back(pose); }
        while (history_.size() > 512 || (history_.size() > 1 && now.value-history_.front().time_us > kHistoryWindowUs))
            history_.pop_front();
        d.history_samples = static_cast<uint32_t>(history_.size());
    }
    if (eligible && support < 3) { eligible = false; d.reason = "insufficient_contact"; }
    if (eligible && (walking ? !walkMotionSafe(est) :
        (vecNorm(est.body_twist_state.body_trans_mps.raw()) > .02 ||
                     vecNorm(est.body_twist_state.twist_vel_radps.raw()) > .20))) {
        eligible = false; d.reason = walking ? "walk_motion_limit" : "not_stationary";
    }
    if (eligible && (!v.fresh || v.health != "fresh_unqualified" || !s::valid(v.sample) ||
        v.sample.status != s::Status::Plausible || !v.age_upper_us || *v.age_upper_us > kMaxAidAgeUs)) {
        eligible = false; d.reason = "stale_or_faulted";
    }
    if (eligible && (!v.mount.configured || !s::valid_mount(v.mount))) {
        eligible = false; d.reason = "invalid_mount";
    }
    if (eligible && walking && leg_return >= 0 && leg_return <= v.sample.distance_m+kLegVetoRadiusM) {
        eligible = false; d.reason = "predicted_leg_obstruction";
    }
    if (eligible && walking) {
        const auto axis = rotation(est.body_twist_state.twist_pos_rad.raw()) *
            Vec3{v.mount.beam_axis[0], v.mount.beam_axis[1], v.mount.beam_axis[2]};
        if (!finite(axis) || axis.z > -std::cos(.35)) { eligible = false; d.reason = "beam_not_downward"; }
    }
    double target = 0, desired = 0;
    if (eligible && walking) {
        walkingInnovation(v, now.value);
        d.has_temporal_bound = walking_bound_valid_; d.temporal_uncertainty_m = walking_uncertainty_;
        if (!walking_cache_valid_) { eligible = false; d.reason = walking_reason_; }
        else {
            d.innovation_m = walking_innovation_;
            target = est.body_twist_state.body_trans_m.z+d.innovation_m;
            d.measured_body_z_m = target; d.has_height = true;
        }
    } else if (eligible) {
        BodyPose pose;
        pose.roll = AngleRad{est.body_twist_state.twist_pos_rad.x};
        pose.pitch = AngleRad{est.body_twist_state.twist_pos_rad.y};
        pose.yaw = AngleRad{est.body_twist_state.twist_pos_rad.z};
        const Mat3 rotation = pose.rotationBodyToWorld();
        const Vec3 offset = rotation * Vec3{v.mount.position_m[0], v.mount.position_m[1], v.mount.position_m[2]};
        const Vec3 axis = rotation * Vec3{v.mount.beam_axis[0], v.mount.beam_axis[1], v.mount.beam_axis[2]};
        if (!finite(offset) || !finite(axis) || axis.z > -std::cos(.35)) {
            eligible = false; d.reason = "beam_not_downward";
        } else {
            target = settings_.ground_z_m - offset.z - v.sample.distance_m * axis.z;
            d.measured_body_z_m = target; d.has_height = true;
            d.innovation_m = target - est.body_twist_state.body_trans_m.z;
            if (!std::isfinite(target) || std::abs(d.innovation_m) > kMaxInnovationM) {
                eligible = false; d.reason = "innovation_rejected";
            }
        }
    }
    if (eligible) {
        const bool changed_stream = v.sample.stream != stream_;
        const bool new_sample = changed_stream || v.sample.sequence > sequence_;
        if (!changed_stream && (v.sample.sequence < sequence_ ||
            (v.sample.sequence == sequence_ && v.sample.pulse_ns != pulse_ns_))) {
            eligible = false; d.reason = "identity_rejected";
        } else if (new_sample) {
            const double comparison = walking ? d.innovation_m : target;
            if (changed_stream || std::abs(comparison - last_height_) > kConsistencyM) consistent_ = 0;
            consistent_ = std::min(kRequiredDistinctSamples, consistent_ + 1);
            stream_ = v.sample.stream; sequence_ = v.sample.sequence;
            pulse_ns_ = v.sample.pulse_ns; last_height_ = comparison; last_good_sample_us_ = now.value;
        }
        if (eligible && consistent_ >= kRequiredDistinctSamples) {
            desired = std::clamp(kBlend * d.innovation_m, -kMaxCorrectionM, kMaxCorrectionM);
            d.accepted = true; d.reason = "accepted";
        } else if (eligible) d.reason = "warming_up";
    }
    if (!eligible) {
        const bool temporary_gap = std::string_view(d.reason) == "insufficient_contact" ||
            std::string_view(d.reason) == "motion_history_unsupported" ||
            (std::string_view(d.reason) == "stale_or_faulted" &&
             (v.health == "stale" || v.health == "fresh_unqualified") && s::valid(v.sample) &&
             v.sample.status == s::Status::Plausible && v.age_upper_us && *v.age_upper_us <= kSupportHandoverUs);
        const bool brief_handover = walking && temporary_gap && last_good_sample_us_ &&
            now.value >= last_good_sample_us_ && now.value-last_good_sample_us_ <= kSupportHandoverUs;
        if (!brief_handover) consistent_ = 0;
    }
    const double previous = correction_;
    const double step = kCorrectionRateMps * dt;
    correction_ += std::clamp(desired - correction_, -step, step);
    correction_ = std::clamp(correction_, -kMaxCorrectionM, kMaxCorrectionM);
    est.body_twist_state.body_trans_m.z += correction_;
    if (dt > 0) est.body_twist_state.body_trans_mps.z += (correction_ - previous) / dt;
    d.correction_m = correction_; d.applied = std::abs(correction_) > 1e-12;
    d.consistent_samples = consistent_; d.sample_sequence = v.sample.sequence;
}
std::string heightAidJson(const RobotState::SonarHeightAidDiagnostics& d) {
    std::ostringstream out; out << std::setprecision(12);
    out << "{\"schema_version\":1,\"enabled\":" << (d.enabled ? "true" : "false")
        << ",\"experimental\":true,\"scope\":\"" << (d.walking_enabled ? "stand_walk_flat_ground" : "stationary_stand_flat_ground")
        << "\",\"walking_enabled\":" << (d.walking_enabled ? "true" : "false")
        << ",\"walking\":" << (d.walking ? "true" : "false")
        << ",\"support_count\":" << d.support_count << ",\"history_samples\":" << d.history_samples
        << ",\"temporal_uncertainty_m\":";
    if (d.has_temporal_bound && std::isfinite(d.temporal_uncertainty_m)) out << d.temporal_uncertainty_m; else out << "null";
    out << ",\"accepted\":"
        << (d.accepted ? "true" : "false") << ",\"applied\":" << (d.applied ? "true" : "false")
        << ",\"reason\":\"" << d.reason << "\",\"sample_sequence\":" << d.sample_sequence
        << ",\"consistent_samples\":" << d.consistent_samples << ",\"measured_body_z_m\":";
    if (d.has_height && std::isfinite(d.measured_body_z_m)) out << d.measured_body_z_m; else out << "null";
    out << ",\"innovation_m\":";
    if (d.has_height && std::isfinite(d.innovation_m)) out << d.innovation_m; else out << "null";
    out << ",\"correction_m\":" << (std::isfinite(d.correction_m) ? d.correction_m : 0) << '}';
    return out.str();
}
}
