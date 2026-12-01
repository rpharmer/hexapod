#include "leg_ik.hpp"
#include "types.hpp"

#include <cmath>

namespace {

struct IKCandidate {
  double q1{0.0};
  double q2{0.0};
  double q3{0.0};
  double knee_height{0.0};
};

IKCandidate buildCandidate(const double q1,
                           const double Dclamped,
                           const double s3,
                           const double rhoSolved,
                           const double zSolved,
                           const LegGeometry& leg)
{
  IKCandidate candidate{};
  candidate.q1 = q1;
  candidate.q3 = std::atan2(s3, Dclamped);
  candidate.q2 =
      std::atan2(zSolved, rhoSolved) -
      std::atan2(leg.tibiaLength.value * std::sin(candidate.q3),
                 leg.femurLength.value + leg.tibiaLength.value * std::cos(candidate.q3));
  // Compare femur joint height in the leg frame. The higher knee is the
  // physical knee-up branch, and servo sign mirroring is applied after this
  // joint-space choice is made.
  candidate.knee_height = leg.femurLength.value * std::sin(candidate.q2);
  return candidate;
}

bool jointSourceCanHold(const JointStateQuality& quality)
{
  if (!quality.position_valid) {
    return false;
  }
  switch (quality.source) {
    case JointStateSource::Measured:
    case JointStateSource::Simulated:
      return true;
    case JointStateSource::ObserverEstimate:
      return quality.confidence >= 0.45;
    case JointStateSource::CommandEcho:
    case JointStateSource::None:
    default:
      return false;
  }
}

bool apply_source_aware_leg_fallback(const RobotState& est,
                                     const JointTargets& last_commanded,
                                     const std::array<bool, kNumLegs>& have_last_commanded,
                                     JointTargets& joints,
                                     int legID)
{
  const std::size_t leg_index = static_cast<std::size_t>(legID);
  if (jointSourceCanHold(est.joint_state_quality[leg_index])) {
    for (int joint = 0; joint < kJointsPerLeg; ++joint) {
      joints.leg_states[legID].joint_state[joint].pos_rad =
          est.leg_states[legID].joint_state[joint].pos_rad;
    }
    return true;
  }
  if (have_last_commanded[leg_index]) {
    joints.leg_states[legID] = last_commanded.leg_states[leg_index];
    return true;
  }
  return false;
}

} // namespace

LegIK::LegIK(HexapodGeometry geometry) : hexGeo(geometry) {}


JointTargets LegIK::solve(const RobotState& est,
                          const LegTargets& targets,
                          const SafetyState& safety) {
  JointTargets joints{};
  last_reach_clamp_hit_.fill(false);

  for (int legID = 0; legID < kNumLegs; legID++) {
    bool reach_clamped = false;
    const bool solved = solveOneLeg(joints.leg_states[legID],
                                    targets.feet[legID],
                                    hexGeo.legGeometry[legID],
                                    reach_clamped);
    last_reach_clamp_hit_[static_cast<std::size_t>(legID)] = reach_clamped;
    const bool use_fallback = !solved || !safety.leg_enabled[legID];
    if (use_fallback) {
      (void)apply_source_aware_leg_fallback(
          est, last_commanded_targets_, have_last_commanded_target_, joints, legID);
    }
    last_commanded_targets_.leg_states[legID] = joints.leg_states[legID];
    have_last_commanded_target_[static_cast<std::size_t>(legID)] = true;
  }

  return joints;
}

std::optional<LegState> LegIK::solveReachableFoot(const FootTarget& foot, const LegGeometry& leg) {
  LegState joints{};
  bool reach_clamped = false;
  const Vec3 p = foot.pos_body_m;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !solveOneLeg(joints, foot, leg, reach_clamped) || reach_clamped) {
    return std::nullopt;
  }
  return joints;
}

bool LegIK::solveOneLeg(LegState& out,
                        const FootTarget& foot,
                        const LegGeometry& leg,
                        bool& reach_clamped) {
  // Transform foot target coordinates so they are relative to Coxa mount
  const Vec3 relativeToCoxa = foot.pos_body_m - leg.bodyCoxaOffset;
  const Mat3 R_leg = legFromBodyFrame(leg);
  const Vec3 footLeg = R_leg * relativeToCoxa;

  const double x = footLeg.x;
  const double y = footLeg.y;
  const double z = footLeg.z;

  // --------------------------------------------------------
  // 1) Coxa angle
  // --------------------------------------------------------
  const double q1 = std::atan2(y, x);
  
  // Horizontal distance from coxa axis to foot
  const double r = std::hypot(x, y);
  
  // Effective horizontal distance for femur+tibia plane
  const double rho = r - leg.coxaLength.value;
  
  // 2D distance from femur joint to foot
  const double d = std::hypot(rho, z);

  const double minReach = std::fabs(leg.femurLength.value - leg.tibiaLength.value);
  const double maxReach = leg.femurLength.value + leg.tibiaLength.value;

  // Clamp out-of-reach requests to the closest solvable configuration instead of
  // rejecting the whole leg update and snapping to estimator fallback angles.
  const double clampedD = clamp(d, minReach, maxReach);
  reach_clamped = std::abs(clampedD - d) > 1e-12;
  const double reachScale = (d > 1e-9) ? (clampedD / d) : 1.0;
  const double rhoSolved = rho * reachScale;
  const double zSolved = z * reachScale;

  // --------------------------------------------------------
  // 2) Tibia angle by law of cosines
  // --------------------------------------------------------
  const double D =
      (rhoSolved * rhoSolved + zSolved * zSolved - leg.femurLength.value * leg.femurLength.value -
       leg.tibiaLength.value * leg.tibiaLength.value) /
      (2.0 * leg.femurLength.value * leg.tibiaLength.value);

  const double Dclamped = clamp(D, -1.0, 1.0);

  // The two sqrt(1 - D^2) signs are the two valid knee configurations. Choose the branch
  // with the higher femur joint, which is the physical knee-up solution.
  const double s3abs = std::sqrt(std::max(0.0, 1.0 - Dclamped * Dclamped));
  const IKCandidate branch_a =
      buildCandidate(q1, Dclamped, -s3abs, rhoSolved, zSolved, leg);
  const IKCandidate branch_b =
      buildCandidate(q1, Dclamped, +s3abs, rhoSolved, zSolved, leg);

  const IKCandidate& best = (branch_a.knee_height >= branch_b.knee_height) ? branch_a : branch_b;

  out.joint_state[0].pos_rad = AngleRad{best.q1};
  out.joint_state[1].pos_rad = AngleRad{best.q2};
  out.joint_state[2].pos_rad = AngleRad{best.q3};
  out = leg.servo.toServoAngles(out);

  return true;
}
