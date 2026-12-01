#include "hexapod-common.hpp"
#include "protocol_codec.hpp"
#include "hexapod-client.hpp"
#include "firmware_context.hpp"
#include "framing.hpp"
#include "payload_decode.hpp"

#include <cstring>
#include <cmath>

namespace {

constexpr float kCalibrationEndRad = 0.7853981633974483f; // 45 degrees

void nackInvalidPayloadLength(FirmwareContext& ctx, uint16_t seq, payload::DecodeStatus)
{
  ctx.serial.send_packet(seq, NACK, {INVALID_PAYLOAD_LENGTH});
}

} // namespace

void handleSetAngleCommand(FirmwareContext& ctx, uint16_t seq, const std::vector<uint8_t>& payload)
{
  if(ctx.targetWatchdog.enabled)
  {
    ctx.serial.send_packet(seq, NACK, {BUSY_NOT_READY});
    return;
  }
  uint8_t servo = 0;
  float angle = 0.0f;
  if(!payload::decode_two_scalars_exact_or_report(payload,
                                                  servo,
                                                  angle,
                                                  [&](payload::DecodeStatus status) {
                                                    nackInvalidPayloadLength(ctx, seq, status);
                                                  }))
  {
    return;
  }

  if(servo >= FirmwareContext::NUM_SERVOS)
  {
    ctx.serial.send_packet(seq, NACK, {OUT_OF_RANGE_INDEX});
    return;
  }

  ctx.servos.value(servo, angle);
  ctx.jointTargetPositionsRad[servo] = angle;
  ctx.serial.send_packet(seq, ACK, {});
}

void handleSetBenchServoTargetCommand(FirmwareContext& ctx, uint16_t seq,
                                     const std::vector<uint8_t>& payload)
{
  if(!ctx.benchSingleServoMode || !ctx.targetWatchdog.enabled ||
     ctx.targetWatchdog.faultLatched)
  {
    ctx.serial.send_packet(seq, NACK, {BUSY_NOT_READY});
    return;
  }
  uint8_t servo = 0;
  float angle = 0.0f;
  if(!payload::decode_two_scalars_exact_or_report(payload, servo, angle,
                                                  [&](payload::DecodeStatus status) {
                                                    nackInvalidPayloadLength(ctx, seq, status);
                                                  }))
    return;
  if(servo >= FirmwareContext::NUM_SERVOS || !std::isfinite(angle) ||
     std::fabs(angle) > kCalibrationEndRad)
  {
    ctx.serial.send_packet(seq, NACK, {INVALID_ARGUMENT});
    return;
  }
  // Ordinary bench bounds are unchanged. The explicitly negotiated visible
  // step permits ~7 degrees, with float/wire margin, never another joint.
  const float max_bench_excursion_rad =
    (ctx.requestedCapabilities & CAPABILITY_BENCH_VISIBLE_STEP) != 0 ? 0.125f : 0.05f;
  if(ctx.benchServoIndex >= 0 &&
     (servo != ctx.benchServoIndex ||
      std::fabs(angle - ctx.benchInitialAngleRad) > max_bench_excursion_rad))
  {
    ctx.serial.send_packet(seq, NACK, {BUSY_NOT_READY});
    return;
  }
  for(int index = 0; index < FirmwareContext::NUM_SERVOS; ++index)
  {
    if(index != servo && ctx.servos.is_enabled(index))
    {
      ctx.servos.disable_all();
      gpio_put_masked(A0_GPIO_MASK, GPIO_LOW_MASK);
      ctx.targetWatchdog.hasTarget = false;
      ctx.targetWatchdog.faultLatched = true;
      ctx.serial.send_packet(seq, NACK, {BUSY_NOT_READY});
      return;
    }
  }
  if(ctx.benchServoIndex < 0)
  {
    ctx.benchServoIndex = servo;
    ctx.benchInitialAngleRad = angle;
  }
  ctx.servos.value(servo, angle); // Pimoroni's value() also enables this channel.
  ctx.jointTargetPositionsRad[servo] = angle;
  ctx.targetWatchdog.lastTargetUs = ctx.targetWatchdog.commandReceivedUs;
  ctx.targetWatchdog.hasTarget = true;
  ctx.serial.send_packet(seq, ACK, {});
}


void handleSetBenchNeutralStageCommand(FirmwareContext& ctx, uint16_t seq,
                                      const std::vector<uint8_t>& payload)
{
  if(!ctx.benchNeutral.enabled || !ctx.targetWatchdog.enabled ||
     ctx.targetWatchdog.faultLatched)
  {
    ctx.serial.send_packet(seq, NACK, {BUSY_NOT_READY});
    return;
  }
  uint8_t stage = 0;
  if(!payload::decode_scalar_exact_or_report(payload, stage,
      [&](payload::DecodeStatus status) { nackInvalidPayloadLength(ctx, seq, status); }))
    return;
  const int64_t now = ctx.targetWatchdog.commandReceivedUs;
  if(stage > kProtocolJointCount ||
     (!ctx.benchNeutral.primed && stage != 0) ||
     stage < ctx.benchNeutral.stage || stage > ctx.benchNeutral.stage + 1 ||
     (ctx.benchNeutral.primed && (now < ctx.benchNeutral.changedUs ||
       (stage != ctx.benchNeutral.stage &&
        now - ctx.benchNeutral.changedUs < kBenchNeutralMinimumDwellUs))))
  {
    ctx.serial.send_packet(seq, NACK, {INVALID_ARGUMENT});
    return;
  }
  if(!benchNeutralMaskMatches(ctx))
  {
    ctx.servos.disable_all();
    gpio_put_masked(A0_GPIO_MASK, GPIO_LOW_MASK);
    ctx.targetWatchdog.hasTarget = false;
    ctx.targetWatchdog.faultLatched = true;
    showBenchNeutralStopped(ctx);
    ctx.serial.send_packet(seq, NACK, {BUSY_NOT_READY});
    return;
  }
  if(!ctx.benchNeutral.primed)
  {
    ctx.benchNeutral.primed = true;
    ctx.benchNeutral.startedUs = now;
    ctx.benchNeutral.changedUs = now;
    ctx.jointTargetPositionsRad.fill(0.0f);
  }
  else if(stage != ctx.benchNeutral.stage)
  {
    // Only the newly added output loads PWM. Repeats refresh freshness but
    // cannot re-enable an unexpected missing output or move existing joints.
    const int index = kBenchNeutralOrder[stage - 1];
    ctx.servos.value(index, 0.0f);
    ctx.jointTargetPositionsRad[index] = 0.0f;
    ctx.benchNeutral.stage = stage;
    ctx.benchNeutral.changedUs = now;
  }
  ctx.targetWatchdog.lastTargetUs = now;
  ctx.targetWatchdog.hasTarget = true;
  ctx.serial.send_packet(seq, ACK, {});
}

void handleSetBenchServoPairTargetCommand(FirmwareContext& ctx, uint16_t seq,
                                         const std::vector<uint8_t>& payload)
{
  if(!ctx.benchServoPairMode || !ctx.targetWatchdog.enabled ||
     ctx.targetWatchdog.faultLatched)
  {
    ctx.serial.send_packet(seq, NACK, {BUSY_NOT_READY});
    return;
  }
  std::array<uint8_t, 2> indices{};
  std::array<float, 2> angles{};
  std::size_t offset = 0;
  if(!read_scalar(payload, offset, indices[0]) ||
     !read_scalar(payload, offset, angles[0]) ||
     !read_scalar(payload, offset, indices[1]) ||
     !read_scalar(payload, offset, angles[1]) || offset != payload.size())
  {
    ctx.serial.send_packet(seq, NACK, {INVALID_PAYLOAD_LENGTH});
    return;
  }
  // Canonical ascending IDs avoid swapping the two per-joint excursion origins.
  if(indices[0] >= indices[1] || indices[1] >= FirmwareContext::NUM_SERVOS ||
     !std::isfinite(angles[0]) || !std::isfinite(angles[1]) ||
     std::fabs(angles[0]) > kCalibrationEndRad ||
     std::fabs(angles[1]) > kCalibrationEndRad)
  {
    ctx.serial.send_packet(seq, NACK, {INVALID_ARGUMENT});
    return;
  }
  const bool first_target = ctx.benchPairIndices[0] < 0;
  const float excursion = (ctx.requestedCapabilities & CAPABILITY_BENCH_VISIBLE_STEP)
    ? 0.125f : 0.05f;
  for(std::size_t i = 0; i < indices.size(); ++i)
  {
    if(!first_target && (indices[i] != ctx.benchPairIndices[i] ||
       std::fabs(angles[i] - ctx.benchPairInitialAnglesRad[i]) > excursion))
    {
      ctx.serial.send_packet(seq, NACK, {BUSY_NOT_READY});
      return;
    }
  }
  // Never mutate either target or refresh freshness until the entire pair passes.
  for(int i = 0; i < FirmwareContext::NUM_SERVOS; ++i)
  {
    if(ctx.servos.is_enabled(i) &&
       (first_target || (i != indices[0] && i != indices[1])))
    {
      ctx.servos.disable_all();
      gpio_put_masked(A0_GPIO_MASK, GPIO_LOW_MASK);
      ctx.targetWatchdog.hasTarget = false;
      ctx.targetWatchdog.faultLatched = true;
      ctx.serial.send_packet(seq, NACK, {BUSY_NOT_READY});
      return;
    }
  }
  for(std::size_t i = 0; i < indices.size(); ++i)
  {
    if(first_target)
    {
      ctx.benchPairIndices[i] = indices[i];
      ctx.benchPairInitialAnglesRad[i] = angles[i];
    }
    // Stage both PWM changes before a single hardware load; no half-pair pulse.
    ctx.servos.value(indices[i], angles[i], false);
    ctx.jointTargetPositionsRad[indices[i]] = angles[i];
  }
  ctx.servos.load();
  ctx.targetWatchdog.lastTargetUs = ctx.targetWatchdog.commandReceivedUs;
  ctx.targetWatchdog.hasTarget = true;
  ctx.serial.send_packet(seq, ACK, {});
}

void handleCalibCommand(FirmwareContext& ctx, uint16_t seq, const std::vector<uint8_t>& payload)
{
  protocol::Calibrations calibrations{};
  if(!payload::expect_payload_or_report(payload,
                                        kProtocolCalibrationsPayloadBytes,
                                        calibrations,
                                        protocol::decode_calibrations,
                                        [&](payload::DecodeStatus status) {
                                          nackInvalidPayloadLength(ctx, seq, status);
                                        }))
  {
    return;
  }

  float calibs[kProtocolJointCount][kProtocolCalibrationPairsPerJoint];
  std::size_t calib_idx = 0;
  for (std::size_t s = 0; s < kProtocolJointCount; ++s)
  {
    calibs[s][0] = calibrations[calib_idx++];
    calibs[s][1] = calibrations[calib_idx++];
  }

  calibServos(ctx, calibs);
  ctx.serial.send_packet(seq, ACK, {});
}


void calibServos(FirmwareContext& ctx, float calibs[kProtocolJointCount][kProtocolCalibrationPairsPerJoint])
{
  for (std::size_t s = 0; s < kProtocolJointCount; ++s)
  {
    Calibration& cal = ctx.servos.calibration(static_cast<int>(s));
    cal.apply_two_pairs(calibs[s][0], calibs[s][1],
                        -kCalibrationEndRad, kCalibrationEndRad);
  }
  return;
}

void handleSetJointTargetsCommand(FirmwareContext& ctx, uint16_t seq, const std::vector<uint8_t>& payload)
{
  protocol::JointTargets target_positions{};
  if(!payload::expect_payload_or_report(payload,
                                        kProtocolJointTargetsPayloadBytes,
                                        target_positions,
                                        protocol::decode_joint_targets,
                                        [&](payload::DecodeStatus status) {
                                          nackInvalidPayloadLength(ctx, seq, status);
                                        }))
  {
    return;
  }

  for(float angle : target_positions)
  {
    if(!std::isfinite(angle))
    {
      ctx.serial.send_packet(seq, NACK, {INVALID_ARGUMENT});
      return;
    }
  }

  for (std::size_t s = 0; s < kProtocolJointCount; ++s)
  {
    const bool was_enabled = ctx.servos.is_enabled(static_cast<int>(s));
    if(ctx.targetWatchdog.enabled)
    {
      // value() auto-enables PWM. Defer the hardware load until disabled
      // channels have been masked again, avoiding even a transient pulse.
      ctx.servos.value(static_cast<int>(s), target_positions[s], false);
      if(!was_enabled)
        ctx.servos.disable(static_cast<int>(s), false);
    }
    else
      ctx.servos.value(static_cast<int>(s), target_positions[s]);
    ctx.jointTargetPositionsRad[s] = target_positions[s];
  }
  if(ctx.targetWatchdog.enabled)
    ctx.servos.load();

  if(ctx.targetWatchdog.enabled)
  {
    ctx.targetWatchdog.lastTargetUs = ctx.targetWatchdog.commandReceivedUs;
    ctx.targetWatchdog.hasTarget = true;
  }

  ctx.serial.send_packet(seq, ACK, {});
}
