# Forward/downward matrix ToF: deferred investigation and implementation plan

Date: 2026-10-18

**Status: deferred. No implementation or physical qualification claimed.**

The user proposed a matrix ToF sensor looking at ground and objects a short
distance ahead. Record that direction here so it does not interrupt the current
[fusion campaign](STATE_ESTIMATION_FUSION_CAMPAIGN.md#next-implementation-direction).
**Temperature bridging is the next active proposal. Matrix ToF work is not a
prerequisite for that batch.** No wiring, mounting, live Pi activation, firmware,
runtime sensor authority or controller/navigation changes are authorized by
this planning document.

## Purpose and assessment

A matrix depth image supplies spatial geometry, unlike a single range value.
It could reduce ambiguity about ground clearance, nearby terrain and obstacles,
and eventually supply motion information when stationary scene structure can
be tracked. This is promising, not a measured solution to the fusion blocker.

Two issues must remain distinct:

- **Information:** do the measurements distinguish the competing physical
  explanations? Additional useful geometry can help.
- **Computation:** can the inference method explore those explanations and
  assign reliable uncertainty in a finite budget? An extra sensor does not
  automatically fix this; a sharper/larger target may also be harder to explore.

Current difficult histories are generated without matrix ToF. Keep them frozen.
Any depth-augmented experiment is a separately identified dataset/model variant,
not a replacement for a failed original history or an unmodified-gate pass.

## Available modules and initial assessment

| Existing module | Published sampling / field of view | Initial investigation role |
| --- | --- | --- |
| SEN0628 | 8×8 zones; 60° horizontal × 60° vertical | Nearby ground-plane and terrain-patch work |
| SEN0682 | 64×8 points; 120° horizontal × 20° vertical | Broad forward obstacle and scene-structure coverage |

The role preference is an inference from viewing geometry, not a tested choice.
Do not equate more horizontal samples with better ground-plane observability.
Final choice and mounting angle depend on actual sensor height, ground coverage,
leg/chassis occlusion, useful range and measured noise. No mounting angle is
selected yet. Use the actual hardware/firmware revision when reopening work.

Manufacturer references, reviewed 2026-10-18:

- [SEN0628 product](https://www.dfrobot.com/product-2999.html/) and
  [module documentation](https://wiki.dfrobot.com/sen0628/).
- [SEN0682 product](https://www.dfrobot.com/product-3075.html?marketing=6a38deef0c870MG)
  and [setup documentation](https://wiki.dfrobot.com/sen0682/docs/23353).
- [ST multizone robotics applications](https://www.st.com/resource/en/application_presentation/oct24th-2023-latest-time-of-flight-sensor-solutions-and-applications.pdf)
  describes floor, obstacle and edge/slope detection applications. This supports
  the application direction, not this robot's accuracy or localization quality.
- [PX4 range-height fusion guidance](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf#range-height-fusion)
  describes obstacles and uneven terrain as important range-fusion failure cases.

## What it could and could not resolve

### Ground geometry

Several valid zones can estimate a local ground plane relative to the sensor
and robot. A qualified mount transform then relates that plane to the body.
Combined with separately qualified IMU information, it may help distinguish
body tilt from terrain slope, check sonar/MTF clearance consistency, and expose
some persistent range errors.

However, a body-relative plane alone is not a gravity reference. Unknown ground
slope and body tilt can trade off. Separate sensor offsets can also trade off
with ground separation unless additional geometry/calibration constrains them.

### Obstacles and edges

Spatially consistent points away from a plausible ground plane may identify
objects or terrain changes. This can prevent an object entering the field of
view from being interpreted as the robot changing height. Poor/absent returns
remain **unknown**, not automatic proof of a drop-off or clear space.

### Motion

Tracking stationary edges, objects or non-parallel surfaces across frames may
constrain motion in observable directions. Scene association, moving objects,
robot rotation, timing and calibration become part of that model.

**A uniform infinite plane cannot reveal translation along that plane or
rotation about its normal from depth alone.** Do not advertise planar ground
fitting as full X/Y/yaw odometry. Walls, corners and other structure may improve
observability, but their availability must not be assumed.

## Staged work when resumed

### 0. Fix the observation contract

- Audit the selected module's protocol and library: units, range/depth meaning,
  axis/zone order, framing/checksum, status/quality fields, supported resolution,
  invalid/saturated readings and configuration acknowledgement.
- Establish per-zone ray geometry. Do not assume uniformly spaced calibrated
  ray centres merely by dividing advertised FOV by matrix dimensions. Confirm
  whether reported values are radial range or axial depth before making points.
- Specify acquisition/exposure timing separately from receipt time, frame
  identity, source/calibration epochs, mounting transform and lever arm.
- Model zone footprints, common frame/surface/calibration errors and temporal
  correlation. A 64-zone frame is not automatically 64 independent observations.
- Retain raw frames and validity metadata for deterministic replay. Bad or old
  frames must not refresh valid observations or sensor authority.

Deliverable: software observation contract, parser/replay fixtures and tests.
No physical connection is required for this stage.

### 1. Build the software-only geometry and observability experiment

- Generate depth frames with known rays and truth for flat ground, ramps,
  steps, small objects, walls/corners and mixed ground/object views.
- Include mounting/timing uncertainty, shared range bias, surface-dependent
  errors, noisy/missing zones and moving/non-ground objects.
- Simulate leg/chassis/support occlusion. Hardware joint values are commanded
  echoes, not measured angles; an occlusion mask must retain that uncertainty.
- Fit a body-relative plane with explicit unavailable/degenerate outcomes and
  characterize its uncertainty under the declared correlated observation law.
- Partition plausible ground and non-ground returns without treating an
  uncertain plane assignment as truth. Invalid/no-return regions remain unknown.
- Visualize raw valid/invalid zones, rays/points, candidate plane, residuals,
  obstacle regions and uncertainty. Keep navigation/actuation disconnected.

Deliverable: deterministic geometry/scene tests and machine-readable results.

### 2. Compare information gain before integration

Compare existing sensors alone against the same histories augmented with depth.
Preserve the same underlying motion, nuisance states and fault draws; label the
new observation variant explicitly. Do not select only favourable scenes.

Measure state error, uncertainty coverage, competing explanation occupancy,
availability and total computational cost. Include deliberately unobservable
flat-floor translation/yaw cases: those must not acquire spurious information.
Check whether known height/tilt/bias ambiguities actually narrow, rather than
assuming that additional sample count means improvement.

Do not count a fitted plane and its contributing raw zones as independent
evidence. Likewise, an IMU-compensated plane is not a new independent attitude
sensor. Preserve shared uncertainty with gyro/attitude, sonar and MTF data;
independent hardware does not guarantee independent error.

Deliverable: keep/reject decision for a narrowly defined terrain/height aid.
Any depth odometry proposal needs separate scene-association and observability
tests. Failure to add useful information is an acceptable experiment outcome.

### 3. Observation-only integration, then separately authorized physical work

Only after the earlier stages justify it, reuse the asynchronous observation,
bounded-queue, freshness and source-reset patterns already in the project.
Specify configuration/transport/telemetry together; no synchronous control-loop
dependency or silent fallback. Start with observation and visualisation only.

Physical protocol, mount, timing, surface/range error, zone correlation and
occlusion qualification remain deferred and require a later authorized batch.
No simulation success qualifies a real sensor automatically. Fused height,
velocity, planning or safety authority would each need an explicit subsequent
decision and their existing acceptance tests; no automatic promotion.

## Required regression cases / acceptance principles

- Flat-floor translations and yaw: retain the correct unobservable directions.
- Known height/roll/pitch changes: recover geometry within the declared noise
  and calibration model, without mistaking an unknown slope for body attitude.
- Ramps, steps and an entering obstacle: no false whole-body height jump.
- Missing, duplicated, reordered, stale and source-reset frames: deterministic
  replay, bounded storage and no false freshness or inherited confidence.
- Shared bias/correlated zones: no artificial uncertainty collapse.
- Leg/self occlusion and moving objects: no false robot velocity.
- Mount/time uncertainty and degenerate geometry: explicit reduced information
  or unavailable output, rather than invented constraints.
- Existing fusion/locomotion gates remain unchanged; no default sensor-aid or
  controller change, and no promotion based solely on a prettier trajectory.

Numerical thresholds, frame cadence and mounting choices are deliberately not
guessed here. Define them against the verified observation/noise contract and
predeclare the comparison before running the resumed campaign.

## Deferred checklist and restart point

- [x] Record the hypothesis, limitations, candidate modules and source references.
- [x] Separate terrain/height evidence from full planar motion claims.
- [x] Preserve the current fusion blocker and original frozen-history gates.
- [ ] Select a module and audit its exact observation contract.
- [ ] Implement parser/replay fixtures and synthetic geometry tests.
- [ ] Demonstrate information gain without false confidence or added authority.
- [ ] Separately authorize observation-only physical qualification.
- [ ] Decide whether any subsequent fusion/navigation integration is justified.

**Restart at stage 0, not with mounting or a new fusion default.** Until then,
continue the existing fusion campaign's exact-cold-target temperature-bridging
proposal. Matrix ToF findings neither unblock nor delay that investigation.
