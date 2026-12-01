# Practical fusion P1 inventory

Latest continuation (§§8.44–8.46, 2026-10-23): **4,000/4,000** fresh frozen
trajectories pass the unchanged conditional software-set gates; every original
score is recomputed and integrity-audited. The time-aligned 84-direction
component closes numerical wrapping without reducing sensor budgets or
loosening gates. Default-null API-only telemetry delivery and the visualiser's
read-only interval panel are built/tested separately (53 server / 21 visualiser
regressions). All native/physical uncertainty/control flags and normal app
producer selection remain off. This is not overall physical/native admission;
P7 and real model calibration remain deferred. Both failed freezes stay failed.

Earlier continuation (§8.43, 2026-10-23): 36-direction common-kernel bounds with
exact geometry reuse and explicit tick/flow analysis pass 128 development cases,
24 error-edge cases, four paced regimes and 44 focused tests. The new frozen
4,000-trajectory evaluation stopped unqualified after 3,106 trials: one wider
changing-motion case has height error-bound RMS 10.009526 mm against 10 mm,
despite full availability/containment and passing compute. Every raw-trace score
was independently recomputed. The separate 600-second new-schedule screen
passes. All native/physical uncertainty/control flags and normal app selection
remain off. Both failed launches are retained; no consumed range can restart.

Completed preflight (§§8.44–8.45): time-aligned 84-direction geometry and
quadratic facet clipping pass 128 new cases, 24 fixed edges, four paced regimes,
47 focused regressions, both long-replay APIs and sanitizers. A new once-only
4,000-trajectory freeze (`20261023-02`) passes as described above. Separate
post-freeze read-only source/transport delivery never inherits native, physical
uncertainty or control authority; the normal app selects no new producer.

Earlier software evaluation (§8.41): expanded compound-motion/mount/error cases,
complete original-input tracing and paced-worker tests pass. Exact unchanged
prefix reuse fixes flow availability from 218/300 to 299/300 in the named paced
case without changing ages or bounds. 92 expanded development cases, 43 focused
tests, the long replay and four paced regimes pass. A frozen 4,000-trajectory
evaluation stopped **incomplete and unqualified at 1,007 trials**: all 1,000
nominal cases pass; wider trial 4 misses the 10 mm height error-bound RMS gate
(10.350 mm), with full availability, zero containment violations and passing
cost. Its evidence is retained and all 1,007 scores independently recomputed.
Next is tighter valid outer propagation, not reduced bounds or a looser gate. Physical,
uncertainty and control authority remain false; app selection is unchanged.

Earlier independent development work (§8.40): the separate forward generator and
strict scorer exposed a genuine asynchronous-arrival startup/proof-buffer bug.
Fixed-grid prediction and tail replacement correct it without changing source
ages or resource caps. Broader development also exposed a height-usefulness
miss; the twelve-direction candidate now passes 92/92 development cases and
42 focused tests including the long replay. No sealed qualification,
native uncertainty admission, app/control selection or physical work occurred.

Latest native vertical work (§§8.38–8.39): independent height/acceleration,
bounded vertical state/replay and an integrated observation worker exist under
declared software models. Development error-bound screens now include reversal
and wider-error cases. These are not point/95%-coverage qualification. Strict
preflight retains zero independent qualification trials and false native/
uncertainty/control admission. Normal app rollout and physical P7 stay gated.

Latest implementation (§§8.36–8.37): bounded native history, interval geometry
and an explicit observation-only source-view session now exist under declared
software models. Original timing/identity, cache gaps and shared-error effects
are preserved; source faults fence cached results immediately. These conditional
enclosures do not select a native point estimator or qualify physical models,
continuous confidence, normal-runtime integration or robot control.

Latest software preparation (§§8.32–8.35): configuration/rate diagnostics,
100 Hz wire/TLS/server replay, interval-preserving native input envelopes and
write-free calibration plans exist. The replay confirms latest-cache coalescing
and exposes observations outside the fast fusion age bound; it does not
establish lossless delivery or native fusion admission. Physical work stays
deferred and no sensor setting or native estimator was selected.

Current continuation (§§8.29–8.31): checksum-bound native capture inventory,
typed readiness prerequisites and continuous **unqualified** software observation
are implemented. Delivered raw IMU cadence is about 25 Hz; the native-like
software screen fails the unchanged availability target (about 75%), as does
phase-shifted 50 Hz (about 65%). Scoped bounded software delivery P6-S is
tracked separately from native/continuous-confidence admission. No physical
work or normal estimator selection is included.

Historical inventory freeze: **2026-10-21**. The practical-local-v1 manifest
below remains unchanged. As of **2026-10-22**, two historical candidate
comparisons remain failed; the new block-v1 comparison passes its nine
1000-run/profile output screens and reference-host lifecycle/cost checks.
See practical plan §§8.24–8.26 for the narrow synthetic qualification and
source-bound record. Subsequent §§8.27–8.28 deliver bounded region telemetry and
an equivalent versioned production observation library; 74 regressions pass.
The explicit C++ API creates no worker when off or native/unknown. Overall
P1–P6 delivery, native qualification and normal
producer selection remain open; no default, control authority or deferred
physical-validation status changes.

Acceptance manifest:
`docs/testing-baselines/hardware/practical-local-v1-acceptance-2026-10-21.json`.

Roadmap: [PRACTICAL_FUSION_DELIVERY_PLAN.md](PRACTICAL_FUSION_DELIVERY_PLAN.md).

## 1. What reaches control

`RobotRuntime` writes `estimated_state_` from `estimator_->update(raw)`, then
optionally from the sonar and flow aids, then `controlStep` reads that state.
`applyFusionConsistency` and body-height diagnostics consume it. This is not
a diagnostic-only pose.

| Component | Default | Writes the estimate? | Control-visible today? |
| --- | --- | --- | --- |
| `StateFusion` via `SimpleEstimator` / `PhysicsSimEstimator` | on | Yes: blended pose, velocity, contact phase | Yes |
| `sonar_height_aid` | `enabled=false`, `walking_enabled=false` | When enabled, adds a clamped correction to `body_trans_m.z` and `body_trans_mps.z` | Only if explicitly enabled |
| `flow_velocity_aid` | `enabled=false`, `apply_to_estimate=false` | Planar `body_trans_mps` only when `apply_to_estimate` | Physical apply is rejected (`physical_activation_deferred`) unless the view is simulated |
| Body-IMU shadow + flow shadow | shadow path | Diagnostics copied onto the estimate; shadow pose is not copied | No velocity authority |
| Research RBPF / shape-preserving hosts | test-only | No `RobotRuntime` link | No |

`StateFusion` is a fixed-gain pose/contact blend (`kMeasuredPoseBlend` 0.86 and
the neighbouring constants in `state_fusion.cpp`). It is not a covariance
filter and it publishes no per-output unavailable/degraded contract.

Flow aiding that does run is a conditional two-state velocity-error update.
Its JSON says `covariance_scope=conditional_velocity_error_not_full_state` and
`uncertainty_qualified=false`. Sonar aiding is an experimental flat-ground
correction, not a ground-relative height certificate.

## 2. Information that is present, assumed, or absent

Present in the server today:

- Control loop default **4000 µs** (`kDefaultControlLoopPeriodUs`).
- Worker freshness already used by the flow/publication path: **50 ms**.
- Flow aid ages: state 100 ms, flow/range 100 ms, gyro 50 ms, history 500 ms
  capped at 512 samples. Physical acquisition budget assumed **30 ms**.
- Flow hard rejects: planar speed 0.5 m/s, gyro norm 0.5 rad/s, range outside
  0.02–6 m, beam more than 0.35 rad off nadir, fewer than 3 confirmed stance
  contacts, quality below the configured minimum.
- Sonar aid: innovation reject 50 mm, correction cap 20 mm, state age 100 ms,
  aid age 150 ms, 3 distinct samples before acceptance.
- Body-IMU shadow timestamp basis: receipt lower bound plus an assumed 30 ms
  acquisition budget. Physical IMU source kind remains unqualified.
- No measured servo joint positions. Command echoes are not encoders.

The practical envelope in the manifest is the slow subset of those rejects:
planar speed ≤ 0.25 m/s, gyro ≤ 0.5 rad/s, |roll| and |pitch| ≤ 0.35 rad,
clearance 0.05–0.35 m, locally flat stationary ground. Outside that envelope
an output is unavailable. These numbers are frozen targets, not measured
accuracy.

## 3. Smallest P3 state

Estimate roll, pitch, short relative yaw, planar velocity, and ground-relative
height. Do not estimate global position, absolute yaw, or free scale/mount/delay
states. Use simulator truth-driven gyro in software tests. Do not invent a
high-rate physical IMU sample; the physical stream stays unqualified until P7.

Shared evidence rule for the first estimator: one declared IMU path and one
declared flow/range path. Do not also fuse a velocity or orientation that was
already computed from those same records. Contact is a consistency check, never
a guaranteed zero-velocity update.

## 4. Bounds frozen before any candidate score

| Bound | Value |
| --- | --- |
| Maximum observation lag | 100 ms |
| Delayed observations / replays per update | 16 |
| History growth with session length | forbidden |
| Startup exclusion | min(3 consistent samples, 1.0 s) |
| Recovery after a declared fault | 3 new consistent samples |
| Fresh worker completion | 50 ms, late results withheld |
| Coverage trials | 200 independent trials per output per regime; ticks are not trials |
| Unavailable if model std exceeds | height 20 mm, planar speed 0.06 m/s, tilt 2 degrees |
| Development / held-out ids | `practical-local-v1-dev` / `practical-local-v1-heldout` |
| Research held-out F | remains sealed |
| Performance host | unnamed until P5; P2 must record the machine and must not call it a Pi |

## 5. Reuse map

Reuse `RobotRuntime` worker separation, the flow and sonar age/identity
rejects, deterministic replay, and the existing test-only relative-navigation
geometry helpers. Do not treat those research oracles as runtime qualification.

New estimator code stays test-local until P5. It must not be selected by the
production estimator and must not run in the 4 ms control tick.

### Subsequent local-heading/multi-rate contract (2026-10-21)

The original table and historical scores above remain unchanged. Practical
plan §§8.9–8.13 explicitly separate fast prediction evidence (50 ms), slow
sonar correction age (150 ms), and queue-plus-compute deadline (50 ms), because
the actual sonar minimum period is 100 ms. The new body-flow candidate reports
an exposure-fit velocity in a gravity-aligned frame at the exposure midpoint's
body heading, not world-XY or instantaneous tilted-body velocity. Absolute yaw
is neither supplied nor estimated. The original standard-deviation limits
(height 20 mm, each planar axis 0.06 m/s) still withhold availability; valid
geometry alone is not admission. The synthetic development manifest is
`testing-baselines/hardware/practical-body-flow-development-2026-10-21.json`.

These candidates are test-local observation producers only. No ordinary
server producer, active source, physical timing/covariance qualification or
fresh held-out admission has been added. P7 remains deferred.

## 6. P1 exit

The manifest and this note are the P1 exit. No contradictory ownership was
found: research filters are unwired, flow physical apply is fenced, and sonar
apply is default-off but control-visible if enabled. Numeric targets are not
yet backed by a baseline score. That score is P2.
