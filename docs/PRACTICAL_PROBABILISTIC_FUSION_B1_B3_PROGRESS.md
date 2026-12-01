# Practical fusion: independent replay, coupled candidate and recovery

Date: 2026-11-03. Scope: **software-only development, not qualification**.
Subsequent work: [envelope, explicit restart and bounded worker](PRACTICAL_PROBABILISTIC_FUSION_ENVELOPE_WORKER_PROGRESS.md).
Parent: [practical probabilistic plan](PRACTICAL_PROBABILISTIC_FUSION_PLAN.md).
Previous: [B0 inventory and first scorer](PRACTICAL_PROBABILISTIC_FUSION_B0_INVENTORY.md).

## 1. What is implemented

The work moved beyond contract checks to a functioning, test-local C++ current
height/velocity filter and independent forward sensor replay. It is not selected
by RobotRuntime and has no actuator, hardware or authority interface.

| Area | Implementation |
| --- | --- |
| Independent generator | Analytic position/velocity/acceleration and Euler/body-rate motion; forward force, range and finite-exposure angular flow; no estimator geometry imports |
| Trial schedule | All 2,401 queries over 12 s, including startup; 3,122 sensor events at declared 200/50/10 Hz; unarrived final events explicitly retained/counted |
| Separation | Candidate receives only public configuration, already-delivered packets and scheduled queries through stdin; no truth, seed, scenario or actual noise-regime label |
| Candidate | C++ reduced nonlinear filter with coupled physical and error states, Joseph updates, bounded delayed insertion/replay and current-time prediction |
| Scoring | Current height/vector velocity, joint 2-D velocity regions, roll/pitch-coordinate regions with separate geodesic tilt accuracy, all 401 ten-second displacement windows |
| Resources | At most 256 buffered/replayed events; observed nominal peak 52 retained events. Event processing and query compute recorded separately, not called worker/Pi timing |
| Health | Input rejection is visible; genuine flow resumes after a missing exposure; output-specific recovery requires fresh distinct evidence and 250 ms stability |

The independent generator's integration screen compares Simpson 16/32. This is
a **development convergence screen**, not a rigorous quadrature-error proof or
evidence about physical MTF exposure. Its IMU is explicitly at the chassis
origin; actual mounting/filter/timing evidence remains outside this profile.

## 2. Candidate state and uncertainty

The 27 coordinates are:

- Chassis height, vertical velocity, local XY and planar velocity: six states.
- Nine persistent IMU/context errors: roll/pitch/yaw, gyro XYZ, specific force XYZ.
- One persistent range bias.
- Nine held-packet context errors with an explicit joint covariance.
- Two finite-exposure angular flow integrals.

The same held sample error is reused throughout its interval. A new packet
replaces its white-error state, not the uncertainty already propagated into
motion. Persistent errors are not redrawn at each update. Flow updates use the
integrated prediction and its cross-covariances, not a velocity pseudo-sensor
independent of height/attitude/gyro. Known local XY origin is a coordinate gauge,
not an observed absolute position. External attitude is uncertain context, not
an independent duplicate likelihood for the raw IMU.

This is a local Gaussian approximation with finite-difference Jacobians, not
the full historical posterior, a bounded set, or a calibrated hardware model.
The reduced profile does not estimate absolute magnetic heading or use barometer,
contacts, commanded joints, rail current or simulator truth as extra constraints.

### Explicit supported-noise settings

The first candidate used nominal persistent-error priors while the stress
generator multiplied those errors by 1.7. The independent development screen
exposed under-coverage; that earlier result was preserved, not regraded.

The revised candidate prospectively supports that declared regime with 1.7x
persistent standard deviations, the corresponding common-white-latent covariance,
1.7 mm range-bias prior, and 7.071 mm range white noise for the required
twice-variance case. These settings are engineering assumptions from the declared
generator envelope, **not parameters measured from the robot or selected using
hidden reference truth**. The candidate is never told the actual trial regime.

The latest kernel also uses continuous acceleration-noise density 0.03
`m/s^(3/2)`, rather than independent per-call acceleration noise. Its PSD
quadrature includes process/flow-integral cross-covariance. Linear subdivision
tests prevent arbitrary integration splits from manufacturing information.
These are prospective development parameters; B3 must freeze final settings
before a new B4 qualification launch.

## 3. Preserved experiments and interpretation

Artifacts are under `/var/tmp/practical-probabilistic-b1-20261103/`.

| Experiment | Decision |
| --- | --- |
| `changing-replay-01` | First one-trial current prediction; development only |
| `screen-01` | Thirty useful per-case accuracy checks, but repeated seed across scenarios correlates their noise. Its pooled independent-trial coverage interpretation is invalid; do not use those confidence bounds |
| `screen-02-independent` | Thirty distinct derived seeds; nominal-prior candidate meets accuracy but larger persistent-error priors expose coverage mismatch. Ten trials/regime cannot establish admission |
| `screen-03-supported-noise` | Incomplete: strict covariance symmetry caught a floating-point construction asymmetry. No successful score; partial logs retained |
| `screen-04-supported-noise` | Ninety fresh independent development trials, thirty/regime; explicit supported-noise candidate, before the later continuous-process/recovery changes |
| `screen-05-recovery-density` | Separate fixed fresh-seed screen of the latest process/recovery kernel; do not combine it with screen-04 as one unchanged-candidate qualification |

Screen-04 meets height/velocity accuracy targets in all 90 trials, with 100%
post-startup availability, zero rejected events, zero falsely valid publications
and no failed ten-second displacement windows. Worst height RMSE is **6.389 mm**,
velocity RMSE **4.047 mm/s**, and tilt p95 **0.2821 degrees**. Worst per-trial
events-plus-query compute p99 is **782 us** on the reference host; this excludes
the production worker/transport and does not qualify Pi timing.

At preselected independent queries, screen-04 coverage is 87/90 for height and
90/90 for velocity and tilt. Per-regime height Wilson lower bounds are **0.9173**
nominal, **0.8173** twice-range-variance and **0.8636** persistent-error; the
latter two remain below 0.90. The sample is only 30/regime versus the prospective
400 minimum. Do not add trials until a passing bound appears or tune intervals
to rescue these scores. All qualification/control fields remain false.

The source and binary of the screen-04 kernel were archived before subsequent
kernel changes: `/home/volly/pico/hexapod-evidence/practical-probabilistic-screen04-source-20261103.tar.gz`,
SHA-256 `b9f9e2bd73f30d858c4534e901cab21053b25df763d3a84b714d8eb2fec285f9`.
That small archive includes source/binary and screen summaries, not every trial's
raw files; the complete generated files remain in the artifact directory.

## 4. Recovery and numerical corrections

- Rejecting a mutated identity no longer clears on the next good sample.
  Recovery counts only new distinct fresh acquisitions, never duplicate or
  replayed evidence, and waits 250 ms after the most recent fault.
- Tilt requires two new fast samples; height additionally needs three new
  range samples; velocity additionally needs two new flow exposures. A good
  tilt can recover before height. Unknown physical profiles remain rejected.
- Exposure boundaries advance even when a flow packet is absent. Resetting an
  integration accumulator is bookkeeping, **not a fabricated flow measurement**.
  Last observed flow time remains old until a real new observation is received.
- Late observations rebuild only the affected chronological suffix. Rejected
  processing does not publish a partially updated mean/covariance.
- Joseph covariance updates, correlated held errors and process-integral
  cross-covariance remain explicit. No negative variance clipping, velocity
  clipping, truth reset or silent production fallback was added.

C++ tests cover scalar Gaussian agreement, held-versus-fresh error propagation,
linear process subdivision, identical-evidence arrival-order invariance,
duplicate/mutated IDs, rollback, output-specific recovery, missing flow and
long-run history/work limits. Process-level tests exercise the actual executable,
complete schedules, unknown profiles/mounts, timestamp order, timeout preservation,
flow dropout and delayed recovery. Missing/non-finite auxiliary estimates cannot
silently improve accuracy or coverage.

## 5. What this does not qualify

No full B4 launch, target-Pi cost, actual sensor timing/calibration, runtime
worker integration, controller consumer or physical work has been performed.
Displacement **accuracy** is scored; its temporal uncertainty is not calibrated
by adding independent endpoint covariances. The physical profile remains unknown
and rejected. A physical ToF offset of tens of millimetres is not covered by this
synthetic millimetre-scale bias prior. No old native gate, source error allowance,
sealed F data, v16 fixture, solver default or active robot estimate changed.

The original legacy height-aid baseline still misses its 10 mm target at 15 mm.
The new synthetic source is not an identical-input comparison with that legacy
case; these results do not constitute a fix or qualification of the old aid.

## 6. Next software work

1. The primary same-input B1 exposure comparison is now implemented (section 8).
   Keep its exposure-fit semantics separate from current-state scoring; retain
   the independent scorer and strict reference schedules.
2. Extend the new B2 analytic/numerical checks and B3 negative replay matrix to
   the remaining worker/queue/deadline and source-restart cases. The fixed
   matrices are not a production worker or successful automatic restart.
3. Extend motion/temporal-model diversity on development data. The current
   analytic family and declared errors are not a substitute for physics replay
   mismatch or physical calibration.
4. Define the relative-displacement uncertainty scope explicitly; do not promise
   a temporal 95% region from two marginal position covariances.
5. Freeze candidate/noise/generator/scorer hashes and a fixed independent
   qualification manifest only after development is satisfactory. Then execute
   the predeclared 400-trajectories/regime B4 evaluation once; retain failures.
6. Proceed to default-off observation-only integration only on the required
   software passes. Physical validation and hardware control stay deferred.

This is concrete implementation progress, not a new claim that conservative
ambiguity disappeared or that every product gate has passed.

## 7. Latest kernel checkpoint

After the continuous-process and recovery changes, screen-05 used one new fixed
master seed with 30 distinct derived trial seeds (ten/regime). All 30 meet the
height/velocity accuracy targets with 100% post-startup availability, zero
rejected events, zero falsely valid publications and zero failed displacement
windows. Worst RMSE is **6.435 mm height / 3.914 mm/s planar velocity**; worst
tilt p95 is **0.2557 degrees**. Maximum per-trial event-plus-query compute p99 is
**405 us** on this host, not a worker/transport/Pi deadline qualification.

The selected regression passes **21/21 CTests**. The new generator/harness suite
has 16 Python cases; the process-level development suite has 10. The C++ filter
suite performs 2,448 checks, including continuous-process/flow cross-covariance
subdivision, distinct-evidence recovery and missing-exposure bookkeeping. The
existing 15 contract and 21 scorer unit cases remain passing. This is selected
regression, not complete repository verification or sanitizers.

The new trial coverage sample is too small for admission: all queried height
and velocity references are covered, while tilt covers 29/30. Its lower bounds
are not a reason to repeatedly add runs until green. The preceding 90-trial
kernel and current 30-trial kernel remain separately scored and are not pooled.
The new source/binary snapshot, artifact hashes and remaining gaps are recorded
in [the machine checkpoint](testing-baselines/hardware/practical-probabilistic-b1-b3-2026-11-03.json).

Software is now able to produce useful current estimates under an explicit
synthetic probabilistic profile. The remaining admission work is the declared
robustness, reference-comparison, independent qualification and delivery work,
not proving universal narrow bounds for the old point-sensor model. None of
this licenses real sensors, physical control, or silently consuming these
estimates in the current server.

## 8. Same-input reference and robustness batch

The test-only `replay_practical_probabilistic_exposure` wraps the **unchanged**
versioned joint projector. Both executables receive the same public profile,
delivered events and scheduled queries. Neither receives reference truth,
scenario/regime/seed, future packets or the other estimator's state.

The reference adapter holds acquired IMU samples into four 5 ms exposure
segments, uses the latest range at exposure start, retains common calibration
errors and the projector's Cauchy segment covariance rule. Its vertical velocity
is zero with an explicitly assumed 0.05 m/s standard deviation, **not measured
rest**. Held-range age is not compensated. It reports a constant-world-planar
velocity **fit over an exposure**, timestamped at its midpoint. With varying
geometry that fit is not exactly the arithmetic velocity mean. Its covariance
is not a current-state region or a newly calibrated temporal distribution.

Scorer-only analytic exposure-mean velocity is compared separately, with a
five-knot trapezoid approximation for exposure-mean height. This is development
reference accuracy, not an additional qualification claim. A separately labelled
counterfactual shows the error if an old exposure were mislabelled as current;
it never counts as a valid current estimate.

Same-input nominal results (501 unique post-startup exposures each):

| Motion | Current height RMSE | Current planar RMSE | Exposure-fit vs mean planar RMSE |
| --- | --- | --- | --- |
| Changing velocity | 3.530 mm | 1.654 mm/s | 2.594 mm/s |
| Heave/tilt | 4.045 mm | 1.174 mm/s | 2.148 mm/s |
| Moving start | 3.099 mm | 2.062 mm/s | 3.431 mm/s |

For changing velocity the truth's exposure-mean versus query-time velocity
difference alone is **4.645 mm/s RMS**. Incorrectly scoring the projector as
current gives 5.374 mm/s RMSE. This quantifies why exposure/current separation
matters without claiming these three development trials qualify either path.
Neither reference comparison changes the historical 15 mm legacy-aid result.

### Corrections kept

- Publication freshness is rechecked at the modeled **compute completion**,
  not just query start. Velocity's fast-evidence timestamp covers both IMU and
  flow; stale flow can withhold velocity without hiding fresh height/tilt.
  Deterministic tests cross exact freshness/deadline boundaries. This compute
  model still excludes worker queueing, output serialization and transport;
  it is not a full end-to-end deadline qualification.
- A new IMU context is domain-validated **before** becoming a replay checkpoint.
  Previously an invalid pitch could be committed, poisoning every later
  prediction and preventing recovery on good packets. The invalid packet is
  now rejected atomically and distinct-evidence recovery works.
- State covariance gets a full pivoted PSD check on scratch storage, scaled
  by the largest diagonal in declared SI coordinates. The reused frozen
  check's relative numerical tolerance is 1e-12; no variance, uncertainty cap,
  acceptance target or committed covariance is repaired or widened.
  An initial per-row correlation normalization was rejected: nearly
  deterministic subspaces amplified ordinary Joseph/finite-difference rounding
  into a false failure. The exact/no-process regression remains passing.
- Added independent closed-form range/flow/lever-arm derivative checks and
  positive-diagonal-but-indefinite/tiny-scale covariance failures.
- Duplicate JSON members, overflowing time, nested unknown profile fields and
  boolean sensor values are rejected. Scorer-only exposure references require
  their full unique finite schedule; malformed truth cannot drop hard rows.

### Fixed negative replay matrix

Fifteen cases each on stationary and changing-velocity inputs (**30 case runs**):
nominal control; one-second IMU, range and flow dropouts; total-source gap;
within-lag late exposure; stale identity; conflicting identity; future
acquisition; invalid pitch; invalid range; wrong exposure operator; wrong epoch;
unsupported source profile; indistinguishable constant flow bias.

All specified **handling checks** pass, with zero falsely fresh publications.
Logs retain all input messages, partial outputs, errors, rejection counts and
scheduled-query denominators. This is not “every fault recovered”:

- A total acquisition gap over the supported 50 ms prediction interval stays
  unavailable on subsequent inputs. Automatic reinitialization is not supported;
  there is no silent rest reset or extrapolation across lost history.
- Epoch/source changes reject this fixed-profile executable. A production
  source/epoch restart lifecycle remains integration work, not a passing live
  source-transition claim.
- A constant flow bias equivalent to 0.05 m/s is followed: velocity RMSE is
  **49.94 mm/s stationary / 49.93 mm/s changing motion**, with no integrity
  rejection. That is a documented indistinguishable model mismatch, not a
  promised detector. Physical texture/range-source evidence is still deferred.

### Fresh development screen and retained limits

`screen-06-publication-domain-psd` uses master seed 20261112, thirty new independent
trajectories (ten per required regime). All meet height/velocity accuracy with
100% post-startup availability, zero rejected events, zero falsely valid
publications and zero failed displacement windows. Worst height RMSE is
**5.983 mm**, velocity RMSE **3.917 mm/s**, tilt p95 **0.2622 degrees**. Worst
per-trial event-plus-query compute p99 is **1,205 us** on this WSL host, excluding
production worker/transport/Pi timing. All thirty selected height, velocity and
tilt references are covered, but each ten-trial regime's Wilson lower bound is
only **0.7871**. This is not the 400/regime B4 launch and is not pooled with
earlier changed kernels.

The next software priorities remain **bounded**: exercise the edges and changes
of the declared motion envelope, explicit source-gap/restart handling, worker
queue/deadline accounting, then freeze the independent B4 manifest. Do not keep
adding development seeds until a confidence bound turns green. Displacement
accuracy is scored; temporal displacement uncertainty remains explicitly
unscored. Production defaults, active estimates, hardware and authority remain
unchanged. The machine checkpoint is
[reference/fault evidence](testing-baselines/hardware/practical-probabilistic-reference-fault-2026-11-03.json).

The selected regression passes **24/24 CTests** (32.60 s). The filter suite has
2,455 checks, the independent analytic geometry suite 742, the generator suite
17 cases, the process-level development suite 12, the comparison suite 3, and
the fixed fault suite 6. This is not a complete repository/locomotion run or a
sanitizer result. The 23-source B0 inventory and all three protected adapter,
scorer and v16 hashes remain unchanged. Prior source/binary archives and scores
are preserved; this batch has its own source/binary snapshot and record.
