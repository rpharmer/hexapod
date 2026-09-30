# Physical IMU acquisition and qualification

Started: 2026-09-26. Updated: 2026-09-30. Status: **USB bench acquisition works;
continuous read-only Linux/Pi reader and authenticated observe-only display
implemented and host-tested, not
Pi/USB-qualified. Deliberate magnetometer calibration acknowledged. Post-calibration heading
agreement improved but remains unqualified. Optional isolated gyro/gravity
shadow estimate is host-tested. Not connected to the **control estimator**,
navigation or actuator path**.

## First Pi 5 IMU-only bench — 2026-09-30

The user lifted the Pi-test deferral **for the USB IMU only**. Robot power,
servos, flashing and physical motion remain deferred. On `raspberrypi`
(`aarch64`, Pi OS kernel `6.12.20+rpt-rpi-2712`), the IMU appeared as the
CH340 USB serial adapter at `/dev/ttyUSB0`, with by-id link
`usb-1a86_USB_Serial-if00-port0`. The Servo 2040 remained the separate
`ttyACM0` device. The CH340 advertises no unique serial number; a second
similar adapter could make that by-id name ambiguous, so this is not final
device-identity qualification. Its observed by-path link was
`platform-xhci-hcd.0-usb-0:1:1.0-port0`.

The current read-only reader and decoder were copied to a temporary Pi bench
directory and run for 12 s against the explicit IMU by-id path. Final status
reported 24,518 bytes, 1,196 checksum-valid frames, all four channels fresh,
zero dropped or epoch-discarded records, and no output error. The last
disconnected status was the expected `reader_stopped` at the finite-duration
end. A subsequent 60 s run reported 122,672 bytes, 5,984 checksum-valid
frames, fresh channels immediately before stopping, and again zero dropped or
epoch-discarded records and no output error. No sensor commands, calibration,
rate/mode changes, network forwarding, actuator commands or robot tests were
run.

This establishes initial Pi enumeration, permissions and live read-only
acquisition. It does **not** close sustained acquisition, USB unplug/reconnect,
modem-line transients, adapter uniqueness, clock/latency, mounting or control
qualification. Observe-only provenance and `qualified_for_control=false`
remain unchanged.

Intended path: IMU USB → Pi 5 independent sensor acquisition → authenticated
sensor ingress on the off-robot server. Keep the actuator bridge separate.
Physical/replayed observations do not change servo commands or simulator inputs.
The synthetic IMU frame and ideal specific-force changes are tracked separately
below. Physical acquisition remains unchanged.

## Direct point-velocity fusion experiment — 2026-09-29

Status: **test-local host prototype, not promoted or control-qualified**. Built
on local `5d0bffb` with unrelated bridge/firmware/visualiser changes preserved.
No physical IMU setting, Pi application, live estimator, physics sensor,
actuator command, gait, safety policy or wire protocol was changed. The runner
default is still the original `baseline` shadow estimator. Actual Pi testing
remains deferred.

### What was implemented

- Explicit `--estimator direct-velocity --motion-evidence point-velocity`
  branch. The independent source samples **world-frame velocity at the IMU
  point**, not a body/COM velocity silently passed through a rotation. A
  nonzero body-frame mounting offset is supported in the analytic fixture,
  including rotational velocity and acceleration. This is prescribed synthetic
  aiding, **not measured odometry** or robot commands.
- A pure-Python, fixed-lag error-state experiment estimates point velocity,
  attitude and accelerometer/gyro biases. The 18-error covariance includes
  held-sample IMU-noise nuisance states, so splitting an IMU interval at a
  delayed velocity observation does not pretend the two pieces have
  independent sensor noise. Quaternion propagation uses SO(3) integration;
  delayed samples replay from acquisition time, then propagate to the current
  poll. The direct velocity innovation is never differentiated into an
  acceleration observation. Source identity, stream epoch, clock, point and
  bounded history are checked. The Python implementation uses no NumPy.
- The initial gravity alignment now requires four independently sampled,
  mutually consistent point velocities over at least 120 ms, four coherent IMU
  frames, and an accelerometer magnitude near gravity. This is an
  **assumed stationary bootstrap**, not proof of rest. The filter retains an
  arbitrary heading gauge; velocity updates are not allowed to assert an
  absolute yaw from a broad, unsurveyed starting heading. Model covariance and
  three-sigma tilt tubes are **assumptions**, not calibrated coverage.
- Added a combined yaw-plus-translation fixture. The commanded trajectory is
  specified independently of the IMU generator's reference attitude and
  analytic acceleration. Host tests prohibit either of those truth interfaces
  from being called by the velocity source. A nonzero lever arm uses the same
  body point in the velocity source and IMU specific-force generator.
- Generated colored velocity noise, outliers, drift and underreported noise are
  separate *negative* challenges. The assumed white/zero-mean model is not
  silently widened to fit them. Even if the angle remains under 2°, a model
  violation makes the full diagnostic red. Accuracy on available estimates,
  availability and assumed covariance coverage are reported separately.

This follows the delayed-fusion/current-prediction and error-state modelling
ideas documented by [PX4 EKF2](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf)
and [Solà's quaternion error-state treatment](https://arxiv.org/abs/1711.02508).
Those sources motivate the experiment; they do **not** establish correctness
or qualification of this implementation.

### Measured host-only comparison

At 25 Hz IMU and velocity acquisition, 200 Hz polling, six seconds, ten seeds
0–9 with generated accelerometer noise 0.05 m/s² and gyro noise 0.001 rad/s
per axis; direct/noise-aware velocity noise 0.002 m/s per axis. Each estimator
receives the same IMU noise/timing seed. The projection/ideal-evidence branch
is excluded from this table because its auxiliary data are not comparable.
“Pass” means the complete diagnostic, including each candidate's own declared
assumptions; it is not a robot-control gate.

| Fixture | Baseline | Delayed derivative | Direct velocity | Direct availability | Worst direct tilt / relative yaw |
|---|---:|---:|---:|---:|---:|
| Stand | 10/10 | 10/10 | 10/10 | 97.3% | 0.893° / 0.064° |
| Smooth acceleration | 0/10 | 10/10 | 10/10 | 97.3% | 0.893° / 0.065° |
| Abrupt acceleration/stop | 0/10 | 0/10 (derivative model) | 10/10 | 97.3% | 0.893° / 0.064° |
| Simultaneous turn + translation | 0/10 | not supported by that COM/body-frame candidate | 10/10 | 97.3% | 0.893° / 0.066° |

The direct run had zero stale available estimates and zero assumed tilt-tube
violations in these synthetic seeds. At 120/200/240/480 Hz, a 50 mm mounting
offset in the combined-motion fixture passed at each cadence after the
four-sample bootstrap change: 97.2–97.3% availability and ≤0.216° peak tilt.
These are input/output screens, not a test of physical synchronisation or sensor
mounting. Python shadow-step p99 was **3.46–4.77 ms** in that cadence sweep;
an earlier noisy run reached **6.77 ms**. These host times are not a
production-physics performance measurement and do not justify a real-time path.

### Retained negatives and decision

- `accelerated_start` has **zero available estimates**. Constant acceleration
  from startup does not give the quiet velocity window needed to
  anchor tilt. Reporting no attitude is preferable to a falsely confident one.
- A 500 ms velocity delay likewise has zero available estimates under the
  unchanged 100 ms prediction horizon. Ordinary 80 ms delay passes smooth
  acceleration, but availability falls to roughly 49%; additional evidence
  cannot erase transport age.
- Combined turn/translation after a source dropout or epoch restart now passes
  the **conditional** 2° screen because the longer bootstrap withholds uncertain
  outputs. Availability falls to **66.4% / 36.3%** respectively, so this is not
  recovered continuous navigation. A +0.01 rad/s gyro-Z bias still exceeds the
  relative-yaw screen in six seconds. Heading is always marked invalid; the
  current filter does not use world-velocity excitation to estimate yaw.
- Colored noise, an injected 0.5 m/s outlier, +0.1 m/s² velocity drift and
  underreported velocity noise are **red model-violation challenges** even if
  the short-run angle looks good. The filter assumes white, zero-mean aiding;
  outlier rejection alone is not qualification for correlated or biased data.
- A self-consistent false-stationarity aid remains a fundamental counterexample:
  agreement between two velocity packets and accelerometer magnitude near g
  cannot certify true rest. No physical aiding quality or clock/mount survey
  has been performed.

**Decision:** retain this as a test-local branch. It removes the derivative's
latency/noise penalty on these analytic trajectories, but it does not resolve
heading observability, dynamic-gap recovery, false startup evidence, real
odometry provenance, or runtime cost. Do not connect it to RobotRuntime or
activate it on physical IMU samples. Next isolate delayed/restart heading
behaviour and test an independently specified aiding-quality/fault model;
only then assess a native implementation and physical timing/mount evidence.
[Options and reproducer](IMU_OBSERVATION_PROTOCOL.md#direct-velocity-candidate-test-local-error-state-fusion).

### Measurement-contract replay batch — 2026-09-29

Status: **host-only preparatory work; no physical velocity source selected**.
The committed prototype began at `85b9f2c`; earlier hardware and visualiser
work remains separate. We cannot truthfully qualify a source or a clock by
replaying an analytic stand fixture.

- `imu_velocity_replay.py` accepts only a strict v1 JSON measurement fixture
  labelled `synthetic_measured_replay_not_hardware`. The fixture contains raw
  IMU and point-velocity packet values, sequence/epoch, acquisition/delivery
  times, declared world frame, point, clock, uncertainty and quality. It
  contains **no truth pose**. Missing/extra fields, duplicate IDs/JSON keys,
  non-finite values, wrong provenance/frame/clock, inconsistent ordering and
  unsupported quality states are rejected. The CLI returns fixture and source
  SHA256s, validity/innovation counts and `truth_available=false`; output is private and never
  overwritten. It cannot ingest a physical USB recording as a qualified stream.
- The test-local fusion packet contract now retains quality and per-packet
  declared velocity uncertainty, floored by the filter's configured noise.
  A degraded/invalid packet or failed innovation check blocks velocity aiding
  and tilt immediately. A later accepted packet can restore aiding, but an
  epoch change requires a new four-sample bootstrap. Snapshot flags separately
  report `velocity_aiding_valid`, `tilt_valid`, and `heading_valid` (always false).
  `estimate_available` remains the backward-compatible tilt-valid alias.
  A source declaring more than 0.005 m/s per-axis velocity noise cannot
  bootstrap tilt from the quiet-window rule; it may still provide velocity
  aiding. This is an explicit assumed startup limit, not a measured sensor spec.
- The hand-authored 25 Hz stand fixture
  `hexapod-server/tests/fixtures/imu_velocity_stand_replay_v1.json` has SHA256
  `70355fe07827eb2513445b2aa68129e8d0d7348d96a8f7fa8f1ba823a58b0a82`.
  At 200 Hz replay: 52/113 polls have tilt valid, 96/113 have fresh velocity
  aiding, none claim valid heading or publish stale tilt. This short trace
  deliberately expires rather than refreshing a held packet.
- Fault tests: an explicit source-slip flag and an unflagged 2 m/s innovation
  both suppress output at 240–275 ms; a good packet restores it at 280 ms.
  Restart suppresses output until a fresh epoch-2 bootstrap. A +10 ms timestamp
  error prevents that quiet-window bootstrap, but a +40 ms full-sample offset
  still looks consistent on a motionless trace. Neither outcome calibrates
  multi-device clocks. A false, internally consistent stationary velocity
  source remains a demonstrated wrong-attitude case.
- Local linearisation shows **zero yaw-to-velocity sensitivity at rest** and
  nonzero sensitivity under horizontal acceleration; this is a necessary
  excitation diagnostic, not a heading solution. Heading validity stays false.
- The new three-axis velocity innovation statistic makes the uncertainty
  limitation visible: across ten nominal, noisy stand seeds its mean is
  **0.075–0.092**, versus 3 for an ideally calibrated chi-square(3) model.
  The assumed covariance is plainly conservative or misspecified on these
  fixtures; passing a three-sigma tilt tube is **not covariance calibration**.
  No covariance was tuned to synthetic data to force this statistic upward.

Run from repo root:

```sh
python3 hexapod-server/tools/imu_velocity_replay.py \
  hexapod-server/tests/fixtures/imu_velocity_stand_replay_v1.json
python3 hexapod-server/tests/test_imu_velocity_replay.py
```

Next gate: select a physically attainable velocity source, measure its true
frame/point/timestamp/uncertainty contract, and capture it independently of
reference pose. Add separate scoring truth *only in evaluation*. Until then,
no source-adapter choice, yaw promotion, physical qualification or native
real-time migration is justified.

### Temporary physics-sim velocity feed — 2026-09-29

Status: **test-only software integration; not a physical velocity source**.
The existing rigid Pinocchio simulator, server control path, wire protocol and
physical IMU observer are unchanged. Pi testing remains deferred.

- `physics_sim_imu_state_capture` starts an isolated `hexapod-physics-sim
  --serve` instance in proximal mode at 240 Hz for two simulated seconds. It
  captures only accepted completed-step chassis orientation, twist and
  interval-averaged IMU kinematics. No snapshot-only or held step is made into
  a sensor acquisition. It holds the relaxed joint targets: this is a
  settling/stand integration trace, **not a walking or heading trial**.
- `imu_physics_velocity_shadow.py` forms a simulated velocity observation at
  the declared IMU body point from `v_chassis + omega x R r`. The sim Y-up to
  server Z-up reflected basis is explicit, including the different axial
  angular-rate sign. IMU and velocity then have separate source identities,
  acquisition cadences (50/25 Hz), delay (5/20 ms), seeded noise, and optional
  velocity jitter/dropout. The estimator receives only delivered observations;
  the raw simulator frame is available only to the test's truth scorer.
- The velocity frame is labelled `physics-sim-server-world-v1`, not the earlier
  analytic world frame. Changing a source's frame mid-stream is rejected.
  All output remains shadow-only, heading-invalid and unqualified for control.
  A 280 ms velocity dropout withholds tilt after aiding expires and recovers
  when valid samples return. An invalid physics step clears pending packets and
  the latest IMU immediately, then advances the synthetic source epoch so
  recovery needs a fresh quiet-window bootstrap.
- Live CTest result (proximal 24, current checkout): 480/480 accepted states,
  48 delivered velocity packets, tilt valid on 325/480 polls, peak conditional
  tilt error **0.271°**, heading valid 0, control-qualified 0. Chassis motion
  here is essentially a brief vertical settling transient (peak speed about
  0.245 m/s), not horizontal gait excitation. The 10° test bound is an
  integration sanity screen, not an uncertainty calibration or navigation gate.

From repo root, with the simulator already built:

```sh
source scripts/lib/pinocchio_env.sh
export HEXAPOD_PHYSICS_SIM_EXE="$PWD/hexapod-physics-sim/build/hexapod-physics-sim"
cd hexapod-server
cmake --preset tests
cmake --build --preset tests --target physics_sim_imu_state_capture -j2
ctest --preset tests -R '^imu_physics_velocity_shadow$' --output-on-failure -V
```

Without `HEXAPOD_PHYSICS_SIM_EXE`, the same CTest runs the pure frame/timing
tests and explicitly skips its live-simulator case. Commanded horizontal
travel, turns and a source restart are covered below. This is still an
oracle-derived synthetic aid. Actual
velocity provenance, mount/time calibration, covariance calibration and any
control use remain deferred until a physical source is selected.

#### Production-gait motion follow-up — 2026-09-29

The temporary feed now also has an opt-in trace in the **existing walk-distance
test harness**. It drives RobotRuntime and PhysicsSimBridge with forward WALK,
STAND/stop, and turn-in-place WALK, without changing their normal CTest gate or
the production bridge. The special trace mode records server-frame body pose,
twist and ideal IMU from each accepted bus read. Test scoring may inspect pose;
the shadow estimator receives only separately sampled IMU/velocity packets.
There are 400 stand and 800 motion reads per segment at 5 ms, 2,400 reads or
12 simulated seconds total. Trace acquisition times are the counted fixed
`StepCommand` periods, not host receipt times or physical sensor timestamps.

The bridge trace has **ideal IMU at chassis COM**. It does not expose angular
acceleration at a displaced mount, so this dynamic trial keeps the IMU point at
COM; the raw-state test above covers nonzero point-offset conversion. Do not
infer that the real Yahboom module's mount or a physical velocity device is
surveyed. No physical frame or clock is created by this test.

One live run (proximal 24, no held states) travelled 0.394 m forward and
turned 0.754 rad. Baseline tilt was valid on 792/800 forward, 400/400
stop/stand, and 800/800 turn polls, with maximum conditional tilt error
1.13°. Dropping eight 25 Hz velocity acquisitions over a 350 ms window during
forward WALK reduced valid forward polls to 755/800; after the aid became stale
tilt was withheld, then it recovered on later valid packets. Heading stayed
invalid and control qualification false. The Python shadow implementation's
observed p99 was 4.48 ms on this run at the 5 ms bus cadence: **not** a
production real-time pass, particularly given interpreter and machine jitter.
These are conditional synthetic-integration results, not calibrated covariance
or physical IMU accuracy.
An unflagged +2 m/s velocity packet during forward motion is innovation-
rejected, immediately withholds tilt, and recovers on the next good packet.
One dynamic run reported mean velocity NIS 3.07; this near-ideal number in a
single simulator trajectory does **not** repair the previously low stand NIS
or calibrate the uncertainty model. Both distributions need multi-seed work.
The test-local screens require at least 95% baseline tilt availability in
forward and turn phases and less than 3° conditional tilt error in every phase,
including after dropout. They are not thresholds for the physical robot.

Run from `hexapod-server/` after building its test targets and the simulator:

```sh
source ../scripts/lib/pinocchio_env.sh
cmake --preset tests
cmake --build --preset tests --target test_physics_sim_walk_distance -j2
ctest --preset tests -R '^imu_physics_velocity_motion$' --output-on-failure -V
```

The CTest uses the configured simulator executable. `HEXAPOD_IMU_DYNAMIC_TRACE`
is consumed only by the test binary; normal walk-distance scoring is unchanged.
The three-run fault campaign below adds multi-seed repeatability and timing,
frame-direction, persistent-velocity-error and source-epoch challenges. It
cannot replace choosing and characterising a real velocity source.

#### Repeated motion and fault campaign — 2026-09-29

Status: **test-only diagnostics, not estimator qualification**. The longer
`imu_physics_velocity_fault_campaign` CTest launches three independent
forward/stop/turn simulations. Each completed-state trace is replayed through
five independent synthetic observation feeds, with seeds 19, 37 and 71 across
the runs. Every replay sees the same plant inputs for its run; only the
observation fault differs. Simulator truth stays in the test's scorer, not the
estimator. Output is one machine-readable `IMU velocity fault campaign:` JSON
record per run.

The challenges start 500 ms into forward WALK:

- A persistent unflagged +0.12 m/s world-forward velocity bias.
- A forward-velocity sign reversal with the metadata still claiming the
  server world frame. This models a silently wrong frame mapping.
- A +15 ms acquisition-clock offset, within the simulated source's 17–23 ms
  delivery delay. Receipt time is left unchanged, so no future packet is used.
- A source restart that discards queued old-epoch packets and forces fresh
  IMU/velocity identities while the simulator itself stays healthy.

The scorer records validity and **conditional** tilt and point-velocity
errors against plant truth for every phase, plus injected packet counts,
innovation rejections, NIS, withholding reasons, epoch changes, and the count
of published errors above diagnostic 3° / 0.05 m/s screens. Those screens are
not calibrated confidence or physical safety thresholds. The campaign asserts
the baseline's existing motion screens, the explicit restart/withholding and
later stand-to-turn recovery, rejection of the reversed direction, and the
unchanged heading/control boundary. It deliberately does not assert that
every subtle bad packet is detected; that is what the census is intended to
reveal.

A separate estimator-only timing pass replays already prepared observations
three times after the simulator has exited. It excludes feed generation and
truth scoring, and reports p50, p99, maximum, and calls over the 5 ms bus
period. These are Python host measurements, not a Pi or production real-time
benchmark.

Pre-hardening three-run census on the dirty 2026-09-29 checkout (proximal mode, virtual COM
IMU): forward travel was 0.386–0.389 m and turn yaw 0.743–0.764 rad. Baseline
forward tilt was valid for 792/800 polls in each run; turn tilt was valid for
800/800. Conditional baseline peak tilt error was below 1.7°. The per-run
synthetic seed changes noise/delay; the three live plant captures are separate,
but this is **not** a physical or statistically representative campaign.

| Challenge | Observation across three runs |
| --- | --- |
| +0.12 m/s persistent forward bias | 237 packets altered per run. Forward tilt stayed valid for 783–784/800 polls, and the estimate remained above 0.05 m/s point-velocity error on every exposed valid forward poll. The bad source can look usable; innovation rejection is not a systematic-bias detector. |
| Forward sign reversed | Extra innovation rejections reduced forward valid polls to 465–591/800, but 356–483 exposed forward polls still published an estimate with >0.05 m/s velocity error. One run published 33 forward tilt estimates above the diagnostic 3° error screen (peak 4.27°). Rejection is partial, not a fail-closed frame check. |
| Acquisition timestamp +15 ms | Accepted in all runs; NIS sometimes improved. This does **not** validate the shifted clock. A physically surveyed clock relation is still required. |
| Source restart during forward WALK | Old pending packets were discarded, epoch advanced, and forward valid polls fell to 100/800. A quiet stand allowed 783–800/800 valid turn polls later. One run nevertheless published seven later stop/stand tilt estimates above 3° (peak 3.35°). Recovery requires its own truth screen. |

The isolated Python estimator replay had p99 roughly 4.5–4.9 ms in this
remesure and 18–57 of 7,200 calls exceeded the 5 ms bus period per run;
earlier host timing reached 5.9 ms p99. That is **not** a real-time pass. The
conditioning, timestamp and bias results are reasons to keep all outputs
shadow-only, heading-invalid and unqualified for control. In particular,
`tilt_valid` only means the prototype's internal prerequisites hold; it is not
proof that the injected velocity or the resulting tilt is correct.

Source-health hardening remesure (same test-only candidate, 2026-09-29):

- Three consecutive **post-bootstrap** velocity disagreements within 250 ms
  quarantine the source until a new epoch. Pre-bootstrap innovations are not
  evidence against a source, and isolated rejections still recover on a good
  packet. This is an internal test-only policy, not a calibrated fault rate.
- After any source loss/change, gravity rebootstrap additionally requires a
  four-packet/120 ms window below 0.05 m/s point speed and 0.1 rad/s gyro
  magnitude. It aligns to the **median acceleration across the window**, not
  the last contact-vibration spike. A deterministic test injects a final
  0.8 m/s² spike: last-sample alignment would be wrong by ~4.7°, while the
  median stays below 1°. None of this proves true rest if the velocity source
  itself is biased or stalled.
- In a new three-run live census, ordinary forward and turn retained 792/800
  and 800/800 valid polls; no baseline source was quarantined. Reversing the
  forward velocity now quarantined all three source epochs: no estimates were
  published after the 100 ms diagnostic exposure window, including the turn.
  Neither restart nor reversed-frame trials published a tilt above 3° in
  those three runs. Withholding is intentional, not a recovered velocity.
- A paired restart-window sweep on 20 further live captures compared
  4/120 ms, 6/200 ms and 8/280 ms against the **same** plant traces. All had
  zero >3° publications, but the 8/280 rule missed the ≥95%-valid turn
  recovery screen in four captures, versus two for 6/200 and one for 4/120.
  The shorter median-based 4/120 rule is retained. Another 30 live captures
  produced zero >3° restart publications and one poor turn recovery
  (16/800 valid polls). Across the 50 paired/additional captures, the
  selected rule had zero observed >3° restart publications but two availability
  shortfalls. This is a bounded synthetic census, **not** a statistical or
  physical safety guarantee. If no quiet window exists, the estimate remains
  withheld; the live fault CTest reports recovery availability rather than
  forcing it green. Clean-quiet epoch recovery has a separate deterministic
  replay test.
- A steady +0.12 m/s bias still escaped: all 672 exposed valid forward polls
  per run had >0.05 m/s velocity error against simulator truth. The +15 ms
  timestamp offset still looked plausible. Neither can be certified from IMU
  plus that same single velocity stream; source-level frame/clock survey and
  independent velocity evidence remain prerequisites.
- Profiling traced most Python time to 18×18 matrix dot products. On this WSL
  Python 3.14 host, `math.sumprod` reduced isolated estimator p99 to
  1.96–2.05 ms, with 0–2 of 7,200 calls exceeding 5 ms per run. Older Python
  retains the original arithmetic fallback. This is a useful host improvement,
  **not** a Pi deadline or native production qualification.

The `imu_physics_velocity_fault_campaign` CTest now asserts that sustained
reversed-frame input enters quarantine and that reversed-frame/restart trials
publish no >3° diagnostic tilt in the three live runs. These synthetic screens
do not license physical IMU or velocity-based robot control.

Run from `hexapod-server/` after building `test_physics_sim_walk_distance`:

```sh
source ../scripts/lib/pinocchio_env.sh
cmake --preset tests
cmake --build --preset tests --target test_physics_sim_walk_distance -j2
ctest --preset tests -R '^imu_physics_velocity_fault_campaign$' --output-on-failure -V
```

Physical velocity provenance, timestamp/frame survey, real IMU noise,
uncertainty calibration and Pi execution remain open. No control, solver,
gait, physical IMU or protocol path is changed by this campaign.

## Noise-aware sampled-velocity experiment — 2026-09-29

Status: **implemented and host-tested, not promoted or control-qualified**.
Tree: dirty checkout on `edf636c`; earlier hardware-link, firmware and visualiser
changes preserved. Physical/Pi tests remain deferred. No physical sensor settings,
control estimator, gait/safety/solver limits, live simulation sensor or protocol
changed. Baseline remains the runner default; physical observations cannot
activate either candidate.

### Mechanism and boundaries

- Added `imu_noise_shadow.py`, explicitly selected with `--estimator noise-aware
  --motion-evidence sampled-velocity` in the existing analytic runner. The old
  projection candidate is retained as a comparison, including its failure cases.
- Auxiliary velocity has independent sampling, noise and delay/jitter; it reads
  only a separately prescribed velocity program. Differentiation uses scheduled
  endpoints bracketing IMU acquisition, **after both packets arrive**. It never
  reads the analytic derivative or true attitude. Pending/history queues are
  bounded. Original IMU acquisition/receipt age survives pairing. Endpoint
  selection is deterministic across polling cadences despite arrival jitter.
- Compensation uses the differentiated acceleration, then smooths gravity
  correction with `alpha=1-exp(-dt/0.5 s)`. Causal gyro propagation and bounded
  prediction remain as before. This is not an EKF or implemented INS.
- Actual noise generation and declared noise assumptions are independent flags.
  Velocity derivative uncertainty includes endpoint noise, timestamp uncertainty
  and an assumed acceleration-variation bound. Overlapping differences are not
  treated as independent covariance updates; the tilt radius uses triangle
  inequalities. Gaussian noise is unbounded: **assumed noise tubes are not
  calibrated confidence or guaranteed coverage**. Startup observation noise
  cannot be attenuated before attitude initialisation.
- The scorer independently audits auxiliary error, after estimation. An assumption
  failure keeps the diagnostic red even when tilt looks good. Accuracy on available
  outputs, availability, auxiliary coverage and attitude coverage remain separate.
- Current evidence assumes a COM sensor and zero body-velocity transport term.
  Fixtures translate with fixed attitude or rotate without translation. No measured
  odometry, physical synchronization, `omega × v_body` transport or sensor lever-arm
  correction is claimed. Wrong startup evidence and unobservable yaw bias remain.

This follows the distinction between delayed fusion and current prediction
described in [PX4's estimator documentation](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf),
not a claim that our prototype implements or inherits EKF qualification.
[Detailed assumptions/options and reproducer](IMU_OBSERVATION_PROTOCOL.md#noise-aware-candidate-sampled-delayed-velocity).

### Comparison and retained negatives

Original five cases × five profiles × 120/200/240/480 Hz, 25 Hz IMU, six seconds:
baseline **76/100**, ideal-aided projection **100/100 conditional accuracy**,
sampled/noisy-velocity candidate **80/100 full diagnostic**. The candidate's 20
red cases are abrupt `acceleration_stop`: finite differentiation violates the
declared smoothness radius, not a hidden angle failure. All have finite/unit
outputs and zero stale estimates. Candidate peak tilt is ~0.357°, relative yaw
~1.814°, availability **45.6–49.1%**. The extra latency is honestly retained.

New `smooth_acceleration` uses a continuous raised-cosine acceleration with
bounded jerk. It is explicitly selected, not added silently to `--case all`.
All **20/20** profile/cadence runs pass, with no auxiliary/tilt-radius violations.

Noise campaign: ten seeds (0–9), accelerometer per-axis standard deviation
0.05 m/s², gyro 0.001 rad/s; candidate velocity 0.002 m/s per axis. Same IMU
noise/transit input for each estimator; projection gets ideal auxiliary evidence,
while the new candidate must sample/differentiate it.

| Case | Baseline full diagnostic | Projection full diagnostic | Noise-aware full diagnostic | Noise-aware peak tilt / availability |
|---|---:|---:|---:|---:|
| Stand | 10/10 | 0/10 (understated hard envelope) | 10/10 | 0.812° / 49.0% |
| Smooth acceleration | 0/10 (~6.68° false tilt) | 0/10 (envelope) | 10/10 | 0.812° / 49.0% |
| Abrupt acceleration | 0/10 (~8.63° false tilt) | 0/10 (envelope) | 0/10 (auxiliary model) | 0.812° / 49.0% |

Projection peak noise tilt is 1.009°. Noise-aware improves that, **not every
baseline peak**: baseline stand peak is 0.744°, versus candidate 0.812° from
initialisation. Stand worst last-second tilt is 0.172° baseline, 0.868° projection,
0.178° candidate. Settled attenuation is close to baseline, not proof of uniform
superiority or hardware readiness. For seed 9, candidate peak is 0.303° versus
projection ~0.82°; a single seed would overstate the conclusion.

Bounded sweep: velocity noise (actual=declared) 0.002/0.01/0.05 m/s × correction
time constant 0.1/0.5/1 s × stand/smooth acceleration, seed 9, same IMU noise.
At 0.002: all six pass, peak 0.303–0.379°, availability 49.0%. At 0.01: all six
conditionally pass, peak 1.293°, availability 46.1–48.5%. At 0.05: all six fail
with **zero available estimates**, despite declared noise being honest. No
assumptions/horizon are stretched to turn that into success; 0.5 s remains the
baseline-derived experimental value, not a selected hardware tune.

Other retained negatives: declared ±10 ms timing uncertainty with injected
−10 ms velocity clock offset produces zero available estimates at default
transport; +10 ms passes conditionally at 48.7% availability. A 500 ms velocity
delay cannot initialise (0 available). +0.01 rad/s gyro-Z bias still causes
~3.37° relative-heading drift in six seconds. Underreported velocity noise is
red. The self-consistent false-startup-evidence test still yields **11.46° false
tilt outside its declared radius**: there is no IMU-only certification of aiding.

### Verification and artifacts

- 12 new noise/matching tests; retained 16 projection and 15 timing tests pass.
  Includes no truth/analytic-derivative access, delivery causality, original-age
  preservation, jitter/cadence independence, rewritten/physical/epoch rejection,
  clock uncertainty, missing evidence, restart/dropout and deliberate negatives.
- Seven focused server IMU/frame/runtime CTests passed; all **69 selected host
  CTests** passed. Live proximal `physics_sim_walk_distance` passed once (12.62 s),
  not a rare-failure probability claim. No full verification/100-seed/soak or Pi test.
- Frozen v16 replay is untouched; checksum remains
  `d47248a183592342ab17b894fdf62514e757596c251bc0e5150fe7be2dccc135`.
- Final ignored artifacts: `hexapod-server/build-tests/imu-noise-20260929-checkpoint.vSQVyi/`:
  **433 summary records** (300 comparison matrix, 90 noisy seeds, 20 smooth profile
  runs, 18 bounded-sweep, 2 clocks, missing/bias and one trace summary), plus a
  1,201-poll trace. Each record includes capture HEAD/dirty state, parameters and
  five source SHA256s; source hashes checked against this implementation. Private
  outputs are non-overwriting. Artifacts are local build outputs, not the v16 fixture.
  Final stream/clock rejection guards were verified not to change any of the 433
  preceding numerical results; the checkpoint records have the current hashes.

### Decision and next work

Keep this test-local: it establishes that smoothing can retain baseline-like
noise attenuation while compensating acceleration **when aiding is usable**.
It also exposes a fundamental derivative-noise/latency trade-off. Neither high
availability nor unbiased/observable heading is solved; this is not promotion.

That next software experiment is now the separately scored
[direct point-velocity branch](#direct-point-velocity-fusion-experiment--2026-09-29).
The derivative candidate and its negative cases remain frozen comparisons.
Measurable timing, mounting and aiding quality are still prerequisites before
physical control integration; Pi qualification remains deferred.

## Motion-aware shadow experiment — 2026-09-29

Status: **test-local candidate implemented; not promoted or control-qualified**.
Tree: dirty checkout on timing checkpoint `bbea010`; earlier bridge, firmware
and visualiser work preserved. No physical sensor, Pi, robot command, calibration,
production estimator/solver mode, safety/gait threshold or protocol change.

### Design and boundary

- Added `tools/imu_motion_shadow.py` and an explicit `--estimator motion-aware`
  branch in the existing analytic timing runner. Baseline remains default;
  physical TLS observation and recorded-preview tools cannot activate it.
- Acceleration is separated from gravity using explicit, time/frame-matched
  auxiliary motion evidence. `--motion-evidence fixture-velocity` is an **ideal
  prescribed body-velocity program's analytic derivative**, not real odometry,
  a noisy velocity differentiator or robot commands. It reads source identity,
  sequence/time only: no IMU values or true/reference attitude. Without that
  explicit evidence the candidate cannot initialise gravity.
- After magnitude/direction consistency checks, the candidate projects tilt
  onto compensated gravity. Between samples it produces bounded-age gyro
  predictions derived afresh from acquisition state, never fed back into it.
  Past intervals use the previous gyro rate; the latest rate predicts forward.
  This fixes endpoint-rate misalignment in the initial candidate, not a tuning
  change to the baseline complementary filter.
- Error/rate envelopes are **declared analytic assumptions**, not calibrated
  covariance, confidence, sensor specifications or altered physical speed caps.
  Uncertainty grows when motion information is missing or prediction ages.
  Excess age/uncertainty withholds orientation; source/clock/stale failures still
  clear it. Rewritten, mismatched, unsupported physical and high-error inputs
  cannot become apparently stationary motion.
- New diagnostics distinguish acquisition/current attitude, auxiliary provenance,
  error/state, prediction age/use, conditional tilt envelope, residual/innovation
  and attitude generation. Availability is scored separately. Yaw does not
  re-anchor merely because a current prediction was withheld; genuine resets
  still start new arbitrary-relative heading segments. Absolute yaw remains
  unobservable/unqualified.

This is a deliberately limited mechanism experiment, **not an implemented INS
or EKF**. The distinction between dynamic acceleration and gravity is consistent
with [VectorNav's inertial-navigation explanation](https://www.vectornav.com/resources/inertial-navigation-primer/theory-of-operation/theory-gpsins).
[PX4's estimator documentation](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf)
also treats external-aiding timing and uncertainty explicitly; it does not
validate our prototype or its chosen assumptions. Our inference is to test
explicit auxiliary evidence and bounded prediction before any control consumer,
not to copy a flight estimator or infer motion from servo targets.

### Same-input comparison

Same sensor/noise/transit inputs for both estimators: 100 six-second runs each,
five original cases × five profiles × 120/200/240/480 Hz polling, sensor 25 Hz,
seed 0, zero bias/noise. Candidate assumptions: prediction horizon 100 ms;
accelerometer-vector error 0.05 m/s²; auxiliary error 0.02 m/s²; sampled gyro
error 0.02 rad/s; unobserved true-rate bound 2 rad/s; tilt-envelope ceiling 20°.
These remain explicit experiments, not defaults for the physical sensor.

| Profile | Baseline accuracy screens | Candidate accuracy screens on available estimates | Candidate worst tilt / relative yaw | Candidate availability |
|---|---:|---:|---:|---:|
| Baseline | 16/20 | 20/20 | 0.0072° / ~0° | 100% |
| 80 ms delay | 16/20 | 20/20 | 0.0454° / 1.34° | 49.2–49.4% |
| 30±20 ms jitter | 16/20 | 20/20 | 0.0354° / 0.72° | 99.3–99.4% |
| 400 ms dropout | 12/20 | 20/20 | 0.0316° / 1.34° | 94.3–94.5% |
| Restart with 80 ms delay | 16/20 | 20/20 | 0.0454° / 1.81° | 48.8–49.0% |

All 200 runs have finite/unit estimates and zero stale estimates. Candidate
conditional tilt envelopes contain the reference in the ideal-input campaign;
the conservative envelope reaches **14.1°**, much looser than actual error.
The 100/100 result is **conditional accuracy**, not a full availability or
promotion pass. Particularly, 80 ms latency plus 25 Hz samples crosses the
100 ms horizon roughly half the time. No horizon was stretched to hide it.

The original false-tilt case is ~8.6° on baseline and zero on ideal-aided
candidate. Added tilted acceleration and already-accelerating startup cases
also improve from 8.49°/8.70° to zero. This proves compensation with explicitly
supplied ideal auxiliary evidence—not that a reliable real-world acceleration
estimate currently exists. Missing evidence or a 5 m/s² assumed auxiliary error
yields **zero available estimates**, with failed diagnostic accuracy, not fallback.

### Counterexamples and trade-offs retained

- **Noise:** seed 9, gyro noise std 0.001 rad/s, acceleration std 0.01 m/s²:
  baseline peak tilt 0.056°, candidate 0.165°. At 0.05 m/s² acceleration std,
  baseline reaches 0.281°, candidate 0.821°; candidate has **40 conditional
  envelope violations** and fails the screen despite angle error below 2°.
  Exact projection is noisier; assumed hard vector bounds are not Gaussian stds
  or measured calibration. No envelope/tolerance was widened to make it green.
- **Heading bias:** +0.01 rad/s gyro-Z bias still yields 3.438° relative yaw
  error after 6 s. Gravity compensation cannot identify it or qualify yaw.
- **False auxiliary claim:** a self-consistent but wrong zero-error auxiliary
  input at startup produces ~11.46° wrong tilt with zero magnitude residual and
  a false conditional zero-error bound. This is a preserved regression
  counterexample, not a solved gate. IMU alone cannot independently certify the
  auxiliary assumptions; all outputs remain `uncertainty_qualified=false` and
  `qualified_for_control=false`. After trusted initialisation, sufficiently
  inconsistent gravity directions are rejected against the prior envelope.

### Verification and artifacts

All 68 selected server host CTests pass. The focused six IMU/shadow/timing/
motion/frame/runtime-correction CTests pass; 16 candidate tests cover the
100-case comparison and the retained negative cases. Existing shadow/timing
tests remain green (15 each). Sequential live `physics_sim_walk_distance`
passes once (12.64 s), a regression screen rather than a rare-failure claim.
No C++ physics/estimator implementation or production setting changed.

Final checked reports: `hexapod-server/build-tests/imu-motion-20260929-final.LqfKh3/`
(ignored build artifacts), 211 summary case records plus two seeded-noise
traces, with tree `bbea010`/dirty flag, full settings and source SHA-256s.
These are new experiment artifacts, not replacements for any frozen fixture.
Full `verify.sh`, 100-seed locomotion/soak, physical qualification, promotion,
hardware activation and push are not included. CLI/settings/output reproduction:
[motion-aware candidate](IMU_OBSERVATION_PROTOCOL.md#motion-aware-candidate-explicit-auxiliary-input-not-a-physical-option).

### Decision and next work

Keep this candidate isolated and the baseline/ideal live sensor unchanged.
Do **not** treat commanded acceleration as measured motion or the ideal fixture
as proof of hardware performance. Next useful software work is a noisy,
independently sourced motion-evidence experiment with timestamp/derivative
uncertainty, plus a noise-aware fusion method that retains the baseline's
attenuation while accounting for acceleration. Compare both accuracy **and
availability**, preserve startup false-aiding and bias counterexamples, and do
not use ground-truth attitude inside the estimator. Genuine acquisition timing,
auxiliary-source qualification, mounting, gyro/accelerometer calibration and
heading observability remain prerequisites to physical control. Pi tests remain
deferred.
General rotating translation also needs the body-frame transport term
`omega × velocity_body`; non-COM mounting needs lever-arm acceleration. The
current fixture has fixed orientation during translation or zero translation
during rotation and a COM sensor; it is not that general motion pipeline.

## Host-only sampling and estimator timing — 2026-09-29

Status: **implemented and host-tested; accuracy limitations exposed, not
qualified for control**. Checkpoints: `19e5827` (ideal physics IMU) and
`331be65` (isolated acquisition, authenticated observation and shadow tools).
Earlier hardware/firmware/visualiser work is preserved separately in the dirty
tree. No device was opened, setting written, Pi tested or robot commanded.

### Implemented boundary

- Added `hexapod-server/tools/imu_timing_campaign.py`: standalone analytic
  attitude/specific-force truth, **not** a live contact-simulator replay or a
  replacement for `RobotRuntime`. Default sensor rate is 25 Hz; default poll
  rate is 200 Hz. The live physics IMU remains ideal and unchanged.
- Sensor acquisition runs independently of polling. A held frame retains its
  sequence, acquisition time and original conservative receipt age. Bias/noise
  RNG draws occur per acquisition, with a fixed seed, not per poll. Delay,
  jitter, dropout and restart profiles are explicit opt-ins; bias/noise defaults
  are zero and no guessed hardware calibration is applied.
- The typed sample allows an acquisition timestamp **only** for an explicitly
  shared simulation clock. Physical/replayed observation packets cannot select
  this clock or fabricate sensor time from host receipt ages. Their authenticated
  version-1 wire and poll-time integration remain unchanged.
- The shadow filter has a separate test-only simulated entry. It integrates
  acquisition intervals there, rejects rewritten/regressing timestamps, clears
  stale/gapped/restarted estimates and never revives queued old epochs. Delivery
  queues are bounded; reordered frames cannot rewind state. No control, safety,
  navigation, bus-health or actuator consumer was added.
- JSONL summaries identify settings, seed, tree revision/dirty state and source
  SHA-256s, plus current/acquisition-time errors, resets, age and runtime. Optional
  traces contain known truth and every polled estimate. Outputs are new private
  files, never overwrite existing results. See the [CLI and reproducibility
  contract](IMU_OBSERVATION_PROTOCOL.md#host-only-analytic-timing-campaign).

### Screen and results

100 six-second analytic runs: five cases × five profiles × polling at
120/200/240/480 Hz, sensor 25 Hz, seed 0, no bias/noise. Cases: level stand,
static pitch, smooth roll, relative-yaw turn, acceleration then stop.
The **2-degree screen is a diagnostic experiment**, not a changed robot gate.
No estimate was published beyond the 200 ms expiry; all quaternions were finite
and unit length. Relative heading re-anchors after resets, so a restart score
does **not** prove recovery of lost absolute heading.

| Profile | Non-acceleration accuracy screens | Worst current tilt / relative yaw | Acceleration-case peak false tilt |
|---|---:|---:|---:|
| Baseline, zero transit delay | 16/16 | 0.45° / 0.92° | 8.56° |
| 80 ms delay | 16/16 | 1.36° / 1.82° | 8.56° |
| 30 ms delay ±20 ms jitter | 16/16 | 1.00° / 1.12° | 8.56° |
| Drop acquisitions from 1.0–1.4 s | 12/16 | 1.54° / 3.63° | 8.70° |
| Restart at 1.5 s, 80 ms delay | 16/16 | 1.36° / 1.82° | 8.70° |

The dropout yaw case fails at all four cadences: a still-recent held orientation
lags current motion before expiry; expiry then removes orientation and recovery
starts a new relative-heading segment. Freshness alone is not current-attitude
accuracy. No freshness threshold or filter constant was changed to hide this.

The acceleration case fails at every cadence/profile. A level sensor with
1.5 m/s² horizontal acceleration for two seconds remains inside the existing
±15%-of-g magnitude check, so the gravity filter accepts it and estimates
8.6–8.7° of **false tilt**, despite zero angular motion. After acceleration
stops, last-second tilt error falls below 0.16°. This is an acceleration/gravity
ambiguity, not a coordinate or timestamp mismatch. Tests explicitly preserve
both observed accuracy failures rather than calling the campaign fully green.

### Verification and retained artifacts

- 15 timing tests and 15 existing shadow tests pass; timing tests exercise all
  four cadences and explicitly assert the two known accuracy failures.
- All 67 selected server host CTests and all five Pi-bridge host CTests pass,
  including the real mutual-TLS/pseudo-USB processes. These are host tests, not
  physical Pi/USB qualification.
- The final five focused IMU/shadow/timing/frame/runtime-correction CTests pass.
  Sequential live `physics_sim_walk_distance` also passes (one complete run,
  13.01 s). This is a regression screen, not a rare-failure probability claim.
- The checked 100-run JSONL campaign is retained under
  `hexapod-server/build-tests/imu-timing-20260929-checked.eU2jdd/` (ignored build
  artifacts, not frozen fixtures). Records identify dirty tree `331be659` and
  source checksums. Accuracy screen: **76/100**, with 20 acceleration misses and
  four dropout-yaw misses; zero stale/non-finite estimates across all 100 runs.
- Explicit illustrative inputs, **not measured hardware calibration**:
  +0.01 rad/s gyro-Z bias yields 3.438° relative heading error after 6 s; seed-9
  gyro noise std 0.005 rad/s and acceleration noise std 0.05 m/s² yield peak
  tilt/yaw errors 0.281°/0.199°. Same-seed traces repeat exactly; generated samples
  agree across polling cadences. Default noise/bias remains zero.
- No live default/config/safety/gait change, v16 edit/recapture, full `verify.sh`,
  100-seed locomotion campaign, physical test or push in this batch.

### Decision and next batch

Keep ideal live simulation as default, timing faults opt-in, physical/Pi tests
deferred and shadow estimates outside control. Host implementation/fault tests
passing does not qualify the filter. Next design a **test-local uncertainty and
motion-aware estimator experiment**, with independently supplied motion evidence
and explicit age/prediction limits. Compare it against these same known-truth
cases: modest acceleration must not become confident tilt, and missing gyro
samples must either produce bounded, labelled prediction or unavailable output.
Do not subtract hidden simulator truth, tighten a guessed acceleration threshold,
or activate physical input to obtain a pass. Actual sensor acquisition timing,
mounting, heading and noise qualification remain open.

## Ideal simulated specific force — 2026-09-29

Status: **implemented; targeted ideal-model and live regression screens pass**.
This supersedes the gravity-only limitation in the earlier frame/shadow batch.
Tree remains dirty on `49c5c80`; existing work is preserved, with no device
access, calibration, physical/Pi testing or commit in this batch.

### Model and boundaries

- Serve mode measures chassis world linear/angular velocity immediately before
  and after the **completed** `StepCommand` physics interval. Double-precision
  differences include net contact impulses; only transmitted fields are float32.
  Differentiation uses simulated time, not receipt time or network jitter.
- The server maps polar/axial vectors correctly and computes body-axis
  `f = a_COM - g + alpha × r + omega × (omega × r)`. World gravity comes from
  the configured simulator. Rest is +up specific force, free fall at COM is
  zero, and constant velocity contributes no acceleration.
- The built-in virtual sensor is at chassis COM with body-aligned axes.
  The explicit helper argument supports sensor offset in server body axes;
  it is **not** a claimed physical mounting, new config key or opt-in physical
  consumer. Offset terms are independently tested in rotated orientations.
- Measurements are **interval averages combined with endpoint orientation and
  rate**, not continuous instantaneous sensor samples. Noise, bias, delay,
  independent sensor cadence and quantisation models remain future work.
- Corrections are applied before the interval and do not masquerade as physical
  acceleration. Sequence-zero snapshots, partial intervals, held/unsupported
  states, non-finite data and zero quaternions cannot supply a valid IMU sample.
  There is no gravity-only fallback for missing kinematics. Current body-rate
  conversion remains available for body-twist reporting, but the partial IMU is
  explicitly invalid and its acceleration is zero.
- Added an independent IMU-kinematics StateResponse tail, revision 1. Overall
  physics handshake revision is now **2**: rebuild server/simulator together.
  Both ConfigCommand/ConfigAck decoders reject old/truncated/wrong revisions.
  Actuator tail revision, solver defaults, physical observation protocol,
  safety limits and frozen command-replay formats are unchanged.

### Verification

- Rebuilt simulator, complete server test tree and normal server binary.
- `imu_physics`: rest, free fall, acceleration, zero/custom gravity, tangential
  and centripetal terms, invalid-state rejection; 1,000 randomized orientation
  derivatives plus 1,000 rotated offsets against a sim-world rigid-point oracle.
- `test_imu_kinematics`: identical acceleration at 120/200/240/480 Hz, no
  correction differentiation, completed/held/snapshot/time/finite checks and
  handshake/tail revision rejection. Five focused physics CTests pass, including
  actual serve IPC interval/gravity verification, preview and correction protocol.
- 66 selected server host CTests pass; the four focused IMU/shadow/frame/runtime
  correction CTests pass after the final helper update.
- Eight live physics screens pass: zero-g UDP, 60-second stand, walk entry,
  turn clearance, slow-forward clearance, WAVE clearance, static tripod support
  and directional navigation. No gate or safety threshold was changed.
- Canonical `aggressive_governor`: pass, two strides, final STAND/NONE,
  path 0.470 m, displacement 0.343 m, zero held/speed-limit steps. Artifact:
  `/tmp/hexapod_locomotion_regression/1790692716187/874167`.
- Frozen v16 seed-0 replay passes at 120/200/240/480 Hz with the usual
  capture-plant contact-inertia override. SHA-256 remains
  `d47248a183592342ab17b894fdf62514e757596c251bc0e5150fe7be2dccc135`.
  No fixture recapture or alteration.
- Sequential `physics_sim_walk_distance`: pass (one complete CTest run, 12.73 s).
  This is a regression screen, not a new rare-failure probability claim.
- Full `verify.sh`, statistical rare-failure campaigns and physical tests were
  not run.

Decision: retain the ideal specific-force model. Next: explicitly selectable,
deterministic sensor update rate/bias/noise/delay, with reset/freshness and
cadence-equivalence tests; separately characterize the shadow filter using
recorded timing gaps. Physical qualification and active source selection remain
deferred/unclosed. This is not a complete hardware-accurate IMU model.

## Synthetic frames and non-controlling shadow estimate — 2026-09-29

Tree: dirty working checkout on `49c5c80`; pre-existing hardware/visualiser work
preserved. No commit, deployment, device access, settings write or calibration
was performed in this batch. WSL solver default and safety limits are unchanged.

### Findings and implementation

- `ImuSample` requires body-axis gyro/specific force. The physics adapter had
  supplied world-axis gyro. In addition, the established polar map
  `(-z_sim, x_sim, y_sim)` has determinant −1: angular velocity needs the axial
  sign, `-C`, to agree with the derivative of `C R_sim C^T`.
- Corrected body gyro to `R_srv^T (-C w_sim_world)`; bridge body angular velocity
  now uses that same rate. Outbound simulator angular corrections use
  `-C^T R_srv w_body`, including body-to-world rotation. The derivative audit
  checks 1,000 randomized orientations/rates and the inverse round-trip.
  This is a frame fix, not a threshold/gait/plant retune.
- At the end of this earlier batch, synthetic acceleration remained **gravity-only**. Translational acceleration,
  sensor lever-arm acceleration, noise/bias/delay and realistic sensor update
  cadence are not implemented by this batch.
- Added explicit internal C++ provenance for physics, contact-plane synthetic
  fallback and test injection. The matching immutable Python source contract
  carries physical-unqualified/recorded identity, one raw accel/gyro frame and
  conservative receipt freshness. Provenance cannot authorize control.
- Added opt-in `--shadow-jsonl` to the existing separate authenticated observer.
  It estimates gyro/gravity tilt and relative yaw without vendor fusion or
  magnetometer input. Mounting is unmapped unless explicitly assumed; even then
  it is unverified. The integration clock is server polling, **not sensor
  acquisition**. Repeats do not integrate/rejuvenate; stale data, gaps,
  disconnects and epoch changes clear the estimate. Blocked output is bounded;
  broken output fails cleanly. The control runtime has no physical consumer.
- `preview_imu_recording.py --shadow-output NEW_PATH` exercises this path with
  a saved recording, disposable credentials and no device/command access. The
  retained JSONL file is private (`0600`) and existing paths are rejected.
  Raw visualiser packets, wire protocols and frozen replay formats are unchanged.

See [source/shadow contract and all options](IMU_OBSERVATION_PROTOCOL.md#shared-source-contract-and-optional-shadow-estimator)
and [frame equations](REFERENCE_FRAMES.md#33-server-worldbody-velocity-conversion).

### Verification and artifacts

- Rebuilt the server test tree and normal `hexapod-server/build/hexapod-server`.
- 66/66 selected server host CTests passed, including IMU physics/shadow,
  frame conversion, runtime correction, estimation, safety and transport tests.
  `test_imu_shadow.py` contains 15 host-only cases, including actual mutual-TLS
  observer/sender processes and blocked/broken output consumers.
- Pi-bridge 5/5 CTests and visualiser 15/15 CTests passed. These are host tests,
  not a physical Pi qualification.
- Live proximal screens 7/7 passed: 60-second stand acceptance, walk-entry
  tracking, turn clearance, slow-forward clearance, WAVE clearance, static
  tripod support and directional navigation.
- Canonical `aggressive_governor`: pass, two strides, no fault, zero held/speed-
  limit steps; path 0.483 m, displacement 0.352 m. One screen, not a statistical
  rare-failure campaign or whole-project green claim.
- Frozen v16 seed-0 replay passed at 120/200/240/480 Hz with
  `HEXAPOD_PINOCCHIO_DISABLE_CONTACT_INERTIA=1`. Its SHA-256 before/after was
  `d47248a183592342ab17b894fdf62514e757596c251bc0e5150fe7be2dccc135`;
  this is the existing v16-named fixture, historically recorded under command
  hash `ddc6008e0cc1ac97` in the default-switch plan. The current file uses the
  replay v8 schema; the campaign label is not the schema version. No recapture.
- A 12-second host recorded preview yielded 236 shadow records, 196 available
  estimates, unit finite quaternions and a final unavailable record without
  orientation. All estimates remained recorded/unqualified; all four raw
  channels were observed and EOF was seen. Retained ignored artifact:
  `hexapod-server/build-tests/imu-shadow-recorded-20260929-body-frame-v1.jsonl`.
  Capture SHA-256 remained
  `c40e7835156f599b3fbb29285287b512c734c94492620d3459a31c34f70397ed`.
- Python compile checks and `git diff --check` passed. Full `verify.sh`, long
  randomized/100-seed campaigns and physical tests were **not** run.

Decision: keep the tested synthetic frame correction and opt-in shadow tools;
do not activate physical/replayed observations in control. This closes host
implementation, not mounting/accuracy/timing/heading qualification.

### Original next work (ideal stage completed above)

1. The ideal **specific-force** stage (explicit sensor position, chassis and
   lever-arm acceleration) is now implemented and tested above. Selectable
   deterministic bias/noise/update-rate/delay remain to be designed/tested.
2. Use recorded tests to characterize shadow-filter tilt recovery, timing jitter
   and gaps; retain the poll-clock limitation until genuine acquisition timing
   is available. Do not invent sensor timestamps from receipt ages.
3. Physical qualification remains deferred: stationary baseline/operator
   context, six faces, measured bidirectional turns, mounting and magnetic
   interference, followed by actual Pi/USB/network tests.
4. Design an explicit active source selector/control freshness contract only
   after qualification, with disconnect behavior and source-change reset tests.
   Do not add automatic real/replay/synthetic fallback or activate the shadow
   estimate through a provenance flag.

## Device and protocol evidence

The user supplied [Yahboom's older 10-axis repository](https://github.com/YahboomTechnology/10-axis_IMU_Module).
The connected device instead produces frames matching the current
[IMU-Sensor family](https://github.com/YahboomTechnology/IMU-Sensor), including
barometer output. Firmware 1.0.0 is now confirmed (experiment 07); exact board
revision and axis markings remain unconfirmed.
Do not assume the older driver or advertised maximum baud applies here.

- User confirmed direct USB connection, not a separate serial adapter.
- Windows: `USB-SERIAL CH340 (COM3)`, VID `1A86`, PID `7523`.
- Host baud census: structured data at **115200**, not 921600. Only host
  serial settings changed; no commands were sent to the module.
- Frames: `7E 23`, total byte length, function, little-endian payload,
  additive low-byte checksum. Embedded header bytes are not delimiters.
- Functions: raw IMU `04`, quaternion `16`, Euler `26`, barometer `32`.
- Raw acceleration: `(16/32767) × 9.80665` m/s²; gyro:
  `(2000/32767) × π/180` rad/s. Quaternion: floats `w,x,y,z`. Euler: radians.
- Magnetic values are labelled `mag_vendor_scaled` (`800/32767`): unit and
  calibration are not yet established for estimator use.
- Barometer height is relative to startup reference pressure, not chassis
  clearance or a centimetre-accurate ground-height measurement.

Primary protocol: Yahboom's [Communication Protocol.xlsx](https://drive.google.com/file/d/1IuBSfexS8KSehjWDmZlVP3vLu-mIEJwa/view),
linked from [the current vendor tutorial](https://www.yahboom.net/study/IMU_Sensor).
Workbook SHA-256:
`c46f433662abfa7a85191d263e8f09d15d3e4e985ebb2e54a3273f60186fee51`.
Vendor tutorial repo revision:
`61eda112c249cab6947d1ac1313a26749aa9f593`.

## Protocol capability and implementation inventory — 2026-09-29

Audited both complete worksheets in the user-supplied
`D:/Downloads/Communication Protocol.xlsx`: **Serial communication protocol**
(`A1:Y66`) and **I2C communication protocol** (`A1:G79`). Its SHA-256 matches
the reference above. The workbook was read-only and unchanged; no hardware
commands were sent during the audit or this documentation batch.

This inventory distinguishes documented capability, bench implementation and
physical verification. The separate Linux/Pi acquisition implementation below
is not physical Pi qualification, server ingress or estimator integration.
Worksheet cell references below
refer to this exact workbook revision. Supplied host-library details are
cross-checks, not substitutes for physical firmware verification.

### Serial host commands

All command lengths include the checksum. Start/clear operations are distinct;
clear/reset must never be inferred from a timeout or run during startup.

| Capability / function | Documented parameters and result | Implementation / verification | Workbook location |
|---|---|---|---|
| Firmware request `0x80` | Parameter `0x01`, then `0x00`; 7-byte request; 8-byte `0x01` version reply | Dedicated query helper; firmware 1.0.0 confirmed in 07 | `A6:P11` |
| IMU calibration `0x70` | `1` starts gyro/accelerometer calibration; `0` clears it; fixed marker `0x5F`; 7-byte command; matching `0x81` status | Not implemented or exercised; stationary procedure still needs qualification | `A14:P19` |
| Magnetic calibration `0x71` | `1` starts; `0` clears; marker `0x5F`; 7-byte command; matching `0x81` status | Start-only opt-in helper; success recorded in 08; clear intentionally unexposed; heading still unqualified | `A21:P26` |
| Temperature calibration `0x73` | Reference temperature ×100, low byte first, then marker `0x5F`; matching `0x81` status | Not implemented; length and signedness discrepancies must be resolved before use | `A29:P34` |
| Report rate `0x60` | Integer Hz in 10–100, marker `0x5F`; 7-byte command; **no return value**; default 25 Hz | Encoding/preview/replay implemented offline; live setter not implemented; existing captures observe approximately 25 Hz, not a tested rate change | `A37:P39`, `P50` |
| Fusion algorithm `0x61` | `6` or `9`, marker `0x5F`; 7-byte command; **only 9/10-axis modules can switch**; no return value | Encoding/preview/replay implemented offline; live setter not implemented; active algorithm unknown; no documented serial getter | `A41:P43` |
| Reset user data `0xA0` | `1`, marker `0x5F`; listed 7-byte command | Intentionally unexposed; vendor library warns reset clears calibration; workbook explanatory note is erroneous | `A45:P47` |

Calibration replies use `0x81` with the requested calibration function and
status `0` (failure) or `1` (success). For serial replies, zero is **not** an
"in progress" result. Decode support for `0x81` already exists, but the bench
analyzer accepts a deliberate magnetic-start transaction, firmware query or
exact single rate/mode request; replay does not authorize device writes. The
configuration commands have no acknowledgement and cannot be confirmed by an
unrelated or invented `0x81` reply.

Serial report-rate and algorithm setters provide no acknowledgement or
configuration readback in this workbook. A successful host write proves only
transmission. Report-rate effects can be checked from fresh per-channel data;
mode must remain labelled **requested, not read back** on USB. The version
request is not evidence of a general-purpose serial register-read facility.

### Serial receive frames and decoding

| Receive function | Length / data | Current coverage | Workbook location |
|---|---|---|---|
| Version `0x01` | 8 bytes; major/minor/patch as three bytes | Decoded; deliberate fresh reply verified | `A9:P11` |
| Raw IMU `0x04` | 23 bytes; nine signed little-endian 16-bit values: acceleration, gyro and magnetic XYZ | Strict framing/scales/unit tests and live capture | `A52:Y54`; signed types cross-check `I2C E8:E24` |
| Quaternion `0x16` | 21 bytes; four little-endian floats, `w,x,y,z` | Decoded and checked; raw non-unit quaternion preserved | `A56:W58` |
| Euler `0x26` | 17 bytes; three little-endian floats, roll/pitch/yaw in radians | Decoded; offline consistency checks, not independent heading truth | `A60:S62` |
| Barometer `0x32` | 21 bytes; relative height (m), temperature (°C), pressure and startup reference (Pa); 10-axis only | Decoded; not qualified for chassis-height feedback | `A64:W66` |
| Calibration status `0x81` | 7 bytes; calibration function and result byte | Decoded; magnetic transaction tested for fresh, wrong, failed and conflicting replies | `A17:P19`, `A24:P26`, `A32:P34` |

The workbook's scales are conversion constants, **not range-setting commands**:
acceleration `16/32767` (host library declares g), gyro
`(2000/32767)*(pi/180)` rad/s, and magnetic `800/32767` (host library declares
µT). Our acceleration conversion also multiplies by `9.80665` for m/s².
Keep physical calibration corrections separate from wire decoding, preserve
raw measurements, and do not rescale yaw to force agreement with a manual turn.

### I2C register coverage (not implemented)

The separate I2C interface is documented at slave address `0x23`, clock
100 kHz, with auto-increment consecutive reads and little-endian multi-byte
values (`A2`). These are hardware I2C operations, not USB serial commands.
No I2C wiring or register readback has been exercised on the attached module.

| Register span | Data / access | Workbook location |
|---|---|---|
| `0x01–0x03` | Firmware major/minor/patch; read-only bytes | `A5:F7` |
| `0x04–0x09` | Acceleration XYZ; read-only signed 16-bit values | `A8:F13` |
| `0x0A–0x0F` | Gyro XYZ; read-only signed 16-bit values | `A14:F19` |
| `0x10–0x15` | Magnetic XYZ; read-only signed 16-bit values | `A20:F25` |
| `0x16–0x25` | Quaternion `w,x,y,z`; read-only floats | `A26:F41` |
| `0x26–0x31` | Euler roll/pitch/yaw; read-only floats | `A42:F53` |
| `0x32–0x35` | Barometer relative height; read-only float | `A54:F57` |
| `0x36–0x39` | Barometer temperature; read-only float | `A58:F61` |
| `0x3A–0x3D` | Pressure; read-only float | `A62:F65` |
| `0x3E–0x41` | Startup reference pressure; read-only float | `A66:F69` |
| `0x61` | Algorithm type; **read/write**, so I2C offers documented mode readback | `A73:F73` |
| `0x70`, `0x71` | IMU and magnetic calibration control/status; read/write; 1 starts and 0 clears | `A76:G77` |
| `0x73`, `0x74` | Temperature reference ×100; `0x73` typed uint16/read-write, but high-byte register `0x74` separately says cannot read/write; transaction semantics need clarification | `A78:G79` |

The I2C table does not list serial report-rate `0x60` or user reset `0xA0`.
Do not expose them as I2C registers just because serial function numbers look
similar. Auto-increment is not a guarantee that a burst read is an atomic,
same-acquisition snapshot. Calibration-status timing and zero-value semantics
on I2C must be qualified independently; do not copy serial status assumptions.

### Errors, ambiguities and unsupported controls

| Finding | Evidence / consequence | Resolution required |
|---|---|---|
| Temperature command length mismatch | Serial `D30` says `0x07`, while `B30:I30` and the indices list 8 bytes. The vendor builder computes 8 bytes from the constructed command. All other 14 listed frame layouts match their length fields. | Treat 8 bytes as the source-supported candidate; add encoder tests and obtain vendor/firmware verification before a real temperature-calibration write. |
| Temperature signedness / high byte | Serial `P29` specifies ×100 but not signedness; I2C `E78` says uint16, whereas the host library packs signed 16-bit and accepts negative temperatures. `C79` disallows direct high-byte access. | Clarify negative-temperature and multi-byte I2C behavior; do not guess or implement a destructive probe. |
| Reset note is a copied mode-setting note | Serial `P45` repeats algorithm instructions even though row 46 is reset. | Keep reset unexposed; use vendor reset warning and a separately approved recovery procedure, not this note. |
| Euler/barometer rows mislabelled | Serial `A61` and `A65` both say "Return quaternion"; their function IDs, fields and nearby notes identify Euler and barometer respectively. | Decode by function ID, expected length and payload layout, not the copied label. |
| Float descriptions show byte-assembly expressions | The serial notes show shifts, while the I2C types and vendor implementation establish floats. | Reinterpret the assembled bits as little-endian floats; do not numerically cast the assembled integer to a float. |
| Settings persistence and startup behavior unspecified | No documented power-cycle persistence, reset-to-default guarantees, setter response or mode-change continuity. | Log requested versus observed state; qualify separately before unattended application at startup. |

The reviewed workbook documents **no** selectable sensor ranges, arbitrary
hardware scaling, filter/fusion gains, baud-change command, packet-selection
mask, acquisition timestamp/sequence counter, serial mode getter, calibration
coefficient export/restore or barometer-calibration command. These are absent
from this revision, not proof that all firmware versions lack them. In
particular, `FUNC_CALIB_BARO = 0x72` appears in vendor host constants but has no
command/register definition here; do not implement it from its name alone.

### Next interface batches and acceptance checks

This document inventory is complete for the two audited sheets; implementation
and physical qualification remain open. Preserve the existing USB bench and
separate actuator bridge. Suggested sequence:

1. **Command encoding and replay tests, no device writes.** Add explicit
   rate/mode encoders with legal-value checks, computed length/checksum,
   dry-run evidence and deterministic replay. Reject out-of-range requests
   rather than silently clamping as the vendor library does. Keep clear/reset,
   temperature calibration and undocumented functions unexposed. Test that
   no-ack commands cannot be reported as module-confirmed settings.
2. **Continuous Pi acquisition, observe-only.** Software implemented and
   host-tested below; physical Pi/USB qualification remains open. Separate USB reader
   with stable device selection, exclusive port ownership, bounded buffering,
   per-channel receipt time/age, reconnect epochs and invalid/stale reporting.
   Preserve raw frames, fixed SI conversions and mounting metadata. Test corrupt,
   partial, unknown, non-finite, gapped and reconnect streams, including the
   observed ASCII calibration interval. No fabricated acquisition timestamps.
3. **Deliberate configuration qualification.** After explicit operator approval,
   change one setting at a time. Measure 25/50/100 Hz per-channel cadence,
   host batching, gaps, errors and end-to-end latency; verify after reconnect
   and an approved power cycle. Rate is output cadence, not internal sample
   rate. On USB, record mode as requested but unconfirmed; qualify a controlled
   6/9-axis comparison only with the unknown-original-mode/restore limitation
   accepted. I2C readback is an optional separately wired experiment, not a
   prerequisite for the USB path or an automatic fallback.
4. **Sensor ingress and display.** Define versioned authenticated sensor
   messages with device/epoch, sequence, clock uncertainty, per-field age and
   validity. Keep sensor traffic independent of synchronous actuator requests.
   Add server/visualiser observe-only integration and stale/disconnect tests.
5. **Estimator qualification.** Complete six-face and measured rotation checks,
   establish the sensor-to-body transform, and test magnetic interference near
   safely powered robot electronics. Qualify roll/pitch and angular rates
   independently of magnetic heading; the remaining yaw discrepancy must not
   block observe-only acquisition or be hidden by a numerical scale tweak.

For bandwidth planning only, all four normal serial frames total 82 bytes per
cycle: at 100 Hz that is 8,200 bytes/s, versus 11,520 bytes/s for 115200 baud
8N1 before diagnostic traffic and host scheduling. This supports testing
100 Hz, not a guarantee of latency, zero loss or control-loop suitability.
The decoder has no device acquisition timestamp to recover from USB batching.

- [x] Audit both complete sheets and record commands/registers, source locators,
  implementation coverage and documentation defects.
- [x] Implement and test rate/mode encoding and evidence-only dry runs.
- [ ] Resolve temperature/reset ambiguities before exposing those operations.
- [x] Implement continuous Linux/Pi acquisition and host fault/reconnect tests.
- [ ] Qualify actual Pi/USB identity, ownership, modem-line behavior and sustained acquisition
  (**deferred by user, 2026-09-29**, not waived or passed).
- [ ] Deliberately verify settings effects/persistence on physical firmware.
- [x] Add independent authenticated observe-only sensor ingress and display;
  host-tested only, no estimator/control input or physical deployment.
- [ ] Complete physical calibration/frame/freshness gates before estimator use.

### Rate/mode offline implementation — 2026-09-29

Added `encode_report_rate` and `encode_algorithm` to the existing bench module,
not a parallel driver or device-write path. They compute command length/checksum
and reject non-integer or unsupported values. CLI previews
`--preview-report-rate-hz` and `--preview-algorithm` only emit JSON, optionally
to a new exclusive `--report` file. Both explicitly state no port opening or
transmission. Firmware/magnetic helpers and the read-only capture script are
unchanged; clear/reset/temperature/undocumented controls remain unexposed.

Recorded-request replay validates the schema-1 configuration header and exact
single transmit evidence. It always reports `requested_unconfirmed`. Rate
evidence includes per-channel receipt counts/groups, gaps and interval-rate
estimates from post-transmit receipts; no assumed settling window, tolerance
or physical pass threshold was added. Pre-command acquisitions may be buffered
and received later; a matching receipt estimate is not readback, internal
sampling frequency or persistence. A single timestamp group has no rate
estimate. Synthetic version/status replies cannot confirm a no-ack setting.

Verification: 24 unit tests pass (previous 16 decoder/diagnostic tests plus
eight configuration tests). Coverage includes all 91 legal rates, both modes,
golden bytes, invalid/boolean/fractional/string values, combined requests,
missing/duplicate/altered/unsafe transmit records, CLI errors, report overwrite
protection, batching/gaps and no false configuration confirmation. All 11
existing physical JSONL captures replay with finite reports, preserving their
raw files and previous experiment reports. All three Pi bridge CTests passed
(session, IMU decoder/configuration and TLS/pseudo-USB integration; total
13.23 s). This is software verification, not a real mode or frequency change.

At the end of that encoding batch, the next implementation was the separate continuous Linux/Pi reader with
explicit freshness/reconnect semantics. Physical setting application remains
a later deliberately approved experiment; no new IMU command was sent in this
batch and no estimator, actuator or server configuration changed.

### Continuous Linux/Pi reader — 2026-09-29

Implemented `hexapod-pi-bridge/tools/read_imu_linux.py`, reusing the existing
strict bench decoder rather than the vendor library. It runs as a separate
Python-standard-library process, not inside the actuator daemon. Runbook and
all options: [continuous reader](../hexapod-pi-bridge/README.md#continuous-linuxpi-imu-reader).
Tree: `49c5c80a4bf07ddafb10bc27e1356614dc2a708f` plus the preserved dirty
hardware campaign. No commit, IMU command, COM3 access, device attachment,
firmware installation or service deployment occurred in this batch.

Delivered:

- Explicit absolute by-id path by default, no scanning; direct tty/PTY paths
  require a deliberate bench override. Exclusive lock/tty ownership,
  receive-only descriptor at 115200 8N1, no echo/flow control, requested low
  DTR/RTS. Port/configuration errors are observable, retry the same device and
  release ownership; the implementation does not write any module packets.
- Acquisition JSONL schema 1 (`hexapod_imu_acquisition`), distinct from Windows
  raw captures. Per-process UUID, reconnect epoch, record/frame sequences,
  independent channel receipt times/ages, wire bytes for known packets and
  unchanged decoding/signs. No fabricated acquisition clock/sequence,
  normalisation, coordinate rotation, mode confirmation or sensor fusion.
- Raw/quaternion/Euler required for stream freshness; barometer optional unless
  explicitly required. Default 200 ms is a **host observation policy**, not a
  qualified control deadline. Each channel distinguishes missing/invalid/stale
  from disconnected. Diagnostic/version packets and ASCII cannot refresh it.
  Non-finite values and zero quaternions invalidate their channel without
  publishing NaN/Infinity; a non-unit quaternion remains raw/unqualified.
- Reconnect clears parser/channel state; old partial packets cannot cross
  epochs. Output is bounded to a configurable queue plus one bounded in-flight
  record, with oldest-complete-record drops and counters. Queued old-epoch
  records are dropped on unplug. An in-flight record can finish first, so
  future consumers must enforce stream/epoch/sequence and recompute age on
  receipt. Output shutdown is bounded/best-effort; final counts/last line are
  not guaranteed when the sink is blocked.
- No network transport, sensor ingress, estimator or actuator modifications.
  Every emitted record is `sensor_unmapped`, `qualified_for_control=false`.
  No rate/mode setter, startup calibration/reset or automatic physical recovery
  action. Acquisition resumes from a new empty epoch after reconnect.

Verification:

| Check | Result |
|---|---|
| New reader tests | 15 pass: per-channel freshness, required barometer, diagnostics, invalid/non-finite/zero quaternion, ASCII/corrupt/unknown/partial packets, clock jumps, sequence identity, parser/output bounds, partial/broken writes, raw receive-only tty, configuration failure cleanup, busy ownership, missing-device/CLI rejection, actual subprocess unplug/reconnect and blocked/broken stdout |
| Existing decoder/configuration tests | All 24 pass; default bench decoder behavior unchanged |
| Full component Release build and CTests | 4/4 pass: shared session, decoder, reader and existing TLS/pseudo-USB bridge; final remesure 15.81 s |
| Reader repeat screen | Five consecutive final CTest runs pass, 12.30 s total; 75 reader-test executions, including acquisition progress/drop telemetry while stdout is blocked |
| Historical physical captures | All 11 replay unchanged, 30,213 frames; reader agrees exactly with bench decoder values, ordering, wire bytes and counters; old analyzer reports remain finite; source SHA-256 before/after identical |

Decision: **keep observe-only reader; software milestone 2 complete, physical
qualification still open**. Simulated tty tests do not establish physical USB
modem-line behavior, real serial identity, sensor latency or mounting accuracy.
An exit code of zero is a completed reader run, not proof of healthy sensing;
missing/unplugged devices remain explicitly disconnected in status.

Priority update — 2026-09-29: the user deferred actual Pi testing for the time
being. Keep all physical qualification gates open; no native Pi testing or
deployment is scheduled by this update. The next software batch can be
independent authenticated sensor ingress and observe-only display (batch 4),
tested on the host with recorded data and simulated serial/network connections.
Such tests are not physical USB, clock, latency or control qualification.
Resume actual Pi/USB tests when the user is ready, before qualified deployment.
The 2026-09-30 IMU-only bench above supersedes this deferral for that limited
read-only test; robot hardware trials remain deferred.
Deliberate rate/mode experiments (batch 3) require separate operator readiness
and settings approval; they are not a dependency for read-only ingress design.
Six-face/mounting tests and the unresolved last stationary-hold context remain
open before estimator use. Heading improvement does not close those gates.

### Authenticated observe-only ingress/display — 2026-09-29

Completed the host-only software batch following the Pi-test deferral. The
server-host observer is a **separate process beside the control server**,
`hexapod-server/tools/observe_imu_server.py`, not a runtime sensor consumer.
`stream_imu_tls.py` consumes same-host acquisition JSONL; `replay_imu_capture.py`
provides explicitly recorded, real-time playback without a device. Shared
schema/checks reside in `hexapod-common/python/imu_observation.py`.
See [IMU_OBSERVATION_PROTOCOL.md](IMU_OBSERVATION_PROTOCOL.md) for the complete
protocol, assumptions, flags, credential and launch examples.

- Dedicated mutual-TLS sensor port 9874, default loopback listener, exact
  sensor-certificate pin and server IP-SAN verification. No remote plaintext,
  DNS, insecure fallback, auto-provisioning or automatic service start.
- One bounded poll/response with fresh session/request nonces. Re-decode wire
  frames before publication; reject schema, ordering, identity, validity,
  checksum/value or dimension mismatches. Four latest samples only; source
  EOF/disconnect/reused epoch and malformed input cannot preserve live data.
- Source-monotonic receipt age + entire request RTT yields a conservative
  host-receipt age estimate without shared remote clock origins. Sensor
  acquisition delay/clock accuracy remain unqualified. Default 200 ms is only
  observation policy. Same-host Linux loopback display adds local elapsed
  time, so queued/silent packets expire rather than freezing as "fresh".
- Separate **Physical IMU (observe only)** panel: ages, stale/invalid/silent
  state, source/epoch, recorded provenance, sensor-frame SI readings,
  unnormalised quaternion/Euler and barometer. Historical stale values dim.
  Sensor packets cannot replace robot pose, runtime status or control freshness.
- Every sample remains `sensor_unmapped`, `qualified_for_control=false`.
  No IMU settings, actuator/network defaults, estimator, gait, navigation,
  simulator or frozen locomotion fixture changed. Pi testing stays deferred.

Verification record (same preserved dirty hardware tree at HEAD `49c5c80`):
new protocol/TLS tests, full component CTests and visualiser CTests pass. The
recorded 10-second capture `2026-09-26-com3-readonly-01.jsonl` was played through
the real sender/observer, mutual TLS and UDP into the compiled C++ display
parser: all four channels recent, recorded/unqualified provenance preserved,
EOF cleared values, source SHA-256 unchanged. Temporary test certificates and
loopback processes only; no COM3/Pi access or deployed credentials/services.

| Final host screen | Result |
|---|---|
| New Python protocol/transport suite | 13 tests pass: schema/frames/ages, source lifecycle/closed epochs, key/CLI policy, replay validation and real mutual-TLS/UDP processes |
| Repeat with compiled visualiser validator | Five consecutive runs pass, 65 test executions, 17.84 s; producer packets accepted by the C++ parser |
| Full Pi bridge component CTests | 5/5 pass, final full screen 19.55 s, including existing session/decoder/reader/actuator TLS tests; no physical Pi involved |
| Visualiser build and CTests | 14/14 pass, 0.19 s; includes local expiry, reject/reorder and no control-pose mutation |
| Recorded end-to-end screen | Original 996-frame/10 s capture through playback → TLS sender/observer → UDP → C++ parser passes; all four channels, recorded provenance and EOF clearing verified |

At this transport milestone, full physics-inclusive `verify.sh` and actual
GUI inspection were not run (panel review follows below).

Decision: **keep opt-in observe-only path**. Physical qualification, mounting,
heading, setting verification and actual GUI inspection remain open. Next can
be host-only soak/fault and display review; qualified deployment or estimator
use still requires the deferred physical checks. This milestone supersedes
the earlier "next software batch" note, not the hardware deferral.

## Recorded panel review — 2026-09-29

Completed the next host-only display batch on the preserved hardware tree
at HEAD `49c5c80`. No COM3/Pi access, module settings or control changes.

Changes:

- `--observe-only`: no command socket or automatic scenario query, and no
  scenario/navigation/motion submissions. Existing ordinary launches unchanged.
- `--imu-panel`: open a separate closable sensor window. Reopen from the
  Control Room; the independent window is not hidden by F1. Explicit recorded
  banner, per-channel ages, missing/invalid readings, wrapped values and units,
  stale/silent dimming, and authentication labelled as the observer's report.
- Extracted the same production IMU widget for layout and optional OpenGL
  framebuffer QA. Review caught a small-display off-screen placement bug;
  fixed by bounding the window after saved position/display changes. Reviewed
  waiting, recorded fresh/stale, invalid quaternion, disconnected, observer
  silent and 320-pixel-wide cases. No horizontal truncation in final review.
- `scripts/preview_imu_recording.py`: one-command replay with disposable signed
  test certificates, isolated loopback ports, command-disabled viewer and
  temporary UI layout. Defaults to 30 seconds; no hardware or robot server.
  All flags, render QA and cleanup are in [the runbook](IMU_OBSERVATION_PROTOCOL.md#one-command-local-recorded-preview).

Verification:

- 15/15 visualiser CTests pass, including no-socket/no-UDP disabled-client
  checks and headless IMU layout cases. Optional OpenGL render screen passes;
  generated images inspected, including the actual received recorded packet.
- Observe-only Python suite expanded from 13 to 15 tests: recorded launcher
  mutual-TLS/UDP/EOF/checksum/cleanup and SIGTERM, plus bad CLI/capture rejection
  before credentials or processes. No serial device dependency.
- Final full Pi bridge component screen: 5/5 CTests pass, 21.82 seconds;
  final visualiser screen: 15/15 pass, 0.20 seconds. These are host suites,
  not actual Pi tests or full physics verification.
- Existing 996-frame capture `2026-09-26-com3-readonly-01.jsonl` played for
  12 seconds through the actual sender/observer. Transport-plus-render run:
  234 recorded packets, all-channel mask 15, recorded end seen. Graphical
  viewer run: 223 recorded packets, mask 15, end seen, clean process exit.
  Capture SHA-256 stayed `c40e7835156f599b3fbb29285287b512c734c94492620d3459a31c34f70397ed`.
  Packet counts are observations, not timing gates. Temporary credentials and
  process/layout directories were cleaned; QA images are local ignored artifacts.

Decision: **keep recorded preview and observe-only UI**. Panel rendering has
been reviewed; this does not claim every interactive UI control or physical
data path was qualified. Physical Pi tests remain deferred. Remaining software
work includes sustained-load/fault-soak and deployment/provisioning design;
mounting, six-face/heading and setting confirmation remain physical gates
before any separately designed estimator consumer. `verify.sh`/physics was
not run for this sensor-only change.

## Initial experiment — 2026-09-26

Project HEAD: `49c5c80a4bf07ddafb10bc27e1356614dc2a708f` plus preserved
uncommitted hardware-link work. Windows acquisition, no WSL USB attachment,
driver installation, module configuration, calibration or reset.

Local capture: `hexapod-pi-bridge/captures/2026-09-26-com3-readonly-01.jsonl`.
Adjacent machine-readable report: `2026-09-26-com3-readonly-01-report.json`.
Capture SHA-256:
`c40e7835156f599b3fbb29285287b512c734c94492620d3459a31c34f70397ed`.
Captures/reports are ignored local artifacts, not committed fixtures.

| Measurement | Result |
|---|---|
| Duration / bytes | 10.019 s / 20,419 |
| Valid packets | 996; 249 of each observed function |
| Per-channel observed rate | 24.85 Hz, consistent with nominal 25 Hz |
| Checksum / length / non-finite failures | 0 / 0 / 0 |
| Trailing partial frame | One header byte at capture end; not published |
| Largest host receipt gap | 48.76 ms |
| Quaternion norm | 0.9983123–0.9983125, not normalised |
| Mean acceleration magnitude | 10.086 m/s² (~1.029 g) |
| Mean temperature / pressure | 35.33 °C / 101,744 Pa |

Decision: **keep bench decoder; protocol/signal presence passes**.
This was an uncontrolled desk pose, not a stationary calibration/noise test.
Gyro peak was 0.866 rad/s: stationary bias cannot be inferred from these means.
Acceleration warrants a controlled six-face check, not automatic calibration.
Receipt gaps include Windows scheduling/USB buffering. Observed frames have no
acquisition timestamp or sequence field: counts cannot prove zero sample loss
or sensor latency. Each channel keeps its own receipt timestamp.

## User-confirmed stationary/flat experiment

User confirmed direct USB and flat placement. Requested no handling during
the 20 s read-only measurement. Capture `2026-09-26-com3-flat-02.jsonl` and
adjacent `2026-09-26-com3-flat-02-report.json`, under the same ignored captures
directory. Capture SHA-256:
`b948186e62a1909dc682cbb812ebc0868eb5d236df9c1e690284053c2ef51653`.

| Measurement | Result |
|---|---|
| Duration / bytes / valid packets | 20.016 s / 40,889 / 1,994 |
| Counts: raw / quaternion / Euler / barometer | 498 / 498 / 499 / 499 |
| Per-channel receipt rate | 24.88–24.93 Hz |
| Checksum / length / non-finite failures | 0 / 0 / 0 |
| Framing boundaries | 14 leading mid-frame bytes discarded; one trailing header byte |
| Largest host receipt gap | 50.28 ms |
| Acceleration mean XYZ (m/s²) | +0.0624 / −1.2303 / +9.7586 |
| Mean acceleration magnitude | 9.8360 m/s² (~1.003 g) |
| Mean gyro XYZ (°/s) | +0.0423 / −0.0411 / +0.0222 |
| Gyro standard deviation XYZ (rad/s) | 0.00454 / 0.00517 / 0.00330 |
| Mean Euler roll / pitch | −7.2167° / −0.1602° |
| Accelerometer-implied roll | −7.1854° |
| Quaternion norm | 0.9983123–0.9983125 |
| Barometer relative-height standard deviation | 0.0972 m |

Decision: **retain; plausible stationary inertial stream**. No formal accuracy
gate is closed by one face/desk measurement. Roll agreement between independent
raw acceleration and fused orientation supports the decoded convention, but
does not explain the roughly 7.2° tilt relative to the reported flat placement.
Check surface level, case-to-sensor alignment and multi-face calibration before
zeroing any angle or using attitude for balance.
The user subsequently confirmed this surface was not level; the repeat below
supersedes treating its −7.2° roll as evidence of a sensor/calibration defect.

Magnetic scaled-vector magnitude changed from ~47.3 to ~215.5 between the two
placements. The location/orientation were uncontrolled and the magnetic unit
is not established; this is not a calibrated field-strength comparison.
It motivates interference/heading tests, not automatic magnetometer rejection
or calibration. Do not approve heading accuracy from this bench. Likewise,
~97 mm barometer height variation is not usable as a 10 mm chassis-height
feedback measurement.

## More-level surface repeat — 2026-09-26

The user moved the module to a more level surface. Repeated the same 20 s
read-only capture at 115200 baud with no calibration/configuration changes.
Local capture/report: `2026-09-26-com3-level-03.jsonl` and
`2026-09-26-com3-level-03-report.json` in the ignored captures directory.
Capture SHA-256:
`d88cc43070cbf446f1fed045d9c14cdc3d0d93ac171e797d5405936113b97bed`.

| Measurement | Result |
|---|---|
| Duration / bytes / valid packets | 20.002 s / 40,837 / 1,992 |
| Counts | 498 of each observed function |
| Per-channel receipt rate | 24.90 Hz |
| Checksum / length / non-finite failures | 0 / 0 / 0 |
| Mean roll / pitch | −0.9643° / +1.7230° |
| Roll / pitch standard deviation | 0.0788° / 0.0354° |
| Acceleration mean XYZ (m/s²) | −0.2964 / −0.1638 / +9.8464 |
| Mean acceleration magnitude | 9.8522 m/s² (~1.0046 g) |
| Reported gyro XYZ | Exactly zero for all 498 packets |
| Quaternion norm | 0.9983123–0.9983125, unmodified |
| Largest host receipt gap | 44.70 ms |
| Barometer relative-height standard deviation | 0.1368 m |

Decision: **surface explanation supported; retain without zeroing/calibrating**.
Roll moved from −7.22° to −0.96°. Raw gravity direction agrees with the fused
roll/pitch, supporting the decoder and attitude interpretation. The new surface
is described as more level, not independently measured level, so remaining
roughly 1–2° cannot be assigned to sensor bias or case alignment yet.
Stability/noise is promising but not an absolute-accuracy certification.

Exact reported gyro zeros are device output, not proof of zero underlying
sensor noise/bias: quantisation/filtering/deadband may be involved. The next
physical check is a deliberate rotation to verify nonzero gyro response, sign
and agreement with attitude change, followed by controlled six-face alignment.
No automatic calibration, sensor-setting change, arming or estimator injection
was performed. The serial port was closed after capture.

## Initial yaw-response attempt — 2026-09-26, reviewed 2026-09-28

The requested motion was still 5 s, clockwise about 90° over 5 s, hold 5 s,
return over 5 s, then still 10 s. Capture timing did not establish those holds.
Local capture: `2026-09-26-com3-yaw-04.jsonl`. Final analysis:
`2026-09-26-com3-yaw-04-analysis-v2.json` in the ignored captures directory.
Capture SHA-256:
`5e9e7dedf3508c951d8e31fa64844ba7f0d5b6ed42e427b1b826fc55aefec1d3`.

| Measurement | Result |
|---|---|
| Duration / bytes / valid packets | 30.002 s / 61,287 / 2,989 |
| Raw / quaternion / Euler / barometer counts | 747 / 747 / 747 / 748 |
| Checksum / length / non-finite failures | 0 / 0 / 0 |
| Gyro Z range | −54.262 to +54.018 °/s |
| Nonzero gyro Z packets | 555 of 747 |
| Integrated gyro Z (host-time estimate) | +59.533° net; 172.212° absolute travel |
| Euler yaw first-to-last change | +51.054° |
| First / last 3 s peak gyro magnitude | 54.358 / 9.542 °/s |
| Roll range / pitch range | −6.30…+0.93° / −4.81…+2.16° |

Decision: **gyro response demonstrated; angle accuracy/round-trip test
inconclusive**. Motion was already present at capture start. Rate became
predominantly positive around seconds 6–11, and the ending heading did not
establish a return to the initial heading. User confirmation of the executed
sequence was not received before the turn was interrupted. Do not diagnose
an axis reversal or scale error from this uncontrolled timing.

The report's +84.380° endpoint-window change uses medians of the first/last
three seconds, not true stationary reference poses; its initial window had
substantial movement. It must not be treated as a calibrated angle. The
updated bench report retains both first-to-last and windowed yaw changes,
endpoint gyro peaks, unwrapped yaw, signed rate ranges and gyro excursions.
Tests cover wrap crossings, nonzero response and a round trip whose net
integral is zero despite real motion. Exact stationary gyro zeros therefore
do not imply a stuck sensor; underlying deadband/filtering is still unverified.

Next method: obtain readiness, start a longer capture **before** the movement
cue and collect a stationary baseline. Then ask for one slow clockwise turn
and a final hold, with no return leg or reliance on the user timing messages
against capture startup. Confirm direction, final pose and whether the device
was kept flat. No automatic sensor calibration or settings change follows.

## Confirmed single clockwise turn — 2026-09-28

Same HEAD plus preserved dirty hardware campaign. The 45 s capture started
before the turn cue, with a stationary baseline. The user confirmed one
clockwise turn, flat, ending about 90° from the starting direction with no
return. This is a manual approximate reference, not a calibrated turntable.
No device commands, configuration or calibration changes were made.

Local capture: `2026-09-28-com3-yaw-single-05.jsonl`. Original report:
`2026-09-28-com3-yaw-single-05-report.json`. Extended consistency report:
`2026-09-28-com3-yaw-single-05-analysis-v2.json`, all in the ignored captures
directory. Capture SHA-256:
`f37312c046e8d13329fe6ea0c2426251b885514fccee4721e34d4d4de823ce79`.

| Measurement | Result |
|---|---|
| Duration / bytes / valid packets | 45.017 s / 92,005 / 4,488 |
| Counts / observed rate | 1,122 of each channel / 24.924 Hz |
| Checksum / length / non-finite failures | 0 / 0 / 0 |
| First / last 3 s peak reported gyro magnitude | 0 / 0 °/s |
| Integrated body gyro Z | −87.207° |
| Tilt-corrected gyro yaw integral | −87.943° |
| Tilt correction to body-Z estimate | −0.736° |
| Euler yaw first-to-last / endpoint medians | −57.810° / −57.959° |
| Quaternion-derived vs Euler yaw, maximum / median difference | 0.169° / 0.029° |
| Quaternion/Euler roll and pitch, maximum differences | 0.029° / 0.029° |
| Quaternion norm | 0.9983123–0.9983125, source unchanged |
| Roll range / pitch range | −7.24…+8.73° / −8.42…+1.94° |
| Magnetic norm, first / last 3 s, vendor-scaled units | 43.00 / 132.95 (3.09×) |

The offline tilt correction uses the ZYX relation
`yaw_rate = (gyro_y*sin(roll) + gyro_z*cos(roll)) / cos(pitch)`.
Attitude is interpolated onto raw packet host receipt times; the maximum
bracketing interval was 41.51 ms. It does not invent device timestamps or
certify timing accuracy. Near-gimbal-lock inputs are rejected, not integrated
through. Quaternion angles use a scale-invariant formula without modifying
the stored non-unit quaternion. All 1,122 quaternion/Euler pairs shared a host
chunk receipt time; that is not proof of simultaneous sensor acquisition.

Decision: **clockwise gyro sign/response supported; fused heading qualification
blocked by an approximately 30° internal discrepancy**. Brief handling tilt
was visible despite the intended flat motion, but accounting for it changed
the integral by less than 1°. Thus tilt alone does not explain the gap.
Quaternion and Euler agree closely, which argues against a simple quaternion
layout or radians/degree decoding error as its cause. Their agreement is not
an independent heading-accuracy reference: both can share a fusion error.

The main turn occurred around receipt seconds 17–22. Heading disagreement was
already developing then. Magnetic magnitude rose sharply around seconds
31–32, after the main turn, and heading subsequently settled near +0.6°
(baseline about +58.6°). Do **not** attribute the whole discrepancy solely to
that late magnetic change. Environmental interference, unverified magnetic
calibration and the module's active fusion mode remain hypotheses, not a
proven hardware defect. **Operator follow-up:** the module slid, the cable
pulled on it, and a phone was used to hold it still. This confounds magnetic
conditions and the intended fixed-centre motion. The phone's placement timing
was not recorded; it is a plausible field-change source, not proof that it
explains the entire 30° gap. Reclassify this as an environment-confounded
heading test, not a demonstrated module accuracy defect.
The vendor describes magnetic heading in its 9-axis
fusion, but this unit's active algorithm has not been queried.

The bench report now retains tilt-corrected integration, quaternion/Euler
consistency and magnetic endpoint norms. Thirteen unit tests cover the decoder
and these diagnostics, including scaled/negative quaternions, yaw wrap,
interpolation without extrapolation, duplicate host times, gimbal lock and a
synthetic case where fused outputs agree but disagree with the gyro.

### Next physical batch — environment isolation, no sensor-setting changes

1. Obtain operator readiness and placement details. Use a clear non-magnetic
   surface away from powered electronics, speakers and magnets where cable
   slack permits. Do not use a phone or metal weight as a restraint; use tape
   or non-metallic support if needed. Mark a centre point and approximate
   start/end directions.
2. Keep the centre fixed; rotate in place rather than slide toward another
   field source. Capture a stationary baseline, cue one slow clockwise turn,
   then leave the module still. Record any lift, slide or nearby object change.
3. Compare gyro sign/integral, corrected yaw, fused yaw, quaternion agreement
   and the magnetic norm throughout the motion, not just endpoint means.
   A repeat with stable magnetic magnitude can distinguish environmental
   change from a persistent fusion/scale discrepancy; magnitude stability
   alone does not prove absence of hard/soft-iron distortion.
4. If the discrepancy persists, identify exact model/firmware and active
   algorithm before considering calibration or a deliberately approved
   algorithm comparison. Do not change settings and location in one batch.

Heading stays out of estimator/navigation use pending those results. Roll/pitch
and gyro qualification can continue independently; their final robot mounting
transform, six-face checks and freshness gates remain open. Serial capture
closed normally; no motor or actuator path was enabled.

## No-phone single-turn repeat — 2026-09-28

Read-only capture at the same verified COM3 / 115200 configuration. The user
confirmed the requested single clockwise turn of about 90°, fixed location,
no phone nearby, followed by leaving the module in its new orientation. No
sliding/lifting/cable tug was reported in the confirmation. Baseline collection
preceded the movement cue. No sensor settings or calibration were changed.

Local capture/report: `2026-09-28-com3-yaw-no-phone-06.jsonl` and
`2026-09-28-com3-yaw-no-phone-06-report.json` in the ignored captures directory.
Capture SHA-256:
`4d9d959fed89121f31e45771b019b5d8da8a70033c7347c0587b2e68f12e7705`.
Tree remains HEAD `49c5c80a4bf07ddafb10bc27e1356614dc2a708f` plus preserved
uncommitted hardware work and bench diagnostics.

| Measurement | Result |
|---|---|
| Duration / bytes / valid packets | 45.002 s / 91,987 / 4,487 |
| Raw / quaternion / Euler / barometer counts | 1,122 / 1,122 / 1,122 / 1,121 |
| Per-channel observed rate | 24.910–24.932 Hz |
| Checksum / length / non-finite failures | 0 / 0 / 0 |
| Trailing partial frame | Four bytes at capture end; not published |
| Integrated body gyro Z / tilt-corrected yaw | −84.516° / −84.655° |
| Tilt correction | −0.139° |
| Euler yaw first-to-last / endpoint medians | −63.328° / −63.906° |
| Same-span corrected gyro vs Euler difference | 21.327° |
| Quaternion/Euler maximum yaw disagreement | 0.171° |
| Quaternion/Euler maximum roll / pitch disagreement | 0.022° / 0.024° |
| Magnetic norm first / last 3 s, vendor-scaled units | 44.104 / 44.827 (1.016×) |
| Roll range / pitch range | −3.26…+6.62° / −7.05…−0.15° |
| First / last 3 s peak reported gyro magnitude | 3.731 / 2.532 °/s |
| Mean gyro Z, first 10 s / last 10 s | +0.322 / +0.003 °/s |

Decision: **large magnetic jump removed; fused-yaw discrepancy persists**.
The previous phone/sliding confound cannot account for the whole problem.
This repeat has a substantially more stable magnetic magnitude, but still
roughly 21° disagreement between the module's rate and fused-angle outputs.
Tilt and quaternion layout/units are not credible sole explanations from
these checks. Clockwise sign and gyro response are supported again, not a
precision gyro calibration. Small nonzero rates occur during the intended
holds; neither zero bias nor perfect stillness is assumed or corrected.

The main turn was around receipt seconds 17–22. Heading then relaxed from
roughly −9° toward −4° while gyro Z became small. This is consistent with
fusion correction, but does not identify the algorithm or prove a particular
calibration defect. A stable field-vector **magnitude** does not certify its
direction or eliminate fixed magnetic distortion. Host timing, approximate
manual angle, device filtering and unknown active firmware/fusion settings
also remain limitations. Heading must not be promoted to navigation input.

Next investigation: establish the exact model/firmware and active fusion mode,
then review the manufacturer's magnetic calibration procedure and whether the
current mode/settings can be read back. Any firmware query, calibration or
algorithm comparison sends device commands and needs deliberate approval;
the present capture tool remains strictly read-only. Do not blindly switch
to a presumed default without recording the original setting or a supported
restore method. Compare one approved change at a time on the same controlled
turn, retaining gyro, magnetic vector and fused attitude together. Six-face
acceleration and roll/pitch checks remain independent open qualification gates.

## Manufacturer code review — 2026-09-28

Inspected the current-family source bundle linked by Yahboom's
[download index](https://github.com/YahboomTechnology/IMU-Sensor/blob/61eda112c249cab6947d1ac1313a26749aa9f593/Annex_Download_Link.txt):
[IMU-Source-code.zip](https://drive.google.com/file/d/1qhBR3H0bRimxAIwDZuIvvj9cvyXXrHRC/view).
The real ZIP was downloaded to a separate temporary reference file; the earlier
`vendor-code.zip` was only a Drive warning HTML page. No installer, setup file,
vendor script, firmware or calibration program was executed.

Archive SHA-256:
`dee09f4e180412c733a9b2540d0e0af46681d0b72ab981b4a12e8608388bbc84`.
Nested `Driver library/YbImuLib.zip` SHA-256:
`1feba031fdd0b73f6c0212bbc40ed044cfa95ece7a1925db645dc19c68d713d5`.
Serial library version in the source: 1.0.0. This is a **host library version**,
not the attached module's firmware version.

Reviewed the serial and I2C libraries, Pi UART example, Pico UART example,
Arduino/STM32 parser conversions, ROS1/ROS2 publishers and calibration scripts.
No module-internal fusion implementation was found in these IMU examples.
The car's `imu_orientation.c` is a host-side gyro/encoder heading estimator,
not the firmware producing our captured USB Euler/quaternion frames.

### What the code establishes

- `YbImuSerialLib.py:114–145` and the Arduino/STM32 decoders use the same
  signed gyro scale `(2000/32767)*pi/180`, Euler float ordering and quaternion
  `w,x,y,z` ordering as our bench. No missing host-side yaw scale correction
  was found. Sensor fusion is not performed by this serial decoder.
- The host code explicitly labels `800/32767` magnetic outputs as microtesla.
  Our captures keep the conservative `mag_vendor_scaled` label until exact
  hardware/calibration qualification; the review now provides a primary-source
  unit declaration, not an absolute calibration certificate.
- `set_algo_type` accepts 6 or 9 and sends command `0x61`; magnetic calibration
  uses `0x71`. Firmware version is requested with `0x80` for function `0x01`.
  The supplied Python APIs do **not** expose an active-algorithm getter. Do
  not claim the current mode is known or assume a guessed request supports
  readback. A firmware query would still be an explicit device write, though
  distinct from changing settings.
- Magnetic calibration waits for module status without a timeout. The example
  asks the operator to rotate through all axes. A production helper must use
  bounded waits, preserve command/reply evidence and distinguish incomplete,
  failed and completed calibration. Never run it as unattended startup work.
- The reset command clears calibration/user data according to the library;
  it is not a harmless way to identify the device or fix this discrepancy.

### Integration defects to avoid copying

In the supplied ROS2 `ybimu_driver.py`, lines 74–76 copy acceleration in **g**
directly into the ROS IMU message, which requires **m/s²**. Lines 87–89 publish
magnetic values declared in **µT** without converting to **T**. They also negate
only magnetic Y, while gyro, acceleration and quaternion stay in the original
frame and share `imu_link`. That inconsistent frame transform needs a hardware
axis justification, not blind reuse. ROS1 has equivalent code. Message units:
[ROS IMU definition](https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/Imu.msg),
[ROS magnetic-field definition](https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/MagneticField.msg).

The ROS timer republishes cached values every 100 ms and labels them with
publication time, with no per-field age or validity test. The serial library's
getters similarly return caches indefinitely; the initial quaternion is all
zeros. Known-function payload lengths and non-finite floats are not strictly
validated in its Python parser. These are important future acquisition/ingress
issues, but **none of this vendor code was used in our live bench captures**.
They do not explain the captured gyro-versus-fused-yaw discrepancy.

### Additional offline quaternion result

On captures 05 and 06, the conventional Euler formula that assumes a unit
quaternion, applied directly to the reported non-unit quaternion, matches the
reported Euler yaw within `7.2e-6` degrees across 1,122 same-receipt pairs per
capture. The scale-invariant conversion differs by at most about 0.17°.
This strongly supports a unit-assuming conversion in the output path, but
does not identify its internal algorithm. The norm error is too small to
account for the 21–30° discrepancy. Euler/quaternion agreement must not be
counted as two independent heading references.

Decision: **keep our explicit-endian, strict, read-only decoder; do not install
the vendor library as the production acquisition layer**. The code review
supports the current decoding and reveals integration hazards, but does not
close heading accuracy. Next is exact device/firmware identification, followed
by a deliberately approved calibration or 6-axis/9-axis comparison with the
original mode/restore limitation made explicit. No sensor command or production
control change was made during this review.

## Firmware identification and calibration preparation — 2026-09-28

The user approved continuing identification and a controlled calibration/fusion
investigation. Checked the manufacturer's unchanged protocol workbook with
read-only spreadsheet inspection: serial `B7:H7` specifies the firmware
request, `B10:I10` the reply, `B22:H25` the magnetic calibration/status frames,
and `B42:H42` the mode setter. I2C `A73:F73` documents `ALGO_TYPE` as readable
and writable, but the serial table provides no equivalent mode-read command.
Do not invent a serial request to that register or assume I2C is wired to USB.

Sent exactly one firmware-only request `7E 23 07 80 01 00 29` on COM3 at
115200 baud. **Attached module firmware: 1.0.0**, confirmed by a checksummed
`0x01` reply containing version bytes `01 00 00`. No calibration, mode/rate
change or reset command was sent. The version does not uniquely identify the
board revision or current algorithm.

Local capture/report: `2026-09-28-com3-firmware-query-07.jsonl` and
`2026-09-28-com3-firmware-query-07-report.json` in the ignored captures directory.
Capture SHA-256:
`13f49df596f5996f7dcbec23bd3d138336212bbadf28c74d018fe0580ec3cba7`.
Duration 3.020 s, 6,159 received bytes, 301 valid frames, no checksum/length/
non-finite failures. The host receipt of the version reply followed completion
of the write by about 14.8 ms; this is not a sensor-latency measurement.
One trailing partial byte was retained, not published. Port closed normally.

Added separate Windows helpers: a firmware-only query and an opt-in
magnetometer-calibration start. Both have dry-run previews that never open a
port; neither exposes arbitrary commands, clear/reset operations or mode/rate
changes. The read-only capture script is unchanged. Analyzer tests check exact
single transmit evidence, version/status formats, stale replies, failed/wrong/
conflicting calibration status and rejection of mode/reset/clear commands.
Sixteen decoder/diagnostic unit tests pass; this is not physical calibration
qualification.

Chosen next physical lever: magnetometer calibration, keeping the active
fusion mode unchanged. The vendor source asks for slow rotations through all
axes. The matching status is `0x81`, function `0x71`, status `1` for success;
status `0` is failure, not "in progress". The host monitor is bounded to
60 seconds; expiry does not cancel the module operation, imply success or
authorize an automatic retry. Original calibration coefficients cannot be
exported/backed up by the documented USB protocol. No numerical yaw-rescaling
or estimator workaround was added.

**Preparation initially paused:** after being told calibration updates stored
corrections and requires multi-axis movement with cable slack, the user replied
"Not yet" to readiness. No calibration was sent at that point. The subsequent
"I am ready now" authorized the deliberately recorded operation below. A
module success status alone does not qualify heading.

## Approved magnetic calibration and repeat — 2026-09-28

Same project HEAD plus preserved dirty hardware campaign. Sent exactly one
magnetometer-start command `7E 23 07 71 01 5F 79`; no reset, clear, rate,
fusion-mode or gyro/accelerometer calibration command was sent. This operation
updates the module's stored magnetic corrections; the documented USB protocol
does not export the previous coefficients. The user confirmed rotating through
all three axes with the phone away, then placing the module flat and still.

Capture/report: `2026-09-28-com3-mag-calibration-08.jsonl` and adjacent
`2026-09-28-com3-mag-calibration-08-report.json`, in the ignored captures
directory. SHA-256:
`09d7d5a580370ce4e015600e3acb2e59154caaaf98a6e7d574adb6a7ffd1e0c4`.

- Capture: 60.000 s, 122,049 received bytes, 4,986 checksummed frames.
- One fresh `0x81` reply, function `0x71`, status `1` (success), at host
  receipt 10.061 s; transmit completed at 0.040571 s. No conflicting status.
- During the approximately ten-second calibration interval the module sent
  ASCII `euler: ...` lines instead of the normal binary sensor stream. The
  strict binary decoder discarded 19,838 bytes rather than publishing them
  as IMU samples. Normal binary output resumed after the success reply.
- No checksum, known-length or non-finite frame errors. Nine partial trailing
  bytes were retained, not published. Port closed normally.

The **60-second recording is not a 60-second calibration window**: success
was already reported after approximately ten seconds. The operator confirmed
multi-axis handling, but full orientation coverage within those first ten
seconds is not independently certified. The gap/large three-axis rotations
make whole-capture gyro/Euler integrals unsuitable for heading qualification;
do not interpret interpolation across that ten-second gap as an acquired
motion trajectory. No automatic retry or extra calibration was performed.

### Read-only hold after calibration (09)

Capture/report: `2026-09-28-com3-post-cal-still-09.jsonl` and adjacent report.
SHA-256:
`56dd01606ccb0cc692ed29872b92eddf08868ebe96e282207f9aaac5f1cb71c4`.
15.021 s, 30,669 bytes, 374 packets of each normal channel (1,496 total),
24.90 Hz, zero decoder failures and one trailing partial byte.

Mean acceleration norm was 9.793 m/s²; mean roll/pitch were +1.58°/+0.39°.
Yaw first-to-last changed +0.345°, while tilt-corrected gyro integrated +2.533°.
A handling/vibration burst reached 40.78°/s and acceleration 13.59 m/s².
This is an intended hold, **not** a clean stationary bias/noise qualification;
do not estimate or subtract a new gyro bias from the whole capture.

### Confirmed single clockwise turn after calibration (10)

Same 45-second read-only protocol as experiment 06: capture before the turn
cue, one slow clockwise turn and a final hold, with no return. The user
confirmed one approximately 90° turn, flat and centred, with the phone away.
Capture/report: `2026-09-28-com3-post-cal-yaw-10.jsonl` and adjacent report.
SHA-256:
`6b55a6d70ff252840f1882f9949b8ee038f95891eb70c75dd355fb26785503e3`.

| Measurement | Result |
|---|---|
| Duration / bytes / valid packets | 45.011 s / 92,005 / 4,488 |
| Counts / observed rate | 1,122 of each channel / 24.927 Hz |
| Checksum / length / non-finite failures | 0 / 0 / 0 |
| Trailing partial frame | One byte; not published |
| Integrated body gyro Z / tilt-corrected yaw | −84.331° / −84.476° |
| Euler yaw first-to-last / endpoint medians | −92.914° / −93.322° |
| Same-span gyro-versus-Euler difference | 8.382° (previously 21.327° in 06) |
| Magnetic norm first / last 3 s, vendor-scaled units | 47.783 / 48.496 (1.015×) |
| Roll range / pitch range | −5.86…+4.97° / −3.90…+0.63° |
| First / last 3 s peak reported gyro magnitude | 5.627 / 6.513 °/s |
| Quaternion/Euler maximum roll / pitch / yaw difference | 0.546° / 0.888° / 0.249° |

Decision: **calibration acknowledged; one post-calibration turn is encouraging,
not a heading-accuracy pass**. Fused heading is now much closer to the manual
90° reference and the same-span internal discrepancy decreased by about 61%.
This before/after association supports calibration as a useful lever, but one
approximate manual turn does not prove causality or absolute accuracy. The
remaining 8.4° disagreement cannot be assigned solely to gyro scale, fusion,
magnetic distortion or host timing from this experiment.

The main rotation occurred around receipt seconds 15–23. Gyro activity remains
in intended holds and roll/pitch change despite the flat-placement instruction.
Quaternion/Euler share fusion and are not independent truth; host chunk
co-receipt is not simultaneous acquisition (the larger roll/pitch pair errors
also caution against that assumption). Stable field magnitude alone does not
qualify heading or rule out directional distortion. Sensor-to-body mapping,
six-face acceleration checks, repeat turns with a measured reference and tests
near robot electronics remain open. Keep the actuator bridge unchanged and
do not feed this heading into navigation or safety yet.

### Intended settling check (11)

Requested an untouched 20-second hold after the confirmed turn. Capture/report:
`2026-09-28-com3-post-cal-settled-11.jsonl` and adjacent report. SHA-256:
`72f1977e63aba5aed3a9dc4f931b454fa9c864b15630065b07e4494f45aee1c8`.
20.032 s, 40,919 bytes, 499 packets of each normal channel (1,996 total),
24.91 Hz, zero decoder failures and one trailing partial byte.

The recording is **not stationary**: reported gyro magnitude peaks at
418.43°/s; roll ranges −16.70…+38.23° and pitch −20.74…+6.11°. Acceleration
norm ranges 4.96…12.50 m/s². Operator confirmation of movement/cable handling
during this separate check is pending; do not assume either a sensor fault or
physical handling as established. Do not use its mean rate, yaw change or
barometer scatter as a stationary-bias/drift qualification. A fresh still
capture needs readiness and settled placement before starting.

Next batch: resolve the hold's operator context, obtain a truly stationary
baseline, then repeat clockwise and counter-clockwise measured-reference
turns without changing module settings. Test gravity on six labelled faces
and establish the mounting transform independently before observe-only Pi
sensor integration. No extra calibration, mode change or estimator injection
is authorized by a failed hold. The focused decoder CTest remains green
(16 unit tests); hardware accuracy gates remain open.

## Qualification and delivery gates

- [x] Identify port; verify framing, lengths, signed scales and floats.
- [x] Add read-only capture/replay and decoder CTest: fragmentation, checksum,
  bad length, signed extrema, embedded headers, unknown/non-finite packets,
  incomplete-frame rejection.
- [x] Record live data without module writes. User confirms direct USB.
- [ ] Confirm label/model/revision and axis markings; any firmware query is
  a separate deliberate action. Firmware 1.0.0 is now confirmed; exact board
  and mounting/axis markings remain open.
- [ ] Stationary warm-up capture: bias/noise, acceleration norm, orientation
  drift and quaternion/Euler agreement. First user-confirmed 20 s stationary
  capture is recorded above; warm-up, level/alignment and six-face validation
  remain open.
- [ ] Six faces: ±X/±Y/±Z gravity, scale, offsets and sign checks.
- [ ] Known positive rotations: gyro sign, angular units, quaternion direction,
  Euler convention and sensor-to-body mounting rotation.
- [ ] Magnetic heading away from interference, then near the safely powered
  robot's electronics/servos. Do not assume yaw is trustworthy near motors.
- [x] One deliberate magnetometer calibration: approval, exact command,
  fresh success reply and read-only remesure recorded (08–10). Old numerical
  coefficients are not available over the documented USB protocol. No rate or
  fusion-mode change; physical heading qualification remains open. Writes
  exist only in the separate opt-in helpers, never the read-only capture tool.
- [x] Linux/Pi acquisition implementation and host tests: per-channel age,
  bounded queues, exclusive ownership and explicit reconnect epoch reset.
- [ ] Native Pi/USB qualification: stable identity, modem-line behavior,
  sustained acquisition and physical unplug/reconnect/contention. Never publish
  partial old epochs; host simulated-tty tests alone do not close this gate.
- [x] Versioned independent observe-only sensor transport: stream/epoch,
  sequence, conservative host-receipt ages, validity and explicit unqualified
  frame/provenance; host fault/replay tests. No simultaneous-acquisition claim.
- [ ] Physically qualify clock rates, acquisition latency, network behavior
  and provisioning/deployment; authenticated observation is not control qualification.
- [ ] Recorded-data tests: stale/gapped/reordered/corrupt packets, clock jumps,
  invalid quaternion and wrong mounting axes. Establish specific-force and
  frame conventions before estimator/safety consumers.
- [x] Observe-only server-host ingress process and visualiser panel; host-tested,
  no synthetic live-hardware fallback; simulator regression inputs unchanged.
- [ ] GUI inspection, physical observation qualification, then separately
  designed estimator consumers after mounting/accuracy/safety checks.

## Reproduce the bench

From a **local Windows checkout**, in PowerShell; close other serial tools:

```powershell
New-Item -ItemType Directory -Force hexapod-pi-bridge/captures
./hexapod-pi-bridge/tools/capture_imu_windows.ps1 -Port COM3 -Baud 115200 -Seconds 10 -OutputPath hexapod-pi-bridge/captures/NEW-CAPTURE.jsonl
```

Use the actual verified port. Existing captures cannot be overwritten. DTR/RTS
remain disabled. A WSL UNC script may require a trusted/local or signed copy;
do not lower execution policy. This bench ran a local copy of our helper under
the unchanged RemoteSigned policy. No module commands were transmitted.

From repo root in Linux/WSL:

```bash
python3 hexapod-pi-bridge/tools/yahboom_imu.py hexapod-pi-bridge/captures/NEW-CAPTURE.jsonl --report hexapod-pi-bridge/captures/NEW-REPORT.json
cmake -S hexapod-pi-bridge -B hexapod-pi-bridge/build -DCMAKE_BUILD_TYPE=Release
ctest --test-dir hexapod-pi-bridge/build -R yahboom_imu_decoder --output-on-failure
```

Python uses only its standard library. No vendor executable/library was
installed or executed. This command is the bench decoder, not the separate
continuous Pi reader described above, and does not change the actuator bridge
protocol.
