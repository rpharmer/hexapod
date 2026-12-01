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
| Firmware request `0x80` | Parameter `0x01`, then `0x00`; 7-byte request; 8-byte `0x01` version reply | Existing Windows query helper; firmware 1.0.0 confirmed in 07; native shared C++ query/audit host-tested 2026-10-22, no new physical query | `A6:P11` |
| IMU calibration `0x70` | `1` starts gyro/accelerometer calibration; `0` clears it; fixed marker `0x5F`; 7-byte command; matching `0x81` status | Native C++ start-only write-free procedure preview and offline status oracle tested 2026-10-22; no native live writer/physical qualification; clear unexposed | `A14:P19` |
| Magnetic calibration `0x71` | `1` starts; `0` clears; marker `0x5F`; 7-byte command; matching `0x81` status | Start-only opt-in helper; success recorded in 08; clear intentionally unexposed; heading still unqualified | `A21:P26` |
| Temperature calibration `0x73` | Reference temperature ×100, low byte first, then marker `0x5F`; matching `0x81` status | Not implemented; length and signedness discrepancies must be resolved before use | `A29:P34` |
| Report rate `0x60` | Integer Hz in 10–100, marker `0x5F`; 7-byte command; **no return value**; default 25 Hz | Encoding/preview/replay and explicit C++ bench setter host-tested; per-channel before/transition/after raw evidence and offline audit; physical setting/persistence still untested (2026-10-22); existing recordings remain approximately 25 Hz | `A37:P39`, `P50` |
| Fusion algorithm `0x61` | `6` or `9`, marker `0x5F`; 7-byte command; **only 9/10-axis modules can switch**; no return value | Explicit C++ setter/audit host-tested 2026-10-22 with module-family and heading-impact assertions; physical mode unchanged/unknown; no documented serial getter | `A41:P43` |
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

## Mounted sensor setup — operator report, 2026-10-10

Robot is supported, with external cables and mechanical tether removed.
IMU is mounted parallel to the Pi 5. The operator reports its +X arrow
points front-to-rear, +Y arrow left-to-right, and Z is a circled dot. Against
the canonical server body frame (+X forward, +Y left, +Z up), the candidate
rotation is below. The operator subsequently confirmed the marked face is
upward, consistent with sensor +Z upward:

```text
R_body_from_sensor = diag(-1, -1, +1)
vector_body = (-vector_sensor.x, -vector_sensor.y, +vector_sensor.z)
quaternion WXYZ = (0, 0, 0, 1)
```

This is a proper 180-degree Z rotation (determinant +1), not the reflected
simulation bridge conversion. It applies to sensor-frame vectors, not a
blind sign change of vendor Euler angles or a world-frame quaternion.
The circled dot convention indicates outward from the marked face. Physical
face direction is now operator-confirmed; verify decoded axes with
stationary/controlled motion evidence before claiming the mapping qualified.
No runtime mounting
setting or estimator authority was changed. Mount offsets remain unmeasured.

MTF-02P points straight down, with central view unobstructed but possible
peripheral obstruction. The operator describes wires leaving to the robot's
left, the two-lens unit toward the front and the one-lens unit toward the
rear. The module is mounted roughly level with the top of the hexapod.
This records physical orientation, not a verified decoded optical-flow
axis/sign mapping; do not derive a software yaw transform from connector
position alone. The operator subsequently measured approximately **130 mm
optical-window-to-ground distance**, and clarified that **35 mm is
foot-to-floor clearance**, not chassis/body height. If the whole robot is
lowered vertically by 35 mm with its joint pose and attitude unchanged,
estimated optical-window height becomes **95 mm**. This is conditional
geometry, not a measured loaded standing height or a sensor-to-body offset.
This is a measured-pose reference, not a verified all-joint-zero stance:
the preceding centring attempt stopped at its sixth joint. The
[manufacturer manual](https://micoair.cn/zh/docs/sensors/sensors/mtf-02-02p-sensors)
lists range FOV 2 degrees, optical-flow FOV 42 degrees, minimum flow distance
80 mm and illumination greater than 60 lux. Therefore a valid central range
does not prove the broader flow view clear. The conditional 95 mm standing
estimate leaves only **15 mm above the listed minimum flow distance**;
loaded sag, tilt and pose changes still need actual clearance/quality checks.
No minimum-distance guarantee or instruction to lower the robot is implied.
For an ideal planar floor and
vertical optical axis, nominal flow footprint width is
`2 * sensor_height * tan(21 degrees)` (about 100 mm at the reported 130 mm height);
range footprint width is `2 * sensor_height * tan(1 degree)` (about 5 mm at
that height). These are geometric estimates, not surveyed visibility.
Use optical-window height, not chassis height, and inspect legs/support
through the intended pose envelope. Do not assume the support underneath
the robot is a floor measurement or authoritative zero velocity.

Next is non-actuating acquisition: compare range with the approximate 130 mm
measured-pose reference and measure both body-frame
sensor offsets, establish decoded flow heading/signs, and verify stationary IMU
specific force/gyro, range plausibility and flow validity/quality/freshness.
Controlled axis/sign checks and powered magnetic-interference checks are
separate later steps. Existing mounting/timing/uncertainty gates remain open.

## Mounted stationary capture — observe-only findings, 2026-10-10

User requested a stationary capture with the robot supported and untethered.
Captured IMU USB and MTF GPIO14/15 UART concurrently for 30 s. Both existing
receive-only readers exited 0; no servo, relay, module-setting, flash or
reset commands. Both drive services stayed inactive. Runtime `uart0-pi5`
overlay was temporarily added and removed; no boot configuration changes.
GPIO14/15 returned to inputs and no overlays remained loaded. Raw data stays
`sensor_unmapped`, `qualified_for_control=false`.

The first launch wrapper exited prematurely and removed the UART before MTF
opened it: MTF correctly refused preflight, with empty output. That incomplete
attempt (including its separate IMU stream) is retained as attempt 01, not
scored as a healthy paired capture. Corrected launch owns/waits both finite
reader processes and removes the overlay after their exit. Attempt 02 is the
successful paired acquisition below; operator was told when capture ended.

| Signal | Observation |
| --- | --- |
| IMU raw/quaternion/Euler/barometer | 748 frames each, about 24.93 Hz |
| IMU integrity | 2,992 valid frames, no recorded checksum/length/non-finite errors; no record gaps or reported output drops |
| IMU acceleration mean, sensor XYZ | +0.0945 / -0.5883 / +9.7628 m/s²; norm mean 9.7810 m/s² |
| IMU gyro mean, sensor XYZ | +0.682 / 0 / +0.683 degrees/s |
| IMU gyro noise stddev X / Z | 0.0272 / 0.0301 degrees/s |
| Sensor-frame fused roll / pitch mean | -3.279 / -1.409 degrees; support level not independently surveyed |
| IMU raw Z integrated / fused yaw first-to-last | +20.47 / -1.43 degrees over roughly 30 s |
| MTF range / flow | 1,442 frames each, about 48.06 Hz |
| MTF integrity | No recorded CRC/parser errors or sample/record gaps; max per-kind host receipt gap 21.94 ms |
| Range | 107..109 mm, median 108 mm; range quality raw 255 |
| Flow quality | Raw 10..15, median 12; not a calibrated confidence percentage |
| Raw flow X/Y | Both zero in all 1,442 flow frames; MSP path does not derive velocity |

Decision: retain acquisition evidence, **not sensor/control qualification**.
Three unresolved findings:

1. Range is about **22 mm below** the rough 130 mm optical-window measurement.
   Confirm pose, measurement datum and whether the central beam intercepts
   support rather than floor. Do not fit a range offset from this one capture.
2. If the robot truly remained stationary, gyro X/Z show an apparent steady
   offset around 0.68 degrees/s. Verify warm-up and reproduce before proposing
   a bias correction or stored calibration. Fused attitude is not independent
   ground truth; no heading or gyro accuracy gate is closed by its stability.
3. Flow quality is lower than the earlier off-robot 65..68 observation. Floor
   texture, lighting, clearance and possible peripheral obstruction are open
   checks. Zero motion alone does not establish accurate velocity, correct
   signs or an unobstructed view. No quality gate was invented or relaxed.

Raw files remain unchanged on Pi at
`/home/volly/pico/mounted-stationary-20261010-02/` and in the ignored local
`hexapod-pi-bridge/captures/mounted-stationary-20261010-02/` directory.
IMU SHA256 `8d6250fb332561ba415ca43d291e2ce68101c3feb6c95fb0d6fc9f613a0e765a`;
MTF SHA256 `23924a2db2bf237c4d51deadca1841492335cbe8aed05ee8b14bd49a738fd7c4`.
Tracked [report](testing-baselines/hardware/mounted-stationary-report-2026-10-10-02.json)
and [capture manifest](testing-baselines/hardware/mounted-stationary-manifest-2026-10-10-02.json)
preserve parameters, tool hashes, statistics and cleanup evidence. Receipt
cadence is not sensor acquisition timing. No powered repeat or estimator
authority change was made.

### Confirmed stationary follow-up / raw-word audit — 2026-10-10

Operator: **“Robot is absolutely still. I don't think there is anything
under the ranger.”** This strengthens stationary-bias interpretation and
records the operator's view of clearance; it is not an independently
surveyed optical target. No further servo action or calibration was authorised.

One later receive-only paired capture (03) repeated the same 30 s settings,
about **495.6 s** after capture 02 began. Both readers exited 0, with no
recorded parser errors, no reported IMU output loss, 748 IMU frames per kind
and 1,445 MTF frames per range/flow kind. UART overlay was removed; GPIO14/15
returned to inputs and both drive services remained inactive.

Independent raw-payload unpacking confirms the gyro offset is **already in
the received signed words**, not added by body mounting or unit conversion:

| Sensor-frame quantity | Capture 02 | Capture 03 |
| --- | --- | --- |
| Mean gyro X raw count / degrees per second | 11.171 / +0.68185 | 11.086 / +0.67663 |
| Mean gyro Y raw count | 0 | 0 |
| Mean gyro Z raw count / degrees per second | 11.195 / +0.68332 | 11.142 / +0.68006 |
| Module temperature mean | 22.952°C | 22.889°C |
| Range median | 108 mm | 108 mm |
| Flow quality median / range | 12 / 10..15 | 12 / 9..15 |

Scale audit uses the previously reviewed **7e23 USB** vendor-library scale
`2000/32767 degrees/s per signed count`; all stored values match direct
payload conversion. Do not substitute the older 55-frame/register protocol
or guess a gyro range/readback command from that unrelated document.
Ten-second windows stay near 0.68 degrees/s on X/Z; warm-up alone has not
removed this offset in the observed interval. Sensor power-on time was not
recorded independently; no cold-start or temperature sweep was performed.
Y output is identically zero, which does not establish zero physical noise
or justify zero estimator covariance.

Offline holdout experiment: subtract capture-02 sensor-frame gyro means
`(+0.01190056, 0, +0.01192620) rad/s` from capture 03 only. Remaining mean is
**-0.00522 / 0 / -0.00326 degrees/s**, with X/Z noise stddev about
0.0251 / 0.0308 degrees/s. This supports an additive-bias candidate; it is
not a motion-scale/sign test, a long-term calibrated bias or a correction
of vendor-fused yaw. No raw capture, observer setting or stored module
calibration was changed. Any future correction must specify its frame,
provenance, expiry/temperature assumptions and uncertainty.

Range stayed 107..109 mm despite the later capture; therefore the roughly
22 mm mismatch is repeatable, not a one-frame outlier. Do not automatically
subtract/add 22 mm. Next inspect the actual optical datum/target and repeat
with a measured, well-lit textured target at a known distance, without
servo movement. Sensor gyro/accelerometer calibration is a **combined**
USB operation (`0x70`) in the reviewed workbook, not an approved gyro-only
write; its stationary/level procedure and restore limitations must be
reviewed before use. Do not calibrate away the supported pose's real tilt.

Raw files remain on Pi/local under `mounted-stationary-20261010-03/`.
IMU SHA256 `0d7d270398fdde77703b3d3435f643a93d0b358250956e281035351c9b219fd3`;
MTF SHA256 `a28a43b2a0a397776c68f83a294a7c8460cd57868ccdf6df5d8c2dce5ab3f45b`.
Tracked [report / holdout audit](testing-baselines/hardware/mounted-stationary-report-2026-10-10-03.json)
and [manifest](testing-baselines/hardware/mounted-stationary-manifest-2026-10-10-03.json)
retain the evidence. Decision: keep observe-only acquisition and offline
bias candidate; sensor authority, physical velocity and heading remain
unqualified. No powered retry or silent bias correction.

### Carpet / 130 mm reference confirmed — 2026-10-10

Operator subsequently confirmed the floor is **carpet** and the optical
window is **definitely 130 mm from the ground**. Retain 130 mm as the
operator-confirmed physical reference; do not replace it with the sensor's
repeatable 108 mm output. The observed difference is **-22 mm**, not yet
explained by obstruction, carpet, an optical datum or a calibration defect.

The [manufacturer MTF-02P manual](https://micoair.cn/zh/docs/sensors/sensors/mtf-02-02p-sensors)
lists 20 mm ranging accuracy over 0.02..2 m at 90% reflectivity. The observed
22 mm difference is slightly larger than that figure, but carpet is not the
specified reflectivity reference. This does not certify the reading in
specification, identify the cause, or justify a constant +22 mm correction.
The [manufacturer troubleshooting guide](https://micoair.cn/en/docs/software-tutorial/micoassistant-guide)
recommends a flat target for range, avoiding transparent, mirror-like,
strongly absorbing black and highly inclined surfaces; optical flow needs
clear texture, adequate light and an unobstructed lens. Carpet is not stated
to be categorically unsuitable. Do not attribute quality 12 to carpet alone.

Next proposed controlled check, without servo commands: place a flat matte,
light-coloured target with clear non-repeating dark texture beneath both
optics, large enough to cover the broader flow view; independently measure
window-to-target-top distance including target thickness/carpet compression.
Do not call that distance 130 mm merely because the original carpet was at
130 mm. Compare range/quality first while everything stays stationary.
Then a separately cued horizontal target displacement can test flow response
without moving the supported robot. More than one accurately measured
distance is required before choosing additive versus scale correction.
No new sensor capture, configuration or powered repeat in this update.

### White-paper stationary range comparison — 2026-10-11

Operator placed white paper on the carpet and confirmed the same support
and **130 mm optical-window-to-ground distance**. This is an operator
reference, not an independently surveyed distance or reflectivity standard.
One bounded 30 s receive-only GPIO UART capture used the unchanged MSP-v2
protocol and reader. No servo, relay, reset, calibration or device-setting
commands were sent. IMU and Servo2040 USB devices were not enumerated on
the Pi (root hubs only), so this capture is explicitly **MTF-only**; it
provides no new IMU or actuator-state evidence.

| Signal | Carpet (02 / 03, previous day) | White paper (01) |
| --- | --- | --- |
| Operator distance reference | 130 mm | 130 mm |
| Range min / median / max | 107 / 108 / 109 mm | 86 / 88 / 89 mm |
| Median difference from reference | -22 mm | -42 mm |
| Raw flow quality median | 12 | 27 (range 24..31) |
| Range / flow frames | 1,442 / 1,445 each | 1,434 each |

The paper capture retained a ranging discrepancy: the median dropped a
further 20 mm. **Subsequent operator clarification:** the ranger had been
accidentally removed and replaced, possibly changing orientation, with no
expected height change and only a few millimetres of displacement. The exact
timing and angular change were not measured. This is not a controlled
surface-only comparison and the change cannot be attributed to paper. It
also crosses days, leaving startup, lighting and support pose as possible
confounders. Higher raw flow quality is not a calibrated
confidence percentage, control-validity threshold, or successful velocity
test. Plain white paper is not a qualified textured target. 28/1,434 flow
frames have nonzero raw motion, only -1..+1 counts on either axis; no velocity
or physical motion is inferred from these unqualified units.

Transport/audit: approximately 47.80 Hz per message kind, maximum receipt
gap 21.94 ms, no decoder errors or sequence gaps, zero stderr bytes, all
sample CRCs valid. Independent little-endian payload unpacking agrees with
every saved range/flow value: an example range payload `57 00 00 00` is
87 mm before any host conversion. Range quality is 255 on every packet;
that does not prove absolute accuracy. The new discrepancy is present in
the device's transmitted values, not an added host subtraction or metre/mm
conversion. Sensor accuracy, optical target, protocol provenance/settings
and mounting remain open questions, not a declared hardware defect.

The [manufacturer manual](https://micoair.cn/zh/docs/sensors/sensors/mtf-02-02p-sensors)
lists 20 mm accuracy at 0.02..2 m and 90% reflectivity; ordinary white paper
is not a verified 90% reference. Do not apply +22 mm or +42 mm as a blanket
correction. The originally proposed carpet **A-B-A** is no longer a clean
comparison with the old capture after remounting. Establish a new baseline
with the mount fixed, document its downward direction and independently
measure optical-window-to-target height. Only then compare surfaces without
moving the mount/support. Use one flat matte target at several measured
distances, with an unobstructed optical path, to separate a fixed offset,
scale error, surface effect and near-field problem. Do not raise/lower the
robot or command motors automatically. Range/flow control remains disabled.

Raw capture and manifest preserved on Pi and ignored local capture directory
`white-paper-stationary-20261011-01/`; SHA256
`9cd52ef413d493e5f90dfa4d797ffc3f2338b8dd69c1bd0d1807e6a48c60ba9b`.
Tracked [report / raw-wire audit](testing-baselines/hardware/white-paper-stationary-report-2026-10-11-01.json)
and [manifest](testing-baselines/hardware/white-paper-stationary-manifest-2026-10-11-01.json).
UART overlay removal succeeded, GPIO14/15 returned to inputs, and diagnostics
and drive services remained inactive. No actuator state was read from the
absent Pico and no powered-readiness conclusion follows from this capture.

### Ranger remount / wooden target clarification — 2026-10-11

Operator reports the robot is now resting on wood with a slight sheen and
proposes another stationary comparison. It is not established whether
"resting" means the same support arrangement or the robot's feet now bear
its weight, nor whether 130 mm still describes the optical-window-to-wood
distance. Do not carry forward the carpet reference or the old 35 mm
foot-clearance measurement without confirmation. No wooden-target capture
or motor command has been performed in this update.

Next capture needs the current window-to-wood distance and confirmation the
sensor is fixed, approximately perpendicular to a clear target, and the
robot will remain stationary. Slight sheen is recorded, not assumed to
cause error: the [manufacturer guide](https://micoair.cn/en/docs/software-tutorial/micoassistant-guide)
advises a flat target and avoiding mirrors/glass, strongly absorbing black
surfaces and steep incidence. A matte target remains preferable for an
accuracy reference. Wood grain may provide texture for a later flow test,
but a stationary capture alone does not establish flow scale/sign/velocity.
New surface captures must retain their own geometry and mounting metadata.

### Fixed-mount wood baseline — 2026-10-11

Operator confirmed **same 130 mm distance, supported robot, sensor fixed
and pointing down**, with wood of slight sheen beneath it. This establishes
the new operator-reported geometry; it does not retrospectively validate the
pre-remount surface comparison. One 30 s receive-only MSP-v2 GPIO acquisition
completed with unchanged settings and no motor/relay/reset/calibration
commands. Pi USB still enumerated only root hubs, so no IMU or Pico capture.

- Range: **91 / 92 / 93 mm** min/median/max, versus operator reference
  130 mm; median difference **-38 mm**.
- 1,440 range and 1,440 flow frames; approximately 47.98 Hz per kind;
  maximum host receipt gap 22.04 ms. No decoder/CRC errors, missing record
  or sample sequences, or stderr output.
- Independent payload audit agrees with every saved sample. Example range
  payload `5c 00 00 00` is 92 mm; there is no host-side offset applied.
- Range-quality byte 255 throughout. Flow-quality min/median/max
  **14 / 16 / 19**, raw flow X/Y zero on all frames. Neither is an accuracy,
  physical-zero-velocity or sensor-authority qualification.

The device reports a repeatable short range on the current target; this is
not explained by a parser/unit-conversion mismatch. Paper was 88 mm and
older carpet was 108 mm, but remount timing/orientation was unmeasured, so do
not assign the differences to reflectivity alone or declare a fixed bias.
Wood sheen is recorded as a potential confounder, not a demonstrated cause.
No additive correction, estimator integration or control enable is justified.

Next informative experiment: keep this same target and sensor orientation,
and acquire at **additional independently measured distances**, preferably
including an approximately 50 mm separation change. Compare the measured
separation change with the sensor's range change to distinguish an offset
candidate from scale/nonlinearity/optical-path problems. Do not alter a
powered robot's pose automatically; any physical rearrangement belongs to
the operator. Afterwards, controlled same-height surface swaps can isolate
surface effects. No movement or subsequent experiment is authorised by
this successful read-only acquisition alone.

Pi/local raw directory `wood-stationary-20261011-01/`, capture SHA256
`54ff8596cf5fab1482914af630b9015070b4b4a3892f0fd42dca34d68538872c`.
Tracked [report / raw audit](testing-baselines/hardware/wood-stationary-report-2026-10-11-01.json)
and [manifest](testing-baselines/hardware/wood-stationary-manifest-2026-10-11-01.json).
UART overlay removal passed, GPIO14/15 returned to inputs, both services
inactive. Decision: retain diagnostic-only fixed-mount baseline; range and
flow remain unqualified for control.

### Wood distance-step check, +31 mm and restart — 2026-10-11

Operator reports Pi and Servo2040 restarted and the supported robot raised
by an additional **31 mm**. Assuming the preceding wood target and fixed
downward mount remain unchanged, the reference becomes **161 mm = 130 +
31 mm**. This is a derived operator reference, not a new independent
absolute-distance measurement. A restart occurred between the two heights;
the ranger's power-cycle/startup history is not independently verified, so
the height change was not the only potential experimental change.

| Wood observation | Original baseline | Raised +31 mm |
| --- | --- | --- |
| Reference window-to-target distance | 130 mm | 161 mm (derived) |
| Range min / median / max | 91 / 92 / 93 mm | 124 / 125 / 126 mm |
| Median difference from reference | -38 mm | -36 mm |
| Raw flow quality min / median / max | 14 / 16 / 19 | 14 / 16 / 19 |

The median range increased **33 mm** for the reported **31 mm** physical
separation change (+2 mm difference). This is encouraging approximately
one-for-one response over this interval. The similar -38/-36 mm discrepancies
support an additive-offset or optical-datum candidate rather than a gross
unit-conversion error; they do **not** establish an exact +37 mm correction,
prove scale accuracy, explain the old carpet reading or identify a hardware
defect. Two points, restart confounding and unquantified physical measurement
uncertainty are insufficient for calibration or flow-derived velocity.

Capture: one 30 s receive-only MSP-v2 GPIO acquisition, 1,435 range and
1,435 flow frames, about 47.83 Hz per kind, maximum host receipt gap
21.95 ms. No parser/CRC errors, missing sample/record sequences or stderr.
Independent raw payload conversion agrees throughout; `7d 00 00 00` is
125 mm. Range quality remains 255; raw flow X/Y remain zero. Neither
qualifies accuracy or physical velocity. No servo/relay/reset/calibration
or device-setting command was sent by this test. USB still enumerates root
hubs only: the restarted Pico and IMU are unavailable to this capture,
and their present actuator/measurement states were not queried.

Suggested next controlled check: return to the original measured wood
height **without another restart or remount**, and see whether range returns
to approximately 92 mm. Then use additional measured distances on the same
target to test offset versus scale/nonlinearity; document the actual ranging
window datum and view clearance. Any support adjustment remains an operator
action, not a servo command. Do not compensate range or enable control from
this two-point observation.

Pi/local raw directory `wood-raised31-stationary-20261011-01/`; capture SHA256
`4f45b700d42188ce69fd06a62aaf353b4a5f2de0ea46ab419fed6b786a3e8ca2`.
Tracked [report / raw audit](testing-baselines/hardware/wood-raised31-stationary-report-2026-10-11-01.json)
and [manifest](testing-baselines/hardware/wood-raised31-stationary-manifest-2026-10-11-01.json).
Temporary reader tooling was restaged after Pi reboot; reader/decoder hashes
match the previous capture. UART overlay removed successfully, GPIO14/15
returned to inputs, both bridge services inactive. Relevant decoder,
capture-analysis and receive-only-reader host tests passed (10 test cases
across three suites: 5/3/2). Decision: retain offset/datum hypothesis
and raw evidence; range/flow remain diagnostic-only.

### Wood return-to-height repeat — 2026-10-11

Operator returned the supported robot to its original height in response to
the requested no-restart/no-remount check. Reference returns to **130 mm**
on the preceding wooden target. No new restart or remount was reported;
Pi uptime (18 min versus 14 min before the raised capture) is consistent
with continued operation. This is not an independently surveyed mount or
absolute-distance reference. Current Pi boot ID recorded in the report.

| Observation | Reference height | Range median | Difference |
| --- | --- | --- | --- |
| Original wood baseline | 130 mm | 92 mm | -38 mm |
| Raised after Pi/Pico restart | 161 mm (130 + 31) | 125 mm | -36 mm |
| Returned to original height | 130 mm | **95 mm** | **-35 mm** |

The down-step is **-30 mm measured by the ranger** versus **-31 mm reported
physical change**, a +1 mm difference. Returned median is 3 mm above the
old baseline, not an exact return to 92 mm. Range remains 93..96 mm and
each 10 s window has median 95 mm, so this capture does not show that
3 mm difference disappearing as a brief startup transient.

Both step directions are approximately one-for-one (+33 mm / -30 mm for
reported +31 / -31 mm), while absolute readings remain roughly 35..38 mm
short. This strengthens an **approximate additive-offset / optical-datum
candidate**, but not an exact correction, full-range scale qualification,
hysteresis attribution, cause diagnosis or control approval. The original
baseline preceded the restart, and physical measurement uncertainty,
surface sheen, mount/beam clearance and datum remain open. Do not fit a
production calibration from only these two distinct heights.

One 30 s receive-only capture: 1,437 range and 1,437 flow frames, about
47.93 Hz per kind, maximum host receipt gap 21.99 ms; no invalid decoded
samples, CRC/length errors, record/sample sequence gaps or stderr. Decoder
discarded **19 unframed bytes** during acquisition; the first raw chunks
contain non-header bytes before valid MSP framing. These remain preserved
in the audit and must not be described as zero discarded/noise bytes.
All decoded sample CRCs and direct payload conversions pass. Example
`5e 00 00 00` equals 94 mm, with range quality 255 throughout. Flow quality
13 / 16 / 18 min/median/max and raw X/Y zero throughout do not qualify
physical zero velocity or flow scale/sign. USB still enumerates root hubs
only: no IMU/Pico sample or actuator-state evidence.

Next useful check is the same fixed mount and target at a **third distinct,
independently measured separation**, ideally a wider spacing than 31 mm,
and review the actual ranging-window datum and any saved device offset.
Do not write calibration/settings, infer an obstruction, or blame target
reflectivity from the current data. Range remains diagnostic-only; no
automatic range/flow-based estimator or motion authority was enabled.

Pi/local raw directory `wood-return-stationary-20261011-01/`; SHA256
`713bffddea278bda54bea596c97baa36a300bb54a2ce239ee4c85ed23839668d`.
Tracked [report / raw audit](testing-baselines/hardware/wood-return-stationary-report-2026-10-11-01.json)
and [manifest](testing-baselines/hardware/wood-return-stationary-manifest-2026-10-11-01.json).
No motor, relay, reset, calibration or sensor-setting command sent. UART
overlay removal succeeded, GPIO14/15 returned to inputs, both services
inactive. Raw capture copies match manifest hashes; no prior fixture changed.

### Third distinct wood height, 185 mm — 2026-10-11

Operator reports new optical-window height **185 mm** after raising the
supported robot. Preceding fixed downward mount and wood target carried
forward; no further restart/remount reported. Pi boot ID matches the return
capture (`48af5a33-7b10-4c4b-9af0-b8b838be5d5c`). Physical height is operator
measured, not independently surveyed; target sheen/reflectivity and absolute
datum uncertainty remain unquantified.

| Post-restart setup | Reference | Range median | Shortfall |
| --- | --- | --- | --- |
| Raised +31 mm | 161 mm (derived) | 125 mm | 36 mm |
| Returned original height | 130 mm | 95 mm | 35 mm |
| Third distinct height | **185 mm** | **150 mm** | **35 mm** |

From the latest 130 mm return baseline, **+55 mm physical change produced
+55 mm reported change**. From 161 mm, +24 mm reference produced +25 mm
reported change. Locally this supports approximately unit gain and a
**35..36 mm additive shortfall**, rather than a gross conversion/scale
error. The original pre-restart wood baseline (92 mm at 130 mm) remains
recorded separately; do not hide its 3 mm repeat difference. A +35 mm
offline candidate leaves -1/0/0 mm median residuals on these three setups,
but this is a diagnostic comparison, not applied calibration or independent
held-out verification. No raw samples, runtime setting or estimator changed.

One 30 s receive-only MSP-v2 capture: 1,432 range and 1,432 flow frames,
about 47.74 Hz per kind; range **149..151 mm**, median 150 mm in all three
10 s windows. Maximum host gap 22.04 ms; no decoder/CRC/length errors,
discarded noise bytes, missing sample/record sequences or stderr. Independent
payload audit agrees throughout (`95 00 00 00` is 149 mm). Range quality
255; flow quality 13/16/19 and raw X/Y zero remain unqualified indicators,
not proof of physical velocity or accuracy. Pi USB still enumerates root
hubs only; no IMU/Pico state was captured. UART removed, GPIO14/15 inputs,
both bridge services inactive; no motor/relay/calibration/settings command.

**Next batch:** investigate the actual ranging-window/measurement datum and
review vendor calibration/settings support (including whether a saved range
offset exists) using verified documentation before any device query/write.
Do not presume an offset setter or invent commands. Further height sweeps
alone are now lower value than explaining the repeatable shortfall. Any
eventual correction needs explicit provenance, raw-versus-corrected values,
uncertainty, applicable surfaces/ranges and independent validation; it must
not silently qualify range-dependent flow velocity or navigation. No device
configuration query/write or production correction authorised by this test.

Raw directory `wood-185-stationary-20261011-01/` on Pi and ignored local
capture storage; SHA256
`81f69e6b068451c305af25a93d49a6bb0f3c6fac9e76e4bae5ba674417bdba1a`.
Tracked [report / raw audit / local offset candidate](testing-baselines/hardware/wood-185-stationary-report-2026-10-11-01.json)
and [manifest](testing-baselines/hardware/wood-185-stationary-manifest-2026-10-11-01.json).
Decision: retain evidence of local additive shortfall; no calibration or
sensor control authority promoted.

### MTF-02 settings/identity read and AUTO negotiation — 2026-10-11

After operator approval to investigate the preceding shortfall, reviewed
the [official current user manual](https://micoair.cn/zh/docs/sensors/sensors/mtf-02-02p-sensors),
[MicoAssistant guide](https://micoair.cn/en/docs/software-tutorial/micoassistant-guide)
and public [official assistant bundle](https://micoair.cn/assistant/assets/index-BHmxjaQJ.js).
The `.com` assistant pointed to a missing asset; `.cn` supplied it. Bundle
SHA256 `4b64a152e45238330ef6da63832b04f72af661044c5ccc52a444d442295a43fb`.
Bundle was inspected as data, not executed. Its range-family read operation
uses a MicoLink `CMD` with exactly the two-byte little-endian command 1
(`GET_PARAMS_1`). It contains separate SET/reset paths, which were not used.

Added a separate fixed-allowlist query helper, not writes to the acquisition
reader. Software tests cover dry-run, no arbitrary hardware port, byte-exact
GET/heartbeat encoding, partial/corrupt/oversized receive frames, identity and
peer matching, optional/unknown fields, timeout, real PTY exchange and mixed
MSP/MicoLink replay. Existing MicoLink decoder also gained a regression using
an actual live packet; no conversion, servo, estimator or production setting
changed. Query helper defaults to dry-run. It requires inactive bridge
services and UART preflight, sends only heartbeat and one GET after a fresh
MTF-02-family identity, bounds acquisition and exclusively owns the tty.

One live 7 s query, with supported robot and no actuator interface opened:

| Read-back item | Value |
| --- | --- |
| Device / family | 15 / model 3 (`MTF-02`; P variant not distinguished by heartbeat) |
| Hardware revision byte / firmware | 10 / **1.1.0** |
| Configured output protocol | **AUTO (4)** |
| Range frequency code | 4 (**50 Hz**) |
| Flow direction / scale | NONE (0) / 100 × 0.01 = **1.0** |
| Orientation / interface / query mode | DOWN (9) / UART (0) / 0 |
| Sensor ID / MAV system / component | 0 / 1 / 88 |
| UART baud setting code | 0 (no enum invented; live transport 115200) |
| Unparsed parameter extension | `00000000` (meaning unknown) |

**No documented range-offset field exists in the reviewed getter, setter or
UI.** This rules out adjusting `flowScale` as a range fix, not all possible
internal factory calibration or undocumented firmware behavior. No SET,
reset, calibration or protocol-setting command was sent. The three host
heartbeats and one GET, complete response and raw chunk stream are retained.

**Important observed side effect:** AUTO negotiated MicoLink after the
heartbeat/read exchange despite no settings write. Before negotiation:
193 MSP range packets (96 before, 97 during query), 149..151 mm, median150.
After negotiation: 141 MicoLink range/flow packets (46 during query, 95 in
the trailing phase), **same 149..151 mm and median150**. Offline dual-format
replay corrected the original query report's MSP-only trailing statistics;
the original raw report is preserved unchanged, not recaptured. Parallel
decoder noise represents valid other-format bytes here, not transport damage.

A subsequent **30 s receive-only** capture at unchanged 185 mm window height
still emitted MicoLink: 1,431 checksum-valid range/flow packets, median150,
149..151 mm, with no MicoLink decoder errors. The MSP-selected reader had
zero decoded samples but preserved all raw chunks; offline replay with the
existing unchanged MicoLink decoder recovered those packets. Thus AUTO did
**not** revert to MSP during this check. Current host captures must explicitly
select MicoLink. Saved-setting persistence across restart is untested; do not
infer a persistent SET from the negotiated active format or silently reset
the unit to restore its old stream. No additional live query was necessary.

Interpretation: independent MSP and MicoLink payloads agree on the same
35 mm shortfall, so MSP signedness/scaling or a host-applied offset does not
explain it. Approximately unit local gain remains demonstrated at the three
post-restart heights; the absolute measurement datum and range bias remain
open. The manual specifies 20 mm accuracy below 2 m **at 90% reflectivity**;
the slightly sheeny wooden target is not a qualified reference target, so do
not assert a proven out-of-spec device from this bench comparison alone.
The module thickness is specified as 6.5 mm, which by itself cannot explain
35 mm. No optical reference-plane definition was found in the reviewed text.

**Next:** confirm the measured aperture is the ranger's transmit/receive
window rather than the separate flow lens/body datum; check the narrow
downward view for mount/leg intrusion or optical covering, then use a measured
flat diffuse reference target. A mount photo is useful before another large
height sweep. If the shortfall persists with the reference/datum verified,
seek vendor calibration guidance or evaluate an explicit **host-side** offset
with independent held-out heights/surfaces, uncertainty and raw/corrected
values. Do not guess a factory command or promote the existing +35 mm
offline candidate to range/velocity/navigation authority. Physical flow
orientation, scale, gyro compensation and timing qualification remain separate.

Raw Pi/local directory `mtf-settings-read-20261011-01/`; query SHA256
`08bf1faebacd9608ec420cfe8c003aa52857bd50cedd8c9fdc7a572162eb9279`.
Follow-up directory `wood-post-query-stationary-20261011-01/`; raw SHA256
`f1664d0aabceeb3b670896ea6474a898c045081e27e96ca5ffaac6dfd4199f12`.
Tracked [query + dual-format audit](testing-baselines/hardware/mtf-settings-read-report-2026-10-11-01.json),
[original query manifest](testing-baselines/hardware/mtf-settings-read-manifest-2026-10-11-01.json),
and [passive-check manifest](testing-baselines/hardware/wood-post-query-stationary-manifest-2026-10-11-01.json).
Tool hash in the capture manifest identifies the version actually run; later
software-only dual-format report improvements were not misrepresented as a
second device query. Raw hashes match the Pi copies. Temporary overlay removed,
GPIO14/15 restored to inputs, both bridge services inactive. Neither IMU nor
Pico state was acquired or qualified during this batch.
Decision: retain range as diagnostic-only; settings read complete, datum/bias
cause unresolved, no correction or sensor control authority promoted.

### Raised target/block held-out range check — 2026-10-11

Operator added a block approximately **73 mm high**, without requesting a
further robot lift. Carrying forward the previous 185 mm optical-window
height gives a **derived 112 mm** window-to-block distance. Unchanged robot
height, block position beneath the narrow ranger cone and its top material
have been asked for confirmation; these are not independently verified.
Block height is approximate, surface/reflectivity unknown, and measurement
uncertainty is unquantified. Do not treat 112 mm as a precision reference.

One 30 s **receive-only MicoLink** capture, using the stream negotiated during
the earlier AUTO query. No new heartbeat/GET/SET, reset, calibration, relay,
servo target, enable or actuator interface was used. This capture deliberately
did not open IMU/Pico interfaces or assert their current state.

| Quantity | Result |
| --- | --- |
| Derived physical distance | approximately 112 mm (185 − 73) |
| Raw range min / median / max | **63 / 64 / 66 mm** |
| Median in each 10 s window | **64 / 64 / 64 mm** |
| Prior +35 mm candidate's predicted raw reading | 77 mm |
| Raw shortfall versus derived reference | **48 mm** |
| Offline +35 mm candidate result / residual | 99 mm / **−13 mm** |
| Prior 185 mm reading → new reading | 150 → 64 mm (86 mm drop versus ~73 mm target raise) |
| Checksum-valid packets / cadence | 1,437 / ~47.77 Hz |
| Maximum host gap | 22.04 ms |
| Missing sample sequences / checksum errors / noise / stderr | zero |
| Flow quality min / median / max | 21 / 24 / 27 (unqualified) |

Independent raw-byte framing/checksum validation exactly matches every
decoded range value. The existing acquisition analyser validates stream,
record and sample ordering. No velocity candidate was emitted because the
reported distance is below the reader's conservative 80 mm scaling floor;
this is not proof of actual physical flow performance or actual clearance.

**Decision:** do not retune the prior +35 mm candidate to +48 mm, or declare
it validated as a universal correction. It misses this derived reference by
13 mm; that is not, by itself, a failure against a defined calibration gate
(none exists yet). Approximate geometry and changed target material remain
confounders. This result weakens a *single exact* fixed-bias interpretation,
not the checksum/decoder audit, and does not prove surface dependence,
near-range nonlinearity, obstruction or defective hardware. Confirm geometry
and target material before deciding on any further target comparison. No
further robot raising is needed or proposed. All raw/corrected values remain
diagnostic-only; nothing feeds control/navigation.

Raw Pi/local directory `block73-stationary-20261011-01/`, SHA256
`232f782597b18903418ad013f7683d2316c9a2fe67669b1a470d6f622e6f2c64`.
Tracked [report + independent wire audit](testing-baselines/hardware/block73-stationary-report-2026-10-11-01.json)
and [original manifest](testing-baselines/hardware/block73-stationary-manifest-2026-10-11-01.json).
Pi/local hashes agree; manifest preserved byte-for-byte, including nanosecond
timestamps. Temporary UART overlay removed, GPIO14/15 restored to inputs,
both bridge services remained inactive. Previous captures/fixtures unchanged.

**Operator clarification after capture:** the block top is covered with
**blue paper**, and window-to-target distance is directly measured at
**about 110 mm**. Use that approximate direct measurement for the current
comparison instead of the initial 185 − 73 = 112 mm derivation, which is
retained above for provenance. Raw data are unchanged: median64 means a
**46 mm shortfall**; the pre-existing offline +35 mm candidate gives 99 mm,
**11 mm below** the directly measured reference (predicted raw75, observed64).
Do not silently retune it to +46 mm. No uncertainty bound was supplied, and
this is not a defined calibration-gate failure or proof of a faulty module.

Visible blue colour does not establish the paper's reflectance at the
specified 940 nm wavelength. Surface and distance both changed relative to
the prior wooden-target tests, so neither surface bias nor near-range
nonlinearity is isolated. A practical next comparison is replacing only the
blue paper with flat matte white paper/card on the **same block**, preserving
approximately 110 mm clearance and robot support. This changes target surface
without raising/remounting the robot. Wait for the operator to change/confirm
the target before a new receive-only capture; no calibration or settings write
is needed. Range remains diagnostic-only.

### Blue paper without block, same-height surface comparison — 2026-10-11

Operator removed the block but left **blue paper** underneath, choosing a
same-height surface comparison before switching to white. The earlier
185 mm window-to-original-surface height is carried forward assuming no robot
or sensor move; no new direct height measurement was supplied in this step.
Robot remains supported; paper thickness and reference uncertainty are not
quantified. Pi boot ID is unchanged (`48af5a33-7b10-4c4b-9af0-b8b838be5d5c`).

One 30 s receive-only MicoLink capture: **1,436** checksum-valid range/flow
packets, **142..145 mm**, median **144 mm** in each 10 s window. Cadence
~47.76 Hz, maximum host gap 22.45 ms. Independent raw framing/checksum audit
agrees with every decoded range; no noise, checksum/length/ordering errors,
missing sample sequences, invalid samples or stderr. Flow quality 16/19/22;
the reader's sensor-frame velocity candidates remain unqualified diagnostics,
not a new body-velocity source. No heartbeat/settings/reset/calibration,
actuator target, relay or enable command was sent; no IMU/Pico interface opened.

| Target / setup | Reference distance | Range median | Shortfall |
| --- | --- | --- | --- |
| Wood, no block (prior capture) | ~185 mm | 150 mm | ~35 mm |
| Blue paper, no block | ~185 mm (carried forward) | **144 mm** | **~41 mm** |
| Blue paper on block (prior capture) | ~110 mm (operator measured) | 64 mm | ~46 mm |

At the same carried-forward height, blue paper reads **6 mm lower** than
the earlier wood captures. That is evidence of a modest target/session
difference, not proof that visible blue colour or infrared reflectivity
caused it: target placement, height uncertainty and elapsed-time drift have
not been excluded by an A/B/A repeat. With blue paper on both setups, a
roughly **75 mm** physical distance change produced **80 mm** reported change;
the discrepancy is only ~5 mm, rather than the earlier mixed-surface ~11 mm
offset-candidate residual. The baseline under-reading remains, while a large
scale error is not demonstrated by these approximate measurements.

The **unchanged offline +35 mm candidate** gives 179 mm here, ~6 mm short
of the carried-forward 185 mm reference; it gives 99 mm at measured ~110 mm,
~11 mm short. This quantifies residual error without retuning an offset or
claiming a calibration gate pass. No raw/production correction was applied.

**Next:** keep robot and target plane unchanged, replace blue paper with flat
matte white paper/card and confirm it is ready before another passive capture.
This permits the requested same-height comparison without lifting the robot
or restoring the block. A subsequent return to blue can check session drift
if the white-vs-blue difference is material. Keep sensor authority disabled;
do not attribute the entire 35..46 mm shortfall to target colour yet.

Raw Pi/local directory `blue-paper-no-block-stationary-20261011-01/`, SHA256
`1f3c27b01adaf8833e844c0963ecaccb884aa0d40766e8b28fe740f454d3e7b6`.
Tracked [report + independent wire audit](testing-baselines/hardware/blue-paper-no-block-stationary-report-2026-10-11-01.json)
and [original manifest](testing-baselines/hardware/blue-paper-no-block-stationary-manifest-2026-10-11-01.json).
Raw hashes match Pi/local copies; manifest is byte-exact. UART overlay
removed, GPIO14/15 inputs, both bridge services inactive. No prior fixture
or capture modified; floor-gait and physical flow qualification unchanged.

### White paper without block, blue-to-white comparison — 2026-10-11

Operator confirmed the white target was ready after the requested swap,
with robot/target plane unchanged. Carried-forward optical-window distance
remains **about 185 mm**, not independently re-surveyed. Pi boot ID unchanged;
no restart/remount or additional robot lift was reported. White paper is not
a certified 90%-reflectance reference and physical uncertainty remains open.

One 30 s passive MicoLink acquisition: **1,440** checksum-valid range/flow
packets at ~47.86 Hz; range **147..149 mm**, median **148 mm** in all three
10 s windows. Maximum host gap 22.04 ms, no parser/checksum/length/sequence
errors, discarded noise, partial trailing frame, invalid samples or stderr.
Independent byte-level audit agrees with every decoded range. Flow quality
15/18/20, with sensor-frame velocity candidates still unqualified; no new
body-velocity or ground-clearance authority. Existing six MTF CTest suites
pass. No heartbeat, query, SET, reset, calibration, relay, target or enable
command was sent; no Pico/IMU interface opened.

| Target at original plane | Carried-forward distance | Median | Shortfall |
| --- | --- | --- | --- |
| Wood, prior captures | ~185 mm | 150 mm | ~35 mm |
| Blue paper, preceding capture | ~185 mm | 144 mm | ~41 mm |
| White paper, current capture | ~185 mm | **148 mm** | **~37 mm** |

White is **4 mm above blue**, and 2 mm below the earlier wood medians. This
target/session difference is modest compared with the persistent 35..41 mm
under-reading. It does **not** prove a colour/reflectance mechanism (no A/B/A
repeat), or a factory calibration defect, but replacing blue with white does
not remove the main discrepancy. The pre-existing **+35 mm offline candidate**
gives **183 mm**, ~2 mm below reference, without being re-fit to this capture.
It remains unqualified: blue at the measured ~110 mm setup previously leaves
~11 mm residual with that candidate; uncertainty and physical operating
accuracy gates have not been established. No raw/runtime correction changed.

**Next focused check, if the operator wants to complete this comparison:**
white paper on the same ~73 mm block, with directly measured ~110 mm window
clearance and robot unmoved. This supplies the missing white/near-distance
cell alongside blue110/64, blue185/144 and white185/148, helping distinguish
surface/session effects from near-distance behavior without any further
robot lift. Wait for target placement/confirmation; do not capture it merely
because this test completed. Do not retune per-surface offsets, write unknown
factory commands, or silently use corrected range for flow/navigation.

Raw Pi/local directory `white-paper-no-block-stationary-20261011-01/`, SHA256
`766e5314c8b141759c7cfde1e04961892019c17fb2d4fd34846f14e7ce7c3201`.
Tracked [report + independent wire audit](testing-baselines/hardware/white-paper-no-block-stationary-report-2026-10-11-01.json)
and [original manifest](testing-baselines/hardware/white-paper-no-block-stationary-manifest-2026-10-11-01.json).
Pi/local hashes match; nanosecond timestamps preserved in byte-exact manifest.
Temporary overlay removed, GPIO14/15 inputs, both bridge services inactive.
Prior raw captures/fixtures preserved; no powered movement or control promotion.

### White paper on block — completed near/far surface comparison, 2026-10-11

Operator confirmed the final requested white-paper/block setup was ready.
Reference is the earlier directly measured **about 110 mm** clearance on the
same ~73 mm block; no new precise measurement was supplied. Robot/window
height and mounting carried forward unchanged, no further lift required.
Pi boot ID matches the preceding surface captures. Paper reflectance and
reference uncertainty remain unquantified; neither paper is a certified target.

One 30 s passive MicoLink capture: **1,437** valid range/flow packets,
**66..69 mm**, median **67 mm** in each 10 s window. Cadence ~47.80 Hz,
maximum host gap 22.04 ms. Independent raw-byte checksum and range audit
matches all samples; no decoder/checksum/length/noise/sequence errors,
trailing partial packet, invalid samples or stderr. Flow quality20/23/26,
no velocity candidates because reported range is below the conservative
80 mm scaling floor. That does not establish actual sensor clearance or
physical flow accuracy. No heartbeat/query/SET, calibration, reset, relay,
servo target/enable command or Pico/IMU interface was used. All six MTF CTest
suites pass; no new control authority or runtime correction.

Completed comparison (approximately measured reference distances):

| Paper | ~185 mm target distance | ~110 mm target distance |
| --- | --- | --- |
| Blue | **144 mm**, ~41 mm short | **64 mm**, ~46 mm short |
| White | **148 mm**, ~37 mm short | **67 mm**, ~43 mm short |

White reads **4 mm higher far / 3 mm higher near**. With each colour retained,
the approximate 75 mm physical distance change produces80 mm (blue) or81 mm
(white) reported change. Thus target/session differences are small relative
to the common under-reading. A dominant additive-bias *approximation* with
smaller distance/target effects fits these observations better than either
surface alone or an exact universal +35 mm correction. There is no proven
factory-calibration, reflectance or near-range mechanism: manual reference
uncertainty, elapsed-time/placement drift and lack of A/B/A remain limitations.
The apparent 80/75 or81/75 gain must not be treated as a calibrated scale.

The unchanged offline **+35 mm candidate** leaves residuals -6/-2/-11/-8 mm
(blue far / white far / blue near / white near); current white-near value
would become102 mm, ~8 mm below reference110. These are diagnostic residuals,
not a production calibration or formal gate pass/fail. Do not select a new
offset just to force every sample to agree; raw data and existing settings
remain unchanged, and corrected range has not enabled physical velocity.

**Decision / next batch:** the small surface/distance comparison is complete;
stop repeated paper swaps or requests to raise the robot. Investigate vendor
short-range calibration behavior using this evidence packet, or design an
explicit **shadow-only** host correction with raw/corrected fields, provenance,
range/surface applicability and uncertainty before independent validation.
Device writes or live estimator use require a separate deliberate decision.
Do not guess an undocumented calibration command, automatically alter the
AUTO protocol, or convert small within-capture noise into an accuracy claim.
The underlying physical cause remains open, not a host wire-conversion bug.

Raw Pi/local directory `white-paper-block73-stationary-20261011-01/`, SHA256
`5083094a29e6cee580eb6265c00da2ec68a82ccdd09edebb58510fd0641e9044`.
Tracked [report + independent wire audit](testing-baselines/hardware/white-paper-block73-stationary-report-2026-10-11-01.json),
[original manifest](testing-baselines/hardware/white-paper-block73-stationary-manifest-2026-10-11-01.json),
and [completed comparison summary](testing-baselines/hardware/mtf-range-surface-distance-summary-2026-10-11.json).
Pi/local hashes verified; manifest byte-exact with original nanosecond values.
UART overlay removed, GPIO14/15 inputs, both bridge services inactive. No
prior fixture/raw capture modified; powered movement and feedback remain off.

### MTF range calibration research and bounded shadow solution — 2026-10-11

**Outcome:** retain the architecture and raw acquisition. Implemented an
explicit **offline host compensation candidate**, not an undocumented sensor
write, firmware change or live estimator fix. The previously declared+35 mm
offset is retained with unit gain; no new per-surface constants or two-point
scale fit. The physical/factory cause is still unresolved. This supersedes
the earlier request for further paper swaps; that comparison is complete.

#### Primary-source findings

- The [MTF-02P product specifications](https://micoair.com/optical_range_sensor_mtf-02p/)
  and [MTF-02/02P manual](https://micoair.cn/zh/docs/sensors/sensors/mtf-02-02p-sensors)
  describe940 nm ToF,20 mm dead zone,2° emitting angle and20 mm nominal
  accuracy below2 m **at90% reflectance**. Our paper/wood targets are not
  certified90% reflectors, and manual reference uncertainty is unknown.
  Therefore a35..46 mm discrepancy is important evidence, but not a rigorous
  manufacturer-specification failure determination. Flow has a separate42°
  FOV and80 mm minimum working distance; do not confuse its footprint with
  the ranger beam. Module depth cannot explain the measured discrepancy.
- The [official MicoLink reference](https://micoair.com/docs/decoding-micolink-messages-from-mtf-01/)
  reports distance in **mm**,0 unavailable, and flow in **cm/s at1 m**.
  Independent checksummed raw-byte audits match our decoder. The same live
  exchange reported149..151 mm in both MSP and MicoLink at the185 mm
  reference. There is no evidence of a host unit conversion, payload-length
  or protocol-specific range error to fix. The correct MicoLink payload is
  **20 bytes**, already tested; it must not be changed to22.
- The [current assistant guide](https://micoair.cn/en/docs/software-tutorial/micoassistant-guide)
  documents parameter reads/saves and AUTO support in firmware1.1.0. This
  matches the actual unit's read-back1.1.0/AUTO. The read-back product model3
  identifies the MTF-02 family, not an independently verified02-versus02P
  hardware discriminator. The old
  [MTF-01 repository](https://github.com/micoair/MTF-01_USER_MANUAL) describes
  different hardware; it cannot identify the ranging chip in this module.
- Read-only review of the current
  [official assistant bundle](https://micoair.cn/assistant/assets/index-BHmxjaQJ.js)
  (SHA256`4b64a152e45238330ef6da63832b04f72af661044c5ccc52a444d442295a43fb`)
  found the same getter/setter fields as the earlier audit: protocol, baud,
  **flow** direction/scale, ID, range rate, orientation, interface, query mode
  and optional MAVLink IDs. **No range-offset calibration field/procedure
  was found** in the reviewed UI, settings parser or manuals. This is not
  proof that internal factory corrections do not exist. The bundle's
  automatic firmware-package selection is gated to its Wi-Fi telemetry
  radio; it does not establish a newer MTF firmware or a sensor-calibration
  update. Do not flash a generic package or infer that1.1.0 is the latest.
- No primary-source identification of the MTF-02P ToF IC was found. Vendor
  calibration APIs for other ToF chips cannot safely be translated into
  MicoAir UART commands. No factory write, SET/reset, firmware download/flash,
  extra live query, service restart or robot movement occurred in this batch.

#### Implemented software solution

`hexapod-pi-bridge/tools/mtf02p_range_calibration.py` provides strict versioned
profile loading, finite/duplicate-key checks, bounded offset application,
context/device checks and provenance-hash verification. The separate
`analyze_mtf02p_range_shadow.py` CLI accepts **existing regular capture files
only**, validates acquisition chronology, then emits a new diagnostic report.
Raw bytes, timestamps, wire payloads and raw velocity candidates are preserved.
The library also returns a separate per-record shadow field for future
diagnostic use; it is not connected to any live observer/control path.

The [experimental profile](testing-baselines/hardware/mtf-range-shadow-profile-2026-10-11.json)
applies+35 mm only within observed raw **63..151 mm**, approximately110..185 mm
physical references, on the specified mounting/session/version association.
It refuses extrapolation. Invalid-time, missing/implausible and non-range
samples are not corrected. Unknown status semantics remain explicitly
unqualified. Context labels are operator assertions, not sensor-unique
identity verification: sharing`/dev/ttyAMA0` does not bind a replacement unit.

The20 mm allowance in the profile is an **engineering allowance**, not a
measured standard deviation, confidence interval, guaranteed accuracy or
formal gate pass. A narrower allowance cannot be inferred from tiny noise
within stationary captures. Range is sensor-to-target beam distance, not
chassis height; mounting/tilt/lever-arm conversion remains separate.

Recorded replay with **one unchanged offset**:

| Surface / session | Approx. reference mm | Raw median mm | Shadow median mm | Median residual mm |
| --- | ---: | ---: | ---: | ---: |
| Wood, raised31 |161|125|160|-1|
| Wood, returned |130|95|130|0|
| Wood, far |185|150|185|0|
| Blue paper, far |185|144|179|-6|
| White paper, far |185|148|183|-2|
| Blue paper, near |110|64|99|-11|
| White paper, near |110|67|102|-8|

All **10,054** in-domain samples were replayed with raw/profile SHA256,
per-epoch statistics and rejection counts retained in the
[machine-readable result](testing-baselines/hardware/mtf-range-shadow-replay-2026-10-11.json).
These sessions are **not an independent qualification campaign**: wood data
informed the original candidate and reference uncertainty was not surveyed.
The later paper comparison supports the candidate without a per-surface fit,
but does not establish repeatability across power cycles, lighting, temperature
or other distances. All **seven MTF CTest suites pass**, including13 new
shadow-profile tests for invalid/unavailable ranges, no extrapolation,
MSP/MicoLink separation, unchanged raw flow, context changes, provenance
tampering, non-finite/duplicate JSON and special-file rejection.

#### Decision and remaining work

1. **Keep:** bounded shadow compensation and diagnostics. Default reader,
   bridge/protocol/services, device settings, estimator and navigation remain
   unchanged. No physical flow candidate is enabled by corrected height;
   raw67 mm remains below the reader's80 mm scaling floor even if its shadow
   value is102 mm. Do not bypass that floor before physical qualification.
2. **Do not overfit:** no scale from the approximate75 mm reference change,
   no colour-specific offsets, no guessed ToF-chip calibration. Do not claim
   hardware has been repaired or declare11 mm accuracy from this replay.
3. **Next qualification:** when practical, independently measure one clearance
   within the existing supported range on an unchanged fixed matte target,
   validate the already frozen profile without tuning it, and check repeat
   startup/thermal behavior. No higher robot lift or repeated colour-swapping
   is needed now. Changed mount/sensor/settings require a new association.
4. **Manufacturer resolution:** provide read-back1.1.0/raw hardware10/model3,
   protocol-independent149..151 mm at~185 mm, and the near/far table. Ask for
   the actual ToF IC, optical reference plane, supported range-offset/factory
   calibration procedure, status/precision meanings, and any firmware known
   to address short-range under-reading. Do not send a message or update the
   device without the user's decision. If no reliable correction is available
   and accurate ranging is required, module replacement remains preferable
   to silently trusting an unqualified host correction.
5. **Before velocity/control:** qualify flow axes/units, angular-motion/tilt
   compensation, mounting transform, status/quality, timing and independent
   range repeatability. This batch closes the missing explicit compensation
   mechanism, **not** those physical qualification gates.

### HC-SR04 downward range — C++ software preparation, 2026-10-12

User acquired an HC-SR04 for downward mounting, has a bidirectional level
converter, and requests software preparation in **C/C++**. Physical mounting
and tests are deferred. No Pi connection, GPIO preflight/request, ultrasonic
trigger, sensor setting, bridge service or actuator command ran in this batch.

**Implemented:** standalone `hexapod-hcsr04` and a portable C++17 observation
core, native Linux GPIO-v2 backend, fixed GPIO17 TRIG / GPIO27 ECHO (header11/13),
hardware-free default preview, metadata-only opt-in preflight and bounded
opt-in local JSONL capture. The Pi5 controller is selected by `pinctrl-rp1`
label and named lines, not assumed device number. No pigpio/libgpiod/Python
runtime dependency was introduced. GPIO14/15 MTF UART and GPIO2/3 I²C remain
available; CTS/RTS/peripheral overlays using17/27 are a conflict, not a reason
to silently switch pins.

Acquisition is independent of synchronous servo transactions. Defaults:
100 ms period,20 µs trigger hold,30 ms echo deadline,343 m/s explicit sound-speed
assumption,30 s duration (max300). Events preserve kernel monotonic timestamps
and sequence numbers; sample receipt also preserves Unix nanoseconds.
No-catch-up scheduling, pre-trigger stuck-high/idle-edge checks, complete-batch
validation, missing/late/stale/lost/order failure reasons and null-distance
faults prevent stale or impossible pulses from becoming height observations.
Exception/signal cleanup attempts TRIG LOW and input/pulldown reconfiguration
before release; cleanup success is software-level telemetry, not measured
electrical state. SIGKILL or a broken kernel cannot promise cleanup.

**Verification:** native WSL C++ build (`-Wall -Wextra -Werror`),66 software-only
checks,3 HC-SR04 CTests and all7 existing MTF CTests pass. The66 core checks
also pass under AddressSanitizer and UndefinedBehaviorSanitizer. Tests use fake time,
edges and GPIO metadata; no GPIO hardware involved. Nominal sample conversion
uses edge width, not receipt interval. Invalid pulse/sequence/time paths cannot
reuse a previous good distance. Controller renumbering, conflicting/busy
pins, converter-confirmation omission and malformed/non-finite CLI inputs
are checked. A rejected delivery batch still consumes all sequence metadata,
so a transient bad pulse or event loss does not create a permanent false-gap
cascade; recovery is tested. Physical kernel IRQ jitter/latency, converter edges and vendor
accuracy are **not** qualified by these tests.

**Keep boundary:** output is `sensor_unmapped`, `qualified_for_control=false`,
`timing_qualified=false`. Range is acoustic beam distance, not body height.
The nominal datasheet3 mm accuracy is not a measured claim for this module,
floor or Pi. No server/protocol/fusion/TLS transport/service/default changed.
Existing MTF raw/+35 mm shadow compensation remains untouched.

Remaining gates, in order:

1. **Physical later:** confirm3.3↔5 V converter levels/directions, shared GND,
   supply and clear mounting. Measure acoustic and optical sensing origins
   in the body frame; differing mounting heights must not masquerade as bias.
2. **Pi preflight/build:** native build, metadata-only check, no used/alternate
   pin conflict. Run a supervised sensor-only capture once mounted; verify
   timeout/unplug/stuck-input behavior and kernel pulse timing under load.
3. **Range qualification:** independently measured stationary distance within
   normal supported clearance, repeatability, soft/angled floor targets,
   temperature assumption and leg/support false returns. No higher robot lift
   is needed. Confirm converter propagation/rise time does not bias pulse width.
4. **Joint shadow comparison:** align time/boot/frame/origins and local plane,
   then compare ultrasound, raw/corrected MTF, IMU attitude and contact-confirmed
   commanded kinematics. Do not assume sonar is ground truth or automatically
   learn away sag, floor steps or either sensor's failures.
5. **Fusion later:** treat gyro/accel, magnetometer, barometric pressure,
   optical flow/range, ultrasound, contacts and rail telemetry as differently
   qualified evidence. Joint commands remain a conditional model, not servo
   feedback; fused confidence cannot be manufactured by counting correlated
   module Euler/quaternion/raw outputs as independent measurements.

[Build, pin table, CLI and later capture procedure](../hexapod-pi-bridge/README.md#hc-sr04-downward-range-observer-c).

### HC-SR04 first Pi capture — temporary ceiling reference, 2026-10-12

Operator confirms converter LV3.3 V / HV5 V, Echo through the converter to
GPIO27, and stationary readiness. The clarified setup is **temporary on top,
sensor-to-ceiling21 cm**, not the earlier proposed downward floor mounting.
Record210 mm as an approximate operator reference, with unquantified datum
and measurement uncertainty. Do not substitute a floor/body height.

Pi native `g++ -std=c++17 -O2 -Wall -Wextra -Werror` builds the observer and
all66 core checks pass. Both bridge services are inactive. Read-only `pinctrl`
shows17/27 initially unclaimed (`none`); metadata-only reader preflight selects
`/dev/gpiochip0`, RP1 offsets17/27. A real deployment issue was found and fixed:
this Pi also exposes **`/dev/gpiochip4 -> gpiochip0`**. Automatic enumeration
now skips symlink aliases instead of failing O_NOFOLLOW or double-counting the
controller. Explicit chip selection still requires a real node. Native and
WSL builds/preflight/tests pass after the fix; no pin remapping/fallback.

Two operator-authorised, sensor-only captures with unchanged settings:

| Capture | Samples | Median | Range | Finding |
| --- | ---: | ---: | --- | --- |
|30 s stationary|300|213.107 mm|74.892..217.283 mm|First sample74.892 mm; remaining299 at212.513..217.283 mm |
|10 s unchanged repeat|100|213.119 mm|212.652..213.220 mm|No short outlier; first sample212.652 mm |

No timeout, lost/order/stale edge, trigger-timing fault, non-finite range or
stderr was reported. Independent offline arithmetic on every raw pair
(`fall_ns - rise_ns`, then `pulse_ns ×343 /2e9`) agrees with the emitted
distance; Pi/local raw SHA256 match. Trigger-command durations78.89..85.50 µs
are above the20 µs requested minimum and below the1 ms diagnostic bound.
Actual request spacing100.016..100.061 ms preserves the no-burst policy.
These software/kernel timing observations do **not** prove physical edge
precision or nominal3 mm accuracy; no waveform instrument was used.

Both medians are~3.1 mm above the stated210 mm reference. This demonstrates
basic sonar response close to that ceiling distance, not calibrated accuracy
on an independently surveyed target. The original75 mm reading is retained
verbatim as an **unexplained first-sample outlier**. It was nominally in the
20 mm..4 m range and had valid edge order, so the current raw observer could
not identify it as physically wrong. The warm process restart did not
reproduce it; there was **no module power cycle**, so do not name it a proven
cold-start fault, blame the converter, or hide it by scoring only later samples.
The~217 mm cluster in the longer capture is also retained, not filtered away.

**Shutdown observation:** software LOW-before-release and input/pulldown
requests succeeded, ownership released, services remained inactive. However
`pinctrl` after **both** captures reports **GPIO17 input/pulldown HIGH**, GPIO27
input/pulldown LOW. A converter pull-up overriding the weak internal pulldown
is a plausible explanation, not independently measured. Thus successful
software cleanup is not proof of a persistent physical TRIG LOW. Review the
actual converter and an appropriate hardware idle-low default before permanent
deployment; no resistor, mux or board power change was made here.

**Kept boundary / next:** all samples remain sensor-unmapped, timing/control
unqualified; the reader's status means a plausible pulse, not measured truth.
No servo/relay, Pico, IMU or MTF command/interface, service install/restart or
live fusion ran. We do not automatically recalibrate the MTF: its downward
view and the sonar's ceiling view do not observe the same target. Next qualify
startup/outlier handling and electrical idle behavior, then permanent downward
mount offsets, same-plane comparisons and loaded/angled/soft-floor response.

Raw traces are preserved on Pi `/home/volly/pico/<capture-directory>/` and
locally in `hexapod-pi-bridge/captures/<capture-directory>/` (ignored, full
integer-nanosecond records unchanged). Tracked
[capture report/provenance](testing-baselines/hardware/sonar-ceiling-210-report-2026-10-12-01.json)
includes native program/source hashes, boot/controller/settings, both complete
summaries and limitations. Raw SHA256:

- 30 s: `e93d5ba653e7eeabd7173df241a1dcfd6448ec12105403b14a3b9a892b0fcd96`
- 10 s: `2462527674c683a39f178cd7327a92f7c96fb1555f3b62438898c21ae92f98f6`

### HC-SR04 Trigger idle follow-up — 2026-10-12

Bounded sonar-only diagnostic reproduced a physical idle problem: GPIO17
reads LOW when driven, but HIGH in released input/pulldown mode. Four100 ms
phases alternate output LOW / input pulldown / output LOW / input pulldown;
incidental Echo edge counts are2 /0 /2 /0 despite **no deliberate HIGH
command**. Ownership handover can therefore cause unsolicited sonar activity.
This supports a startup-race explanation for the earlier75 mm sample, but
does not prove that sample's exact cause. No analog voltage, resistance or
waveform measurement was made.

The original probe exposed a cleanup bug: SET_VALUES cannot drive a line
already configured INPUT. Cleanup now explicitly configures Trigger OUTPUT
LOW, drives LOW, then returns both lines to INPUT/pulldown before release.
The corrected native probe reports cleanup success, but released GPIO17
still reads HIGH. Software cleanup is not persistent electrical idle control.

**Kept software guard:** hold Trigger LOW for one configured period after
acquisition, drain and preserve unsolicited Echo edges as a separate
`record="settling"` with null distance, then start requested pings. Edge
sequence continuity is preserved; stuck/lost/unordered/future/noisy startup
events fail acquisition. A native1 s check records two unsolicited edges
separately, followed by9 plausible requested samples208.881..209.033 mm
(median209.005 mm). There was no fresh distance measurement; this is not
accuracy validation or a new calibration. Cleanup succeeds and both bridge
services remain inactive. No servo, relay, Pico, IMU or MTF command was sent.

**Converter identification:** operator supplied
[Botland MOD-08590, EAN5904422336660](https://botland.store/voltage-converters/8590-8-channel-bi-directional-logic-level-converter-5904422336660.html).
The listing specifies VCCA3.3 V / VCCB5 V / common ground, matching the
reported references. The product photo shows discrete channel components,
but the vendor supplies no schematic, transistor identity or resistor values.
Converter bias is consistent with the released HIGH measurement, not an
independently verified circuit diagnosis. Do not assume BSS138/10 kΩ pull-ups
from another vendor's board or size a competing pulldown on that assumption.

**Recommended wiring lever, pending operator action:** remove power to the
Pi/sensor; disconnect both ends of the former Trigger converter channel;
connect GPIO17 / physical11 directly to HC-SR04 Trig, with an external10 kΩ
pulldown from that direct net to common ground. Keep **Echo through the
converter** to GPIO27 / physical13, with the existing references and ground.
[Adafruit's HC-SR04 pinout](https://learn.adafruit.com/ultrasonic-sonar-distance-sensors/pinouts)
specifies3 V or5 V Trigger and5 V Echo. Actual clone compatibility remains
to be tested. If3.3 V triggering is unreliable, use a documented directional
buffer with defined idle LOW; do not remove Echo protection or attach5 V
directly to Pi GPIO. No automatic GPIO owner, boot overlay or service is
installed as a substitute for an electrical default.

**Updated operator decision:** retain current wiring for supervised diagnostic
development, using active LOW while the reader owns Trigger and logged startup
settling. Defer the hardware correction; it does not block software-only work.
Internal input pulldown has already failed to keep the released line LOW.
Neither normal cleanup nor recovery on the next reader start guarantees LOW
during process failure/reboot. No automatic service or boot GPIO change is
authorised by this decision, and no sonar control authority is added.

**Next gates:** software startup cancellation and malformed/noisy event tests;
then supervised stationary restart/stop and range tests once the current
sensor/target arrangement is confirmed. Before permanent deployment, operator
power-off wiring correction, repeat preflight and idle phases (all LOW, no
unsolicited Echo), stationary startup/range capture and final released idle;
later a genuine sensor power cycle and timing under load. Permanent downward
mounting, acoustic origin and same-plane MTF comparison remain outstanding.
All sonar data remain control-unqualified.

Verification:73 C++ core checks pass on WSL and native Pi; sanitizer run passes;
4 HC-SR04 plus7 existing MTF CTests pass. Raw traces remain unchanged in Pi
and ignored local capture directories. The tracked
[follow-up report](testing-baselines/hardware/sonar-trigger-idle-followup-2026-10-12-01.json)
records hashes for the original/fixed probes and startup-guard capture,
native source/binary provenance, remaining electrical issue and next checks.

Software-only follow-up after deferring rewiring: startup cancellation
(immediate and during settling), missing/mismatched counters, non-increasing
and future timestamps, and excessive startup noise now have explicit tests.
All87 core checks pass on WSL including AddressSanitizer/UndefinedBehaviorSanitizer;
the same11 focused CTests pass. These new checks were not run on the Pi and
do not alter the earlier73-check native capture provenance. No live hardware
access or sensor power cycle occurred in this follow-up.

### HC-SR04 guarded longer capture — 2026-10-12

Operator confirms sensor and target remain in place. Keep existing converter
wiring as agreed, with temporary ceiling-facing setup and previous approximate
210 mm reference; no fresh independent measurement. Metadata preflight passes,
native guarded binary hash matches the prior staging, and both bridge services
are inactive before/after. One bounded60 s sonar-only capture runs at100 ms
spacing,20 µs requested Trigger hold,30 ms timeout and assumed343 m/s sound speed.
No other sensor, Pico, servo or relay interface is opened.

Startup guard records one unsolicited rise/fall pair separately, with null
range; requested samples start at event sequence3. All599 requested samples
are `pulse_plausible_unqualified`, no timeout/lost/order/timing status or stderr.
Median208.947 mm, full range207.292..213.654 mm, population standard deviation
1.006 mm. First requested sample209.316 mm; the earlier~75 mm-sized short
reading does not recur. However,30 readings exceed211 mm (descriptive, **not
a gate**), beginning at sample84; intermittent~213 mm values persist and are
not filtered or explained away. Fifth/95th nearest-rank percentiles are
208.848 /213.069 mm. Do not describe the entire capture as sub-millimetre stable
or infer calibrated accuracy from the approximate210 mm reference.

Independent raw audit preserves integer timestamps: sample/edge sequences,
timestamp order and raw rise/fall pairs agree, pulse subtraction and distance
arithmetic match, all qualification flags stay false, no non-finite range.
Trigger commands31.648..84.835 µs; request spacing100.049..100.075 ms;
receipt follows falling edge by0.0105..0.067612 ms. These are software/kernel
observations, not verified physical waveform precision. One successful capture
does not prove the original outlier's cause or robustness under load.

Exit0, empty stderr, LOW/input cleanup requests succeed and ownership releases.
GPIO17 remains input/pulldown HIGH, GPIO27 input/pulldown LOW: hardware idle
correction is still deferred and unresolved. No service, boot, wiring, sensor
power-cycle or control-authority change. Next restart/stop and load-timing
checks are supervised sensor-only work; permanent downward mount/origins,
independent range references and same-plane MTF comparison remain later gates.

Raw trace is preserved unchanged on Pi and in ignored local
`hexapod-pi-bridge/captures/sonar-ceiling-guarded-long-20261012-01/`.
Pi/local SHA256 agree:
`f1a9dbc7ace6c551b496960b98d074918a70124625e182d3c11d83c62a29f51f`.
[Tracked report](testing-baselines/hardware/sonar-ceiling-guarded-long-report-2026-10-12-01.json)
records settings, provenance, raw audit and remaining limitations.

### HC-SR04 warm restart, controlled stop and CPU load — 2026-10-12

Operator authorises the next sensor-only batch with the stationary ceiling
setup unchanged. Same guarded native binary and Pi boot ID, existing converter
wiring,100 ms period,30 ms timeout and assumed343 m/s. Both bridge services
remain inactive; no servo/relay/Pico/IMU/MTF command, service or boot change.

Three explicit3 s warm reader restarts each record29 plausible samples.
Medians208.984 /208.959 /208.946 mm; first samples208.937 /208.876 /209.044 mm.
All starts separately log the unsolicited handover rise/fall pair with null
distance, preserving event counters. A30 s reader terminated by SIGTERM at
3 s produces29 plausible samples and a complete successful cleanup summary;
subsequent metadata-only preflight confirms ownership is available. This
validates that one controlled stop, not arbitrary kill/crash behaviour or a
measured signal-to-release deadline. Summary currently does not encode stop
reason; the external bounded test supplies that context.

One30 s capture runs alongside two low-priority OpenSSL SHA256 benchmark
workers,35 s duration with a40 s timeout and2 s kill fallback. Workers complete,
no benchmark remains running. `/proc/stat` measures50.06% aggregate busy CPU
on the four-core Pi (workers not affinity-pinned). Temperature rises from
48.8°C before the batch to67.0°C after capture; throttled status stays0x0 at
the checks. This is bounded moderate CPU contention, not full CPU or a
representative I/O/network/IRQ/actuator worst case.

Loaded capture:299/299 plausible, median208.949 mm, range208.193..213.141 mm;
empty sonar stderr, successful cleanup. Trigger commands74.019..81.185 µs,
spacing100.048..100.083 ms, edge-to-receipt delay0.0064..0.3099 ms. Delivery
delay increases versus the previous unloaded capture, but no timing, timeout
or event-loss status appears. Kernel pulse arithmetic and raw event ordering
match throughout; physical edge precision and calibrated accuracy remain
unqualified. Occasional~213 mm readings persist and are retained.

An initial remote-loop wrapper expanded its variables incorrectly after
completing one additional3 s capture. That complete raw trace is preserved as
`preliminary.jsonl`, with the wrapper failure recorded, not counted as one
of the three explicit restart trials. Across all six raw traces, sequence,
pair, timestamp, arithmetic and qualification metadata audits find no errors;
all cleanup summaries succeed. Raw Pi/local hashes agree.

Released GPIO17 still reads HIGH despite input pulldown; GPIO27 LOW. Hardware
idle correction remains deferred. No sensor power cycle or permanent mount
validation occurred. **Next useful work:** independent range references and
downward acoustic origin/same-plane MTF comparison when mounting is ready;
keep sonar shadow-only and do not automatically learn an MTF offset from this
ceiling view. Representative heavier workload testing and genuine power-cycle
idle checks remain later deployment gates, not reasons to repeat this same
moderate workload indefinitely.

Raw files/logs reside on Pi and ignored local
`hexapod-pi-bridge/captures/sonar-restart-load-20261012-01/`.
[Tracked report with hashes and test context](testing-baselines/hardware/sonar-restart-load-report-2026-10-12-01.json).

### HC-SR04 newly mounted ground reference — 2026-10-12

Operator reports sonar now mounted and measures approximately174 mm from
the front faces of its two round transducers to **smooth wood**. This updates
the intended target from ceiling to ground; no measured body-frame position,
attitude or independent beam-clearance survey is available yet. Same guarded
binary, Pi boot ID and converter wiring; metadata preflight passes and both
bridge services remain inactive. One30 s sonar-only capture uses unchanged
100 ms /30 ms /20 µs settings and assumed343 m/s. No servos or relay commanded.

**Unexpected result:**299/299 nominally plausible pulses, median79.446 mm,
range79.243..79.535 mm, population standard deviation0.023 mm. This is
~94.55 mm below the measured174 mm, not a noisy accurate ground reading.
The discrepancy persists throughout the capture, not only at startup.
Startup's unsolicited Echo pair is retained separately with null distance.
No timeout, event-loss/order, trigger timing or stderr fault appears.

Independent integer raw audit confirms rise/fall pairs, event/sample counters,
timestamp order and pulse-to-distance arithmetic. Echo width462.056..463.760 µs
correctly yields~79 mm;174 mm at the configured sound speed would require
~1014.577 µs. Trigger commands78.945..100.667 µs, spacing100.051..100.061 ms.
This rules out a simple software subtraction/unit-conversion error in this
trace, not every possible physical signal or sensor issue. **Repeatability
is not ground-return validity.** No offset, filter or MTF calibration is added.

Operator follow-up: “It may be measuring the support. I will check now.”
Near-support return is a plausible hypothesis, **not confirmed**. Pause further
captures while operator checks the downward view without leaving the robot
unsupported. First inspect support/robot/leg/cable clearance; if that does not
explain it, investigate mounting/acoustic coupling and electrical pulse fidelity
rather than calibrating away the discrepancy. General ultrasonic vendor
[mounting guidance](https://maxbotix.com/pages/tech-support) recommends checking
obstructions and target alignment; this does not establish the cause for our
HC-SR04. The [HC-SR04 datasheet](https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf)
defines distance from Echo HIGH duration and specifies a minimum60 ms cycle.
Our current100 ms cycle and direct pulse arithmetic follow that convention.

Cleanup succeeds, ownership releases; GPIO17 still input/pulldown HIGH and
GPIO27 LOW, as expected with the deferred hardware idle fix. No service, boot,
other sensor or control-authority change. Keep this capture as **unverified
target identity**, not a passing floor-height qualification. Next record any
support/view change and repeat at independently measured transducer-to-ground
distance. Same-plane MTF comparison waits for a valid sonar ground return.

Raw Pi/local trace SHA256:
`e0d3a56acb0f02964eca74d8704090cd2855486a4a830f8da7420af1fa087ff4`.
[Tracked mounted-reference report](testing-baselines/hardware/sonar-floor-174-wood-report-2026-10-12-01.json).

### HC-SR04 increased support clearance — 2026-10-12

Operator increases support clearance and requests recheck. Same guarded
native binary, Pi boot, converter wiring and settings; preflight passes,
both bridge services inactive. New30 s sonar-only capture:299/299 plausible
readings, median176.458 mm, range175.667..180.710 mm. The previous persistent
79.446 mm return is gone. This strongly supports a near-support/obstacle
explanation for that trace, but exact target identity is not independently
verified. Asked whether transducer-to-wood height remains174 mm after the
support change; confirmation is pending. If unchanged, median difference is
+2.458 mm. Do not score calibrated accuracy from an unconfirmed reference.

Population standard deviation1.237 mm; nearest-rank5th/95th percentiles
175.927 /180.586 mm.27 readings exceed179 mm (descriptive, not a gate);
occasional~181 mm returns are retained, not filtered. First176.350 mm,
last175.972 mm. No timeout, event-loss/order or trigger timing fault; empty
stderr. Startup guard again records one unsolicited pair separately with
null distance. Integer raw pulse, event-order/pair/counter and qualification
audits find no errors. Echo widths1024.297..1053.704 µs reflect the new range,
with no conversion change. Trigger commands47.815..84.667 µs; request spacing
100.049..100.061 ms. These are kernel/software checks, not physical waveform
qualification or confirmation of an unobstructed beam through every gait.

Successful cleanup and released GPIO ownership; GPIO17 still input/pulldown
HIGH and GPIO27 LOW. No servo/relay or other sensor commands, service/boot
change, bias adjustment or control authority. Hardware idle fix remains
deferred. Preserve both before/after traces rather than applying~95 mm offset
to the earlier wrong-target reading. **Next:** confirm current sonar reference;
then MTF optical-window height and sensor body-frame origins/axes for a
same-plane shadow comparison. No automatic MTF calibration from sonar.

Pi/local raw SHA256 match:
`d9555ead5329c23f24c8e9cef12d2a573179be6dff2bdd4f25c436dbc780d994`.
[Tracked support-clearance comparison](testing-baselines/hardware/sonar-floor-support-clearance-report-2026-10-12-01.json).

**Operator datum clarification:** the approximate174 mm measurement was to
the **external shield**, not a directly measured acoustic sensing point.
Operator considers an internal recess of roughly2.5 mm plausible. That makes
the176.46 mm median consistent with the approximate physical measurement,
but neither the recess nor its exact contribution is independently measured.
Do not turn the observed difference into a calibrated shield offset: datum,
measurement uncertainty, assumed sound speed and sensor error have not been
separated. Raw readings and all qualification boundaries remain unchanged.
This clarification updates the reference descriptions in both mounted reports;
no further capture, hardware command or software calibration was performed.

### HC-SR04 server observation integration — 2026-10-12

Operator defers further mounting/reference measurements and authorises the
software-only server integration. **Implemented, off by default; not live
activated.** The existing C++ reader gains a bounded explicit `--serve` mode
with a separate mutual-TLS listener (default9874, explicit IPv4 bind). Latest
sample cache and network worker are independent of GPIO acquisition. No Pico
USB, actuator interface or motor-protocol changes. Existing startup guard,
raw local JSONL and GPIO cleanup remain in place. Source faults carry no
usable range. Credentials and listener are checked before GPIO ownership.

Server CLI takes `--sonar-host`, `--sonar-ca-file`, `--sonar-client-cert` and
`--sonar-client-key` together, with optional `--sonar-port`. Telemetry must be
enabled. A publisher-owned background worker polls at100 ms, with200 ms
request deadline and300 ms receipt-age freshness policy. No network waits in
bus/control loops. A conservative host-receipt-age bound adds source monotonic
age, full request RTT and local elapsed time; it does not claim acoustic
acquisition time or need cross-host clock synchronisation. TLS still requires
valid certificates/wall clocks. Repeated sample sequences cannot renew
freshness. Session failure stays disconnected until an explicit restart.

Existing UDP control-step packets gain optional `sonar_observation`: health,
source status/identity/sequence, freshness, receipt-age bound, RTT, assumed
sound speed, beam metres and pulse ns. Waiting/stale/fault/stopped/disconnected/
protocol-error states emit null distance/pulse. Always sensor-unmapped and
control/timing-unqualified. No `RobotState`, estimator, height, terrain,
gait, arming, motor leases or body-height calibration consumes these values.
No visualiser widget is added yet. Default publisher path remains unchanged
when disabled, including avoiding the additional telemetry snapshot copy.

Distinct `HXS1` version1 fixed-size protocol (16-byte query /80-byte reply)
uses request nonces, persistent source stream, source sequence, finite/unit
validation and zero reserved fields. Bad versions, malformed/non-finite or
pulse-inconsistent data, replayed nonce, wrong source/sequence and excessive
RTT are rejected. TLS certificate/hostname checks remain enforced, and the
listener rejects clients without a trusted certificate.

Two integration defects were found and corrected without changing plant or
control equations:

- Existing scalar-array JSON output emitted `uint8_t` foot-contact phases as
  raw control characters. Numeric promotion now emits valid JSON numbers,
  with a regression assertion and strict decoding in the end-to-end test.
- OpenSSL writing after source disconnect could raise SIGPIPE and terminate
  the server. Application ignores SIGPIPE so the bounded transport returns
  failure and the observation becomes disconnected instead. The end-to-end
  test now verifies the server stays up and emits null distance on disconnect.

Verification:47 protocol/freshness/CLI checks plus87 existing reader checks
pass on WSL and Pi. Protocol checks pass AddressSanitizer/UndefinedBehaviorSanitizer.
12 focused Pi-component CTests (including existing MTF) pass;8 focused server
tests pass (new sonar TLS/actual server UDP test, JSON, CLI, visualiser and
existing async/TLS regressions). New end-to-end test also passes three
consecutive runs. Test-only synthetic source and disposable loopback TLS
credentials are isolated from production GPIO mode. No sensor or actuator
command occurred in this batch.

Native Pi source is compiled in temporary
`/tmp/hexapod-sonar-network-20261012.h5d2SG/`; only unit tests and hardware-free
preview were executed. Binary SHA256
`d10312a175b6b340ad4e9f3c135d126c24eb6b544769c67503e73bf5e008d086`.
Prior capture binaries/traces remain untouched. No service installation,
firewall change, credential issuance, default switch, commit or push.

**Next rollout gate:** review diagnostic port9874 against the existing
client allowlist and TLS identities, deploy the rebuilt reader separately,
then a bounded stationary live observation run with server in software sim.
Do not start the physical motor transport just to inspect sonar. Hardware
idle-LOW remains deferred; reference/mount origins, varied surfaces and
same-plane MTF comparison remain unqualified. No sonar control promotion.

[Pi launch/protocol boundaries](../hexapod-pi-bridge/README.md#sonar-to-server-telemetry-explicit-opt-in),
[server flags](../hexapod-server/README.md#sonar-observation-telemetry-opt-in).

### HC-SR04 live server link and Wi-Fi comparison — 2026-10-12

Follow-up to the software-only batch above: **physical sonar now delivered
into server diagnostics, but continuous wireless freshness is not qualified.**
No sensor-control promotion. All robot state during these trials came from
`config.sim.txt`; only `sonar_observation` was physical. No Pico USB, servo,
relay, IMU or MTF command was sent. Both motor bridge services stayed inactive.

Reviewed existing mutual-TLS trust chains, certificate dates/hostname
`raspberrypi.ultrahub`, key ownership/modes, and the approved client address
192.168.1.15. No new credential issuance or private-key copying. Installed
the standalone reader as `/usr/local/bin/hexapod-hcsr04`; transient bounded
service runs used the `hexapod` account with GPIO access, restricted device
access and no restart. No automatic sonar service was installed. A temporary
port9874 allowlist was validated and loaded, then its exact table removed
after the trials. Existing motor-port9872 and SSH rules were unchanged.

Initial200 ms connection/reply budgets failed on live Wi-Fi. Added source
TCP_NODELAY and bounded buffered-TLS readiness handling on both peers.
Neither change alone resolved the stalls. OpenSSL documents why
`SSL_pending()==0` is not proof that no buffered TLS record needs processing;
`SSL_has_pending()` also includes unprocessed records, without guaranteeing
that the next read can complete ([official documentation](https://docs.openssl.org/3.0/man3/SSL_pending/)).

A five-query authenticated timing probe observed RTT9.1,10.5,130.6,195.1
and20.3 ms. Server observation transport now allows2 s for initial connection
and1 s per diagnostic reply. **Freshness stays300 ms**, including the full
RTT; a valid delayed reply becomes stale/null. Motor/control deadlines and
leases are unchanged. No automatic reconnect or stale-value revival.

Identical-binary comparison, one30 s source trial per setting:

| Signal | Pi power save ON (07) | Temporarily OFF (08) |
| --- | ---: | ---: |
| Physical plausible samples | 299/299 | 299/299 |
| Median beam distance | 176.49 mm | 176.53 mm |
| Distinct source sequences observed at server | 60 | 156 |
| Observed reply RTT median / p95 | 16.0 /525.3 ms | 15.5 /350.5 ms |
| Observed reply RTT maximum | 916.1 ms | 803.1 ms |
| Last source sequence seen | 148 | 299 (final sample) |
| UDP health fresh / stale / disconnected | 195 /143 /736 | 517 /228 /338 |
| First disconnect after server telemetry starts | 12.252 s | 26.304 s (source ended normally) |

RTT statistics use the first observed packet per distinct source sequence,
not a complete packet trace. Health counts include the intentionally recorded
post-source-stop period; OFF disconnected after the bounded source ended,
not halfway through. Ten observed OFF replies still exceeded300 ms. All
non-fresh packets exposed null range; none was qualified for control.
Source acquisition stayed healthy through every trial, with GPIO cleanup
confirmed. Earlier failed trials01–06 and unmodified raw capture hashes are
retained in the report, not hidden by the better OFF result.

**Decision:** disabling power saving improved this trial's session survival,
but did not close the latency/freshness problem. One unrandomised A/B does
not establish a sole root cause or justify permanent settings. User-approved
OFF interval had an automatic restore timer; final readback is **power save
ON**, no restore timer, no sonar listener, and both motor services inactive.
The standalone binary remains installed but idle. Current binary SHA256:
`b76dfdc406f8c7816714f08f4062db8e5ecb714dc7a7e7fcaba404e950954456`.

Verification after transport fixes:15 focused Pi-component CTests and8 server
CTests pass;51 protocol/freshness checks pass with ASan/UBSan. Prior native Pi
47 protocol/87 acquisition checks remain historical; updated51-check native
suite has not been rerun. Full repository verification was not run. No
commit/push, physical measurement calibration, or motor configuration change.

**Next batch:** measure per-nonce source read/write and receiver timing plus
TCP counters and concurrent network latency, to separate buffering/scheduling
from Wi-Fi delays. Do not simply enlarge freshness, weaken authentication or
enable the motor bridge. A streaming observation design is an option only
after that split, retaining source identity, sequence and null-on-stale rules.
Hardware idle-LOW, acoustic timing, mount origins and same-plane MTF comparison
remain deferred and control-unqualified.

[Machine-readable trials and raw hashes](testing-baselines/hardware/sonar-server-live-link-report-2026-10-12-01.json).

### HC-SR04 push stream and network-delay isolation — 2026-10-12

**Kept: opt-in C++ stream and valid-late-frame recovery. Remaining limitation:
wireless freshness, not acquisition or a blocking robot bus.** Default remains
poll; sonar remains explicitly opt-in, unmapped and control/timing-unqualified.
All robot state in this batch was simulated. No servo, relay, Pico USB, IMU or
MTF command. Both motor bridge services remained inactive throughout.

Implemented `--sonar-mode stream` on the separate authenticated observation
connection. Source pushes its latest cache every100 ms; receiver continuously
drains fixed80-byte frames and sends new16-byte freshness fences every100 ms
without waiting for each reply. HXS1 kinds3/4 distinguish the stream from the
old polling kinds1/2. Strict framing, nonce ordering, identities, status and
finite/unit checks remain enforced. Unknown peers do not silently fall back.

Age upper bound = source reader-receipt age + entire server-local interval
from sending the echoed fence to receiving the frame + later local elapsed
time. This intentionally overestimates age; no inter-host timestamp subtraction
or new wall-clock qualification is required. New fences cannot revive old
sample sequences. The **300 ms usable-age policy stays unchanged**. Stream
telemetry labels fence age separately and does not present it as measured RTT.
The source has one immutable in-flight write plus the latest cache, no FIFO
or catch-up burst; TCP can still queue/delay bytes already submitted.

First live stream (10) exposed an inherited1 s poll-response rejection:
valid late frames became protocol errors. Fixed the stream-only semantics:
known delayed frames within32 fences /3.2 s become stale; expired history is
discarded without refreshing the cache. Unknown future/reversed fences still
reject the session. Stream transport idle limit is3.2 s, not a freshness or
motor lease increase. No automatic reconnect. Source write limit stays200 ms.
TLS1.3 ticket issuance is explicitly zero, aligning with the existing no-resume
intent ([OpenSSL](https://docs.openssl.org/3.0/man3/SSL_CTX_set_num_tickets/)).

Added optional `HEXAPOD_SONAR_TRACE=1`: per-fence source receipt/write timing,
write duration and TCP RTT/unacknowledged/retransmission counts; receiver-local
time and fence age. No private credentials are logged. Diagnostics are off by
default. Native standalone reader rebuilt/installed; SHA256
`ebbcdbedacd1120b2bf73d47633af38f1f108445f3268bb0059722f0f65eedd0`.

Short live remesures, unchanged sensor/material/settings:

| Trial | Mode / Pi power saving | Received frames | Final source sequence seen | Fresh / stale UDP packets |
| --- | --- | ---: | ---: | ---: |
| 11 | Corrected stream / ON | 254 | 299 | 612 /138 |
| 12 | Corrected stream / temporarily OFF | 251 | 299 | 577 /161 |
| 13 | Poll / temporarily OFF | 155 | 298 | 518 /250 |

Each source produced299/299 plausible samples and confirmed GPIO cleanup.
Corrected streams reached the final sample and disconnected only at normal
bounded source end. Poll13 also lasted until source end. No non-fresh packet
exposed distance, and none was control-qualified. Percentages and per-frame
fence ages are descriptive, not randomized comparative gates; stream fence
intervals and poll RTT are **not the same metric**. Earlier poll09 is trace-only
(UDP recorder did not start); stream10's pre-fix protocol error is retained,
not counted as a pass. All raw captures/traces/hashes remain preserved.

**Root-cause split:** source write calls completed in83–92 µs at the maxima
in stream12/11; TCP still recorded10/13 retransmissions and9/7 unacknowledged
segments. That is accepted/enqueued write time, not proof of radio delivery.
Plain ICMP reproduced the delay with no sonar/TLS work involved:

| Probe | Result |
| --- | --- |
| WSL → Pi during poll13, Pi power save OFF | 30/30 replies; mean160.9 ms, max784.5 ms |
| Windows → Pi, power save ON | 27/30 successes; max1430 ms |
| WSL → Pi, power save ON | 28/30 replies; max1839.7 ms |
| Windows → router | 20/20; mean1.5 ms, max2 ms |
| Pi → router, power save ON | 20/20; mean65.9 ms, max149.3 ms |
| Pi → router, temporarily OFF | 20/20; mean152.9 ms, max920.4 ms |
| Windows → Pi during last OFF probe | 19/20 successes; max900 ms |

This strongly points to the **Pi-side Wi-Fi/AP path**, not WSL alone, TLS
alone, sonar sampling, or a need to make stale data usable. Pi/PC are associated
with different BSSIDs on channels36/100; that does not prove distinct physical
router boxes or a mesh-backhaul fault. Pi signal−58 dBm, regulatory countryGB,
throttling0x0; current profile has no BSSID lock and power saving is default.
Windows AC wireless power policy is already maximum performance. Its old
Intel driver is maintenance context, not this batch's demonstrated cause.

**Next approved experiment needed:** temporary AP locking with automatic
rollback, first against the existing Pi AP to isolate background scanning,
then the PC AP only if verified reachable and authorised. NetworkManager
documents that BSSID locking disables roaming/background scanning, with
driver-dependent support ([reference](https://networkmanager.dev/docs/api/latest/settings-802-11-wireless.html)).
This is a hypothesis, not a diagnosed roaming event. It may briefly interrupt
SSH; approval requested before reconnecting/changing a saved profile. Preserve
DHCP, certificate identity and the reviewed fail-closed client allowlist.
Do not blindly update drivers, router firmware, or permanently pin the robot.
If the wireless path cannot meet freshness, authenticated datagram latest-value
telemetry is a later option—not an insecure UDP substitute or hidden stale-data
policy change. Sonar remains excluded from robot control.

Verification:15 focused Pi-component CTests and10 server CTests pass;
63 protocol/freshness checks pass on WSL and native Pi, plus87 native reader
checks. ASan/UBSan passes63 checks. New software-only stream tests cover message
splitting/coalescing, duplicate-age protection,350 ms late data, unknown fences,
and1.2 s delayed-valid recovery without polluting `bus_ok`. Full repo verify
not run. Dirty worktree preserved; no commit/push.

Final readback: Pi power saving restored **ON**, no restore timers, no sonar
listener or automatic sonar service. Exact temporary sonar firewall table
removed by fallback timer and absence verified; existing motor firewall
unchanged. Installed observer remains idle. No permanent Wi-Fi/profile change.

[Machine-readable remesures, network results and hashes](testing-baselines/hardware/sonar-stream-network-report-2026-10-12-01.json).

### Wi-Fi AP lock and path comparison — 2026-10-13

**Result: radio/AP-path quality is the leading issue; background scanning alone
is not demonstrated. No permanent lock or production change.** Operator
approved reversible AP locking. This entire batch was network-only: no sonar
trigger, Pico, servo, relay, IMU or MTF command. Both motor services inactive.

Research confirms this is a known class of latency problem, not necessarily
a unique sensor integration defect. NetworkManager's maintainer explains that
scanning briefly takes the radio away from its connected channel, delaying
traffic, and suggests BSSID locking when roaming is unnecessary
([primary explanation](https://blogs.gnome.org/dcbw/2016/05/16/networkmanager-and-wifi-scans/)).
Its [settings reference](https://networkmanager.dev/docs/api/latest/settings-802-11-wireless.html)
documents roaming/background-scan suppression with a BSSID lock, subject to
driver support. Similar Broadcom delays with power saving disabled appear in
a [Pi kernel issue](https://github.com/raspberrypi/linux/issues/7568), but that
report concerns Pi3B+/6.18.39, not this Pi5/6.12.20. It is not a diagnosis or
justification for a blind kernel/firmware update. This host uses NetworkManager
1.42.4, firmware7.45.265 (Aug2023), and existing `roamoff=1`; no versions or
driver parameters were changed.

Important topology change since yesterday: Pi now associates with
`DA:D8:E5:CD:3D:2A`, channel100 /5500 MHz, whereas Windows associates with
`62:D8:E5:BE:EA:F1`, channel36 /5180 MHz. Yesterday these roles were reversed.
Both are **5 GHz**, not a2.4-vs-5 GHz comparison. User reports an extender
exists but thinks it is off. Different BSSIDs/channels do not prove different
physical boxes or identify the extender. Physical ownership still needs the
router/mesh management view, not a guessed MAC-prefix interpretation.

Original profile was preserved. Temporary Pi-only clones disabled autoconnect,
kept the live MAC and DHCP address192.168.1.21, and pinned one known/visible AP.
Local root timers to reactivate the original profile were armed and verified
before each switch, independently of SSH. Power saving remained **ON** in all
these comparisons. No Wi-Fi secrets entered the repository.

| Pi → router192.168.1.1 | Replies | Mean | Maximum |
| --- | ---: | ---: | ---: |
| Original unpinned, channel100 | 40/40 | 4.927 ms | 7.330 ms |
| Pinned channel100,139 s observation | 140/140 | 4.937 ms | 7.493 ms |
| Restored unpinned, channel100 | 40/40 | 5.014 ms | 6.199 ms |
| Pinned channel36 | 40/40 | 205.697 ms | 1224.439 ms |

The healthy radio was already healthy before locking and stayed healthy after
unlocking. **Do not claim scanning suppression fixed it.** With the same Pi,
software and power policy, the other pinned AP path reproduced the large delay.
Scan events were not separately traced, but locking did not cure channel36.
Different DTIM/RF/path characteristics remain possible contributors.

Windows-to-router on channel36 had14/20 successes, mean98.2 ms/max676 ms.
Windows-to-Pi while the Pi used channel100 had losses/spikes (initial14/20,
max911 ms; locked57/60,max253 ms; restored18/20,max562 ms). Those sequential
samples are descriptive, not a randomized proof that locking improved the
inter-host path. Once both clients used channel36, their peer-to-peer pings
were mostly5–9 ms (10/10, one143 ms initial response) even though Pi-to-router
was slow. This is **consistent with the channel36 AP's upstream/backhaul
path**, not proof of a particular extender or firmware defect. It also weakens
the earlier Pi-only interpretation: delays followed the radio/path when the
devices changed associations. No need to redesign sonar acquisition to hide it.

**Kept:** diagnostic stream/recovery work and strict300 ms freshness from the
preceding batch; no code/default change this time. **Next:** identify which
physical node owns each BSSID and confirm extender power/backhaul state. With
separate approval, test Windows on the healthy AP or repair/bypass the bad
path, then repeat authenticated observation and clock/lease qualification.
Do not change router credentials, install drivers, weaken leases, or permanently
pin a moving robot without addressing coverage/roaming trade-offs.

Cleanup verified: original profileUUID
`f41019b4-b487-4163-9e73-0e76b54dc81e` active, BSSID unset, power-save default
and runtimeON, Pi back on channel100 at192.168.1.21. Both temporary profile
clones deleted, no restore timers or sonar listener, motor services inactive.
No permanent router/Windows/Pi change, commit or push. Network measurements,
not additional CTests; existing software test results remain historical.

[Machine-readable research, comparisons and raw hashes](testing-baselines/hardware/wifi-ap-lock-report-2026-10-13-01.json).

### Main-hub preference applied on Windows and Pi — 2026-10-14

**Kept: explicit main-hub preference on both hosts, with reversible settings
and a Pi bridge startup AP guard.** The operator confirmed the server used the
extender, the Pi used the main hub, and other devices need the extender. Both
remain operational; no router setting or network credentials were changed.
This supersedes the preceding batch's no-permanent-change status, not its data.

Windows: Intel Wireless-AC9560/driver22.100.0.3; original roaming Medium/value2
backed up locally, then Lowest/value0 applied through normal administrator
consent. Adapter restart and AP/IP/setting readback succeeded. Windows stays at
192.168.1.15 on BSSID `DA:D8:E5:CD:3D:2A`, channel100. The C++ Native Wi-Fi
helper supports an explicit target-BSSID connection request and verifies actual
association; the wrapper rejects an unreviewed host IP. It is **not** an
automatic server hook or a permanent Windows AP lock. Lowest is adapter-global
and does not guarantee initial AP choice. No execution-policy bypass/change.
Original roaming backup: `%LOCALAPPDATA%\Hexapod\wifi-roaming-backup.json`.

Pi: new `hexapod-main-hub` profile UUID
`964dbd1f-563d-493a-8590-69de6852519d`, autoconnect priority100, main-hub BSSID
pin, original live MAC `2C:CF:67:24:E5:12` preserved, IPv4192.168.1.21 unchanged.
Original profile UUID `f41019b4-b487-4163-9e73-0e76b54dc81e` remains unpinned
at priority0 for recovery; original credentials stayed on the Pi. Power saving
remains ON. A verified240 s Pi-local rollback timer preceded the switch and was
cancelled after successful readback. No timers remain. No reboot test.

Fallback to the original profile remains possible if the main hub is unavailable.
Therefore a root-owned startup drop-in for each bridge runs a cached-status
AP guard with `--rescan no`; wrong AP/disconnection fails startup. Positive and
negative tests under service user `hexapod` passed; systemd unit verification
passed and existing credential preflights remain present. This is **startup
only**, not continuous AP supervision. Drive base unit remains **not installed**;
the diagnostics service remains inactive, and no service was restarted.

| Post-change network path | Replies | Mean | Maximum |
| --- | ---: | ---: | ---: |
| Windows→Pi | 20/20 | 8.95 ms | 32 ms |
| WSL→Pi | 20/20 | 7.288 ms | 23.940 ms |
| Pi→router | 40/40 | 4.881 ms | 6.544 ms |

This is consistent with bypassing the problematic AP/upstream path, not proof
of a particular extender defect. Short sequential pings do not qualify loaded
wireless driving, sonar freshness, cross-host clocks or target leases. No motors,
relay, Pico, sonar, IMU or MTF were commanded. No firewall/lease/freshness change.

Software verification: native MSVC `/W4 /WX` build and11 AP policy checks;
WSL AP policy CTest,8 mocked Pi guard checks and deployment package CTest.
Live Windows check and wrong-target rejection passed; actual wrong→main Windows
reconnection was not exercised because the host was already on the main AP.
Pi guard passed correct AP and rejected wrong AP; full repo verify not run.

**Next:** repeat bounded authenticated sonar observation on this AP path, then
clock/lease checks before any driving qualification. Retain strict300 ms sonar
freshness and100 ms target leases. Do not infer a2 ms synchronous bus from pings.
Coverage or replacement-AP changes require explicit review; settings and rollback
are documented in [component instructions](../hexapod-pi-bridge/README.md#main-hub-wi-fi-preference--2026-10-14).
Dirty tree preserved; no commit/push. No Wi-Fi secrets added to Git.

[Machine-readable applied state and results](testing-baselines/hardware/wifi-main-hub-preference-report-2026-10-14-01.json).

### Main-hub authenticated sonar and clock remesure — 2026-10-14

**Result: the bounded polling freshness screen now passes on the main-hub
path. Streaming remains opt-in with rare honest stale/null intervals. No motor
or sensor-control promotion.** Both hosts remained on `DA:D8:E5:CD:3D:2A`,
Windows192.168.1.15/Pi192.168.1.21; Pi power saving ON, unchanged. Source
binarySHA256 `ebbcdbedacd1120b2bf73d47633af38f1f108445f3268bb0059722f0f65eedd0`
unchanged from the prior transport campaign. Existing credentials verified for
dates, trust, DNS `raspberrypi.ultrahub` and owner-only key access; no issuance
or credential copying. Source and motor deadlines were not changed: sonar
transfer200 ms, usable-data300 ms, async motor lease100 ms remain unchanged.

Two60 s stationary sonar-only trials used transient, non-restarting source
units as `hexapod` with GPIO access, strict filesystem/device restrictions,
and no Pico device access. The server ran `config.sim.txt`; robot `bus_ok`
there is simulated and cannot qualify hardware. A temporary9874 firewall
allowlist admitted only192.168.1.15 and had a Pi-local fallback cleanup timer.
No motor, relay, Pico, IMU or MTF commands. No automatic observer service.

| Signal | Poll | Stream |
| --- | ---: | ---: |
| Physical plausible samples | 599/599 | 599/599 |
| Beam median, uncalibrated | 177.03 mm | 177.04 mm |
| Source / received records | 556/556 | 578/578 |
| Final source sequence received | 599 | 599 |
| Transport interval median / p95 / maximum | RTT5.731/6.798/7.923 ms | Fence106.948/109.031/111.692 ms |
| Source TCP retransmissions | 0 | 0 |
| Active telemetry fresh / stale | 1691/0 | 1690/6 |
| Max receipt-age bound on receiving a frame | 106.610 ms | 208.350 ms |
| Max gap between received frames | 110.738 ms | 108.096 ms |
| Concurrent WSL→Pi ping, replies | 40/40 | 40/40 |
| Ping mean / maximum | 3.819/6.425 ms | 3.999/7.107 ms |

Active telemetry scoring is bounded by first/last receive timestamps on the
**same WSL monotonic clock**, not a new grace window. Overall logs also contain
startup waiting and normal post-source disconnection. All six stream stale
records occurred during acquisition (sequences52,83,84,118,183,522), at
300.971–308.176 ms age. They are **not** discarded as shutdown noise. At these
cadences, conservative fence interval + source receipt age + local aging can
cross300 ms between updates. This is a cadence/freshness-budget inference;
there were no second-long delays or retransmissions in these trials. Keep
poll default and stream opt-in; do not loosen300 ms or claim continuous stream
freshness. All non-fresh distances were null, no sample qualified for control.
No new physical reference was requested;177 mm is not calibration evidence.

Capture failures retained: first source launch failed before acquisition
because automatic controller enumeration met the narrow device sandbox.
Corrected the **launch** to explicit `/dev/gpiochip0`, preserving the existing
metadata/ownership validation and narrow device access. Both subsequent source
runs exited0 and confirmed trigger-low/input cleanup and GPIO release.
The software-sim server did not exit within the harness3 s SIGINT cleanup
budget and was force-terminated (timeout status137) after the source completed;
this is not a sensor-disconnect/lease pass and is a separate process-shutdown
follow-up. No robot endpoint was selected. Recorder exited0 in both trials.

Clock checks used an authenticated SSH forward to a **Pi loopback-only** bench
listener; no new clock port was exposed on the LAN. Windows Python3.12 uses
`GetSystemTimeAsFileTime()` with observed15.625 ms resolution. Once RTT dropped
below that tick, identical endpoints could falsely produce an impossible
interval. Corrected `measure_clock_pair.py` to use
[Windows precise wall-clock reads](https://learn.microsoft.com/en-us/windows/win32/api/sysinfoapi/nf-sysinfoapi-getsystemtimepreciseasfiletime),
with explicit FILETIME/Unix conversion and native tests; Python itself switched
in3.13 ([documentation](https://docs.python.org/3/library/time.html#time.time)).
Precision is not proof of synchronization. No OS time setting/resync occurred.

|100-query clock batch| Tightest Pi-minus-host interval | Maximum RTT |
| --- | ---: | ---: |
| WSL01 | +0.583..+2.808 ms | 8.878 ms |
| Windows02, precise API | −0.289..+2.198 ms | 4.657 ms |
| WSL02 | −10.801..−8.597 ms | 101.061 ms |
| WSL03 | +0.842..+3.148 ms | 18.612 ms |
| Windows03, precise API | −0.531..+1.985 ms | 24.200 ms |

The corrected runs fit a constant offset within each short batch, but offsets
vary across batches. Chrony selected NTS/PHC sources at different readbacks;
do not turn this into a permanent10 ms setting or a guarantee after sleep.
One slow SSH query widens the broad observed interval; it is not evidence of
an89 ms clock offset. The tool now reports the common intersection only when
all samples permit a constant offset, alongside the broad envelope and best
interval, and explicitly does not qualify future drift/control. Time services
report normal/synchronized; measured bounds remain authoritative for preflight.

Verification:11 focused CTests (5 Pi-component,6 server) passed, including
async state timing/contract/scheduler, bridge/fault/observer and sonar
poll/stream/fault handling. New clock tests pass9/9 native Windows,8/8 WSL
with the Windows-only precision check skipped. No live async motor-link test,
rail-off preflight, loaded Wi-Fi qualification or full-repo verify this batch.
Dirty tree preserved, no commit/push.

Cleanup verified: no sonar/clock LAN listener, no sonar source unit running,
temporary9874 table removed, fallback timer stopped, existing motor firewall
unchanged, both bridge services inactive. Main-hub preferences/power-save ON
retained, no lease/freshness/security weakening.

**Next:** polling is the useful default diagnostic path; repeat live async
rail-off clock/lease and fault checks only with a fresh rail-off/support
confirmation. Do not infer permission to power the robot from this sonar
batch. Optional software follow-ups: source/server cadence alignment for stream
and bounded software-server shutdown; neither blocks polling observation.

[Machine-readable remesure and raw capture hashes](testing-baselines/hardware/sonar-main-hub-remesure-report-2026-10-14-01.json).

### Rail-off async follow-up blocked by USB detection — 2026-10-14

Operator confirmed robot supported and servo rail physically OFF before the
live async lease/fault follow-up. Read-only Pi inspection found only the four
USB root hubs: no external USB device, Pico bootloader, ttyACM node or serial
by-id path. Therefore no serial preflight, target, relay, reset or flash command
was sent to the Servo2040 and neither motor bridge was started. Cable reconnection
reported by the operator did not create a USB connection event. Root USB ports
reported power enabled; authorization defaults enabled; Pi throttled=0x0.
These observations do not identify whether cable, connector or board firmware
is responsible and do not prove a physical power/data-path fault.

At explicit operator request the Pi was rebooted. Boot ID changed from
`c8edc063-9b39-4102-be6a-76bc954bf6da` to
`b767d27f-d5b1-4579-8c69-ed85b5fecb63`. It rejoined `hexapod-main-hub` at
192.168.1.21; the AP guard passed under service user and the existing firewall
was active after boot. This verifies the preferred profile survived **one**
reboot, superseding the earlier no-reboot-test status for AP persistence only.
Both motor bridges remained inactive; diagnostics unit static and drive base
unit absent. USB still showed root hubs only after reboot, so the hardware
lease/watchdog test remains unrun. No motor readiness or clock bound inferred.

Next: isolate USB detection before restarting the campaign (known-good data
cable/device/port, or separately authorized board reset/debug inspection).
Do not enable the rail or flash firmware merely to obtain a serial device.

#### Authorized Servo2040 debug reset and USB-register census

The operator then authorized resetting the Servo2040 through the existing
Pi GPIO SWD connection, with rail still OFF and robot supported. OpenOCD
0.11.0-g8e3c38f reached both RP2040 cores (DPIDR `0x0bc12477`, DLPIDR
`0x00000001` / `0x10000001`) using the validated chip4 GPIO25/24 mapping.
The staged command file contained `init; reset run; shutdown`, with all debug
listener ports disabled and **no erase/program/flash-write commands**.
The board still did not enumerate over USB after reset. The shutdown trace
contains a core1 incorrect-DLIPDR message; retain it rather than interpreting
reset as proof of every target state. No serial output/rail readback was possible.

Subsequent **read-only** register reads (no halt, reset or register write):

| RP2040 register | Address | Value |
| --- | --- | --- |
| USB MAIN_CTRL | 0x50110040 | 0x00000001 |
| USB SIE_CTRL | 0x5011004c | 0x20010000 |
| USB SIE_STATUS | 0x50110050 | 0x0000000d |
| USB MUXING | 0x50110074 | 0x00000009 |
| USB PWR | 0x50110078 | 0x0000000c |

The controller is enabled in device mode, its pull-up enable is set and its
mux selects the PHY/soft connection. VBUS detection is **software-overridden**;
do not claim `VBUS_DETECTED` proves voltage at the USB connector. Definitions
checked against the local Pico SDK and
[RP2040 datasheet](https://datasheets.raspberrypi.com/rp2040/rp2040-datasheet.pdf).
This rejects the narrow hypothesis that USB was simply never enabled, but
does not prove cable/connector/PHY integrity, physical board identity, USB
clock correctness or successful enumeration. No line-state electrical diagnosis
is made from the raw status field alone.

Both bridges remain inactive and no target, enable or relay command was sent.
Debug process exited, no debug listener left running. Pi SWD pins were returned
to input after the census. Raw reset/read configuration and logs are retained
under ignored `hexapod-pi-bridge/captures/servo2040-reset-20261014-01/`.
Next is a known-good USB data-path/device/port comparison, not reflashing or
loosening the rail-off preflight. Live async qualification remains blocked.

## Native body-IMU / velocity / odometry shadow follow-up — 2026-10-14

A separate C++ receive-only Yahboom producer and authenticated server reader
now exist on HXI2/9876. They retain the legacy Python diagnostics but do not
reuse its JSON protocol or unauthenticated display UDP for control. Explicit
mount/bias/convention assertions permit body-gyro and relative attitude in
runtime **shadow copies**, including the planar-flow candidate and segmented
relative-position checks. The actual estimator/IMU, safety and navigation are
unchanged. No live Pi, robot, firmware, settings, service or key work occurred.
Physical velocity aiding remains blocked pending timing/calibration qualification
and a wider continuous estimator/covariance policy; no physical acceptance is
implied by software PTY/TLS/replay tests.

[Current campaign and remaining work](STATE_ESTIMATION_FUSION_CAMPAIGN.md)
and [server flags](../hexapod-server/README.md#authenticated-body-imu-and-relative-odometry-shadow-opt-in).

## Explicit report-rate trial software — 2026-10-22

The practical fusion cadence screen found that the recorded approximately
25 Hz raw IMU cadence leaves freshness gaps. The documented 100 Hz report rate
is a candidate, not yet a physical result. The user approved software
preparation; physical work remains deferred.

`hexapod-yahboom-rate` is a separate C++ bench writer, default preview-only.
An explicitly authorized execution records the valid four-channel baseline,
one allowlisted `0x60` command, transition and after stream in two new private
files. The production producer and its service remain receive-only. CH340
identity, serial locking, healthy baseline and evidence-file checks precede
the only command. There is no retry, reset, algorithm change, automatic
restoration or control-authority change.

An offline analyzer independently checks raw capture integrity and recomputes
each channel's receipt cadence, same-time batching, interval percentiles and
maximum silence. It also supports ordinary native C++ receive-only captures
for a later restart check without reapplying the rate. Historical Python
captures remain in their original format and use their existing audit; no
capture was converted, edited or relabelled.

All **53 Pi-bridge CTests pass**. New tests cover all 91 legal command rates,
invalid/missing consent, wrong device paths, missing/locked/evidence failures,
changed and ignored requests, batched/fragmented/diagnostic streams, stale or
corrupt baselines, invalid/missing after data, interruption/disconnection with
no reissue, and schema/checksum/statistics mutations. ASan/UBSan pass the new
unit and integration tests; no physical device is involved. Final JUnit:
`/var/tmp/yahboom-rate-bridge-final-20261022.xml`.

Later physical work must measure actual per-channel rates and gaps under
host load, reconnect behaviour and separately approved restart persistence.
Neither host-write success nor a matching observed cadence is module readback,
internal sampling-frequency evidence or a native fusion pass. No hardware,
service, module setting, calibration, frozen fusion artifact or robot-control
default was changed in this batch.

[Build, preview, audit and later trial procedure](../hexapod-pi-bridge/README.md#explicit-yahboom-report-rate-trial)
and [practical campaign scope](PRACTICAL_FUSION_DELIVERY_PLAN.md#832-imu-output-rate-software-preparation--2026-10-22).

## Shared configuration and diagnostic batches — 2026-10-22

The user authorized completing subsequent software batches. Physical work
remains deferred. The extension deliberately separates ordinary settings from
calibration and recovery, rather than exposing every protocol opcode.

| Batch | Result |
|---|---|
| C1 Shared configuration/evidence transport | Implemented; old rate entry point preserves flags/schema and remains rate-only |
| C2 Explicit 6/9 algorithm requests | Implemented; one setting per trial, separate module-family/heading assertions, no claimed mode readback |
| C3 Firmware query and raw-reply audit | Implemented; one query, stale-prefix exclusion, missing/corrupt/conflicting handling, no unrelated-setting inference |
| C4 Packaging/regression checks | All 55 Pi-bridge CTests pass; native install includes the tool but no service invokes it; ASan/UBSan pass six integration tests |
| Separate calibration work | Existing magnetic-start workflow retained; gyro/accelerometer procedure not added to ordinary config; physical calibration remains separately supervised |
| Temperature/reset | Not exposed: unresolved temperature-command ambiguities and no coefficient backup/restore make guessed writes inappropriate |
| Unsupported settings | Baud, arbitrary scaling and hardware sensor ranges are not present in the audited serial protocol |

New executable: `hexapod-yahboom-config`. Preview/capabilities need no device;
an explicitly executed operation reserves two private evidence files, locks the
reviewed CH340 device, requires healthy raw/quaternion/Euler reports, and sends
one allowlisted request. Barometer is optional in this new schema for 9-axis
hardware; the existing rate-only schema retains its four-channel requirement.
The module-family flags are user assertions, not device-identification proof.

`analyze_yahboom_configuration.py` shares the strict raw/checksum/cadence audit
with the original rate analyzer. It verifies the selected operation, exact
command, module/heading assertions and complete-stream version evidence.
Algorithm/rate remain `requested_unconfirmed` even with invented `0x81` replies.
Version evidence has no nonce/acquisition timestamp, is not authenticated and
does not reveal the active algorithm or calibration state. A header received
before the query is not freshened by a later tail. A buffered packet first
received after the query still cannot be proved newly acquired.

Evidence: `/var/tmp/yahboom-configuration-bridge-final-20261022.xml` (55 CTests).
The new C++ command/reply contract has 19 checks; the configuration integration
suite has six test methods covering both algorithms, all legal rate encodings,
ignored mode changes, false acknowledgements, optional barometer, schema/raw
mutations, query failures and aborts without reissue. ASan/UBSan instrumented
the shared bench transport, decoder and raw capture code; the separate replay
binary used by the tests was not instrumented.
ASan/UBSan also pass all 19 C++ command/reply contract checks. The selected
source/binary and JUnit digests, scope and negative authority fields are recorded
in `testing-baselines/hardware/yahboom-configuration-software-preparation-2026-10-22.json`;
this is preparation evidence, not a qualification or complete build archive.

No Pi access, setting/query transmission, calibration, firmware, motor/relay,
service/default or frozen fusion change was made. Physical rate/persistence,
heading/mode behaviour and native sensor qualification remain open. The next
ordinary-settings step is the separately approved hardware trial, not guessing
temperature/reset commands or making the receive-only service writable.

[Build, previews and later operator workflow](../hexapod-pi-bridge/README.md#explicit-yahboom-configuration-and-firmware-query).

## Native readiness software: rate / pipeline / intervals / calibration — 2026-10-22

The next four software-preparation batches are implemented; physical work
remains deferred. The prospective scope and separate qualification boundaries
are recorded in practical plan §§8.34–8.35.

* A strict, explicit 100 Hz **receipt** profile reports requested versus observed
  per-channel cadence, gaps, batching and end-stream health. It never treats
  the request as readback. Mixed rate trials use only the validated declared
  after window; algorithm/version evidence cannot establish an active rate.
* A local end-to-end native-reader/TLS/actual-server replay covers normal input,
  encrypted-link delay, bursts, corruption, independent raw-channel expiry,
  recovery, CPU load and source shutdown. It confirms the current latest cache
  coalesces observations; it does not establish lossless fusion input. The
  native input guard remains 50 ms even when the observation view is fresh to
  200 ms. Out-of-contract ages remain in the report.
* Native interval input preparation binds raw views/IDs and retains whole
  uncertain exposure intervals with conditional deterministic error enclosures.
  It does not infer acquisition timing from USB cadence, rotate/retime raw
  values, convert beam range into chassis height, or publish an estimator.
* A separate C++ calibration **preview** covers start-only gyro/accelerometer
  and magnetic procedures and a pure offline reply-status oracle. It cannot
  open a device or execute; clear/reset/temperature remain unavailable. Existing
  Windows magnetic tooling is preserved.

The recorded synthetic replay tests observation/fault handling, not native
sensor performance or 95% coverage. Real acquisition/error/mount/motion-bound
evidence, estimator/event-history integration and physical rate/persistence
checks remain open. No physical IMU, service, motor/relay, firmware, production
default or frozen model was changed.

The selected source/raw/report/JUnit snapshot is retained as
`testing-baselines/hardware/practical-native-readiness-evidence-2026-10-22.tar.gz`;
SHA-256 `ae7146ff1d271b211f94e37f43b239e1a2a681d96435f8e7a6157a9641793fd8`.
It contains the documentation before this archive annotation, no credentials,
and binary digests rather than binaries; it is not a complete build archive.

[Profile and calibration commands](../hexapod-pi-bridge/README.md#receipt-rate-profiles-diagnostic-only)
and [replay / native interval API](../hexapod-server/README.md#native-100-hz-replay-and-interval-preparation).

## Conditional native history / geometry integration — 2026-10-22

Practical plan §§8.36–8.37 now record the next implemented software batches:
bounded role-separated history, conditional interval-native geometry and an
explicit source-view observation session using the existing worker. Neither
overlapping timestamps nor repeated cache values become invented new samples.
Source faults fence a cached result immediately; gaps, bounded retention and
pressure remain visible. No normal-runtime source selector or hardware changed.

The 33 focused server tests and four new ASan/UBSan suites pass. A ten-minute
event-time replay is synthetic, not a physical soak. Geometry requires reviewed
ray/surface and raw-flow-unit models, mounts, whole-span timing/error bounds and
vertical-motion bounds; an acoustic first return is not assumed to be a central
ray and an unknown vertical speed is not zero. Current models are declared
fixtures only. Gravity-aware native vertical estimation, continuous confidence
and physical qualification remain open, with P7 still deferred.

[Native history/geometry API and tests](../hexapod-server/README.md#conditional-native-history-and-geometry-software-only).

## Native vertical-state software continuation — 2026-10-22

Practical plan §§8.38–8.39 now records independently usable height, explicit
gravity/bias/IMU-offset acceleration, bounded vertical-state replay and its
integration with flow in an observation-only worker. No sensor setting, Pi,
service, hardware, production source or control authority changed.

The declared-model wider-error development case improves from 20.33 mm height /
45.75 mm/s planar RMS error **upper bounds** to 8.82 mm / 27.62 mm/s, through
directional rotation bounds, a valid height-pair speed constraint and correlated
whole-exposure height integration—not smaller
sensor errors. These are not point-estimate RMSE or confidence qualification.
The synthetic 25 Hz diagnostic and two reversal cases are retained separately
from earlier frozen cadence failures. An unmodelled 0.05 m/s flow bias remains
outside the predicted bounds, with no claim it is reliably detected.

38 focused tests plus a separate 600-second event-time replay pass; the latter
is not a physical soak. N7's strict preflight explicitly leaves qualification
and all authority flags false, and N8 app rollout remains gated. Physical timing,
mount/reference, error, range-beam/surface and flow-unit evidence is still needed
later; actual sensor/robot work stays deferred.

[Native vertical observer and offline preflight](../hexapod-server/README.md#conditional-native-vertical-state-observer-software-only).

## Independent arrival-time development continuation — 2026-10-22

Practical plan §8.40 records a separate C++ forward generator and strict
development scorer. Staggered arrivals exposed missing startup acceleration
support and exhaustion of the per-arrival proof buffer; fixed 10 ms analysis
and current-tail replacement address this without changing evidence ages or
history budgets. A broader development screen also found two wider-error
height-usefulness misses; a twelve-direction outer set now passes 92/92
development cases and 42 focused tests including the long replay.
These are software-only results. No Pi service, IMU setting, physical capture,
native qualification, live source or control authority changed.

## Expanded software freeze and paced-worker correction — 2026-10-22

Practical plan §8.41 adds independently generated compound rotations,
persistent mount/reference/gravity errors, delayed delivery and complete
original-input/source tracing. A real paced-worker availability miss (218/300
flow) is corrected by exact unchanged-prefix/checkpoint reuse (299/300, 3 ms
queue-plus-compute p99 upper bin); bounds and ages are unchanged and cached
results agree bit-for-bit with full replay. Four paced regimes, 92 expanded
development cases, 43 focused tests and the long event-time replay pass.

A new transitive source/binary freeze and one-launch registry are implemented.
The software evaluation stopped incomplete/unqualified after 1,007 trials: all
1,000 nominal cases pass, but wider trial 4 misses the unchanged 10 mm height
error-bound RMS gate at 10.350 mm, with full availability and containment.
All 1,007 captured scores were independently recomputed. No positive prefix is
an admission. Even a future complete pass grants only conditional
software-set qualification, not physical sensor/model/uncertainty or control
authority. Pi/USB/firmware/services/settings and physical work remain untouched.

## Conditional software-set qualification continuation — 2026-10-23

Practical plan §8.43 records denser common-kernel geometry, exact bounded
per-thread calculation reuse and a test-local tick/flow analysis scheduler.
Every packet is still admitted; admission-only work cannot renew an old
evaluation. 128 expanded development cases, 24 fixed error-edge probes, four
paced regimes, 44 focused tests, the default API's long replay and sanitizers
pass. A supplemental uninterrupted new-schedule screen is separate.

A new 4,000-trajectory freeze/evaluation stopped unqualified after 3,106 trials.
One wider changing-motion trial has height error-bound RMS 10.009526 mm against
10 mm, with full containment/availability and passing compute. The read-only
audit recomputed every score. The supplemental 600-second new-schedule replay
passes, but does not change the qualification decision. Its consumed seed range
cannot restart; both failed freezes are retained. The later result below does
not change this failure. No positive prefix qualifies a physical sensor or
grants control. No Pi, USB,
firmware, service, sensor-setting, power or motor operation occurred.

## Conditional component qualified; no physical promotion — 2026-10-23

Practical plan §§8.44–8.46 record a separate time-aligned 84-direction observer:
**4,000/4,000** new frozen trajectories pass all unchanged gates, with all raw
scores independently recomputed and integrity checked. This qualifies only
that **conditional software-set component**. Worst height error-bound RMS is
9.829 mm; no point/95%-confidence or native mounted-sensor claim is made.

The subsequent default-null observation API, actual server/runtime/UDP/visualiser
decoder and interval panel are built and software-tested. No source auto-start
or control feedback is added. Unknown/native profiles start no new worker.
Both applications build; 53 server / 21 visualiser tests and relevant sanitizers
pass. No Pi/USB/firmware/service/sensor-setting, relay, motor or physical test
occurred. Native timing/error/mount/flow-unit calibration and physical P7 remain
deferred; the robot is not admitted to drive using this observer.
