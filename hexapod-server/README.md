# hexapod-server

### Interval-IMU development study (test-local, not a runtime selector)

The physics COM acceleration is a world-mean over the **completed** physics
interval, expressed in endpoint body axes. It is not a point sample to hold
forward. Host IMU data and optional `imu_sampling` telemetry now label that
operator and its duration; unknown physical timing, gravity proxies and
nonzero-lever endpoint approximations stay distinct. No acquisition clock is
qualified by those tags.

`replay_practical_interval_imu` and `study_practical_interval_imu.py` provide a
separate, unqualified interval reconstruction and same-input comparator. They
retain joint sensor/persistent covariance, bounded chronological replay, true
completed-state time, explicit source epochs and clock domains. They cannot
select RobotRuntime control or inherit the point-profile V3/V5 certificates.

From `hexapod-server/`:

```bash
cmake --preset tests
cmake --build --preset tests --target test_practical_interval_imu replay_practical_interval_imu -j4
ctest --preset tests -R '^practical_interval_(imu|study)$' --output-on-failure
```

See the [operator findings, evidence and next batches](../docs/PRACTICAL_INTERVAL_IMU_INTEGRATION.md)
for capture/generate/compare commands. Qualification is not launched by these
tools; optional noisy bundles are development data, not independent coverage
admission. The qualified point estimator and production defaults are unchanged.

### Statistical simulation consumer (default-off C++ API)

`ControlConfig::probabilistic_control` can select height, planar velocity and/or
tilt from the owned observer for a declared synthetic simulator. This is separate
from the observation-only replay CLI. It is not a hardware driving option.

The caller must provide an in-simulation packet producer whose
`supportsSimulationControl()` returns true, the exact
`probabilistic_control::qualifiedSyntheticModel()` in both observer and consumer
settings, the matching declared synthetic profile, output booleans, velocity
frame (`World` or `Body`), `world_from_local_yaw_rad` and `ground_world_z_m`.
Tilt additionally requires `tilt99_observation=true`. V3/V5 result records and
unchanged estimator/projection sources are checked at build configuration; a
changed pin disables this consumer without disabling the default server.

The control policy uses the selected statistical mean, never a hard-bound
midpoint. It preserves world vertical velocity while mapping planar velocity
into the controller frame, retains yaw, and records the original evidence time.
It needs three distinct useful observations to recover (configurable 2–100).
Missing selected outputs, stale evidence, clock/epoch faults or bus loss invalidate
the selected estimate; there is no silent fallback to the old estimator. Control
and safety independently recheck the original evidence expiry even if the worker
stops. Raw/base tilt, low height and high speed still contribute to safety checks;
raw gyro, contacts and power remain independent.

File replay cannot drive this consumer. The physics bridge's IMU acceleration
is interval-averaged, not automatically compatible with the qualified point-IMU
profile; do not relabel it as a qualified point sensor. No physical adapter,
global control admission or deferred load/soak pass is implied.

Focused checks, from `hexapod-server/`:

```bash
cmake --preset tests
cmake --build --preset tests --target test_probabilistic_control test_probabilistic_observer -j4
ctest --preset tests -R '^probabilistic_(control|observer)$' --output-on-failure
```

### Probabilistic fusion observation (software only)

RobotRuntime has a default-off C++ API hook through
`ControlConfig::probabilistic_observation` and `probabilistic_input`. It reuses
the bounded asynchronous candidate worker for explicitly declared synthetic
packets; it does not read hardware, replace the active estimate or grant control.
The separate telemetry field and visualiser panel are named
`probabilistic_observation` / **Probabilistic fusion (observe only)**.
No live sensor adapter is enabled. Input queue loss must be reported explicitly;
bus/source loss requires a new-epoch reset. Approximate covariance is unqualified.

An additional default-off `--probabilistic-observe-tilt99` flag (requires the
public replay option) includes an optional `tilt99` observation in this same
packet/panel. It labels nominal 99% Gaussian confidence explicitly; it is not
certified actual 99% coverage or runtime/control admission. The V5 synthetic
tilt statistical component passed a separate frozen 200-trial evaluation; old
combined failures remain recorded. No qualification flag is promoted by CLI use.

Focused checks, from `hexapod-server/`:

```bash
cmake --preset tests
cmake --build --preset tests --target test_probabilistic_observer test_practical_probabilistic_worker -j4
ctest --preset tests -R '^(probabilistic_observer|practical_probabilistic_worker)$' --output-on-failure
```

These are small engineering checks, not the deferred qualification campaign.
The prospective v3 height/velocity qualification runner enforces 200 total trials,
allocated 67/67/66 across the existing three regimes. The earlier v2 full-profile
run remains failed on tilt coverage. A fresh v3 200-trial run passed the
height/velocity statistical component; full software admission and tilt
qualification remain incomplete. No qualification is triggered by observation.

For an inspectable replay, run from the repository root after building the
server and visualiser. Both output directories below must be new:

```bash
python3 hexapod-server/tools/generate_practical_probabilistic_trial.py \
  --scenario changing_velocity --seed 2026110308 --delivery ordered \
  --output-dir /var/tmp/my-fusion-observation-input
hexapod-server/build-tests/hexapod-server --config hexapod-server/config.sim.txt \
  --console-only --command-disable --telemetry-enable \
  --probabilistic-observe-replay /var/tmp/my-fusion-observation-input/inputs.json
# In another terminal:
hexapod-opengl-visualiser/build/hexapod-opengl-visualiser \
  --observe-only --probabilistic-panel
```

Only the public `inputs.json` is read, not references or scorer metadata. A
single timestamp translation preserves acquisition/exposure/delivery differences
in the server clock; original input identity/start/SHA-256 are logged. Mount
axes and shared noise metadata are validated, and the same prospective 1.7x
persistent/shared and sqrt(2) range-white envelope as the frozen candidate is
used without looking at the hidden regime. Replay is independent of the robot
shown in simulation. It runs once (12 s), then invalidates observation; Ctrl+C
stops the server. It cannot be used with serial/physics-sim modes or sensor options.
Missing input, duplicate fields/IDs, unsupported frames/mounts, future-invalid
times, >8 MiB files, >4096 packets and >64 due-packet backlogs fail closed.

For the separate **unqualified completed-interval** profile, use an interval
study's public `inputs.json` and explicitly add `--probabilistic-observe-interval`:

```bash
# Repository root; use a previously generated interval bundle, not point inputs.
hexapod-server/build-tests/hexapod-server --config hexapod-server/config.sim.txt \
  --console-only --command-disable --telemetry-enable \
  --probabilistic-observe-replay /var/tmp/my-interval-bundle/inputs.json \
  --probabilistic-observe-interval --probabilistic-observe-tilt99
```

The existing observe-only visualiser panel labels this as a completed-interval
state, not a current prediction or qualified point component. `completed_at_query`
means complete at the requested acquisition endpoint; the later display keeps
the actual estimate time and original expiry. There is no future prediction,
real sensor adapter, interval control selector or automatic point/interval switch.
The strict interval schema has a 32 MiB / 10,000-event / 4,000-query limit, 5 ms
cadence, at most 20 s, and the same 64-due-packet backlog fence. It runs once.
References are never loaded. Its uncertainty remains unqualified, independently
of old point-profile V3/V5 results. See
[the interval report](../docs/PRACTICAL_INTERVAL_IMU_INTEGRATION.md).

To use the fixed collection policy from the completed-endpoint statistical study,
add `--probabilistic-observe-collect-20ms` to that **interval** replay command.
The option requires both `--probabilistic-observe-interval` and an explicit public
replay; it is rejected before transport initialization otherwise. It is not an
adjustable noise, latency or control-admission setting.

The observer holds each endpoint until its 20 ms cutoff, excludes future
acquisitions, and retains the actual estimate/acquisition times and original
50 ms expiry. Processing may start after the cutoff on a late host tick; actual
completion/consumption still count toward the deadline. Source delays above
20 ms, missing due IMU endpoints, post-cutoff packets (including duplicate
deliveries), clock/source changes or bounded-queue loss require a new epoch.
Telemetry and the viewer distinguish fixed collection from the existing
variable-lag mode using `collection_allowance_us`, `data_ready_us` and
`max_assimilated_end_us`. No active estimate, targets, safety thresholds,
qualification flags or physical source are enabled. The original default
variable-lag mode and its late-input revisions are unchanged.

A bounded engineering comparison can use one archived public input and saved
candidate output; only the test harness reads the latter, never the server:

```bash
# Repository root; development equivalence, NOT another qualification run.
hexapod-server/build-tests/test_practical_interval_integration \
  --collected-equivalence /path/to/inputs.json /path/to/candidate.jsonl
```

An API-only **native IMU tap** is also available in
`observation/physics_interval_source.hpp`. Before `PhysicsSimBridge::init`, supply
a registered `ISimulationRuntimeClock`, a 5 ms bus period, and attach a
`PhysicsIntervalInputSource` using `setIntervalObservationSource`. Explicitly
start a strictly increasing source epoch. Give the same clock and source/settings
to `RobotRuntime` for observation. No CLI/TOML option or physical adapter is added.

The source reads only native endpoint attitude, body gyro, COM interval-specific
force, gravity, sequence and acquisition metadata—not true height, velocity,
contacts or commanded joints. The first complete interval seeds endpoint context
without inventing an earlier increment. Later intervals must be contiguous.
Initial native yaw defines the local heading gauge; body gyro/force axes stay
unchanged. Declared gravity must match the simulator (normally 9.81, **not** an
automatic reuse of the analytic qualification's 9.80665). Values are ideal native
simulation observations, not noisy physical sensor readings or newly qualified
uncertainty. The source reports `supportsSimulationControl()==false`.

The two-argument source constructor emits **IMU only**, keeping height/velocity
unavailable. The explicit third argument `true` enables the full native source:
step-identified mounted sonar (10 Hz) plus unquantised 20 ms optical exposures
accumulated from actual physics substep endpoints (50 Hz). Immutable mounts come
from the declared model. Separate versioned packets retain native step, boot ID,
generation and acquisition/exposure bounds; old receipt-age/endpoint-rate RPCs
remain unchanged and are never retagged as these measurements. Full acquisition
requires the matching new simulator. Bad/no-echo/dynamic-surface samples fence
this flat/static profile, not a guessed floor reading. Corrections, changed
configuration/stepping peer and incomplete intervals invalidate continuity.

Nonblocking ingestion is bounded to 64 messages. Queue/lock loss, changed
identity, gaps, wrong source/operator/domain/gravity, clock reconfiguration,
bridge errors and teardown latch source loss; no automatic restart. Exact
duplicates do not renew freshness. The regular bridge/default runtime is
unchanged when no tap is attached.

Focused source checks and an optional short real-simulator smoke (repository
root; simulation only, no physical robot):

```bash
cd hexapod-server
cmake --preset tests
cmake --build --preset tests --target test_physics_interval_source -j4
ctest --preset tests -R '^physics_interval_source$' --output-on-failure
cd ..
source scripts/lib/pinocchio_env.sh
hexapod-server/build-tests/test_physics_interval_source --physics-smoke \
  "$PWD/hexapod-physics-sim/build/hexapod-physics-sim"
# Optional full acquisition + correction-generation fence, same 120-step smoke:
hexapod-server/build-tests/test_physics_interval_source --physics-sensors-smoke \
  "$PWD/hexapod-physics-sim/build/hexapod-physics-sim"
# Bounded 2 s stand + 2 s motion, not another qualification campaign:
hexapod-server/build-tests/test_physics_interval_source --physics-motion-smoke \
  "$PWD/hexapod-physics-sim/build/hexapod-physics-sim" transitions
# Also accepts turn or wave. Use the runtime-owned observer instead:
hexapod-server/build-tests/test_physics_interval_source --physics-runtime-smoke \
  "$PWD/hexapod-physics-sim/build/hexapod-physics-sim" transitions
# Test-only known-error probe, seed 1; NOT coverage qualification:
hexapod-server/build-tests/test_physics_interval_source --physics-noise-probe \
  "$PWD/hexapod-physics-sim/build/hexapod-physics-sim" transitions nominal
# Fixed remaining probes: turn persistent_shared_errors; wave twice_variance_range.
```

The smoke is 120 native steps (0.6 s simulated), not a qualification/soak.

Native recording/offline work (repository root; **software only**):

```bash
# Each capture needs a NEW directory; 2 s stand + 10 s scoring window.
hexapod-server/build-tests/test_physics_interval_source --capture-native \
  "$PWD/hexapod-physics-sim/build/hexapod-physics-sim" transitions /absolute/new/capture-directory
python3 hexapod-server/tools/native_interval_replay_campaign.py audit \
  --capture /absolute/capture-directory \
  --candidate "$PWD/hexapod-server/build-tests/replay_practical_interval_imu" \
  --out /absolute/new/audit-directory
```

The candidate reads `inputs.json` only. `references.json` and
`runtime-observations.json` belong to the scorer; do not feed scoring truth to
the estimator. The `freeze` / `run` commands in that tool enforce a single
checksum-bound 200-trial conditional campaign and refuse to restart it. The
2026-11-05 campaign is already completed; do **not** rerun it to obtain more
favourable results. All three marginal conditional gates passed; that does not
grant physical or general native control admission.

The **test executable only** also supports `--physics-active-probe SIM_EXE
CASE [height|velocity|tilt|all]` and `--physics-current-probe` with the same
arguments. These run explicit native feedback, not observation-only. The latter
requires a complete native current-endpoint watermark and makes no forecast;
it is not suitable for arbitrary delayed or physical sensor streams. Both keep
raw safety and original expiry. The 2026-11-05 native harness correction sends
yaw once, not through both the planar request and additive overlay. Earlier
nominal-command turn-pass claims are superseded. Separate default-off native PI
and exact-stance-end experiments pass sustained turns, WAVE, aggregate transition
translation and curves. The additional default-off spatial correction now passes
each translating transition segment. The separately selected yaw-normalisation
correction below now also passes both full transition directions. **These are
bounded development results, not admitted production modes.**
There is no normal-server CLI/TOML selector. See the
[conditional study and feedback results](../docs/PRACTICAL_INTERVAL_IMU_INTEGRATION.md#explicit-feedback-experiment-and-actual-remaining-admission-block).

The test-only motion cases also include `turn_reverse` and `curve`. To repeat the
bounded turn regression from the repository root (simulator already built):

```bash
source scripts/lib/pinocchio_env.sh
ctest --test-dir hexapod-server/build-tests -R '^physics_native_interval_feedback_' --output-on-failure
```

Those tests enforce the existing 50 mm turn-translation and 70% yaw-collection
limits as well as the native accuracy/availability/no-fault screen. They skip
with code 77 if frozen component evidence no longer matches; they are registered
when the local simulator executable exists at configuration time. They do not
rerun or extend the completed 200-trial uncertainty qualification.
For scorer-only diagnosis, `HEXAPOD_NATIVE_MOTION_TRACE=/new/path.jsonl` records
governed commands, body motion and per-leg planned/commanded/measured feet;
`tools/audit_native_motion_trace.py /new/path.jsonl` summarizes the trace. A trace
requests the full 2 s stand + 10 s motion screen and refuses an existing path.
The trace now labels the applied target from **two control frames earlier**:
this synchronous harness advances physics in `read()` before `write()` queues
the next target. Scoring current measured joints against the current generated
command is not an aligned actuator-lag measurement. Physical contact velocity
diagnostics are incoming/last-substep samples; the contact count is a bus-step
maximum, not proof of uninterrupted contact at every substep.

Set `HEXAPOD_NATIVE_WAVE_LANDING_ANCHOR_SCREEN=1` to opt in to the WAVE
touchdown-to-stance experiment in the native physics-sim route. It requires
simulated joint observations and geometric lift evidence before capturing
a horizontal landing anchor. See the
[touchdown-to-stance scorecard](../docs/LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#touchdown-to-stance-reference-test-2026-11-11)
for the ordinary and perturbed route results.

Set `HEXAPOD_NATIVE_WAVE_SWING_FEASIBILITY=1` to log the stance-exit forecast,
its error at release, and the predicted and actual swing slots. Set `=2` to
enable the rate-feasible path experiment on the same flat native physics-sim
route. See the
[rate-feasibility scorecard](../docs/LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#rate-feasible-swing-execution-2026-11-12).

With either feasibility mode, add `HEXAPOD_NATIVE_WAVE_EXCHANGE_PREVIEW=1`
to log the next two scheduled releases, the reach and joint travel of
their expected supports, and a shared candidate landing point for an
unloaded receiver. This read-only native simulation diagnostic emits
`wave_exchange_preview` JSON every 40 ms. It marks continuing contacts
with reach reserve and airborne receivers whose arrival is late or
unknown.
[Two-exchange scorecard](../docs/LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#two-exchange-support-preview-2026-11-12).

### Opt-in gait handoffs

Set `HEXAPOD_NATIVE_GAIT_HANDOFF_SCREEN=1` for the opt-in opening
TRIPOD swing, gait-specific transition timing, and observed lift
priority in native lockstep physics simulation. Use the existing
WAVE/RIPPLE interleave, receiving-support, landing-anchor, and
rate-feasible swing options documented above to reproduce the
nominal route from the repository root.

```bash
HEXAPOD_NATIVE_GAIT_HANDOFF_SCREEN=1 \
HEXAPOD_NATIVE_WAVE_INTERLEAVE_SCREEN=1 \
HEXAPOD_NATIVE_RIPPLE_INTERLEAVE_SCREEN=1 \
HEXAPOD_NATIVE_DELAYED_SWING_SCREEN=1 \
HEXAPOD_NATIVE_WAVE_RECEIVING_SUPPORT_SCREEN=1 \
HEXAPOD_NATIVE_WAVE_LIFT_PRIORITY_SCREEN=1 \
HEXAPOD_NATIVE_WAVE_LANDING_ANCHOR_SCREEN=1 \
HEXAPOD_NATIVE_WAVE_SWING_FEASIBILITY=2 \
scripts/run_physics_stack.sh --server-config hexapod-server/config.physics-sim-wsl.txt \
  --scenario hexapod-server/scenarios/05_long_walk_feasible_health.toml \
  --controller-optional
```

Enable `HEXAPOD_FOOTHOLD_REACH_TRACE=1` to compare
the observed normalized swing-phase rate from successive control
samples with the nominal swing duration.

Add `HEXAPOD_NATIVE_WAVE_SUPPORT_RETENTION=1` to screen support
retention before a predicted loss of the continuing stance during
native WAVE. This option requires the handoff and WAVE swing
feasibility options above. The exchange preview trace is optional.
[Gait handoff scorecard](../docs/LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#finite-opening-swing-and-gait-handoffs-2026-11-14).

Run the recorded timing suite from the repository root with Python 3.11
or later and the server and Pinocchio simulator built.

```bash
python3 scripts/qualify_gait_handoffs.py --output /tmp/hexapod-handoff-check
```

For the coordinated WAVE support tests, the campaign records the required
options for the height-rise, level, falling-height, and raised-support
cases. [WAVE swing execution campaign](../docs/PLAN_WAVE_SWING_EXECUTION.md#receiver-contention-and-standing-height-comparison)

Use `--tripod-group-return` with the measured-return settings to verify a
shared three-foot departure in the falling-height replay. Add
`--case wave-tripod-fall-5-early` for the earlier transition, or
`--case wave-tripod-fall-raised-r2` and `--case wave-tripod-fall-raised-l1`
to check loaded support on a raised platform during the group swing.
[TRIPOD group release](../docs/PLAN_WAVE_SWING_EXECUTION.md#resume-ordinary-tripod-from-measured-group-touchdown)
Use `--case wave-tripod-repeated-diagonal` for repeated handoffs with a
diagonal command, or `--case wave-tripod-stop-in-flight`,
`--case wave-tripod-stop-in-handback` and `--case wave-tripod-reverse-in-handback`
to check interruption and recovery.
[Changing commands during group return](../docs/PLAN_WAVE_SWING_EXECUTION.md#repeated-handoffs-under-changing-commands)
Use the same measured-return settings with
`--case wave-opening-stop-during-drain`,
`--case wave-opening-stop-during-height-hold` or
`--case wave-opening-reverse-during-height-hold` to check fresh support
when an incoming WAVE opening is interrupted.
[WAVE opening interruptions](../docs/PLAN_WAVE_SWING_EXECUTION.md#reacquire-wave-stance-after-a-stop-or-reversal)
The `--case double-exchange-yaw-ramp-contention` replay verifies two fitted TRIPOD returns.
[Yaw-ramp replay settings and qualification results](../docs/PLAN_WAVE_SWING_EXECUTION.md#two-fitted-returns-on-the-yaw-ramp-route)

Use a new output directory for each run. The runner selects the
simulation handoff experiment and uses the WSL physics configuration
in lockstep. It writes per-case and aggregate JSON with clearance,
loaded contact time, exchange speed and command-aligned progress.
Failed cases retain compressed controller and simulator logs. Use
`--extended` for neighboring timings and the stop–restart route,
`--case` for a single replay, or `--reference` to compare with the
handoff transfer corrections disabled. Use `--server` and `--sim`
to select alternate builds. Add `--unpaced` to screen without waiting
for wall-clock release times. The logical simulator step stays at 5 ms,
and the summary records the pacing mode. Confirm candidates in a paced replay.

Add `--release-clock` to test `HEXAPOD_NATIVE_WAVE_RELEASE_CLOCK=1`.
This default-off option keeps an eligible WAVE foot in stance when
the ordinary hold window ends with a negative support decision. Once
the live support check permits release, the foot starts a fresh
swing clock. The screen also covers some already-authorized short WAVE
releases and observed touchdowns just after the TRIPOD stance boundary.
It evaluates each early-stance touchdown anchor once and bounds the
horizontal correction. The two-exchange preview selects early WAVE lifts
when current support has reserve and a later receiver is beyond its joint
travel budget. After that release, the preview can assist further lifts
when it forecasts that the reserve will disappear at their release.
The JSON includes time held in stance, the first swing
command's support decision and phase, and the measured load at that
sample. [Release-clock scorecard](../docs/LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#late-receiver-and-touchdown-ownership-2026-11-16).

Add `--shared-landing` to run the separate simulation-only WAVE landing
transfer. It enables the experimental release clock, seeds an eligible
stance from the last issued joints, and settles toward the observed
landing in the existing stance latch. The foothold trace distinguishes
the last issued joints from the requested Cartesian target.
[Landing-transfer results](../docs/LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#shared-landing-reference-at-stance-entry-2026-11-16).

Add `--tripod-bounded-return` to screen the WAVE-to-TRIPOD support exchange.
It sets `HEXAPOD_NATIVE_TRIPOD_BOUNDED_RETURN=1` and requires the native gait
handoff screen, native simulation feedback and simulated joint observations.
The option defaults to off. A held foot gets a bounded return slot based
on joint travel and uses observed touchdown to retire its ground-height target.
Run the independent case from the repository root.

```bash
python3 scripts/qualify_gait_handoffs.py --case ripple-wave-65-early \
  --shared-landing --tripod-bounded-return --keep-traces \
  --output /tmp/hexapod-tripod-return-check
```

Use `--case double-exchange` in the same command with a new output
directory for two consecutive WAVE-to-TRIPOD exchanges in one run.
With `--tripod-bounded-return`, the case requires one extended slot,
manifold-free flight and loaded touchdown in each exchange. The original
clearance, progress and penetration checks still apply. Omitting the
bounded-return option runs the same commands for comparison.

For simulation experiments, pair `--wave-stance-reservation` with
`--wave-support-exchange`. The fitted executor keeps the three reserved
feet at ground-relative targets and checks their measured support
until two consecutive samples confirm a replacement triangle.
The option defaults to off. See the [WAVE swing campaign](../docs/PLAN_WAVE_SWING_EXECUTION.md)
for the yaw, diagonal and stop comparisons.

Add `--wave-support-backup` to prepare a reachable late-swing foot and
allow a verified backup triangle to take over during flight. With
`--wave-support-interval-continuation`, a loaded near-ground interval
can preserve the current swing for one sample while the endpoint
contact flag is absent. The returning foot and any new support
triangle still need fresh endpoint contact confirmation. After a measured
restart, the first departure with backup support enabled also needs the same
loaded stance triangle on two fresh samples. Add
`--wave-apex-search` to test a bounded increase in clearance for a
marginal fitted swing. These options are simulation experiments.

The simulation-only `--wave-vertical-departure` experiment fits a vertical
lift and the remaining swing inside the existing measured handoff slot.
It requires `--wave-support-backup`, `--measured-handoff` and `--wave-ascent-wait`.
Add `--wave-stance-handback` to compare a bounded vertical return to
stance when a prepared lift is deferred. Both options are opt-in.


Add `--wave-plant-timing audit` to record a free-joint response forecast
for a fitted world-frame departure or an inherited return. It uses
measured position and velocity and reports projected clearance, plane
arrival, and the time remaining for two contact samples. The experimental
`gate` setting feeds the forecast into these two ownership decisions.
Keep the live contact, load and support checks at release and touchdown.


Use `--wave-alternate-support audit` with `--wave-support-backup` to
report a second receiving triangle, the body shift needed to reach
the overlap with the primary, and whether its joint motion fits.
The `require` setting admits a staged release only after an alternate
excluding the limiting primary foot qualifies on two consecutive
matched samples. The body shift remains a planning proposal.


Add `--wave-prepare-entry-alternate` with `--wave-alternate-support require`
to test the body shift before WAVE books an exchange after TRIPOD. The
experiment holds issued stance, fits horizontal body travel with the
available height and joint reserve, and seeks measured ground with the
prospective receiver. Ordinary release still requires the live support
proof. This is an opt-in simulation screen.

With prepared alternate support and vertical departure enabled, add
`--wave-stance-load-feedback` to compare normal-load control in simulation.
It captures the measured receiver wrench, allocates it across the reserved
feet, and issues rate-limited height corrections. The existing handoff
requires two detached donor samples and still checks live support,
clearance, and touchdown inside its original deadline.

With that load feedback enabled, add `--wave-following-receivers` to prepare
the next booked WAVE departure from the feet that just finished a landing.
Before the booking's release time, two fresh measured samples of the primary
and planted alternate triangles allow a bounded preload. Release still
requires the alternate to exclude the current predicted limiter and the donor
to be physically separated. During the owned flight, a reserved foot that
stays within 1 mm of the plane remains in the existing one-interval support
bridge when a single raw impulse falls through the 1 N gate. This is an
opt-in simulation comparison.

With `--wave-support-backup`, add `--tripod-rebase-loaded-release` to
start a loaded ordinary TRIPOD or later WAVE swing at the last issued
horizontal foot position when the planned jump exceeds the swing height.
On that later WAVE entry, a planted foot keeps its issued horizontal
command instead of stepping farther than the swing is tall. An ordinary
TRIPOD stance step taller than the swing moves at the joint-rate limit
instead of in one sample. This
default-off experiment takes effect after a WAVE support reservation.
The qualifier also reports the first swing target's horizontal distance
and signed body-frame vertical change relative to the issued and measured
foot positions.

The yaw contention controls are `double-exchange-yaw-held-contention` and
`double-exchange-yaw-first-contention`. Use the recorded
[yaw replay options](../docs/PLAN_WAVE_SWING_EXECUTION.md#body-frame-travel-and-yaw-controls)
to run them alongside the original yaw ramp. With `--wave-motion-shadow`,
`result.json` reports `command_travel_audit` over matching controller and
simulator samples. Each walk command's direction follows the body orientation,
and the existing qualification gate still uses controller telemetry.

Add `--wave-sampled-flight-audit` with the coordinated WAVE exchange and
`--wave-ascent-wait`. A force-ready release check can produce a `sampled_wave_flight_audit`
record in `result.json` with the open-loop clearance and settling forecast.
The existing WAVE flight fitter still decides the release.

Add `--tripod-travel-audit` with `--tripod-bounded-return` to report
pre-release joint-travel forecasts for the first group after each
confirmed return. The report in `result.json` joins forecasts made at
least 25 or 75 ms before release to the subsequent issued joint path.
It measures time at the command-rate cap. It does not alter a release,
predict motor torque, or add a qualification gate.

For the default-off TRIPOD swing-entry experiment, add
`--tripod-issued-start --tripod-issued-start-at-ms 48560` to the
`double-exchange` replay. The experiment starts an authorized ordinary
swing at its last issued joint pose and fades the offset by the apex.
The time selects a single admission tick for the experiment; each
admitted swing continues the blend. Applying it to all releases, by
omitting the time, regressed the route and is not a recommended setting.

Add `--tripod-lift-first` to this scoped experiment to compare earlier
unloading against the original entry. It fades a below-nominal
gravity-up offset twice as fast as the horizontal offset, while keeping
the same starting command, apex and landing. This is a simulation
comparison; it does not change the default release policy.
The additional `--tripod-entry-phase-hold` comparison keeps the
scheduled ascent while the lift-first entry is active. It screens
early contact-driven phase jumps, leaving late touchdown handling intact.

Use `--tripod-flight-gated-touchdown` in place of the fixed phase
hold to require two consecutive clear samples before a seeded swing
can accept two descending contacts and latch touchdown. The ordinary
recovery and bounded late ground search remain. It is default-off.

For WAVE replacements, `--wave-slot-audit` records fitted time, executed
time, release load and physical swing clearance. The default-off
`--wave-slot-reservation` experiment lets the scheduler carry one
already-authorized fitted slot at a time in a WAVE bout entered from
TRIPOD. Existing support and recovery checks can revoke the slot.
`HEXAPOD_WAVE_SWING_EXECUTION=1` is a separate default-off controller. It
does not hold a WAVE foot in stance: that deadlock kept the first lift from
starting. When the joint-rate path is shorter than the slot, the ascent
command leads the schedule by the leftover servo budget and is back on the
schedule at touchdown. A path that does not fit the slot stays on the
schedule. It does not select the reservation flag.

Use `--wave-step-executor` to compare a simulation-only owner of one fitted
WAVE swing after TRIPOD. It starts from the last issued joints, keeps its
clock across gait requests, and requires fresh flight and touchdown samples.
It can search down within the existing 14 mm touchdown bound during its
80 ms landing grace. The scorer records skipped windows, missed lift,
landing timeout, and interruption. Run it with the double-exchange flags
above. It is default-off and mutually exclusive with
`--wave-slot-reservation` and `--wave-swing-execution`. See the
[campaign results](../docs/PLAN_WAVE_SWING_EXECUTION.md#single-owner-executor-pilot-2026-11-24)
before comparing it with the timing-only screens.

Use `--case double-exchange-yaw-ramp` with the double-exchange flags
to spread the second WAVE entry's yaw-pose change over 200 ms. The
normal-height route, translation command and double-exchange gates
carry over. The progress scorer treats yaw-pose updates within a
continuous translation command as one interval.

Add `--wave-motion-shadow --keep-traces` to a WAVE handoff replay
to compare body paths before the command governor chooses the current
tick's motion. The result also compares WAVE bookings and WAVE/TRIPOD
releases against measured clearance and loaded touchdown. From the
repository root, run
`python3 scripts/analyze_wave_reach.py <case-directory> --rows`
to compare forecasts with the observed body pose and contact loads.
Use `python3 scripts/analyze_wave_reach.py --wave-entries <case-directory>`
on a retained TRIPOD-to-WAVE trace to check load acquisition, stance
tracking error and the feet that contributed to the entry speed gain.

Add `--wave-ascent-wait` to a simulation replay using
`--wave-support-exchange` to spend spare settling time on measured
flight confirmation and hand back the slot on loaded touchdown.
The option is off by default. The yaw-ramp evidence and remaining
qualification misses are recorded in the
[WAVE execution campaign](../docs/PLAN_WAVE_SWING_EXECUTION.md#use-spare-settling-time-for-lift-confirmation).

`--wave-load-transfer` is a separate simulation-only screen for the late
WAVE release from held stance. It starts preparation when the opposite
foot would complete the support polygon and the scheduled release is
unsafe. It guides that receiver toward its last observed support height.
Once the other feet can support the body, it can ease donor preload.
Two fresh samples with the donor unloaded and the measured support polygon
ready can reopen the release while there is time left. The usual gait phase
continues. Wait, release and skip events appear in the replay result.
See the [load transfer trials](../docs/PLAN_WAVE_SWING_EXECUTION.md#measured-load-transfer-at-the-release-decision-2026-11-25).

`--wave-support-exchange` selects the combined simulation pilot. It reserves
a receiving triangle, redistributes the stance targets within the existing
reach and touchdown bounds, and reserves time for load transfer, swing and
landing from a measured support forecast. A shorter grounded landing can
fit when the nominal one is out of reach. When this swing overlaps the
next donor's release, the pilot compares feasible trajectories by the
support they could leave for that release. The pilot checks the booked
group on fresh contact samples and refits from the last issued joint
targets. A deferred release is evaluated again after touchdown if its
swing window is still open. A booked donor keeps its stance target
continuous through nominal phase wrap. Use this flag on its own among
the WAVE timing experiments.

The simulation-only `--contact-wave-fallback` experiment stays in WAVE when a
WAVE-to-TRIPOD request arrives. It brakes and retains stance while an
owned swing finishes, then looks for fresh measured support before
continuing at reduced demand. The qualifier scores continuation
separately from the requested TRIPOD gait. Use it with `--wave-support-exchange`.

Use `--case wave-tripod-owned-steps --contact-wave-owned-steps` with both
fallback and support exchange to isolate two vertical lifts after the first
deferred TRIPOD request. The probe holds planar and yaw demand while a single
owner waits for collision-sphere clearance and loaded touchdown from the
same physics sample. Use a matched physics simulator and server with the
built-in flat scene. The
`serial_wave_lifts` report checks the raw load at release and landing and
checks for competing departures. This focused case reports its own pass
status and retains the route verdict with the requested gait and progress
checks.
The same probe is available as `wave-tripod-owned-steps-5-early` and
`wave-tripod-owned-steps-5-late`. These move only the WAVE-to-TRIPOD
request by one 5 ms control tick. Use the same flags and check each verdict separately.

On this simulation experiment branch, use the three owned-step cases
with `--pending-wave-capture --pending-wave-brake-only --wave-approach-brake`
to test arrival at a supported stop. Add `--wave-quiet-hold` to hold
the last issued stance after admission. Include `--keep-traces` and
run `python3 scripts/score_wave_brake_stop.py <replay-output>` from
the repo root. It reports the original uninterrupted-brake verdict
and any fresh certificates reached later during the grounded hold.
The brake-only run does not exercise owned lift scoring.

Add `--wave-approach-plan-shadow` to compare fixed-stance braking with
a fitted lift and vertical return during the approach. The trace joins
the previous issued joints, current contact and load, and the remaining
scheduled slot. It reports which path fits and the binding constraint.
Use `--keep-traces` to inspect `wave_approach_plan_shadow` records in
`server.log.gz`. This option requires `--wave-approach-brake` and has no
command authority.

For the approach return experiment, add `--wave-owned-approach-return`
to the reacquired-lifts probe. It records the deadline when an ordinary
WAVE swing first issues. An already-airborne foot can receive an owned
return after two fresh clearance samples, with the standing feet following
the checked braking path. Arrival and two fresh loaded-contact samples
must fit within the inherited deadline. Read
`wave-approach-return-fit`, `wave-approach-return-start`, and
`wave-step-end` in retained traces. This is a simulation experiment.

For the owned lift probe, replace `--pending-wave-brake-only` with
`--wave-reacquired-lifts` and keep `--wave-quiet-hold`. Each departure
requires a fresh 80 ms all-planted support certificate and an unloaded
donor observed in two consecutive samples. The report independently
checks those conditions at every start, then scores physical clearance
and loaded touchdown for each owner.
Add `--wave-restore-lift-stance` to test a rate-bounded return toward
the first donor's pre-lift pose after confirmed touchdown. The return
requires loaded support from other feet and pauses when that support
is lost. The resulting held pose can earn the next 80 ms certificate.
A fixed-XY return can finish during descent once two fresh samples
confirm loaded touchdown on the same supporting triangle.
Add `--wave-grounded-reach` with `--wave-restore-lift-stance` to
test a small world-vertical body adjustment when measured reach
blocks the second release. A fresh load and reach certificate
still authorizes the next lift. Its receiver targets retain the
stance established by the adjustment.
Add `--wave-prepare-lift-support` to prepare an alternate when the first
support certificate has no unloaded donor. The probe can make bounded
body and preload adjustments while holding measured support. Each
triangle needs its own continuous load certificate, and the executor
prefers live endpoint contact before using its one-sample bridge.
Add `--wave-receiver-dwell` after that prepared first lift to test an
80 ms dwell on the next receiver triangle. During the dwell the other
feet stay in their issued stance within 1 mm of the plane. All six raw
contacts and two unloaded donor samples are required at release.
During the zero-demand approach, the focused report lists withheld
slots separately when raw load and issued stance confirm the hold.
Issued swings still use the clearance gate. The route report keeps
its scheduled-phase clearance score.

With `--wave-support-exchange`, `--measured-handoff` turns on the opt-in
live `MeasuredHandoffCoordinator` release gate
(`HEXAPOD_NATIVE_MEASURED_HANDOFF=1`). `--measured-handoff-shadow` logs the
same book/update decisions without gating release. Defaults stay off.

The simulation-only `--wave-exchange-reach-shift` screen adds a bounded
stance adjustment for a deferred exchange with little measured reach left.
Its swing fits allow settling time, and the descending target tracks the
observed ground height as the chassis moves. Use it with
`--wave-support-exchange` for an opt-in replay comparison.
With `--wave-exchange-reach-shift` and `--tripod-bounded-return`,
`--tripod-return-traction` screens excess stance drive and retains a
receiver request until the previous foot confirms ground contact.

With `--keep-traces`, the saved case directories can be passed to
`python3 scripts/analyze_wave_reach.py` from the repository root. It compares the predicted reach
with the measured pose, stance and normal load at the later release, including
the exact booked WAVE support group when the replay contains reservations.
[Measured reach audit](../docs/LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#reach-at-the-measured-release-2026-11-16).

`HEXAPOD_NATIVE_VELOCITY_ERROR_SCREEN=1` is a separate, **default-off development
screen**, not a production speed-controller setting. It adds unit-gain planar
command-minus-measured velocity correction only with fresh, enabled/applied
test-local native simulation feedback (velocity selected, three consistent
samples, native completed-state policy). Physical, point-profile and unavailable
observations cannot activate it. It does not change the estimator or its domain.
WAVE now passes the unchanged 70% translation screen, but transitions and curved
travel remain below 70%; do not enable it as a production default. The added
`physics_native_interval_velocity_feedback_wave` CTest explicitly selects this
screen. To reproduce its transition diagnosis from the repository root:

```bash
source scripts/lib/pinocchio_env.sh
HEXAPOD_NATIVE_VELOCITY_ERROR_SCREEN=1 \
  hexapod-server/build-tests/test_physics_interval_source --physics-current-probe \
  hexapod-physics-sim/build/hexapod-physics-sim transitions all
```

The earlier spherical-foot-height experiment was rejected and removed; it is
not an available runtime option. See the campaign's travel-accounting follow-up.

`HEXAPOD_NATIVE_MOTION_PI_SCREEN=1` selects the bounded test-local native PI
tracking prototype. It requires fresh applied native simulation velocity evidence
and simulated gyro, resets on lost authority/mode/epoch and command reversal,
and retains configured velocity/acceleration limits. It disables the older P-only
linear correction rather than stacking it. `HEXAPOD_EXACT_STANCE_END_SCREEN=1`
additionally uses the exact constant-planar-twist endpoint for simulated swing
start prediction. Both remain **off by default**, with no server TOML/CLI key or
hardware authority. The estimator and its frozen evidence are unchanged.

From the repository root, after building the tests and simulator:

```bash
source scripts/lib/pinocchio_env.sh
ctest --test-dir hexapod-server/build-tests -R '^physics_native_interval_pi_' --output-on-failure
```

These five tests explicitly select both experiments. Turn tests check 70% yaw
and 50 mm drift; WAVE/transitions check aggregate 70% translation; curves check
both translation and yaw. An aggregate transition pass is not a per-segment
qualification. The original `physics_native_interval_feedback_*` no-PI turn
screens remain failed against the corrected single command, not hidden.
The [current campaign](../docs/PRACTICAL_INTERVAL_IMU_INTEGRATION.md#single-command-accounting-and-bounded-tracking--2026-11-05)
records failed variants and remaining transition work.

`HEXAPOD_NATIVE_FOOT_TRACKING_SCREEN=1` is a further default-off native PI
companion. It uses the corrected motion for complete swing resolution and
refreshes a stale planted travel budget with the same speed-times-stance-duration
formula. Gait timing, support/recovery protection and geometric reach limits
are unchanged. Without an active eligible native PI tracker it has no effect.
It does not grant a production source capability or physical authority.

The five `physics_native_interval_foot_*` CTests explicitly select native PI,
the exact planar endpoint and this spatial companion. The transition test uses
`--physics-feedback-transition-translation-screen SIM_EXE transitions`: **each**
full forward/reverse/strafe segment must reach 70%, in addition to the existing
aggregate/accuracy/fault checks. Short yaw is still reported as failed, not
hidden by the translating segments. From the repository root:

```bash
source scripts/lib/pinocchio_env.sh
ctest --test-dir hexapod-server/build-tests -R '^physics_native_interval_foot_' --output-on-failure
```

The [spatial-transition record](../docs/PRACTICAL_INTERVAL_IMU_INTEGRATION.md#transition-spatial-consistency--2026-11-05)
includes the rejected full-PI cadence and touchdown-preservation experiments.
Those temporary selectors were removed; neither is an available option.

`HEXAPOD_NATIVE_YAW_NORMALIZATION_SCREEN=1` selects the corrected dimensionless
yaw demand in `GaitScheduler` only with native PI/foot selection and fresh
eligible native simulation feedback. The old expression mixed dimensionless
translation demand with `yaw_rate * radius / nominal_yaw_rate`, which has units
of length. The corrected yaw term is `yaw_rate / nominal_yaw_rate`. Physical foot
radius remains in the existing geometric twist field. Ordinary production
builders retain `LegacyRadiusWeighted` by default; no new TOML/CLI mode or
physical authority is added. The tested extra integral-timing loop was removed.

From the repository root:

```bash
source scripts/lib/pinocchio_env.sh
ctest --test-dir hexapod-server/build-tests -R '^physics_native_interval_yaw_units_' --output-on-failure
```

These six tests explicitly select corrected yaw units with the previously
screened native PI/exact-endpoint/spatial combination. The transition cases use
`--physics-feedback-transition-screen SIM_EXE transitions` or
`transitions_yaw_reverse`, checking **each** complete translating segment plus
both whole-profile and active-yaw-segment 70% gates. Neither score replaces the
other. Sustained turns retain the 50 mm drift gate; curves check translation and
yaw; WAVE checks translation. Old `physics_native_interval_foot_*` tests pin yaw
normalisation OFF to preserve their baseline selection. The completed 200-trial
conditional uncertainty study is not rerun or extended by these development
tests. See the [yaw-units result](../docs/PRACTICAL_INTERVAL_IMU_INTEGRATION.md#yaw-normalisation-root-cause--2026-11-05).

The original promotion review **does not pass**: the prospectively frozen
18-case matrix repeats a 69.77% short-strafe miss at noise seed 17, although all
source/bus/runtime and estimator-accuracy checks pass. Rejected endpoint/contact
experiments are archived, not enabled. That review did not launch qualification.

The subsequent `HEXAPOD_NATIVE_PI_COMPONENT_RESET_SCREEN=1` experiment resets
only the stopped/reversed planar integral component; the original whole-vector
dot product missed reverse-to-strafe transitions. Gains and limits are unchanged.
Both instantaneous and genuinely 5 ms old completed-state 24-case development
matrices pass. The separate one-shot 200-total 5 ms qualification completed on
2026-11-06: H 190/200, velocity and tilt 194/200 pass their marginal uncertainty
gates, but only 172/200 pass end-to-end motion/integrity. Speed-domain exits
and short reverse/strafe misses mean **promotion remains withheld**, with no
production/default change. The exact frozen candidate is archived; subsequent
controller experiments cannot inherit this result as an end-to-end admission.

The test harness now accepts
`--physics-promotion-screen SIM_EXE CASE NOISE_SEED COVERAGE_INDEX` with the same
explicit native selections. It scores the unchanged full behaviour windows and
records scorer-only means/covariances/truth at the preselected motion-frame
index (400..2400). Noise seeds must be positive 64-bit integers. Truth never
enters the source, estimator or controller.

`--physics-promotion-lag-screen SIM_EXE CASE NOISE_SEED COVERAGE_INDEX LAG_STEPS`
uses an actual prior completed snapshot (1 or 2 bus ticks), never a newly
computed value retagged as older. One tick is 5 ms; two ticks are diagnostic,
not admitted. The original estimate time bounds expiry and defines scoring
truth. The harness still waits for worker completion with virtual time paused,
so this is not qualification of real asynchronous scheduling.

Diagnostic only:
`--physics-feedback-components-screen SIM_EXE CASE NOISE_SEED COVERAGE_INDEX LAG_STEPS MASK`
keeps native velocity feedback enabled while isolating height/tilt consumption.
Masks 2/3/6/7 mean V, H+V, V+tilt, or H+V+tilt. Removed components retain the
existing simulated base state; this is causal diagnosis, not physical sensor
substitution. Promotion scoring requires mask 7. The separate default-off
`HEXAPOD_NATIVE_HEIGHT_RESPONSE_SCREEN=1` tests height-hold command smoothing
without changing the estimated state or uncertainty; it is explicitly excluded
from the frozen promotion profile.

The later `HEXAPOD_NATIVE_HEIGHT_REFERENCE_SCREEN=1` experiment transports
stored contact-height references by posterior correction minus observed heave.
It uses retained **synthetic base vertical velocity**, with exact completed-
time matches; this is not physical vertical-velocity qualification. It does not
change the posterior or safety. `--physics-coherent-lag-screen` has the same
arguments as the lag screen, but selects an actual cached base/joint/heading
sample at the completed query. Original timestamps/expiry are retained; current
raw gyro still supplies safety. Both are development-only and excluded from
the old promotion score.

`--physics-coherent-step-screen SIM_EXE CASE NOISE_SEED COVERAGE_INDEX LAG_STEPS`
accepts only `strafe_slow`, `strafe_reverse_slow`, `strafe`, `strafe_reverse`
(signed 0.03/0.06 m/s). Its ten-second step response is diagnostic, never the
short-transition gate. A nominal lateral inverse-response fit from complete
gait cycles is separately selectable with
`HEXAPOD_NATIVE_LATERAL_FEEDFORWARD_SCREEN=1`, coherent-policy only. It scales
the reference, not measured disturbances or feedback gains, and preserves all
existing command/safety limits. Its pilot is 12/13, with a transition-domain
failure, so it is not promotable. It is not a TOML mode, source capability or
physical admission. The promotion scorer rejects this selector and these step
cases. See [timing and response evidence](../docs/PRACTICAL_INTERVAL_IMU_INTEGRATION.md#coherent-completed-state-consumption-and-lateral-response--2026-11-06).

The follow-up default-off `HEXAPOD_NATIVE_LATERAL_INTEGRAL_SCREEN=1` removes
only lateral proportional feedback while retaining measured-error integral
correction and the frozen nominal feed-forward. It requires that feed-forward
and the coherent simulation policy; other policies are unchanged. The pilot
passes 13/13 and the original six-profile/four-seed development matrix passes
24/24. This is not physical or asynchronous timing admission.

The promotion tool now accepts the explicit, versioned
`--candidate coherent_lateral_integral_v1 --completed-lag-steps 1` on `freeze`.
It requires all four new selectors and coherent sampling together. The default
`baseline_v1` scorer still rejects them. Qualification requires an identical-
candidate passing development result, freezes at 200 total trials, and uses a
new seed namespace instead of regrading the failed original cohort. See the
[prospective scope](../docs/testing-baselines/gates/practical-native-coherent-integral-v1.json).
The completed new study is **199/200**, with all marginal uncertainty gates
passing but one late-strafe domain exit. It is not promotable. The contact-
phase experiment did not clear that exposed seed and is removed; physical and
normal-server authority remain unchanged.

Three genuine-flight touchdown handoff comparators failed the exposed seed
and were removed; `HEXAPOD_NATIVE_TOUCHDOWN_HANDOFF_SCREEN` is no longer
implemented. Archived selected results remain rejected by promotion scoring.
The next bounded check traces existing work/energy/contact statistics only;
see the [handoff development](../docs/PRACTICAL_INTERVAL_IMU_INTEGRATION.md#genuine-flight-touchdown-handoff--2026-11-06-development).

`HEXAPOD_NATIVE_GAIT_DEMAND_SCREEN=1` is a separate default-off development
comparator. It gives gait scheduling the last issued bounded native command
when its original source epoch/time still matches valid coherent simulation
evidence. It does not issue a second PI update, grant physical authority or
retune gait/solver limits. The preceding two promotion profiles reject its results;
see the [prospective scheduling test](../docs/PRACTICAL_INTERVAL_IMU_INTEGRATION.md#corrected-demand-scheduling--2026-11-06-prospective-development).
The explicit `coherent_gait_demand_v1` candidate passes 14/14 pilot and 24/24
development cases. Its separate capped 200-total study finishes **200/200**,
with H/V/tilt marginal containment 199/200, 200/200 and 199/200. This satisfies
the fixed-5-ms-lag declared simulation prerequisite, not asynchronous timing,
global uncertainty, normal-server or physical admission. Defaults remain off.

The separate `native_completed_base_cache` and `native_completed_control`
CTests cover the default-off API-only `ControlConfig::native_completed_control`
integration experiment. It requires an actual native source bound to the same
simulator bridge before transport opens; point/replay/physical sources remain
excluded. The consumer restores the exact cached base at the completed query,
retains current independent raw safety, and rejects age over 5 ms without
waiting, interpolation or expiry renewal. It has a distinct policy name and no
CLI/TOML selector. This engineering integration is not substituted into the
archived 200-trial qualification and does not inherit asynchronous or physical
admission. All defaults remain off.

The [native-fusion promotion plan](../docs/PLAN_NATIVE_FUSION_PROMOTION.md)
targets an explicit visual preview, then a physics-sim-only default. The
`native_completed_equivalence` CTest confirms the adapter agrees exactly with
the previous coherent probe on eight noisy input histories. Real wall timing
still blocks promotion: the current one-tick schedule has no expiry headroom.
`test_native_completed_control --wall-timing-bench` and
`--wall-timing-phased-bench` are short **diagnostic-only** scheduling experiments;
successful execution is not a timing admission or a normal-server opt-in.
The API-only coordinator also has a result-ready diagnostic,
`test_native_completed_control --wall-timing-ready-coordinator`. The outer
simulation scheduler may wait for the exact result, but the estimator and
controller do not wait. Live step-response timing still blocks promotion.

`tools/run_native_promotion_screen.py freeze --stage development` freezes a
24-case matrix (the original seed plus 2/17/73 across six profiles), candidate
hashes and output directory. `run` requires its manifest SHA-256 and refuses an
existing raw-results directory. Qualification freeze is capped at 200 total and
requires `--development-result` from an identical-candidate passing matrix; it
also requires the same `--completed-lag-steps` policy (0, 1 or 2). It cannot
bypass or overwrite the existing failed review. The read-only
`tools/audit_native_promotion_result.py --directory EVIDENCE_DIR --manifest-sha256 HASH`
checks raw/report consistency, recomputes the declared scores and exposes early
faults even when they prevented the selected coverage endpoint. It neither
chooses another endpoint nor grants admission. See
[promotion status](../docs/PRACTICAL_INTERVAL_IMU_INTEGRATION.md#promotion-work--prospective-software-gates-2026-11-05).

Native height/velocity can now be observed with the full source. The narrow
native combined-noise conditional component study passes; broader source/model
coverage and general runtime admission remain separate work. No production
driving permission or physical qualification is granted.
The optional diagnostic socket is separate from the base bus and has a bounded
20 ms request; logical simulation acquisition is not live wall-clock qualification.
See the [native-source follow-up](../docs/PRACTICAL_INTERVAL_IMU_INTEGRATION.md#native-sonar--accumulated-flow-follow-up-api-only).

The separate interval uncertainty study uses independent analytic forward
measurements, not the exposed development traces, the native IMU tap, or the
old point certificate. Its prospective component contract is
`docs/testing-baselines/gates/practical-interval-uncertainty-v1.json`.
From the repository root, after building `replay_practical_interval_imu`:

```bash
python3 hexapod-server/tools/practical_interval_qualification.py freeze \
  --launch-id my-interval-qualification \
  --artifact-dir /var/tmp/my-interval-qualification \
  --manifest /var/tmp/my-interval-qualification.manifest.json
python3 hexapod-server/tools/practical_interval_qualification.py run \
  --manifest /var/tmp/my-interval-qualification.manifest.json
python3 hexapod-server/tools/practical_interval_qualification.py score \
  --manifest /var/tmp/my-interval-qualification.manifest.json
```

The run is one-shot: 200 total independent trajectories across all three outputs
and three noise regimes, two execution workers, no failed-trial retry, and
exclusive artifact creation. `score` only reopens raw artifacts; it never
executes the candidate. It evaluates completed endpoints after a declared 20 ms
collection allowance while holding back future measurements. It does not test
current-time forecasts, certify unresolved native contact-impulse motion,
qualify the variable-lag live observer, or enable control. One frozen coverage
time per trajectory is selected before execution; correlated ticks are not
counted as independent trials. Old failed evaluations remain unchanged.

To diagnose the saved height result without executing any candidate or changing
qualification, use the read-only audit (repository root):

```bash
python3 hexapod-server/tools/audit_practical_interval_height.py \
  --artifact-dir /var/tmp/practical-interval-uncertainty-v1-200-20261104-01 \
  --manifest-sha256 d14d867a9b2f31b1c6d7cd3814267239d6a17f41efd5cc7e3a60c54f846c2110 \
  --output /var/tmp/my-interval-height-diagnosis.json
```

The output must be new and outside the frozen artifact directory. Source/binary
and raw-artifact checksums are checked; the report recomputes selected height
coverage, diagnostic standardized errors and binomial operating characteristics.
Path containment is descriptive, not extra independent evidence. This does not
retune uncertainty, qualify height, grant control or launch a follow-up study.

The separate **height-only confirmation** uses the identical frozen estimator
binary and model, with 200 fresh independent trajectories in heavier range noise
only. It does not replace the original three-regime result, qualify new velocity
or tilt components, or change runtime selection. Run only after approving the
separate one-shot budget (repository root):

```bash
python3 hexapod-server/tools/practical_interval_height_confirmation.py freeze \
  --launch-id my-height-confirmation \
  --artifact-dir /var/tmp/my-height-confirmation \
  --manifest /var/tmp/my-height-confirmation.manifest.json
python3 hexapod-server/tools/practical_interval_height_confirmation.py run \
  --manifest /var/tmp/my-height-confirmation.manifest.json
python3 hexapod-server/tools/practical_interval_height_confirmation.py score \
  --manifest /var/tmp/my-height-confirmation.manifest.json
```

Twenty motion cases and 20 coverage-time strata are balanced before execution.
The unchanged confidence rule requires at least 187/200 covered height endpoints,
plus all original accuracy, availability, integrity, timing and displacement
guards. There are no replacements, retries, early stopping or automatic follow-up
launches. `score` reopens saved outputs without executing the candidate. Every
global qualification/authority flag stays false, even if this narrow component
passes. See the [height follow-up](../docs/PRACTICAL_INTERVAL_IMU_INTEGRATION.md#height-follow-up--diagnosis-complete-preserve-the-estimator).

Optional bounded WSLg/OpenGL render check (same actual panel, hidden window,
no outgoing viewer commands, no hardware):

```bash
python3 hexapod-server/tools/check_probabilistic_observation_display.py \
  --inputs /var/tmp/my-fusion-observation-input/inputs.json \
  --output-dir /var/tmp/my-fusion-display-check
```

It saves `observation.ppm` plus logs and closes both children. The focused
`probabilistic_replay_launch` CTest covers real-server UDP publication during a
short two-CPU load; it is not a p99 performance or uncertainty qualification.
Add `--tilt99` to the render helper to include the new tilt panel fields, or
`--probabilistic-observe-tilt99` to the server command above for manual inspection.
The source remains public-packet replay only. Missing replay, duplicates,
incompatible modes and live sensor combinations are rejected before transport
setup. This opt-in changes neither active estimates nor joint targets. Stale,
source-lost, wrong-epoch and post-projection-deadline samples lose availability;
projection deadline misses are also included in the displayed counter.

### Closed-loop interval-aid development (software only)

Run from the repository root after building the simulator and server tests:

```bash
source scripts/lib/pinocchio_env.sh
cmake --build hexapod-server/build-tests --target test_native_set_control_physics audit_native_physics_domain -j4
export HEXAPOD_PHYSICS_SIM_EXE="$PWD/hexapod-physics-sim/build/hexapod-physics-sim"
hexapod-server/build-tests/test_native_set_control_physics --case all --duration 10
```

This starts private loopback-only physics children. It compares the existing
estimator with the simulation aid using an **interval oracle**, not the native
observer or real sensors. It uses fixed acquisition time, requires an explicit
body/world point-velocity frame, pins the existing gate file by SHA-256, and
never admits native control. The separate 70% delivery result is not hidden by
a mechanical-gate pass. The frozen observer's gentle-motion domain must be
checked before its real packet pipeline is connected to these trajectories.

`--case` accepts `stand`, `forward`, `reverse`, `slow`, `strafe`, `turn`, `wave`
or `all`; `--variant` accepts `baseline`, `interval` or `paired`. `--duration`
is simulated seconds, up to 60. For an explicit negative control:

```bash
hexapod-server/build-tests/test_native_set_control_physics --case stand --height-bias .02 --expect-bias-detection
```

That test succeeds only if the biased baseline fails the height-accuracy check
and the aided arm passes. The baseline's actual failed gate remains false in
JSON; this is not a nominal-estimator pass or sensor-fault detector.

Optional `--trace-prefix /var/tmp/native-c5-UNIQUE` writes per-arm plant truth
for offline sensor-model work and refuses existing files. Audit that capture:

```bash
hexapod-server/build-tests/audit_native_physics_domain --prefix /var/tmp/native-c5-UNIQUE-
```

Exit 1 means the captured kinematics rule out the frozen motion domain; exit 2
means malformed/missing input. A successful necessary audit is not proof of
calibration, interval containment, real scheduling or control qualification.
See [the campaign](../docs/NATIVE_FUSION_CONTROL_INTEGRATION.md).

### Gait sensor packets and exposure integration (development only)

From the repository root, after configuring the server test preset:

```bash
cmake --build hexapod-server/build-tests --target generate_native_gait_packets replay_native_gait_packets test_native_exposure_transport -j4
hexapod-server/build-tests/generate_native_gait_packets --self-test
hexapod-server/build-tests/test_native_exposure_transport
hexapod-server/build-tests/generate_native_gait_packets --batch /var/tmp/native-c5-UNIQUE- /var/tmp/NEW-gait-packets --development-only
hexapod-server/build-tests/replay_native_gait_packets --batch /var/tmp/NEW-gait-packets --development-only
```

The generator reads retained plant traces, not hardware. It refuses existing
output directories/files and creates separate sensor-packet and scorer-truth
JSONL files. A single trace can also be converted with
`generate_native_gait_packets TRACE PACKETS TRUTH --development-only`.
The reconstructed C2 trajectory is a declared synthetic model, not a claim
about unrecorded robot motion. Camera exposures are 20 ms; lever arms and
mounting rotations are included. Simulated step-averaged acceleration is not
relabelled as an instantaneous IMU sample. Numerical quadrature comparisons
are diagnostics, not certified integration error or physical calibration.

The replay uses the actual current observer with an explicit new development
motion contract. It is a **negative control for global bound widening**, not a
qualification scorer. It verifies source/geometry/contract identity and never
passes reference truth to the observer. Unavailable outputs are not containment
successes. Both tools report authority false and do not start the runtime.

The experimental exposure kernel is unselected by all apps and workers. Mean
velocity transport keeps the full bounded acquisition-time interval; integrated
camera geometry currently requires exact exposure endpoints and fails closed
otherwise. Its span inputs require genuine whole-span acceleration/geometry
enclosures, not point measurements or sampled extrema. See the campaign's
D2–D4 findings and remaining proof-producer work.

### Native fusion scenario preview

From the repository root:

```bash
scripts/run_physics_stack.sh \
  --server-config hexapod-server/config.physics-sim-wsl.txt \
  --scenario hexapod-server/scenarios/native_fusion_preview.toml \
  --controller-optional
```

Supported physics-sim scenarios default to lockstep and select the native
height, planar velocity and tilt controller bundle as a unit.
`--native-fusion lockstep` requests it explicitly and rejects incompatible
launches at startup. The scenario clock advances in 5 ms steps and
waits for the matching result. Slow steps slow the preview. A 250 ms watchdog
limits handoff acceptance. Targets retain the existing application order and estimate expiry.
The visualiser shows the policy and estimate age in **Native fusion (simulation)**.

`--native-fusion legacy` selects the previous scenario runner and estimator.
With the stack launcher, append `-- --native-fusion legacy`.

`--native-fusion pipelined` selects the real-time experiment. It consumes the
previous step's coherent estimate at exactly 5 ms of simulated age and reads
current raw data for safety. It never waits for the worker. Physics exchange and
target publication still have to fit the current 5 ms wall slot. A missed
handoff after startup stops the scenario. The [promotion plan](../docs/PLAN_NATIVE_FUSION_PROMOTION.md)
records the test results.

Both native simulation policies blend from the last walking joint target into
STAND over `Tuning.GaitTransitionBlendS`, with the existing servo limits and
safety gates. To reduce visualiser packet traffic when testing the pipeline,
add `--serve-preview-stride 3` before the launcher’s `--` separator. This
publishes scene frames at roughly 67 Hz during a 200 Hz simulation.

For a WAVE clearance comparison, set
`HEXAPOD_NATIVE_WAVE_VERTICAL_TIMING_SCREEN=1` when launching the nominal
scenario. This opt-in advances the vertical ascent in the native
simulation controller while retaining the planar and landing trajectories.
See the [stride and clearance measurements](../docs/LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#batch-a13--native-lockstep-stride-and-wave-liftoff-2026-11-08).

The native policies require loopback physics-sim, Pinocchio proximal with cap
24, 5 ms control loops and a motion-only scenario starting at 0 ms with intent
refresh. The scenario must pass strict validation and use `SAFE_IDLE`, `STAND`
or `WALK` on the 5 ms grid. Automatic selection reports the legacy policy at
startup for physics-sim scenarios outside those requirements. Navigation,
interactive control and hardware still use their existing launch paths.

### Native interval fusion: simulation control preparation

The set-valued native interval observer is observation-only by default. A C++ caller can explicitly
provide `ControlConfig::native_set_control` and `native_set_control_source` for
the **simulation-only** interval-aid experiment. It requires a pinned synthetic
context, explicitly declared frame/ground/acceleration bounds, and an opted-in
simulator bridge; real and asynchronous hardware bridges are rejected before
initialization. Defaults do not select or start an observer.

The experiment projects the existing estimate onto time-propagated marginal
height/velocity intervals. Separately enabled bounded planar prediction can
bridge an expired flow observation while current vertical/IMU support remains
fresh; it grows uncertainty, retains the old measurement identity, and never
renews the original observation's timestamps. It does not create position/heading, a posterior mean,
Gaussian covariance, physical calibration or a robust-control guarantee. Invalid
or expired evidence inhibits the selected path rather than silently reverting;
startup and safety recovery remain explicit. Observation-wire authority flags
remain false. See [the integration campaign](../docs/NATIVE_FUSION_CONTROL_INTEGRATION.md)
for tests, limitations and the remaining qualification work.

Linux host-side control process for the hexapod robot. It runs multi-loop control/safety logic against serial hardware or simulator backends (`sim`, `physics-sim`) and streams joint targets.

## Responsibilities

Physical IMU observation is a **separate opt-in process**,
`tools/observe_imu_server.py`, not a `RobotRuntime` input. It accepts mutually
authenticated, certificate-pinned sensor snapshots on TCP 9874 and publishes
local-only diagnostic packets to the visualiser. Run from repo root with
Python's standard library; all credential/CLI examples and age/clock semantics
are in [IMU_OBSERVATION_PROTOCOL.md](../docs/IMU_OBSERVATION_PROTOCOL.md).
The same doc includes hardware-free capture replay and optional `--shadow-jsonl`
gyro/gravity estimates in this separate process. `--shadow-mounting-quaternion
W X Y Z` supplies an assumed unit sensor-to-body rotation;
`--shadow-tilt-tau-s` defaults to 0.5 (0.01–60 s); both require shadow mode.
These estimates cannot enter the control estimator, gait, safety or navigation.
Actuator transport and `config.txt` defaults are unchanged. Pi tests are deferred;
recent readings remain unqualified for control.

Synthetic physics IMU gyro and bridge body angular rate now share a body-axis
contract, including the axial sign of the reflected sim/server mapping. Outbound
angular corrections use its inverse. The ideal acceleration model now includes
net chassis acceleration minus configured gravity, with tested rotational
sensor-offset support. The built-in sensor is at chassis COM; no physical
mounting is assumed. Measurements average a completed simulated command
interval, not network timing; snapshots and rejected steps cannot supply fresh
acceleration. Noise/bias/delay/independent cadence in live simulation remain
future work.
Physics protocol revision **2** requires rebuilding server and simulator
together; mixed handshake revisions are rejected. No sensor/control config
keys or physical-input activation were added.
[Frame equations and tests](../docs/REFERENCE_FRAMES.md#33-server-worldbody-velocity-conversion).

The new **host-only** timing harness models independently acquired 25 Hz samples
without changing the ideal live physics sensor. From repo root:
`python3 hexapod-server/tools/imu_timing_campaign.py --case stand --require-accuracy`.
Delay/jitter/dropout/restart profiles and seeded SI bias/noise are explicit
opt-ins; defaults are zero noise/bias/transit delay. `--output NEW_PATH` and
`--trace-output NEW_PATH` retain private, non-overwriting JSONL. The default
all-case run reports acceleration-induced false tilt; the dropout profile also
reports yaw lag.
`--require-accuracy` makes those diagnostic failures return 1. These shadow
results remain unqualified and outside control. [All options, clock boundaries
and reproducible campaign](../docs/IMU_OBSERVATION_PROTOCOL.md#host-only-analytic-timing-campaign).
Independent sensor timing/noise in **live** simulation remains future work.

The same runner now offers an isolated motion-aware experiment:
`python3 hexapod-server/tools/imu_timing_campaign.py --estimator motion-aware --motion-evidence fixture-velocity --case acceleration_stop --require-accuracy`
(repo root). It uses explicit **ideal auxiliary velocity-fixture evidence**,
not real odometry or robot commands, plus bounded-age gyro prediction. Missing
evidence does not imply stationary motion. All uncertainty parameters are
unqualified experimental assumptions, not measured sensor confidence. The
physical/TLS observer cannot activate it; baseline/live defaults are unchanged.
[Options, availability/noise limits and negative tests](../docs/IMU_OBSERVATION_PROTOCOL.md#motion-aware-candidate-explicit-auxiliary-input-not-a-physical-option).

For the separate sampled/noisy auxiliary experiment, from repo root:
`python3 hexapod-server/tools/imu_timing_campaign.py --estimator noise-aware --motion-evidence sampled-velocity --case smooth_acceleration --accel-noise-std-mps2 .05 --gyro-noise-std-radps .001 --seed 9 --require-accuracy`.
This smooths correction instead of directly projecting every noisy reading,
and waits for delivered velocity endpoints around each IMU timestamp. Actual
generated noise and assumed noise are separate options. Prediction age and
availability limits remain; abrupt acceleration violates the differentiation
model and keeps its diagnostic red. [All settings and limitations](../docs/IMU_OBSERVATION_PROTOCOL.md#noise-aware-candidate-sampled-delayed-velocity).

An additional test-local branch is selected with
`python3 hexapod-server/tools/imu_timing_campaign.py --estimator direct-velocity --motion-evidence point-velocity --case rotating_translation --sensor-point-body-m .05 0 0 --require-accuracy`.
It uses independent sampled world-frame velocity at the IMU point, fixed-lag
acquisition-time replay, an assumed error-state covariance and explicit bias
states. It does not differentiate auxiliary velocity and cannot run on physical
IMU data or the control path. The analytic velocity source is **not odometry**;
dynamic gaps greatly reduce estimate availability, while heading bias and
already-accelerating startup remain red. For a versioned, truth-free synthetic
measurement replay, run from repo root:
`python3 hexapod-server/tools/imu_velocity_replay.py hexapod-server/tests/fixtures/imu_velocity_stand_replay_v1.json`.
It requires an explicit frame, clock, IMU point, per-packet uncertainty and
quality; it does not accept physical USB samples as qualified measurements.
[Settings, negatives and host-only qualification boundary](../docs/IMU_OBSERVATION_PROTOCOL.md#direct-velocity-candidate-test-local-error-state-fusion).

For temporary physics-sim velocity integration (no physical sensor or control
activation), run from the repo root after building the simulator:
`source scripts/lib/pinocchio_env.sh; export HEXAPOD_PHYSICS_SIM_EXE="$PWD/hexapod-physics-sim/build/hexapod-physics-sim"; cd hexapod-server; cmake --preset tests; cmake --build --preset tests --target physics_sim_imu_state_capture -j2; ctest --preset tests -R '^imu_physics_velocity_shadow$' --output-on-failure -V`.
This separately samples synthetic IMU-point velocity from completed simulator
states; it does not qualify a real velocity source. [Run and limits](../docs/HARDWARE_IMU_CAMPAIGN.md#temporary-physics-sim-velocity-feed--2026-09-29).
For a forward-walk, stop and turn trial through the production gait harness,
build `test_physics_sim_walk_distance` and run from `hexapod-server/`:
`ctest --preset tests -R '^imu_physics_velocity_motion$' --output-on-failure -V`.
This second trial uses a virtual COM-mounted IMU and remains test-only.
For the three-run fault campaign, run
`ctest --preset tests -R '^imu_physics_velocity_fault_campaign$' --output-on-failure -V`.
It includes deliberately wrong synthetic velocity, timing and source-epoch
inputs, and does not qualify the estimator for physical control.

- Load runtime, transport, and calibration settings from `config.txt`.
- Construct the selected runtime hardware bridge (`SimpleHardwareBridge`, `SimHardwareBridge`, or `PhysicsSimBridge`) from config mode.
- Execute `RobotControl` loops (default rates shown; tunable via `Tuning.*LoopPeriod*`):
  - bus loop (500 Hz default)
  - estimator loop (500 Hz default)
  - safety loop (500 Hz default)
  - control loop (250 Hz default)
  - diagnostics loop (2 Hz default)
- Emit `MotionIntent` updates while monitoring health and fault state.

## Directory layout (high level)

```text
hexapod-server/
├── CMakeLists.txt
├── CMakePresets.json
├── config.txt
├── config.sim.txt
├── config.physics-sim.txt
├── README.md
├── include/        # control, config, kinematics, hardware, telemetry interfaces
├── src/            # app entrypoint, runtime loops, parsers, modules
├── scenarios/
└── tests/
```

## Build

Requirements:

- Linux
- CMake 3.16+
- C++20 compiler
- `CppLinuxSerial`
- `toml11`

Run from `hexapod-server/`:

```bash
cd hexapod-server
cmake -S . -B build
cmake --build build -j
```

Build with tests enabled:

Run from `hexapod-server/`:

```bash
cd hexapod-server
cmake -S . -B build-tests -DHEXAPOD_SERVER_BUILD_TESTS=ON
cmake --build build-tests -j
```

## Run

For the simulator-only swing-rate screen and offline coupled response predictor,
see [Testing functionality](../docs/TESTING_FUNCTIONALITY.md). The predictor is
diagnostic only and does not change runtime commands or solver selection.

Run from `hexapod-server/`:

```bash
cd hexapod-server
./build/hexapod-server
```

Stop with `Ctrl+C`.

Run with an explicit config file:

Run from `hexapod-server/`:

```bash
cd hexapod-server
./build/hexapod-server --config config.txt
```

For the **bench-only** disabled-at-boot Servo 2040 UART firmware, serial mode
can explicitly arm after the first successful state read and acknowledged
joint-target write:

```bash
./build/hexapod-server --config config.txt --arm-servos-after-first-target
```

The flag defaults off and does not make legacy USB firmware safe at startup:
that firmware may enable servos before the server connects. A new protocol
handshake after link loss invalidates arming, and the server will not silently
enable servos again. This is not approval for powered
floor operation; see [the wireless hardware campaign](../docs/HARDWARE_WIFI_BRIDGE_CAMPAIGN.md).

The bench socket variant uses the same bridge and framing, but connects only
to a local test peer; it cannot connect to an ESP on the LAN:

```bash
./build/hexapod-server --config config.txt --hardware-link tcp-loopback --hardware-port 9872
```

`--hardware-link usb` remains the default. The remote Wi-Fi software path
requires the authenticated robot bridge and physical safety qualification
before use. Select it explicitly in `Runtime.Mode = "serial"`:

```bash
./build/hexapod-server --config config.txt \
  --hardware-link wifi --hardware-host hexapod-pi.home.arpa --hardware-port 9872 \
  --hardware-ca-file /secure/pi-ca.pem \
  --hardware-client-cert /secure/linux-client.pem \
  --hardware-client-key /secure/linux-client-key.pem
```

Pi 5 with `hexapod-pi-bridge` is the selected deployment; ESP firmware remains
an alternative. See [Pi bridge setup](../hexapod-pi-bridge/README.md).
Use a configured DNS name that resolves on the control host and exactly matches
the Pi certificate's DNS subjectAltName. Numeric IPv4 with a matching IP SAN
remains supported for fixed-address installations. A new authenticated
connection resolves the name again; changing the Pi IP does not replay a
target or re-arm the robot. The Linux private key must be owner-only, and the
robot bridge must trust the issuing CA for the Linux client certificate. A disconnect
invalidates the bridge epoch; only a new HELLO can reopen it, without silently
re-arming actuators. Both bridges reject authenticated requests older than 100 ms.
Missing options, invalid certificates or an unreachable bridge fail closed.

The separate `--hardware-link wifi-async` option is host-tested for target
scheduling but **not qualified for a powered robot**. It requires
`--operator-arm-async` and `--hardware-clock-bound-us N` (a measured 1–50000 µs
bound) in addition to the same Wi-Fi host, port and TLS credential options.
It must connect to a Pi explicitly running `--async-drive`, never
`--async-readonly` or the synchronous Wi-Fi listener. The Pi independently
requires a one-use local re-arm file, a Pico watchdog and safe-boot grant,
and disabled-output readback. The server's TLS worker consumes each state
sample once, coalesces fresh control targets, and waits for distinct Pi
acceptance and Pico application acknowledgements without blocking the 2 ms
bus loop. A cached state or stopped control loop cannot refresh the target
lease. The new firmware passed a rail-disconnected Pi/Pico test, but its
powered safe state and loaded cross-host timing remain unqualified; do not
power servos using this mode yet.

The software-only full-process test now runs the interactive server through
the Pi daemon and a virtual Pico. A refreshed local `motion.set` has a 250 ms
interactive authority lease; without refresh, the no-controller fallback
returns to SAFE_IDLE before the 300 ms intent safety timeout. Async startup
remains inhibited until the first real Pi state arrives; a transport fault,
invalid sample or one-second first-sample timeout latches BUS_TIMEOUT and
closes the one-use session. These are software guards, not a powered safe-state
claim. See the [deployment preparation](../docs/PI_ASYNC_DEPLOYMENT_PREPARATION.md).

### Production-TLS rail-off async probe

From repository root, `build-tests/probe_async_link_rail_off` uses the real
`AsyncDriveBridge` clock/lease checks with the existing role-separated
certificates. Default invocation is hardware-free; `--self-test` runs policy
checks. It sends no relay command and never selects a new pose. **The async
bridge does enable all18 PWM outputs to validate application, so physical
servo-power isolation and a prior disabled-output/rail-off preflight are mandatory.**

```bash
hexapod-server/build-tests/probe_async_link_rail_off  # dry-run, no connection

# Only after a supervised Pi one-use listener and rail-off preflight are ready:
hexapod-server/build-tests/probe_async_link_rail_off \
  --execute --confirm-servo-rail-off \
  --host raspberrypi.ultrahub --port 9872 \
  --ca-file /secure/pi-ca.pem --client-cert /secure/control-client.pem \
  --client-key /secure/control-client.key --clock-bound-us MEASURED_BOUND_US \
  --target-count 100 --case echo-starve
```

`--clock-bound-us` is1..50000, per-session measured, not a synchronizer.
The Pi's independently measured uncertainty need not equal the server's
conservative handshake bound; both must be justified. The sender still
subtracts its actual measured bound from the100 ms wire lease; the Pi also
applies its allowance. Do not relax bounds or leases to rescue a failing run.

`echo-starve` copies the initial commanded-angle echo exactly, submits it at
the normal4 ms control cadence independently of ACKs, validates live states,
then stops producing and requires the session to fault closed. `--target-count`
(1..100) is a **minimum applied goal**, not the number of producer submissions.
Up to two already-queued/in-flight echoes may finish after producer stop with
their original deadlines. It reports ACK-observation gaps, not measured shaft
motion or true PWM-onset times. No catch-up pose stream or automatic re-arm.

`--case expired-target` injects one unchanged-angle message already250 ms old
with a100 ms lease, and requires closure without accepted/applied ACKs. This
test-only direct-framing path is not a production fallback. Both cases need
independent Pi logs and a watchdog/output readback; the client alone cannot
prove no downstream write. After watchdog latch, use an explicitly supervised
rail-off reset and read-only preflight. The probe does not reset/flash the Pico,
start the Pi service, create tokens, change clocks or reconnect after fault.

The2026-10-14 run applied101 unchanged targets, then faulted after producer
stop; stale injection was rejected with no Pico target write. Installed Pi
configuration was subsequently updated and verified for the replacement board,
without starting a bridge. The longer rail-off test was deferred by the owner.
See [results and retained failures](../docs/HARDWARE_WIFI_BRIDGE_CAMPAIGN.md#main-hub-production-tls-rail-off-async-remesure--2026-10-14).

### Asynchronous state observer

An observe-only async-v1 client is available separately from the running
control server. From `hexapod-server/`, with a Pi bridge launched using
`--async-readonly` on a **servo-rail-disconnected bench**:

```bash
./build-tests/hexapod-async-state-observer \
  --host raspberrypi.ultrahub --port 9872 \
  --ca /secure/pi-ca.pem --cert /secure/linux-client.pem \
  --key /secure/linux-client-key.pem --samples 10
```

Use the Pi's configured DNS name, matching its certificate's DNS SAN. This
tool sends only an async HELLO, validates the Pi's certificate name and the
stream's epoch, sequence and sample age, and prints one JSON line per fresh state,
including a conservative `max_sample_age_us` bound.
`joint_source` is explicitly `command_echo`: available servos provide no
measured joint positions. It never sends a target, enable or relay command,
and it does **not** supply `RobotRuntime` or change the 2 ms hardware bus.
An internal `AsyncObserveOnlyBridge` adapter now lets runtime tests consume
the same stream at its actual sample cadence: repeated bus ticks do not
re-run fusion, and an expired sample invalidates the state. It is not exposed
as a driving server mode; synchronous hardware and simulator modes are
unchanged, and async target output is still disabled.
The two host clocks must be synchronised; the September bench's ~830 ms skew
would make the short-lived state samples stale. The 2026-10-06 time-service
repair reduced the current-session WSL–Pi bound below 4 ms, but a fresh bound
is still needed after sleep/resume and before each trial. The Pi's read-only
stream can still be delayed by TLS writes, so this is diagnostic, not
locomotion-ready.
This does not replace a physical emergency stop or servo-off fault testing.

The two real binaries also pass a pseudo-USB cross-check. From the repository
root after building both components:

```bash
python3 hexapod-pi-bridge/tests/test_async_end_to_end.py \
  hexapod-pi-bridge/build/hexapod-pi-bridge \
  hexapod-server/build-tests/hexapod-async-state-observer openssl
```

Log file behavior:

- Default remains `app.log` when no log settings are provided.
- Configure defaults in config via `Runtime.Log.FilePath` and `Runtime.Log.EnableFile`.
- Override path at runtime with `--log-file <path>`.
- Disable file logging entirely with `--console-only` (useful for CI/sim/test workflows).
- Optional replay logging is separate from the app log and is configured with `Runtime.ReplayLog.EnableFile` and `Runtime.ReplayLog.FilePath`.
- Diagnostics output now includes periodic `process_resource=...` snapshots with CPU and RSS/VMS data, alongside the existing control-loop and transport health metrics.

Examples:

```bash
./build/hexapod-server --log-file /tmp/hexapod.log
./build/hexapod-server --console-only
```

Controller-driven loop (optional):

For the Xbox Wireless Adapter under WSL2, see `docs/WSL_XBOX_CONTROLLER.md`
(`scripts/attach_xbox_wsl.ps1` then `scripts/find_xbox_evdev.sh`). Power the pad
**off** before attaching the dongle or usbipd reports Device busy.

Run from `hexapod-server/`:

```bash
cd hexapod-server
./build/hexapod-server --xbox-device /dev/input/eventX
```

Button mappings in controller mode:

- `A` => cycle controller mode:
  1) heading-walk mode
  2) body-pose mode
  3) calibration mode

### 1) Heading-walk mode

- Left stick => walk heading + speed (`heading_rad`, `speed_mps`), up to `0.06 m/s`.
  - stick axes (`LX`,`LY`) are radial-deadzone filtered and normalized to `[-1, 1]` for downstream consumers.
- Right stick => yaw rate (`cmd_yaw_radps`) from horizontal stick deflection, including turning in place, up to `0.45 rad/s`.
- Walk activation uses centre hysteresis so small stick fluctuations do not repeatedly restart the gait.
- Triggers (`LT`/`RT`) => body height down/up (`body_trans_m.z`).
- `X` => RIPPLE gait.
- `Y` => TRIPOD gait.

### 2) Body-pose mode

- Left stick => body XY translation relative to the support legs (`body_trans_m.x/.y`).
- Right stick => body roll/pitch (`twist_pos_rad.x/.y`).
- Triggers (`LT`/`RT`) => body yaw (`twist_pos_rad.z`).
- `LB` / `RB` => increment/decrement body height (`body_trans_m.z`).
- `B` => reset body translation and rotation to neutral.

### 3) Calibration mode

- `B` => run base-height detection probe entrypoint.
- `X` => run servo calibration probe entrypoint.
- `LB` => run servo speed calibration probe entrypoint.
- `Y` => run both probe entrypoints.


### Extending input and hardware integrations

For step-by-step instructions on adding new controller/input drivers and new hardware transport backends, see `../docs/EXTENDING_IO_AND_HARDWARE.md`.

## Offline simulation/testing

Use offline mode for deterministic control/safety validation without physical robot hardware.

### 1) Enable simulator mode

Set `Runtime.Mode = "sim"` in `config.txt`, or copy `config.sim.txt` over `config.txt`:

- `Runtime.Mode = "sim"` (required)
- Optional tuning under `Runtime.Sim.*`:
  - `InitialVoltageV`
  - `InitialCurrentA`
  - `ResponseRateHz`
  - `DropBus`, `LowVoltage`, `HighCurrent` (fault injection toggles)

> Scenario runs call `setSimFaultToggles(...)`; supported bridges are `SimHardwareBridge` and `PhysicsSimBridge` (`Runtime.Mode = "physics-sim"`). Fault/contact overrides apply only to the lightweight sim bridge; the physics UDP path accepts the hook but ignores injected toggles for now.

### 2) Execute scenario runs

Current scenarios in `hexapod-server/scenarios/`:

- `01_nominal_stand_walk.toml`
- `02_command_timeout_fallback.toml`
- `03_power_fault_triggers.toml`
- `04_contact_loss_edge_cases.toml`
- `05_long_walk_observability.toml`
- `05_long_walk_contact_health.toml`
- `06_map_aware_navigation.toml`
- `07_single_leg_probe.toml`

For live-physics regression A/B runs, from `hexapod-server/` use
`./build-tests/test_locomotion_regression_suite --profile canonical --case long_walk_contact_health --solver-mode pinocchio-compliant`.

The unvalidated simulator-only coordinated swing-rate experiment is opt-in with
`HEXAPOD_SWING_LINK_RATE_EXPERIMENT=1`. It retains the production solver and speed
guards, and does not change stance or STAND recovery. The bounded command budget
is `HEXAPOD_SWING_LINK_RATE_BUDGET_RADPS=10|9|8` (default 10); optional per-step
diagnostics use `HEXAPOD_SWING_LINK_RATE_TRACE=1`. See
[`PLAN_COORDINATED_SWING_RATE_GOVERNOR.md`](../docs/PLAN_COORDINATED_SWING_RATE_GOVERNOR.md).
From repository root after loading `scripts/lib/pinocchio_env.sh`, use
`python3 tools/run_swing_link_rate_screen.py --screen aggressive --runs 3 --output-dir /tmp/hexapod-link-rate-screen`
for machine-readable results. Add `--baseline` for the unchanged path; other
screens are `straight`, `turn`, and `sequential`.
The regression harness defaults to rigid mode 1; its explicit selector and
reported `solver_mode` make the opt-in mode auditable. This does not change WSL
production configuration. Unset the compliant experiment environment override
when comparing protocol modes.

`01_nominal_stand_walk.toml` is the smoke scenario for both bridges. Its walk phases stay at
0.04 m/s and use modest yaw changes so it is suitable for the articulated physics stack. Keep
high-speed or abrupt-heading experiments in dedicated stress scenarios; a synthetic `sim` pass
does not establish physics-sim safety.

Convenience script from repository root:

```bash
cd <repo-root>
scripts/run_server_scenarios.sh
```

Launch server + visualiser together (sim mode, telemetry linked):

```bash
cd <repo-root>
scripts/run_sim_stack.sh
```

Run server only (serial or sim) while streaming telemetry to a visualiser IP:

```bash
cd <repo-root>
scripts/run_server_with_telemetry.sh --mode serial --telemetry-host <VISUALISER_IP> --telemetry-port 9870
```

### Visualiser command channel (opt-in)

Interactive mode can listen for UDP JSON commands (default port **9872**) so the
OpenGL visualiser can list/run/stop scenarios and send thin nav/motion commands.
The binary default is off; stack launchers enable it:

```bash
# from repo root — command channel on 9872
scripts/run_physics_stack.sh --controller-optional
scripts/run_sim_stack.sh

# binary / telemetry helper (explicit)
cd hexapod-server
./build/hexapod-server --telemetry-enable --command-enable \
  --command-port 9872 --command-scenarios-dir scenarios
```

See [`docs/VISUALISER_COMMAND_CHANNEL.md`](../docs/VISUALISER_COMMAND_CHANNEL.md).

Run one scenario:

```bash
cd hexapod-server
cp config.sim.txt config.txt
cmake -S . -B build
cmake --build build -j
./build/hexapod-server --scenario scenarios/01_nominal_stand_walk.toml
```

Run all scenarios:

```bash
cd hexapod-server
cp config.sim.txt config.txt
for s in scenarios/*.toml; do
  echo "=== Running $s ==="
  ./build/hexapod-server --scenario "$s" || break
done
```

### 3) Run tests

Recommended (preset-based) workflow:

Run from `hexapod-server/`:

```bash
cd hexapod-server
cmake --preset tests
cmake --build --preset tests -j
ctest --preset tests
```

Equivalent explicit configure/build commands:

Run from `hexapod-server/`:

```bash
cd hexapod-server
cmake -S . -B build-tests -DHEXAPOD_SERVER_BUILD_TESTS=ON
cmake --build build-tests -j
ctest --test-dir build-tests --output-on-failure
```

Run one test binary directly:

Run from `hexapod-server/`:

```bash
cd hexapod-server
./build-tests/test_robot_runtime_loop
```

Useful focused test binaries:

- `./build-tests/test_control_pipeline_sanity`
- `./build-tests/test_safety_supervisor_faults`
- `./build-tests/test_motion_intent_through_ik_fk`

### 4) Log markers for pass/fail interpretation

Healthy run indicators:

- `Runtime.Mode=sim`
- `Running scenario: <name>`
- expected scenario event logs
- process exits with status `0`

Failure indicators:

- `Failed to load scenario file '<path>'`
- `Scenario driver requires sim runtime (SimHardwareBridge)` (only if the hardware bridge is neither sim nor physics-sim)
- `LOG_ERROR(...)` entries during execution
- non-zero process exit status

## Configuration (`config.txt`)

Expected TOML fields:

- `title = "Hexapod Config File"`
- `Schema = "hexapod.server.config"`
- `SchemaVersion = 1`
- `MotorCalibrations` with exactly 18 entries:
  - format: `["<JointID>", <min_pulse>, <max_pulse>]`
  - no duplicates or missing joint IDs
  - `500 <= min_pulse < max_pulse <= 2500`

Serial transport keys are required only in `Runtime.Mode = "serial"`:

- `SerialDevice` (for example `/dev/ttyACM0`)
- `BaudRate` (for example `115200`)
- `Timeout_ms`

For the complete key reference (all `Runtime.*`, `Geometry.*`, `Tuning.*`, bounds/defaults, and override semantics), see:

- `../docs/SERVER_CONFIG_REFERENCE.md`

The internal geometry-profile service now supports versioned, complete,
owner-only snapshot files through `persist(NEW_ABSOLUTE_PATH)` and
`loadPreview(EXISTING_PATH)`. Saving is atomic and refuses an existing path;
loading validates every leg and leaves the active geometry unchanged until
`apply()` is called. The existing in-memory `rollback()` restores the prior
active geometry. Snapshots are **not** `config.txt` replacements and are not
automatically loaded at startup. The no-argument `persist()` still refuses
because it cannot safely choose a destination. This is a software foundation
for calibration review, not a physical calibration or an operator command.

### Stream freshness contract

Control-stage decisions are accepted only when **both** estimator and intent streams satisfy the same freshness contract:

- timestamp rule: timestamp must be present (`timestamp_us != 0`) when `*RequireTimestamp=true`
- sample-id rule: sample id must be present (`sample_id != 0`) when `*RequireSampleId=true`
- monotonicity rule: sample id must never move backward (non-decreasing) across accepted/rejected samples when
  `*RequireMonotonicSampleId=true`
- age rule: `(now - timestamp_us) <= *MaxAgeUs`

If either stream violates the contract at the control boundary:

- control output is gated to `SAFE_IDLE`
- joint targets are zeroed
- `ControlStatus.active_fault` becomes:
  - `ESTIMATOR_INVALID` when estimator stream is invalid/stale
  - `COMMAND_TIMEOUT` when only intent stream is invalid/stale
- runtime diagnostics increment stale/invalid counters and emit structured freshness logs.

Runtime tuning keys for the contract:

- `Tuning.EstimatorMaxAgeUs`
- `Tuning.IntentMaxAgeUs`
- `Tuning.EstimatorRequireTimestamp`
- `Tuning.EstimatorRequireSampleId`
- `Tuning.EstimatorRequireMonotonicSampleId`
- `Tuning.IntentRequireTimestamp`
- `Tuning.IntentRequireSampleId`
- `Tuning.IntentRequireMonotonicSampleId`

> Operator policy: keep freshness max ages aligned with `Tuning.CommandTimeoutUs` unless you intentionally want
> different control-gating vs. safety-latching behavior.

## Control pipeline

Per control step, `ControlPipeline` performs:

1. `CommandGovernor::apply(...)`
2. `LocomotionCommandProcessor::update(...)`
3. `GaitScheduler::update(...)`
4. `LocomotionStability::apply(...)`
5. `BodyController::update(...)`
6. `LegIK::solve(...)`
7. control status synthesis (`ControlStatus`)

`LegIK::solve(...)` evaluates both valid knee branches in the planar chain and keeps the one closest
to the estimator so mirrored legs stay on the physically consistent bend.

`SafetySupervisor` runs independently in the safety loop. Freshness gating also runs independently
before the pipeline in `RobotRuntime::controlStep()`. Cross-loop exchange uses `DoubleBuffer<T>`.

`CommandGovernor` is currently default-constructed inside `ControlPipeline`; verify effective governor
tuning behavior against current code when changing `Tuning.Governor.*` keys.

For a full architecture reference (roles and interactions of supervisor/governor/modules),
see `../docs/ALGORITHMS_SERVER_LOCOMOTION.md` and `../docs/ALGORITHMS_SERVER_CONFIG_TELEMETRY.md`.

## Protocol bridge notes

- Shared wire constants: `../hexapod-common/include/hexapod-common.hpp`.
- `SimpleHardwareBridge::write()` sends `SET_JOINT_TARGETS` and expects `ACK`.
- `SimpleHardwareBridge::read()` requests `GET_FULL_HARDWARE_STATE` and decodes joints, contacts, voltage, and current.

## Troubleshooting

### Self-weight-only physics experiment

From the repository root, after rebuilding the simulator and both
`test_physics_sim_walk_distance` and `test_locomotion_regression_suite` together:

```bash
tools/run_gait_feasibility_batch.sh /tmp/selfweight-new 5 baseline selfweight
python3 tools/summarize_gait_feasibility.py /tmp/selfweight-new
```

The `selfweight` arm sets test-only `HEXAPOD_WALK_TEST_SELF_WEIGHT=1`: Bounded
feedforward, link self-weight on, foot-reaction off, femur/tibia scale 1,
stiffness scale 1 and an 80 ms filter. Existing maximum angle offsets and
IMU/feedback thresholds are retained. The correction goes through normal target
limits and uses per-joint nominal stiffness reported in the physics response,
not a private simulator oracle or direct torques. Rejected IMU inputs decay
through the configured filter; disabling FF clears it immediately. It is
not a production preset. True measured clearance and unchanged behavioural
gates, not error to the deliberately biased servo target, decide acceptance.
Do not combine this experiment with other tuning arms when attributing results.
See [leftovers §3.22](../docs/SEQUENTIAL_WALK_DISTANCE_LEFTOVERS.md#322-explicit-actuator-stiffness-and-gatefilter-continuity)
for the conversion fix, repeated screens and remaining held states.

The same screen runner accepts `velocitylead` and `velocityleadfiltered` for
**rejected, test-only** counterfactuals, not production presets. Both act in the
walk-distance/regression bridge after normal target processing. The former adds
`0.08 s * reference rate` to the motor target; the latter smooths that offset
with the existing 80 ms motor timescale. Neither preserves the reference slew
bound on the final biased motor target, and neither enables gravity FF. Do not
use lower foot dragging alone as an acceptance result: both failed safety/live
walking screens. `tools/report_gait_screen.py RUN_DIR NEW_REPORT.json
--experiment-note "..."` retains a non-overwriting scorecard with binary/log
hashes. See [§3.23](../docs/SEQUENTIAL_WALK_DISTANCE_LEFTOVERS.md#323-moving-damping-balance-rejected-velocity-lead-final-target-rate-repair).

Runtime target-speed metadata in STAND/WALK describes the final emitted angle
difference after all safety adjustments. This repair changes no target angle
and does not enable motor velocity feedforward or an additional slew clamp.

In physics-sim, a pure turn-in-place now holds its entry XY using the existing
bounded correction (0.20/s, at most 0.03 m/s). This requires the bridge's explicit
absolute-position capability; hardware and the simple simulator remain excluded.
Intentional translating turns are not anchored. `HEXAPOD_TURN_INPLACE_HOLD=0`
disables it for comparison. Normal launches need no experiment flags.
The explicit simulator's speed-limit retries now retain motor damping while
reducing position drive; no speed/torque or test limit was raised.

`storedmotion` remains a rejected test-only screen: it bounds the PD error's
equivalent velocity request, not the contact-driven physical velocity. The
`capture` arm retains the first speed-limit state and preceding accepted history
without overwriting. `legacyrecovery` disables both the retry damping fix and
turn hold for old/new comparisons. Batch outputs include `.exit` status files;
machine reports require a successful process exit as well as passing metrics.
For historical runs without sidecars, pass `--progress-log` to the report tool;
unknown process status is not a qualified pass.

- **Cannot open serial device**: verify `SerialDevice` path and Linux permissions (`dialout`/udev).
- **ACK timeout / handshake failures**: confirm firmware is running and protocol versions match.
- **Unexpected joint behavior**: re-check calibration ordering and pulse bounds.

## Safety checklist

Walking clearance diagnostics (repo-root commands): create an empty output
directory, then set `HEXAPOD_MOTION_TRACE_DIR=/absolute/output/directory` when
running `test_physics_sim_walk_entry_tracking` or
`test_motion_performance_suite --profile full`. Each writes its collected
trace after simulation and refuses to overwrite existing files. Inspect with:

```bash
python3 tools/analyze_walk_support.py /absolute/output/directory/walk_entry.ndjson
python3 tools/analyze_walk_support.py /absolute/output/directory/walk_entry.ndjson --window 2500 2600 --leg 4
```

These are diagnostic traces, **not executable replay fixtures**: motion-suite
traces do not record bus joint commands. Both measured-contact swing-height
correction and the post-reach, contact-referenced liftoff floor are enabled by
default. `HEXAPOD_SWING_CONTACT_HEIGHT=0` disables only the former;
`HEXAPOD_SWING_CONTACT_CLEARANCE_SCREEN=0` disables only the latter for
diagnostic comparisons (`=1` explicitly enables it). Normal launches need no
experiment flags.
See [walking campaign §3.26](../docs/SEQUENTIAL_WALK_DISTANCE_LEFTOVERS.md).

Tilt regression reporting distinguishes pre-fault walking from post-fault
drift. `tilt_safety_trip` checks normal travel followed by an unsafe command;
`tilt_safety_immediate` checks the original immediately unsafe command without
a distance quota. Neither changes the runtime safety thresholds. To inspect
an existing replay (from repo root):

```bash
python3 tools/audit_tilt_trip.py /absolute/path/to/tilt_safety_trip/replay.ndjson
```

The audit also needs the recording's sibling `metrics.json`. See
[testing reference](../docs/TESTING_FUNCTIONALITY.md) for metric semantics.

The live locomotion regression binary accepts `--perturbation-seed N` for a
bounded initial-body-pose perturbation and a matching simulator contact-order
seed. This is **not** the frozen exact-command replay: the live controller and
simulator still run as separate processes, so a seed does not guarantee
identical timing or outcomes between repetitions. From the repository root,
with the Pinocchio environment and `HEXAPOD_PHYSICS_SIM_EXE` set, for example:

```bash
hexapod-server/build-tests/test_locomotion_regression_suite \
  --profile stress --case long_walk_observability \
  --perturbation-seed 1 --artifact-dir /var/tmp/hexapod-walk-seed-1 \
  --emit-metrics-json
python3 scripts/analyze_rare_locomotion_failure.py \
  /var/tmp/hexapod-walk-seed-1/long_walk_observability/replay.ndjson --leg 2
```

For a traced first held sample, set `HEXAPOD_LOCOMOTION_CHILD_STDIO=1`,
`HEXAPOD_PROXIMAL_TRACE_FAILURES=1` and
`HEXAPOD_PROXIMAL_TRACE_SPEED_LIMIT=1`, then pipe combined test output through
`python3 scripts/extract_first_hold_trace.py` with `set -o pipefail`. The filter
drains the child stream, retains the immediate pre-hold lines and prints the
machine-readable suite result; it does not change the test gate.

- Keep robot mechanically unloaded during initial bring-up after calibration edits.
- Validate E-stop path and relay defaults before enabling walking gaits.
- Start with low-amplitude commands when testing new hardware changes.

## Sonar observation telemetry (opt-in)

The Pi's C++ HC-SR04 observer can feed diagnostics to the server over a
**separate mutual-TLS observation connection**. By default it does not change the selected
motor transport, arming, bus period, estimator, terrain, height hold or gait.
The separately explicit [experimental STAND height aid](#experimental-sonar-height-aid-opt-in)
can now influence estimated body height; observation-only remains the default.
No sonar option means no sensor connection and no sonar telemetry field.

For a software-sim server, from repository root, append the following to the
normal server launch (replace certificate paths and DNS name to match their SAN):

```bash
hexapod-server/build-tests/hexapod-server --config hexapod-server/config.sim.txt \
  --telemetry-enable --sonar-host raspberrypi --sonar-port 9874 \
  --sonar-ca-file CA.pem --sonar-client-cert CLIENT-CERT.pem \
  --sonar-client-key CLIENT-KEY.pem
```

All four host/CA/certificate/key flags are required together. `--sonar-port`
defaults to9874 and must be1..65535. Telemetry must be enabled; otherwise
startup rejects the request before connecting robot hardware. Start the
[bounded Pi observer](../hexapod-pi-bridge/README.md#sonar-to-server-telemetry-explicit-opt-in)
first. A separate Pi observer binary has been installed and bounded live
trials completed; no automatic sonar service is enabled. The temporary trial
firewall rule was removed afterward. Port access must preserve the reviewed
client allowlist. Do not enable a
production motor connection merely to inspect sonar: sim mode suffices.

The background worker waits100 ms after each reply, with a2 s initial
connection budget and1 s diagnostic request deadline. The unchanged300 ms
host-receipt freshness bound includes full RTT: a valid late reply is stale,
not usable range. Diagnostic transport deadlines are not motor leases.
It never blocks a
robot bus read and requires no cross-host clock offset for sample freshness.
TLS trust and hostname/IP checks remain mandatory. There is no hidden
reconnect: a failed observation session remains disconnected until explicitly
restarted. It cannot set `bus_ok`, invalidate the robot estimator or arm motion.

`--sonar-mode stream` enables a push experiment on the same separate TLS link;
`--sonar-mode poll` remains the default. The rebuilt Pi observer must support
HXS1 stream kinds3/4; unsupported peers are rejected, not silently switched
to polling. Acquisition stays independent. The source pushes the latest cache
every100 ms; the server receives continuously and sends freshness fences
every100 ms without waiting for individual replies.

For a known fence, receipt age is bounded by source-reported receipt age plus
the entire server-local interval from sending the fence to receiving the
frame. Local elapsed time is then added. No cross-host timestamp subtraction
or wall-clock synchronization is needed. This conservative interval is not
one-way latency or RTT. New fences cannot rejuvenate repeated old samples.
The unchanged300 ms limit still emits null for late data. Valid late frames
within the32-fence /3.2 s history remain stale, rather than becoming protocol
errors. Expired history is discarded without refreshing the cache; unknown
future/reversed fences or malformed records reject the session. Stream idle
timeout is3.2 s, separate from freshness and motor leases; no automatic reconnect.

The source keeps one immutable in-flight TLS record and the latest cache for
its next write, not an application FIFO or catch-up burst. Already-buffered
TCP bytes cannot be discarded, so age validation remains mandatory. Source
transfers stay bounded at200 ms. Stream telemetry reports `transport=push_stream`,
`freshness_fence_age_us`, `source_receipt_age_us` and null `request_round_trip_us`.
Polling continues to report actual request RTT. TLS session tickets are
explicitly disabled because the bounded observer does not resume sessions.

Set `HEXAPOD_SONAR_TRACE=1` explicitly on each process for diagnostic JSON on
stderr: source fence-receipt/write timestamps, write duration and TCP RTT/
unacknowledged/retransmission counters; receiver time and fence age. Timestamps
are local monotonic clocks, not interchangeable cross-host times. Logging is
off by default and has no actuator authority.

`sonar_observation` in existing UDP control-step packets exposes fresh/fault/
stale/waiting/stopped/disconnected/protocol-error health, source status and
identity, sequence, conservative receipt-age bound, RTT, assumed sound speed,
beam distance in metres and pulse width in ns. Non-fresh/faulted observations
have **null** distance/pulse. Every observation is unmapped and unqualified
for control/timing. Receipt freshness is not measurement accuracy or proof
that the return came from the floor. No automatic sonar/MTF offset learning,
fusion or shutdown of robot movement is added. The visualiser now has a
separate observation-only sonar section.

### Sonar mounting and physics simulation

Optional `--sonar-position-m X Y Z` and `--sonar-axis X Y Z` must be supplied
together. Position is the **acoustic origin**, in metres relative to the server
body origin; axes are **+X forward, +Y left, +Z up**. The non-zero finite axis is
normalised. Positions outside ±1 m per component are rejected. These settings
annotate diagnostic telemetry; they do not calibrate the sensor, subtract a
ground offset or change robot control. Without them a physical observation
remains explicitly unmounted. Do not infer the installed origin from a floor
range measured with an arbitrary support.

For simulated sonar, use `--sonar-source physics-sim` with an explicit mount.
It requires Runtime.Mode=physics-sim, the same loopback host/port as the motor
physics endpoint, poll mode and **no TLS credential flags**. This local
simulation-only side channel never bypasses authentication for physical sonar.
Physical TLS observation remains the default source. No automatic fallback.

From repository root, after starting the normal physics stack, an example
**hypothetical** mount 100 mm above the chassis origin is:

```bash
hexapod-server/build-tests/hexapod-server \
  --config hexapod-server/config.physics-sim-wsl.txt --telemetry-enable \
  --sonar-source physics-sim --sonar-position-m 0 0 0.100 --sonar-axis 0 0 -1
```

Use only one server for a simulator. If the stack already launched its server,
append these options to that launch instead. For a non-default physics port,
also supply matching `--sonar-port`. Each read-only query samples the current
scene, not another physics step. Terrain, obstacles and legs can be the first
hit; the containing chassis is excluded. Missing/sub-20 mm/over-4 m returns
are fault/null observations. This is an ideal single ray, **not** a cone,
material-reflection/multipath/noise model or acoustic timing qualification.
Telemetry labels `provenance=simulated` versus `physical_unqualified` and
exposes the configured origin/axis separately from the sensor-frame range.
MTF shadow comparison is deferred.

### Optical-flow observation (opt-in)

The independent MTF-02P side channel adds `optical_flow_observation` to UDP
telemetry. By itself it does **not** feed RobotState, odometry, gait,
navigation, bus health or servo targets. Default is disabled. One background
worker streams authenticated observations; control and estimator threads never
wait for Wi-Fi. Disconnect/protocol faults require explicit source restart,
not hidden reconnection or fallback to simulated evidence.

For the physical producer, append to an existing telemetry-enabled launch:

```bash
--flow-host raspberrypi --flow-port 9875 \
  --flow-ca-file /PRIVATE/flow-ca.pem \
  --flow-client-cert /PRIVATE/flow-client.pem \
  --flow-client-key /PRIVATE/flow-client.key
```

Mount annotation is optional for physical observation and never guessed:
`--flow-position-m X Y Z --flow-axis-x X Y Z --flow-axis-y X Y Z`.
All three options are required together; axes are normalized and must be
orthogonal. Position components must be within ±1 m. These are sensor X/Y in
body forward/left/up; sensor viewing Z is their cross product. A configured
mount is an assertion, not a calibrated mapping or automatic body velocity.

For an existing local physics stack, use instead:

```bash
--flow-source physics-sim --flow-port 9871 \
  --flow-position-m 0 0 0.1 --flow-axis-x 1 0 0 --flow-axis-y 0 -1 0
```

This hypothetical mount has sensor X forward, Y right and Z down; it is not
the surveyed physical MTF mount. Simulation requires explicit mount, the
matching physics-sim runtime/loopback port and no TLS credentials.
The read-only query does not advance physics or change targets.

Range and flow have independent sequences and ≤200 ms receipt-age bounds;
range-only traffic cannot revive old flow. Duplicate IDs cannot refresh age.
Fields include provenance, source identity, quality/status, opaque device time
when present, range, raw two-axis flow and a separately labelled sensor-frame
velocity candidate. **No vertical velocity is observed.** Stale/faulted values
and candidates become null, while health/IDs remain diagnostic.
Micolink candidate scaling follows MicoAir's cm/s-at-one-metre convention;
MSP motion remains raw with unverified units. Nonzero quality does not qualify
status, axis signs, height or uncertainty. No gyro compensation is applied.

The ideal virtual sensor includes mounting-offset velocity and central-ray
rotational image motion, rather than copying chassis velocity into a sensor
packet. It does not model texture, exposure, illumination, TOF bias or an
optical field-of-view average. Nearest leg/obstacle returns are not ground
classification. Physical qualification remains future work. Separately opt-in
experimental velocity aiding is described below. See the [campaign](../docs/OPTICAL_FLOW_INTEGRATION_CAMPAIGN.md)
and [C++ Pi producer](../hexapod-pi-bridge/README.md#mtf-02p-authenticated-observation-producer).

### Experimental planar velocity fusion (opt-in)

Observation stays unchanged unless `--flow-velocity-shadow` or
`--flow-velocity-aid` is explicitly added. Shadow reports the candidate filter
without changing the estimate; aid changes only estimated world X/Y velocity.
Both require a complete flow source/mount and these explicit assertions:

```bash
--flow-velocity-shadow --confirm-flow-calibration \
  --flow-ground-z-m 0 --flow-rotation-model uncorrected
```

For a **local physics-sim** launch only, replace shadow with
`--flow-velocity-aid` to exercise integration. The calibration confirmation
asserts the supplied signs/scale/model; it does not calibrate a physical module.
No production config/default has enabled either mode. Physical aiding is
rejected by the launch path and filter core until mapped IMU/flow timing and
physical calibration are qualified. Physical shadow can now use the separate
C++ body-IMU path below, in diagnostic copies only. The legacy Python IMU
observer does not feed RobotRuntime. Synthetic contact-plane gyro is rejected.

The two-state velocity-error filter removes image rotation and sensor
lever-arm motion using fresh **body-frame** gyro, projects both sensor axes
through attitude, and retains base-estimator vertical velocity. Scale comes
from body pose, surveyed mount and declared flat ground, not directly from
the MTF's surface-dependent TOF range. Range is a cross-check/obstruction veto.
`--flow-range-offset-m` is a declared beam-distance offset, not body-height
calibration. No sensor is allowed to renew bus health, sample time, contact
authority, estimator validity or arming permission.

Optional settings (defaults in parentheses): `--flow-scale X Y` (1,1),
`--flow-range-offset-m` (0), `--flow-std-at-1m-mps` (0.01),
`--flow-height-std-m` (0.02), `--flow-gyro-std-radps` (0.01),
`--flow-base-std-mps` (0.10), `--flow-min-quality` (20).
Uncertainty values are declared standard deviations, not measured guarantees.
MSP conversion and already-rotation-compensated flow are not supported.

Only guarded STAND/WALK with at least three raw and confirmed support contacts
is eligible. Robot/range/flow age must be at most 100 ms, gyro age 50 ms;
planar speed at most 0.5 m/s and gyro norm 0.5 rad/s. The beam must point down
within 0.35 rad. Every distinct flow sample is fused at most once after three
consistent samples. Pose/velocity/gyro history covers its receipt-age interval;
ambiguous motion, low quality, obstruction, outliers, source/time changes and
stale data reject or reset it. Correction is bounded to 0.20 m/s and ramps or
fades at 1 m/s². Age bounds are not exact acquisition timestamps: the unsampled
tail uses an assumed 2 m/s² uncertainty pad, not a certified physical bound.

`flow_velocity_aid` telemetry/replay reports acceptance, reason, distinct
updates, temporal spread, compensated innovation, correction and conditional
two-state covariance. `estimation_evidence` distinguishes simulated measured
state from command-echo/contact-plane proxies. This is **not a full-body EKF**;
simulation pose and virtual flow are correlated, and covariance is explicitly
unqualified. It does not integrate X/Y position, estimate absolute yaw or
enable physical navigation. The visualiser shows these limits separately.

Software regressions, from `hexapod-server/` with the simulator built:

```bash
cmake --preset tests
cmake --build --preset tests -j2
ctest --preset tests -R 'flow_velocity_|fusion_evidence_integrity' --output-on-failure
```

See [the wider fusion campaign](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md)
for defects fixed, reproducible results and the physical-ingress follow-up.

### Authenticated body IMU and relative odometry shadow (opt-in)

The receive-only native Yahboom producer uses a **new HXI2 binary protocol on
port 9876**. It is not wire-compatible with the legacy Python JSON diagnostics.
The latter remain supported; never connect the new client to the old sender or
run two serial readers on the same module. No new producer/service is activated
automatically, and this batch does not change module settings or flash firmware.

Append a complete source to an existing telemetry-enabled server launch:

```bash
--body-imu-host raspberrypi --body-imu-port 9876 \
  --body-imu-ca-file /PRIVATE/imu-ca.pem \
  --body-imu-client-cert /PRIVATE/imu-client.pem \
  --body-imu-client-key /PRIVATE/imu-client.key
```

This only publishes `body_imu_observation`. Four independently sequenced/aged
channels preserve the checksummed original raw/quaternion/Euler/barometer
packets. Fresh raw SI values are acceleration, gyro and vendor-scaled magnetic
field; magnetic units are not silently labelled microtesla. Quaternion values
remain original WXYZ. Barometer values remain diagnostic, not height truth.
Missing/non-finite/stale channels have null values. The one background reader
is shared with runtime shadow, never polled from a control or estimator loop;
fault/disconnect needs explicit source restart, with no automatic reconnect.

Mapping and relative attitude require a separate explicit opt-in:

```bash
--body-imu-shadow --confirm-body-imu-mount \
  --body-imu-axis-x -1 0 0 --body-imu-axis-y 0 -1 0 \
  --body-imu-quaternion-model sensor-to-world-wxyz \
  --body-imu-gyro-bias-radps 0 0 0
```

Axes are sensor X/Y expressed in body forward/left/up; Z is their cross product.
The example matches the **described** rearward/rightward/upward marking, but
does not qualify that mounting. Normalized axes must be orthogonal. Bias is
explicitly declared in body rad/s (each component within ±0.1); zero is not
an automatic calibration. `--body-imu-gyro-std-radps` declares noise, default
0.01 rad/s, bounds 0.001–0.10. Quaternion convention must be the explicit model
shown; other conventions are rejected rather than guessed.

Three distinct raw samples during STAND with ≥3 raw/confirmed contacts,
gyro norm ≤0.05 rad/s, near-1 g and consistent gravity/mount/tilt initialise
roll/pitch. Yaw starts at zero and follows **relative body-gyro integration**;
magnetic/module yaw is not promoted to absolute heading. Afterwards gyro norm
must stay ≤0.5 rad/s. A conservative gyro receipt bound plus an **assumed 30 ms
acquisition budget** must be ≤50 ms. This is not a qualified acquisition time;
USB packet grouping/filter delay still needs measurement. Repeated samples do
not reintegrate or renew timestamps. Restart, stale/time/invalid/unsupported
state or bus loss invalidates alignment and requires fresh warmup.

With `--flow-velocity-shadow`, these mapped gyro/relative-attitude values feed
the velocity filter in **copies** of raw/estimated state, never the real IMU,
body pose, safety logic, contact authority or navigation. Recorded PTY/replay
gyro may enter this shadow only; recorded evidence cannot activate physical
velocity aiding. This preserves the production filter's physical activation
guard. Accelerometer specific force is at the IMU point, not a compensated COM
acceleration or inertial velocity source.

`--relative-position-shadow` additionally requires both body-IMU shadow and
flow-velocity shadow. It integrates accepted candidate world-planar velocity
into a **local segmented position**, using fresh distinct robot epochs. A
rejection, gap, restart or invalid state ends the segment; the next starts at
zero, never integrating through blind periods. This is not continuous odometry,
absolute pose, a full-state EKF or a navigation-ready covariance model. The
published robot position/velocity/validity and arming rules remain unchanged.

`body_imu_shadow` records mapped gyro/force, relative attitude, sample/budget
bounds, rejection reason and position segment. Telemetry/replay/UI explicitly
mark it shadow-only, timing/control unqualified and without navigation authority.
Control Room's **Body IMU / relative odometry shadow** panel expires values
using the gyro age bound; it does not move either rendered robot model.

See [native producer instructions](../hexapod-pi-bridge/README.md#native-yahboom-body-imu-producer)
and [campaign checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md).

### Experimental sonar height aid (opt-in)

`--sonar-height-aid --sonar-ground-z-m Z --confirm-sonar-ground-return`
opts into a **stationary STAND, horizontal-flat-ground body-height aid**.
It also requires the paired acoustic-origin/beam-axis settings, a complete sonar
source and enabled telemetry. Physical source aiding requires Runtime.Mode=serial;
simulated source aiding requires its matching loopback physics-sim runtime.
Crossing a live physical sensor into a simulated control estimator is rejected.
No existing config file/default has been switched on.

The reference Z is a declared ground-plane coordinate in the estimator's world
frame, not a sensor bias or MTF offset. For the current contact-plane hardware
estimator's local floor frame this is normally zero. **Measure the sensor's
acoustic origin relative to the body origin**, not just its floor distance.
The confirmation declares that the installed beam sees that same unobstructed
plane; it is not an automatic proof of a ground return. MTF comparison remains
deferred; physical control qualification is still required before use.

For the hypothetical 100 mm mount used in simulation, append to the existing
simulated sonar launch (repository root; one server per simulator):

```bash
--sonar-height-aid --sonar-ground-z-m 0 --confirm-sonar-ground-return
```

Only Z is aided. X/Y/yaw, contacts, source qualification, sensor validity,
motor leases, arming, safety rules and requested height are unchanged.
The shared background reader serves telemetry and estimator aiding—no duplicate
TLS connections and no network wait on control, bus or estimator threads.
The aid is a bounded overlay after the normal estimator; it does not replace
the base contact/IMU/fusion model or directly command servos.

Acceptance requires:

- Active STAND, at least three simultaneous raw-and-fused confirmed-stance
  contacts (fusion confidence ≥0.8), valid body
  pose and raw state at most 100 ms old.
- Translation rate ≤20 mm/s, angular rate ≤0.20 rad/s, and a beam within 0.35 rad
  of world-down. Attitude comes from the current estimator; no new physical
  IMU channel or magnetometer/barometer is silently promoted.
- A valid fresh range at most 150 ms old (observation telemetry still uses
  300 ms), innovation ≤50 mm, and three **distinct** consistent sample IDs
  with inferred-height changes ≤10 mm. Repeated polls cannot complete warmup.

The candidate body Z is ground Z minus the rotated origin's vertical offset
minus the range times the rotated beam's vertical component. Correction weight
is 0.25, absolute correction bound20 mm, and ramp/release rate10 mm/s.
Ordinary rejection, stale data, loss of support or leaving STAND ramps the
existing correction back to zero; it cannot keep accepting new measurements
in WALK. A short bounded fade may remain during that transition to avoid a pose
step. Invalid state or clock discontinuity clears aiding without renewing the
robot sample or converting a bus failure into a healthy sample.
On bus loss the old estimator pose/timestamp remain held by the existing runtime,
but aiding is marked unaccepted; the visualiser labels it an old held estimate,
not a fresh correction.

`sonar_height_aid` telemetry/replay fields record enabled/accepted/applied
(including fade), reason, distinct-sample count, measured body Z, innovation and
correction. The visualiser explicitly marks this experimental opt-in.
Raw `qualified_for_control=false` remains an honest sensor-qualification
statement, not a claim that opted-in server software ignored it.
The STAND-only opt-in is **not walking-height fusion, terrain reconstruction,
range-only odometry, navigation, ground classification or calibrated sonar**.

#### Separately opt-in walking height fusion

Add `--sonar-walk-height-aid` to the height-aid flags above to permit guarded
WALK aiding on the same declared horizontal ground plane. It requires
`--sonar-height-aid`; existing launches remain STAND-only and both options
remain off by default. This is experimental software, not physical qualification.

Walking retains the support, state/range freshness, downward beam, innovation,
three-distinct-sample warmup and bounded correction limits above. Instead of
the stationary rate screen it permits planar speed up to 0.25 m/s, vertical
speed up to 0.10 m/s and angular speed up to 0.35 rad/s. Admission checks a
500 ms bounded history of the base estimator's poses and support, not just
the current attitude. Range receipt-age bounds define an acquisition interval;
physical readings include a further 30 ms acoustic/read budget. There is no
invented exact sensor acquisition timestamp. The entire interval must retain
three confirmed supports and safe motion/attitude, and the resulting height
innovation span must be at most 10 mm. Missing history or ambiguous timing
rejects the reading. A distinct sample's bounded innovation is cached, rather
than holding its old absolute height as the body moves.

A conservative 30 mm-radius predicted-link veto checks the configured beam
against calibrated leg geometry throughout that interval. On hardware without
position feedback this uses commanded/dummy angles: it **cannot prove** that
the physical acoustic field is clear. Mount/ground-return qualification must
cover the whole gait, supports and acoustic field of view, not just a central
ray. Simulation uses an ideal ray, not multipath or an acoustic cone.

Rejected readings have no new measurement authority and the existing offset
fades. Brief support/freshness handovers may retain warmup for up to 250 ms;
they never override the 150 ms measurement admission limit or missing support.
Faults, unsafe motion, discontinuous state/time and mode changes reset warmup.
Telemetry/replay additionally report the WALK profile, confirmed support count,
history size and temporal innovation span; the visualiser displays these.

Delayed-motion, biased-height, contact-handover, leg-obstruction and cadence
tests accompany actual rigid-proximal TRIPOD, WAVE and reverse off/on comparisons.
Those comparisons pass the existing live locomotion gates, but do not reach the
separate 70% governed net-translation target in either baseline or aided runs.
Physical walking qualification and the MTF shadow comparison remain deferred.
See the [walking checkpoint](../docs/SONAR_SOFTWARE_COMPLETION_CAMPAIGN.md#walking-height-fusion-software-checkpoint--2026-10-14).

Live qualification is incomplete: temporarily disabling Pi Wi-Fi power saving
kept one30 s source session connected until its normal end, but reply p95
was351 ms and stale intervals remained. Power saving was restored to ON;
do not assume this one trial qualifies wireless freshness.
The later AP-path comparison reproduced second-long delays on the extender
path. Windows and Pi now prefer the reviewed main-hub BSSID; short pings
improved; the later authenticated remesure is recorded below. Before a robot
session, use the explicit
[Windows main-hub check/connect helper](../hexapod-pi-bridge/README.md#main-hub-wi-fi-preference--2026-10-14).
It verifies association and the reviewed client IP, sends no robot commands,
and is not automatically invoked by `hexapod-server`. Lowest roaming is not a
permanent Windows AP lock. No sonar freshness or motor safety gate is relaxed.
Subsequent60 s authenticated remesure on the main hub: poll RTT p95/max
6.798/7.923 ms, no stale active telemetry; stream reached the final sample but
had six brief stale/null records at the strict300 ms bound. Poll stays default.
No TCP retransmissions in either run. These are bounded stationary diagnostic
results, not continuous wireless driving or sensor-control qualification.
See the [latest remesure](../docs/HARDWARE_IMU_CAMPAIGN.md#main-hub-authenticated-sonar-and-clock-remesure--2026-10-14).
See the [campaign record](../docs/HARDWARE_IMU_CAMPAIGN.md#hc-sr04-live-server-link-and-wi-fi-comparison--2026-10-12).

Diagnostic tools, from repository root (replace credential paths):

```bash
# Five authenticated timing queries; does not start GPIO or motor services.
hexapod-server/build-tests/probe_sonar_link \
  raspberrypi.ultrahub 9874 CA.pem CLIENT-CERT.pem CLIENT-KEY.pem

# Loopback UDP recording only; start before the telemetry-enabled server.
hexapod-server/build-tests/capture_sonar_telemetry 39880 40
```

The probe uses a2 s diagnostic budget and reports RTT/source receipt age,
not a freshness or physical timing qualification. It needs an already-running
bounded sonar observer. The recorder accepts port1..65535 and duration1..300 s;
it prints raw packets containing `sonar_observation`, and sends no commands.
Choose the same loopback UDP port in the server's telemetry options. When
using `config.sim.txt`, all robot state in those packets is simulated; only
the separately identified sonar observation is physical.

## Test-local continuous relative-navigation experiment

`relative_navigation_filter` is a standalone C++ test target, deliberately
**not linked into the server core/runtime**. It adds no command-line opt-in,
wire fields, production fusion, navigation authority or hardware access.

```bash
cd hexapod-server
cmake --preset tests
cmake --build --preset tests --target test_relative_navigation_filter -j2
ctest --preset tests -R '^relative_navigation_filter$' --output-on-failure
```

The level-planar state is relative X/Y, world-planar velocity, relative yaw and
residual yaw-rate bias, with one full 6×6 covariance including cross terms.
Body-level velocity observations use a yaw-dependent Jacobian. An explicitly
supplied state/measurement cross covariance must produce a positive-semidefinite
joint prior; correlated gain and generalized Joseph update preserve it rather
than pretending shared gyro/height errors are independent.

Bounded 500 ms fixed-lag replay handles delayed/out-of-order observations on the
existing gyro acquisition grid. Duplicate samples do not reintegrate; changed
reused IDs, impossible sequence/time ordering, future/off-grid/retired data and
invalid uncertainty are rejected. A gyro gap or source change invalidates the
candidate epoch and requires an explicit new relative origin, never bridging a
blind gap. Short flow dropouts propagate the model and grow covariance without
inventing measurements. Yaw and X/Y are relative, not absolute observations.

Tests use exact-time **synthetic fixtures** at 5/10/20 ms and 32 noise seeds:
straight/rotating translation, frame-gauge invariance, delay reordering,
correlation, PSD covariance, outliers, dropout, resets and failure injection.
The 2026-10-14 checkpoint has 22,240 assertions. This is not a physical
covariance-consistency calibration, 3D inertial navigation or continuous
production odometry. Inputs are yaw rate and already-corrected level-body
velocity, not raw tilted gyro-Z, accelerometer or raw MTF image displacement.

Native receipt-time recordings cannot be substituted for exact acquisition
times. Flow interval averaging, mounting/rotation/height uncertainty and shared
error correlations still need qualified input construction and simulation/
recorded comparisons before a production shadow integration. Existing physical
velocity-aid guards and segmented shadow behavior are unchanged.
See the [fusion campaign](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md) and
[native recording format](../docs/NATIVE_SENSOR_CAPTURE_FORMAT.md).

### Simulated sensor-interval comparison

Run from the repository root (all inputs generated locally, no hardware):

```bash
cmake --build hexapod-server/build-tests --target test_relative_navigation_sensor_comparison -j2
ctest --test-dir hexapod-server/build-tests -R '^relative_navigation_sensor_comparison$' --output-on-failure
# Machine-readable metrics on stdout:
hexapod-server/build-tests/test_relative_navigation_sensor_comparison
```

The standalone comparison links existing kinematic math, not the server core.
An independent world-frame image-motion generator averages a known exposure;
the inverse removes body-rate/image rotation and the mounting lever arm,
projects tilted sensor axes into a level frame, and maps exposure-mean velocity
to exposure-end coordinates. Raw gyro-Z is not Euler yaw rate on a tilted body.
The declared model requires constant tilt, height, world velocity and yaw rate
over the exposure (≤40 ms); changing motion needs a different interval model.
Missing mount or interval/model qualification, invalid projection and unknown
persistent height uncertainty are rejected. These assertions are fixture
contracts, not physical qualification.

Numerical sensor Jacobians propagate flow, 3D gyro, height, roll/pitch and vertical
velocity uncertainties into a full 2×2 velocity covariance. The same gyro/tilt
sample used in the current prediction contributes state/observation cross
covariance, with its sign defined by true-minus-estimated state error. Shared
noise is not silently treated as independent. The test filter exposes NIS for
newly consumed observations including innovation rejection.

The comparison covers 27 tilt/yaw combinations, 5/10/20 ms filter cadences,
100 ms delivery delay (also with noise), negative timing/rotation controls,
4,096 matched-prior one-step trials and three 128-seed, 2 s sequence ensembles.
It emits NIS, full joint NEES, position error and rejection rates. The long
constant-velocity ensemble is conservative and is not a fully matched
stochastic-motion calibration.

**Persistent error is not white noise.** Deliberately misdeclaring a 2 mm
per-run height error as a fresh uncertainty on each sample gives seemingly
reasonable innovations but strongly overconfident position/velocity covariance.
The white-noise-only adapter rejects that unmodelled case; the explicit test-local
considered model below now handles declared persistent parameters. Continuous
runtime shadow is still disconnected. Changing-motion interval comparison remains
the next software batch, not a global covariance retune or physical control activation. Biased MTF range is not a height input
in this model; height is a separately declared flat-plane reference.
See the [comparison checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#sensor-interval-and-shared-error-comparison--2026-10-14).

### Persistent calibration uncertainty (test-local)

The existing standalone filter now supports a Schmidt/consider block: six
estimated motion states plus nine **unestimated** calibration parameters.
Order/units: chassis-plane height (m), mount position XYZ (m), infinitesimal
mount rotation XYZ in body axes (rad), body roll/pitch reference errors (rad).
These represent nominal-minus-true parameter error. The parameter mean stays
zero and its declared prior covariance stays fixed; optical flow cannot claim
to calibrate height, mount or tilt. State/parameter cross covariance is propagated
through yaw prediction and velocity updates. This is not a full 3D inertial filter.

An explicit nonzero calibration revision and PSD prior are required. Gyro and
flow sensitivities must use the same revision; changes fence the relative epoch,
not silently reuse old correlations. Full 15×15 joint state/parameter and 17×17
state/parameter/white-noise consistency are validated. Invalid corrections are
transactional; duplicate identities cannot change sensitivities or reintegrate.
The block Joseph update agrees with an independent dense covariance oracle.

Persistent height uncertainty is **not** also added as fresh white height noise.
White per-exposure errors retain their original covariance and shared gyro
correlation. The converter provides affine parameter sensitivity as a function
of level-body velocity. After bootstrap, it is evaluated from predicted motion
inside chronological replay, not each noisy reading. Using the noisy reading
manufactured apparent calibration variation and under-covered the true errors;
the predicted-motion formulation restores nominal synthetic coverage.

Current tests preserve the prior through 1,000 repeated updates, verify the
velocity uncertainty floor and quadratic-in-time persistent tilt contribution,
and exercise revisions, full-joint incompatibility, near-rank-deficient PSD,
duplicates and delayed covariance replay. Symmetric pivoting fixes a false
covariance rejection without adding noise or repairing diagonal entries.

Seven 128-seed sequence cases plus 512 matched-initial-prior trials are compared.
The nominal 95% position ellipse covers 95.31% with fixed height uncertainty and
96.09% with fixed height/mount/tilt uncertainty, versus 35.94%/25% when ignored.
The 512-seed matched-initial case covers 94.73%. Two independent 4,096-trial
one-step ensembles check joint velocity/yaw covariance, with and without the
consider block. Long-sequence process priors are still conservative rather than
fully matched stochastic-motion calibration.
The deliberately wrong noisy-reading linearization covers only 87.5% with the
same priors/R and is retained as a negative-control regression.

### Changing-motion raw exposures (test-local reference)

From the repository root:

```bash
cmake --build hexapod-server/build-tests --target test_relative_navigation_exposure -j2
ctest --test-dir hexapod-server/build-tests -R '^relative_navigation_exposure$' --output-on-failure
hexapod-server/build-tests/test_relative_navigation_exposure
```

This separate raw-factor path in the test support subsystem keeps a bounded
cloned trajectory: nine states per knot (six motion states plus three correlated
gyro-reading errors), with nine unestimated geometry parameters and four
additional persistent flow bias/gain parameters (zero prior by default).
It compares an exposure with position changes, yaw, tilt, height and angular
motion over the **whole** window. Mean displacement is not relabelled as
instantaneous endpoint velocity. Shared gyro errors and overlapping factors
retain their cross covariance; known filtered gyro error uses a declared
Gauss–Markov model, not an assumption of independent samples.

Retained history is bounded to 4–64 knots and 40–200 ms (defaults 40/150 ms);
exposure width ≤40 ms. This dense implementation is a correctness reference,
**not** a performance-qualified production filter. The previous point and
constant-motion paths remain regression references, not silent fallbacks.

Known acquisition time, gyro error model and independent camera-readout noise
must be explicitly declared. Unknown filter delay or shared image noise is
rejected; the synthetic correlation times are not Yahboom/MTF calibration.
Body mounting/roll/pitch/height references still require qualification.
Host receipt time is separate from latest gyro acquisition time. A late flow
packet waits for its gyro history; it never renews that history. Gyro age above
50 ms, off-grid/expired windows, gaps, changed sources/calibration and reused
identities are fenced. Old clones are marginalized, not re-fused.

Checks include an independent closed-form overlapping-exposure/colored-gyro
covariance oracle; changing acceleration/tilt/turning/range against independent
world-frame ray integration; 5/10/20 ms cadences; known gyro/network delay;
fully matched stochastic acceleration; and negative endpoint/IID-noise cases.
The shared PSD validator is unchanged mathematically and is reused by both
test paths.

**Remaining confidence blocker:** a hard innovation rejection conditions the
error population, so a held Gaussian covariance is not automatically calibrated.
The default 9.21 guard is unchanged. Any rejected innovation or unsafe update
quarantines candidate eligibility until an explicit new relative epoch;
prediction or a later accepted reading cannot clear it. Diagnostic mathematics
may continue while `state().valid` remains false. No blind segment is joined.

A separate `gaussian_consistency_oracle` switch exists **only in these test
settings**, default false, for known generated Gaussian data without a fault
mixture. It proves the interval equations, not the guarded path's readiness.
The rejection/reacquisition checkpoint below adds lifecycle and contamination
tests; calibrated guarded uncertainty, dense-path cost and qualified physical
timing remain open. No runtime flag, hardware mode or continuous shadow
activation was added.
See the [exposure checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#changing-motion-exposure-and-correlated-gyro-checkpoint--2026-10-14).

No runtime link, production flag, telemetry/wire change or physical aiding was
added. No actual sensor is calibrated by these tests. See the
[persistent-uncertainty checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#persistent-calibration-consider-block--2026-10-14).

### Rejection and independent reacquisition (test-local only)

Use the same `test_relative_navigation_exposure` target and commands above.
The generated report now separates **all runs** from the eligible population,
including zero-eligible cases as count zero / null conditional statistics.
Six 128-seed fault/recovery cases cover spikes, bursts, small persistent bias,
exogenous dropout, an independent new epoch, and bias persisting after reset.
The existing 256-seed Gaussian and endpoint-negative cases are unchanged.

The exposure reference has three separate questions: is the model/epoch intact,
is usable sensor evidence fresh, and has confidence been quarantined?
`health(host_now_us)` and `state(host_now_us)` use a supplied **current host
time**, not flow arrival as gyro acquisition. Omitting time is for exact-clock
fixtures only. Flow and gyro evidence each expire after 50 ms in this test
contract. Short prediction is labelled bounded coasting; missing flow cannot
stay valid indefinitely just because gyro samples continue. Duplicates do not
refresh accepted acquisition time. Exogenous missing observations do not by
themselves impose an innovation-selection event. A genuine fresh inlier may
restore availability after a dropout, but never clear existing quarantine.

`start` initializes the first relative epoch only. Subsequent epochs require
`reacquire` with a fresh, later, explicitly independent **synthetic-oracle**
prior: source/sequence/time/calibration binding, non-replayed evidence ID,
bounded finite motion mean, full motion covariance and calibration cross
covariance with joint PSD validation. The immutable calibration prior is kept.
Origin X/Y/yaw are newly defined zero, not recovered displacement across blind
time. New-epoch flow evidence is required before eligibility resumes. Old flow
history, three later inliers, a plain restart, a timer or malformed/old proofs
cannot recover the quarantined segment. Altered consumed identities fence the
model; rejected unsafe corrections are consumed once.

This API is a **test contract, not authentication or physical qualification**.
No physical source currently supplies this prior. Eligibility is only
model-conditional diagnostic availability; `uncertainty_qualified` stays false.
Joint PSD is an algebra check, not proof of independence after selection.
Statistical recovery cases use zero uncertain calibration/gyro-error priors;
nonzero calibration-cross recovery has algebra checks only. New physical
velocity data alone would not qualify the full joint prior after rejection.
In particular a small in-band flow bias is observationally confused with real
constant velocity. It can preserve an ordinary-looking NIS while breaking
confidence badly, even after a legitimate epoch reset. Those cases remain
explicit negative controls, not an excuse to enlarge the gate or R.

See the [rejection/reacquisition campaign checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#rejection-availability-and-independent-reacquisition-checkpoint--2026-10-15).

### Persistent flow bias and gain uncertainty (test-local only)

From the repository root:

```bash
(cd hexapod-server && cmake --preset tests)
cmake --build hexapod-server/build-tests --target test_relative_navigation_flow_parameters -j2
ctest --test-dir hexapod-server/build-tests -R '^relative_navigation_flow_parameters$' --output-on-failure
hexapod-server/build-tests/test_relative_navigation_flow_parameters
```

This extends the same exposure reference; it is not a second runtime filter.
Nine geometry errors plus additive image-rate bias X/Y [rad/s] and relative
gain X/Y form one 13-parameter consider block. Errors are nominal-minus-true:
`measured_i = (1 - gain_error_i) * ideal_i - bias_error_i + white_noise_i`.
Means/gains stay zero and parameter covariance stays immutable; motion/parameter
and geometry/flow cross covariance are retained and jointly PSD-checked. The
prior is **not** white camera R and cannot be averaged away by repeated frames.
The shared point-filter geometry types retain their original nine dimensions;
the exposure reference exposes its full 13-parameter block via `parameters()`.

All flow priors default to zero, preserving the old negative controls. Nonzero
priors require an explicitly declared synthetic error model and a nonzero
calibration revision. Test-domain standard deviations are bounded to 0.1 rad/s
for bias and 0.1 for relative gain; these are numerical experiment limits, not
physical sensor specifications or recommended priors. Source/revision,
freshness, quarantine and independent-reacquisition rules are unchanged.

The dedicated CTest checks a dense original-error/white-noise-basis oracle,
mixed geometry/flow correlation, 500-frame uncertainty floors, constant linear
delayed/reverse-order examples and unchanged acquisition freshness. Eleven
512-seed experiments preserve each realized error over the whole run, including
dropout and a fixed-time independent restart. All-run and eligible-only results
are separate. Bias-only Gaussian coverage passes; ignoring bias or calling it
fresh noise each frame is deliberately rejected.

**Gain modelling remains incomplete.** The existing exposure equations use
first-order sensitivity about predicted motion, not noisy measured velocity.
Pure gain and larger-gain cases still fail the stricter Gaussian moment screen;
the JSON lists these qualification failures even when the software CTest passes.
This candidate is explicitly rejected as a general gain-uncertainty solution.

An independent 4,096-trial one-axis constant-velocity oracle identifies the
omitted gain-times-motion uncertainty: for independent zero-mean gain error s
and velocity v, `Var(s*v) = Var(s)*(Var(v) + mean(v)^2)`. First-order modelling
drops the `Var(s)*Var(v)` term. It is shared across exposures, so adding it to
per-frame R is also wrong. Retaining the product's exact second moments restores
the normalized second moment in that restricted oracle, **not** in the general
cloned navigator. Extending that treatment to changing motion, rotation and
geometry—and guarding rejected-data uncertainty—remains next work.

No production linkage, new CLI/config/wire field, sensor calibration, hardware
operation or physical aiding. `uncertainty_qualified` remains false. See the
[campaign checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#persistent-flow-bias-and-gain-checkpoint--2026-10-15).

### Changing-motion gain products oracle (test-local only)

From the repository root:

```bash
(cd hexapod-server && cmake --preset tests)
cmake --build hexapod-server/build-tests --target test_relative_navigation_changing_motion -j2
ctest --test-dir hexapod-server/build-tests -R '^relative_navigation_changing_motion$' --output-on-failure
hexapod-server/build-tests/test_relative_navigation_changing_motion
```

This extends the prior constant-velocity moment experiment, not the live filter.
It keeps gain × position/velocity and gain × new acceleration-noise products,
finite-exposure endpoint correlation, correlated persistent bias/gain, known
camera-frame rotation and known lever/gyro image offsets. Parameter and product
nuisance gains stay zero. An independent original-primitive polynomial/Gram
oracle checks the full covariance; six 4,096-trial cases check empirical moments
and report coverage separately. Cases include reversal, turning, missing readings
and mixed 5/20/10 ms steps. Wrong first-order, white-product, missing-process,
world-axis-gain, omitted-offset-gain and endpoint-velocity models are rejected.

**Important limit:** exact second moments do not make gain-product errors Gaussian.
Nominal Gaussian 95% ellipses cover only about 91–92% of the generated gain cases;
the zero-gain bias-only Gaussian control covers about 95%. The software CTest
passing explicitly does **not** qualify those confidence regions. No existing
coverage gate is loosened, and the output records confidence rejection.

Projection and image offsets are known and constant **inside each exposure**;
they change between exposures. Uncertain yaw/height/mount/gyro, intra-exposure
rotation, overlapping image noise, delayed factor/reacquisition handling and
innovation-selected confidence are outside this new oracle. Earlier exposure
tests retain their own existing timing/recovery checks. This is unconditional
linear-estimator error-moment validation, not a Gaussian conditional posterior.
No core/runtime linkage, physical helping source, new config/wire field, firmware
or hardware operation. See the
[changing-motion checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#changing-motion-gain-products-checkpoint--2026-10-15).

The same target now also checks **conservative non-Gaussian probability bounds**.
It conditions on the two persistent gain primitives and sums Gaussian-tail upper
envelopes over 64×64 gain cells plus the entire exterior probability. Analytic
MGF/Chernoff and separate numerical integration checks audit the probabilities;
the new interval is not an enlarged chi-square gate or camera-noise R. Under
the declared model, allocating 5% across eight tails gives joint coverage of
at least 95% at the specified final acquisition time. A separate budget covers
all four coordinates at six preselected times, without assuming independence.
The JSON records both budgets and every interval.

Generated gain cases show 97.0–97.6% final-time coverage and 98.3–98.9% six-time
coverage; the Gaussian ellipse still fails at roughly 91%. Invalid or unsupported
probability models fail closed. Bounds are unconditional over the declared
synthetic prior, **not** a conditional posterior, an eligible-population claim,
an arbitrary/continuous-time envelope or physical control qualification. That
standalone oracle has no arrival/freshness API; the test-local integration below
adds these to the existing cloned reference, not the live estimator.
Ordinary extended-precision arithmetic is used, not a formally verified interval
arithmetic certificate. See the
[bounds checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#non-gaussian-probability-bounds-checkpoint--2026-10-15).

### Known-geometry products and delayed bounds (test-local only)

From the repository root:

```bash
(cd hexapod-server && cmake --preset tests)
cmake --build hexapod-server/build-tests --target test_relative_navigation_product_exposure test_relative_navigation_chronological_replay -j2
ctest --test-dir hexapod-server/build-tests -R '^relative_navigation_(product_exposure|chronological_replay)$' --output-on-failure
hexapod-server/build-tests/test_relative_navigation_product_exposure
hexapod-server/build-tests/test_relative_navigation_chronological_replay
```

The **existing** `ExposureFilter` has an explicit test-only
`exact_known_geometry_products` setting; its default remains false. This path
requires known geometry/yaw/gyro, an independent initial motion/parameter prior,
and at most 12 retained clones. `known_world_acceleration` is a synthetic known
input, not a declaration of physical IMU accuracy. Unsupported uncertainty or
correlated restart priors are rejected rather than silently approximated.

Each clone retains the eight gain × planar-motion products. Bounded conditional
error-coefficient moments preserve all nine Gram blocks and their cross-time
correlations, including across marginalization. This makes the earlier
non-Gaussian bounds available without an error history growing with run length.
`bounds()` returns diagnostic intervals bound to epoch, calibration, sensor
stream/sequence, estimate and last-flow acquisition times, host evaluation time,
accepted-update revision and declared family risk. `boundSnapshotMatches()` is a
cheap **same-instance metadata cache check**, not authentication or confidence
qualification. An old newly accepted factor invalidates a cached result even
when the newest acquisition/flow ID is unchanged; duplicates do not add evidence.

Bounds are withheld on stale/reversed time, invalid/source-changed state, unknown
flow evidence, guarded selection or an invalid budget. `confidence_qualified`
and `uncertainty_qualified` remain false. A computed unconditional model interval
is **not** a conditional posterior or a claim about eligible-only populations.
The family size is caller-declared for preselected queries, not an automatic
continuous-time risk ledger.

For the **uncensored exact-product reference only**, accepted factors now replay
in acquisition-end order from a real pre-factor anchor. Equal end times with
different identities are rejected by the existing sequence/time checks. A late
factor rebuilds the pending set, never corrects an already-corrected replay base.
Retired chronological prefixes fold into the anchor exactly once. Older private
endpoints survive only while an overlapping pending factor needs them; they do
not extend public admission, evidence age or the relative epoch.

Storage/work are explicitly capped: <=12 live knots, <=24 anchor knots, <=25
temporary knots, <=128 pending factors and <=128 numerical factor applications
per replay. Counters expose replay passes, applications, folded/pending factors
and peak workspace knots. Duplicate receipts do not trigger replay or renew
evidence. A failed rebuild keeps the previous corrected state and quarantines
eligibility; success cannot clear that quarantine. No jitter, clipping, changed
noise, relaxed safety limits or automatic epoch reset is added.

An independent original-noise polynomial oracle audits the full 115×115 matrix
and conditional mixture coefficients at 5/10/20 ms and mixed cadence, including
all **24 delivery permutations per cadence (96 cases)** and a separately audited
retired prefix. Identical delayed input sets produce bit-for-bit identical
state/covariance/mixture coefficients/bounds. A dedicated chronological-replay
target compares long interleaved, overlapping and retiring histories against
on-time delivery and a larger window, and checks stale results, altered IDs,
source/calibration fences, retryable future intervals and independent restarts.

The default/general and innovation-guarded paths are unchanged. Their selected
factor populations are **not** being declared order-independent or statistically
qualified; the 9.21 guard and sticky rejection quarantine remain. This does not
link replay into the production estimator. See the
[replay checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#bounded-deterministic-chronological-replay--2026-10-15).

### Conditional likelihood and rejected readings (offline test oracle)

From the repository root:

```bash
(cd hexapod-server && cmake --preset tests)
cmake --build hexapod-server/build-tests --target test_relative_navigation_conditional_likelihood -j2
ctest --test-dir hexapod-server/build-tests -R '^relative_navigation_conditional_likelihood$' --output-on-failure
hexapod-server/build-tests/test_relative_navigation_conditional_likelihood
# Fast algebra/identity/allocation screen; does NOT run the calibration ensembles:
hexapod-server/build-tests/test_relative_navigation_conditional_likelihood --algebra-only
```

This is an **offline reference**, not another runtime estimator. It uses the
existing raw `FlowExposure` and `imageSlice` projection convention for a restricted
known-input trajectory. Given two persistent image gains, initial planar velocity
and persistent image bias are jointly Gaussian. Enumerating a declared finite
gain prior and independent per-packet Gaussian fault indicators gives a
conditional Gaussian **mixture**, not a Gaussian confidence ellipse. The oracle
retains component likelihoods, means, full covariances, fault probabilities and
raw sequence mapping. Credible quantiles use the mixture CDF.

A capture plan must be fixed **before reading the values**. Every planned slot
must appear exactly once (identical duplicate receipts add nothing), as:

- Raw retained: include the actual value even if the existing guard rejected it.
  A deterministic gate annotation is not counted as a second observation.
- Explicitly exogenous missing: omit its likelihood only under the declared
  independence assumption. It cannot advance the last raw acquisition time.
- Gate-only censored: refuse the result with `censored_likelihood_required`.
  Silently dropping a planned/rejected slot is also refused. A rejection event
  is not missing-at-random data.

The limits are four unique capture slots, eight receipts including duplicates,
1,089 prior nodes and 17,424 mixture components. Unknown fault/missingness models,
altered identities, epoch/source/calibration changes and invalid numerical inputs
fail closed. Capture provenance is **not authentication or host freshness**.

The full test audits recursive components against independent dense batch
conditioning, censored-event math, constant-motion bias unobservability, Gaussian
quadrature refinement, and 2,048-seed all-run/eligible-only calibration ensembles
per scenario. The finite-prior matched cases and continuous Gaussian quadrature
diagnostic are deliberately separate: mesh agreement is not a continuous-prior
error certificate. Persistent unmodelled bias remains a required negative
control. A random-spike likelihood is not a model for arbitrary persistent faults.

`computed` means offline model arithmetic only. All confidence/control flags
remain false; the existing 9.21 guard, quarantine, immutable consider prior,
production estimator and physical aiding permissions are unchanged. Posterior
nuisance inference here is **not** calibration applied back to the robot. See the
[conditional checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#conditional-likelihood-and-capture-completeness--2026-10-15).

### Conditional stochastic trajectory (test-only)

From the repository root:

```bash
(cd hexapod-server && cmake --preset tests)
cmake --build hexapod-server/build-tests --target test_relative_navigation_conditional_trajectory -j2
ctest --test-dir hexapod-server/build-tests -R '^relative_navigation_conditional_trajectory$' --output-on-failure
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory
# Algebra, replay, retirement and failure checks only, without ensembles:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --algebra-only
```

`ConditionalTrajectory` extends the conditional reference to cloned planar
position/velocity with the **same integrated-white-acceleration process covariance
and raw exposure projection** as the known-geometry `ExposureFilter` path.
Overlapping exposures reuse their actual correlated endpoints. Conditional on a
persistent gain node, all retained motion and static image-bias states remain
jointly Gaussian. Component weights, nuisance means and cross-covariances carry
across capture windows and retirement; they are not reset at every window.

The shared Gaussian update kernel is also used by the earlier four-state oracle.
Original independent process primitives plus dense batch conditioning audit the
new trajectory without reusing its propagation, gains or checkpoint. Tests cover
48 delayed-order/cadence cases, small/large retirement windows, a Gaussian limit
against `ExposureFilter`, acceleration/deceleration/reversal in a rotating image
frame, and actual-guard-selected calibration populations.

Storage/work bounds are explicit **test-reference** limits: 4–12 live knots,
at most 24 anchor/25 temporary knots, 128 pending factors and 128 mixture
components. The posterior contains latest `[PX,PY,VX,VY]`, not the static oracle's
`[initial VX,initial VY,biasX,biasY]`. Capture-plan completeness, exogenous missing
and censored-data rules still apply; stale raw evidence does not become fresh
after prediction. A second `start` cannot redraw a nuisance prior or bridge a
blind epoch.

Independent packet-fault hypotheses can grow exponentially. If another exact
branch would exceed the component cap, this reference **stops and withholds its
posterior**; it does not prune, merge, widen R, switch to inlier-only, or redraw
calibration. A synthetic epoch-persistent bias mixture has bounded component
count and is tested separately from iid spikes. Its values/probabilities are not
physical priors or defaults. Unmodelled persistent bias remains a negative control.

This clears the conditional reference's stochastic-motion/retirement limitation
for declared finite priors and contiguous epochs. It does **not** certify a
continuous-Gaussian gain integral, arbitrary faults, uncertain gyro/geometry or
physical fusion. All confidence/control flags remain false. Production fusion,
the 9.21 guard and quarantine are unchanged. See the
[stochastic checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#conditional-stochastic-trajectory-and-persistent-history--2026-10-15).

### Bounded posterior sampling (test-only)

From repository root:

```sh
(cd hexapod-server && cmake --preset tests)
cmake --build hexapod-server/build-tests --target test_relative_navigation_bounded_sampling test_relative_navigation_conditional_trajectory -j2
ctest --test-dir hexapod-server/build-tests -R '^relative_navigation_(bounded_sampling|conditional_trajectory)$' --output-on-failure
hexapod-server/build-tests/test_relative_navigation_bounded_sampling
# Smaller deterministic algebra/sampling audit, without generated ensembles:
hexapod-server/build-tests/test_relative_navigation_bounded_sampling --algebra-only
```

This offline reference proposes persistent **continuous Gaussian calibration**
and complete iid packet-fault histories, integrates conditional Gaussian motion,
and uses bounded rejection sampling. A separate numerical failure budget covers
CDF sampling error and the posterior mass outside the sampled calibration box.
Its finite work/history/storage caps are explicit; budget exhaustion withholds
the result. It is neither particle confidence nor an automatic runtime fallback.
The code is test-local and does not link the production server core.

The short static case resolves bounded four-coordinate posterior intervals.
The twelve-observation changing-motion/fault case currently has zero accepted
histories within budget, and only 22/64 fault-ensemble runs produce usable
bounds: **this sampler is rejected for runtime use**. The 128-observation static
case's loose CDF bound is not the long-running confidence gate passing.
Ordinary floating point and PRNG assumptions are audited, not formally verified;
physical confidence/control qualification remains false.

The finite-model trajectory reference also supports independent synthetic
motion-prior reacquisition while preserving conditioned gain/bias history. It
cannot renew raw freshness, erase a censored slot, avoid mixture exhaustion or
qualify a missing physical velocity source. The 9.21 guard, quarantine and all
production defaults remain unchanged. See the
[bounded-posterior checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#bounded-posterior-sampling-and-joint-prior-reacquisition--2026-10-15).

A second test-local experiment, `TrajectorySettings.maximum_posterior_error`,
defaults to zero (the unchanged exact path). Its opt-in retained-component
approximation carries omitted-evidence odds through future likelihoods,
retirement and independent reacquisition. CDF/interval bounds include the
resulting error; retained evidence and moments are explicitly distinguished
from whole-model values. A budget violation withholds the staged result.
The original scalar bound at caps of 128/512/1,024 reached only 6/8/10 of twelve
observations before exceeding the 0.005 event-error budget: **rejected for runtime use**, not a reason to
increase a production threshold. This experiment uses declared finite gain
nodes, not a certified continuous-gain moving posterior.

### State-aware omitted-fault bounds (test-only)

From repository root, after the trajectory target is built:

```sh
# Compare scalar, covariance-only, coupled-parameter and anchored-family bounds:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --fault-budget-only
# Independent dense algebra, replay order and lifecycle checks:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --algebra-only
# Fixed 64/8/4-seed changing-motion screens at 12/24/48 observations:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --state-aware-screen
# Same inputs without separately anchored omitted families:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --state-aware-global-screen
ctest --test-dir hexapod-server/build-tests -R '^relative_navigation_(conditional_trajectory|fault_bound_contracts)$' --output-on-failure
```

`conditional_covariance_error_bound` carries one all-camera auxiliary Gaussian
per declared gain node. Adding `conditional_mean_error_bound` carries the
all-fault extreme and cumulative innovation NIS, bounding the possible means
and covariances of discarded histories **together**. Optional
`maximum_error_families` (0–128; screen uses 64) separately anchors recent
omissions. Eviction transfers their complete upper evidence into the global
node bound, never deletes it. These auxiliaries are not posterior components
and are never used to fit a Gaussian to the mixture. All settings default off
and exist only in the test-support header, not server configuration.

The fixed twelve-observation regression now completes at the unchanged
1,024-component cap and 0.005 error allowance. Broader screens still withhold
some short and all tested longer histories. **Not a runtime solution or full
unblock.** The contract CTest verifies safe refusal, deterministic work/storage
bounds and all-run accounting; its success does not mean the JSON
`availability_gate_passed` is true. Unavailable runs remain unknown PIT `[0,1]`,
not removed from calibration denominators. Ordinary floating-point audits are
not a formal numerical certificate or a physical sensor qualification. See the
[state-aware checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#state-aware-omitted-fault-bounds-and-anchored-families--2026-10-15).

### Joint-history search and mixture-reduction feasibility (test-only)

From repository root:

```sh
cmake --preset tests -S hexapod-server
cmake --build hexapod-server/build-tests --target test_relative_navigation_conditional_trajectory -j2
# Exhaustive small-case algebra, partition, covariance and failure audits:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --history-search-audit
# Actual omitted-probability census and seven prespecified failure cases:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --history-feasibility
# The same 64/8/4 changing-motion seeds used by the preceding references:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --history-screen
ctest --test-dir hexapod-server/build-tests -R '^relative_navigation_history_search_(audit|feasibility)$' --output-on-failure
```

The new batch reference recomputes complete observation-history evidence for
disjoint partial fault assignments. Known leaves supply retained evidence and
unresolved subtrees supply an upper remainder. A deterministic data-informed
incumbent variant partitions its complement without dropping any possibilities.
Limits: 48 raw observations, 4,096 frontier entries, 1,024 retained leaves and
16,384 observation factorizations per screen query. Inputs require the declared
synthetic joint model and ordered independent camera/fault noise; the fixture
adapter rejects missing/censored, duplicate and mismatched records. This is not
an indefinitely running filter, real sensor timing qualification or a restart
that forgets calibration.

Runnalls-cost reduction compares adjacent and exhaustive within-gain-node pair
selection. Its direct original-to-final-cluster KL witness, converted through
Pinsker, is a **single-query** event-error bound, not accumulated pairwise KL
errors or a future-update guarantee. Search uses 0.0025 when reserving the other
half of the unchanged 0.005 allowance for compression to 64 components.

The search completes 62/64 short cases, but none of the 24/48-observation cases.
Only 7/64 short inputs meet the combined search-plus-64-component-reduction
allowance. It also fails on two short seeds handled by the earlier reference:
**not a drop-in replacement or runtime solution**. Safe-refusal CTests can pass
while availability gates remain red. Confidence/control flags and production
defaults remain unchanged. See the
[feasibility checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#joint-history-search-and-mixture-reduction-feasibility--2026-10-15).

### Complementary certificate selection (offline only)

From repository root, after building the trajectory test above:

```sh
# Exact small-case and invalid/partial/mismatched-certificate checks:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --certificate-selector-audit
# Seven complementary failures, including exhaustive omitted-mass checks:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --certificate-selector-cases
# Unchanged 64/8/4 input screen; reports both methods' work, including refusals:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --certificate-selector-screen
ctest --test-dir hexapod-server/build-tests -R '^relative_navigation_certificate_selector_(audit|cases)$' --output-on-failure
```

Both methods start independently from the same finite prior and complete raw
history. Selection compares their complete Gaussian observation/output programs
and returns **one** posterior with the smaller valid event-error upper bound
(ties prefer the anchored reference). It neither multiplies nor averages the
posteriors. A refused prefix is not a complete-query certificate. Malformed,
incompatible or authority-bearing candidates fail closed, even if the other
candidate is valid. These are internal audited adapters, not an API that can
authenticate arbitrary caller-supplied bounds or real packet provenance.

If `TV(P,Q_i) <= e_i` holds pointwise for the same complete query, selecting one
`Q_i` with `e_i <= 0.005` preserves that bound. No extra likelihood or selection
conditioning is applied. This argument does not convert statistical confidence
claims into deterministic bounds; the existing ordinary-floating-point audits
are not formal interval proofs or physical qualification.

Results: **64/64** short inputs available, **0/8** at 24 observations and **0/4**
at 48 observations. Both methods always run in this comparison; combined wall
cost includes their work, model construction, copying and selection, but not
the independent exhaustive audit. No online replay, retirement or runtime
attachment is added. Limits, the 0.005 allowance and confidence/control flags
are unchanged. A passing refusal-contract test is not a passing long-history
availability or latency gate. See the
[selector checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#complementary-certificate-selector--2026-10-15).

### Bounded approximate Gaussian-sum smoother (test-only)

This is the explicitly approved approximate alternative, **not** a relaxed
retained-mass certificate or a runtime sensor aid. From repository root:

```sh
cmake --preset tests -S hexapod-server
cmake --build hexapod-server/build-tests --target test_relative_navigation_conditional_trajectory -j2
# Exact/no-merge, moment-preservation, retirement, replay and evidence guards:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --approximate-audit
# Same 64/8/4 input screen as both certificate methods:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --approximate-screen
# Independent streaming generator: normal, burst/mixed-cadence, missing/recovery:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --approximate-continuous
# 128 independent matched runs and 128 deliberately wrong-bias-prior controls:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --approximate-calibration
ctest --test-dir hexapod-server/build-tests -R '^relative_navigation_approximate_smoother_' --output-on-failure
```

The existing conditional trajectory implementation has a test-local
`approximate_fixed_lag` option, mutually exclusive with all retained-error
certificate settings. Every persistent gain node and every recent four-packet
fault pattern survives. Older alternatives within the same node/recent pattern
are moment-matched over the **complete** cloned state and persistent image
bias; no probability mass is pruned and calibration is not reset at retirement.
New readings revise recent fault probabilities through joint conditioning.
This is a fixed-regime-lag Gaussian-sum moment-projection implementation, not
a claim to reproduce Barber's full expectation-correction algorithm.

Screen settings use nine finite gain nodes, four recent raw fault slots,
144 live components, at most 288 pre-merge branches, four public trajectory
knots, at most nine workspace knots, and the existing bounded replay journal.
The recent-label lag advances on raw readings, not missing slots. Supported
test settings allow 4–6 recent slots only when the component cap can represent
every node/pattern (cap at most 1,024). Current-window fault bits are never
merged inconsistently. Dynamic allocation is still used; bounded dimensions
do not imply allocation-free or hard-real-time operation.

Results expose nominal mixture CDFs/quantiles, but set
`approximate_uncertified=true`, `approximation_error_upper=NaN`, and both
authority flags false. Certified CDF bounds and certified intervals are
unavailable. The reported log evidence is approximate after projection,
not an exact value or retained-subdensity lower bound. Do not use a passing
availability/calibration CTest to assert physical confidence.

The optimized approximate replay audits every complete live **and anchor**
mixture before committing it, rather than repeatedly auditing each transient
covariance. Positive observation noise, finite-value and diagonal checks remain;
there is no jitter, covariance clipping or change to the Joseph arithmetic.
The test-only `audit_every_intermediate_covariance` comparator checks each
transient too; audits compare the resulting weights/means/covariances bitwise.
Exact/certificate modes retain their original per-update covariance audits.

Pure approximate predictions can propagate the already conditioned live
mixture while maintaining the same canonical replay anchor/fold schedule.
Every observation update still replays from that anchor; post-update results
are bitwise identical to the full-prediction-replay comparator. Gyro-only
means/covariances are compared within numerical tolerances. The test-local
`cache_approximate_predictions=false` setting disables this optimization for
comparison; strict modes ignore it. Work counters count actual factor replays.

The continuous test reports a prospective **20 ms p99** processing screen for
nominal 50 Hz observations, not qualification for the server's 5 ms control
loop or faster mixed-cadence deadlines. Run latency measurements without
parallel workloads before drawing performance conclusions. Raw freshness,
source/epoch fences, declared missingness, censoring rejection and immutable
evidence identity remain enforced. Real gyro/geometry/timing/noise uncertainty,
continuous gain priors, correlated-fault confidence and physical use remain
separate work. See the
[approximate checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#bounded-approximate-smoother--2026-10-15).

### Asynchronous observation-only smoother worker

Run from the repository root after building the server's `tests` preset:

```sh
cmake --build hexapod-server/build-tests --target test_observation_worker test_relative_navigation_conditional_trajectory -j2
hexapod-server/build-tests/test_observation_worker
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --shadow-worker-integration
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --shadow-worker-pressure
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --shadow-worker-asynchronous
# Per-record cadence, delayed-prefix handling, long outages and repeated pressure:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --shadow-worker-cadence
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --shadow-worker-streaming
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --shadow-worker-outage
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --shadow-worker-sustained-pressure
# Numerical cache audit and deterministic timing-accounting checks:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --shadow-worker-cache-audit
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --approximate-workspace-audit
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --shadow-worker-deadline-accounting
# Run separately from builds/sanitizers: seven controlled CPU-load cases.
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --shadow-worker-deadline-profile
# Same matrix, but exit nonzero if either isolated-worker timing screen fails:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --shadow-worker-deadline-isolation
# Longer 1,024-frame trial: pin only the worker, and require the timing screen.
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --shadow-worker-streaming-isolated
# Same stream and worker affinity, allocating implementation as a comparison:
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --shadow-worker-streaming-isolated-allocating
ctest --test-dir hexapod-server/build-tests -R '^(observation_worker|relative_navigation_shadow_worker_.*)$' --output-on-failure
```

`include/utils/observation_worker.hpp` supplies a reusable single-producer,
bounded FIFO and one background processor, with nonwaiting diagnostic snapshot
reads. The declared observation/replay adapter lives in
`tests/support/relative_navigation_shadow_worker.hpp`, not `RobotRuntime`.
It runs the existing approximate smoother, preserving its gain/bias and recent
fault history. **Live sensor hookup is not enabled**: physical inputs do not yet
satisfy this model's exact gyro/geometry/exposure/noise assumptions. There is no
new production flag, wire format, estimator write, navigation or motor callback.

The adapter publishes bounded snapshots containing current pose/velocity/bias
mean and covariance, gain-node and recent-fault probabilities, source identity,
pose and raw-evidence timestamps/sequences, model reason and work counts.
Approximation is explicitly uncertified; confidence/control authority and event
error certificates remain unavailable. Producer events and snapshot payloads
are fixed-size copies; the processor still uses bounded-dimension dynamic
allocation. This is not a hard-real-time or allocation-free solver claim.
Generic event/payload types must be self-contained values without borrowed
pointers; trivial-copyability alone cannot enforce that ownership contract.

Queue policy is deliberately loss-aware:

- Default FIFO capacity is 16 events, plus one original overflow item and one
  in-flight event. Prediction, plan and raw observation each count as events.
- A retained overflow immediately fences old and in-flight publications.
  `retryPending()` resubmits that exact item, including its original admission
  and host times. A subsequent `submit()` also attempts this retry first.
- Retrying does not reset the smoother or renew freshness. Only a complete
  result at or beyond the publication fence can become visible again.
- If another item cannot be retained, `InputLost` is sticky: processing stops,
  snapshots are unusable, and no input is silently discarded or replaced by a
  prior reset. Recovery requires an explicitly established complete new session
  or external history-recovery mechanism; neither is automated here.
- Rejected source/epoch/calibration changes, exceptions and clock reversal also
  invalidate publication. Missing/prediction/duplicate events cannot manufacture
  a raw-evidence timestamp. Freshness includes original evidence age, queue time,
  processing and time since publication; stale retained inputs are still
  processed for continuity, but their output is not reported as fresh.

`trySnapshot()` never waits for processing; a contested publication copy is
reported as `SnapshotBusy`, with no usable payload. `requestStop()` only signals
and fences publication; it never invokes registered processor cancellation
callbacks. `join()` is a **blocking lifecycle operation**, performs cooperative
cancellation and waits for the bounded in-flight call. It must not run on the
control loop. A processor must perform bounded local work, not unbounded I/O;
there is no hard-kill guarantee for a broken or hung processor. Use one producer
and own its lifetime externally; snapshots do not grant leases against a fault
that happens after the read returns. Statistics are eventual counter snapshots,
not a transactional state dump. Source host timestamps must be nondecreasing;
the injected queue-age clock must also be monotone.

Tests compare background and synchronous posterior moments/learned nuisance
weights, delayed delivery, duplicate handling, missingness/recovery, three source
fences, deterministic pressure/retry, second-overflow failure, freshness,
exceptions, shutdown and concurrent readers. The 50 Hz trial reports admission
latency and queue/processing/age metrics; it is a short WSL scheduling screen,
not Pi, loaded-CPU or production deadline qualification.

The test-local adapter also offers explicit `ShadowCaptureMode::OrderedPerRecord`.
The existing four-record path remains the comparison/default constructor mode;
`--shadow-worker-streaming` exercises the new per-record path. Each capture is
declared **before** its value is received, then committed as its own complete
transaction. This changes neither the Gaussian equations nor the persistent
gain/bias prior or recent fault-label lag. It does not call an incomplete
four-record schedule complete, relax 50 ms freshness, or reset nuisance history.

Out-of-order delivery uses eight bounded outstanding declarations/records and
an eight-entry committed-identity cache. Only the fully received chronological
prefix is drained; original acquisition/receipt times are preserved. No new
result is published while declarations remain unresolved. An older previously
published pose can remain readable only under its original timestamp/age rules.
Duplicate committed identities are idempotent; altered/expired/undeclared IDs,
invalid raw noise, unqualified missingness, censoring, buffer overflow and
exposure-retention expiry are rejected. No reading is silently skipped. The
clone-retention contract must cover the oldest delayed exposure; an eight-entry
holding buffer does not extend a four-knot model's accepted delay. Only the
explicit delayed tests use eight retained knots. Long flow outages recover
without a new prior **when** missingness is explicitly qualified and gyro
observations continue. A missing gyro interval remains fail-closed and needs a
separately justified reacquisition contract.

Snapshots now retain the last genuine raw flow sequence across all-missing
transactions, matching the existing raw-evidence timestamp. The paced tests
report publications separately from usable polls and previous-frame readiness.
`timely_50hz_screen_passed` requires every non-priming poll to contain at least
the previous raw frame, with zero stale completions, overloads or lost events.
This timing screen is reported separately from the functional CTest verdict;
functional success is not a hard-deadline or physical-accuracy qualification.
The sustained-pressure test deliberately controls worker permits and a logical
age clock: it verifies loss/age/history policy, not operating-system CPU limits.

#### Deadline budgeting and explicit scheduling

`WorkerSettings::affinity_cpu` defaults to `-1` (ordinary OS scheduling).
An explicit nonnegative value pins **only the worker thread** to an allowed
Linux CPU before any processing. An unavailable/unsupported request yields
sticky `SchedulingUnavailable`, zero processor calls and no usable result;
it never silently falls back. The producer's CPU mask and system priorities
are unchanged. Affinity does **not** reserve a core or prevent host/hypervisor
pauses. Deployment resource isolation and longer timing qualification remain
separate work; this is not an enabled server configuration option.

`TrajectorySettings::cache_chronological_updates` is an explicit approximate-only
test option, default false. Ordered streaming/profile benchmarks enable it.
It conditions a strictly new current-time factor on the already conditioned
mixture instead of replaying the whole journal. The canonical anchor and every
raw factor remain retained under the existing bounds. After at most the recent
fault lag (four) cached raw updates, a canonical checkpoint bounds accumulated
roundoff; delayed/reordered fixed windows use canonical replay. Exact/certified
paths ignore the option. Every newly committed state and prediction anchor
still receives the full finite/PSD audit; raw updates reuse only an identical,
already-validated anchor. Cache tests compare full clone means/covariances,
component probabilities, evidence and canonical anchors, not only current pose.

The profiling probe separates producer lateness, queue wait, service wall time,
thread CPU time and wall-minus-CPU time. The last is a scheduling proxy, not a
complete attribution of host pauses. Response time runs from scheduled source
acquisition to processor completion **before the generic publication copy**;
the independent previous-frame poll includes actual publication readiness.
Producer admission/receipt timestamps use actual elapsed time, including delayed
wakeups; nominal cadence cannot renew freshness. Event-kind sample counts and
partial/faulted runs are retained in JSON output.

Seven predetermined cases compare cache off/on, zero/one/two same-CPU busy
threads, and an optimized worker on a different CPU from one/two busy threads.
The explicit isolation gate requires all 256 frames / 768 events, every
non-priming previous-frame poll ready, raw response p99 below 20 ms, and zero
overloads/lost events/stale completions. It is intentionally separate from
ordinary functional CTest success: shared-CPU failure is measured, not relabelled
as a pass. Successful isolated short trials do not qualify Pi timing, physical
accuracy, unrestricted CPU contention or control authority. See the
[campaign deadline checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#deadline-budget-and-worker-scheduling--2026-10-16).

`--shadow-worker-streaming-isolated` extends the existing 1,024-frame stream with
explicit worker-only affinity to the second allowed Linux CPU. The producer's
mask is unchanged. It reports requested/applied affinity and producer wakeup
lateness, and exits nonzero on any next-frame miss, overload, lost input, stale
completion or producer wakeup delay of a full 20 ms frame. It does not reserve
that CPU. Ordinary `--shadow-worker-streaming` keeps default OS scheduling and
reports its timing verdict without asserting a deadline pass.

#### Approximate numerical workspaces

`TrajectorySettings::reuse_approximate_workspace` defaults to true **only for
the test-local approximate trajectory implementation**. False selects the
original allocating path for comparison; strict/certified modes ignore it.
Both raw fault branches share the same parent `P Hᵀ` projection, measurement
rows and residual. Each branch still computes its own innovation, gain,
likelihood and Joseph covariance with the original operation order. There is
no probability pruning or change to the fault-history model.

Each trajectory owns its rebuild/anchor buffers, branch/group buffers,
transport/merge storage and PSD-check scratch. Buffers are never global or
shared between workers. Reserve bounds come from the existing maximum knot and
component counts, not a new state-size limit. This trades retained bounded
memory for less allocation churn; it is not an allocation-free solver claim.
Every committed live state and new anchor still receives full finite/PSD
validation, with unchanged symmetry/pivot tolerances and no jitter or repair.
Only validated states swap into the published model; scratch never aliases
the committed input Gaussian.

`--approximate-workspace-audit` compares complete live/anchor Gaussian arrays,
weights, labels and evidence against the allocating path, including changing
motion, missing observations, delayed delivery and bounded-storage warm-up.
It also checks the prepared Gaussian kernel through dimension 102 and invalid
noise/PSD/alias rejection. The paced modes now report Linux process CPU time
across producer and worker, including a per-frame average. An unavailable CPU
clock is labelled unsupported, not interpreted as zero computation. Run paired
allocating/workspace timing trials separately from builds and sanitizers.
No live sensor, server configuration or control authority is enabled.

#### Explicit shadow-session recovery and server health

`utils/observation_session.hpp` adds a server-side lifecycle boundary around
the existing observation worker. It defaults disabled. Explicit construction
requires a `Synthetic` or `QualifiedReplay` source and nonzero manifest ID;
live-source activation is rejected. These are caller declarations, not physical
authentication or a real acquisition/noise qualification. The numerical
trajectory and its adapter remain test-local; production does not include test
headers or start this model from real sensor receipt times.

One producer submits immutable events with their original host times. A separate
fixed-capacity journal stores each event **before** worker admission, including
an event which the worker cannot retain. The default journal is 256 entries
(compile-time bound 1–4096), not an unbounded history. A quiescent checkpoint
owns the complete processor/model state, including learned nuisance/fault
history, pending captures and duplicate identities. There is no fresh-prior
factory or automatic recovery.

Lifecycle operations require the producer to be paused and belong on a
management thread, **never** the bus/control loop:

- `checkpoint()` returns `Busy` until every admitted event is processed, with
  no in-flight/queued/staged work. It joins the worker, clones its complete
  state, resumes from that state, then retires only the covered journal prefix.
  Checkpoint before the journal fills. Rotation temporarily withholds output.
- `recover()` explicitly joins a failed worker, clones the last checkpoint and
  reprocesses the entire retained journal in order with original host times.
  A rejected event, invalid gyro gap, exception, incomplete journal or known
  clock reversal cannot be cleared by retry. Success starts a new publication
  generation but publishes **none** of the replayed results. A subsequent
  submission is needed; original raw freshness still controls availability. A prediction
  or duplicate cannot renew its source timestamp.
- `noteInputLost()` marks an actual source gap. Journal exhaustion, concurrent
  producers or submission during exclusive lifecycle work also fence history.
  Those cannot be repaired by reconstructing data from later flow or by
  redrawing calibration priors. Independent joint-prior reacquisition for such
  unknown history remains unsupported here, not silently approximated.
- `stop()` joins and fences the service. `submit()`, `retryPending()`,
  `trySnapshot()` and `snapshotHealth()` use nonwaiting admission/read paths;
  management work returns an unavailable/busy view to readers. Health readers
  can run concurrently with the producer without consuming journal entries.

This trades checkpoint storage and explicit management work for recoverability;
it is not a hard-real-time, zero-allocation or arbitrary-outage guarantee.
Checkpoint/replay cloning must own numerical state; adapters must not share
mutable filter state between clones. The generic worker retains its
sticky `InputLost` semantics; a new worker is constructed only by this explicit
complete-history lifecycle.
Checkpoints and journals are in-memory only; this is not crash/reboot recovery.

For observation-only server integration, inject an
`IObservationSessionHealthSource` through
`ControlConfig::telemetry.relative_navigation_shadow` (forwarded by RobotControl)
or directly through `TelemetryPublisherConfig::relative_navigation_shadow`. The existing publisher
then emits an optional `relative_navigation_shadow` health object. It is absent
by default. It reports source/manifest, state, generation, checkpoint/journal
progress, recovery and replay counts, worker timing/loss/pressure/freshness and
affinity. Worker counters accumulate across generations; replay calls have a
separate `replayed_events` counter. Result sequence is worker-generation-local;
pair it with `generation`. The health object contains **no pose** and hard-codes
confidence/control authority false. It never writes RobotState, navigation or
joint targets. No CLI live activation or configuration switch is added.
The injecting owner manages session checkpoint/recovery/stop explicitly;
RobotControl forwards health only and never starts or resets the model.

Software-only tests, from the repository root:

```bash
hexapod-server/build-tests/test_observation_session
hexapod-server/build-tests/test_relative_navigation_conditional_trajectory --shadow-session-recovery
hexapod-server/build-tests/test_observation_session_telemetry
```

The numerical recovery test compares complete live/anchor state with the
uninterrupted oracle after injected queue loss. It also checks pending-capture
and duplicate-cache checkpoints and rejects unknown gyro history. The server
test exercises real publisher datagrams over local loopback only; it sends no
sensor, relay or motor commands.

#### Managed ingress and software-only fusion replay

`utils/managed_observation_session.hpp` automates that lifecycle for declared
synthetic/replay inputs. Its management thread is the underlying session's sole
producer. It waits for quiescence and rotates a complete checkpoint before the
journal fills; the upstream producer need not stop submitting during the clone.
Defaults are a 32-event fixed ingress FIFO, a 256-event journal, checkpoint every
128 events, and a 500 microsecond management poll. Polling sleeps; it is not a
busy-wait or a 500 microsecond deadline guarantee. Capacities are compile-time
bounded. One event at a time is forwarded to the numerical worker.

Each retained entry preserves its event bytes, original host receipt time and
original **same-local-clock** ingress admission time. The worker/session
`submitRetained()` API is for trusted in-process buffering, not remote timestamp
conversion. Upstream/checkpoint waiting contributes to the existing 50 ms age
limit. No dispatch, replay, checkpoint or worker restart freshens evidence.
Age/clock checks remain in force across generations. Actual ingress overflow,
source loss, producer contention or reversed timestamps fence the history;
there is no overwrite, eviction, missingness substitution or fresh-prior reset.

`requestRecovery()` is nonwaiting and accepted only while awaiting recovery.
The management thread must replay complete retained history successfully before
resuming ingress. No automatic source-fault recovery is performed, and a request
made while healthy cannot authorize some later unrelated fault. `requestStop()`
fences output immediately; `join()` belongs outside the control loop and waits
for bounded in-flight processor/clone work. The manager does not preempt a clone.
Direct users of `ObservationSession` still must pause their producer for its
lifecycle calls; the manager supplies that ownership boundary.

The existing optional server health object gains `manager` counters only when
the injected source is managed: ingress admitted/forwarded/queued/peak/lost and
capacity, checkpoint/recovery counts, maximum clone duration and phase. Phase
values: 0 running, 1 checkpointing, 2 awaiting recovery, 3 recovering, 4 input
lost, 5 stopped. Counters are nonblocking diagnostic samples, not an atomic
transaction across threads. No pose or new authority is added. Main-server
startup/configuration remains unchanged; nothing auto-connects real sensors.

From the **repository root**, after configuring/building server tests:

```bash
cmake --build hexapod-server/build-tests --target replay_fusion_shadow
hexapod-server/build-tests/replay_fusion_shadow --steps 64 --checkpoint-every 24
hexapod-server/build-tests/replay_fusion_shadow --steps 64 --seed 970101 \
  --write-fixture /tmp/fusion-synthetic-new.json
hexapod-server/build-tests/replay_fusion_shadow \
  --fixture /tmp/fusion-synthetic-new.json --burst-frames 4
```

The destination must not exist (including symlinks). This **tests-build-only**
runner accepts only canonical `synthetic_known_geometry_v1` JSON fixtures,
not native/physical sensor captures. `--steps` is 1–256; `--seed` is an unsigned
64-bit integer. Neither can override a loaded fixture. `--checkpoint-every` is
1–63; `--burst-frames` is 1–4. Inputs are capped at 4 MiB and checked for source,
version, identities, complete generator values, duplicate/unknown keys, changed
ordering and trailing content. Unsupported flags (including hardware/device or
remote-host options) reject. The FNV-1a fingerprint identifies canonical content;
it is **not cryptographic authentication**. No live capture/qualification is
inferred from declaring a manifest.

The runner compares complete live/anchor Gaussian state against uninterrupted
inference, then exercises the normal telemetry publisher over an ephemeral
local loopback socket. It initializes no hardware bridge, relay or controller.
The synthetic age clock and bounded burst pacing test functional retention and
staleness, **not 50 Hz wall-clock availability**. Checkpoint copies include
additional test-only immutable audit exports; their timing is not a production
CPU/RAM qualification. A larger count does not remove freshness failures.

#### Shared-input uncertainty (test-local only)

Two complementary checks now cover shared gyro, height, attitude and raw-flow
uncertainty without changing the production estimator:

- `test_relative_navigation_shared_inputs` propagates a complete joint input
  covariance through the sensor projection and accumulated yaw over at most
  eight captures. Cross-sensor **and cross-time** terms are retained. Reusing
  gyro/attitude in flow compensation and propagation is one correlated error,
  not two independent noise additions. Persistent height/bias/gain cannot be
  repeatedly redrawn and averaged away. This is a first-order covariance oracle,
  not a posterior or a calibrated physical confidence interval.
- `test_relative_navigation_shared_trajectory` conditions a declared finite
  joint prior on raw exposures. Up to nine persistent hypotheses cover nominal
  minus true gyro XYZ, height and roll/pitch errors. Each has its own conditional
  flow gain/bias/initial-motion prior and original bounded approximate trajectory.
  The resulting 15-coordinate moments include position, velocity, flow bias,
  relative yaw, input errors and gain, with between-hypothesis cross covariance.
  It never prunes invalid nodes, redraws a prior, double-counts old likelihood
  evidence or substitutes arbitrary independent noise inflation. The single
  zero-error hypothesis reduces to the existing known-input model.

The second model is an **offline finite-persistent-error prototype**, not
continuous/white/coloured sensor-noise marginalization. It multiplies trajectory
CPU/RAM by the number of hypotheses and has not been cadence/resource-qualified
or connected to the managed server runner. Its declared priors are synthetic,
not inferred from hardware. World acceleration is still a supplied known input;
shared accelerometer/gravity-removal uncertainty is not modeled here. Optical
flow alone cannot separately identify height, gain and planar velocity, nor
establish absolute heading: the result remains dependent on its declared joint
prior. Unknown gyro history, raw freshness, conditional
approximation limits and false confidence/control authority remain unchanged.
Next gates are joint-noise coverage/calibration, shared-model checkpoint/replay
equivalence and a measured resource envelope before considering integration.

#### Shared-input coverage campaign (offline)

The bounded coverage experiment now distinguishes calibrated behaviour **under
the declared finite prior** from failures outside it. From the repository root:

```bash
cmake --build hexapod-server/build-tests --target test_relative_navigation_shared_coverage
hexapod-server/build-tests/test_relative_navigation_shared_coverage --contracts-only
hexapod-server/build-tests/test_relative_navigation_shared_coverage --runs 128 --steps 24
hexapod-server/build-tests/test_relative_navigation_shared_coverage \
  --runs 256 --steps 24 --seed 980901 --case matched_persistent
```

The tests-only executable emits JSON lines. Flags: `--runs` 16–1024; `--steps`
even, 16–64; `--seed` unsigned 64-bit (including the run range); `--case` is `all`
(the original six profiles), `expanded` (all nine), or one of
`matched_persistent`, `matched_missing_delayed`,
`continuous_prior_challenge`, `varying_input_challenge`,
`wrong_height_prior_35mm`, `nonlinear_exposure_challenge`,
`continuous_missing_delayed`, `stochastic_input_drift`, or
`stochastic_input_drift_missing_delayed`. `--model` selects `finite` (unchanged
default), `continuous-zero` (known-input reduction audit),
`continuous-persistent`, or `continuous-drift`. `--update` selects the unchanged
`single-linearization` baseline, the explicit continuous-model-only
`domain-safe` bounded-tangent-coordinate experiment, `adaptive-fractions`, or
`progressive-eighths` (the two rejected subdivision comparators). Defaults are 128 runs,
24 steps, seed 971901, finite model, all six original cases. `--contracts-only` is exclusive. Fewer than
128 runs are a functional pilot, not statistical acceptance. No hardware, remote
endpoint or production configuration option is provided.

Each independent history draws its persistent **joint** input/gain prior and
conditional initial Gaussian motion/bias. Known acceleration plus independently
sampled process increments generate changing motion. Separate random streams
generate raw camera noise and randomized probability-integral transforms (PIT).
The independent explicit rotation/range/lever-arm renderer does not call the
estimator's image predictor or projection rows. This is a declared discrete-time
known-input experiment, not a full physical sensor/accelerometer simulation.
The nonlinear challenge uses eight sub-slices per integration interval instead
of the model's midpoint approximation. Gyro remains known conditional on each
input-error hypothesis; shared gravity-removal/accelerometer errors remain out.

The audit scores the **nominal Gaussian mixture**, not Gaussian bands inferred
from its moment covariance. Continuous motion coordinates use mixture CDFs and
quantiles; zero-variance atoms (including finite-model input/gain/yaw) use
randomized PIT with left/inclusive CDFs. The continuous candidate also carries
within-component yaw/input covariance. Point-mass equal-tail bands may
conservatively exceed 95% coverage. Five
motion coordinates use 99% marginal bands with a Bonferroni joint target of at
least 95%. The reported moment-based five-dimensional ellipsoid is diagnostic
only and is not assumed calibrated for a non-Gaussian mixture. Singular moments
are reported unavailable, without jitter or a pseudoinverse.

Frames 4, 12 and the final frame are scored separately; they are not counted as
independent trials. Marginal and joint coverage use **all attempted histories**.
PIT, RMSE and band width are labelled available-only, with explicit missing
counts, seeds and reasons. Wilson intervals are descriptive pointwise intervals;
the matched-model screen uses family DKW allowances for PIT and exact one-sided
binomial lower-tail tests against 95% coverage (family alpha 0.01 divided across
31 checks × 3 endpoints × 2 matched cases). These are finite-sample rejection
screens, not proof that true coverage is at least 95%; no empirical threshold is
fitted to the observed success rate.
The known outage at frame 12 remains in the all-run denominator and is explicitly
excluded from freshness-eligible calibration checks, not selected after scoring.
Failed matched screens do not suppress later cases; the final exit status fails.
Misspecified-prior challenge failures are retained as results, **not** turned
into successful uncertainty qualification by a green harness test.

Negative controls ignore shared inputs while retaining the same flow-gain/bias/
motion marginal, or introduce an unmodelled 35 mm height offset. A separate
unobservable height/gain case confirms that repeated flow alone cannot collapse
that ambiguity. Pending-capture copy/reordered replay, exogenous missing data,
stale evidence and duplicates are also checked without resetting priors.

Initial 128-history results pass the two finite-model screens but show joint
coverage around 68% for continuous off-grid errors, 30% for drifting errors and
4% for an unmodelled 35 mm height offset. Thus the finite bank is **not suitable
as a general physical uncertainty model**. Results and confirmation runs are in
the [campaign](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#shared-input-coverage-results--2026-10-16).
All confidence/control/deadline flags stay false; no aiding default changes.

#### Continuous shared-input prototype (offline)

The explicit continuous models retain correlated gyro XYZ, height, roll and
pitch errors **inside** each conditional Gaussian, jointly with cloned position,
velocity, relative yaw and persistent image bias. The same gyro/attitude errors
drive yaw and raw-flow prediction; their uncertainty is not replaced by an
independent per-packet camera-noise addition. Flow gains remain discrete nodes.
This is a first-order nonlinear Gaussian-sum approximation, not certified
continuous marginalization or a production replacement.

From the repository root, after configuring the server tests preset:

```bash
cmake --build hexapod-server/build-tests --target \
  test_relative_navigation_continuous_inputs test_relative_navigation_shared_coverage
hexapod-server/build-tests/test_relative_navigation_continuous_inputs
hexapod-server/build-tests/test_relative_navigation_shared_coverage \
  --model continuous-persistent --case continuous_prior_challenge --runs 128 --steps 24
hexapod-server/build-tests/test_relative_navigation_shared_coverage \
  --model continuous-drift --case stochastic_input_drift_missing_delayed --runs 128 --steps 24
```

Each history starts with the existing three scenarios × two conditional gain
nodes. Continuous residuals use two independent standard normals with loading
rows `(gyroX, gyroY, gyroZ, height, roll, pitch)`:
`[(.003,0),(-.004,0),(.012,0),(0,.004),(.004,0),(0,-.003)]`.
The persistent model holds these errors fixed. The drifting model also adds
correlated discrete random-walk increments with covariance `Q × dt`, where the
loading per square-root second is
`[(.010,0),(-.008,0),(.040,0),(0,.020),(.015,0),(0,-.012)]`.
Full initial/process covariance matrices and the chosen model are emitted in
each JSON result. These are declared **synthetic** priors, not measured sensor
defaults; no truth-dependent switching or fitted covariance multiplier is used.
The model's two matched profiles are selected explicitly by `--model`; other
profiles remain diagnostic challenges, even when their calibration fails.

Bounds: four 11-coordinate clones plus two static image-bias coordinates (46
Gaussian dimensions), at most nine combined prior/gain nodes and 16 recent-fault
components per node (144 maximum; 96 for this six-node fixture). Older fault
histories are moment-merged without dropping probability mass or resetting the
prior. Full finite/PSD validation is retained. One or two declared capture slots
are buffered, then predictions and raw observations commit in chronological
order; reversed receipts and copying an unfinished window must preserve the
complete resulting mixture. This adds up to a two-slot window's diagnostic
latency; it is not a 50 Hz deadline claim. Unknown gyro history, source/mount
changes, conflicting IDs, incomplete captures or invalid joint covariance fence
the instance. No automatic reacquisition/reset is implemented. Original raw
freshness limits, duplicate handling and outage accounting remain unchanged.

Continuous height/velocity scale ambiguity is tested separately: repeated flow
alone must not remove its joint prior variance. The four continuous coverage
CTests cover persistent/drifting inputs with and without missing/delayed raw
flow. Initial persistent-error coverage improves from 68.0% to 94.5% on exactly
the original 128 histories, with an independent 256-history confirmation. This
is compatibility with finite-sample calibration screens, not proof of 95%
physical confidence. The wrong-height and out-of-model drift controls still
fail calibration. Broader drift screens also expose a current **availability
blocker**: tiny incompatible Gaussian branches can leave the supported model
domain and fence the whole mixture (2/256 independent short histories; 22/128
64-frame histories). Failed runs remain in all-run denominators. Their JSON
includes the rejected branch's log weight, identity, acquisition time and
height/attitude/gyro mean; no branch is discarded to recover availability.
Dedicated known-limitation regressions verify that this still fails closed;
a green contract test does not make the broader campaign green. See the
[continuous checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#continuous-shared-input-prototype--2026-10-16).

Not qualified: long-horizon/angle-wrap linearization, continuous gain uncertainty,
unknown acceleration/gravity-removal errors, actual acquisition/exposure noise,
physical priors, allocation/CPU/RAM/deadlines, or worker/journal integration of
this new model. No runtime setting, aid, navigation or safety authority is added;
all confidence/control/deadline qualification flags remain false.

#### Domain-safe nonlinear update (offline experiment)

Use the existing continuous coverage executable with `--update domain-safe`;
this flag is rejected for the finite bank. It never changes production fusion
or silently activates after a failed baseline update. From the repository root:

```bash
hexapod-server/build-tests/test_relative_navigation_shared_coverage \
  --model continuous-drift --update domain-safe --case stochastic_input_drift \
  --runs 256 --steps 24 --seed 980901
hexapod-server/build-tests/test_relative_navigation_shared_coverage \
  --model continuous-drift --update domain-safe --case stochastic_input_drift \
  --runs 128 --steps 64 --seed 990901
```

The current candidate defines a local Gaussian in tangent coordinates and
maps its input-error correction smoothly into the existing height/attitude
intervals and gyro ball. The map is identity to first order at its anchor,
not a clamp. Every retained clone is mapped; the complete covariance is
transported with the map's Jacobian, including gyro/height/motion cross terms.
The same raw observation is conditioned once, with its original camera/fault
noise. All prior/gain/recent-fault branches retain log-domain probability mass.
Predictions, missingness, source-history and freshness guards are unchanged.
An invalid chart/transport or unsupported pending input still fences the model.

This is an explicit **local-prior / Gaussian-projection approximation**: a
bounded push-forward is not exactly the former unbounded additive Gaussian.
Its mapped center and transported covariance are not exact nonlinear moments
or a globally bounded Gaussian confidence density. JSON labels that limitation;
all confidence/control/deadline flags remain false. Exact-boundary chart anchors
are not currently supported and fail closed. Do not infer physical aiding or
performance readiness from supported centers or a passing contract test.

The older `adaptive-fractions` and `progressive-eighths` options are offline
comparison tools, not automatic recovery paths. The latter removes the three
recorded failures but regresses drift calibration; adaptive subdivision still
stalls on an original failure. Their fractional likelihoods include the
required normalization constants, with total power exactly one before any
commit; no partial likelihood is published. Strong-nonlinearity and broader
coverage failures are retained, not replaced by availability-only success.
Qualification is tracked in the
[domain-safe campaign checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#domain-safe-nonlinear-update--2026-10-16).

#### Longer-history nonlinear uncertainty audit (offline only)

The 64-frame confidence gate remains red. No new update is promoted. Use the
existing coverage runner's `--timeline on` for per-even-frame bias, variance,
normalized-error and coverage diagnostics. Endpoints/gates are unchanged;
timeline frames are correlated diagnostics, not more independent trials.
`--fault-slots 5` or `6` explicitly retains more recent fault histories in the
continuous test model only; four remains the default. Finite-bank runs reject
that option unless it is four.

Explicit ablations are `--update chart-summary`, `chart-measurement`,
`chart-both`, `physical-measurement` and `joint-chart`. These are comparison
tools, not production modes or silent fallbacks. The first four are rejected
as fixes; `joint-chart` preserves affine support/scale ambiguity but its pilot
does not resolve long-history coverage. Unsupported integration points reject
the whole update; none are dropped. Spherical-radial cubature and transported
Gaussian summaries are approximations, not posterior certificates.

From the repository root, after building the tests preset:

```bash
hexapod-server/build-tests/test_relative_navigation_shared_coverage \
  --model continuous-drift --update domain-safe --case stochastic_input_drift \
  --runs 128 --steps 64 --seed 990901 --timeline on
# Above is an intentionally failing confidence screen, not a smoke test.
hexapod-server/build-tests/test_relative_navigation_nonlinear_moments
hexapod-server/build-tests/test_relative_navigation_nonlinear_moments \
  --propagation-reference
hexapod-server/build-tests/test_relative_navigation_nonlinear_moments \
  --conditional-reference
hexapod-server/build-tests/test_relative_navigation_continuous_inputs \
  --joint-chart-contracts
```

`--conditional-reference` freezes the strongest component at frames 4/12/32/64
of history 990901, samples yaw/input variables and integrates affine conditional
motion analytically. Two fixed independent 65,536-draw batches report moments,
normalized evidence, numerical reconstruction error and diagnostic Monte Carlo
SE/effective size. This checks a local update, not the whole trajectory's true
posterior. `--frozen-audit` retains the older importance-proposal comparator;
its late-history effective sizes are inadequate for precise claims.
`--cubature-contracts` deliberately reproduces the rejected coordinatewise
cubature ambiguity miss; it exits nonzero. `--physical-cubature-contracts`
passes that isolated ambiguity check but does not make physical cubature
domain-safe. All confidence/control/deadline flags stay false. See the
[latest audit and decisions](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#longer-history-nonlinear-uncertainty-audit--2026-10-16).

#### Posterior-aware frozen update (offline)

Build the new standalone `test_relative_navigation_posterior_update` target with
the server tests preset. It does not link to runtime fusion, modify the wire
protocol, or activate a worker/aid. From the repository root:

```bash
hexapod-server/build-tests/test_relative_navigation_posterior_update
hexapod-server/build-tests/test_relative_navigation_posterior_update \
  --frozen-integrated \
  docs/testing-baselines/hardware/fusion-nonlinear-frozen-updates-2026-10-16-01.jsonl
```

No arguments runs exact affine/ambiguity/invalid-state contracts and the
no-observation prior-reanchoring negative control. `--frozen-integrated` uses a
fixed prior, a differentiated posterior-aware proposal, and two fixed independent
262,144-draw importance integrations per snapshot to estimate the **original**
nonlinear likelihood. It reports full-covariance validity, selected moments and
diagnostic Monte Carlo errors; any unsupported draw rejects the whole integral.
It is expensive and explicitly not a real-time or confidence-qualified method.

`--frozen PATH` retains the rejected statistical-regression mean comparator;
`--frozen-differentiated PATH` retains the derivative-consistent variant without
integration correction. Both comparisons currently exit nonzero: neither passes
every frozen mean/variance/surrogate comparison. A fitted surrogate normalizer
is not the actual nonlinear evidence and is deliberately returned in a different
type from `GaussianUpdate`. There is no silent fallback between these options.

The integrated command's successful mean/evidence screen does **not** qualify
nonlinear joint covariance, the complete trajectory or the repeatedly re-created
bounded prior. The original 64-frame confidence failure remains open. See the
[posterior-aware campaign checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#posterior-aware-frozen-update--2026-10-16).

#### Persistent latent law and joint covariance (offline)

Build `test_relative_navigation_latent_law`,
`test_relative_navigation_nonlinear_moments` and
`test_relative_navigation_posterior_update` with the server tests preset.
From the repository root:

```bash
hexapod-server/build-tests/test_relative_navigation_latent_law
hexapod-server/build-tests/test_relative_navigation_nonlinear_moments \
  --joint-reference \
  docs/testing-baselines/hardware/fusion-nonlinear-frozen-updates-2026-10-16-01.jsonl
hexapod-server/build-tests/test_relative_navigation_posterior_update \
  --frozen-integrated \
  docs/testing-baselines/hardware/fusion-nonlinear-joint-reference-2026-10-17-01.jsonl
```

`--joint-reference PATH` reads, validates and reconstructs the original four
frozen states, then prints new version-2 JSONL to stdout. It does not overwrite
its input or capture a different trajectory. Two independent 65,536-draw batches
integrate conditional motion analytically and report **all 46 coordinates and
cross-time covariances**, with diagnostic Monte Carlo errors for covariance as
well as means/evidence. The existing `--frozen-integrated` command recognizes
this explicit joint-reference schema and checks the independent full covariance.
It rejects malformed joint data instead of silently reverting to marginal checks.
The fixed six-SE simultaneous numerical screen is not a statistical confidence
bound; three-SE exceedances and worst discrepancies are reported too. No physical
or coverage gate is relaxed. The older mean/evidence-only fixture stays valid and
unchanged, but still cannot qualify full covariance.

`PersistentLatentLaw` is an offline **law definition**, not a new particle filter
or worker mode. It retains the original latent prior and original likelihood
factors. Each measurement owns its acquisition-time view. Affine prediction,
independent Gaussian process augmentation, cloning, output selection and copying
do not reinterpret exported moments as a fresh prior. Hidden variables/factors
are retained; capacity exhaustion rejects the operation, never deletes history.
Callbacks must be pure and own immutable captures. Integration remains separate.

The contracts include repeated constant likelihoods, informative nonlinear
sequential-versus-batch updates, cross-time covariance, exact Gaussian evidence,
hidden-input factors, duplicate identities, atoms, invalid nodes and hard capacity
limits. **Nonlinear gyro/attitude propagation, component-bank rollout and bounded
history compression are not implemented in this law yet.** The 128-history,
64-frame confidence miss is not closed or rescored. No sensor/control/worker mode,
wire change, default change or physical work is part of this batch. See the
[campaign checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#persistent-latent-law-and-joint-covariance--2026-10-17).

#### Chronological latent reference (offline)

`test_relative_navigation_latent_trajectory` adds a separate chronological
reference over the original initial/process Gaussian variables. It retains all
six input/gain nodes, shared acquisition-time exposure slices and original
packet likelihoods. Fault labels are summed analytically inside each likelihood;
they are not chosen, pruned or replaced by moment-matched old histories. The
initial decoder is shared with `PersistentLatentLaw`; the latter's general
immutable-map API still supports affine maps only.

Build with the server tests preset. From the repository root:

```bash
hexapod-server/build-tests/test_relative_navigation_latent_trajectory
# Functional pilots, NOT statistical or numerical qualification:
hexapod-server/build-tests/test_relative_navigation_latent_trajectory \
  --steps 16 --runs 1 --draws 4096 --seed 990901
hexapod-server/build-tests/test_relative_navigation_latent_trajectory \
  --profile missing --steps 16 --runs 1 --draws 4096 --seed 990901
# Independent original-prior support audit; constructs no posterior:
hexapod-server/build-tests/test_relative_navigation_latent_trajectory \
  --method domain-audit --steps 64 --draws 65536 --seed 990901
```

The default method is defensive importance integration. Optional explicit
`--method slice` and `--method annealed` are rejected numerical experiments,
not runtime alternatives or automatic fallbacks. Slice uses two chains with
`--warmup` (256..16384, default 1024) and a bridge evidence diagnostic. Annealing
uses `--temperatures` (16..512, default 64), independent weighted paths and no
resampling. All methods target the full original packet likelihood at the
endpoint; neither proposal fitting nor intermediate likelihood powers are
used as replacement evidence.

Options: `--runs` 1..128; even `--steps` 16..64; `--draws` per prior node
256..65536; `--seed` unsigned; `--profile drift|missing`; each option once.
`--domain-transport off` is an importance-only negative control that rejects
the whole integral if an original Gaussian draw leaves the domain. The domain
audit requires the defaults for `--runs`, `--profile` and transport.

The domain-safe proposal map changes only the input-error subspace, leaving
independent motion directions unchanged. Its determinant and original Gaussian
density are included in weights. It guarantees the convex input envelope,
not every additional beam-angle/range projection constraint; an unsupported
projection still rejects the whole integral, never silently deletes a point.
This **does not create an unconditional
Gaussian posterior**: the explicit target is `p(z) L(y|z) 1_D(z)`, with evidence
`p(y,D)`. The original unbounded prior has nonzero mass outside `D`; that
restriction must not be hidden behind a bounded coordinate map. The truth
generator and all original gates remain unchanged. `computed` and a small-run
`experiment_passed` mean functional completion only; qualification flags remain
false. The 128-run screen exits nonzero on its unchanged statistical failures.

**Not solved:** the 128×16 screen still fails joint coverage, and 64-frame
importance/annealing estimates have collapsed weights. Do not interpret their
moments or evidence as accurate. Full retained chronology grows to 390 latent
dimensions at 64 frames; there is no history compression or worker integration.
See the [checkpoint and next direction](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#chronological-original-likelihood-reference--2026-10-17).

#### Analytic motion and retrospective fault reference (offline)

Build `test_relative_navigation_collapsed_motion` with the server tests preset.
From the repository root:

```bash
hexapod-server/build-tests/test_relative_navigation_collapsed_motion
# Unchanged original-law short-history coverage screen:
hexapod-server/build-tests/test_relative_navigation_collapsed_motion \
  --runs 128 --steps 16 --draws 512 --seed 990901
# Missing/delayed counterpart:
hexapod-server/build-tests/test_relative_navigation_collapsed_motion \
  --profile missing --runs 128 --steps 16 --draws 512 --seed 990901
# Diagnostic only: remove input sampling to isolate fault-history degeneracy.
hexapod-server/build-tests/test_relative_navigation_collapsed_motion \
  --mode fault-audit --steps 64 --draws 256 --seed 990901
# Explicit experimental retrospective kernel, NOT runtime fusion:
hexapod-server/build-tests/test_relative_navigation_collapsed_motion \
  --mode fault-audit --fault-method retrospective \
  --steps 64 --draws 256 --temperatures 16 --seed 990901
```

The original 390-dimensional Gaussian history at frame 64 is orthogonally split
into 130 input-error variables and 260 motion variables. Conditional on inputs
and packet fault labels, motion is integrated **analytically**, including its
cross-packet correlations and conditional covariance. Initial motion/input
cross-covariance is supported. Original gain/input nodes, process noise and
raw packet likelihoods are unchanged. Gaussian-motion CDFs and quantiles retain
within-branch uncertainty; input/gain atoms retain inclusive/exclusive CDFs.
No exported physical covariance is recycled as a new prior.

An exact four-packet reference enumerates all 16 fault histories and compares
each branch with independent dense Gaussian conditioning. The default numerical
method samples fault histories using chronological predictive probabilities,
with exact importance correction and no resampling. Sampling labels is an
integration approximation over the unchanged law, **not** retaining every
history as an enumerated component or proving a discarded-mass bound.

`--fault-method retrospective` instead uses all *currently retained* observations
to update old fault labels. It uses analytically collapsed Gaussian likelihoods,
single-label Gibbs transitions and annealed path weights. A fitted product-label
proposal is defensively mixed with the original fault prior; its normalized
density is explicitly divided out. A logarithmic temperature bridge is frozen
from data before path sampling. Proposal optimization changes no target weights,
noise, bounds or evidence. There is no future-data access, silent kernel fallback
or runtime connection. The 64-frame estimates remain **unqualified** on both
methods; numerical pilots are not a default or a solution to the full campaign.

Options: `--mode coverage|fault-audit|freeze|frozen-validate|frozen-audit|bank-contracts|input-audit`
(coverage); `--fault-method predictive|retrospective|augmented|structured|learned`
(predictive); `--proposal defensive|prior` (defensive);
`--runs` 1..128 (1); even `--steps` 16..64 (16); `--draws` 64..8192 per node
(256); unsigned `--seed` (990901); `--profile drift|missing` (drift);
`--temperatures` 8..64 (16, retrospective only); `--integration-replicate` 0..31
(0). Replicate changes integration RNG, and in learned mode also the
independent proposal-pilot RNG, leaving truth/observations and their integer
fingerprint identical. Each option may appear once. The fixed-input
audit requires one drift history and the defensive proposal's fitted center;
it is not a coverage run. A run below 128 histories checks functionality only.

The target still explicitly includes the original validity-domain indicator
`p(z)L(y|z)1_D`; outside-domain posterior mass is not bounded. No hardware,
production fusion, control/worker authority, wire mode or default changes.
See the [analytic-motion checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#conditional-analytic-motion-and-fault-history-diagnosis--2026-10-17).

##### Frozen fault-history diagnosis (offline only)

From the repository root, with the same test executable:

```bash
hexapod-server/build-tests/test_relative_navigation_collapsed_motion \
  --mode frozen-validate \
  --fixture docs/testing-baselines/hardware/fusion-fixed-input-faults-2026-10-17-01.json
hexapod-server/build-tests/test_relative_navigation_collapsed_motion \
  --mode frozen-audit --fault-method learned --draws 512 \
  --integration-replicate 0 \
  --fixture docs/testing-baselines/hardware/fusion-fixed-input-faults-2026-10-17-01.json
```

`--fault-method retrospective --block-width 1..4` compares exact joint label
conditionals on that fixture (default width 1). `augmented` is a rejected global
Gaussian-auxiliary numerical bridge. `structured` uses an exact-density,
all-observation autoregressive mixture; `learned` adds independent pilot-fitted
completions before integration. Pilot samples are never counted as posterior
draws. Every positive-mass original history retains proposal support and the
whole mixture is divided out. `augmented`, `structured` and widths above one
remain frozen-only; `learned` is now explicitly available in full-input coverage
mode below. The default coverage method is unchanged. A fixture can
be emitted to stdout with `--mode freeze --tree-revision <dirty-tree-identity>`;
archive to a **new** artifact, not an existing frozen fixture.

The versioned JSON validates checksum, finite values, dimensions, persistent
IDs and covariance/Gram consistency. FNV is an accidental-corruption checksum,
not a cryptographic signature. The separate frozen CTest checks dense algebra
and reversed ordering. Default contracts also check exact enumerated mixtures,
joint heat-bath balance, global auxiliary Gaussian moments and normalization
of the complete structured proposal.

Eight independent learned pilot/integration pairs substantially improve the
two frozen 64-frame problems, but this is **not** full-input coverage, runtime
fusion or a numerical-confidence certificate. No noise/bounds/gates change.
See the [structured-fault checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#frozen-fault-problems-and-learned-structured-proposals--2026-10-17).

##### Full uncertain-input fault bank (offline only)

From the repository root:

```bash
hexapod-server/build-tests/test_relative_navigation_collapsed_motion --mode bank-contracts
hexapod-server/build-tests/test_relative_navigation_collapsed_motion \
  --fault-method learned --steps 64 --draws 256 --integration-replicate 0
# Explicit experimental input proposal conditioned on retained fault completions:
hexapod-server/build-tests/test_relative_navigation_collapsed_motion \
  --fault-method learned --input-method conditional \
  --steps 64 --draws 256 --integration-replicate 0
```

Learned mode freezes two anchor pilots per prior node before integration:
prior-origin and input-proposal mean. Only their persistent-ID-keyed completion
masks are reused. Every sampled input gets fresh Gaussian factorizations and
all-observation label probabilities; anchor precisions/probabilities are not
recycled. Unknown/duplicate IDs invalidate the proposal. Original prior and
Student-t proposal components preserve support, and the full input and fault
mixture densities are divided out. Pilot paths never increase posterior ESS.

`--input-method original|conditional` defaults to `original`. `conditional`
requires learned coverage mode and `--proposal defensive`; it fits normalized
Gaussian **proposal** marginals with explicitly fixed label noises, mixing all
retained completions plus the original Gaussian/Student-t components. Neither
these fixed labels nor the affine likelihoods replace the original nonlinear
fault-mixture target. Invalid combinations fail explicitly; no fallback.

Output includes the full 15-coordinate mean/covariance and numerical-error
diagnostics for each entry. These errors are conditional on proposal preparation,
centered within the independently sampled prior-node strata, and include exact
within-history Gaussian covariance. They are not physical uncertainty, bounds
on missed modes, or permission to promote aiding. Full original coverage/PIT/
joint gates remain unchanged; small pilots below 128 histories check functionality
only. This workflow still has no online worker/controller connection.

To separate reusable-bank quality from input-trajectory overlap, use
`--mode input-audit --steps 64 --draws 256`. This fixes node 2 and ten
predeclared input paths (two anchors plus eight independent proposal draws),
then compares the reused bank with a fresh independent pilot at each point.
It records input density/Jacobian corrections separately from conditional
fault integration. The audit requires one drift history and the original
defensive input proposal; it is not a coverage run or a mode-selection rule.

##### Local sum-mixture continuous batch comparator (offline only)

From the repository root:

```bash
cmake --build hexapod-server/build-tests --target test_relative_navigation_local_mixture_batch -j 3
ctest --test-dir hexapod-server/build-tests -R '^relative_navigation_local_mixture_batch_contracts$' --output-on-failure
hexapod-server/build-tests/test_relative_navigation_local_mixture_batch --steps 16 --starts 3
hexapod-server/build-tests/test_relative_navigation_local_mixture_batch --steps 64 --starts 3
hexapod-server/build-tests/test_relative_navigation_local_mixture_batch --steps 64 --profile missing
```

Options: even `--steps` 4..64 (16), unsigned `--seed` (990901),
`--starts` 1..3 (1), `--iterations` 1..200 (80),
`--profile drift|missing` (drift). Missing/duplicate/unknown options reject.
Without options the executable runs algebra/oracle contracts, not an experiment.

This comparator optimizes the **original normalized packet sum-mixture** over
all continuous Gaussian innovations, separately for all six original input/gain
nodes. The same `LatentTrajectory` supplies correlated gyro/height/attitude,
exposure rendering, original faults and physical-domain checks. No motion
collapse, fault-history pruning, noise replacement, window retirement, runtime
link or production default changes. This first implementation is dense, offline,
and not deadline-qualified. It does not yet implement a sparse state-block solver.

JSON includes the unchanged truth/observation fingerprint, per-node/start MAP
objective and gradient, stationarity status, domain rejections, continuous mode,
physical endpoint and runtime. Starts are predeclared (origin plus deterministic
perturbations). The CLI records nonconvergence rather than replacing it with an
easier model; an exit code of zero means the diagnostic completed, **not** that
every fit converged or an uncertainty gate passed. Search damping never becomes
prior precision. No MAP-derived node weights, evidence, posterior covariance,
coverage claim or control authority are exported.

The contract CTest compares the local likelihood to full fault enumeration,
checks analytic mixture derivatives against independent differences, and checks
tiny exact Gaussian-mixture moments/evidence against independent 2-D quadrature.
It also checks no-observation/unobserved-direction information, pure Gaussian
conditioning, packet ordering/ID integrity, and atomic invalid-domain rejection.
The renderer-Jacobian curvature includes mixture responsibility derivatives but
omits nonlinear prediction second derivatives; it is exact only in affine
contracts. MAP is explicitly tested **not** to equal the mixture posterior mean.
See the [batch campaign](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#local-sum-mixture-continuous-batch-comparator--2026-10-17)
for the uncertainty and fixed-lag milestones still required.

###### Batch uncertainty and controlled separation (offline only)

The same executable now has explicit `--method importance|annealed` modes;
the default remains `map`. These use stationary-point curvatures only as
**proposal** precisions, with 10% original-prior and equally weighted remaining
Gaussian components. Every original packet mixture and the entire normalized
proposal density appear in each importance weight. No MAP-cost node weights,
hard fault assignment, covariance inflation or runtime promotion.

From the repository root:

```bash
hexapod-server/build-tests/test_relative_navigation_local_mixture_batch \
  --method importance --steps 16 --starts 3 --draws 2048 --replicate 0
hexapod-server/build-tests/test_relative_navigation_local_mixture_batch \
  --method annealed --steps 16 --starts 3 --draws 128 --temperatures 32
# Explicit diagnostic surrogates, NOT the original posterior:
hexapod-server/build-tests/test_relative_navigation_local_mixture_batch \
  --method importance --steps 16 --starts 3 --draws 2048 --control affine
hexapod-server/build-tests/test_relative_navigation_local_mixture_batch \
  --method importance --steps 16 --starts 3 --draws 2048 --control fixed-label
hexapod-server/build-tests/test_relative_navigation_local_mixture_batch \
  --method importance --steps 16 --starts 3 --draws 2048 --control affine-fixed-label
```

`--draws` accepts 64..262144 (2048), `--replicate` 0..31 (0); both require
`importance` or `annealed`. `--temperatures` accepts 8..64 (32), annealed only.
Each independent annealed path ends at the complete original target, with all
intermediate weight corrections and invariant Gaussian-reference slice moves.
No resampling, discarded endpoints or silent sampler fallback.

`--control original|affine|fixed-label|affine-fixed-label` defaults to `original`.
Other controls require plain importance mode. They freeze an anchor at the
lowest-cost stationary fit **for surrogate construction only**: `affine`
linearizes the physical renderer; `fixed-label` conditions each active packet
on its anchor's dominant good/fault alternative; the combined control does both.
All keep original data, IDs, continuous priors and the original domain. Control
JSON explicitly sets `original_target=false`; its evidence/moments are for the
surrogate, not original fusion. Original truth coverage is not scored on these
surrogates, and fixed labels must never become a production selector.

Schema-v2 JSON contains a `posterior` with 15-state mean, row-major full covariance,
marginal CDF/interval diagnostics for the original target, sampled node masses,
ESS, largest weight, evidence and stratified influence-error diagnostics for
every mean/covariance entry. Independent replicate changes only integration RNG,
not observations or fitted starts. Errors are conditional sampling diagnostics,
not missed-mode bounds. `computed=true` only means the calculation completed;
neither that flag nor exit code zero qualifies a concentrated estimate.

The target remains explicitly `p(z)L(y|z)1_D`. A draw outside the declared
physical domain contributes zero weight **and remains in the stratum count**;
it is not redrawn and the proposal is not silently truncated. This differs from
the older reference's abort-on-any-invalid-draw policy, without changing the
declared target or asserting that unmodelled outside-domain physics is covered.
Malformed/nonfinite computations fail the integral instead of becoming domain
zeros. Failed fits/indefinite proposal curvatures invalidate preparation rather
than silently dropping alternatives or adding jitter.

The contract CTest now checks proposal sampler/density identities, tiny exact
mixture moments/CDFs/evidence, a separated two-mode posterior, annealed exact
oracle agreement, half-space domain mass, and diagnostic-control identities.
Direct and annealed local Gaussian mixtures are **not qualified** on the longer
original trajectories. See the [uncertainty separation checkpoint](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#joint-batch-uncertainty-and-fault-label-separation--2026-10-17).

##### Joint conditional input/motion/fault reference (offline only)

**Temperature-bridging experiment:** the same executable now accepts
`--sampler temperature-ess`. The default frozen ladder has 16 original-coordinate
replicas: `beta[r]=2^(-r/2)` for r=0..14, then beta=0. Only the normalized packet
mixture likelihood is powered; Gaussian/node priors and physical domain stay
unchanged. Only post-exchange beta=1 samples enter posterior summaries.

From the repository root:

```bash
cmake --build hexapod-server/build-tests --target test_relative_navigation_conditional_blocks -j 3
ctest --test-dir hexapod-server/build-tests -R '^relative_navigation_temperature_bridge_contracts$' --output-on-failure
python3 hexapod-server/tools/run_relative_navigation_temperature_bridge.py \
  --binary hexapod-server/build-tests/test_relative_navigation_conditional_blocks \
  --output-dir /tmp/hexapod-temperature-smoke-unique --smoke
```

Omit `--smoke` for the predeclared four-request screen: the two named drift
histories, each exchange-enabled/disabled, four ladders, 512 warmup scans and
1024 retained cold states. `--output-dir` must not exist. The runner freezes a
binary/source snapshot before execution, reserves/audits all expanded random
streams, retains all failures and never retries or changes the ladder.
`--base-seed` is uint64 (20261018); `--jobs` is 1 or 2 (2); per-request
`--timeout` is 1..600 s (600). Smoke uses four-frame histories, two ladders,
16 warmup / 64 retained scans and beta=1,0.5,0.125,0; it is not calibration.

Direct executable options: `--temperature-swaps 0|1` (1), and optionally
`--temperature-ladder` as 2..32 finite comma-separated values strictly descending
from 1 to 0. These options require `--sampler temperature-ess`; conditional and
reference-only options reject. `--temperature-contracts` alone runs the oracle
and exchange/rollback checks. Original-coordinate replica exchange deliberately
does not accept temperature-dependent reference maps in this implementation.

Joint JSON schema 1 additionally reports frozen temperatures, actual replica,
initialization, swap and cold-diagnostic RNG seeds, per-edge attempts/accepts,
warmup/total walker round trips, all-replica work, and warmup/retained traces of
cold states/faults plus every replica's likelihood/node/walker. These are
offline diagnostics, not a convergence certificate or production aid. Count
whole-ladder work; exchange-disabled hot work is an isolation control, not an
optimal cold-only budget. See the [predeclared temperature screen](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#temperature-bridging-implementation-and-frozen-screen--2026-10-18).

An explicitly separate fault-marginalized **joint innovation** experiment is
available in this same test executable. It uses full-prior elliptical slice
updates, summing the original two-axis packet mixtures at every candidate,
with exact updates across all prior nodes. It does **not** change the default
conditional sampler or any production fusion path. From the repository root:

```bash
ctest --test-dir hexapod-server/build-tests -R '^relative_navigation_joint_marginal_contracts$' --output-on-failure
hexapod-server/build-tests/test_relative_navigation_conditional_blocks \
  --sampler joint-marginal-ess --steps 16 --seed 990913 --chain-seed 894019 \
  --chains 4 --warmup 512 --draws 1024 --node-period 8 \
  --slice-trials 256 --coverage-diagnostic 1
```

`--sampler conditional|joint-marginal-ess|joint-reference-ess` defaults to
`conditional`. The reference variant adds `--reference-noise camera|fault`
(camera). It maps Gaussian auxiliaries through an exact conditional-motion
draw, retaining **both** its integrated evidence and the original-mixture /
reference likelihood ratio. The reference is a computational coordinate map,
not a selected physical fault history or Gaussian replacement likelihood.
All original alternatives remain in the target. Its separate
`--reference-contracts` entry runs exhaustive-oracle and pushforward checks.
For example, use `--sampler joint-reference-ess --reference-noise camera`
instead of `--sampler joint-marginal-ess` in the command above.
Joint mode accepts the common history, seed, chain, warmup/draw, node-period
and coverage options below, plus `--slice-trials` 1..4096 (256). It rejects
conditional-only input, pilot and collapsed-label options rather than silently
ignoring them. `--joint-contracts` alone runs its oracle/transactional contracts.
The separate joint JSON schema 1 reports actual full-width RNG seeds,
likelihood evaluations, domain rejections, accepted angle/jump, sampled-label
and Rao–Blackwell fault probabilities, and per-chain/full-state diagnostics.
Motion is sampled: within-record analytic covariance is **zero**, not a reused
Gaussian conditional. Budget/nonfinite failures invalidate the requested run;
partial chains are not pooled into a successful result. Exact target invariance
and a completed slice scan do not qualify finite-run exploration or confidence.
See the [joint-innovation campaign screen](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#joint-original-innovation--exact-fault-sum-implementation--2026-10-18).

From the repository root:

```bash
cmake --build hexapod-server/build-tests --target test_relative_navigation_conditional_blocks -j 3
ctest --test-dir hexapod-server/build-tests -R '^relative_navigation_conditional_block_contracts$' --output-on-failure
hexapod-server/build-tests/test_relative_navigation_conditional_blocks \
  --steps 16 --chains 4 --warmup 1024 --draws 4096 --input-step 0.8
hexapod-server/build-tests/test_relative_navigation_conditional_blocks \
  --steps 64 --chains 4 --warmup 256 --draws 512 --input-step 0.8 \
  --collapsed-label-updates 4
hexapod-server/build-tests/test_relative_navigation_conditional_blocks \
  --steps 64 --chains 4 --warmup 1024 --draws 2048 --input-step 0.8 \
  --collapsed-label-updates 4 --chain-seed 881901 \
  --input-scheme blocked --input-block-frames 8 --input-moves 1
hexapod-server/build-tests/test_relative_navigation_conditional_blocks \
  --steps 64 --chains 4 --warmup 1024 --draws 2048 --input-step 0.8 \
  --collapsed-label-updates 4 --chain-seed 881901 \
  --input-scheme aligned --pilot-warmup 256 --pilot-draws 256
```

Options: even `--steps` 4..64 (16); power-of-two `--draws` 64..8192 per chain
(512); `--warmup` 0..8192 (256); `--chains` 2..8 (4); `--input-step` in (0,1]
(0.2); `--node-period` 1..64 (8); `--collapsed-label-updates` 0..64 (0);
`--collapsed-label-width` 1 or 2 (1);
`--input-scheme global|blocked|aligned` (global); `--input-block-frames` 1..64
(8, requires blocked scheme if supplied); `--input-moves` 1..16 (1);
unsigned `--seed` (990901); `--profile drift|missing` (drift). Options are unique;
invalid/incomplete combinations reject. No options runs contracts, not a campaign.
Optional unsigned `--chain-seed` changes the initial/input and sampling random
streams without changing `--seed` or the captured observations. Zero is valid;
omitting it preserves the original streams. JSON schema 5 records actual
full-width RNG seeds as strings. Use this option for independent repeats of the
**same** history; changing `--seed` creates a different history, not a repeat.

The input pCN move targets the original Gaussian-input/motion-marginalized
conditional, without proposal transport or replacement bounded priors. Exact
discrete node updates include all six prior nodes and require no separate
evidence normalizers. Optional collapsed label heat-bath moves use all raw
observations and a deterministic canonical-ID schedule. **Fresh joint Gaussian
motion is then sampled before the augmented label update**; old motion cannot
be reused after collapsed inputs/nodes/labels change. One fault label remains
shared by both packet axes. No mode/history pruning or importance weights.
Width 2 enumerates all four joint assignments for overlapping neighbouring
canonical-ID pairs (including wraparound), with all observations in each
likelihood. It is an explicit test option, not a residual-selected packet list
or production change. Width 1 preserves the single-label kernel and streams.
Pair attempts/changed blocks and total changed label bits are reported separately.

The explicit blocked-input option keeps initial input uncertainty separate from
consecutive time-local process-innovation groups. Read-only provenance comes
from the actual independent Gaussian roots, not a guessed rank or coordinate
offset. A deterministic round-robin schedule updates one group per move; every
Metropolis ratio evaluates the complete original motion-marginalized likelihood
and domain, holding the other original Gaussian coordinates fixed. Multiple
moves compose before node/label updates and fresh conditional motion. No
per-block endpoint is published, and a failed later move commits no partial
chain state. Global/one-move remains the default with bit-identical numerical
output and random streams. These are test options, not production settings.

JSON includes the coordinate/frame partition, move count and per-group attempts,
accepts, domain rejections and accepted squared innovation jumps. The jumps are
in original standardized Gaussian coordinates, not metres or physical state
covariance. Higher proposal acceptance is not by itself better mixing or a
performance pass; compare full state/CDF/label diagnostics per computation.

Aligned input moves learn proposal geometry from independent global pilot
chains and **freeze it before sampling warmup**. `--pilot-draws` is a power of
two 64..1024 per chain (256 for aligned; no pilot by default for global);
`--pilot-warmup` is 0..2048 (256 when a pilot runs). Every pilot state, including
self-loops, contributes after the explicit pilot warmup; failed pilots invalidate
the run. Pilot options cannot combine with time-blocked inputs. Supplying pilot
draws explicitly with global inputs is a documented control: it performs the
same pilot/fit work without applying the metric, and preserves the original
sampling stream. Pilot warmup alone requires aligned inputs or explicit draws.

The fixed SPD proposal metric is `K = 0.95 C_pilot + 0.05 I` in original standard
Gaussian input coordinates. This regularises **proposal geometry only**; the
pilot mean is not used as a prior/proposal centre or sensor correction. With
`d = beta^2/(1+sqrt(1-beta^2))^2`, form
`A=(I+dK)^-1(I-dK)` and `B=2 sqrt(d)(I+dK)^-1 chol(K)`, then propose
`u'=A u+B xi`. Symmetry of A and `AA'+BB'=I` preserve/reverse the original
`N(0,I)` prior; the MH ratio still uses the complete marginalized likelihood and
domain. Full support and these numerical identities are audited before use.
Failure does not silently select a global fallback. One in every eight input
proposals is the original global kernel by a fixed, declared schedule.

The pilot and sampling RNG streams are separate. JSON records the pilot input
fingerprint, empirical mean, complete metric, numerical prior audit and all
pilot/sampling budgets; pilot and sampling/summary wall times are separate and
total time includes both. The metric is **not posterior uncertainty**, an
importance-weight approximation or a full DILI implementation. No learning
continues during retained sampling. The default global/no-pilot numerical
results and random streams remain unchanged.

Optional `--coverage-diagnostic 1` adds original generated truth, exact 95%
equal-tail point-estimate intervals, inclusive/exclusive CDFs, and randomized
PIT at truth. `0` (default) adds no diagnostic output and changes no sampling
draws. The auxiliary PIT uniform depends only on the data seed, so same-history
repeats and methods use the same randomization at exact atoms. PIT batch errors
are computed on the combined functional per record, not by treating left/right
CDF errors as independent. A three-batch-SE tail screen is descriptive only;
constant CDF estimators are explicitly unassessed, not certified by zero error.
The existing five-axis Bonferroni event is also recorded without qualification.

For the small offline coverage/PIT pilot, from repository root:

```bash
python3 hexapod-server/tools/run_relative_navigation_coverage_pilot.py \
  --binary hexapod-server/build-tests/test_relative_navigation_conditional_blocks \
  --output-dir /tmp/hexapod-coverage-pilot-new --jobs 2
```

The output directory must not already exist. A manifest records the complete
request list and binary/runner hashes **before** sampling. Every request keeps
stdout, stderr and a durable outcome ledger; timeouts/invalid results remain
unavailable in the report, never automatically retried or dropped. Defaults:
64 frames, four chains, 512 warmup + 1024 retained draws, step 0.8, four singleton
collapsed-label updates, 128 pilot warmup + 128 pilot states per chain. Both
methods pay for the same pilot. Four distinct histories (drift 990903/990904,
missing 990905/990906), two methods and two independent repeats make 16 runs,
**not 16 independent coverage trials**. Root seeds now use the first eight
little-endian bytes of SHA-256 of
`hexapod-coverage-streams-v2:base:history_index:repeat_index`.
The old repeat offset 31263 equalled the C++ chain stride and reused three
sampling streams; historical independence claims for that repeat design are
withdrawn. The campaign records the erratum without rewriting old artifacts.

Before workers start, version 2 expands all four chains' sampling, initial,
pilot-sampling and pilot-initial seeds, plus data/camera/drift/PIT seeds. It
audits nonoverlapping 2^32-draw reservations on SplitMix's uint64 state cycle,
including wraparound; identical roots are not the only overlap it rejects.
Paired methods deliberately share reservations. Every child must report the
exact expected expanded seeds. Invalid plans fail before launch without
automatic re-seeding. This is finite stream separation, not an iid certificate.

Runner options: `--histories profile:seed,...` (1..128 distinct uint64 data seeds),
or `--history-count 1..128 --seed <first> --profile drift|missing` for a
contiguous cohort (cannot combine the two forms). Omitting both retains the
four-history pilot. `--schemes global|aligned|global,aligned` (both);
`--repeats 1|2|3` (2), `--chain-seed` (base 881911), `--steps`, `--draws`, `--warmup`,
`--pilot-draws`, `--pilot-warmup` (same sampler ranges), `--jobs 1|2|3` (2), and
`--timeout-s` 1..3600 per request (600). No implicit resume or performance pass.
Reports compare methods/repeats without treating repeated histories or correlated
state coordinates as new independent trials. Coverage fractions retain the
requested-history denominator with explicit bounds for unavailable results.
This pilot is neither the full calibration campaign nor physical qualification.

To score the final frame-16 point-estimate screen on the original drift cohort,
from repository root (choose a new output directory):

```bash
python3 hexapod-server/tools/run_relative_navigation_coverage_pilot.py \
  --binary hexapod-server/build-tests/test_relative_navigation_conditional_blocks \
  --output-dir /tmp/hexapod-cohort-drift-new --jobs 2 \
  --history-count 128 --seed 990901 --profile drift \
  --steps 16 --schemes global --repeats 1
```

Run the missing counterpart separately with `--profile missing` and another
output directory. Do not pool paired profiles as 256 independent truths.
Groups record the original exact binomial lower-tail and DKW screens with the
unchanged family alpha 0.01 over `31*3*2` checks. Only a complete single-profile
group with at least 128 histories gets a point-statistic pass/fail; smaller
pilots report `null`. A missing output prevents a complete-screen pass and
remains in the denominator. A point pass is not a Monte Carlo error bound,
95% coverage lower confidence bound, all-endpoint pass or physical qualification.

The runner's software-only tests are available as
`relative_navigation_coverage_pilot_contracts` when Python is installed, or run
`python3 hexapod-server/tests/test_relative_navigation_coverage_pilot.py` directly
from repository root. All estimation/interval/PIT calculations remain C++; the
Python tool only schedules existing offline C++ requests and collects results.

Every retained record stores exact conditional motion means/covariances, not
only a random endpoint. Posterior moments and marginal CDFs include that
within-conditional variance analytically. Every post-warmup scan is retained;
warmup is explicit, and failures during warmup also invalidate the run. No
thinning, automatic fallback, dropped failed chains or shortened requested runs.
Outside-domain input proposals are counted rejections of the unchanged `1_D`
target. Nonfinite/model/ID failures invalidate the chain instead.

JSON includes all mean/covariance-entry, node-indicator and label-indicator
classical split R-hat, nonoverlapping batch-mean Monte Carlo errors/ESS and
lag-one diagnostics. Left/right CDF-at-truth values and their chain diagnostics
retain discrete node/gain mass for randomized PIT. Per-chain means, CDFs and
node/label occupancies expose disagreement hidden by a pooled mean. These are
**chain** diagnostics, not importance ESS or
physical covariance. They do not certify convergence or unvisited-mode mass;
constant/never-visited indicators and nonfinite R-hat need inspection. The
reference deliberately exports `mixing_qualified=false`, no marginal likelihood,
no physical confidence/controller authority and no online deadline claim.

Contract tests check exact tiny joint input/motion/label/node quadrature,
conditional Gaussian sampling/densities, detailed balance, pCN reversibility,
an intentionally stale scan-order negative control, original dense conditionals
with nonzero initial motion/input cross-covariance, uint64 IDs/bit 63, missing
evidence, no-observation covariance, exact discrete quantiles, and bit-identical
conditional-cache/order remapping. Cache reuse changes no random draws or target.
The deliberately stale scan is a library negative control only, not a CLI mode.

The next offline bridge is explicitly different from the mixture-power bridge:
`--sampler collapsed-temperature` targets
`pi(node) phi(original_inputs) p(labels|node) Z_labels^beta 1_D`, where the
original Gaussian motion is integrated exactly before heating the evidence.
Its fixed local kernel uses global pCN step 0.8, four canonical singleton
collapsed-label updates and node heat-baths at `--node-period` (default 8).
Conditional-only tuning options, reference maps and `--slice-trials` reject
in this mode. Temperature ladder/swaps, history/seed and chain budgets remain
explicit. Only post-exchange cold records enter summaries, retaining exact
within-motion covariance; labels mean sampled posterior mask occupancy, not
the joint sampler's conditional fault responsibilities. No hot Gaussian-motion
draw or untempered augmented label refresh is used.

Use the existing screen runner with `--bridge collapsed` (default remains
`--bridge mixture`) to run both fixed histories with paired exchanges on/off.
For example, from repository root:

```sh
python3 hexapod-server/tools/run_relative_navigation_temperature_bridge.py \
  --bridge collapsed \
  --binary hexapod-server/build-tests/test_relative_navigation_conditional_blocks \
  --output-dir /tmp/hexapod-collapsed-temperature-screen
```

The output directory must not exist. The runner freezes the binary/source,
reserves new target-specific RNG streams, retains failed requests, and validates
complete walker/mask/evidence traces. Add `--smoke` for a separate plumbing
check, not a mixing claim. The CTest
`relative_navigation_collapsed_temperature_contracts` independently checks the
cold oracle, full-state exchange, domain factorization, unchanged priors and
transactional failures. This remains software-only experimental inference:
no production aiding, hardware changes or confidence qualification.
The current fixed-history screen improves cold state/fault agreement, but the
64-frame prior-end edge has poor overlap and its complete request takes nearly
600 seconds. It is not an online deadline result. Candidate-only evidence
factors, unchanged exact-precision reuse, immutable model sharing and the
column-contiguous Gram are test-local cost reductions; all original callers
retain their previous Gram path by default. Explicit work counters and
bit-identical replay checks distinguish performance changes from sampler changes.

The current cost-only implementation batches independent dense matrix entries
while preserving each entry's original arithmetic order. The CTest
`relative_navigation_ordered_motion_contracts` checks exact factor, precision,
evidence and label-odds identity. The attempted cached feature contraction
failed strict long-history numerical checks and remains a rejected test-only
negative control; no `--collapsed-algebra features` sampling flag exists.

After that correctness/cost gate, the bounded warmup-only hot-tail pilot is:

```sh
# From repository root; output directory must not already exist.
python3 hexapod-server/tools/run_relative_navigation_tail_pilot.py \
  --binary hexapod-server/build-tests/test_relative_navigation_conditional_blocks \
  --output-dir /tmp/hexapod-tail-pilot
```

It records six fixed pilot requests, freezes one common 16-site ladder, then
runs four fresh paired baseline/tuned sampling requests. A failed pilot or all
candidates having an unobserved individual edge blocks sampling. No truth or
retained posterior state chooses the ladder. `--smoke` is a separate small
plumbing check with separate streams. Pilot and sampling budgets are fixed;
there is no automatic retry, equation change or production authority.

The completed bounded screen improves the long prior-end exchange acceptance
but worsens cold fault-history agreement. Keep the exact speed improvement;
the pilot-selected ladder is **not promoted** and defaults remain unchanged.
The fusion campaign records all outcomes and the proposed conditional
fault/context audit; neither screen qualifies physical or online fusion.

Deterministically audit an archived collapsed bridge result without new draws:

```sh
# From repository root; output is a new JSON report, not a sampling request.
hexapod-server/build-tests/test_relative_navigation_conditional_blocks \
  --fault-context-replay /path/to/sample-h1-baseline.json
```

The replay checks every retained node/input/mask against the original stimulus,
packet IDs, input context and evidence. It reports exact collapsed singleton
fault probabilities conditioned on node, inputs and **all other labels**;
these are not marginal posterior probabilities or measured confidence.
Incomplete/invalid sources fail the complete replay. The CTest
`relative_navigation_fault_context_contracts` checks independent Gaussian
conditionals, canonical ordering, missing evidence and extreme priors.
Use `--fault-block-context-replay FILE` instead to additionally integrate each
fixed four-label block in the two canonical partitions (offsets zero and two).
This remains deterministic post-processing, not a sampler or label choice.

The test-local collapsed bridge additionally accepts
`--collapsed-fault-width 4` for an exact four-label heatbath (sixteen assignments
per full block), scheduled by consecutive canonical IDs with partition edges
rotated after each complete ID sweep. Default width remains
one, with unchanged RNG draws/output. No target, prior, domain or production
fusion changes. The CTest `relative_navigation_collapsed_block_contracts`
checks full dense lattice probabilities, detailed balance, actual transition
frequencies, ordering, bit 63, missing data and transactional failure.

The existing frozen screen runner exposes this explicitly as well:

```sh
# From repository root; new output directory, test-only, no live sensors.
python3 hexapod-server/tools/run_relative_navigation_temperature_bridge.py \
  --bridge collapsed --fault-width 4 \
  --binary hexapod-server/build-tests/test_relative_navigation_conditional_blocks \
  --output-dir /tmp/hexapod-collapsed-fault-block-screen
```

The runner uses a separate block-kernel root domain and reserves completed
block/combined/tail campaign RNG roles. Its exchange-on/off pairs are not
independent repeats. Defaults remain mixture bridge / singleton labels;
`--fault-width 4` rejects with the mixture bridge. This CLI does not fit or
promote a temperature ladder or qualify fusion.

The collapsed test binary also accepts `--collapsed-context fixed` or
`--collapsed-context marginal`, both requiring `--collapsed-fault-width 4`.
Its ordered column-Gram implementation batches four independent output rows,
but retains each entry's original increasing-coordinate multiply/add order.
`--motion-feature-contracts` checks bitwise equality on uneven/empty/cancellation
inputs and original sensor histories. The rejected reassociated feature
contraction remains a negative control, not an enabled optimization.
The further test-only values `fixed-slice` and `marginal-slice` use a
prior-preserving elliptical-slice update on the same original input coordinates
at the cold site. Both keep the extra conditional label refresh. They have a
fixed 256-candidate limit: invalidity or exhaustion rolls back the whole ladder,
never silently falls back to pCN or publishes a self-loop. Output records all
slice trials, uses `input_pcn_step: null`, and retains old pCN traces unchanged.
The runner accepts the same values through `--context-move`; it checks complete
candidate work and separates their RNG root domain. These remain offline
experiments, not runtime fusion or an exploration/uncertainty qualification.

For deterministic comparison of two complete collapsed runs on the **same**
history, build `test_relative_navigation_chain_comparison` with the server test
preset and run it (from the repository root):

```sh
hexapod-server/build-tests/test_relative_navigation_chain_comparison first.json second.json > comparison.json
hexapod-server/build-tests/test_relative_navigation_chain_comparison --audit source.json > uncertainty-audit.json
```

The offline four-history holdout runner is
`tools/run_relative_navigation_holdout.py` (run from the repository root):

```sh
python3 hexapod-server/tools/run_relative_navigation_holdout.py \
  --binary hexapod-server/build-tests/test_relative_navigation_conditional_blocks \
  --phase smoke --output-dir /var/tmp/hexapod-heldout-smoke
# Then use --phase prefix with a new directory. Only after all four prefixes
# pass, full also requires --cost-screen-dir pointing to a same-binary,
# completed four-request whole-cost screen on DIFFERENT data.
# Use --phase full --prefix-dir that-prefix-directory --cost-screen-dir screen.
```

It freezes separate data/sampling roles, historical manifests, sources and
binary; two drift and two missing/delayed histories stay in every denominator.
Missing packets retain their original IDs. No retries, threshold tuning or
statistical qualification from four histories. The full stage requires the
same binary, declared cohort/settings and every prefix under the fixed cost
gate, plus the separate completed whole-request screen. A prefix-only estimate
proved unreliable and no longer authorizes a full campaign. This empirical
screen is not a guaranteed future runtime bound; failed slots still count.
For a new cohort, predeclare a fresh `--base-seed` consistently across all
phases. Reusing the cost screen's data is rejected, not counted as new coverage;
do not keep changing the seed until an availability or coverage screen passes.
`--describe-fixture 1 --steps 64 --profile missing --seed 17` on the
test binary describes original observations/truth without any sampling.

It rebuilds each source summary from every retained record, rejects incomplete
or mismatched cohorts/budgets and duplicate sampling roots, and computes pooled
state/covariance/CDF/node/fault diagnostics across all chains. No new samples,
truncation, favorable-chain selection or confidence promotion. Expanded RNG
stream separation still requires the runner's audit; distinct root strings
alone are not evidence of independence. Independent physical-model replay and
calibration remain separate checks. With no arguments it runs its contracts.
Single-source `--audit` also reconstructs all quantiles, interval events, PIT
randomizers/events and their descriptive Monte Carlo metrics from every retained
record. It creates no sampling draws and does not certify uncertainty coverage.
Only the cold site's input move changes: the marginal version integrates the
four scheduled labels during input acceptance, then redraws them at the
selected input; the matched fixed-label control performs the same extra
redraw. Domain/MH rejection still redraws at the old input. Hot sites, priors,
domain, all histories and existing regular updates are unchanged. Default
`none` preserves previous traces. These are offline experimental kernels,
not production settings. `relative_navigation_context_move_contracts` checks
independent stationary laws, detailed balance, continuous quadrature, a
rejected stale-label control, ordering/domain/missing-data and rollback.
The frozen screen runner exposes the same mode as `--context-move fixed` or
`--context-move marginal`, requiring `--bridge collapsed --fault-width 4`.
Those two modes intentionally share paired control/treatment root roles and
use a distinct context-kernel domain from earlier experiments. No earlier
pilot/cold state is reused and no automatic fallback changes the kernel.

Structured-input contracts add an independently rotated two-input oracle with a
coupled validity domain, one/two-move complete scans, preserved input/motion and
inter-block covariance, stale-order rejection, transactional failure after an
accepted first move, invalid partitions, and original frame-response provenance
with nonzero initial motion/input cross-covariance.
Aligned tests add closed-form 2x2 CN matrices, original-prior detailed balance,
stationary Gaussian moments, a rejected naive covariance-substitution control,
independent complete nonlinear joint-oracle checks, immutable pilot geometry,
and cache/reordered-ID identity under the explicit global/aligned schedule.

### Matched-law approximation screen (offline)

`test_relative_navigation_matched_candidate` compares the existing continuous
additive-input Gaussian-sum prototype against a **complete original-law** saved
collapsed-reference run, without drawing more samples:

```bash
cmake --build --preset tests --target test_relative_navigation_matched_candidate
ctest --preset tests -R '^relative_navigation_matched_candidate_contracts$'
build-tests/test_relative_navigation_matched_candidate \
  --source /var/tmp/reference.json --update single-linearization
# Explicit second comparator: --update adaptive-fractions
```

No arguments runs contracts. The only two update choices retain the original
additive initial/process law, raw noise, six prior nodes and four recent fault
slots. Chart-prior and known-geometry alternatives are not matched substitutes.
The complete saved reference uncertainty report and regenerated fixture identity
must agree before comparison. Every scheduled endpoint remains in the output;
a fenced candidate has null final accuracy metrics, not a last-good score.
Normal missing-evidence windows are distinct from model failure. Effects include
reference-SD-normalized mean/quantile and covariance differences, CDF differences
and descriptive reference Monte Carlo metrics, not error-bound certificates.

The same tool also moment-projects **all** original reference records into prior
node or node × last four raw fault-label groups. Rare/singleton groups remain;
truth never selects a group. This diagnoses mixture representation capacity,
not a runnable estimator, a new prior, a physically domain-safe density or an
online timing/coverage qualification. No production fusion, confidence or
control authority changes. Preserve failed histories and source/binary hashes
when running the declared four-history screen in the campaign document.

`test_relative_navigation_local_window_oracle` isolates the first raw update
conditional on the prototype's **fixed supplied Gaussian prior**, not the exact
full nonlinear predicted law. No arguments runs independent quadrature/split/
affine/nonlinear/domain contracts; `--source /var/tmp/reference.json` captures
all six prior nodes and both branches and reports fixed 3/5/7/9-order integrals.
It orthogonally retains every Gaussian root direction, analytically conditions
affine motion, and numerically integrates up to four nonlinear directions with
10,000 points/order/branch. Unsupported physical inputs have zero target density
without renormalizing surviving prior points; arithmetic/probe failures remain
failures. The normalized Gaussian rules use the eigenvalue construction in
[NIST DLMF §3.5(vi)](https://dlmf.nist.gov/3.5.vi). Successive-order agreement is
descriptive, not a rigorous bound; sharp likelihoods can require a different
integration method. This is never a runtime update or automatic fallback.

### Filtered-prefix localization (offline)

This replays the same four captured cost-screen histories at frames 4/8/16,
not twelve new truths. It audits bitwise input/raw/noise/arrival/mount identity,
separate expanded sampling roles and immutable mathematical sources before
sampling. Each reference uses only its prefix, never the earlier marginal of
the full-history smoothed posterior. Run from `hexapod-server`:

```bash
cmake --build --preset tests --target test_relative_navigation_prefix_identity
ctest --preset tests -R 'relative_navigation_prefix_(identity|localization)_contracts'
python3 tools/run_relative_navigation_prefix_localization.py \
  --reference-dir /var/tmp/hexapod-gram-cost-full-20261018-01 \
  --candidate-binary build-tests/test_relative_navigation_matched_candidate \
  --identity-binary build-tests/test_relative_navigation_prefix_identity \
  --output-dir /var/tmp/hexapod-prefix-localization-20261019-01
```

The reference directory must contain the immutable binary, manifest and completed
four-request whole-cost screen. The fixed h0/frame-16 whole-request canary runs
first, counts in the twelve slots, and blocks the remaining eleven if it fails.
Budget 120 seconds/reference, maximum two jobs, no retries; the original
four-chain 512-warmup/1024-retained configuration and mathematical model stay
unchanged. It records both declared chronological candidates for every available
reference, with unavailable references/candidates retained in all denominators.
This is a diagnostic old-data replay, not a bypass of the separate-data cost
gate for new held-out full cohorts, a calibration claim or a production change.
Future reservation inventories include these `hexapod-prefix-*` manifests.

`test_relative_navigation_node_effects --source reference.json` adds an offline
mean-error decomposition using all original records and every candidate
component. It separates prior-node weighting from within-node conditional-mean
changes, mapping nodes by exact original gain atoms. With no arguments it runs
independent algebra/mapping/invalid-input contracts. Unvisited reference nodes
retain their reported unassessed candidate mass and withhold a complete
decomposition; they are never discarded or normalized away. Conditional-mean
ratio-estimator batch errors remain descriptive. Within-node differences still
include packet-fault mixture changes, not just continuous linearization.

`test_relative_navigation_branch_stages` is an offline, fixed-node/fixed-fault
diagnostic for the original four-frame prefixes. With no arguments it checks
Gaussian polynomial moments, signed normalizers, affine evidence, identity and
capacity contracts. An explicit request is:

```bash
# From hexapod-server; no sensor, bridge or runtime is contacted.
build-tests/test_relative_navigation_branch_stages \
  --source /var/tmp/reference-four-frame.json --frame 4 --level 3 --node 2 --mask 0 --local-level 3
python3 tools/run_relative_navigation_branch_stages.py \
  --reference-dir /var/tmp/hexapod-prefix-localization-20261019-01 \
  --binary build-tests/test_relative_navigation_branch_stages \
  --output-dir /var/tmp/hexapod-branch-stages-20261019-02
```

The original initial/process Gaussian innovations are split orthogonally:
all nonlinear directions are numerically integrated, affine motion is integrated
analytically. Sparse Gaussian quadrature uses **signed integration weights**,
not branch probabilities. Level, rank and point budgets are explicit; invalid
normalizers or covariance are reported, never clipped/repaired. Domain-zero
contributions retain their signed and absolute weights without prior
renormalization. Cancellation and successive-level differences are diagnostics,
not accuracy certificates or probability bounds.

Every request reports exact-law targets before/after its raw update; a separate
`--local-level 1..4` requests an update integral under the candidate's **same
supplied Gaussian prior** (`none` explicitly omits that diagnostic).
The latter isolates local update-integration error; the former still includes
upstream approximation and non-Gaussian prior shape. The read-only observer must
leave the entire original candidate distribution bit-identical. This is a
conditional control, not the full mixture, a new physical prior, runtime label
selection or confidence qualification. The runner freezes inputs/binary/hashes,
predeclares 48 slots, runs h2/frame4/level3 as a counted canary, uses 120 seconds
per slot serially without retries, and preserves failures/unstarted slots.
The first screen's canary refused a 14-direction local Gaussian prior at the
initial 10-direction backend cap; all 47 remaining slots stayed blocked. The
separately declared follow-up retains all 14 directions with the same 300,000
point ceiling. It evaluates 48 exact-law integrals at levels 3/4/5 and 32 local
integrals at levels 3/4. Level 5 on 14 local directions needs 1,339,192 points
and is explicitly not scheduled, not rank-truncated or substituted.

`test_relative_navigation_mixture_moments --source reference-four-frame.json
--level 3|4|5` extends the original-innovation audit to **all six nodes and all
sixteen original raw fault histories**. Node/fault prior probabilities and
integrated branch normalizers are included. Every branch must be numerically
valid before a full-mixture moment is reported; unavailable branches withhold
the whole result rather than normalizing a surviving subset. With no arguments
it checks total-expectation/covariance identities and all 96 explicit branch
identities. Outputs are **moments only**: a Gaussian fit to each integrated
branch is not used to manufacture nonlinear posterior CDFs or quantiles. This
is a four-frame offline reference, not an online estimator or full-history
qualification. Physical noise, priors, support domains and bounds are unchanged.
The declared four-history, three-resolution screen and retained capacity
refusal are recorded in the [fusion campaign](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#original-trajectory-mixture-moments-and-decision-2026-10-19).
Finest full-mixture integrals take tens of seconds; this is an accuracy oracle,
not an integration path for the runtime worker.

### Bounded original-coordinate shape comparison (offline)

`test_relative_navigation_shape_candidate` keeps the same original trajectory
law, analytic affine-motion conditioning, all six nodes and every raw-fault
alternative within an explicit short-prefix budget. It compares positive
spherical cubature, collected sparse Gaussian rules 1/2, and fixed digitally
shifted Sobol Gaussian rules with 128/512/2048 antithetic points. No intermediate
physical-state Gaussian replaces a previous update. Signed rules may produce
invalid probability probes; those values remain visible and are **not clipped**.
CDF probes use conditional Gaussian motion only for its six truly affine axes;
nonlinear input/yaw/gain values are actual integration points, not branch fits.

From `hexapod-server`:

```bash
cmake --build --preset tests --target test_relative_navigation_shape_candidate
# Optional SciPy is used ONLY to generate this frozen offline integer net.
python3 tools/make_relative_navigation_sobol_grid.py --output /var/tmp/shape-grid.json
python3 tools/run_relative_navigation_shape_screen.py \
  --reference-dir /var/tmp/hexapod-prefix-localization-20261019-01 \
  --binary build-tests/test_relative_navigation_shape_candidate \
  --grid /var/tmp/shape-grid.json --output-dir /var/tmp/hexapod-shape-screen-20261019-01
```

The C++ comparator itself has no SciPy dependency. No arguments runs its
Gaussian-moment, signed-functional, grid-schema and inverse-CDF contracts.
The explicit CLI is `--source reference.json --rule RULE --grid grid.json`.
The fixture grid uses a documented fixed digital shift and midpoint mapping,
not randomized scrambling; no statistical replication error estimate is
claimed. See [SciPy's Sobol documentation](https://docs.scipy.org/doc/scipy/reference/generated/scipy.stats.qmc.Sobol.html)
for the underlying net generator. Both nonlinear probability probes and
successive-resolution agreement remain diagnostic, not confidence bounds.

The runner freezes the grid, binary and all 12 original frame-4/8/16 sources;
72 declared requests remain in its denominator. Budget: eight raw labels and
300,000 conditional output states/request, serial 120 s timeout, no retries.
Counted canary h2/frame4/sparse2 gates equation completion, not CDF accuracy.
Capacity refusals, invalid CDFs and arithmetic failures are distinct. Longer
histories are never rescued by dropping labels or directions. Production
fusion, physical priors, worker authority and defaults stay unchanged.
The [campaign results](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md#bounded-shape-results-and-next-computational-blocker-2026-10-19)
retain all 72 slots: 40 numerical completions and 32 capacity refusals. Sane
CDF probes are not accuracy qualification. No configuration is promoted:
frame-8 probability regressions and frame-16 fault-budget refusals remain.
The final validator also checks inclusive/exclusive CDF ordering at atoms.
For replay, use the frozen integer grid; SciPy is unnecessary unless generating
it again. The recorded generator environment used isolated SciPy 1.18.1 and
NumPy 2.5.4, without changing system or production dependencies.

### Bounded conditional fault paths (offline)

`test_relative_navigation_fault_paths` replaces exhaustive fault-leaf enumeration
at each positive original-input point with a fixed number of predictive paths.
It reuses the existing analytic motion conditional and exact target/proposal
importance correction. It does not prune histories, fit Gaussian input priors,
resample paths or change production fusion. Unseen labels are not assigned zero
model probability. Finite self-normalized estimates are not unbiased posterior
probabilities, and ESS is a diagnostic rather than an error certificate.

From `hexapod-server`:

```bash
cmake --preset tests
cmake --build --preset tests --target test_relative_navigation_fault_paths
ctest --preset tests -R 'relative_navigation_fault_path' --output-on-failure
python3 tools/run_relative_navigation_fault_paths.py \
  --reference-dir /var/tmp/hexapod-shape-screen-20261019-01 \
  --binary build-tests/test_relative_navigation_fault_paths \
  --output-dir /var/tmp/hexapod-fault-path-screen-20261019-01
```

No arguments runs algebra/proposal/weight/budget contracts. Explicit test CLI:
`--source reference.json --grid grid.json --points 128|512 --paths 8|32
--streams streams.json`, where schema-1 streams contain six distinct unsigned
`node_seeds`. The runner, not this structural file check, audits stream-cycle
reservations against historical campaigns before scientific draws.

The fixed screen has 96 requests: four existing histories, 4/8/16 frames,
128/512 original-input points, 8/32 conditional paths, two distinct sampling
repetitions. It freezes source/binary/grid/reference hashes and runs serially
with 120 seconds/request and no retries. All short prefixes precede frame 16;
numerical failure blocks the longer screen, not a selectively scored result.
Available same-net exhaustive results isolate fault-integration discrepancy;
input quadrature and finite-reference Monte Carlo error remain separate.
Two fault repetitions do not certify tails or full distribution accuracy.

Optional `--fault-rule shifted-net` (both runner and executable) uses a fresh
52-bit digital shift of the frozen uniform net per input point/raw label.
This preserves each path's existing uniform marginal and importance correction,
but paths in a net are dependent. It is a separately audited 96-slot comparison,
not a retry of an unlucky independent-path result; use a new output directory.
The default test rule remains `iid`. Production has neither path enabled.
`--fault-rule all-observation` freezes the existing defensive, all-observation
autoregressive history proposal at each original-input point. Every sample is
corrected by the density of the entire proposal mixture, including its prior
component. Point-local memoization avoids re-evaluating density/motion for a
repeated mask without changing any draws, weights or retained paths. No random
pilot adapts the proposal. Its distinct 96-slot campaign audits fresh roles;
per-node bit budget is `points * paths * (raw_count + 1)`. Existing output
directories/roles are not a new independent experiment: use frozen binaries and
streams for exact replay, not the runner to retry an unfavourable result.
The separately declared `--stage input-resolution --fault-rule all-observation`
has 24 slots at 2048 input points / 8 paths, retaining exactly the same 98,304
output evaluations as 512 / 32. Its finer input net is the existing frozen
2048-point rule, not a larger output budget or another truth cohort.
`--stage long-history --fault-rule all-observation --grid full-grid.json
--long-reference-dir /var/tmp/hexapod-gram-cost-full-20261018-01` declares 16
slots: eight frame-16 controls followed by eight original frame-64 histories,
128 points / 8 paths and the same 120-second timeout. Generate the full grid
with `make_relative_navigation_sobol_grid.py --dimensions 130 --output ...`.
Schema 2 retains all 130 original input directions; schema 1 cannot silently
stand in for it. The first 34 coordinate words match the original frozen grid.
This is a long-history diagnostic, not permission to bypass an accuracy miss.

### Joint original-prior input/fault annealing (offline)

`test_relative_navigation_joint_annealing` defaults to a separate no-resampling AIS
prototype. It starts every path from the original Gaussian input innovations
and original packet-label prior, then uses a fixed 32-stage likelihood bridge,
prior-preserving pCN input moves and all-observation label Gibbs updates.
Affine motion remains analytically integrated. Weight increments use the state
**before** each invariant transition. No global fitted Gaussian, history
deletion, noise inflation or production aiding is used. Initial out-of-domain
draws contribute zero weight and are not redrawn; arithmetic failure invalidates
the request. Finite normalized summaries and path ESS do not certify coverage.

From `hexapod-server`:

```bash
cmake --preset tests
cmake --build --preset tests --target test_relative_navigation_joint_annealing
ctest --preset tests -R relative_navigation_joint_annealing --output-on-failure
python3 tools/run_relative_navigation_joint_annealing.py \
  --reference-dir /var/tmp/hexapod-shape-screen-20261019-01 \
  --long-reference-dir /var/tmp/hexapod-gram-cost-full-20261018-01 \
  --binary build-tests/test_relative_navigation_joint_annealing \
  --output-dir /var/tmp/hexapod-joint-annealing-screen-20261019-01
```

No arguments runs finite-state evidence/moment identities, an intentionally
wrong weight-after-move negative control, pCN prior cancellation, and actual
domain-zero/arithmetic-failure contracts. Explicit CLI:
`--source original-reference.json --streams streams.json` (six unsigned
`node_seeds`, schema 1). The fixed screen has 32 slots across four original
histories, 4/8/16/64 frames and two fresh fault/input sampling repetitions;
32 paths/node, 32 temperatures, pCN step 0.25, serial 120-second timeout and
no retries. Maximum 6,336 model-point calls/request and 343,168 bit draws/node.
The separate `--input-move marginal-slice` experiment (runner and executable)
uses the existing four-label marginal-context target during an original-input
ellipse, then redraws that label block before the remaining label scan.
It keeps 32 paths/32 temperatures and the same 120-second timeout; 32 trials
per slice imply a hard maximum 196,800 model points/request, below 300,000,
and 376,960 bit draws/node. Bracket exhaustion invalidates the request, not a
silently accepted self-loop or a retry. Its fresh roles/capture are separate
from the pCN experiment. Production is unchanged.
The original IID/shifted-net fault-path screens completed **192/192** cases;
the later pCN/context AIS screens completed **32/32 each**, but neither resolved
full-history accuracy. See the [campaign](../docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md).

The user-authorized **test-only** `--method smc` option (runner and executable)
resamples computational samples within each of the six original prior nodes.
All fault explanations remain in the model. It never resamples away a prior
node; an all-zero island withholds the entire result. Island evidence includes
every pre-resampling incremental normalizer and determines the final node
weights. Use the same command above with `--method smc` and a **fresh** output
directory. `--input-move marginal-slice` combines the same resampling/evidence
accounting with the bounded coupled input/label transition (maximum 196,800
model points/request and 376,992 bit draws/node).
Fixed 32 particles/node and 32 temperatures cost at most 6,336 model points and
343,200 bit draws/node, with the same 32 slots, 120-second timeout and no retries.
Output includes pre-resampling ESS, selected parents and surviving initial
ancestors at every stage; equal final weights are deliberately not reported as
independent-path ESS. Resampling does not certify mixing or uncertainty coverage.
Production fusion, physical noise/domains and all authority flags are unchanged.

`--resample-rule ess-half` (SMC only; default `always`) resamples when weight
ESS drops below half the island size, or when initial domain-zero samples must
be removed. Unequal weights are retained through every skipped resampling stage
and in the final posterior. One reserved offset is consumed per stage, keeping
the declared bit bounds unchanged. Stage output records `resampled`; each node
reports original prior mass, island log-evidence and final posterior mass.
The runner audits fresh rule-specific streams. No arguments also checks
finite-state never/adaptive/always-resampling evidence/moment identities and
detects the deliberately wrong reset of carried unequal weights.

### Exact prior-node marginalization in SMC (offline)

`test_relative_navigation_node_marginal_smc` evaluates all six original nodes
inside every input/fault particle. It uses the exact sum
`g_beta = sum(prior_node * L_node^beta * domain_indicator)` for positive beta
and the unrestricted original prior at beta zero. Weight increments are
`g_beta/g_previous`; final analytic state components use exact conditional node
weights. No six independent evidence estimates, selected node subset, fitted
prior, new sensor assumption or production change is involved.

From `hexapod-server`:

```bash
cmake --preset tests
cmake --build --preset tests --target test_relative_navigation_node_marginal_smc
ctest --preset tests -R relative_navigation_node_marginal_smc --output-on-failure
python3 tools/run_relative_navigation_node_marginal_smc.py \
  --reference-dir /var/tmp/hexapod-shape-screen-20261019-01 \
  --long-reference-dir /var/tmp/hexapod-gram-cost-full-20261018-01 \
  --binary build-tests/test_relative_navigation_node_marginal_smc \
  --output-dir /var/tmp/hexapod-node-marginal-smc-screen-20261019-01
```

The executable accepts `--source original-reference.json --streams population.json`
(schema 2, one unsigned `population_seed`); no arguments runs law/accounting
contracts. Fixed 32 particles, 32 temperatures, pCN 0.25 and ESS-half resampling
retain up to 192 endpoint components and require at most 6,336 model points and
343,200 bit draws/request. The matched 32-slot screen uses 32 new population
roots, serial 120 seconds, no retries, and withholds numerical failures rather
than renormalizing a successful subset. It records all six node masses, global
ancestry and reference CDF/mean discrepancies. None of these diagnostics is an
uncertainty-coverage certificate.

`--input-pcn-step 0.8` (runner and executable; default `0.25`) is a separately
audited, fixed-cost mixing comparison. Only these two scales are accepted; it
does not change sensor noise or the physical prior. Stage input/label acceptance
counts are reported and checked against the full totals. Use a fresh output
directory for each setting; neither setting is automatically selected for
production or retried after failure.

`test_relative_navigation_prefix_innovation` closes the prefix-innovation
algebra gate without a sampling screen. Build that target and run
`ctest --preset tests -R relative_navigation_prefix_innovation --output-on-failure`.
It compares prefix/full original Gaussian maps, past measurement rows,
cross-packet covariance and dense evidence under future-innovation changes at
4/16/64 frames, all six nodes, missing records, overlapping intervals and
correlated/independent initial priors. The overlap/correlation variants are
synthetic algebra controls, not new truth histories or changed reference files.

`test_relative_navigation_chronological_recursion` continues Stage-1 chronology:
exact conditional Joseph updates on original motion coordinates versus an
independent dense prefix Cholesky oracle, plus past domain factorization on
`inputInnovationBlocks` provenance. Build/run
`ctest --preset tests -R relative_navigation_chronological_recursion --output-on-failure`.

`test_relative_navigation_chronological_rbpf` adds the short-prefix chronological
RBPF skeleton: sample nonlinear inputs/labels, retain the analytic motion
recursion, exhaustively match label/dense/joint identities on prefixes of at
most four packets, and exact same-history label rejuvenation (with Markov,
label-prior-omission, disordered-observe and frozen-genealogy negatives).
Build/run
`ctest --preset tests -R relative_navigation_chronological_rbpf --output-on-failure`.

`test_relative_navigation_chronological_csmc` continues Stage-1 chronology with
conditional-SMC + full-suffix ancestor-sampling label rejuvenation. The
2026-10-19 correctness repair adds one-step probability-conservation checks
against exhaustive targets (1/3 packets; with/without resampling), not merely
valid-mask rebuilds. Conditional-run evidence is diagnostic, not an unbiased
normalizer. Build/run
`ctest --preset tests -R relative_navigation_chronological_csmc --output-on-failure`.

`test_relative_navigation_prediction_update_identity` contracts the offline
prediction/update mean identity
(`candidate−original = local_update + upstream_and_prior_shape`) on
`docs/testing-baselines/hardware/fusion-branch-stage-report-2026-10-19-01.json`
(digest pinned). Build/run
`ctest --preset tests -R relative_navigation_prediction_update_identity --output-on-failure`.

`test_relative_navigation_stage2_accuracy` is the Stage-2 accuracy harness: it
keeps the Gaussian chronological baseline (still fails h2 under unchanged
gates) and scores the wired original-innovation repair path (mixture-moment
means + sobol2048 CDF/evidence) against the same predeclared mean/CDF/evidence
gates. Digests pinned for filtered-prefix, branch-stage, mixture-moment, and
shape-candidate reports; gates not retuned. Build/run
`ctest --preset tests -R relative_navigation_stage2_accuracy --output-on-failure`.
JSON `stage2_passed` records the original-innovation verdict (currently true
on the frozen frame-4 cohort). Not a cost/worker or production confidence
certificate. Campaign plan: chronology → accuracy → cost → worker integration,
each with separate pass/fail.

`test_relative_navigation_stage3_cost` scores Stage-3 cost for the fixed
Stage-2-passing original-innovation / sobol2048 family under the predeclared
600 s whole-request wall with Stage-2 gate retention (mixture L5 coupled path
as expensive control; sobol2048-alone as declared bounded substitute). Digests
pinned; budget not raised. Build/run
`ctest --preset tests -R relative_navigation_stage3_cost --output-on-failure`.

`test_relative_navigation_stage4_worker` is the Stage-4 worker-integration
harness: it hosts `sobol2048_shape_preserving` inside
`ShadowShapePreservingProcessor` (observation-only shadow-worker contracts) for
the four frozen frame-4 histories, retains Stage-2/3 gates, and forbids
production/confidence/control promotion. Pinned Sobol grid:
`docs/testing-baselines/hardware/fusion-shape-sobol-grid-2026-10-19-01.json`.
Build/run
`ctest --preset tests -R relative_navigation_stage4_worker --output-on-failure`
(timeout 600 s). Existing `ShadowProcessor` (ConditionalTrajectory) is
unchanged and remains approximate/uncertified.

Correctness-repair scope (2026-10-19): the Sobol shadow processor now retains
actual admitted prediction knots, plans and records. Tests exercise reordered
receipts, duplicate idempotency, changed-input sensitivity and the real worker
queue/thread boundary with a controlled clock. That clock test is **not** a
real-time freshness qualification; the expensive Sobol host is still offline.

`test_relative_navigation_joint_trajectory_solver` is the replacement
**offline fixed-node/full-fault-history** trajectory solver. It minimizes the
original Gaussian-innovation prior plus each physical camera factor once;
Levenberg–Marquardt damps the coordinate step, never camera noise. Static camera
bias and all process/exposure correlations remain. Its nonlinear MAP and local
Gauss–Newton covariance are **not** a posterior mixture, CDF, confidence or
production-fusion qualification. Linear contracts compare mean/covariance and
evidence to the existing exact oracle without loosening its tolerances.

From `hexapod-server`:

```bash
cmake --build --preset tests --target test_relative_navigation_joint_trajectory_solver -j2
ctest --preset tests -R relative_navigation_joint_trajectory_solver --output-on-failure
# Optional single-branch diagnostic; bits index retained RAW packet IDs.
build-tests/test_relative_navigation_joint_trajectory_solver \
  --source /absolute/path/to/frozen-reference.json --node 0 --fault-mask 0
```

`--node` selects original node 0–5; `--fault-mask` is an unsigned decimal
64-bit mask. Missing packets have no fault bit. No dominant/latest-fault
substitution occurs. A nonconverged diagnostic exits unsuccessfully, without
publishing a posterior. The old Phase-L `--rts`, `--ipls-sweeps > 0`, and
positive `--ieks-lambda` experiments now **fail closed**: their merged-history
RTS, evidence reapplication and camera-noise inflation were not valid tests of
the cited methods. Default Phase-L runs and production remain unchanged.

`test_relative_navigation_joint_proposal_integral` is the next **test-local,
offline full-posterior importance-integration experiment**, not a mode switch.
Joint LM fits prepare marginal input Gaussians; they never become physical
priors, posterior means or evidence. An explicit original-prior/Student
defensive mixture retains support if a fit fails. Every input and full fault
history is corrected by its entire proposal-mixture density; conditional
motion is integrated analytically. Domain-zero draws count and are not redrawn.

From `hexapod-server`:

```bash
cmake --build --preset tests --target test_relative_navigation_joint_proposal_integral -j2
ctest --preset tests -R relative_navigation_joint_proposal_integral --output-on-failure
build-tests/test_relative_navigation_joint_proposal_integral \
  --source /absolute/path/to/frozen-reference.json \
  --streams /absolute/path/to/six-node-streams.json
```

The streams JSON is `{"schema_version":1,"node_seeds":["1","2","3","4","5","6"]}`
(illustrative only; qualify real streams before scored draws). The executable
locks 256 attempted draws per each of six nodes and at most 2^20 random words
per node, and accepts only existing f4/f8/f16 source fixtures. Numerical
completion exits zero even when the separately reported unchanged accuracy
gate fails; invalid input exits nonzero. No hardware or worker is connected.

For the predeclared 24-request development screen, from `hexapod-server`:

```bash
python3 tools/run_relative_navigation_joint_proposal.py \
  --source-dir /absolute/path/to/existing-frozen-sources \
  --output-dir /absolute/path/to/NEW-screen-directory
```

The runner refuses an existing output directory, audits/persists expanded
random roles against captured historical reservations before scoring, freezes
source/executable digests, and retains timeouts/failures in its denominator.
Two numerical repetitions are **not new truth histories**, ESS is descriptive,
and neither a green algebra test nor finite importance output qualifies fusion.
See promotion-status §14 for the locked proposal, budget and decision.

Both the executable and runner accept optional `--pool-node-histories` at the
end of the command. This test-only variant shares the union of original-zero
fault modes across all six nodes for **proposal preparation only**, checking
identical persistent raw-ID bit order. Every node still retains its own
original prior, gain, nonlinear model and full fault law. The runner reserves
distinct streams for this method and includes earlier joint-proposal screen
reservations in its audit. It does not pool a favorable subset of outcomes.

Additional **offline experiment flags**, accepted by both the executable and
runner:

- `--variance-reduced` implies the pooled proposal. It fixes input-component
  allocation counts, weights by their actual fractions, and sums a canonical
  four-label fault block using the full proposal's complement marginal.
- `--antithetic-inputs` also implies variance reduction. It allocates whole
  Gaussian/Student reflection pairs and retains both inputs; every pair and
  its block descendants share one statistical group.

Both retain 256 input attempts per node and the existing 300,000 conditional
state cap, reserving at most 24,576 descendant slots per request. This is more
analytic work, **not** more independent samples. Domain zeros are not redrawn.
Output includes per-functional input-component mass/variance and signed
full-fault-history covariance contributions. Grouped SE/ESS are integration
diagnostics, not calibrated physical uncertainty or error bounds; covariance
integration SE is unavailable rather than fabricated from dependent children.
No negative-weight CDF smoothing or physical noise/prior change is involved.
See promotion-status §15 for the declared screens and retained outcomes.

`--net-grid /absolute/path/to/fusion-joint-proposal-net-2026-10-19-01.json`
implies antithetic/block integration, using separately digitally shifted net
prefixes per node/component. This flag is accepted by both tools. Random
shift words and deterministic point words are counted separately. Net points
are dependent: within-run integration SE is explicitly unavailable (`null`),
and influence scatter must not be used as an IID error bar. Non-power-of-two
prefixes have no full Sobol balance guarantee. The frozen table is generated
offline by `tools/generate_relative_navigation_joint_net.py --output NEW.json`
with SciPy; neither production nor the C++ executable depends on SciPy.

### Corrected quadratic export and exact-node cost diagnostics

These are software-only development tools; they grant no fusion authority.
Run from the repository root after building the corresponding server test target.

```bash
python3 hexapod-server/tools/run_relative_navigation_joint_quadratic.py \
  --source-dir /var/tmp/hexapod-node-marginal-smc-screen-20261019-01 \
  --output-dir /var/tmp/hexapod-joint-quadratic-NEW
```

The runner freezes source, binary and reference hashes before the 24 requests.
It checks a complete `J H^-1 J'` output projection and the quadratic evidence
normalizer. `--good-seed` initializes from the fixed good-label branch before
optimizing the original local fault mixture. This remains an approximate full
batch; it does not implement chronological bounded history. Every failed node
withholds the result. The 0.25/0.05/50 ms gates are unchanged.

Both the joint-proposal executable and its runner also accept `--fast-labels`,
which implies `--sum-nodes` and the fixed first-four-ID block. This experimental
path freezes a normalized defensive label proposal at the zero input and shares
the common complement conditioning across all 16 block descendants. It retains
the full original fault law in target weights and all six target nodes. It is
a distinct proposal experiment with fresh reserved streams, not a replay of the
earlier 24/24 score. See working-plan §15 for results and decisions.

`--shared-tree` on the joint-proposal executable preserves the original
structured proposal and changes only the conditional Gaussian calculation.
For a same-stream retention run (no new accuracy trials):

```bash
python3 hexapod-server/tools/replay_relative_navigation_shared_tree.py \
  --baseline /var/tmp/hexapod-joint-proposal-exact-nodes-20261019-01 \
  --output-dir /var/tmp/hexapod-shared-tree-retention-NEW
```

The replay checks moments, CDFs, evidence and random-word/group identities against
the original 24/24 run. Phase timings distinguish preparation, integration and
summary. `test_relative_navigation_physical_boundary` separately checks a joint
recent-physical-state projection and affine propagation. This projection retains
retired innovation uncertainty; it is not yet a chronological nonlinear filter.

The quadratic runner/executable also accept the mutually exclusive method flags
`--physical-sum` and `--second-order`. These replay a recursive six-node physical
separator with six retained knots and four recent fault bits. `--second-order`
adds Gaussian predictive curvature moments; camera/fault noise stays separate
from the statistical approximation residual. Both variants are explicitly
approximate and must pass the original frozen gates. The runner retains every
refusal/failure and freezes actual transitive source hashes before scoring.

`test_relative_navigation_physical_recursive_session` is the persistent,
test-only counterpart: initialize once, admit two new acquisition knots and
their declared captures per window, retain the six-node bank, then construct
a publication. Invalid windows are atomic across nodes and fence publication;
late outputs are withheld without discarding the numerical bank. Both camera
fault alternatives and full state cross-covariance remain represented. This
interface is **not connected to production fusion or live sensors**.

```bash
# From the repository root, after building the target with the tests preset:
python3 hexapod-server/tools/replay_relative_navigation_physical_session.py \
  --source-dir /var/tmp/hexapod-node-marginal-smc-screen-20261019-01 \
  --output-dir /var/tmp/hexapod-physical-persistent-NEW
```

The executable also accepts `--source frozen-reference.json`. Add the explicit
`--block-algebra` flag to the executable or runner to compare selector/new-state
block covariance propagation against the original dense algebra. This keeps
every covariance term and all domain/PSD checks; it does not alter the model.
The contracts compare every component, predictive evidence, mean and full
covariance with the cold-prefix implementation. Timing reports separate raw
evidence age from admission-to-publication work, including output construction.
Repeated overlapping development prefixes are not live-clock, sustained-queue
or p99 qualification, and timely approximate output grants no control authority.

The additional test-only `--split-height` flag (requires `--block-algebra`)
compares a fixed three-component shared-height density approximation. It uses
positive GH3 weights for half the height variance and retains the other half
as a Gaussian residual, preserving moments through degree five and all prior
cross-covariance. It is **not identical to the original Gaussian density**;
the sixth standardized moment is 14.25 instead of 15. Nuisance-cell provenance
survives recent-fault closure, all six nodes remain, and storage is capped at
288 components. No split width, noise or acceptance gate is tuned automatically.
This is an explicitly approximate development experiment, not a production mode.

### Bounded nonlinear-input / exact conditional-motion experiment

The test-only `test_relative_navigation_bounded_nonlinear_rbpf` samples the
original nonlinear gyro/height/attitude uncertainty, while conditionally
integrating position, velocity and persistent camera bias. All six original
model nodes and both packet-fault likelihoods remain. Computational particle
resampling is not model pruning. No production option or authority is added.

From the repository root, after building the two targets with the server tests
preset:

```bash
hexapod-server/build-tests/test_relative_navigation_conditional_motion_separator
hexapod-server/build-tests/test_relative_navigation_bounded_nonlinear_rbpf
python3 hexapod-server/tools/run_relative_navigation_bounded_nonlinear_rbpf.py \
  --source-dir /var/tmp/hexapod-node-marginal-smc-screen-20261019-01 \
  --output-dir /var/tmp/hexapod-bounded-nonlinear-rbpf-NEW \
  --declared-frontier-twin
```

The runner freezes its actual transitive source archive, binary, fixtures,
streams and parameters before execution. It retains all 24 reused development
comparisons and eight independent computational repeats of the already-open
short nonlinear case. These are not 32 independent truth histories or a
held-out test. Output directories must be new. F remains sealed.

The executable also accepts `--source frozen-reference.json --stream-seed N`.
The executable and runner accept **one** mutually exclusive experimental flag:

| Flag | Explicit computational method |
| --- | --- |
| none | Prior nuisance proposal, sampled current label, multinomial resampling |
| `--stratified-resampling` | Stratified rather than multinomial offspring selection |
| `--adapted-ancestor-resampling` | Select ancestors using new predictive mass before drawing the label |
| `--stratified-initial-prior` | Latin-hypercube original Gaussian initial proposal plus adapted ancestors |
| `--auxiliary-lookahead` | Positive defensive auxiliary proposal with its exact importance correction |
| `--delayed-fault-labels` | Keep the latest two raw labels analytically; conditionally sample older labels |
| `--two-population-delayed` | Two independent populations of 256 per original model node; combine unnormalized evidence, not equally weighted normalized posteriors |
| `--declared-frontier-twin` | Above plus exact retirement using the complete known synthetic acquisition schedule |

The two-population methods use **3,072 nonlinear particles**, up to four
conditional Gaussians per particle (eight transiently). Six position knots plus
current velocity and one persistent bias bound motion dimension at 16. A
complete declared frontier can reduce this to eight at a window boundary;
pending or delayed exposures must keep their needed positions. The synthetic
frontier must not be assumed for live sensor queues.

Same-stream execution/storage changes have a separate retention control:

```bash
python3 hexapod-server/tools/compare_relative_navigation_rbpf_retention.py \
  --baseline /var/tmp/hexapod-bounded-nonlinear-rbpf-BASELINE \
  --candidate /var/tmp/hexapod-bounded-nonlinear-rbpf-CANDIDATE \
  --output /var/tmp/hexapod-bounded-nonlinear-rbpf-retention-NEW.json
```

It compares all per-axis means, variances, both CDF limits, node evidence and
exact genealogy counts under identical fixtures, streams and budgets. Full
covariance equivalence is checked by the separate dense-batch algebra contracts.
Per-window timings here measure numerical updates only; they exclude final
publication construction and are **not** acquisition-to-publication or queue
qualification. Accuracy does not grant confidence/control authority.

Add `--persistent-session` to the runner together with
`--declared-frontier-twin` to replay through the new test-only admitted session
(build `test_relative_navigation_nonlinear_rbpf_session` first). This keeps the
same numerical populations and streams, but validates complete capture plans,
clock/identity order and binding pending declarations, commits all replicas
atomically, and guards publication using raw acquisition age plus processing,
waiting and summary time. Late output is withheld; its numerical bank survives.
The JSON scores the numerical bank separately from published-window counts.
This wrapper is not yet an asynchronous live worker or deadline qualification.
Add `--parallel-summary` only with `--persistent-session` to compare up to six
independent output-construction workers. Output ranges are disjoint; node,
particle and branch order and the final reductions remain unchanged. The
serial implementation remains the same-stream numerical control. This is an
explicit test-only execution experiment, not a changed probability model.
Add `--compact-output` with `--persistent-session` to store only each component's
conditional 6×6 motion covariance, retaining all 15 means and the full 15×15
mixture covariance. Both CDF limits and sampled/shared uncertainty remain.
`--node-workers N` (`1..6`, requires `--persistent-session`) selects a fixed
persistent population-worker pool rather than creating threads each window.
With compact output and `--parallel-summary`, that same pool builds outputs.
All options remain test-local and must pass identical-stream retention controls.

`test_relative_navigation_rbpf_worker` hosts this sampled bank in the existing
observation-only asynchronous worker, not in `RobotRuntime`. Its bounded queue
retains one overflow input verbatim and fences output on unrecoverable loss.
Original evidence/admission times survive retry; age checks include queue wait,
model processing, summary and snapshot time. The small worker payload exposes
all 15 means/full covariance only, **not** the full mixture CDF or a confidence
certificate. The processor retains the compact mixture internally.

```bash
# From repository root, after building test_relative_navigation_rbpf_worker:
hexapod-server/build-tests/test_relative_navigation_rbpf_worker
hexapod-server/build-tests/test_relative_navigation_rbpf_worker --queue-benchmark
python3 hexapod-server/tools/run_relative_navigation_rbpf_queue.py \
  --output-dir /var/tmp/hexapod-rbpf-queue-NEW --repeats 3
```

The second command offers a synthetic 64-frame stream at 40 ms per two-frame
window through a four-slot queue plus one overflow slot. It reports overload,
loss, stale completions and usable snapshots without changing the 50 ms age
guard. It is a queue-pressure measurement, not an accuracy or live-sensor test.
The runner freezes source/binary hashes and a source archive before execution;
`--repeats` accepts `1..5` (default three). Repeats reuse the same generated
truth/input stream and are not independent uncertainty-coverage histories.
An epoch, stream or calibration change immediately fences the worker at
ingress; this instance cannot automatically reset its prior or restart.

The additional `--one-label-delay` flag (requires `--persistent-session`) is a
separate **sampling-method experiment**, not an exact-storage optimization.
It keeps the same nonlinear particle/model budget, original fault law and both
predictive likelihoods, but conditionally samples the older label one packet
sooner. The analytic bank is two persistent/four transient components rather
than four/eight. It must pass a fresh frozen mean/CDF screen; the unchanged
two-label method remains the default. Do not use the same-stream retention
tool to claim the two algorithms should produce identical samples.
The queue runner accepts the same explicit `--one-label-delay` flag after the
candidate's accuracy screen passes; it is never an automatic overload recovery.

Delayed-label particles now read their motion state directly from the analytic
bank instead of retaining a duplicate representative. Legacy sampled-label
particles own a separate singleton; copying/resampling preserves independent
value-owned Gaussians. Frozen same-method tests cover both label budgets.

`test_relative_navigation_rbpf_sustained --windows 256 --one-label-delay`
extends the synthetic worker diagnostic to 10.24 seconds with the same queue
and age limits. `--windows` accepts canonical integers `2..256`; omitting the
method flag retains the two-label default. The no-argument CTest checks the
report's timing-quantile helpers only, not realtime performance. The paced
run records every processor return, original evidence age, service/queue
duration, core stale/publication counters, terminal PSD validity and population
ESS/genealogy. Return-time eligibility precedes the core's actual publication
check and must not be reported as that decision. Timing quantiles are measured
sample statistics, not deadline bounds. No result grants confidence or control
authority; this target does not connect to hardware or production fusion.

After building the sustained target, freeze three execution measurements with:

```sh
python3 tools/run_relative_navigation_rbpf_sustained.py \
  --output-dir /var/tmp/rbpf-sustained-new --windows 256 --one-label-delay
```

The runner archives its transitive source closure, binary/input identities,
raw output and all outcomes before producing a diagnostic report. Repeats
reuse the same truth stream. An explicit `--binary` supports independently
built executables, but source/binary binding must be established by that build's
separate frozen build record; a supplied filename is not an attestation.

The separate `test_relative_navigation_rbpf_history` target performs numerical
chronological recursion without real-time pacing. Its default CTest is a
four-frame two-label smoke test, not a long-history accuracy certificate.
For the predeclared eight computational streams on each of two fixed
drift/missing histories, run from `hexapod-server/`:

```sh
python3 tools/run_relative_navigation_rbpf_history.py \
  --output-dir /var/tmp/rbpf-history-new --one-label-delay
```

The runner freezes source/binary/stream/input identities before evaluating
checkpoints 4/16/64/128/512 and preserves full moments, both truth-CDF limits,
node evidence and genealogy. It reports between-stream dispersion and mean
MCSE, normalized by estimated posterior SD only where nonzero. These are not
reference-error bounds, coverage histories, deadline scores or confidence
certificates. No automatic retry, prior redraw, covariance jitter or live
sensor/production integration occurs. The target also accepts the explicit
diagnostic form `--frames 4|16|64|128|512 --stream-seed N [--missing]
[--one-label-delay]`; canonical unsigned decimal arguments are required.

`run_relative_navigation_bounded_nonlinear_rbpf.py --coupled-model-streams`
is a separate test-only common-start random-number experiment, requiring
`--persistent-session`. It pairs computational randomness across the six
original model alternatives while retaining two independently seeded replicas
per model and unchanged evidence-weighted aggregation. Individual adaptive
resampling decisions are not synchronized, so common starts do not guarantee
continued coupling. The original independent streams remain default. The
new-method mean/CDF screen must pass before any longer-history experiment;
same-stream equality with the old method is not expected. Unit controls
instead require each model/replica to exactly equal its own seed-matched
independent control. No production worker enables this flag automatically.
If the new-method development screen passes, the history runner accepts the
same explicit `--coupled-model-streams` flag for the frozen long-history
comparison. It still reports computational dispersion, not a resolved reference.
The 2026-10-20 common-start pilot passed the short screen but worsened the
predeclared long-history CDF dispersion in both profiles. It is **rejected as
a solution** and retained only as a reproducible diagnostic; independent
model streams remain the default. See the working fusion plan §§21–23.

The separate `--indexed-random-substreams` experiment requires both
`--persistent-session` and `--coupled-model-streams` in the development runner.
It addresses original-generator draws by replica seed, operation stage,
logical event and particle. Initialization/process/stratified-resampling/retired
label stages have distinct keys; skipped work cannot consume another stage's
draws. The addressed recipe is versioned in the manifest, and transaction-local
counters are committed only with the bank. It does not synchronize ESS decisions
or add particle jitter. Both flags remain off by default, and the short frozen
accuracy screen must pass before any longer test. Address-grid and per-model
seed-matched controls do not constitute a convergence/RNG-independence proof.
The frozen indexed-substream screen was **23/24 + 8/8**, with CDF error
**0.0654** against **0.05** on `h1-drift-f16-r0`. That recipe is rejected
before any long-history comparison.

### Offline reference precision and move-design controls

From the repository root, `python3
hexapod-server/tools/run_relative_navigation_evidence_resolution.py --help`
describes the fixed 32-run **offline** reference pilot. It pools unnormalized
evidence, not equally weighted normalized posteriors, and records the two
16-run groups, evidence contributions and ratio-MCSE diagnostics. Explicit
isolated binaries require their frozen build record. It never qualifies a
reference or modifies a historical candidate score.

`run_relative_navigation_reference_crosscheck.py --help` describes the separate
two-run, four-chain, 4,096-draw collapsed-temperature cross-check. Supply
`--build-dir`, `--source`, `--pool-report`, `--candidate` and a new
`--output-dir`. The build directory must contain the separately frozen source
archive/manifest, successful Release/sanitizer build record, contract logs and
`release/{conditional-blocks,reference-validator}` executables. Reproduction
sources and exact build commands are in the campaign's evidence archive.
`--prepare-only` audits/freezes commands without sampling. No automatic retry,
seed search, ladder retuning or source recapture occurs. Complete cold traces
are checked with `relative_navigation_reference_validator`, also a tests-preset
build target. The validator reconstructs all retained rows, not merely a
reported summary. Its input is a complete trace, not the compact validation
output. Both scripts provide `--self-test` contracts.

Stream separation is audited by logical role and by independent whole run.
Within-run model dependence is recorded, not miscounted as extra independent
reference samples. Finite generator-cycle separation is not an independence
proof. The original pool contains one near-overlapping model pair in one run;
the independent cross-check retains that diagnostic and uses unchanged roots.

The test targets `test_relative_navigation_resample_move_oracle` and
`test_relative_navigation_full_history_particle_gibbs_oracle` enumerate tiny
finite laws to check invariant moves, lost-boundary recovery and model-weight
accounting. They include deliberately invalid kernels as negative controls.
They are **not** continuous-model implementations or timing/coverage passes.
Refreshing within-model paths alone does not correct already-wrong historical
model evidence. See working-plan §27 for results and the next integration gate.

Build `relative_navigation_model_conditional_replay` with the tests preset.
Run it with `--contracts` for the independent scalar/2D-Gaussian controls, or
with a complete frozen cold-trace JSON path to reconstruct **every** retained
whole-input history and all six conditional model likelihoods. It compares
cached-Gram, dense-precision and original-motion-row calculations; selected
means/covariances must also reproduce the source. It records conditional model
probabilities, without resampling, changing chain occupancy or using an old
particle bank's accumulated evidence weight. Invalid reconstruction rejects
the input; only a declared physical-domain exclusion is a zero candidate.
This is an offline replay/integration seam, not a particle-Gibbs implementation,
an estimate of the six marginal evidence integrals, or a production filter.

The subsequent test-only target `test_relative_navigation_full_history_pg`
implements ordinary whole-history conditional SMC followed by an exact
six-model Gibbs update. With no arguments it runs contracts. From the repository
root, after building the target with the tests preset, audit a complete frozen
trace with:

```sh
hexapod-server/build-tests/test_relative_navigation_full_history_pg \
  --source /path/to/complete-cold-trace.json --audit-only
```

The experimental sampling form requires `--source`, `--particles`, `--draws`,
`--warmup` and `--root`, all explicit. It preserves an entire reference path,
including old input innovations and every raw fault label. Bootstrap incremental
weights use full-history likelihood ratios; overlapping exposures and shared
Gaussian motion are not treated as independent local observations. The final
model draw uses the complete joint conditional, not an old bank normalizer.
Ordinary PG is the default. The separate explicit `--ancestor-sampling` option
reconnects conditioned suffixes using the **full future likelihood**, not a
local transition approximation. Neither mode is a live worker or a deadline
qualification.
The initial full-trajectory adapter supports at most 64 frames.

The separate test-only target `test_relative_navigation_chronological_likelihood`
replays a fixed complete original input history and fixed raw labels using the
conditional Gaussian motion separator. With no arguments it checks all six
models at 4/8/16/64 frames, initial motion/input correlation, overlapping
exposures, missing-frame geometry, identity and invalid-input controls. From the
repository root, after building the target with the tests preset:

```sh
hexapod-server/build-tests/test_relative_navigation_chronological_likelihood \
  --source /path/to/complete-cold-trace.json
```

This audits **every retained row against all six models** using the independent
original-motion-row batch oracle. It reports likelihood, current conditional
mean and covariance errors. Original ten-dimensional process-root coordinates
are preserved; raw-label priors are not counted twice. Gaussian position clones
retire only using the complete declared future exposure schedule, including
missing slots. Geometry checks run on every prediction, even inside sensor
gaps. This adapter is test-only, capped at 64 frames, and does not qualify
long-history mixing, runtime deadlines, confidence or control authority.

After the standalone replay audit passes, `test_relative_navigation_full_history_pg`
accepts the explicit `--chronological-likelihood` option (including with
`--audit-only`). It replaces only the test-local fixed-history likelihood and
conditional output calculation. The default remains the original dense path;
whole-history proposals, full-future ancestor weights, all labels and six-model
Gibbs updates are unchanged. Floating-point Gaussian results are not claimed
bitwise identical.

`python3 hexapod-server/tools/run_relative_navigation_chronological_pg.py --help`
describes the corresponding same-stream check. Supply a separately validated
`--build-dir`, a frozen PGAS pilot or 32-request screen as `--baseline-dir`, and
a new `--output-dir`. With no extra flag it requires exact retention of existing
default-off values (apart from elapsed time). With `--chronological-likelihood`
it reports exact input/label/model decisions separately from Gaussian algebra
roundoff, and independently reconstructs/rescores every retained result. The
same commands and roots are inherited before running, never seed-searched or
retried. `--self-test` includes default corruption and changed-path controls.

The independent `test_relative_navigation_original_fault_history` target tests
identity-bound storage beyond 64 raw labels. Prefix/reference-suffix joins keep
every label, including beyond index 511; legacy conversions reject rather than
truncate wide histories. Existing <=64 label/prior arithmetic is retained.
The original PG/PGAS driver remains capped at 64 frames. The separate wide
test-only driver described below connects the generalized path, likelihood and
complete-label exports; it does not increase the original dense oracle's cap.

`test_relative_navigation_original_innovation_schedule` tests the other long-path
prerequisite. A two-step original model defines a constant-cadence innovation
basis; all 513 initial/process blocks are retained for a 512-frame schedule.
Expansion is bitwise identical to the untouched dense oracle through f64 for
all six models, including correlated initial motion/input uncertainty. The
constant-cadence API rejects a variable-cadence prototype rather than silently
reusing a wrong root. This is Gaussian-coordinate storage/provenance only—not
a 512-frame posterior, a generalized sampler, or a larger dense-oracle cap.

The test-only `test_relative_navigation_wide_chronological_likelihood` target
connects those foundations to **fixed-input/fixed-label** chronological replay
through 512 frames. Its contracts compare all six models against an independent
full-batch Gaussian motion calculation, including overlapping exposures,
missing slots, initial correlations and a changed fault label beyond bit 64.
This uses analytic integrated-acceleration covariances—not the chronological
Gaussian update/retirement routines—to build the batch oracle. No dense-model
limit, production mode or fault prior changes. From the repository root:

```sh
hexapod-server/build-tests/test_relative_navigation_wide_chronological_likelihood
hexapod-server/build-tests/test_relative_navigation_wide_chronological_likelihood \
  --source /path/to/complete-cold-trace.json
```

The source form compares every retained <=64-frame original path against the
previously validated chronological adapter, across all six alternatives.
Long replay returns the selected-label likelihood only; model/label priors
still belong in the sampler. This is **not** a 512-frame posterior or mixing
qualification.

`test_relative_navigation_wide_prefix_replay` tests the incremental boundary.
Snapshots are tied to the complete model/schedule identity and supplied original
input/label prefix. Changed old uncertainty requires restarting from the original
law; a different model cannot reuse the cache. The full future exposure frontier
keeps the two positions required by the next overlapping observation. A negative
control demonstrates why caching a terminal short-prefix output is insufficient.
The optional `--source /path/to/complete-cold-trace.json` audits all retained
original paths across all six models against full replay.

`test_relative_navigation_wide_history_pg` supplies a separate test-local wide
PG/PGAS kernel and complete posterior exports. With no arguments it checks exact
same-stream short-path compatibility and four 512-frame plumbing scans. Sampling
uses either `--source /path/to/complete-cold-trace.json` (through f64), or
`--history /path/to/previous-open-long-history.stdout` (the existing f512 stimulus,
not a posterior reference), together with `--particles N --draws N --warmup N
--root UINT64 [--ancestor-sampling]`. Ancestor sampling uses the **complete**
future likelihood ratio. Every original innovation and raw fault label remains
in the path, including all labels beyond bit 64. Long state-moment scratch records
do not encode labels in a truncated bitmask: complete labels and their summaries
are exported separately. No automatic sampler switch or production hook exists.

From the repository root, the independent experiment runner is:

```sh
python3 hexapod-server/tools/run_relative_navigation_wide_history_pg.py --help
python3 hexapod-server/tools/run_relative_navigation_wide_history_pg.py --self-test
```

Short comparison accepts `--build-dir` (independently frozen Release/sanitizer
validation), `--baseline-dir` (original PGAS pilot or complete 32-request screen)
and a new `--output-dir`. It inherits every frozen command/root, independently
reconstructs retained moments, all label/model occupancies and both CDF limits,
and separately checks exact input/label/model decisions. Run the fixed pilot
before the complete screen. Neither retries nor seed searches are performed.

Only after the complete screen passes with the same binary, `--history-context`
and `--short-screen-dir` enable a frozen four-particle/four-chain/16-warmup/
64-draw full-future-AS long **cost pilot** on an already-open history. Long
reference point scores are null, not a fabricated pass. This is not a qualified
long posterior, uncertainty coverage result or 50 ms worker benchmark.

For a completed single long-cost result, the offline analyzer
`analyze_relative_navigation_wide_history_pg.py --result-dir /path/to/result
--output /new/movement.json` independently validates the complete export again
and reports every original input coordinate, model indicator, raw label and
state-mean chain's movement/classical split R-hat. A null R-hat with between-chain
disagreement is not turned into a pass; globally constant indicators do not
certify recovery of unvisited explanations. `--self-test` includes frozen chains,
between-chain disagreement and a changing final coordinate/label beyond bit 64.
These are diagnostic computations, not additional posterior observations or
long-mixing acceptance thresholds.

The existing `test_relative_navigation_full_history_particle_gibbs_oracle` also
exhaustively checks exact MH-within-ancestor-sampling on its small finite model,
including wrong-future and asymmetric-proposal negative controls. Its joint-root
variant represents calibration once in the initial trajectory variable and
checks the original joint target, wrong-model joins and incorrect prior draws.
The continuous wide driver now also has the separate test-only `--mh-ancestor`
option, requiring explicit `--ancestor-sampling`. It makes one uniformly forced
ancestor-index proposal, evaluating the complete future for the reference and
proposal; no future truncation, reference-cache shortcut or silent fallback.
Original PG and categorical AS stay unchanged by default. MH helper contracts check target ratios, zero-weight/domain rejection and
complete state/RNG rollback, and both f512 profiles compare every evaluated
future likelihood bitwise against a full restart in audit-only tests.

The separate test-only `--joint-root` flag lets each conditional-SMC particle
carry one calibration index drawn from the original six-node prior at its root.
It never forces six particles or a per-model quota. Cross-model ancestor joins
use the parent's immutable replay provider and the complete future likelihood
**plus the reference suffix's raw-label prior under that parent model**; the
root prior is not multiplied twice. Local bridges use the selected path's model,
then terminal exact model Gibbs recomputes all six probabilities and outputs.
The finite exhaustive oracle includes model-dependent fault probabilities and
negative controls for omitted suffix priors and duplicate root priors. Continuous
contracts compare cross-model futures against dense and full-restart oracles,
and reject wrong-model caches. No production hook or automatic method switch
is added. With the flag absent, the existing output payload and RNG path stay
unchanged.

From the repository root, `python3
hexapod-server/tools/run_relative_navigation_joint_root_pg.py --help` describes
the fixed joint-root/sweep numerical experiment. It requires a fresh independent
Release/ASan/UBSan/ThreadSanitizer build and same-binary mechanical controls
(`--control-dir`, repeat for all four prior-method pilots). A full 24+8 screen
also requires a passing `--pilot-dir` and the full sweep mechanical control;
long `--history-context` probes require that same-binary passing short screen.
`--baseline-dir` supplies the original short commands and unchanged budgets;
fresh declared method roots are frozen before execution, never searched.
Four independently owned chains run in parallel, requests sequentially, with
CPU and elapsed costs recorded separately. All original inputs/labels, both CDF
limits and full retained moments are validated. `--self-test` checks malformed
root/model/audit metadata. Long point scores remain null, not a convergence or
50 ms deadline qualification.

The read-only `audit_relative_navigation_reference_precision.py --result
/path/to/complete-result.stdout --output /new/precision.json` adds rank-normalized
and folded split R-hat, bulk/tail and mean-functional ESS, and mean-functional
MCSE diagnostics. It covers every original input, raw label, all six model
indicators/conditional probabilities, full likelihood, state means and both
truth-CDF limits. It validates the complete original export first, uses no new
samples or external Python dependencies, and preserves frozen scores. Globally
constant or undefined probes remain explicitly unqualified/null; unvisited modes
are never certified. Its paired initial-positive/monotone ESS estimator is
explicitly identified, not claimed bitwise identical to Stan's antithetic end
correction. `--self-test` includes tied atoms, frozen/disagreeing chains, scale
mismatch, FFT versus direct autocovariance and direct defining-sum ESS checks.
The audit is not an independent inference algorithm, reference promotion,
new convergence threshold or online qualification.

After complete joint-root admission, `run_relative_navigation_reference_resolution.py
--build-dir /path/to/frozen/build --admission-dir /path/to/complete/joint-root/admission
--output-dir /new/rung` performs exactly four prospective budget-calibration
requests: sweep and joint-root/sweep on each already-open f512 profile. The
fixed rung uses four particles, four owned parallel chains, 64 warmup and
256 retained draws/chain, with the existing 900-second request ceiling. It
freezes fresh separate roots and all inputs/tools before execution, runs requests
sequentially, and records CPU, wall time, full original exports and rank/functional
diagnostics. There is no adaptive extension, retry, gate change, new truth or
automatic promotion. The fixed 0.005 CDF goal is recorded, not presumed met;
this rung is not an algorithmically independent reference check. `--self-test`
checks fixed budgets, method separation and role reservations.

The test-only wide driver accepts `--full-path-memo` only together with
`--mh-ancestor`; it is off by default. Its scan-local two-entry cache reuses
only the complete bit-identical input vector, all ordered raw IDs/labels and
root model within the same immutable fixture family. It never reuses a
changed Gaussian boundary, alters a proposal or caches numerical invalidity.
`test_relative_navigation_full_path_memo` checks identity, eviction and
transaction rules. Integrated audit mode independently restarts every hit
and miss; long original-model serial/parallel contracts compare the same
output and RNG with and without caching.

From the repository root, `python3
hexapod-server/tools/run_relative_navigation_full_path_memo.py
--build-dir /path/to/independently/validated/build
--baseline-dir /path/to/completed/frozen/experiment
--output-dir /new/mechanical/replay` freezes same-stream uncached/cached
comparisons after Release, ASan/UBSan and ThreadSanitizer admission. It compares
the full typed original payload, excluding timing/scheduling and the explicitly
new cache metadata only, and records CPU/wall cost. Non-MH baselines receive an
uncached compatibility replay; caching cannot activate implicitly. The hit/miss
counts are exact call counts. `executed_future_frames` is the full frame budget
of cache-miss calls, an **upper bound** if a call returns OutsideDomain early,
not an instruction-level work count. Oracle-restart overhead is excluded from
that counter. `--self-test` checks corruption rejection. Mechanical replays
are not additional independent accuracy/coverage trials or reference promotion.

`test_relative_navigation_conditional_normalizer` is a separate, test-only
finite-answer foundation for relative normalizers of six conditional models
(fusion plan §46). Its reverse-logistic equations use actual row-origin counts,
all six cross-density kernels and a fixed log-ratio gauge. Original model
priors are applied once, separately. Disconnected or numerically unresolved
support withholds the entire result; a small score alone cannot qualify it.
Tests cover unequal allocations, finite exact mixture means/both CDF limits,
scale/permutation controls and malformed/insufficient data. This helper has no
continuous-sampler, runtime, protocol or confidence/uncertainty connection.

The separate `test_relative_navigation_fixed_node_history_pg` checks an explicit
**conditional-model** adapter, not a joint-mixture replacement. It reuses the
original within-model path transition, retaining the old terminal model draw
only as a separately audited, unused auxiliary draw. It never rewinds the RNG
or uses that auxiliary model's Gaussian output as the conditioned state. All
six original cross-densities and conditional Gaussians are freshly evaluated
under their own providers, with root priors excluded from density kernels.
Any numerical invalidity withholds the whole transition. Its separate offline
driver now connects it to normalization and correlated uncertainty; there is
still no runtime or wire-protocol switch. Representation plumbing is not mixing
qualification.

From the repository root, `python3
hexapod-server/tools/run_relative_navigation_conditional_reference.py
--build-dir /path/to/independently/validated/build
--source-dir /path/to/original/frozen/short/contexts --output-dir /new/pilot`
runs the fixed six-conditional pilot (four chains per original model). A passing
same-binary pilot admits the existing 24+8 screen with `--pilot-dir`; only a fully
passing screen admits the two existing long contexts, one invocation each using
`--history-context /path/to/already/open/context --short-screen-dir /passing/screen`.
The runner freezes seeds, tools, inputs and budgets before draws, uses the
original gates and records failures without retries. `--self-test` checks strict
export schema/corruption controls without sampling. The C++
`relative_navigation_fixed_node_reference` tool supports `--validate-context`
and `--verify-export /path/to/export` alongside exactly one `--source` or
`--history`; those checks do not sample. Export verification rebuilds every
path/model density and own-model output with a full original-equation restart.

`test_relative_navigation_conditional_reference` checks joint reverse-logistic
normalization and functional batch-means covariance, including their same-sample
cross terms. All 15 means, full second moments, both CDF limits and original model
probabilities are combined using the original priors exactly once. Independent
chain ownership and complete chronological batches are required; numerical or
support failure withholds the whole summary. These asymptotic numerical-SE
estimates do not certify mixing, finite-sample coverage, reference precision or
the unchanged online 50 ms deadline. The driver always leaves qualification off.

The read-only `audit_relative_navigation_conditional_reference.py --input
/path/to/export --context /path/to/original/context --output /new/audit.json`
checks every original coordinate/label within each model's four chains and
independently reconstructs key joint influences. Its doubled-batch / IPS
diagnostics stay null when unavailable; different conditional models are never
pooled as one target for R-hat. The companion
`audit_relative_navigation_conditional_weight_coupling.py --input /path/to/export
--output /new/weight-audit.json` verifies the exact softmax covariance identity
and reports covariance projection onto normalizer directions. Projection is
not causal attribution or a new qualification gate. Both tools have `--self-test`.

`test_relative_navigation_gaussian_fault_cavity` is the next **test-only algebra
foundation**, not an original-model or runtime adapter. It exactly sums all
good/fault assignments of 1–4 selected packets from a supplied joint Gaussian
cavity, including evidence, conditional motion covariance and mixture CDFs.
Outside labels remain the caller's original revisable labels; root priors are
not applied here. Invalid cavities withhold the full result, without a ridge,
variance clamp or replacing the mixture by one Gaussian. A scalar conjugate
oracle checks dense conditioning independently. Original exposure-cavity
construction, full-restart equivalence and bounded variance/cost admission
are still required (fusion plan §47).

For MH sampling, the wide runner requires `--mh-ancestor` and
`--default-control-dir /path/to/passing/same-binary/default-control`. It freezes
separate method roots before draws. After the fixed pilot passes, a complete
32-request MH screen also requires `--pilot-dir`. Long cost runs require the
same-binary passing MH screen. Independent validation checks every MH proposal,
acceptance and full-future evaluation counter. New-method paths are expected to
differ; full-AS path retention is checked separately, never fabricated as an MH
pass. This opt-in is not admitted to production by plumbing or invariance tests.

`test_relative_navigation_innovation_bridge` tests the mathematical
proposal foundation. A four-frame/rank-two standard-Gaussian process bridge
refreshes internal orthogonal coefficients while conserving endpoint and time
moments. Analytic prior covariance and nonlinear detailed-balance controls
distinguish it from additive jitter or a posterior approximation. This helper
is now connected only to the test-local wide driver by `--innovation-bridge`
(default off). One uniformly selected sliding four-frame block is refreshed per
global scan, before exact terminal model Gibbs. All labels stay fixed during
the move. The complete original nonlinear likelihood corrects the proposal;
matching process moments does not make that likelihood invariant. Unsupported
cadences/ranks are rejected, initial innovations remain unchanged by the local
move, and the global scan continues to revise every original coordinate.
Numerical failures roll back the complete scan and RNG; domain rejection does
not redraw. Contracts compare full restart, the short dense oracle, current
model probabilities and output, plus unchanged disabled-option paths.

The runner's separately seeded bridge campaign requires `--innovation-bridge
--mh-ancestor`, the usual `--default-control-dir`, and
`--ancestor-control-dir /path/to/same-binary/MH-control`. It independently checks
the latter against the frozen previous MH paths. The fixed pilot must pass
before the 24+8 screen (`--pilot-dir`); long trials require the same-binary full
screen. Raw rows record block/coordinate mapping, original/new coefficients,
likelihoods, acceptance and jump sizes. The validator checks every row and
aggregate counter, with corrupt mapping/likelihood/jump controls. This is not
an online estimator, automatic fallback or production qualification.

`test_relative_navigation_innovation_bridge_sweep` checks the composition
foundation: deterministic non-overlapping four-frame tilings with a random
data-independent offset. Its schedule exposes every sliding original interval
without touching initial inputs. A separate 96-state finite target checks
sequential current-likelihood corrections followed by model Gibbs; deliberately
reusing the pre-sweep likelihood fails stationarity. These finite/schedule tests
do not by themselves qualify a sweep on the original fusion likelihood.

The subsequent test-local driver integration adds `--bridge-sweep`, requiring
`--innovation-bridge`. One independent uniform tiling offset chooses a complete
non-overlapping local sweep per global scan. Every accepted move updates the
current full likelihood before the next move; complete future factors are
replayed from a still-valid prefix. The default/single-move paths stay unchanged.
This adds explicit inner proposal work, not extra global particles or draws.
The experiment runner requires `--bridge-sweep --bridge-control-dir DIR` in
addition to the bridge/MH/default controls. `DIR` is a passing same-binary
single-bridge control independently checked against the frozen previous paths.
A new fixed pilot/full screen and fresh method roots precede long comparisons.
Raw rows export all local moves, offset, prefix and future frame work. This
opt-in is not a production mode or a long-mixing qualification.

`test_relative_navigation_independent_chain_executor` is the next unconnected
reference-throughput foundation. Four independent callbacks run concurrently,
but results are committed in chain order only after every job succeeds. It
retains original exceptions, waits for all launched jobs, and requires no-throw
result commits. Deterministic toy-path, concurrency and injected-failure tests
do not qualify parallel fusion; the actual driver must first isolate its mutable
diagnostic counters and prove serial/parallel original-path identity. There is
no production parallel-fusion mode implied by that foundation.

The test-local wide driver subsequently adds `--parallel-chains` (default off).
Each worker exclusively owns its chain/RNG/rows/audit; the six-model family is
immutable. Diagnostic check counts are thread-local. Results are aggregated in
the original chain/row order after every job succeeds, preserving original
numerical paths rather than adding a new inference method or random stream.
Original-model f512 serial/parallel contracts and a complete f4 experiment are
checked in the independent optimized/sanitizer builds.

From the repository root, use
`python3 hexapod-server/tools/run_relative_navigation_parallel_chain_replay.py
--build-dir DIR --baseline-dir FROZEN_SERIAL_RESULT --output-dir NEW_DIR
[--serial-control]` for mechanical replays. It preserves every original command,
root and budget; only the binary and scheduling flag change. Complete output
payloads must be exactly identical, excluding scheduling fields and elapsed
time only. `--serial-control` also compares a current-binary serial run.
Release/ASan/UBSan/ThreadSanitizer build admission is required. `--self-test`
detects changed input/label/root/output fields. These are repeated-stream
compatibility/timing checks, not additional scientific accuracy/coverage trials
or online 50 ms qualification.

For input compatibility only, run the wide driver with `--source FILE
--validate-context` or `--history FILE --validate-context` and no sampling
arguments. It regenerates and checks the stimulus and model dimensions without
drawing samples. The original short contexts use standard FNV-1a's basis and
string fingerprints; the established long RBPF contexts use an older numeric
fingerprint with basis `1469598103934665603`. Both conventions are checked
explicitly, and the standard-basis checksum is also exported. No old fixture is
rewritten. The experiment runner freezes and runs this preflight before every
sampling command; independent build validation includes both long profiles and
a deliberately corrupt checksum rejection.

`python3 hexapod-server/tools/run_relative_navigation_full_history_pg.py --help`
describes the fixed h1-f16 pilot runner. Supply the original frozen source,
a separately validated `--build-dir`, and a new `--output-dir`. The directory
must contain the source archive/manifest, successful Release/sanitizer build
record, prefix-audit results and `release/full-history-pg`. The runner freezes
the 32-particle/four-chain/256-warmup/1,024-draw command before execution, never
retries or searches seeds, and independently reconstructs all retained output
means, full covariance, node/label occupancies and both CDF limits. Its
`--self-test` includes deliberately corrupt reports. The original reference
scores stay frozen; passing this single pilot would not pass the whole campaign.
Adding `--ancestor-sampling` to the runner selects a separately declared PGAS
root and manifest, with the same fixed particle/draw budget. The fixed prefix
and full-future finite-law controls must pass first. The ordinary-PG baseline
remains reproducible; neither mode silently replaces the production estimator.

After a passing fixed PGAS pilot, the separate
`run_relative_navigation_full_history_pg_screen.py` runner requires
`--source-dir`, `--build-dir`, `--pilot-dir` and a new `--output-dir`.
It freezes the existing 24 accuracy requests plus eight computational
diagnostics, all input hashes and per-request roots before launching up to four
offline processes. It requires the same validated binary as the pilot and
reconstructs every retained result. `--self-test` checks the declared denominator
and stream separation without sampling. Every failed/invalid request remains
in the report, with no retries. The 32 computations reuse four open histories;
they are not independent coverage trials or realtime performance measurements.

`--coupled-resampling` is a later, separate test-only trial. It requires
`--persistent-session` and must not be combined with `--coupled-model-streams`
or `--indexed-random-substreams`. Models keep independent process and label
seeds. One replica shares stratified resampling uniforms, addressed by session
stream, replica, logical event and particle, so a skipped resample does not
shift another model's process draws. The history runner accepts the same flag
only after a frozen 24+8 screen passes the unchanged mean/CDF gates. That
screen passed **24/24 + 8/8** (worst mean **0.0981 SD**, worst CDF **0.0423**).
The matching one-label long-history repeats improved worst CDF SD from
**0.260/0.307** to **0.223/0.285**. The method stays test-only and promising:
f512 model weights and single-ancestor collapse are not resolved. Default
streams and production remain unchanged.

`--path-rejuvenation` is a separate test-only prior-proposal Metropolis–Hastings
move, one per two-packet window. It requires `--persistent-session` and must
not be combined with the coupling flags. The frozen one-label screen is
**22/24**: both `h1-drift-f16` repeats miss the 0.05 CDF gate (0.0637 and
0.0651). That recipe is rejected before any long-history comparison.

## Practical local fusion repair tests (software only)

The [practical delivery plan](../docs/PRACTICAL_FUSION_DELIVERY_PLAN.md) separates
bounded robot estimation from the exact-history research above. The current
`practical_local_bounded_v2_replay` candidate stays under `tests/support/` and is
not selected by `RobotRuntime`.

From the repository root, after configuring the server tests:

```sh
cmake --build hexapod-server/build-tests -j2 --target test_practical_local_estimator test_practical_local_replay
ctest --test-dir hexapod-server/build-tests -R '^practical_local_(estimator|replay)$' --output-on-failure
```

`practical_local_replay` checks acquisition-time Gaussian replay against an
independent dense oracle over 120 delivery orders, checkpoint retirement,
three-sample fault recovery, worker evidence age and explicit synthetic range
noise/persistent-offset assumptions. It is not a hardware accuracy test.

`practical_local_estimator` reuses exposed development/old held-out inputs as
regression data. A zero process exit means its test contracts passed, not that
the candidate is admitted. JSON separately reports `test_contracts_passed`,
`all_reported_scenario_gates_passed`, `software_admission_passed` and
`control_authority`. Admission and control remain false; the known mismatched
5 mm-noise case can fail even when the regression test passes. The old v1
results are preserved, not replaced by this version's regression scores.

The scalar height model now accepts explicit native range-noise and one
stream-persistent calibration-offset standard deviation. The persistent term
is propagated through the filter's response, not averaged as independent noise.
Velocity uncertainty still conditions on supplied height/gyro; this is not yet
joint height/attitude/flow qualification. No production setting is added here.

### Joint conservative comparator and observe-only telemetry

The later joint comparator propagates range, attitude, gyro, exposure history,
scale and mount uncertainty together, and uses covariance intersection rather
than assuming repeated observations are independent. It remains test-local.
From the repository root:

```sh
cmake --build hexapod-server/build-tests -j2 --target test_practical_joint_geometry test_practical_joint_motion test_practical_joint_worker test_practical_joint_boundaries test_practical_joint_joiner test_practical_joint_noise_challenge
ctest --test-dir hexapod-server/build-tests -R '^practical_joint_(geometry|motion|worker|boundaries|joiner|noise_challenge|holdout_runner)$' --output-on-failure
```

The boundary test records known failing source profiles as negative controls;
a green CTest is not estimator admission. Continuous freshness uses the oldest
supporting input, not the latest receipt. The nominal software worker profile
allows at most 20 ms exposure at 50 Hz, with 5 ms delivery and a combined 5 ms
queue-plus-computation bound. Cached covariance conservatively includes modelled
process growth over the remaining freshness window; no inference runs in the
telemetry callback.
Physical native exposure timing is not qualified by those declared bounds.

The default-empty `TelemetryConfig.practical_local_observer` API accepts only
a cached, nonblocking snapshot source. It performs no inference or I/O on the
publisher path. Optional joint telemetry reports clearance/world-XY frames and
full covariance; active/control/uncertainty-qualified flags remain false. No
ordinary server launch creates this producer or uses it for control.

`bench_practical_joint_server --run-server-host-profile` is an explicit 20-second
software-only worker/control-loop/loopback-UDP benchmark, using an in-memory
bridge. It does not contact hardware. Build that target separately if needed.

`tools/run_practical_joint_holdout.py` requires `--manifest`, `--binary` and
`--output-dir`, verifies frozen hashes, and claims each manifest once. It is
not an automatic CTest. The v2 held-out set has already been scored; do not
rescore it as fresh admission evidence. See practical plan §§8.5–8.6 for the
packet-versus-continuous availability limitation and current v3 status.

The joiner is a bounded synthetic-context/native-flow-packet adapter, not a
live physical sensor adapter. Unknown exposure timing, stale support,
inconsistent IDs or calibration revisions are rejected. It does not infer host
time from the MTF device clock. The noise challenge reports the twice-variance
range cases separately from a deliberately failing persistent-flow-bias case.
A green test does not qualify that bias or grant control authority.

### Native timing and multi-rate height development

The actual sonar driver has a 100 ms minimum period. The new test-local
multi-rate height comparator therefore keeps range-correction age separate
from fast acceleration/prediction freshness; it does not alter the old joint
comparator's age policy. See practical campaign §§8.9–8.10 for the explicit
prospective contract revision and assumptions.

```sh
cmake --build hexapod-server/build-tests -j2 --target test_practical_native_context test_practical_vertical_acceleration test_practical_multirate_height test_practical_multirate_height_development test_practical_multirate_worker
ctest --test-dir hexapod-server/build-tests -R '^(practical_native_context|practical_vertical_acceleration|native_timing_sidecar|practical_multirate_(height|height_development|worker))$' --output-on-failure
python3 hexapod-server/tools/validate_native_timing_sidecar.py timing.json --capture original.jsonl
```

These commands run software fixtures or read explicitly named files only.
They do not contact the Pi or robot. The timing validator never creates or
qualifies acquisition timestamps, and does not modify the capture. No runtime
flag selects these test-local comparators. Native timing/calibration, active
estimator selection and physical validation remain deferred/unqualified.

`bench_practical_multirate_server --run-server-host-profile` (build the named
target first) is a separate explicit 10-second software-only profile. It runs
the observation worker beside actual server loops with an in-memory bridge,
not the Pi/Servo2040 or a Pinocchio physics process. The cached prediction
reader evaluates a fixed 5x5 model on a copy and does not implement the current
telemetry sink callback. Its slow range timestamp remains separate from the
fast prediction timestamp. The prototype assumes a locally fixed ground plane;
passing this screen is not full fusion admission or physical qualification.

The vertical-acceleration geometry control removes gravity and rotational
lever-arm effects with shared local input covariance. Angular acceleration
must be explicitly supplied; it is not guessed from receipt timestamps. Its
instantaneous uncertainty is not automatically an independent sample-noise
model for the height filter. No physical calibration or active source is added.

### Predicted height to local-heading optical flow (software only)

The test-local body-flow candidate uses causal retained height/vertical-speed
states and their cross covariance. Its velocity is an exposure fit in a level
frame aligned with body heading at the exposure midpoint, not world-XY or
instantaneous body velocity. It needs relative exposure heading only. Unknown
height/context and cross-segment correlations use explicit conservative bounds;
the original uncertainty/age limits still determine availability.

From the repository root, after configuring the server test build:

```sh
cmake --build hexapod-server/build-tests -j2 --target test_practical_body_flow test_practical_body_flow_development test_practical_body_flow_worker test_practical_body_flow_telemetry test_practical_tail_region test_practical_exposure_distribution bench_practical_body_flow_server
ctest --test-dir hexapod-server/build-tests -R '^practical_body_flow' --output-on-failure
hexapod-server/build-tests/bench_practical_body_flow_server --run-server-host-profile
```

The final command explicitly runs a 10-second host profile beside actual server
loops with an in-memory bridge, not hardware or a Pinocchio process. Cached
observations retain their original frame/time; newer IMU ticks cannot renew old
flow evidence. They are not predicted current velocity. Native timing and
temporal-noise qualification, full software admission and normal-runtime
producer selection remain separate work. No
authority or production defaults change, and no live sensor work runs here.

The optional telemetry API now has a **distinct**
`local_heading_exposure_bound` variant. Its body-heading velocity, original
exposure reference and separate fast/range ages are never emitted as world-XY
CI data. The actual UDP publisher/parser round trip is a software test; the
visualiser labels it as an unqualified exposure observation and expires the
display locally. Unknown network transit is not inferred from unrelated host
clocks. The cached adapter remains test-local/default absent.

`score_practical_body_flow_holdout` is a separately built one-shot scorer, not
a CTest. Its `--score-frozen` path belongs behind the exclusive manifest runner;
the 2026-10-22 manifest has **already been consumed once**. Do not rerun it as
fresh evidence. Accuracy, marginal coverage and continuous observation
availability passed, but the heavy-tail **joint** coverage lower bound was
0.8884 versus 0.90, so overall admission failed. The independent
`practical_tail_region` control demonstrates why exact covariance alone does
not give a Gaussian 95% joint region for non-Gaussian noise; it does not prove
the cause of that held-out miss or change its score.

`practical_exposure_distribution` is new **development-only** diagnosis of a
single actual flow projection, with matched full covariance under Gaussian
versus mixture inputs. It compares linearised and nonlinear region content
without changing the estimator or rerunning held-out histories. The mixture
undercoverage is already present in its linearised control; this is not a
new admission, a production tail model or physical sensor qualification.

### Tail-aware local uncertainty (offline software workbench)

The complete single-exposure reference retains all 15 independent factors and
32,768 positive conditional-Gaussian components. It is not a compressed
three-factor Gaussian and does not enumerate a filter-history branch tree.
Immutable concurrent scoring, correlated-input algebra, singular/overflow
refusal and finite-sample calibration ranks are checked independently.

An independent-run experiment uses this complete reference as a **fixed scoring
shape**, not as a claim about the temporal worker's exact likelihood. Each
independent simulated run preserves its internal correlations. A separate
calibration split selects a density-level region in covariance-whitened error
coordinates. This is a new representation, not a widening/regrade of the failed
Gaussian interval. Point estimates, covariance and hard age/std limits stay
unchanged. Coverage is marginal over the declared run/query distribution,
not simultaneous whole-path, conditional or native-noise qualification.

From the repository root:

```sh
cmake --build hexapod-server/build-tests -j2 --target test_practical_tail_density test_practical_tail_concurrency test_practical_tail_episode bench_practical_tail_density bench_practical_tail_episode
ctest --test-dir hexapod-server/build-tests -R '^practical_tail_' --output-on-failure
hexapod-server/build-tests/bench_practical_tail_episode --self-test
cmake --build hexapod-server/build-tests -j2 --target test_practical_calibration_power test_practical_calibrated_outputs test_practical_calibrated_output_adapter
ctest --test-dir hexapod-server/build-tests -R '^practical_calibrat' --output-on-failure
```

Routine tests include mechanical chronological replay, not statistical
qualification. The explicit `--run-development-reference`,
`--run-episode-development` and `--run-time-marginal-development` flags belong
to the two bench executables. Their 2026-10-22 manifests/seeds have already
been used; repeating them is a mechanical diagnostic, never new independent
evidence. Run timing work separately from builds/sanitizers. The distinct
`--score-frozen` path is reserved for the exclusive one-shot manifest runner;
do not launch or retry a consumed frozen comparison directly.

The detailed method, caveats, results, immutable artifacts and next admission
steps are in `../docs/PRACTICAL_FUSION_DELIVERY_PLAN.md`, sections 8.19 onward.
No live inputs, normal-runtime producer, source selection, drive authority or
physical test are enabled by this workbench. In particular, a native adapter
cannot choose a favourable synthetic noise-profile threshold using unknown
truth, or transfer calibration to a changed epoch/model silently.

Both 2026-10-22 frozen comparisons have been consumed once and remain failed;
the newer one misses Laplace velocity/joint coverage despite passing accuracy
and availability. `practical_calibration_power` is an analytic, zero-new-trial
diagnostic, not a reason to retry a failed set. `practical_calibrated_outputs`
tests the next separate height/planar/joint region foundation. Its additional
`practical_calibrated_output_adapter` mechanically binds actual chronological
worker outputs, rejects stale/deadline/profile/epoch/frame/covariance mismatches
and keeps cached reads scoring-free. That method has not been statistically
scored or integrated into normal runtime.

### Compact all-output calibration and powered software comparison

The next explicit test-only candidate is `JointScore::BlockMaximum`: separate
height/planar regions and a joint cylinder calibrated on the maximum of the
two standardized block errors. It preserves full covariance, the actual
worker and all source-error draws. A fixed maximum over all three prepared
calibration groups is used for every profile—there is no truth/noise-profile
selection at runtime. This is not a claim of independence between height and
velocity, or an exact filter-history density. Density mode remains an offline
reference, not a hidden fallback.

All six coordinate-projection half-widths are checked against caps derived
from the former maximum Gaussian regions at the unchanged 20 mm / 60 mm/s
per-axis standard-deviation limits. Oversize regions become unavailable;
none are clipped or counted as covered. The prepared quantiles retain their
model/profile/epoch identity and source archive. They are calibration data,
not fabricated sample records or a certificate granting native authority.

From the repository root:

```sh
cmake --build hexapod-server/build-tests -j2 --target test_practical_block_regions bench_practical_block_outputs bench_practical_block_server test_practical_block_bias_limit
ctest --test-dir hexapod-server/build-tests -R '^practical_block_' --output-on-failure
hexapod-server/build-tests/bench_practical_block_server --run-server-host-profile
hexapod-server/build-tests/bench_practical_block_server --run-contended-profile
```

The last command runs actual server loops with an in-memory hardware bridge
and asynchronous observation worker, not hardware or Pinocchio. Run it apart
from builds/sanitizers for useful timing. `--run-development` is a separate
statistical workbench action: its 2026-10-22 seeds have already been used and
are not new evidence on repetition. `--self-test` only checks mechanical
prefix/full replay. `--score-frozen` belongs exclusively behind
`tools/run_practical_block_holdout.py`; never launch/retry a consumed comparison
directly. The runner's immutable manifest sets 1,000 independent runs/profile,
prepared 2,048-run/group quantiles, fixed-alpha 0.05 and a 360-second **offline
job** timeout. The 50 ms worker deadline is unchanged. It independently checks
gates, counts, calibration values, model IDs, source hashes, widths and strata.

The persistent-flow-bias negative test deliberately confirms a limitation:
a plausible unmodelled bias can shift the observation while leaving it
available. This is not counted as successful fault detection. Software-model
coverage cannot qualify arbitrary native bias, timing, mounting or ground
geometry, and cannot enable control or physical testing. See practical plan
sections 8.24 onward for the prospective scope and preserved outcomes.

The block-v1 independent comparison is now **consumed once and passing**: all
nine output/profile screens pass across 3,000 fresh runs, minimum coverage
lower bound 0.9341, with 100% point/region availability and no width rejection.
The prepared calibration used 2,048 independent runs per group; the same
three-group envelope applies everywhere. Both earlier candidates' failures
remain unchanged. This qualifies the declared **synthetic contract**, not
native sensors, arbitrary bias, unbounded sessions or robot-driving authority.

`tools/verify_practical_block_qualification.py` checks frozen source/binary,
raw counts/gates, clean/contended profiles and complete JUnit evidence **without
invoking scoring**. The recorded result is
`../docs/testing-baselines/hardware/practical-block-scoped-qualification-2026-10-22.json`.
Its positive scoped metric/lifecycle fields are distinct from
`software_admission_passed=false`, `uncertainty_qualified=false` and
`control_authority=false`. No normal-runtime producer is selected. The checker
writes a new evidence file exclusively; do not overwrite a previous result or
use its report as a motion-authority credential.

To inspect the existing local evidence again, from the repository root (this
does **not** rerun the statistical comparison):

```sh
python3 hexapod-server/tools/verify_practical_block_qualification.py \
  --manifest docs/testing-baselines/hardware/practical-block-heldout-freeze-2026-10-22.json \
  --binary hexapod-server/build-tests/bench_practical_block_outputs \
  --results-dir docs/testing-baselines/hardware/practical-block-heldout-2026-10-22 \
  --clean-profile /var/tmp/practical-block-cost-final-20261022.log \
  --contended-profile /var/tmp/practical-block-cost-contended-20261022.log \
  --server-junit /var/tmp/practical-block-final-server-20261022.xml \
  --runtime-junit /var/tmp/practical-block-final-runtime-20261022.xml \
  --visualiser-junit /var/tmp/practical-block-final-visualiser-20261022.xml \
  --output /var/tmp/practical-block-qualification-recheck.json
```

Choose a new output filename on subsequent checks. Raw logs/JUnit and original
binary/sources are also retained in the delivery archives described in the
campaign; `/var/tmp` alone is not the permanent evidence store. Changing the
frozen model, prepared data or binary intentionally fails verification rather
than silently transferring an older qualification to new code.

#### Bounded block-region source integration

The production `telemetry::BoundedPracticalObservationSource` is an explicit,
default-off cache boundary, **not** a selected estimator or live sensor producer.
Its settings must declare the synthetic contract and one fixed episode start.
Unknown/native provenance is refused; there is no config/CLI switch that turns
native samples into qualified synthetic data. Instances cannot auto-restart.
The region metadata retains the exact model, 2048-sample / rank-1947 three-group
calibration, original exposure frame, widths, deadlines and six-second scope.
No confidence/control qualification flag is granted.

`tests/support/practical_block_telemetry.hpp` wires the preserved processor to
the production cache for tests/replay only. It is **not** imported by the normal
server app. The visualiser displays explicit synthetic-only region scope and
marginal/joint half-widths, rejects malformed metadata and expires the display
at the end of the episode. Reads cannot freshen an old flow exposure.

From `hexapod-server/`, these are software-only integration/workload checks:

```sh
cmake --build --preset tests -j 4 --target test_practical_block_source bench_practical_block_source
ctest --preset tests -R '^practical_block_source$' --output-on-failure
./build-tests/bench_practical_block_source --software-profile
./build-tests/bench_practical_block_source --contended-software-profile
```

The profiles use an in-memory bridge, actual server loops and local UDP/parser;
they never connect to hardware, Pi, the physics simulator or a relay/servo
endpoint. They are lifecycle/cost checks, **not** new statistical trials or
proof of native/continuous-session qualification. See campaign §8.27 for the
results and remaining production-library/native-admission work.

The subsequent versioned production library is now available as CMake target
`hexapod_practical_observation_v1`, public header
`observation/practical_v1/source.hpp`. It builds outside the test block and has
no fixture, truth-generation or calibration-fitting dependency. The factory
`makeSyntheticBlockObservationSession(settings, model)` returns an optional
observation source compatible with the existing telemetry dependency injection.
Default-off or native/unknown provenance creates **no worker/thread**. Explicit
synthetic activation owns one bounded worker; the owner supplies chronological
inputs with original host times and calls `stop()` / `join()` during shutdown.
There is no native sensor adapter, auto-restart or normal-app selection.

From `hexapod-server/`:

```sh
cmake --build --preset tests -j 4 --target test_practical_v1_equivalence bench_practical_v1_source
ctest --preset tests -R '^practical_v1_(equivalence|source_fidelity)$' --output-on-failure
./build-tests/bench_practical_v1_source --software-profile
./build-tests/bench_practical_v1_source --contended-software-profile
```

The new profiles exercise the production owned-worker factory. Their reported
flow-delay p99 is over distinct published post-warmup flow results, not all
inputs; all-event maximum processing time is reported separately. Exact
source/trajectory equivalence does not qualify native noise or continuous
operation. See campaign §8.28 and its separate evidence record.

#### Native evidence audit and continuous software observation

Native readiness is separate from estimator qualification. The typed
`observation/native_evidence.hpp` checklist distinguishes unknown, declared,
supported and contradicted evidence, binds source/channel/clock identities and
checks bounded acquisition metadata without turning receipt into acquisition.
It does not implement native projection or grant control, even if a checklist
is marked supported.

From the repository root, audit only the selected existing local recordings:

```sh
python3 hexapod-server/tools/audit_practical_native_captures.py \
  docs/testing-baselines/hardware/practical-native-capture-inventory-2026-10-22.json
```

No Pi, serial port or live sensor is opened. Optional `--output NEW.json` is
exclusive; never overwrite original recordings/evidence. Hash, schema, wire,
sequence and sonar pulse arithmetic are checked, not mounting/noise/timing
qualification. Per-channel receipt cadence is descriptive; aggregate IMU
packet rate is not the inertial update rate.

The separate `UnqualifiedContinuousObservationSession` factory in
`observation/practical_v1/continuous_source.hpp` is default-off and synthetic
software-only. Native/unknown creates no worker. It carries no calibrated
block regions, never follows automatically from an expired bounded session,
and never supplies the active control estimate. Its diagnostics count every
processor call and deadline miss, with queue/compute/combined maxima.

From `hexapod-server/`:

```sh
cmake --build --preset tests -j 4 --target test_practical_native_evidence test_practical_continuous_source bench_practical_continuous bench_practical_continuous_server
ctest --preset tests -R '^practical_(native_(evidence|audit|rate_characterization|phase_characterization)|continuous_.*)$' --output-on-failure
./build-tests/bench_practical_continuous --long-run
./build-tests/bench_practical_continuous --cadence-screen
./build-tests/bench_practical_continuous --phase-screen
./build-tests/bench_practical_continuous_server --software-profile
./build-tests/bench_practical_continuous_server --contended-software-profile
```

The ten-minute profiles are deterministic functional tests, not continuous
confidence qualification. Rate/phase characterization deliberately retains
failed admission cases: 25 Hz gives about 75% availability; phase-shifted 50 Hz
about 65%, against the unchanged 99% target. The passing characterization CTest
does **not** mean those native cadences qualify. No physical rate is changed.
See practical campaign §§8.29–8.31 for the independent evidence scopes and
P6-S software-delivery versus native/continuous-uncertainty admission split.

`tools/verify_practical_software_delivery.py` produces a separate scoped P6-S
record, not a driving/admission certificate. It checks existing frozen results
without rerunning statistical scoring and **requires** the unsupported native
rate/phase cases to remain visible. Example from the repository root, using
the local recorded evidence (choose a new output filename on every check):

```sh
python3 hexapod-server/tools/verify_practical_software_delivery.py \
  --long-run /var/tmp/practical-continuous-final-20261022.jsonl \
  --cadence-screen /var/tmp/practical-native-rate-final-20261022.jsonl \
  --phase-screen /var/tmp/practical-native-phase-final-20261022.jsonl \
  --clean-profile /var/tmp/practical-continuous-server-final-cost-20261022.jsonl \
  --contended-profile /var/tmp/practical-continuous-server-final-contended-20261022.jsonl \
  --server-junit /var/tmp/practical-delivery-final-server-20261022.xml \
  --runtime-junit /var/tmp/practical-native-delivery-runtime-20261022.xml \
  --visualiser-junit /var/tmp/practical-native-delivery-visualiser-20261022.xml \
  --output /var/tmp/practical-software-delivery-recheck.json
```

The accepted bounded-software and continuous-point fields are distinct from
`software_admission_passed=false`, native/cadence admission, continuous
uncertainty and control qualification. `/var/tmp` is not the permanent store;
the campaign records the source/binary/raw-evidence archive. These commands
never start a service, set sensor rates or connect to the physical robot.

#### Native 100 Hz replay and interval preparation

The native IMU's current HXI2 transport is a **latest-value cache**, not a
lossless stream of every raw sample. A 100 Hz wire rate does not imply 100 Hz
delivery to the estimator or the lower-rate UDP display. The new local test
covers the complete PTY → actual `hexapod-yahboom` → encrypted TLS → actual
sim-mode server → UDP path, including a 300 ms encrypted-link pause, six-frame
bursts, missing/corrupt frames, independent raw-channel expiry, CPU load and
source shutdown. The proxy buffers are bounded to 64 KiB per direction; no
device, network sensor, relay or servo endpoint is used. It verifies zero
serial writes and no estimator/qualification promotion.

Build/run from repo root in Linux/WSL:

```bash
cmake -S hexapod-pi-bridge -B hexapod-pi-bridge/build-tests
cmake --build hexapod-pi-bridge/build-tests --target hexapod-yahboom -j2
cmake --preset tests -S hexapod-server
cmake --build hexapod-server/build-tests --target hexapod-server test_practical_native_intervals -j2
ctest --test-dir hexapod-server/build-tests \
  -R '^(body_imu_100hz_pipeline|practical_native_intervals)$' --output-on-failure
```

The pipeline CTest is registered when the native producer exists at configure
time. To retain a separate replay's raw input and report, choose a **new** local
evidence directory:

```bash
python3 hexapod-server/tests/test_body_imu_100hz_pipeline.py \
  "$PWD/hexapod-pi-bridge/build-tests/hexapod-yahboom" \
  "$PWD/hexapod-server/build-tests/hexapod-server" \
  "$PWD/hexapod-server/config.sim.txt" \
  docs/testing-baselines/hardware/imu-receipt-profile-software-100hz-v1.json \
  --evidence-dir /var/tmp/NEW-native-pipeline
```

Named fault phases remain visible. The report distinguishes wire cadence,
cached telemetry sequence skips, and per-phase receipt-age results. A channel
can be observation-fresh under the existing 200 ms IMU limit but too old for
the **unchanged 50 ms** fast fusion contract. Such records are counted, not
relabeled fresh enough for fusion. The test's software-fault-handling pass
does not qualify native cadence, guarantee deadlines/lossless delivery or
prove control readiness.

`include/observation/native_interval_inputs.hpp` now prepares **temporal input
envelopes**, not point estimates or a `RobotRuntime` estimator. It binds
read-only sonar/IMU/flow views to the exact source/channel IDs and original
interval metadata. SI force/gyro stay sensor-local, quaternion stays in its
vendor reference, beam range is not chassis Z, and flow remains raw units.
It does not manufacture acquisition timestamps from receipt age or map
uncertain timing to a midpoint/synthetic-exact packet.

Given explicitly supported metadata and reviewed whole-span derivative/base-
error bounds, the preparer retains every possible exposure start/end and
computes outward-rounded timing-error enclosures (range, force/gyro norm and
rotation angle). Missing evidence, stale exposure start, invalid values,
overflow, source mismatch and synthetic/native relabeling are rejected.
Motion bounds are bound to the profile revision, source epoch, clock and
stream identities; an old stationary/replaced-source bound cannot be reused
merely because its numerical limits look convenient.
Transport-fresh 50–200 ms IMU observations cannot bypass the 50 ms native-input
guard. These enclosures are **not Gaussian covariance, statistical coverage,
chassis estimates or calibration certificates**. Normal launch selects no new
producer. The subsequent conditional native history/geometry session described
below is separate; native estimator admission and continuous uncertainty
qualification remain open. The frozen block-v1 kernel/held-out artifacts were
not changed or rescored.

See practical campaign §§8.34–8.35 and the
[receipt-profile/calibration preparation](../hexapod-pi-bridge/README.md#receipt-rate-profiles-diagnostic-only).

#### Conditional native history and geometry (software only)

The explicit `practical_native::async::NativeViewSession` API links existing
read-only sonar/raw-IMU/quaternion/flow views to bounded native history and an
observation-only worker. It is **not selected by the app**, changes no protocol,
and has no estimator/control/actuator callback. It never constructs a frozen
synthetic-exact input or turns receipt time into acquisition time.

The 32-sample-per-role history retains uncertain acquisition intervals. Sample
sequence order needs a possible nondecreasing time assignment, not monotone
interval endpoints; overlapping/nested intervals stay uncertain. Duplicates do
not renew age, and sequence gaps/evictions remain visible. Reprojections retain
flow/support IDs and distinguish a result revision from new sensor evidence.

Geometry outputs **conditional deterministic enclosures** for height above a
local horizontal plane and exposure-mean horizontal velocity in the explicitly
registered local gravity-aligned reference. They are not instantaneous/global
pose, Gaussian covariance, 95% regions or qualified control estimates. Frame
rotations, range bias, camera rotation/offset and changing-motion terms are
explicit. Physical sonar first-return geometry, raw flow angular-integral units,
mounts, error/motion models and a whole-exposure vertical-speed bound must be
reviewed; unknown is not silently zero/identity. Specific force is retained,
not yet integrated into a native vertical state estimator. All physical
prerequisites/admission and normal-runtime selection remain open.

Known source/provenance/current-identity faults fence a session immediately,
without waiting for worker processing. Epoch replacement requires a new
session. The generic worker retains one overflow input and fences unretainable
loss; no input is silently dropped to keep a favourable observation. Original
50 ms fast and 150 ms slow ages include queue/compute time and expire snapshots.

Build/run from the repository root in Linux/WSL (no hardware used):

```bash
(cd hexapod-server && cmake --preset tests)
cmake --build hexapod-server/build-tests --target \
  test_practical_native_history test_practical_native_history_views \
  test_practical_native_geometry test_practical_native_worker -j2
ctest --test-dir hexapod-server/build-tests \
  -R '^practical_native_(history|history_views|geometry|worker)$' --output-on-failure
```

The worker suite includes 600 seconds of deterministic **event time**, not a
physical/wall-clock soak. Its real cycle timings are separate from the injected
clock. Geometry's 400 changing-motion and 600 shared-perturbation properties
test declared models, not native calibration or statistical confidence. See
[campaign §§8.36–8.37](../docs/PRACTICAL_FUSION_DELIVERY_PLAN.md#836-native-history--geometry-software-contract--2026-10-22).

#### Conditional native vertical-state observer (software only)

The subsequent native path now separates interval-timed height, gravity/mount-
aware acceleration, current vertical state and exposure-mean planar velocity:

* `native_output_contract.hpp` / `native_physical_observations.hpp`: independent
  prerequisites, range-time height, gravity/bias/IMU-offset acceleration bounds.
* `native_vertical_set.hpp` / `native_vertical_provider.hpp`: a joint set-valued
  height/speed observer with explicit initial bounds, 200 ms lag, 10 ms maximum
  prediction segments, 64 replay boundaries and 32 retained proofs per type.
  The current outer representation has twelve fixed directions; the additional
  200 ms coupling reduces wrapping without shrinking physical error bounds.
* `native_estimator_pipeline.hpp` / `native_estimator_session.hpp`: canonical
  retained-context replay, actual whole-exposure height/vertical-speed bounds for flow, and
  the existing bounded asynchronous worker. Height need not disappear with flow
  or raw-IMU models, but a historical height is never labelled current state.

These explicit C++ APIs are **not selected by the app**. They add no config,
protocol field or active-estimator/control callback. Current fast/range evidence
ages remain 50/150 ms, separately checked from the 50 ms computation/evaluation
cache deadline. Unknown initial speed is not zero; missing acceleration, stale
evidence, contradictory constraints, lost source identity and excessive work
are unavailable. Source replacement/fault needs explicit session replacement.

Outputs are conditional deterministic enclosures, not a posterior mean,
Gaussian covariance or 95% region. Real acquisition, error, gravity/mount,
range-beam/ground and flow-unit models remain unqualified. Source-owned retained
records may support retrospective proofs, but may not be freshened as new
observations. New raw physical records still require current admission checks.

Run the software-only suites from the repository root in Linux/WSL:

```bash
(cd hexapod-server && cmake --preset tests)
cmake --build hexapod-server/build-tests --target \
  test_practical_native_physical test_practical_native_vertical \
  test_practical_native_pipeline test_practical_native_development -j2
ctest --test-dir hexapod-server/build-tests \
  -R '^practical_native_(physical|vertical|pipeline|development|readiness_preflight)$' \
  --output-on-failure
# Separate 600-second event-time replay; not a physical/wall-clock soak:
ctest --test-dir hexapod-server/build-tests \
  -R '^practical_native_pipeline_long$' --output-on-failure
```

To retain and audit a **new** seven-profile development artifact:

```bash
(set -C; hexapod-server/build-tests/test_practical_native_development \
  > /var/tmp/NEW-native-development.jsonl)
python3 hexapod-server/tools/audit_native_vertical_readiness.py \
  /var/tmp/NEW-native-development.jsonl --report /var/tmp/NEW-native-preflight.json
```

The analyzer rejects incomplete/duplicate/malformed scenarios, unsafe file inputs
and report overwrites. Exit zero means a valid development analysis, **not**
admission. It compares conservative error-bound screens without converting them
to point-estimate RMSE or statistical coverage. Its independent qualification
trial count and all admission/authority flags stay zero/false even if every
development screen passes. The unmodelled-flow-bias failure remains visible.
See [campaign §§8.38–8.39](../docs/PRACTICAL_FUSION_DELIVERY_PLAN.md#838-next-native-estimation-batches-prospective-implementation-contract).

#### Independent continuous development harness

The independent C++ forward model has no estimator/development-fixture geometry
dependency. Its adapter uses declared synthetic profiles, including a 3 µrad
flow-integration error budget checked against an analytic Lipschitz bound.
It is not a physical sensor calibration. Packet acquisition intervals and
staggered delivery times remain distinct. Fixed 10 ms analysis intervals and a
revisable current tail prevent per-packet integration gaps/proof exhaustion.

From the repository root in Linux/WSL:

```bash
(cd hexapod-server && cmake --preset tests)
cmake --build hexapod-server/build-tests --target \
  test_native_qualification_forward test_native_qualification_arrivals \
  bench_native_continuous_qualification -j2
ctest --test-dir hexapod-server/build-tests \
  -R '^native_(qualification_forward|qualification_arrivals|continuous_scorer)$' \
  --output-on-failure
python3 hexapod-server/tools/run_native_continuous_development.py \
  --binary hexapod-server/build-tests/bench_native_continuous_qualification \
  --output-dir /var/tmp/NEW-native-independent-development \
  --seed 101 --seed 202 --seed 303 --cycles 600
```

The output directory must not exist. The runner preserves raw query records,
stderr, per-trial scores, candidate/source hashes and a campaign summary; it
checks for source changes and never overwrites prior evidence. Exit zero means
all requested **development** screens passed. A failed screen/harness produces
a nonzero exit and retained results. All qualification/authority flags remain
false. The C++ executable intentionally accepts only `--development`; there is
no sealed qualification launcher yet. CTest/scorer method names containing
`qualification` do not constitute qualification trials.

The scorer compares whole range-time height, current vertical state and actual
flow-exposure mean in the reviewed local gravity-aligned frame, not a midpoint
point-estimator or Gaussian covariance. The current randomized family uses a
fixed-axis sinusoidal attitude, fixed known lever arms and 0–2 ms staggered
delivery jitter. The expanded family and once-only frozen launcher below add
broader mount/rotation/delivery/fault coverage; historical partial runs do not
qualify the observer.
See [qualification protocol](../docs/PRACTICAL_NATIVE_CONTINUOUS_QUALIFICATION.md).

#### Expanded traced development and frozen software evaluation

Profile 8 adds compound rotations, persistent mount/reference/gravity errors and
0–8 ms delivery jitter. It uses the same existing freshness/accuracy budgets.
`--expanded` enables trace-v2: original payloads and source/acquisition identities
are retained and checked against each output. Profile 7/schema-v1 remain
available for historical regression; neither is a physical calibration.

From the repository root in Linux/WSL:

```bash
cmake --build hexapod-server/build-tests --target \
  bench_native_continuous_qualification bench_native_worker_delivery \
  bench_native_qualification_boundaries \
  test_native_qualification_forward test_native_qualification_arrivals -j2
python3 hexapod-server/tools/run_native_continuous_development.py \
  --binary hexapod-server/build-tests/bench_native_continuous_qualification \
  --output-dir /var/tmp/NEW-native-expanded-development --expanded \
  --seed 101 --seed 202 --seed 1801 --cycles 600
python3 hexapod-server/tools/run_native_continuous_qualification.py worker-screen \
  --worker-binary hexapod-server/build-tests/bench_native_worker_delivery \
  --output-dir /var/tmp/NEW-native-worker-screen
```

Both output directories must be new. Worker counters include all completed
queue-plus-compute operations and deadline misses, including unpublished/stale
results; latency is not scored only on successful snapshots. Cache optimization
has a full-replay oracle and does not extend 50/150 ms evidence ages.

The expanded candidate admits every source packet immediately but evaluates on
analysis ticks and flow arrivals, rather than repeating replay for every raw
or quaternion arrival. Admission-only work cannot publish a new result or
refresh an old evaluation timestamp. Flow arrivals are not deferred beyond
their whole-exposure age. The older per-arrival library policy remains the
default; this is an explicit test-local candidate, not normal app selection.

The current development geometry uses the existing 10 ms analysis grid through
the existing 200 ms horizon (84 half-planes). A quadratic outward facet
intersection replaces cubic pair enumeration; all feasible vertices remain
enclosed. Independent all-pairs/off-grid support, coasting, point/line and
scaled-degeneracy checks live in `practical_native_vertical`. Sensor budgets,
source ages, initial priors and scoring gates are unchanged.

Additional software-only transport and session checks (no hardware/service
access, automatic application producer, control hook or physical-model admission):

```bash
cmake --build hexapod-server/build-tests --target \
  test_native_scheduled_long test_native_set_observation \
  test_native_set_observation_json test_native_set_observation_preview \
  test_native_set_observation_telemetry -j2
ctest --test-dir hexapod-server/build-tests --output-on-failure \
  -R '^native_(scheduled_session|set_observation|set_observation_json|set_observation_preview|set_observation_telemetry)$'
# Separate uninterrupted 600-second event-time resource screen, not wall time:
ctest --test-dir hexapod-server/build-tests --output-on-failure \
  -R '^native_scheduled_session_long$'
```

The default-null API observation hook keeps range-time height,
analysis-time vertical bounds and whole-exposure planar velocity distinct;
intervals are not point estimates/covariances or calibrated 95% confidence.
The strict parser rejects duplicate/unknown keys, changed semantics, invalid
source ages and authority claims. All native/uncertainty/control flags stay false.

`control_config::TelemetryConfig::native_set_observer` and
`telemetry::TelemetryPublisherConfig::native_set_observer` accept the separate
read-only `INativeSetObservationSource` interface. Both default to null. Only
an explicitly owned diagnostics source can feed it; `RobotRuntime` does not
produce these observations or consume them as control state. There is **no
new CLI/TOML live-producer switch** or automatic sensor adapter. The prepared
`NativeSetObservationPreview` defaults off; missing/unknown/native-provenance
or unknown-plane profiles start no worker. Its synthetic model is immutable,
and only its private worker's results receive that model's metadata. The owner
feeds one chronological producer and stops/joins outside control-thread work.

The actual UDP publisher emits a separate optional `native_set_observation`
fragment, never a point/covariance or confidence field. Its consumer validates
original whole-packet bytes before extraction, not a re-encoded object that
could erase duplicate authority claims. The visualiser's **Interval observer
(observe only)** panel retains the three times/meanings, reports unavailable
reasons and independently expires each display. Source times are unchanged;
display wait does not qualify cross-host network transit. No robot pose, active
fusion, navigation or command is replaced.

The source/runtime/real-loopback-UDP/actual-visualiser-parser test uses a
no-evidence/no-I/O hardware double and proves metadata cannot create a valid
active estimate. The source/packet/panel tests never require the physical robot.
The specific profile-8 conditional software-set component passed its once-only
4,000-trajectory evaluation and full raw-score integrity audit; later delivery
is tested separately. See practical plan §§8.44–8.46. This is not native sensor,
physical uncertainty or robot-driving admission; normal producer selection
and all physical work remain deferred/unchanged.

Run the fixed persistent-error edge screen as well (capture stdout to a new
regular file, never overwrite a previous result):

```bash
hexapod-server/build-tests/bench_native_qualification_boundaries --development \
  > /var/tmp/NEW-native-boundaries.json
```

All 24 fixed cases must pass unchanged gates. This report has zero qualification
trials and no authority; it cannot replace the independent frozen campaign.

Only after current expanded development, all required regression tests and all
four paced-worker regimes pass, prepare a **new**, once-only evaluation:

```bash
python3 hexapod-server/tools/run_native_continuous_qualification.py prepare \
  --binary hexapod-server/build-tests/bench_native_continuous_qualification \
  --worker-binary hexapod-server/build-tests/bench_native_worker_delivery \
  --development /var/tmp/NEW-native-expanded-development/summary.json \
  --junit /var/tmp/NEW-native-regression.xml \
  --boundary-report /var/tmp/NEW-native-boundaries.json \
  --worker-report /var/tmp/NEW-native-worker-screen/worker-0.json \
  --worker-report /var/tmp/NEW-native-worker-screen/worker-1.json \
  --worker-report /var/tmp/NEW-native-worker-screen/worker-2.json \
  --worker-report /var/tmp/NEW-native-worker-screen/worker-3.json \
  --manifest /var/tmp/NEW-native-freeze.json --seed-base 18000000000000 --workers 2
python3 hexapod-server/tools/run_native_continuous_qualification.py execute \
  --manifest /var/tmp/NEW-native-freeze.json --output-dir /var/tmp/NEW-native-evaluation
```

The example seed range is not permission to reuse a previously exposed range.
The runner rejects overlapping consumed ranges and checks frozen sources and
preflight evidence. It requires 10 GB free space, runs at most two software
trials concurrently, preserves every started outcome, and rejects incomplete
runs. On failure it can cancel unstarted trials, but cannot admit a favourable
prefix or restart that range. A full pass is 1,000 new six-second trajectories
per regime. Only `conditional_software_set_qualified` may become true; native,
physical uncertainty and control authority remain false. No sensor/robot access
or normal application selection is part of these commands.

After a campaign finishes, verify its captured evidence without launching any
trial or changing authority. Run from repository root:

```bash
python3 hexapod-server/tools/audit_native_set_qualification.py \
  --manifest /var/tmp/NEW-native-freeze.json \
  --evaluation-dir /var/tmp/NEW-native-evaluation --recompute-scores \
  --output /var/tmp/NEW-native-evidence-integrity.json
```

`--recompute-scores` re-evaluates the original captured traces with the frozen
scorer, not the estimator or new seeds. A valid integrity audit of a failed or
incomplete campaign still reports qualification false. Once development has
changed the candidate, add `--source-archive PATH` for the original frozen
source/binary capsule: bounded regular members are hashed, never extracted or
executed, and current scorer/helper hashes must still match for recomputation.
This does not qualify physical sensor error models or enable a runtime source.

### Offline integrated gait-observer development (not qualification)

The gait extension has a separate, **unselected** experimental pipeline. Its
`current_planar` interval is velocity at analysis time, not the old exposure-
mean field. Whole-span proofs retain original evidence, fixed/shared error
bounds and the complete union over uncertain acquisition endpoints. All native,
uncertainty and control authority flags stay false. Normal app/worker selection,
the existing estimator and frozen qualification fixtures are unchanged.

From repository root, replay previously generated D2 packet/truth pairs:

```bash
hexapod-server/build-tests/replay_native_gait_packets \
  --batch /var/tmp/EXISTING-native-gait-packets --development-only \
  --candidate integrated-constrained > /var/tmp/NEW-integrated-constrained.jsonl
hexapod-server/build-tests/replay_native_gait_packets \
  --batch /var/tmp/EXISTING-native-gait-packets --development-only \
  --candidate integrated-contracted > /var/tmp/NEW-integrated-contracted.jsonl
```

Use new output filenames. The tool only reads the existing packet/truth files;
it does not generate/recapture frozen qualification input. A packet filename
must end in `-packets.jsonl`, paired with `-truth.jsonl` in the same directory.
`--single /absolute/PREFIX-packets.jsonl` replaces `--batch DIRECTORY` for one
trace. Available candidates are:

* `baseline` (default): existing observer under the explicit broad gait model,
  retained as the availability/usefulness negative control.
* `integrated`: new within-exposure geometry/inertial equations, original joint
  vertical set only.
* `integrated-constrained`: also intersect the existing model's range-rate,
  planar acceleration and attitude-rate constraints. This is not looser error
  bounds, contact/no-slip inference, or permission to bypass a hard fault.
* `integrated-contracted`: additionally intersect the linear equation's outer
  solution with eight conservative interval row-contraction sweeps. The
  arithmetic preconditioner is not a selected true geometry or point estimate.

Integrated candidates optionally accept `--same-time-cache off` after the
candidate flag for numerical/cost comparison (default `on`). Reuse requires
unchanged time and admitted history after validation; it cannot mask a fault,
make duplicates independent evidence, or freeze freshness. Reports pin the
input and algorithm policy hashes, compare against scorer-only synthetic truth,
and distinguish all-estimator-call grouped cost from tick-only cost. They
exclude JSON/queue/physical latency and are not worker/Pi qualification.

The 14-stream constrained development screen restores all requested outputs
but still has unusably wide walking uncertainty. No candidate should be selected
for robot control from this result. Latest retained comparisons, limitations and
the next uncertainty-reduction batches are in
[`NATIVE_FUSION_CONTROL_INTEGRATION.md`](../docs/NATIVE_FUSION_CONTROL_INTEGRATION.md).

#### Explicit higher-rate and time-local development variants

From repository root, generate **new** 200 Hz raw/quaternion packets from the
same existing C5 trace prefix, leaving all original files intact:

```bash
hexapod-server/build-tests/generate_native_gait_packets \
  --batch /var/tmp/EXISTING-C5-TRACE-PREFIX /var/tmp/NEW-200Hz-packets \
  --development-only --imu-rate 200
hexapod-server/build-tests/replay_native_gait_packets \
  --batch /var/tmp/NEW-200Hz-packets --development-only \
  --candidate integrated-fine --imu-rate 200 --analysis-rate 100 \
  > /var/tmp/NEW-200Hz-input-100Hz-analysis.jsonl
```

Both tools default to 100 Hz; generator packet schema 1 is unchanged byte-for-
byte for the same input. Explicit 200 Hz uses packet schema 2/profile 1003 and
the separate `native-gait-observer-development-v2.json` input contract. It adds
actual evaluations of the independent synthetic forward model, not copied
observations. Sonar/flow rates, 20 ms exposure, 2 ms delivery, physical error
budgets and full-trajectory motion bounds stay unchanged. Replay rejects
100/200 Hz schema mismatches rather than inferring a different contract.

Additional test-local candidates extend `integrated-contracted`:

* `integrated-fine`: 1 ms whole-span numerical partition instead of 5 ms.
* `integrated-local`: the same 1 ms partition plus up to two temporally nearest
  raw and quaternion supports (all four cross pairs). The separate typed span
  retains every projector result, validates every witness before consumption,
  and exposes original support IDs/times. Empty/conflicting intersections fail
  closed; bounds are not averaged as independent noise or relabelled as a new
  single measurement.
* `integrated-imu-point`: the 1 ms path plus an explicitly typed IMU-point
  acceleration/velocity solve. It retains the original camera geometry and
  independently solves the original body-origin constraints. The converted
  chassis result must intersect that body result; either invalid/missing
  branch makes the output unavailable. No body acceleration cap is applied
  to the offset IMU and no old profile is retagged with a zero lever arm.
* `integrated-imu-recentered`: the same point-state path plus a collected
  shared-gyro camera-offset enclosure, intersected with the original equation.
  It does not assume zero tilt, move the camera, change any physical bounds,
  or treat shared errors as independent measurements.
* `integrated-shared-gyro`: the body-origin camera equation plus a typed
  whole-exposure gyro/attitude integral and bounded changing-coefficient
  remainder. It preserves all possible exposure endpoints, original source
  times/errors and the original body result. It never relabels an integral
  as a pointwise rate or equates an orientation logarithm to exact body gyro.
* `integrated-shared-height`: additionally constrains the vertical camera term
  through height displacement on the same rigid, fixed-plane model. It retains
  the original true range-rate bound rather than differentiating noisy range
  samples; missing/invalid displacement support is unavailable, not a fallback.
* `integrated-coupled-motion`: adds a body/IMU-point/rigid-lever increment graph
  within the exposure. It preserves the original acceleration caps at their
  respective physical points, changing-camera integral remainders and every
  possible acquisition endpoint. Missing/conflicting proofs are unavailable.
* `integrated-coupled-impulse`: additionally time-integrates the original
  force-rate uncertainty; “impulse” here is an acceleration integral in m/s,
  not motor/contact impulse. Original base/bias/orientation errors remain.

`--analysis-rate 100|200` selects only this offline caller's analysis grid;
default is the input rate. Analysis cannot exceed the input rate. Every packet
is still admitted at its original arrival; intervening source-processing cost
is carried into the next analysis group and all operations remain in the
total. This is not downsampling or a change to the real worker. Reports identify
both rates, actual/common-100-Hz query scopes, policies and complete compute
scope. None of these options changes a physical device rate, selects a runtime
source or grants control/uncertainty qualification.

The rate-only walking replay barely improves uncertainty, and doubling
analysis work is costly. Finer partitioning helps but still does not meet useful
walking bounds. IMU-point/recentred pilots did not improve worst chassis widths.
The shared-gyro mode now reduces the full 14-stream maximum by about 22%, but
is still much too broad for qualification. Shared-height adds little in pilots.
The coupled candidates improve controlled tests but not the broad gait pilots.
Shared modes report integrated-equation diagnostics and explicitly non-physical
one-term-midpoint counterfactual widths. Those values are never fed back to the
observer, are not independent variances/valid bounds, and are outside the
estimator timer. None of these candidates is a runtime choice. The next target
is retaining chronological constraints across exposures. See the
[campaign results and continuation](../docs/NATIVE_FUSION_CONTROL_INTEGRATION.md).

#### Optional offline coupled-graph oracle

From repository root, dump a **new** graph file from one coupled replay:

```bash
hexapod-server/build-tests/replay_native_gait_packets \
  --single /var/tmp/INPUT-packets.jsonl --development-only \
  --candidate integrated-coupled-impulse --imu-rate 200 --analysis-rate 100 \
  --coupled-dump /var/tmp/NEW-coupled-graph.json
python3 hexapod-server/tools/audit_native_coupled_lp.py --self-test-schema
```

The dump is the first maximum retained-motion-width graph, selected without
reference truth. `--coupled-dump` requires `--single`, a coupled candidate and
a nonexisting output path. The read-only hook is disabled by default; when
enabled, its copy cost is included in replay timings. Truth remains scorer-only.

Solving is optional and requires an isolated analysis dependency, not a new
server/runtime dependency:

```bash
python3 -m venv /var/tmp/NEW-native-lp-env
/var/tmp/NEW-native-lp-env/bin/pip install highspy==1.15.1
/var/tmp/NEW-native-lp-env/bin/python \
  hexapod-server/tools/audit_native_coupled_lp.py --self-test-solver
/var/tmp/NEW-native-lp-env/bin/python \
  hexapod-server/tools/audit_native_coupled_lp.py /var/tmp/NEW-coupled-graph.json
```

The auditor validates schema, dimensions, finite boxes, source digests, node
ordering and zero relative endpoints. Uncertain acquisition is unsupported
and rejected rather than replaced by midpoint timestamps. It reports numerical
global **linear-relaxation** extrema and primal/dual infeasibility diagnostics.
These are not certified dual bounds, proof of continuous-time nonlinear
feasibility, a qualified uncertainty interval or an estimator input. It leaves
both retained forward/turn pilot bounds unchanged. The dependency-free schema
self-test is a CTest; the optional optimizer self-test is separate.

#### Offline chronological exposure experiment (E8/E9)

From repository root, capture original coupled constraints once per new flow
exposure, preserving the existing input and all estimator/default settings:

```bash
hexapod-server/build-tests/replay_native_gait_packets \
  --single /var/tmp/INPUT-packets.jsonl --development-only \
  --candidate integrated-coupled-impulse --imu-rate 200 --analysis-rate 100 \
  --horizon-dump /var/tmp/NEW-horizon.jsonl > /var/tmp/NEW-export-report.json
python3 hexapod-server/tools/audit_native_horizon_lp.py \
  /var/tmp/NEW-horizon.jsonl --manifest /var/tmp/NEW-export-report.json --verify-only
/var/tmp/NEW-native-lp-env/bin/python \
  hexapod-server/tools/audit_native_horizon_lp.py /var/tmp/NEW-horizon.jsonl \
  --manifest /var/tmp/NEW-export-report.json --window 2 \
  --score-truth /var/tmp/INPUT-truth.jsonl
```

The optional analysis environment is the isolated HiGHS environment described
above. `--horizon-dump` requires one coupled input, a new output path, and no
simultaneous `--coupled-dump`. Serialization is included in replay timings.
The original export report is a mandatory checksum/count/source-ID manifest:
truncated or altered captures are rejected. It is an integrity check, not
authenticated physical calibration or qualification.

`--window 1|2` uses the identical post-first-exposure query set. Both old/new
flow equations stay in a two-exposure graph with shared absolute body/IMU/lever
nodes and shared span integrals. Original timestamps/epochs/profiles/frame and
source IDs are retained; older evidence expires without re-dating. Exact
duplicates do not add independent information; conflicting IDs/source faults
fail closed. Uncertain exposure endpoints and unmatched partially overlapping
partitions are currently unsupported and explicitly rejected/unavailable.
The original 50/150 ms freshness limits are unchanged. The input and graph
never receive reference truth; `--score-truth` is a separate final scorer.

Assembly uses directed rational interval operations. Numerically tiny matrix
terms are enclosed before the numerical optimizer can discard them. Each
extremum uses an exact-rational Lagrangian bound, including the finite-box
residual of approximate dual multipliers. This certifies a bound on the
**assembled linear relaxation**, not all upstream physical proof arithmetic,
nonlinear realizability, calibrated uncertainty or control admission. One cold
restart of the same numerical model is allowed and reported; no equation,
observation or hypothesis is removed. Missing optima still stop the audit.

Schema/identity/integrity tests require only standard Python and are a CTest.
`--self-test-solver` additionally checks known optima, reversal, changing camera
coefficients, numerical tiny-term enclosure and both 100/200 Hz alias families.
Current forward/turn results improve algebraic widths but remain far too wide
and slow for runtime admission. Shared calibration variables are still relaxed,
not secretly assumed constant. See the campaign before expanding a run.

#### Optimistic geometry sensitivity and source-envelope audit

These are offline diagnostics, **not tighter bounds on the original model**.
From repository root:

```bash
hexapod-server/build-tests/replay_native_gait_packets \
  --single /var/tmp/INPUT-packets.jsonl --development-only \
  --candidate integrated-coupled-impulse --imu-rate 200 --analysis-rate 100 \
  --geometry-counterfactual exact-rigid \
  --horizon-dump /var/tmp/NEW-ideal-horizon.jsonl > /var/tmp/NEW-ideal-report.json
/var/tmp/NEW-native-lp-env/bin/python \
  hexapod-server/tools/audit_native_horizon_lp.py /var/tmp/NEW-ideal-horizon.jsonl \
  --manifest /var/tmp/NEW-ideal-report.json --allow-geometry-counterfactual \
  --score-truth /var/tmp/INPUT-truth.jsonl
hexapod-server/build-tests/generate_native_gait_packets \
  --audit-envelope /var/tmp/INPUT-C5-plant-trace.jsonl --development-only --panels 128
```

`--geometry-counterfactual exact-rigid` requires a single coupled replay and
cannot emit an E7 original-model dump. It clones the model into separate
1102/1103 profiles, with a new model/policy identity, setting only rigid
mount/origin, fixed-plane datum and range-calibration error budgets to zero.
Nominal transforms, the nonzero IMU lever, reference-registration uncertainty,
gravity, bias/base errors, source cadence/timestamps and all motion bounds
remain unchanged. It neither calibrates a device nor changes ordinary replay
defaults. The LP auditor rejects this scope without its additional explicit
opt-in and propagates `original_model_bound=false`. A result at the nominal
geometry is a sensitivity experiment, not a universal upper bound on a future
shared-parameter solver's benefit.

`--audit-envelope` reads an existing C5 trace and writes only its report to
standard output. `--panels` accepts 8, 16, 32, 64 (default), 128 or 256. It
compares the declared full-interpolant envelope, knot endpoint conditions and
dense evaluations of the **defined** quintic/normalized-quaternion curve.
Force/range difference quotients are not instantaneous derivative bounds;
sampled peaks are not certified bounds. The report also computes de Casteljau
acceleration hull refinements at depths 0/2/4/6, explicitly without certified
floating-point arithmetic. No packet, observer, original motion profile or
physical setting is modified. Interpolated motion is not unrecorded robot
truth, and a trapezoid pose/twist residual is not proof of a timing defect.

#### Independently checked source enclosures (E12, offline only)

From repository root, with the test-preset generator rebuilt from current
sources, choose **new** output paths:

```bash
hexapod-server/build-tests/generate_native_gait_packets \
  --export-position-polynomials /var/tmp/INPUT-C5-plant-trace.jsonl \
  --development-only > /var/tmp/NEW-position-polynomials.jsonl
python3 hexapod-server/tools/audit_native_position_enclosure.py \
  /var/tmp/NEW-position-polynomials.jsonl \
  --source-trace /var/tmp/INPUT-C5-plant-trace.jsonl --depth 6
hexapod-server/build-tests/generate_native_gait_packets \
  --export-motion-polynomials /var/tmp/INPUT-C5-plant-trace.jsonl \
  --development-only > /var/tmp/NEW-motion-polynomials.jsonl
python3 hexapod-server/tools/audit_native_motion_enclosure.py \
  /var/tmp/NEW-motion-polynomials.jsonl \
  --source-trace /var/tmp/INPUT-C5-plant-trace.jsonl --depth 2
```

Both exporters only read the input and write to standard output. They require
the source-pinned CMake build, IEEE binary64 nearest-even arithmetic and no
contraction/fast math. Compiled/current source mismatches fail closed. Exports
carry source hashes, knots, the actual Hermite power coefficients and a payload
checksum. The position checker independently reconstructs endpoint acceleration
and each coefficient operation, exactly subdivides the acceleration polynomial,
and adds an explicit all-parameter Horner/divisor rounding bound. It also reports
coefficient-formation and integer-versus-binary64 timebase effects. Five producer
evaluations per segment are operation witnesses, **not** the enclosure proof.
Its depth is 0–8 (default 6); only standard Python is required.

The motion checker uses interval Taylor jets through third order to bound
normalized-quaternion derivatives, changing rotation, both lever-arm derivative
terms, and the downward sonar ray. It proves a positive normalization divisor
and retains the nonzero IMU origin. Its depth is 0–6 (default 2). Current scope
supports the generator's fixed identity IMU/sonar rotations and pinned geometry;
other mounts are rejected, not silently zeroed or rotated away.

**The motion result covers continuous analytic motion inside each segment.**
It does not yet certify rounded quaternion/force evaluation or continuity across
rounded segment boundaries. Neither checker certifies unrecorded robot motion,
replaces any original packet/envelope, selects an observer, grants authority,
or qualifies a full motion contract. See E12 in the native fusion campaign for
remaining numerical/model proof obligations. CTests `native_position_enclosure`
and `native_motion_enclosure` include real producer/checker integration and
tampering, cancellation, normalization and noncommuting-rotation cases.

#### Continuous-reference and numerical-source closure (E12c)

From repository root, using an existing source-pinned motion export and new
report path:

```bash
python3 hexapod-server/tools/audit_native_source_closure.py \
  /var/tmp/INPUT-motion-polynomials.jsonl \
  --source-trace /var/tmp/INPUT-C5-plant-trace.jsonl \
  --depth 0 --certify-flow \
  --witness-truth /var/tmp/INPUT-200Hz-truth.jsonl \
  --witness-packets /var/tmp/INPUT-200Hz-packets.jsonl \
  > /var/tmp/NEW-source-closure.json
```

This defines an **explicit different numerical reference**, not a new
physical interpolation: exact-rational quintic Hermite construction at the
integer-microsecond knots, using the existing binary64 endpoint datums and
exact quaternion normalization. Both sides of every segment are checked for
exact position/quaternion derivative agreement through order two. A positive
normalization divisor then establishes a continuous C2 reference. The original
rounded generator, packets, estimator profiles and evidence are not rewritten.

A directed range/error-pair calculation encloses coefficient formation,
Horner evaluation, normalization, sensor transforms and time conversion,
selection and clamping. Error radii are independent of the reference interval
width; the tool does not subtract unrelated intervals or assume timestamps
convert exactly. Read-only source hashes are checked again before reporting;
changing audit sources mid-run rejects the result. Depth is 0–4, default 2.

`--certify-flow` additionally propagates interval Taylor jets through fifth
quaternion order to bound the image-rate fourth derivative, and uses a
two-node Gauss remainder on each source-knot-split integration panel. Node
construction, normalization, accumulation and the nominal .001 raw scalar
round trip are included. This scope requires complete knot-aligned 20 ms
exposures and the generator's pinned camera geometry; unsupported grids/mounts
reject. Without this flag, flow/full-packet proof fields remain false.

Witness files are optional, must be supplied together, and are used **only
after** the enclosures are formed. The checker scores all source point-state,
IMU/attitude/range outputs and 2 ms position/velocity reference look-aheads;
it neither fits bounds to witnesses nor treats command echoes as sensors.
Truncated/reordered truth rows and duplicate packet identities reject. Flow
integral witnesses are not scored by this point-state check.

The existing sensor-error budgets are compared, not widened. Remaining budget
after numerical error is reported so future injected noise cannot spend the
same allowance twice. All results describe this noise-free synthetic source.
Even a passing `full_packet_motion_contract_certified` is **source arithmetic
and model consistency only**, not estimator containment/usefulness, uncertainty
coverage, physical calibration or control qualification. Promotion additionally
requires passing witness checks, a separately versioned source declaration and
unchanged-estimator scoring. CTest: `native_source_closure`.

#### Explicit continuous-source comparison (E13, not qualification)

The two reviewed forward/turn proof reports are pinned by
`docs/testing-baselines/gates/native-source-closure-development-v1.json`.
They can be selected only in a single 200 Hz coupled-impulse replay. From
repository root:

```bash
hexapod-server/build-tests/replay_native_gait_packets \
  --single /var/tmp/INPUT-200Hz-packets.jsonl --development-only \
  --candidate integrated-coupled-impulse --imu-rate 200 --analysis-rate 100 \
  --source-envelope-report /var/tmp/APPROVED-source-closure.json \
  > /var/tmp/NEW-declared-replay.json
python3 hexapod-server/tools/score_native_source_declaration.py \
  /var/tmp/NEW-declared-replay.json \
  --motion-export /var/tmp/INPUT-motion-polynomials.jsonl \
  --source-trace /var/tmp/INPUT-C5-plant-trace.jsonl \
  --source-closure /var/tmp/APPROVED-source-closure.json
```

Profile 1203 copies the existing model, changes only the proved motion
envelopes and retags every dependent evidence/context identity. Measurement
errors, freshness, registration, calibration, nonzero origins and initial
sets stay unchanged. Packets and original scores are not rewritten. Source
report hashes and their packet/truth identities must match the compiled
declaration; arbitrary reports, altered reports and another trace's proof
reject. This mode cannot combine optimistic geometry or old-scope LP dumps.

Optionally add `--source-position-report /var/tmp/APPROVED-position-proof.json`
to that replay for profile 1204, pinned by
`native-source-composed-development-v1.json`. Its acceleration premise is the
intersection with `B_float + E_reference`, rounded upward: the independently
proved all-u rounded-evaluation acceleration bound plus the continuous
reference's numerical acceleration residual. Matching source/model/producer
identities are mandatory. A position proof without the complete source
closure is rejected. No bound is fitted to a pose or estimator result.

The replay exports all original analysis queries in its diagnostic JSON.
The separate scorer checks their **exact-reference interval** containment,
including availability, with zero containment epsilon and no initial/hard
window deletion. It never passes reference states to an observer. Profile
1203/1204 results are not original-model bounds, physical calibration or
control admission. Current pilots substantially narrow height and velocity
sets but do not qualify fusion. No automatic runtime selection exists.

The related read-only source census is:

```bash
python3 hexapod-server/tools/audit_native_knot_consistency.py \
  /var/tmp/INPUT-C5-plant-trace.jsonl
```

It reports necessary acceleration **lower** bounds for every C2 curve matching
the endpoint poses/velocities, plus left/right/trapezoid residuals. These are
not sufficient motion envelopes, physical truth or proof of a timing bug.
CTests: `native_knot_consistency`, `native_source_declaration_score`, and the
existing development/rate contract tests for model cloning and rejection.

#### Direct continuous-reference derivatives and representation comparison (E14/E15)

From repository root, after the complete E12c source proof:

```bash
python3 hexapod-server/tools/audit_native_reference_motion.py \
  /var/tmp/INPUT-motion-polynomials.jsonl \
  --source-trace /var/tmp/INPUT-C5-plant-trace.jsonl \
  --source-closure /var/tmp/APPROVED-source-closure.json --depth 2
```

This encloses derivatives of the **same exact rational C2 reference** directly,
including normalized quaternion third derivatives, changing rotation and all
noncommuting lever terms. It does not transfer rounded-curve bounds or use
sampled maxima. The pinned complete E12c proof still covers packet arithmetic,
time conversion and flow quadrature; its error budgets are not widened. Source
hashes are checked before/after the offline audit.

Add `--source-reference-motion-report /var/tmp/APPROVED-reference-motion.json`
to an E13 replay **with both** source-envelope and source-position proofs to
select test-local profile 1205. `native-reference-motion-development-v1.json`
pins approved reports. The new bounds intersect previous certified bounds;
all measurement errors, geometry, freshness and initial sets remain intact.
This also permits `--candidate integrated-imu-recentered` under the same
explicit source declaration, not a runtime selection or hidden fallback.
Old-scope LP dumps and optimistic geometry remain incompatible.

Compare those two candidates offline, on identical packets and declarations:

```bash
python3 hexapod-server/tools/compare_native_representations.py \
  /var/tmp/BODY-replay.json /var/tmp/RECENTERED-replay.json \
  --motion-export /var/tmp/INPUT-motion-polynomials.jsonl \
  --source-trace /var/tmp/INPUT-C5-plant-trace.jsonl \
  --source-closure /var/tmp/APPROVED-source-closure.json
```

Only independently necessary equations of the **same** model may intersect;
different fault explanations/models are rejected. Empty intersections and
missing observations stay failures, never deleted samples. Exact-reference
interval scoring occurs afterward, with no containment epsilon. No result
feeds an estimator. The retained forward/turn comparison narrows **zero**
velocity axes, so a dual-pipeline estimator is not recommended or shipped.
These are synthetic development tests, not physical/uncertainty/control
qualification. CTests: `native_reference_motion`,
`native_representation_comparison` and existing development/rate contracts.

#### Shared rotation graph and information-limit checks (E16–E19)

The 1205 coupled-impulse replay can additionally export a **new** graph:

```bash
hexapod-server/build-tests/replay_native_gait_packets \
  --single /var/tmp/INPUT-200Hz-packets.jsonl --development-only \
  --candidate integrated-coupled-impulse --imu-rate 200 --analysis-rate 100 \
  --source-envelope-report /var/tmp/APPROVED-source-closure.json \
  --source-position-report /var/tmp/APPROVED-position-proof.json \
  --source-reference-motion-report /var/tmp/APPROVED-reference-motion.json \
  --rotation-graph-dump /var/tmp/NEW-rotation-graph.jsonl \
  > /var/tmp/NEW-rotation-replay.json
python3 hexapod-server/tools/audit_native_rotation_graph.py \
  /var/tmp/NEW-rotation-graph.jsonl --replay /var/tmp/NEW-rotation-replay.json \
  > /var/tmp/NEW-rotation-LP.json
python3 hexapod-server/tools/score_native_rotation_graph.py \
  /var/tmp/NEW-rotation-graph.jsonl --replay /var/tmp/NEW-rotation-replay.json \
  --result /var/tmp/NEW-rotation-LP.json \
  --motion-export /var/tmp/INPUT-motion-polynomials.jsonl \
  --source-trace /var/tmp/INPUT-C5-plant-trace.jsonl \
  --source-closure /var/tmp/APPROVED-source-closure.json
```

Only the audit solve needs the optional **analysis-only** `highspy`/`numpy`
environment; no server dependency is added. `--limit N` is an explicitly
incomplete diagnostic pilot and the full scorer rejects it. The old E7/E8
readers do not silently accept this schema. Graph export does not change
observer intervals but its extra cost is included in that replay's timing.

Node gyro and span-mean gyro are distinct variables linked by the derivative
bound. Camera offsets and lever velocities share the same physical gyro;
an unshared ablation retains the same equations but clones those variables.
Changing-matrix and uncertain-coefficient remainders, original evidence IDs,
all measurements, prior bounds and query failures remain explicit. Exact-
rational Lagrangian certificates bound the stored **outer LP**, not complete
nonlinear physical feasibility or control qualification. Full retained pilots
pass reference interval checks at 0.387 / 0.669 m/s maximum velocity widths;
sharing alone adds almost no benefit. This offline solver is not real-time.

Information/measurement-semantics checks, also from repository root:

```bash
python3 hexapod-server/tools/audit_native_periodic_alias.py \
  --replay /var/tmp/NEW-rotation-replay.json
python3 hexapod-server/tools/audit_native_acquisition_observability.py
```

E18 proves an exact repeating C2 model-class alias: the same sampled IMU,
range, attitude and every complete flow exposure can conceal a 0.104373 m/s
current-velocity separation at 200 Hz. This is **not** the retained gait
packets, a hardware experiment, or proof that their entire outer width is
unavoidable. E19 tests a *different, hypothetical* boxcar-mean acceleration
model: a 5 ms mean distinguishes this pair, but a 40 ms mean does not. Neither
is a verified Yahboom acquisition model. Never reinterpret existing raw
packets as force impulses or infer that averaging/rate alone qualifies fusion.
`--imu-rate 400` in the alias audit is a hypothetical mathematical screen,
**not a claim that the device supports it**. No live setting is changed.

New CTests: `native_rotation_graph`, `native_rotation_graph_schema`,
`native_rotation_graph_score`, `native_periodic_alias`,
`native_periodic_alias_proof`, `native_acquisition_observability`.
`audit_native_rotation_graph.py --self-test-solver` also exercises the optional
LP dependency, exact cancellation, and retained certificate arithmetic.

#### Explicit force-exposure contract (E20, test-only)

`observation/experimental/native_force_exposure.hpp` defines a **different**
measurement model: a uniform sensor-axis specific-force integral in m/s,
at the IMU origin, on its own stream with explicit acquisition start/end,
receipt, clock/epoch/profile and declaration/model hashes. Unknown semantics,
units, point, uncertainty, stale/invalid/context-changing data reject. There
is no raw-sample conversion, protocol adapter or running-server selection.

The projection keeps bias × duration, gravity, numerical enclosures and a
force-norm-based changing-rotation remainder. Rotating a small resultant
integral alone is not enough to bound a changing rotation's effect. The
output is an **IMU-point velocity increment**, never a body velocity or a
body-acceleration constraint. A later body conversion needs the endpoint
lever terms explicitly. The chronological session rejects duplicate/overlap/
reversed or faulty evidence and never automatically re-arms or uses its last
valid value. The pure projection function itself is not an admission session.

`native_force_exposure` checks exact polynomial impulses, noncommuting
analytic rotation, nonzero bias, gravity units, context/timing failures and
sticky session faults. Its input error/norm assumptions are test declarations,
**not physical calibration or a verified Yahboom capability**. CTest passes
586 checks. This does not yet connect an exposure-aware estimator end to end.

#### Analytic exposure-aware flow graph (E21, test-only)

`experimental/native_force_exposure_flow.hpp` now connects that separate
measurement to original raw/gyro/attitude/camera constraints over one complete
flow window. It preserves both endpoint lever velocities, camera-matrix and
bounded-acceleration integration remainders and the unobserved query tail.
It is not a streaming source adapter, admission session or worker selection.

From repository root, after building `test_native_force_exposure_flow` with
the server tests preset:

```bash
python3 hexapod-server/tools/audit_native_force_exposure_flow.py --self-test \
  --replay hexapod-server/build-tests/test_native_force_exposure_flow
```

CTest names: `native_force_exposure_flow`, `native_force_exposure_flow_audit`.
The audit verifies every analytic query against exact rational references,
checks independently generated force integrals and rejects incomplete reports
or a stale build/source manifest. `--report-input NEW-comparison.json` audits
a saved report without rerunning the executable. Selected build-source hashes
are embedded by CMake; they are not a complete toolchain/build capsule.

New synthetic declarations 1221/1222 preserve the old fixtures. Exposures
narrow velocity widths but leave the opposite alias possible under broader
angular uncertainty (0.496 → 0.318 m/s). Only the **different**, continuously
fixed-attitude source class separates the pair (0.242 → 0.066 m/s). Never
infer that condition from equal sampled quaternions or use it as a production
bound. Full changing-axis flow/retained-gait source certification remains
open; real module exposure semantics and errors are unverified. The separate
changing-axis endpoint unit is not an end-to-end flow proof or qualification.

#### Independently certified changing-axis source (E22–E24, test-only)

From repository root, after building `replay_native_changing_exposure` with
the server tests preset:

```bash
python3 hexapod-server/tools/audit_native_changing_exposure.py --self-test \
  --replay hexapod-server/build-tests/replay_native_changing_exposure \
  --measurement-output /var/tmp/NEW-changing-axis-measurements.json
```

The new output path must not exist. The measurement artifact contains no
scoring truth. The report on stdout records source certificates, all six
query results and source/build/input identities. Force integration encloses
quaternion derivatives through order six, nonzero levers and a fourth-order
Gauss remainder; the full changing camera motion is also enclosed. The
continuous source is independent of the estimator. E23 preserves the original
maximum-chord error bound and intersects a tighter accumulated-rotation bound.
Optional `--baseline-report /path/to/historical-E22-report.json` checks the
identical-input E23 comparison and rejects any additional compiled-source or
measurement/declaration change. A historical report is not current admission.

Source-only retained-gait pilot, with your existing independently verified
artifacts (no estimator invocation or old-packet rewriting):

```bash
python3 hexapod-server/tools/audit_native_gait_force_exposures.py \
  --motion-export /path/to/motion-export.jsonl \
  --source /path/to/original-source.jsonl \
  --closure-report /path/to/E12c-report.json \
  --reference-report /path/to/E14-report.json
```

The default audits three segments around the pinned worst force-rate location;
`--all-segments` explicitly requests the potentially expensive complete source.
`--workers 4` uses four independent source-checking processes while preserving
canonical segment order; `--progress-every 128` writes progress only to stderr.
Every insufficient-error certificate stays in the report. The force-only
quadrature path has exact interval/remainder equivalence tests against the
full force/camera calculation. Full forward and turning certificates now
cover all 2556 segments each, without dropping failures. A pilot alone is not
a full trace, gait replay, physical source or control qualification.

#### Full retained-gait force graph (E25 onward, offline only)

Build `project_native_gait_force` with the tests preset. With the separately
pinned complete E24 source report and the original E16 graph/replay, run from
repository root (the optional LP Python environment needs HiGHS):

```bash
/path/to/lp-python hexapod-server/tools/audit_native_gait_force_graph.py \
  --graph /path/to/E16-rotation-graph.jsonl \
  --replay /path/to/E16-export-replay.json \
  --force-report /path/to/E24-complete-force-report.json \
  --packets /path/to/original-native-packets.jsonl \
  --motion-report /path/to/E14-reference-motion-report.json \
  --motion-export /path/to/original-motion-export.jsonl \
  --source-trace /path/to/original-source-trace.jsonl \
  --source-closure /path/to/E12c-source-closure-report.json \
  --projector hexapod-server/build-tests/project_native_gait_force \
  > /path/to/NEW-force-graph-report.json
```

Profile 1225 declares an **additional, hypothetical uniform sensor-axis force
integral**, not a different interpretation of old raw packets. Its global
103 m/s² force cap follows the complete synthetic-source certificate; it is
not a measured physical peak. The graph keeps every old constraint and query,
adds IMU-point increments with the existing chassis/lever identity, and scores
whole interval references independently. Failed/unavailable results remain
explicit. `--limit N` is a diagnostic-only partial run with no complete score.
Source/build/input hashes are checked before and after scoring; do not edit
proof sources during an audit. This offline LP is not an online estimator.

E26 additionally separates fixed-anchor orientation uncertainty (bounded by
the measured resultant plus its original error) from within-exposure drift
(still bounded by the full force norm, even for cancelling resultants). All
earlier necessary bounds remain intersections. The source contract still
requires physical acquisition/error evidence and grants no authority.

`--two-anchor` additionally intersects the same force impulse projected from
both **actual observed endpoint attitudes**. No midpoint attitude or reduced
error is invented; invalid, missing or disjoint endpoint evidence fails closed.
This E27 option is off by default and remains offline: its complete forward/
turn comparison gives only a tiny additional contraction, not qualification.

E28's source-only norm audit subdivides every original segment as whole
intervals, retaining normalization, both angular-acceleration/centripetal lever
terms and the original force certificate. It does not regenerate the integrals
or alter any observer parameter. From repository root:

```bash
python3 hexapod-server/tools/audit_native_force_norm_refinement.py \
  --motion-export /path/to/original-motion-export.jsonl \
  --source /path/to/original-source-trace.jsonl \
  --closure-report /path/to/E12c-source-closure-report.json \
  --reference-report /path/to/E14-reference-motion-report.json \
  --force-report /path/to/E24-complete-force-report.json \
  --panels 16 --workers 4 > /path/to/NEW-norm-certificate.json
```

Any domain failure remains an explicit failed row and prevents a complete
certificate. A tighter source certificate is not by itself permission to
change the declared profile's force cap or a physical calibration.

For the **separate, pinned profile 1226** comparison, add
`--force-norm-report /path/to/E28-complete-norm-report.json` to the offline
graph command. This keeps the same force integrals/error and every old graph
constraint, but explicitly uses the newly certified whole-source cap (36 m/s²
forward, 45 m/s² turning). Profile 1225 remains intact. Unknown/mismatched
proofs, partial certificates and fitted per-window caps are rejected by both
the driver and the compiled projector. Neither profile is available to the
normal server or worker.

#### Shared angular dependency experiments (E30 onward, offline only)

From repository root, the source/algebra challenges need only standard Python:

```bash
python3 hexapod-server/tools/audit_native_small_angle_lift.py --self-test
python3 hexapod-server/tools/audit_native_shared_angular_graph.py --self-test
python3 hexapod-server/tools/audit_native_endpoint_gyro_lift.py --self-test
python3 hexapod-server/tools/audit_native_linked_gyro_graph.py --self-test
python3 hexapod-server/tools/audit_native_temporal_angular_graph.py --self-test
```

The first two and last two scripts also accept `--self-test-solver` using the
optional HiGHS environment. These separately check exact-rational rotation
remainders, noncommuting/changing-axis cases, acquisition identity, integrated
depth/velocity covariance, and finite-exposure closed-form trajectories with
nonzero sensor origins and attitude errors. Solver consistency witnesses are
test-only references, never measurement inputs to a retained-trace observer.

Add `--angular-lift shared` to the complete profile-1226 graph command to reuse
one angle-error family for each actual original quaternion acquisition across
force, lever and camera terms. `--angular-lift cloned` is the matching ablation:
errors are independent between terms, but the other new moment constraints are
identical. Independent acquisitions are never assumed to share a fixed error.
The old graph and independent-force certificates remain mandatory intersections.

`--linked-gyro` additionally links the same endpoint angle-error families to
the gyro integral between consecutive original quaternion acquisitions already
in that frame's support. It retains a proved changing-axis remainder and the
original mount error. Missing/uncertain endpoints reject; no packet is retimed
or fetched from the future. This remains an offline necessary outer constraint,
not a production estimator or proof of nonlinear feasibility.

`--temporal-exposures 2` composes adjacent original E32 exposures in one offline
graph, requiring `--angular-lift shared --linked-gyro`. Absolute chassis/IMU,
gyro and lever states are equated only at identical physical times; relative
velocity origins remain distinct. Original quaternion-acquisition variables
are reused across frames. All old single-frame certificates remain necessary
intersections. The first exposure uses its explicit one-frame startup horizon;
expired/gapped/mismatched later histories reject, never silently fall back.
`--clone-temporal-states` is the matching independent-E32-frames ablation.
The independent source test declares a noisier second flow to exercise temporal
information gain; this changes no retained/production noise or gate setting.

`--frame-sequences 1,100,300` selects a diagnostic-only subset; no full-reference
score is issued. `--workers 2` uses deterministic, source-checking offline
processes (1–4 supported); it does not change equations or grant an online
deadline claim. Serial/parallel pilot enclosures match exactly, and injected
worker failures remain ordered and explicit. Do not edit guarded source/input
files during a run. The standalone compiled projector additionally exports
its actual error/geometry settings for this analysis; it changes no production
profile and does not publish a control observation.

Extra CTest names: `native_changing_exposure`,
`native_gait_force_exposure_source`, `native_gait_force_graph_schema`,
`native_force_norm_refinement_schema`, `native_small_angle_lift_schema`,
`native_shared_angular_graph_schema`, `native_endpoint_gyro_lift_schema`,
`native_linked_gyro_graph_schema`, `native_temporal_angular_graph_schema`.
Production, worker selection, gate values and device settings remain unchanged.

The separate E34 bound-propagation kernel is also analysis-only:

```bash
# From repository root; standard Python checks only.
python3 hexapod-server/tools/audit_native_linear_bound_propagation.py --self-test
# Optional HiGHS environment checks the same-product hull example too.
/path/to/lp-python hexapod-server/tools/audit_native_linear_bound_propagation.py --self-test-solver
```

It derives variable-box consequences of existing finite linear rows using
exact rational arithmetic and outward rounding, with at most eight passes by
default. Whole-cell pointwise motion bounds use endpoint states and the
unchanged acceleration envelope, never an integral mean. The synthetic hull
example is not a retained-robot result; runtime and sensor errors are unchanged.

`audit_native_refined_angular_graph.py` provides independent `--self-test` and
optional `--self-test-solver` continuous-source consistency checks. The graph
driver's `--refine-derived-bounds` enables this first, **single-exposure-only**
pilot, requiring `--angular-lift shared --linked-gyro`. It keeps the original
E32 certificate as a mandatory intersection, adds necessary moment hulls using
the same acquisition errors, and never feeds an estimator. It cannot yet be
combined with `--temporal-exposures 2`; preserve the separate E33 comparison.
CTest names: `native_linear_bound_propagation_schema`,
`native_refined_angular_graph_schema`.

E35's `--shared-moments` requires `--refine-derived-bounds --angular-lift shared
--linked-gyro`. Repeated hulls retain the same physical-moment variables,
including depth/velocity and depth/gyro integrals; means are never substituted
for pointwise motion. Original rows and earlier certificates remain necessary
intersections. Conflicting context/calibration, retimed exposure IDs and partial
cell overlaps reject. This is not independent re-observation or noise averaging.

Add `--temporal-exposures 2` to this explicit E35 mode for bounded propagation
**after** both original graphs and equal-time state identities are assembled.
The original E33 chronological certificate is additionally intersected. The
first exposure has its explicit startup horizon; original freshness limits stay.
All of these switches are offline-only and cannot grant control authority.

From repository root:

```bash
python3 hexapod-server/tools/audit_native_moment_registry.py --self-test
python3 hexapod-server/tools/audit_native_refined_angular_graph.py --self-test --shared-moments
python3 hexapod-server/tools/audit_native_temporal_angular_graph.py --self-test --shared-moments
```

The optional HiGHS environment can run `--self-test-solver` instead. This adds
exactly shared product-variable, changing-depth covariance and independent
continuous-source/nonzero-error consistency checks. New CTests:
`native_moment_registry_schema`, `native_common_moment_graph_schema`,
`native_common_temporal_moment_graph_schema`.

### Continuous angular ambiguity and certificate accounting (offline E36/E37)

`tools/audit_native_angular_alias.py` constructs two explicit two-exposure
startup motions, using the unchanged native sensor errors, nonzero origins
and recorded TURN motion envelope. Exact gyro polynomials, outward continuous
integration and a separate general 3-D chassis calculation check common
raw/attitude/range/flow observations and even hypothetical uniform force
integrals. This is a synthetic information-limit witness, **not** a fit to the
retained walks or a proof about indefinite histories. No hardware is queried.

From repository root:

```bash
python3 hexapod-server/tools/audit_native_angular_alias.py --self-test
python3 hexapod-server/tools/audit_native_angular_alias.py
```

The full run emits JSON; `--motion-report PATH` intersects the declared bounds
with an existing E14 report, and `--step-us 10` provides a finer independent
enclosure check. The frozen candidate helper checksum must still match. New
CTests are `native_angular_alias_schema`, `native_angular_alias_certificate`
and the C++ `native_angular_alias` packet replay/containment test. The native
observer must retain both motions and cannot grant authority in this test.

`tools/audit_native_certificate_budget.py --self-test` checks exact signed
Lagrangian accounting and the redundant-finite-bound cancellation pitfall.
For a retained diagnostic, supply `--report PATH --report-sha256 SHA256`
(an E35 common-moment temporal pilot), `--sequence ID`, and the pilot's original
`--graph`, `--packets`, `--force-report`, `--motion-report`,
`--force-norm-report`. The optional HiGHS environment is required. All original
source/input guards must match. Instrumented and normal graph rows/domains
must be identical; each group sum must exactly reconstruct its certificate.
Both exposure-endpoint and current-state objectives are reported. Signed row
contributions are **not** physical noise variances or nonlinear feasibility
proofs, and cancellation is reported rather than hidden. This tool cannot
change runtime equations or admission. CTest: `native_certificate_budget_schema`.

`tools/audit_native_attitude_norm.py --self-test` (E38) checks necessary
supporting halfspaces of the **same** declared Cayley-error ball. Its
`--self-test-solver` additionally retains the independent changing-motion,
nonzero-error continuous-source checks. Retained pilots use the same explicit
arguments as the certificate-budget tool. Added rows do not lower the sensor
angle allowance or replace original domains/certificates. The script remains
offline; its outputs are not runtime evidence. CTest: `native_attitude_norm_schema`.

### Linked calibration/dynamics campaign: offline development tools

From repository root, with server tests configured:

```bash
cmake --build hexapod-server/build-tests --target export_native_contract -j2
hexapod-server/build-tests/export_native_contract --development-only
python3 hexapod-server/tools/audit_native_robot_feasibility.py --self-test
python3 hexapod-server/tools/audit_native_campaign_inventory.py --self-test
python3 hexapod-server/tools/audit_native_calibration_sensitivity.py --self-test
```

The compiled inventory reads the frozen expanded synthetic candidate directly;
it does not replace its small default motion bounds with retained-source
defaults. `audit_native_campaign_inventory.py` requires explicit `--contract`,
`--robot`, `--trace`, `--packets`, `--dependency` and `--graph` JSON paths.
It verifies source identity, records effective retained angular/acceleration
bounds and exposes missing full-body history and grouped dependence provenance.
This is not physical calibration, encoder evidence or an observer input.

`audit_native_robot_feasibility.py --model PATH --model-sha256 SHA256` uses
the optional HiGHS environment and an explicitly grounded export from
`hexapod-physics-sim/build/export_native_dynamics`. It searches instantaneous
nominal motor/contact allocations and independently checks original stored
coefficients and friction. Normal forces have no guessed upper cap. The
explicit sticking-mode inner friction diamond is sufficient for that mode's
numerical witness search, not an exclusion of other contact modes. Numerical
infeasibility is reported unresolved, never as a physical exclusion proof.
This does not check the E36 pose, complete history, tracking, power calibration
or real motor headroom. `--self-test --exporter PATH` adds ten malformed-model
checks without a solver. Model/servo experiment environment overrides reject.

`audit_native_calibration_sensitivity.py` requires `--report`,
`--report-sha256` (E35 parent), `--baseline` (matching E38/S0 pilot),
`--sequence`, `--graph`, `--packets`, `--force-report`, `--motion-report`,
`--force-norm-report` and `--source-closure`. It tests attitude base error at
1, 3/4, 1/2 and 1/4 of the original allowance, with every other error/motion
parameter unchanged. It rebuilds coupled angular hulls but retains original
conservative projections: this is a partial necessary-constraint sensitivity,
not a complete recalibration. Separate hypothetical analysis IDs 2300–2303
are not wire or runtime profiles. Source compatibility is checked before a
query can be scored; an incompatible source is retained as not scored.
`--self-test-solver` checks compatible zero/nonzero-error continuous sources and
explicitly rejects two incompatible source/hypothesis combinations. All tools
remain outside normal apps and workers and cannot grant control authority.

The sensitivity tool now accepts `--family attitude` (default), `imu-mount`
or `camera-mount`. Each changes only that one angular-error allowance at the
same four factors; nominal rotations, origins, reference error and motion
bounds stay fixed. The mount pilots use the guarded nominal-mount source,
including zero/nonzero attitude error challenges; they do not qualify
nonzero physical mounting error. Hypothetical analysis ID ranges are 2300,
2400 and 2500, not runtime or wire profiles. Original broad projections stay
in place: this is still partial sensitivity, not full recalculation.

`tools/audit_native_dynamics_window.py --window PATH --window-sha256 SHA256
--model-source-sha256 SHA256` checks explicit simulator-only articulated JSONL
from `hexapod-physics-sim/build/capture_native_dynamics_window`. Use
`--solve-impulses` with the optional NumPy environment to reconstruct a
numerical contact-impulse candidate. Truncated/reordered histories, false
physical encoder claims, bad matrices and inconsistent energy/work or
actuator envelopes reject. Missing retry substeps and unsupported contact
mapping remain explicitly unresolved. Neither a numerical solution nor a
numerical failure proves physical feasibility/exclusion. This tool does not
feed the observer or fill in missing E36 joint history.

`--self-test` uses only the standard library; `--self-test --capture PATH`
adds three simulated positive controls and 21 malformed-window checks, plus
tests that retries and unsupported contacts remain unresolved.

New server CTests: `native_contract_inventory`,
`native_robot_feasibility_schema`, `native_campaign_inventory_schema` and
`native_calibration_sensitivity_schema`, plus `native_dynamics_window_schema`.
The complete plan/progress ledger is
`docs/NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md` at repository root.

### Paired discrete-source and acquisition-product studies

These tools are software-only development paths, not estimator selectors.
From repository root:

```bash
python3 hexapod-server/tools/pair_native_dynamics_packets.py --self-test
python3 hexapod-server/tools/check_native_paired_source.py --self-test
python3 hexapod-server/tools/audit_native_acquisition_products.py --self-test
python3 hexapod-server/tests/test_native_partition_contract.py
```

The pairing generator requires explicit `--window` / `--window-sha256`,
`--contract` / `--contract-sha256` (compiled C1 inventory), and distinct NEW
`--packets`, `--exposures` and `--reference` paths. It pairs accepted
single-substep state history with a declared piecewise-SE(3), boundary-impulse
source. Point IMU values and uniform sensor-axis boxcar exposures stay separate.
The profile is deliberately not an E1/D2 native-admission profile; it cannot
be silently fed into that replay. Missing internal retry histories reject the
whole pairing; no difficult rows disappear. Point raw/attitude samples start
after 5 ms, with initial unavailability declared. The initial pose is not an
initial physical velocity measurement.

The independent checker takes `--window`, `--packets`, `--exposures`,
`--reference`, `--contract` and `--manifest` (JSON mapping of every absolute
input path to SHA256). Matrix basis conversion, distinct numerical quadrature,
sensor offsets, exposure delta-velocity identities, timing and payload
whitelists are checked without importing the generator during an audit.
Quadrature agreement is not a certified error bound. The reflected basis has
det(C)=-1: polar vectors use C, angular vectors det(C) C, rotations C R C^T.
`--self-test --capture PATH` adds the moving-support integration/corruption
tests; `--self-test --native-replay PATH` checks actual native-schema rejection.
Neither tool characterises the real sensor's bandwidth or grants admission.

The acquisition-product tool requires `--sensitivity` / `--sensitivity-sha256`
(a pinned C2 pilot), `--parent` (its E35 report), `--graph`, `--packets`,
`--force-report`, `--motion-report` and `--force-norm-report`. It reproduces
the factor-1 E38 baseline and records actual acquisition/component identities
and point-product residuals at all four LP extrema. These are heuristic
relaxation gaps, not measured noise variances. Integrated covariance moments
are not misclassified as products of means.

`--two-branch-pilot --target-acquisition N --target-axis 0|1|2` rebuilds
the same model over both closed halves of that shared coordinate. The union
retains both branches; an unresolved branch retains the original full outer
interval, never an empty set. Sensor errors and dynamics assumptions do not
change. The selected forward/turn pilots fail the 10% research-effort screen;
no broad branch expansion or runtime partition path is enabled.

New CTests: `native_paired_sensor_source`, `native_paired_source_checker`,
`native_paired_source_admission_rejection`, `native_acquisition_product_schema`
and `native_partition_coverage_contract`. The physics suite additionally has
`native_paired_source_roundtrip`. Optional solver-backed independent-source
checks use `test_native_partition_contract.py --solver`.

### Finite-acquisition contract and full-history witness seed

Offline only; no runtime, wire, hardware settings or authority changes.
From the repository root:

```sh
python3 hexapod-server/tools/native_acquisition_contract.py --self-test
python3 hexapod-server/tools/audit_native_finite_acquisition.py --self-test
python3 hexapod-server/tests/test_native_finite_acquisition.py
python3 hexapod-server/tools/audit_native_retained_velocity_witness.py --self-test
```

`native_acquisition_contract.py --contract PATH --contract-sha256 SHA`
strictly validates the test-local sidecar. It distinguishes one-sided regular
point values from uniform means/integrals and unknown response. Unknown/IIR
history and uncertain acquisition time remain represented but unavailable
for exact source evaluation. No measured bandwidth or physical admission is
inferred. An incomplete history is refused, not padded or shortened.

`audit_native_finite_acquisition.py` takes the same `--window`, `--packets`,
`--exposures`, `--reference`, `--contract` and `--manifest` pinned inputs as
the paired checker, plus a **new** `--output-dir`. The manifest maps every
absolute input path to SHA256. Output is five response declarations and a
report, each written without overwriting evidence. All kernel alternatives
are retained; the point-or-uniform output is a hypothetical response family,
not a claim that a single packet has two different measured values.
It separately checks nonlinear world-force transport, boundary impulses and
IMU lever-velocity changes. Numerical quadrature agreement is not physical
error certification. Source/exposure artifacts retain their original contracts.

`audit_native_retained_velocity_witness.py` requires `--export` (original
checked E12 motion export), `--trace` (original C5 source), `--packets`,
`--closure` (certified E12c source/flow report), `--policy` (unchanged native
gait policy), and `--manifest` pinning those five absolute paths to SHA256.
It checks the original implementation hashes and constructs both signs of a
constant world-velocity shift for each horizontal axis through the entire
retained history. Force/gyro/attitude/range and hypothetical force integrals
are invariant; a conservative analytic camera-depth bound pays the flow
change from the original remaining error budget. It reports an attainable
**lower** bound on pair separation, not an upper bound on ambiguity or a
general nonlinear optimizer. Full articulated feasibility is unresolved.

New CTests: `native_finite_acquisition_schema`,
`native_finite_acquisition_source`, `native_finite_acquisition_transport`,
`native_retained_velocity_witness_schema`. Evidence and next steps are in
[campaign §13](../docs/NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#13-finite-acquisition-and-original-history-witness-foundation--2026-11-02).

### Coupled angular/translation witness tools

Development only. No producer, protocol, control authority or physical sensor
setting is changed. From the repository root, after configuring server tests:

```sh
cmake --build hexapod-server/build-tests --target probe_native_angular_translation -j2
hexapod-server/build-tests/probe_native_angular_translation --self-test
python3 hexapod-server/tools/search_native_angular_translation.py --self-test
python3 hexapod-server/tests/test_native_angular_translation.py
```

`search_native_angular_translation.py` requires `--worker` (that executable),
`--witness` (the original full-history translation seed), `--graph` (E16),
`--parent` (E35), `--motion` (E14), `--closure` (E12c source/flow proof),
`--position` (the original checked component-acceleration proof), `--policy`,
`--packets` and `--trace`. `--manifest` pins those nine original absolute
paths to SHA256; `--output-dir` must be new. Select an original `--sequence`,
`--axis 0|1` and bounded `--budget 32..2048` (default 160).

The default restricted family couples C2 angular controls with integrated
IMU-origin force and rigid sensor offsets. Both signs and every arrived
original observation remain in the screen. `--tail-only` restricts trials
to the unobserved 2 ms tail; mutually exclusive `--endpoint-only` varies
pre-acquisition shape with no new tail acceleration/rate excitation. Neither
changes the original query time or removes explanations from fusion.
All proposals, including numerical failures/domain refusals, are recorded.
The worker binary carries compiled source/header hashes; stale binaries and
changed original limits/context are rejected.

`check_native_angular_translation.py --report PATH --report-sha256 SHA
--export ORIGINAL_E12_MOTION --export-sha256 SHA` independently reconstructs
the source, uses explicit matrices and different quaternion derivatives, and
replays with 25 µs RK4/Simpson integration. It does not import worker/search
equations. Agreement and sampled-bound passes are not all-time certificates.

`certify_native_angular_tail.py` takes the same four arguments. It supports
only candidates identical to the source through the latest acquisition and
refuses general candidates. Exact rational polynomials, bounded trig series
and outward interval integration check every tail time against the unchanged
limits. Trial parameter scales are recorded; thresholds are never loosened.
This is a restricted sensor-level certificate conditional on the original
synthetic source, not an articulated-robot or control qualification.

New CTests: `native_angular_translation_worker`,
`native_angular_translation_search_schema` and
`native_angular_translation_independent`. Findings, rejected numerical
candidates, exact scope and next steps are recorded in
[campaign §14](../docs/NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#14-coupled-angulartranslation-search-and-certified-prediction-tail--2026-11-02).

### Historical-conditioning development study

This is an offline persistent-factor experiment, not an extension of sensor
freshness and not a runtime estimator. It retains past equations at their
original acquisition/evaluation times, joins only identical-time physical
states, and separately requires a fresh current factor. Every original packet
must have arrived before that factor's original evaluation. Fault/epoch
recovery and marginalized priors are unsupported and refused.

From the repository root:

```sh
python3 hexapod-server/tests/test_native_historical_conditioning.py
# Optional analysis environment with numpy and highspy:
python3 hexapod-server/tests/test_native_historical_conditioning.py --solver-challenge
```

`audit_native_historical_conditioning.py` requires `--sensitivity` (a pinned C2
factor-1 baseline), `--sensitivity-sha256`, `--sequence`, `--parent` (E35),
`--graph` (E16), `--packets`, `--force-report` (E24), `--motion-report` (E14)
and `--force-norm-report` (E28). `--depths 2 3 4 6` is the default; the bounded
offline limit is eight contiguous exposures. All original errors stay fixed.
The tool first requires byte-for-value identical two-exposure LP equations
and exactly reproduced E38 bounds. Additional-history results are conditional
outer bounds of the stored relaxation, not nonlinear feasibility or control
qualification. A numerical failure retains the previous valid outer interval.
There is no automatic runtime selection or hidden freshness-policy change.

CTest: `native_historical_conditioning_contract`. The optional solver challenge
also fixes independent closed-form nodal values, moments and nonzero attitude
errors over three and six exposures, without passing truth to an observer.

`audit_native_gyro_span_closure.py` is a complementary offline closure study.
It adds the existing general quaternion/gyro relation across nonadjacent
original acquisitions, using the same physical angular variables and integral
means. Those sums are not new independent observations. Every original
equation and error bound remains. Required flags: `--history-report`,
`--history-report-sha256`, `--depth 2|8`, `--parent`, `--graph`, `--packets`,
`--force-report`, `--motion-report` and `--force-norm-report`. The history report
must pin those exact original inputs and reproduce the frozen baseline.

```sh
python3 hexapod-server/tests/test_native_gyro_span_closure.py
# Optional analysis environment with numpy and highspy:
python3 hexapod-server/tests/test_native_gyro_span_closure.py --solver-challenge
```

CTest: `native_gyro_span_closure_contract`. The 10% improvement screen is an
offline research-effort stop rule, not a changed fusion qualification gate.

### Pre-acquisition error-function witness study

Offline only. The original angular worker and its proofs remain frozen.
`probe_native_preacquisition_errors` adds nonzero acquisition angular rates
and continuous sensor-frame force perturbations. Every original 5 ms force
integral is preserved by an exact polynomial identity even though point-force
errors may be nonzero. Both signs and all arrived original packets remain
constraints. Calibration/bias are nominal within this candidate family;
unsearched alternatives are not removed from fusion.

From the repository root:

```sh
cmake --build hexapod-server/build-tests --target probe_native_preacquisition_errors -j2
hexapod-server/build-tests/probe_native_preacquisition_errors --self-test
python3 hexapod-server/tests/test_native_preacquisition_errors.py
```

`search_native_preacquisition_errors.py` requires the same nine pinned inputs
as the original angular search: `--witness`, `--graph`, `--parent`, `--motion`,
`--closure`, `--policy`, `--packets`, `--trace` and `--position`; also
`--manifest`, `--worker`, `--output-dir`, `--sequence` and `--axis 0|1`.
The output directory must be new. The default `--budget 192` counts search
evaluations, followed by exactly three finer/ablation evaluations.

The objective is latest-acquisition horizontal velocity separation, not tail
excitation. The original 2 ms query time is retained; the existing endpoint
angular rate extends linearly, without added tail acceleration or rate change.
The coordinate screen searches one horizontal sensor-force direction; that is
a computational restriction, not a claim that other directions are impossible.

`--coupled-flow-proposals` permits four grouped force-pulse corrections fitted
to the signed residuals of both original flows and both trajectory signs.
It uses both horizontal force directions. Every Jacobian probe and correction
counts against `--budget` (maximum 512). The least-squares fit is only a
proposal: the complete unchanged worker screen decides acceptance. An optional
`--seed-report` requires `--seed-report-sha256` and matching guarded context.
No singular fit or failed candidate excludes a physical explanation.

`check_native_preacquisition_errors.py --report PATH --report-sha256 SHA
--export ORIGINAL_E12_MOTION --export-sha256 SHA` independently replays using
expanded force polynomials, different quaternion derivatives and 25 µs
RK4/Simpson integration. It checks exact zero-integral identities separately.
Numerical agreement and sampled-limit passes are not all-time or robot
feasibility certificates.

CTests: `native_preacquisition_errors_worker` and
`native_preacquisition_errors_contract`.

### Committed retry journals and separate sensor pairing

The simulator's `capture_native_dynamics_window` supports the explicit
`--accepted-substeps` flag (see the physics component README). The resulting
schema 3 is not an original native-source replay. From the repository root:

```sh
python3 hexapod-server/tests/test_native_accepted_substeps.py
python3 hexapod-server/tools/audit_native_accepted_substeps.py \
  --window JOURNAL.jsonl --window-sha256 SHA256
```

`pair_native_committed_substeps.py` requires `--window`, `--window-sha256`,
`--contract`, `--contract-sha256`, and three distinct new output paths:
`--packets`, `--exposures`, `--reference`. It pairs only chains proven to use
one full-duration accepted substep per outer step. Real half-step journals
remain inspectable but are refused by this first uniform-cadence pairing
implementation. Missing or held histories are never filled, dropped or
retimed. Point-force samples and impulse-inclusive boxcar exposures differ.

`check_native_committed_pairing.py` independently checks those artifacts.
It requires `--window`, `--packets`, `--exposures`, `--reference`,
`--contract` and `--manifest` (absolute input paths mapped to SHA256).
Explicit matrices and separate quadrature check the same declared discrete
trajectory. This does not establish a smooth physical IMU response,
model-discrepancy bound or control authority. Original replay rejects the
new packet kind.

CTest: `native_accepted_substeps_contract`. Physics tests additionally run
`native_accepted_substep_journal` and
`native_committed_substep_pairing_roundtrip`.

### Conditional whole-body mechanics and shared uncertainty

From the repository root, with an explicitly captured schema-3 journal:

```sh
source scripts/lib/pinocchio_env.sh
hexapod-physics-sim/build/export_native_dynamics --development-only > MODEL.json
python3 hexapod-server/tools/audit_native_committed_mechanics.py \
  --window JOURNAL.jsonl --window-sha256 JOURNAL_SHA256 \
  --model MODEL.json --model-sha256 MODEL_SHA256
python3 hexapod-server/tools/study_native_committed_uncertainty.py \
  --window JOURNAL.jsonl --window-sha256 JOURNAL_SHA256 \
  --model MODEL.json --model-sha256 MODEL_SHA256
```

The auditor joins actual persistent contact IDs, body/wire bindings, points,
normals and final impulses. It independently checks the generalized impulse
equation and net world-frame force/moment, incoming-speed motor envelope and
the recorded energy/work ledger. It does not fit contact forces. Only proven
uniform full-duration accepted steps are supported; missing, held, split or
unrepresented contacts cannot become a partial positive result.

Without a contract, physical uncertainty is **unavailable**, not zero.
Optional `--contract PATH --contract-sha256 SHA256` accepts this exact shape:

```json
{
  "schema_version": 1,
  "kind": "synthetic_conditional_dynamics_uncertainty_not_physical_bounds",
  "physical_bounds_available": false,
  "torque_scale": [0.98, 1.02],
  "impulse_scale": [0.98, 1.02],
  "bounds": {
    "velocity_component_error": 0.0,
    "free_acceleration_component_error": 0.0,
    "inverse_mass_entry_error": 0.0,
    "jacobian_entry_error": 0.0,
    "contact_frame_entry_error": 0.0,
    "torque_component_error_nm": 0.0,
    "contact_impulse_component_error_ns": 0.0,
    "unmodelled_acceleration_component_bound": 0.0,
    "numerical_velocity_residual": 1e-10
  }
}
```

This is a **synthetic diagnostic example, not a physical error budget**.
The two dimensionless scale factors are shared over the entire history, never
reseeded per step. Other budgets form conservative componentwise product-error
boxes. Generalized linear/angular components and mass/Jacobian entries have
different native units: each scalar applies to every entry in that entry's
own LOCAL-tangent units, not a common Euclidean physical norm. Frame errors
are dimensionless; torque errors affect only the 18 actuated coordinates;
contact impulse errors are in Ns. Pose/joint uncertainty must already be
accounted for in the declared coefficient/free-acceleration budgets; no such
physical bounds are currently justified. Numerical residual is a separate
stored-equation tolerance, not extra sensor noise.

An exact binary-rational polygon intersection retains the shared scales. A
nonempty outer relaxation is not a realizable nonlinear trajectory, and an
empty synthetic case cannot exclude a physical explanation with unknown
state/model errors. Contact switches do not measure impulses, command echoes
do not measure joint state, and rail current does not measure joint torque.
Energy defects are discrete-integrator diagnostics, not a new physical power
bound. The study's injected calibration/disturbance cases are equation
selectivity controls, not newly integrated motions or sensor witnesses.

CTests: `native_committed_mechanics_contract` and the physics
`native_committed_mechanics_roundtrip` (four actual simulator scenarios).

### Combined retained-history / hypothetical attitude-accuracy pilot

`tools/audit_native_calibrated_history.py` takes explicit `--history`,
`--history-sha256`, `--sensitivity`, `--parent`, `--graph`, `--packets`,
`--force-report`, `--motion-report`, `--force-norm-report`, `--source-closure`
and `--sequence` inputs. Run it using the same optional HiGHS-capable Python
environment as the original historical-conditioning pilot. All input/source
bindings are checked, including the prior certified eight-exposure interval
and the unchanged source's compatibility proof.

Only half/quarter base attitude-error hypotheses are tested. All other error
allowances, geometry, packet values, original admission times and current query
time stay fixed. The original broad projections remain necessary outer bounds.
Incompatible sources are not scored; numerical failure retains the broader
valid interval. These are changed-contract offline comparisons, not a sensor
calibration implementation or a solution of the original uncertainty contract.

CTest: `native_calibrated_history_contract`. Optional analytical solver check:
`python hexapod-server/tests/test_native_calibrated_history.py --solver-challenge`
from the repository root using that same HiGHS-capable environment.

After solving, `check_native_calibrated_history.py` independently checks exact
current fixed-local polynomial-source velocity containment without an epsilon. Supply
`--report`, `--export` (verified original E12 motion export), `--trace` and
`--source-closure`, each with its corresponding `-sha256` argument. It checks
the source payload/integrity, report input bindings and exact fixed-frame
position derivative. Truth is read only by this after-the-solve checker;
it is never supplied to the graph or used to choose a hypothesis.

The checker's **schema 2** correction targets the gravity-aligned fixed local
frame, matching the production scorer. The earlier development checker
incorrectly rotated this reference into instantaneous robot body axes. Its
body-axis math utilities remain available for explicitly body-axis work, but
are not the local-velocity containment target. Old artifacts are preserved;
the selected C3 cases have been rechecked in the correct frame. No estimator,
production scorer or frozen qualification helper was changed by this repair.

### Same-contract angular/force dependency pilots

These analysis-only tools use the same pinned eight-exposure inputs and
original receipt/query times. From the repository root, use the optional
HiGHS-capable Python environment:

```sh
python hexapod-server/tools/audit_native_projected_products.py \
  --history HISTORY.json --history-sha256 HISTORY_SHA256 --sequence SEQUENCE \
  --parent E35.json --graph E16.jsonl --packets PACKETS.jsonl \
  --force-report FORCE.json --motion-report MOTION.json \
  --force-norm-report FORCE_NORM.json --source-closure CLOSURE.json
```

The following entrypoints accept those same arguments:

- `audit_native_projected_products.py`: joint directional McCormick bounds
  on existing products sharing the **same** attitude-error ball.
- `audit_native_two_sided_force.py`: right-anchored and symmetric endpoint
  force-transport bounds, preserving arbitrary within-cell force covariance.
- `audit_native_gyro_norms.py`: support halfspaces for the **same** declared
  angular-rate and angular-acceleration norm balls, rather than treating their
  axes independently.
- `audit_native_combined_dependencies.py`: one explicit conjunction of those
  three already-tested kernels; no automatic fallback or runtime selection.

The products, gyro and combined tools accept `--directions pairs|mixed`;
`pairs` is the bounded default. Optional `--calibrated-history PATH
--calibrated-history-sha256 SHA256` selects the separately scored hypothetical
quarter-attitude-error context. Without it, original error allowances apply.
This option does not alter production sensor accuracy assumptions.

Each pilot verifies original source bindings, reproduces the pinned baseline
exactly and retains all old equations/variable boxes. Added inequalities are
necessary bounds, not nonlinear feasibility certificates. Numerical failure
retains the prior valid interval. Scoped recorder/kernel adapters are restored
on exceptions and are **single-process, single-thread offline tools**, not
server integrations. Shared workflow code does not imply shared solver modes
or conceal a different kernel; result kinds and settings identify each method.

`check_native_dependency_bounds.py` independently checks the new pilots and
the prior calibrated-history reports against exact **fixed-local** reference
velocity. Give `--report`, `--export`, `--trace`, `--source-closure` and each
corresponding `-sha256` argument. Truth is read only after solving. A narrow
interval containing only body-axis velocity is rejected by frame-sensitive
nonzero-translation regressions.

CTests: `native_projected_products_contract`, `native_two_sided_force_contract`,
`native_gyro_norms_contract`, `native_dependency_bounds_frame_contract`.
Their test scripts provide optional `--solver-challenge` runs in the
HiGHS-capable environment; the dependency-frame test uses
`--combined-solver-challenge` for the conjunction's analytical source controls.

### Joint finite-scalar moment pilot (offline only)

`tools/audit_native_shared_moments.py` accepts the same pinned-history arguments
as the dependency pilots, plus required `--extrema-json NEW_PATH` and optional
`--moment-blocks 1..8` (default 8), `--moment-rounds 0..2` (default 2).
Use the same optional HiGHS/numpy environment, from the repository root.
`--calibrated-history` remains an explicitly hypothetical changed contract;
without it, the original error allowances are used.

The tool retains the three-kernel conjunction, appends small shared moment
blocks, and proposes a bounded number of necessary PSD supporting planes.
It certifies bounds of the stored finite outer relaxation, **not an SDP
solution, rank-one solution, or physical history**. Existing equations/boxes
and within-exposure covariance semantics are preserved. A failed solve keeps
the broader prior bound. No observer, control or production mode is selected.

The explicit extrema artifact records the guarded original graph, acquisition
and point-product identities, normalized moment bindings, all four numerical
LP extrema and separation diagnostics. It refuses to overwrite existing files.
The saved numerical vectors are relaxed candidates, never source truth.

After solving, run `tools/check_native_shared_moments.py` with the same
`--report`, `--export`, `--trace`, `--source-closure` and corresponding
`-sha256` arguments as the dependency checker, plus `--extrema PATH
--extrema-sha256 SHA256`. It validates the bundle and checks exact fixed-local
source containment without a tolerance or frame rotation.

`tools/inspect_native_relaxed_extrema.py --extrema PATH --extrema-sha256 SHA256`
uses that guarded artifact for a numerical point-product, angle-ball and
moment-rank/PSD discrepancy census (numpy required). Nonzero gaps describe
relaxation looseness at saved numerical candidates; neither their presence
nor a failed local search proves that no physical explanation exists.

CTest: `native_shared_moments_contract` (no numerical packages required).
Optional continuous-source analytic controls, using the HiGHS-capable Python:
`python hexapod-server/tests/test_native_shared_moments.py --solver-challenge`.

### Optional direct-PSD comparison

`tools/audit_native_shared_moments_conic.py` accepts the same explicit pinned
history and extrema arguments, plus `--frozen-moment-bundle PATH
--frozen-moment-bundle-sha256 SHA256`. It uses the **same** eight selected
moment blocks from that prior pilot, with no linear separation rounds.
Inputs, sequence, accuracy context and block selection must match the frozen
pilot. Use a separate analysis Python environment with `clarabel==0.11.1`,
`highspy==1.15.1`, numpy and scipy. These are not server dependencies.

The offline oracle requests complete PSD cones with a 100-iteration / 30-second
solver budget per objective and one thread. Numerical status is diagnostic;
accepted outer bounds come from exact rational finite-box/Gram certificates.
The extrema artifact includes complete stored rows and all four certificates.
Use `tools/check_native_shared_moment_conic.py` with the same guarded check
arguments as the finite pilot, including `--extrema` and its SHA256. It
independently replays certificates without any numerical solver and checks
fixed-local exact-source containment afterward.

CTest: `native_shared_moment_conic_contract` (standard library only).
Optional PSD optimum plus zero/nonzero continuous-source controls:
`python hexapod-server/tests/test_native_shared_moment_conic.py --solver-challenge`.
This is neither a production estimator integration nor a control-admission path.

### Truth-free continuous retained-history construction

Run from the repository root in the optional numpy/scipy analysis environment:

```sh
python hexapod-server/tools/construct_native_retained_history.py \
  --bundle EXTREMA.json --bundle-sha256 BUNDLE_SHA \
  --graph E16.jsonl --graph-sha256 GRAPH_SHA \
  --packets PACKETS.jsonl --packets-sha256 PACKETS_SHA \
  --force-report FORCE.json --force-report-sha256 FORCE_SHA \
  --parent E35.json --parent-sha256 PARENT_SHA \
  --policy docs/testing-baselines/gates/native-gait-observer-development-v2.json \
  --policy-sha256 POLICY_SHA --output-dir NEW_DIRECTORY --fit-call-budget 384
```

It constructs one C2 position/normalized-quaternion history using sensor data,
not a reference motion curve. All eight exposures, immutable support identities,
older sonar supports, the original query and hypothetical force integrals stay
represented. Shared calibration/bias are nominal **only within this restricted
construction family**; no alternative explanation is removed from the model.
The budget counts residual calls including finite-difference Jacobians (64–512).
Numerical fitting is not acceptance; the output remains unvalidated.

1. `check_native_constructed_history.py --candidate PATH --candidate-sha256 SHA
   --panel-depth 4` produces an independent interval audit. Depth 1–5 bounds
   computation, not physical errors. It uses exact C2 endpoint identities,
   Bernstein all-time bounds and Gauss fourth-derivative remainders, not sampled
   peaks. It does not import the numerical constructor or a truth trajectory.
2. `verify_native_constructed_history.py --candidate PATH --candidate-sha256 SHA
   --interval-report REPORT --interval-report-sha256 REPORT_SHA` also binds that
   audit to the exact frozen sequence, geometry, error context and all eight
   factors. Check `all_selected_constraints_validated`, not just the exit code:
   a completed audit can correctly report an uncertified candidate.

`search_native_constructed_pair.py` takes the guarded `--candidate` plus new
`--output-dir` and `--call-budget-per-sign` (64–384, default 256). Its two local
X-extrema searches only propose histories; failure is neither uniqueness nor a
whole-model velocity bound. Validate each resulting candidate separately.

`blend_native_constructed_history.py` accepts guarded `--anchor` and `--candidate`,
an explicit `--fraction` strictly between 0 and 1, and a new `--output`. It
reconstructs one parameter-interpolated proposal; it does not assume feasibility
is convex or repair observations. The new candidate needs both checks again.

CTest: `native_constructed_history_contract` (standard library only).
`native_ground_footprint_contract` separately tests exact rational ground-ray,
camera-flow and weighted-force identities for a future whole-window bound.
Those identities alone do not supply measurement-error/integration bounds or
an estimator. Earlier-epoch extension and whole-body physical feasibility remain
unproved, and no tool here grants control authority.

### Whole-window ground-footprint bound (offline development only)

From the repository root, `python3 hexapod-server/tools/audit_native_whole_window.py`
takes `--bundle` / `--bundle-sha256`, `--prior-report` / `--prior-sha256`, and
the frozen `--graph`, `--packets`, `--force-report`, `--parent`, `--policy`,
`--motion-report` and `--force-norm-report`. The bundle binds those inputs;
the prior must be the report for that exact bundle, query and error context.
JSON goes to stdout. No optional numerical library is required.

The tool bounds weighted image integrals and rotated force increments with
explicit within-cell covariance/variation allowances, and uses the same body
acceleration cap and unchanged query tail. All calibration explanations remain
represented by necessary outer enclosures; no constructed/reference trajectory
is read. It intersects a valid result with the certified prior, or retains that
prior on an unresolved domain. Check `status`, not only exit status. An improved
development bound still cannot grant uncertainty/control qualification.

`python3 hexapod-server/tools/check_native_whole_window.py --report REPORT
--report-sha256 SHA` deterministically replays the rational-checked interval
operations. An optional **post-solve** exact-source check additionally requires
all of `--export`, `--trace`, `--source-closure` and their corresponding
`--…-sha256` arguments. Source motion is not a bound-construction input. The
prior's frozen certificate is inherited, not replaced by this interval replay.

CTest `native_whole_window_contract` has standard-library analytic controls and
failure/authority guards. Results, limitations and the next shared-graph
direction are in campaign §28; production/runtime dependencies are unchanged.

### Shared-state footprint closure (offline development only)

From the repository root, run
`/path/to/analysis-python hexapod-server/tools/audit_native_shared_footprint.py
--prior-report WHOLE_WINDOW_REPORT --prior-sha256 SHA --bundle-output NEW_FILE`.
The prior must be a guarded §28 whole-window report. The existing optional
analysis environment needs `highspy`, NumPy, SciPy and Clarabel; no dependency
is added to the server. JSON goes to stdout. The bundle destination must not
exist. `--build-only` verifies/export bindings but does not score a bound.

The baseline boxes/rows must reproduce exactly. A new equation reuses original
body integrals and acquisition-error variables, with common calibration and
range variables plus explicit nonlinear/time-variation remainders. The existing
eight PSD blocks remain; no new sensor observations or tighter error assumption
are silently added. `--link-point-depth` is a separate necessary-equation
experiment that showed no meaningful improvement and stays off by default.

`check_native_shared_footprint.py --report REPORT --report-sha256 SHA` rebuilds
all bindings/equations and replays the exact rational Gram certificates. It
needs the graph assembly environment but invokes no numerical solve. Optional
post-solve source checks use `--export`, `--trace`, `--source-closure` and all
three corresponding `--…-sha256` flags. Inherited prior certificates remain
frozen evidence, not a new control-admission mechanism.

`control_native_shared_footprint.py` takes the same audit arguments to run the
identical-input full-PSD baseline without new closure equations; prefix its
checker arguments with `--check` for replay. This diagnostic control does not
change the production solver or enable motion.

CTest `native_shared_footprint_contract` runs standard-library analytic and
identity guards. Campaign §29 records the two turning cases and limitations.

`audit_native_cell_footprint.py` takes the same arguments (and `--check` for
replay) for the additional existing-cell experiment. It retains the coarse
shared equations, equates their calibration identities, and constrains sums of
unknown cell image integrals using only the original 20 ms observations. It
adds no readings. This larger relaxation showed no meaningful gain and is not
the selected useful method; do not enable the stopped depth-link flag with it.
CTest `native_cell_footprint_contract` covers exact time-variation factors,
missing-moment refusal and safe scoped-hook restoration. Campaign §§30–31
record the stop decision and next component-wise envelope direction.

### Component image-rate envelope (offline development only)

From the repository root, `audit_native_component_image_rate.py` in
`hexapod-server/tools/` takes the shared audit's `--prior-report`,
`--prior-sha256`, and `--bundle-output`, plus `--conditioning-report` and
`--conditioning-sha256` for the matching useful shared-core report. Use the
same optional analysis Python environment. The inherited graph and all four
exact Gram certificates are replayed **before** its current interval is used
to derive necessary past-velocity bounds. Original two-millisecond query-tail,
receipt and sensor-error allowances remain unchanged.

The envelope combines camera lever and spin coefficients before bounding,
retains vertical motion through the sonar derivative, and expands every gyro
point observation over the whole time cell using the original acceleration
cap. Its one-millisecond interval subdivisions add no graph variables or
sensor readings. Calibration/mount uncertainty is not fitted away. Stopped
depth links are rejected.

Prefix the same tool with `--check`, supply both conditioning arguments and
`--report REPORT --report-sha256 SHA` to rebuild and replay the new result.
Optional post-solve exact-source checks use the same three guarded inputs as
the shared checker. No numerical solve is invoked by the checker. All prior,
conditioning, artifact and source checksums must still match; existing evidence
files are never overwritten. A failed derivation produces no admission; an
unresolved solve retains the stronger inherited certified interval.

CTest `native_component_image_rate_contract` runs standard-library exact
identity, nonzero-heading/tilt/vertical, uncertain-mount, whole-cell gyro and
nonzero covariance controls. This remains an offline bound experiment, not a
production estimator, sensor-accuracy claim or control authorization.

### Sensor-conditioned coefficient change (offline development only)

From the repository root, the optional analysis Python can run
`hexapod-server/tools/audit_native_coefficient_change.py --component-prior
COMPONENT_REPORT --component-prior-sha256 SHA --prior-report WHOLE_WINDOW_REPORT
--prior-sha256 SHA --bundle-output NEW_FILE`. The component prior must be the
matching guarded §32 report; its inherited shared-core identity is inferred,
not silently chosen. Both inherited graphs/certificates are replayed before
using the stronger certified interval for necessary backward conditioning.

Prefix the same tool with `--check`, retaining the component-prior arguments
and supplying `--report REPORT --report-sha256 SHA` instead of the audit's
whole-window/bundle arguments, to independently rebuild and replay the result.
The optional three post-solve source inputs/checksums are unchanged. The checker
does not run a numerical solver. Existing source-bound tools are byte-stable.

This continuation derives `K(t)-K(exposure_midpoint)` from actual quaternion
supports, exact product/quotient differences and genuinely fixed mounts/origins.
It never cancels independent attitude-reading errors. It integrates the smaller
of the sensor-conditioned difference and the original Lipschitz allowance,
with explicit within-cell covariance and image-rate bounds. Only the two NEW
coarse closure bounds are tightened; baseline equations, state variables,
calibration variables, sensor errors, query tail and PSD blocks are unchanged.
No graph grid or sensor readings are added. An unresolved solve retains the
stronger component-prior interval; nothing here can grant control admission.

CTest `native_coefficient_change_contract` covers exact difference identities,
clipped time integrals, shared unknown calibration, independent point errors,
nonzero heading/tilt, non-acquisition times and restoration of scoped hooks.

### Signed gyro rotation transport (offline development only)

From the repository root, use the optional analysis Python with
`hexapod-server/tools/audit_native_signed_rotation.py --coefficient-prior
COEFFICIENT_REPORT --coefficient-prior-sha256 SHA --prior-report
WHOLE_WINDOW_REPORT --prior-sha256 SHA --bundle-output NEW_FILE`.
The prior must be the guarded §33 coefficient-change stage. Earlier component
and shared-core identities are inferred and replayed before its stronger
certified current interval is used. An unresolved solve retains that interval.

For replay, retain the coefficient-prior flags and add `--check --report REPORT
--report-sha256 SHA`, omitting the audit's whole-window/bundle flags. The same
three optional guarded post-solve source inputs remain supported. Replay runs
no numerical solver; existing frozen helper sources are unchanged.

The necessary relation integrates `R_sensor * skew(omega_sensor)` throughout
each interval. Point gyro errors and the original angular-acceleration norm
bound expand readings over the entire cell; no angular jerk or constant-rate
assumption is introduced. Direct interval sums preserve signed changes without
subtracting independent cumulative prefixes, and an explicit derivative-bound
tail retains uncertainty in the target time. The sensor-frame rate is not
transformed into body axes a second time. Fixed calibration uncertainty and
independent point-attitude errors remain in the paired geometry. The 500 µs
integration partition adds no graph states or sensor readings.

CTest `native_signed_rotation_contract` exercises exact noncommuting
heading/tilt derivatives, reverse time, uncertain tails, sensor-frame rates,
direct sums, unknown calibration, retained-window guards and hook restoration.
This is an offline necessary-bound study, not runtime/control qualification.

### Frozen numerical assignment audit (post-bound diagnostics only)

From the repository root, use the optional analysis Python with
`hexapod-server/tools/export_native_bound_assignment.py --report SIGNED_REPORT
--report-sha256 SHA --output NEW_FILE --axis y --sense max`.
It checks the report/artifact/source hashes and exact stored-row digest, then
solves only the selected objective of that frozen numeric relaxation. It
exports the full proposal, original state bindings, named body/IMU/gyro nodes,
shared calibration norm checks and finite-point product mismatch diagnostics.

This does **not** rebuild the full sensor model or validate a continuous
trajectory. Numerical row feasibility and a solver success are not physical
feasibility. A norm violation describes this proposal, not every optimum or an
actual sensor defect. No returned bound is promoted. The output must not exist;
the tool neither reads source motion for fitting nor sends hardware commands.
CTest `native_bound_assignment_contract` covers norm-ball versus coordinate-cube
semantics, exact expression origins and stored-row checksum refusal.

### Shared two-endpoint force transport (offline development only)

Use the optional analysis Python with
`hexapod-server/tools/audit_native_force_transport.py --signed-prior
SIGNED_REPORT --signed-prior-sha256 SHA --prior-report WHOLE_WINDOW_REPORT
--prior-sha256 SHA --bundle-output NEW_FILE`. Add `--build-only` for an
unscored assembly/proposal audit. Optionally provide `--diagnostic-proposal
PROPOSAL --diagnostic-proposal-sha256 SHA` to check the checksum-bound §35
numeric assignment against the new rows. Retain these same optional proposal
arguments when replaying its resulting report.

For independent reconstruction and exact certificate replay, retain the
signed-prior flags and use `--check --report REPORT --report-sha256 SHA`,
omitting the audit's whole-window/bundle flags. The inherited coefficient,
component and signed-rotation proofs are replayed, not treated as solver
successes. The existing three guarded post-solve source-check inputs remain
supported. Output files must not exist; source-bound earlier tools are unchanged.

For each original 5 ms force interval, the new rows constrain the SAME
absolute IMU velocity difference using the average of the two true endpoint
sensor rotations. Both original acquisition-error vectors remain shared with
the force, lever and camera graph. The unknown force/rotation covariance is
bounded by `B*h*norm(row(Rb-Ra))/4`; signed gyro transport bounds that row
change, intersected with `W*h`. The rotation interpolation defect adds
`(alpha+W^2)*B*h^3/12`, plus the original force-integral and bias errors and
the outward affine-Cayley remainder. No endpoint/mean force is substituted
for a continuous signal, and agreeing endpoint rotations do not remove the
interpolation defect. Horizontal gravity is zero in the fixed local frame.
The inherited combined graph already includes two-endpoint transport with
the general `W*B*h^2/4` covariance bound. This continuation is specifically a
signed, coordinate-wise tightening of that existing bound, not a claim that
two-sided transport was previously absent.

The continuation adds no state variables, cones, readings or tighter sensor
errors. All frozen signed-stage equations must reproduce exactly before rows
are appended. A violated numeric proposal is not proof that every optimum is
unphysical, nor a nonlinear trajectory exclusion certificate. Results remain
offline necessary bounds, never runtime/control qualification; retain the
separately certified signed prior if this continuation is unresolved.

CTest `native_force_transport_contract` covers covariance, interpolation,
units/cadence, signed component bounds, absolute-state origins, shared endpoint
variables, duplicate/retimed intervals and exact numeric-point diagnostics.

### Per-original-exposure footprint closure (offline development only)

Use the optional analysis Python with
`hexapod-server/tools/audit_native_exposure_closure.py --force-prior
FORCE_REPORT --force-prior-sha256 SHA --bundle-output NEW_FILE`.
It infers and replays the complete prior chain, captures the final rebuilt
model and its actual shared geometry, then appends the individual displacement
identity for each of the eight ORIGINAL image exposures. The whole-window
closure and every earlier row remain. Only missing original-exposure boundary
ray-length unknowns are introduced; no sensor readings or finer time grid.

Replay with the same force-prior arguments and `--check --report REPORT
--report-sha256 SHA`, omitting `--bundle-output`. Replay reconstructs all new
equations and independently verifies the exact four Gram certificates without
running a numerical solver. Both modes reject changed source context, geometry,
query, prior, rows, cones or metadata. Unresolved solves retain the strongest
proved force-prior interval, with no control admission.

Each row uses original absolute body-velocity integrals, `H(b)-H(a)`, the same
unknown calibration and boundary ray lengths, the original measured image
integral and the already-replayed signed within-exposure covariance allowance.
An interval integral is never replaced by a midpoint observation. Exact endpoint
geometry is reused between adjacent exposures, not fitted independently. These
offline necessary bounds do not prove a nonlinear history or hardware readiness.
CTest `native_exposure_closure_contract` covers original factor identities,
absolute-state origins, nonzero covariance at zero measured flow, crossed or
missing support/proof data, and restoration of all rebuild-capture hooks.

### Axis-selectable continuous-history proposals (offline only)

Use the optional analysis Python with
`hexapod-server/tools/search_native_constructed_velocity.py --candidate
CANDIDATE --candidate-sha256 SHA --axis y --output-dir NEW_DIRECTORY`.
The seed must be a guarded 31-parameter retained-history construction.
`--call-budget-per-sign` is bounded to 64–384 (default 256), and
`--proposal-residual-margin` defaults to 0.9. This guides the optimizer toward
an interior fit; a budget-limited search can retain an intermediate proposal
above 0.9 but only at or below the ORIGINAL numeric screen of 1. Independent
validation is still mandatory. It does not change the full model or discard
explanations outside this construction family. The prior frozen X-only search
implementation remains unchanged.

Each objective produces a candidate and a machine-readable bounded-search
report. All eight flow factors and original sonar observations remain. Shared
calibration/bias are nominal only in this deliberately restricted family.
Neither convergence, failure, a small pair separation nor a passing sampled
residual proves whole-model feasibility, exclusion, uniqueness or a global
velocity bound. For every retained proposal, run the existing independent
`check_native_constructed_history.py`, then bind its interval report to the
frozen contract with `verify_native_constructed_history.py` before calling the
curve valid. Earlier-epoch extension and physical robot qualification remain
separate. No production estimator selects these tools or their output.

CTest `native_constructed_velocity_contract` checks the selected axis/sign,
unchanged observation-screen limit and objective-domain refusal.

### Measured-integral covariance conditioning (offline helper)

`tools/support/native_integral_conditioning.py` bounds a weighted continuous
integral using its original measured unweighted integral. For every scalar
`lambda`, `integral k*f = lambda*integral f + integral (k-lambda)*f`.
Whole-cell coefficient/value intervals and the unchanged measured integral
give a necessary bound for any explicit multiplier. The helper searches a
finite set of one-dimensional dual breakpoints using rational arithmetic;
`verify` replays the chosen multipliers independently of their optimality.
There is no numerical solver, new reading, constant-rate assumption or omitted
within-cell covariance. A zero measured integral need not imply zero weighted
integral. The helper is not selected by the server or a production observer.

CTest `native_integral_conditioning_contract` checks nonconstant exact
continuous examples, zero/nonzero/uncertain integral constraints, unchanged
cell domains, nested bounds, incompatible observations and certificate refusal.
The guarded pilot/replay commands and append-only certificate-transport artifacts
are recorded in campaign §39. They do not promote a native current-time score.

Working-directory note for these frozen native research tools: run from
`/home/volly/pico/hexapod/hexapod-server`, using `tools/TOOL.py` (or an absolute
script path). Some historical guards intentionally bind
`build-tests/project_native_gait_force` relative to that directory. Fully
qualified repository-relative script names above identify files; they do not
remove this working-directory requirement. Never bypass a failed source guard.

### Explicit delayed observations and actual-wire capability audit

`include/observation/experimental/native_bounded_lag_observation.hpp` adapts
the existing read-only observation cache; it creates no worker or runtime
source. Supply a same-domain clock callback and explicit maximum ages for
height, vertical state and planar exposure. Existing source freshness and
deadline/fault fences remain mandatory. The view retains original interval
values, model hashes and stamps. It distinguishes range acquisition, vertical
analysis state and whole-exposure mean using earliest/latest start/end times,
completion/availability time and age bounds. There is **no current-velocity
field**, endpoint conversion, extrapolation, wire change or control authority.
The maximum-age check covers the oldest contributing estimate time, including
the beginning of a flow exposure, not just its end. Zero disables that output.
The cache adapter reads the clock after copying the source snapshot, so a
source's own sampling timestamp is never compared against a pre-copy time.
The pure `boundedLagAt` validator separately accepts an explicit analysis time.

Run the offline wire audit from `hexapod-server`:

```sh
cmake --build --preset tests --target audit_native_bridge_inputs test_native_bounded_lag_observation -j 3
build-tests/audit_native_bridge_inputs --emit-json
ctest --preset tests -R 'native_(bounded_lag_observation|bridge_input_capabilities|point_integral_envelope)$' --output-on-failure
```

The audit feeds synthetic frames through the actual Yahboom/MTF decoders and
wire round trips; it opens **no devices or network connections**. Current HXI2
carries IMU points and receipt ages; HXF1 carries raw motion and an opaque
device clock. Neither declares the acquisition bounds / measured integrals
required by the hypothetical augmented endpoint experiment. A 20 ms difference
between device ticks is not an exposure-duration declaration. This reports
capabilities, not freshness, authentication or physical qualification.

An exact, standard-library point-to-integral diagnostic is also available:

```sh
python3 tools/audit_native_point_integrals.py --force-norm 45 \
  --force-rate 61003.89807785808 --point-error .01 \
  --gap-us 1000 5000 10000 20000
```

All motion/error parameters are explicit; `--start` and `--end` default to
zero for a diagnostic example, not fabricated sensor readings. The tool
integrates the upper/lower Lipschitz endpoint cones intersected with the force
cap using exact rational breakpoints. It preserves possible intersample
excursions and endpoint errors. Exact acquisition times are hypothetical in
this screen; actual receipt-only timing is not promoted. This produces scalar
necessary bounds, **not** a `SpecificForceExposure`, a three-axis feasible
history, a native score or proof that no other method could improve the bounds.
It must never borrow the research span's `1e-7 m/s` error allowance.

### Point-input delayed replay and observability regression

These are offline research tools, not runtime estimator selections. Run from
`hexapod-server` after building `replay_native_point_delayed`:

```sh
build-tests/replay_native_point_delayed --self-test
build-tests/replay_native_point_delayed --packets PACKETS.jsonl \
  --contract ../docs/testing-baselines/gates/native-point-delayed-development-v1.json \
  --motion-declaration MOTION_DECLARATION.json > REPLAY.json
python3 tools/check_native_point_delayed.py --replay REPLAY.json \
  --packets PACKETS.jsonl --contract ../docs/testing-baselines/gates/native-point-delayed-development-v1.json \
  --motion-export MOTION_EXPORT.jsonl --source-trace SOURCE.jsonl \
  --motion-declaration MOTION_DECLARATION.json
```

The versioned contract binds the original development packet stream and an
independently checked motion declaration. The replay uses the frozen expanded
adapter's unchanged sensor errors and geometry, ordinary IMU points, declared
synthetic flow exposures and an explicit original initial prior. It supplies
**no measured force integrals**. The existing point pipeline's necessary
equation `A*v(end)=angle-offset+motion` is solved directly; the uncertain
prediction tail is not subtracted from a current-state interval. Original
acquisition/arrival times stay intact. Availability is **logical replay time**,
not a measured live end-to-end deadline. An eight-exposure interval-history
intersection uses the declared acceleration cap and immutable past estimate
times; it does not reset errors or make stale packets fresh.

Every flow query, including unavailable ones, remains in the report. The
independent checker uses exact fixed-local reference velocities only AFTER
replay. A last current-time query beyond the source's final knot stays in the
score as reference-unavailable; it is not extrapolated or silently deleted.
The standalone endpoint and history kernel has no wire or control interface.

`tools/audit_native_point_history.py` uses the optional analysis environment
with HiGHS for a **separately declared E16** point-only graph. Supply guarded
`--graph`, `--packets`, `--point-replay` and corresponding `--*-sha256` values,
plus `--sequence`, `--count` (1–8) and `--output`. It reuses the frozen
historical builder with empty raw/projected extra-force arrays. It does not
read the precision force-span data or borrow another experiment's velocity
intervals. Preserve the E16 graph's own context; its constraints must not be
called identical to the simpler direct replay's model. Use the same optional
Python for `tools/check_native_point_history.py --artifact FILE
--motion-export FILE --source-trace FILE` to reconstruct the rows and replay
all exact rational LP certificates before post-proof source containment.

The exact standard-library ambiguity regression is independent of optimization:

```sh
python3 tools/audit_native_point_alias.py > ALIAS.json
python3 tools/check_native_point_alias.py ALIAS.json
ctest --preset tests -R 'native_point_(delayed_endpoint|delayed_contract|alias_contract)$' --output-on-failure
```

It exports two pairs of C2 scalar position histories. Both pairs have identical
200 Hz point IMU and 50 Hz integrated flow, fixed attitude and height; one pair
also shares an exactly known resting initial state. In both, current velocity
separation at a 2 ms-old acquisition exceeds the unchanged 0.12 m/s target.
The independent checker verifies all 432 polynomial segments, force/rate bounds,
point observations and flow integrals using rational arithmetic. This proves
an ambiguity in the **declared sensor-motion input model**, not feasibility
of a full articulated robot or impossibility of the particular recorded turn.
Do not use it to loosen gates, claim the physical MTF's temporal response,
replace observation evidence or turn on control authority.

### Practical probabilistic fusion contract audit (software only)

The [practical probabilistic delivery plan](../docs/PRACTICAL_PROBABILISTIC_FUSION_PLAN.md)
separates statistical estimates from conservative interval monitoring. B0 adds
a prospective product manifest and source inventory; neither is qualification
or a runtime estimator selector. Run from `hexapod-server/`:

```sh
python3 tools/audit_practical_probabilistic_contract.py
python3 tools/audit_practical_probabilistic_contract.py \
  --verify-inventory ../docs/testing-baselines/hardware/practical-probabilistic-b0-2026-11-03.json
ctest --preset tests -R '^practical_probabilistic_contract$' --output-on-failure
```

Optional `--repo-root` and `--contract` paths select the tree and manifest to
audit; `--verify-inventory` requires the recorded source/revision/contract hashes
to match. The tool emits JSON to stdout, writes no source files and returns
nonzero on malformed/changed contracts or a stale inventory. A changed source
needs a new audit, not silently reused evidence. The physical profile remains
unknown/unadmitted. Existing practical exposure outputs are not current-time
velocity, and old native interval gates retain their separate meanings.

The initial B1 height/velocity development scorer also runs from this directory:

```sh
python3 tools/score_practical_probabilistic_replay.py \
  --references REFERENCE.json --estimates ESTIMATES.json
ctest --preset tests -R '^practical_probabilistic_replay_score$' --output-on-failure
```

Both files are JSON arrays. Each scheduled query needs a record in both files;
references are supplied only to the scorer, never the estimator. An optional
`--contract` selects the validated prospective manifest. The scorer writes a
JSON development report to stdout and rejects malformed or unmatched records.

Reference fields are `trial`, `scenario`, `regime`, `epoch`, `trial_start_us`,
`query_us`, `coverage_query`, `height_m`, `velocity_xy_mps`. All times use one
explicit synthetic host-monotonic epoch. Each independent trial has exactly
one preselected **post-startup** coverage query. Nominal reference states outside
the declared envelope are harness errors, not silently removed trials.

Estimate fields are `trial`, `epoch`, `query_us`, `estimate_us`, `completed_us`,
`last_fast_us`, `last_range_us`, `status`, `kind`, `mean_h_vx_vy`,
`covariance_h_vx_vy`. Status is an object with independent `height`/`velocity`
values (`initializing`, `valid`, `degraded`, `unavailable`). Kind is
`current_prediction`, `exposure_mean`, `delayed_observation` or `none`.
Mean is `[height,vx,vy]`, with a symmetric positive-definite joint 3x3 covariance;
both may be null only when neither output claims valid. `last_fast_us` is the
last supported fast-evidence time (minimum across the required fast channels),
not the last queue-processing time. Range time is likewise acquisition time.

Both record types also require `frame` equal to
`local_gravity_aligned_initial_heading` and `profile_id` equal to
`declared_point_imu_integrated_flow_range_v1`. Exposure-heading/body-frame
velocities and unknown physical profiles cannot silently score as this profile.

Only predictions at the scheduled query time score as current states. Finite
current estimates still contribute errors when publication is unavailable;
absent/wrong-time estimates, startup, late completion, old evidence and all
coverage/availability denominators are reported explicitly. Velocity coverage
uses a correlated joint 2-D region, not independent marginal intervals.

This is **partial B1 development tooling**, not a complete campaign scorer:
the independent generator/full scheduled manifest, tilt, displacement and
resource campaign are not yet scored. The report always leaves qualification
and control false. No physical input or runtime estimator is selected.

### Independent motion replay and test-local coupled filter

The [B1–B3 progress record](../docs/PRACTICAL_PROBABILISTIC_FUSION_B1_B3_PROGRESS.md)
describes the synthetic profile, supported-noise assumptions and limitations.
These tools perform no network/sensor/actuator operations. From this directory:

```sh
cmake --preset tests
cmake --build --preset tests --target replay_practical_probabilistic_filter test_practical_probabilistic_filter -j2
python3 tools/generate_practical_probabilistic_trial.py \
  --scenario changing_velocity --regime nominal --seed 20261103 \
  --output-dir /var/tmp/practical-trial-NEW
python3 tools/check_practical_probabilistic_trial.py --bundle-dir /var/tmp/practical-trial-NEW
python3 tools/run_practical_probabilistic_development.py \
  --bundle-dir /var/tmp/practical-trial-NEW \
  --candidate build-tests/replay_practical_probabilistic_filter \
  --output-dir /var/tmp/practical-replay-NEW
ctest --preset tests -R '^practical_probabilistic_(contract|replay_score|trial|filter|development)$' --output-on-failure
```

Use new output directories: generated input and result artifacts are exclusive,
not overwritten. Generator `--delivery ordered|jittered` changes delivery without
changing acquired values; `--regime` accepts `nominal`, `twice_variance_range` or
`persistent_shared_errors`. All ten scenario names are in the prospective JSON
contract. `inputs.json` contains no seed, scenario, true state or actual regime;
private references and manifest remain on the scoring side. The checker requires
all scheduled queries and sensor identities, validates checksums and rejects
manufactured exposure intervals. It also reports events arriving after the last
query rather than extrapolating the reference.

The development runner sends only already-delivered public records through
candidate stdin, then independently scores outputs. `--timeout` bounds the
subprocess; incomplete/error logs are retained. The executable supports only
this explicit synthetic profile, zero IMU lever arm and the declared downward
camera axes. It is not a native observation adapter or runtime estimator selector.

For a fixed **development** screen, not a qualification launch:

```sh
python3 tools/run_practical_probabilistic_screen.py \
  --candidate build-tests/replay_practical_probabilistic_filter \
  --output-dir /var/tmp/practical-screen-NEW --seeds 20261105
```

Optional `--scenarios` and `--regimes` restrict the screen. Each master seed is
hashed with scenario/regime into a distinct actual trial seed; repeated noise
must not be counted as independent trials. Covariance coverage uses one
preselected query per trajectory, not all correlated ticks. Results include
tilt-coordinate coverage and geodesic accuracy, plus ten-second displacement
accuracy; displacement temporal uncertainty and the full fault/resource and
qualification campaigns remain open. Query/event compute is not production
worker, queue, transport or Pi timing. Qualification and control remain false.

The latest test-local kernel latches integrity faults until fresh distinct
evidence completes the declared 250 ms recovery window, with separate tilt,
height and velocity dependencies. A missing flow packet does not become a zero
measurement: the exposure clock advances, flow age stays old, and the next
genuine exposure may resume. Continuous acceleration-discrepancy density has
units `m/s^(3/2)` and includes process/image-integral cross-covariance; held
IMU sample errors are separate persistent-in-interval states. These are software
model assumptions and regression-tested behavior, not sensor calibration.

### Same-input exposure comparison and fixed fault replay

The current-time filter and the frozen exposure projector can now be compared
on the same delivered input stream. From this component directory:

```sh
cmake --build --preset tests --target replay_practical_probabilistic_filter replay_practical_probabilistic_exposure test_practical_probabilistic_geometry -j2
python3 tools/compare_practical_probabilistic_reference.py \
  --bundle-dir /var/tmp/practical-trial-NEW \
  --candidate build-tests/replay_practical_probabilistic_filter \
  --projector build-tests/replay_practical_probabilistic_exposure \
  --output-dir /var/tmp/practical-comparison-NEW
python3 tools/run_practical_probabilistic_faults.py \
  --bundle-dir /var/tmp/practical-trial-NEW \
  --candidate build-tests/replay_practical_probabilistic_filter \
  --output-dir /var/tmp/practical-faults-NEW
ctest --preset tests -R '^practical_probabilistic_' --output-on-failure
```

Both runners require new exclusive output directories. `--timeout` bounds each
subprocess (default 120 s). The comparison reports current prediction and native
exposure-fit errors separately; its explicitly wrong-time diagnostic cannot
count the old projector as a current estimate. The projector receives no truth
or current-filter state. Its held-range/zero-vertical-velocity assumptions and
local covariance are diagnostic, not a new qualified baseline.

The fault runner first validates an intact bundle, then explicitly mutates its
public stream outside the nominal distribution. It preserves every case's
input/output/error log and all scheduled denominators. Passing handling checks
does not mean automatic recovery: complete source gaps beyond the supported
prediction span remain unavailable pending explicit restart, and epoch/unknown
source changes terminate this fixed-profile executable. A constant optical-flow
bias can be followed as motion and is not claimed detected. No hardware or
network connection is opened. These are test-local tools, not runtime flags.

Publication now rechecks evidence freshness at modeled compute completion and
includes flow in velocity's fast-evidence age. This is still **not** a production
worker/end-to-end timing measurement. Independent analytic geometry tests,
pre-commit context validation, strict JSON identities and a full scratch-only
relative PSD check strengthen the software path without changing production or
turning covariance into hard bounds. See the campaign progress record for the
remaining motion-envelope, restart, worker/resource and qualification work.

### Envelope development and test-local asynchronous worker

The [envelope/worker record](../docs/PRACTICAL_PROBABILISTIC_FUSION_ENVELOPE_WORKER_PROGRESS.md)
documents the new motion cases, explicit restart policy, real worker and limits.
From this component directory:

```sh
python3 tools/run_practical_probabilistic_envelope.py \
  --candidate build-tests/replay_practical_probabilistic_filter \
  --output-dir /var/tmp/practical-envelope-NEW --seed 20261113
cmake --preset tests
cmake --build --preset tests --target test_practical_probabilistic_worker bench_practical_probabilistic_worker -j2
ctest --preset tests -R '^practical_probabilistic_(envelope|worker|worker_bench)$' --output-on-failure
build-tests/bench_practical_probabilistic_worker --duration-ms 5000 --load-threads 0
build-tests/bench_practical_probabilistic_worker --duration-ms 5000 --load-threads 2
```

The envelope runner has a fixed five-case × three-regime development matrix and
independent seed domains. It never qualifies coverage. Individual generation
also accepts `--motion-variant nominal|height_low|height_high|tilt_turn|rapid_changes`;
`rapid_changes` requires `--scenario changing_velocity`. Variant labels remain
private and do not change the candidate's noise priors. Earlier fixture replay
requires its archived matching generator/checker, not a bypassed source hash.

The benchmark emits JSON with all scheduled rows, query-to-consumption/dequeue
latencies, worker compute CPU, process RSS, limits and false qualification flags.
`--duration-ms` accepts 500–60000 in 5 ms units; `--load-threads` accepts 0–4
synthetic busy threads. It is a reference-host synthetic-source measurement,
not Pi/network/driver or actual sim-walk timing. A successful process exit means
the measurement completed: inspect its deadline/error counters, not exit alone.

The asynchronous worker/session implementation remains in support headers;
the explicit observe-only runtime hook now reuses it. They
fence old results across explicit new-epoch restart, bound input/result queues,
and recheck deadlines/freshness at consumption. Restart uses a broad prior and
fresh evidence, never commanded rest. Worker transport eligibility does not
replace covariance/usefulness or qualification admission. The default/active
estimator has not been switched to this worker or estimator.

### Independent statistical qualification component

[The historical B4 protocol](../docs/PRACTICAL_PROBABILISTIC_FUSION_B4_STATISTICAL_LAUNCH.md)
preserves the stopped 1,200-trial launch. The completed v2 200-trial full-profile
run remains **failed** on persistent-error tilt coverage, not regraded.
The current v3 runner uses a separate prospective
[height/velocity scope contract](../docs/testing-baselines/gates/practical-probabilistic-height-velocity-v3.json):
**200 total trajectories** (67/67/66), all twenty motion cases per regime, and
balanced preselected coverage times. The recorded first v3 run passes this
component only; new commands below are not a request to rerun it.
Height/velocity accuracy, availability,
freshness, useful-region limits, displacement accuracy and per-regime coverage
thresholds are unchanged. Attitude/shared-error uncertainty and cross-covariance
remain in the filter. Tilt accuracy, availability and coverage are retained as
non-admitting diagnostics; malformed auxiliary covariance/context or invalid
publication still fails integrity. Any further qualification launch must be
deliberate; the commands below are not routine development. From this
component directory:

```sh
ctest --preset tests -R '^practical_probabilistic_qualification$' --output-on-failure
python3 tools/practical_probabilistic_qualification.py freeze \
  --launch-id my-fusion-height-velocity-v3-200 \
  --directory /var/tmp/my-fusion-height-velocity-v3-200 \
  --output /var/tmp/my-fusion-height-velocity-v3-200.manifest.json
python3 tools/practical_probabilistic_qualification.py validate \
  --manifest /var/tmp/my-fusion-height-velocity-v3-200.manifest.json
python3 tools/practical_probabilistic_qualification.py run \
  --manifest /var/tmp/my-fusion-height-velocity-v3-200.manifest.json \
  --directory /var/tmp/my-fusion-height-velocity-v3-200
```

Choose a new ID and unused paths for a genuinely new experiment; never rerun a
failed held-out set as a new success. `freeze` preselects all seeds and balanced
coverage times, pins source/build/binary/host checksums, and does not run the
candidate. `run` retains every raw trial, failure and scheduled denominator,
uses two execution workers, then verifies sealed receipts and independently
rescores the saved raw outputs. Its fixed budget is 4 GiB plus a 2 GiB
free-space reserve. There is no silent resume/overwrite. V1/v2 manifests are not
accepted by v3; keep their evidence and archived sources unchanged. V3 uses a
distinct seed domain and pins both contracts; check new seeds against the exposed
local seed inventory before execution. Do not reuse the v2 trials as fresh data.
Smaller per-regime samples reduce confidence/power; existing thresholds are not
relaxed, missing outputs remain failures, and insufficient evidence is reported.

The `score` subcommand accepts the same manifest/directory and performs a
read-only raw rescore, not a second candidate run. Partial, corrupted or changed
experiments cannot pass. `height_velocity_component_pass` and its scoped alias
`statistical_component_pass` describe only this synthetic height/velocity
accuracy/coverage component. Auxiliary tilt coverage and failures are reported
separately; `tilt_qualified`, `full_profile_qualified` and all software/physical/
control flags stay false. It does not select an estimator, change runtime defaults
or open hardware. A component pass still needs the remaining software resource
and integration admission checks; physical validation stays separately deferred.

### Tilt qualification development (not runtime-selected)

The original full-profile 95% tilt coverage failure remains recorded. The
test-local `tools/support/practical_probabilistic_tilt.hpp` provides explicit
95%/99% Gaussian contour metadata, unchanged mean/covariance, full shared
cross-covariance projection and freshness/integrity/useful-radius checks. A 99%
contour is **not** an admitted 95% contour or proof of actual 99% coverage.
Neither the runtime nor the frozen candidate uses this comparator.

From this component directory:

```sh
cmake --preset tests
cmake --build --preset tests --target test_practical_probabilistic_tilt -j4
ctest --preset tests -R '^practical_probabilistic_tilt(_design)?$' --output-on-failure
python3 tools/audit_practical_tilt_design.py
```

The audit computes exact hypothetical binomial gate power without running any
sensor trials. All qualification/control flags stay false. The next step is a
separately frozen evaluation of the explicit tilt profile—not regrading the
failed v2 or diagnostic v3 tilt. The small fixed development screen is complete.

The prospective [tilt99-v4 contract](../docs/testing-baselines/gates/practical-probabilistic-tilt99-v4.json)
requires height, velocity **and tilt** in every regime. Its nominal Gaussian tilt
region is explicitly 99%; height/velocity retain their 95% regions. Mean,
covariance and noise model are unchanged; existing accuracy, useful-radius,
freshness, integrity and per-regime Wilson gates stay unchanged. This does not
claim experimentally certified 99% coverage or rescue the old 95% tilt result.

For a deliberate new launch only, from this component directory (unused paths):

```sh
ctest --preset tests -R '^practical_probabilistic_tilt_profile$' --output-on-failure
python3 tools/practical_probabilistic_qualification.py freeze --profile tilt99_v4 \
  --launch-id my-fusion-tilt99-v4-200 \
  --directory /var/tmp/my-fusion-tilt99-v4-200 \
  --output /var/tmp/my-fusion-tilt99-v4-200.manifest.json
python3 tools/practical_probabilistic_qualification.py validate \
  --manifest /var/tmp/my-fusion-tilt99-v4-200.manifest.json
# After seed-inventory/source-archive/disk preflight:
python3 tools/practical_probabilistic_qualification.py run \
  --manifest /var/tmp/my-fusion-tilt99-v4-200.manifest.json \
  --directory /var/tmp/my-fusion-tilt99-v4-200
```

The test-local candidate accepts only an explicit `--tilt-region-99` argument;
the frozen runner supplies it for v4. Unavailable rows also carry the nominal
confidence metadata. Old scorers reject the extra fields; the v4 scorer rejects
95%/99% relabelling, missing/wrong contour limits, wrong confidence profiles and
authority claims. `tilt_component_pass` records only the complete synthetic
component result: `tilt_qualified`, global software/uncertainty/hardware/control
flags stay false until their distinct admission requirements are met. Neither
the main server's estimator selection nor runtime wire fields are changed here.

The completed v4 combined run remains **failed on height coverage** despite tilt
clearing all its predeclared checks. The next prospectively separate profile is
`freeze --profile tilt_only_v5`: it qualifies only the new tilt output and binds
reuse of the byte-pinned passing v3 height/velocity certificate to an unchanged
filter and equivalence-tested candidate. A model, source, binary or certificate
change rejects reuse. Fresh height/velocity accuracy/availability/integrity and
displacement still gate every trial; their fresh coverage is reported without
claiming another height/velocity qualification. The failed v4 data cannot be
relabelled as v5, and a v5 pass does not claim joint package/control admission.
The [campaign](../docs/PRACTICAL_PROBABILISTIC_FUSION_PLAN.md) records this policy
change and counterevidence explicitly. The same deliberate-launch commands above
apply with `--profile tilt_only_v5` and genuinely new IDs/paths/seeds.

For a fixed reference-host worker timing measurement including tilt projection:

```sh
cmake --build --preset tests --target bench_practical_probabilistic_worker -j4
./build-tests/bench_practical_probabilistic_worker --duration-ms 60000 \
  --load-threads 2 --tilt-region-99
```

Post-projection deadline misses are withheld. This synthetic-source benchmark
does not qualify Pi/network timing, sim-walk integration or long soak stability;
its emitted qualification/control flags remain false.
