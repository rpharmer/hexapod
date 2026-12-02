# `hexapod-server` Configuration Reference

This is the canonical key reference for `hexapod-server` configuration.

## IMU sampling diagnostics (no new configuration switch)

Control telemetry optionally includes `imu_sampling` when an estimated state
carries IMU data. `acceleration_operator` distinguishes the physics COM completed
world-mean/endpoint-body operator, endpoint lever-arm approximation, gravity-only
proxy and unknown physical timing. `integration_interval_s` is a duration, not a
receipt-derived acquisition timestamp; `interval_duration_valid` and `valid`
are separate. Non-finite durations serialize as zero/invalid. The field always
sets `acquisition_clock_qualified=false`. It cannot authorize fusion selection.
The [interval-IMU study](PRACTICAL_INTERVAL_IMU_INTEGRATION.md) is test-local;
there is no interval-control CLI/TOML key or silent point/interval conversion.

## Probabilistic observation (default-off API / explicit replay CLI)

There is also an independent **API-only simulation consumer** in
`ControlConfig::probabilistic_control`. It is default-off and has no TOML or CLI
switch. It requires the exact compiled `qualifiedSyntheticModel()`, matching
observer settings, pinned V3/V5 component evidence, explicitly selected outputs,
world/local frame and ground mapping, and a source that explicitly declares
`supportsSimulationControl()`. File replay deliberately cannot declare that
capability: its recorded motion is not coupled to the controlled simulator.
Unknown/physical models, non-simulator bridges and competing active aids are
rejected before transport initialization. Independent safety stays active.

Its distinct telemetry is `probabilistic_control_experiment`; `applied` describes
only this synthetic experiment, not physical/global qualification. The original
observation and its authority flags remain observe-only. The user deferred the
long integrated soak on 2026-11-04; it has **not passed by omission**. See the
campaign for scoped admission and the rejected interval-as-point physics probe.

`ControlConfig::probabilistic_observation.enabled` defaults to false. Explicit
synthetic packet producers additionally supply a declared profile, optional
noise/mount model and `probabilistic_input`. RobotRuntime starts an observer only
when enabled; unsupported/physical profiles do not create a worker. There is no
TOML switch or live adapter. `--probabilistic-observe-replay <inputs.json>` is an
explicit synthetic replay opt-in requiring `Runtime.Mode=sim`, telemetry, and no
other sensor options; incompatible modes are rejected before transport setup.
It loads the public input file before runtime starts; no IO occurs in packet
delivery. Timestamp rebasing preserves intervals rather than making late data
fresh. See the server README for file/backlog budgets and one-shot EOF behavior.
This is not active estimator selection or motion authorization. The
distinct telemetry field is `probabilistic_observation`; all qualification and
control flags remain false. See the [campaign](PRACTICAL_PROBABILISTIC_FUSION_PLAN.md).

`--probabilistic-observe-tilt99` additionally opts into a nested `tilt99`
observation. It requires the explicit replay option above, so no physical mode,
live source or control selection is added. The matching C++ setting is
`ControlConfig::probabilistic_observation.tilt99_observation` (default false).
The field carries nominal probability 0.99, its Gaussian contour limit,
roll/pitch mean and covariance, freshness/availability and fixed false
qualification/control flags. Projection time counts toward the same 50 ms
deadline; cached and consumer-delayed tilt cannot become fresh by serialization.
This is a scoped synthetic statistical component, not certified actual 99%
coverage, global software qualification or a motion capability. Older packets
without the optional field remain valid height/velocity observations; the
updated visualiser checks its explicit confidence metadata before displaying it.

`--probabilistic-observe-interval` is a separate default-off replay modifier.
It requires `--probabilistic-observe-replay`, the same simulation/telemetry/no-live-
sensor restrictions, and the strict `practical-interval-development-v1` input
schema. Without it, interval files are rejected by the point replay loader.
The C++ profile is `DeclaredSyntheticCompletedInterval`. Reset and event messages
must carry a nonzero clock domain, `PhysicsSimulation` source and
`PhysicsWorldMeanEndpointBodyAtCom` operator. Files declare synthetic source
semantics; this does not qualify physical acquisition clocks.

The separate asynchronous worker queries completed acquisition endpoints, not
future wall-clock states. Telemetry identifies the interval profile,
`kind=completed_interval_state`, original `estimate_us`, `query_us`, clock domain,
`completed_at_query` and `future_prediction=false`. Completion and expiry still
use the original evidence times. Neither interval settings nor interval snapshots
can enter the existing point-profile simulation control consumer. All admission
flags stay false. See the [interval integration report](PRACTICAL_INTERVAL_IMU_INTEGRATION.md).

Late range/flow inputs can revise the same completed endpoint, identified by the
optional interval `input_revision` counter. The counter is not a fresh timestamp,
an independent sample or an admission flag. Duplicate packets do not advance it.
Silence or an unresolved IMU hole beyond the existing 50 ms allowance requires
an explicit newer source epoch; it does not trigger a fallback estimator.

`--probabilistic-observe-collect-20ms` is an additional default-off interval replay
modifier (`ControlConfig::probabilistic_observation.collect_interval_endpoints`).
It requires the explicit interval/replay options and the same sim-only,
telemetry/no-live-sensor restrictions. Point-profile use is rejected; the existing
point control consumer cannot accept this setting. It changes scheduling only:
every 5 ms acquisition endpoint is held until its fixed 20 ms input cutoff,
future-endpoint events remain outside the worker, and the existing posterior
equations are unchanged. A host tick may process after the cutoff but cannot
renew evidence or extend the 50 ms completion/consumption deadline.

The source must preserve nondecreasing original arrival times with delivery
within 20 ms of acquisition. Missing due IMU, late/retroactive packets,
source/clock changes, >64 held events or queue loss fence the epoch,
not silently fall back to variable-lag mode. A cutoff already over 50 ms old
also fences; an individual worker completion/consumption deadline miss remains
unavailable and cannot be published as fresh. Source reads remain capped at 16
per step; no cutoff is queried while that bounded read has not drained. At most
four cutoff groups are posted per step. Ordinary source gaps still retain the
existing 50 ms silence guard; a missing due cutoff can be detected sooner.

Interval telemetry adds `collection_allowance_us` (0 for original variable-lag,
20000 for collection), `data_ready_us=query_us+20000`, and
`max_assimilated_end_us<=query_us`. Available collected states require an exact
completed endpoint. The viewer validates these as a group, displays the delivery
policy, and still accepts older interval packets without the optional group as
variable-lag observations. The fields do not assert matching model calibration,
software/uncertainty qualification or control authority. File replay remains
uncoupled to the controlled robot; physical/native source admission is unchanged.

## Native interval control experiment (C++ API only)

Separate **observation-only** API: `PhysicsSimBridge::setIntervalObservationSource`
accepts a `PhysicsIntervalInputSource` before `init`, only with a registered
simulation acquisition clock and a 5 ms bus period. Its settings select collected
endpoint observation, not the control experiment below. The default source
constructor emits IMU only. An explicit third constructor argument `true` adds
step-identified 10 Hz sonar and real 20 ms substep-accumulated optical exposures,
not body-state shortcuts or receipt-age retagging. Native height/velocity can then
be observed. Boot/generation/step/cadence/invalid-measurement faults fence the
full source. Explicit increasing epochs and a fresh bridge are required after
loss. The declared gravity must match the native simulator. No TOML/CLI selector,
hardware support, automatic recovery or simulation-control capability is granted.
See [native acquisition](PRACTICAL_INTERVAL_IMU_INTEGRATION.md#native-sonar--accumulated-flow-follow-up-api-only).

2026-11-05: the declared native combined-noise **conditional marginal** study
passes 200 total trials. Test-local feedback and atomic-current publication
experiments exist. The native harness's duplicated yaw request is now corrected;
earlier turn-pass claims did not represent the scored nominal request. Separate
default-off native PI and exact planar stance-end development experiments pass
sustained turns, WAVE, aggregate transition translation and curves. The latest
default-off spatial correction also brings reverse and strafe above 70%. A
subsequent dimensionally consistent yaw normaliser closes both fixed-seed
transition directions (73.7/75.4% whole-profile yaw), without an extra timing
loop. It remains explicitly selected and native-simulation-only. These are not
normal-server configuration modes:
no new TOML key, runtime control grant or physical admission is introduced.
See the [feedback decision](PRACTICAL_INTERVAL_IMU_INTEGRATION.md#explicit-feedback-experiment-and-actual-remaining-admission-block).
See the [corrected command and tracking results](PRACTICAL_INTERVAL_IMU_INTEGRATION.md#single-command-accounting-and-bounded-tracking--2026-11-05).
See the [transition spatial corrections](PRACTICAL_INTERVAL_IMU_INTEGRATION.md#transition-spatial-consistency--2026-11-05)
for the test-only foot-tracking selector and remaining yaw failure.
That historical yaw failure is closed by the
[native yaw-units follow-up](PRACTICAL_INTERVAL_IMU_INTEGRATION.md#yaw-normalisation-root-cause--2026-11-05).
`HEXAPOD_NATIVE_YAW_NORMALIZATION_SCREEN=1` is a development-only environment
selector requiring native PI/foot selections and eligible simulated evidence.
It has no new TOML/CLI key and does not change ordinary production scaling or
the meaning of `Tuning.GaitTurnNominalRadiusM` on the legacy path.
The original multi-seed promotion screen repeats a **69.77%** short-strafe miss
against 70%. A subsequent explicitly selected
`HEXAPOD_NATIVE_PI_COMPONENT_RESET_SCREEN=1` correction resets only the planar
integral axis that stops/reverses, keeping the other axis's memory. Both 24-case
development matrices (instantaneous and 5 ms completed-state lag) pass. The
2026-11-06 frozen 200-total 5 ms study passes its marginal uncertainty gates
(H 190/200, V and tilt 194/200), but only 172/200 end-to-end runs pass due to
speed-domain and short reverse/strafe failures; promotion remains withheld. Original timestamps/expiry,
raw safety, estimator domain and behaviour gates are unchanged. This is still
a test-only profile, not a normal-server configuration mode or wall-clock
asynchronous scheduling qualification. No configuration/default change follows
from those engineering tests. See the
[promotion review](PRACTICAL_INTERVAL_IMU_INTEGRATION.md#promotion-work--prospective-software-gates-2026-11-05).

`HEXAPOD_NATIVE_HEIGHT_RESPONSE_SCREEN=1` is a separate default-off development
selector requiring eligible native height/velocity feedback and native PI.
It conditions only the height-hold **command correction**, using the existing
locomotion response time, without changing the posterior, covariance, sensor
timestamps, raw safety or 40 mm hold cap. It is only a partial engineering fix
(5/6 exposed domain cases clear; a strafe miss remains) and is rejected by the
frozen all-component promotion scorer. It is not a TOML mode or control grant.

`HEXAPOD_NATIVE_HEIGHT_REFERENCE_SCREEN=1` is a separate default-off contact-
reference transport experiment, requiring native H/V simulation evidence. Its
explicit retained-base vertical-velocity premise is synthetic only. The
test-only coherent completed-state adapter uses cached kinematics at the actual
posterior time, keeping raw safety current. The separate default-off
`HEXAPOD_NATIVE_LATERAL_FEEDFORWARD_SCREEN=1` is restricted to that coherent
policy and scales only the reference using a frozen step-response fit. Its
12/13 pilot still fails a transition-domain check. Neither changes production
admission, posterior covariance, safety, actuator limits or a normal config key.
The old promotion scorer rejects all these changed candidates.
[Current evidence](PRACTICAL_INTERVAL_IMU_INTEGRATION.md#coherent-completed-state-consumption-and-lateral-response--2026-11-06).

The separate default-off `HEXAPOD_NATIVE_LATERAL_INTEGRAL_SCREEN=1` tests
nominal lateral feed-forward plus the existing measured-error integral, without
the fast lateral P term. It requires both the identified feed-forward and the
coherent simulation policy. No normal server mode, source capability or
physical authority is added. Pilot 13/13 and development 24/24 pass; the new
`coherent_lateral_integral_v1` evidence identity is explicit and cannot inherit
the old baseline's failed qualification. All safety and actuator limits remain.
Its completed qualification is 199/200, with H/V/tilt containment gates passing
but one late-strafe domain fault. No ordinary server admission/default follows.

The later genuine-flight touchdown handoff experiments failed the exposed
seed and were removed. `HEXAPOD_NATIVE_TOUCHDOWN_HANDOFF_SCREEN` is no longer
implemented; archived selected results remain excluded from promotion. Work,
energy and contact fields added to the test motion trace are diagnostics only,
not new server configuration or control authority.

The separate default-off `HEXAPOD_NATIVE_GAIT_DEMAND_SCREEN=1` is test-local:
gait scheduling consumes the previous issued bounded native command only with
matching coherent-simulation source epoch/query and valid current expiry.
Normal/physical operation and all gait/governor/solver limits are unchanged;
the preceding two promotion profiles exclude this development candidate.
The separately named `coherent_gait_demand_v1` profile has its own frozen
development/qualification records. Its completed 200/200 result satisfies only
the declared fixed-lag simulation prerequisite. Normal-server, asynchronous,
physical and global uncertainty admission remain unchanged; defaults stay off.

`ControlConfig::native_completed_control` is a separate **API-only**, default-off
simulation integration experiment, not a TOML/CLI setting. It requires the exact
live `PhysicsIntervalInputSource` bound to the simulator bridge, the frozen
native model, zero collection delay, exclusive aids and all three outputs.
Runtime and bridge must share the same registered acquisition clock; all four
loop periods must be 5 ms and simulator fusion corrections must be disabled.
The additional API-only `native_completed_control.phased_timing` experiment
requires a single simulation coordinator, not the normal threaded server.
It checks a separate 5 ms wall lease from acquisition dispatch through target
handoff. It remains disabled by default and has not passed the live timing gate.
It uses policy `native_coherent_completed_state_v1`, exact cached query-time
kinematics, current independent raw safety and the original maximum 5 ms age.
Missed deadlines/queue loss withhold control rather than selecting ideal state.
Physical, replay and point-profile admission are unchanged. The asynchronous
integration is not the archived fixed-lag 200-trial qualification candidate.

The simulation profile must explicitly declare `point_velocity_frame` as
`Body` or `World`; unknown is rejected. PhysicsSimBridge uses body-axis velocity,
so its profile must use `Body`. The adapter rotates the full world velocity box
through roll/pitch/yaw; world diagnostic intervals are not relabelled as body
velocity. This simulation point transform does not qualify physical attitude
uncertainty.

`ControlConfig::simulation_clock` and the physics bridge's optional
`setSimulationAcquisitionClock` are API-only deterministic-test facilities.
Use the same clock instance for runtime, bridge and simulated sensor producer.
Real/asynchronous bridges and a zero clock fail before initialization, even
when interval aiding is off. Defaults retain host monotonic time. No wire or
TOML/CLI clock selector is added, and virtual time does not certify latency.

There is deliberately no TOML/CLI switch for native interval control.
`ControlConfig::native_set_control` is disabled by default and its separate
`native_set_control_source` is null. Only an explicitly supplied synthetic
profile/source and a simulator bridge can select this software experiment.
Missing geometry, acceleration bounds, model/source identities or native
physical profiles fail closed before bridge initialization. Active legacy
sonar height or flow velocity aids cannot be combined with it. No real bridge,
asynchronous physical driving link or physical calibration is admitted.

The optional API profile's `max_planar_prediction_us` defaults to zero (off)
and cannot exceed 150,000 us. The synthetic runtime screen explicitly declares
100,000 us. This new state-prediction horizon is distinct from the unchanged
50,000 us fast-observation freshness gate. When enabled it permits bounded state prediction
from previously admitted flow, not acceptance of a stale flow observation.
Fresh vertical/IMU support and unchanged source/model identity are mandatory;
uncertainty grows with elapsed time, and original measurement identities and
prediction expiry are retained. No TOML key is added for this experiment.

The `native_set_control_experiment` telemetry fragment is emitted only for
this selected simulation path, always with `simulation_only=true` and
`control_qualified=false`. The separate native interval observation retains
its observation-only authority flags. See
[the integration contract](NATIVE_FUSION_CONTROL_INTEGRATION.md).

## Source of truth and precedence

1. TOML schema and parsing behavior:
   - `hexapod-server/src/config/toml_parser.cpp`
   - `hexapod-server/src/config/runtime_section_parser.cpp`
   - `hexapod-server/src/config/transport_section_parser.cpp`
   - `hexapod-server/src/config/calibrations_section_parser.cpp`
   - `hexapod-server/src/config/geometry_section_parser.cpp`
   - `hexapod-server/src/config/tuning_section_parser.cpp`
2. Validation/fallback helpers:
   - `hexapod-server/src/config/config_validation.cpp`
3. Runtime mapping:
   - `hexapod-server/src/control/control_config.cpp`
4. Final effective overrides:
   - `hexapod-server/src/app/hexapod-server.cpp` (CLI overrides)

## Required schema header keys

- `title` (must equal `Hexapod Config File`)
- `Schema` (must equal `hexapod.server.config`)
- `SchemaVersion` (must equal `1`)

Parse fails if any required schema header value mismatches.

## Runtime keys (`Runtime.*`)

Primary parser: `runtime_section_parser.cpp`.

### Core mode

- `Runtime.Mode` (required): `serial|sim|physics-sim`

### Sim mode

- `Runtime.Sim.InitialVoltageV` (double, bounds: `0.0..32.0`, default `12.0`)
- `Runtime.Sim.InitialCurrentA` (double, bounds: `0.0..200.0`, default `1.0`)
- `Runtime.Sim.ResponseRateHz` (double, bounds: `1.0..2000.0`, default `50.0`)
- `Runtime.Sim.DropBus` (bool, default `false`)
- `Runtime.Sim.LowVoltage` (bool, default `false`)
- `Runtime.Sim.HighCurrent` (bool, default `false`)

### Physics sim bridge

- `Runtime.PhysicsSim.Host` (string, default `127.0.0.1`)
- `Runtime.PhysicsSim.Port` (int/double parsed, bounds: `1..65535`, default `9871`)
- `Runtime.PhysicsSim.SolverIterations` (int/double parsed, bounds: `1..512`, default `24`)
- `Runtime.PhysicsSim.SolverMode` (bounds `0..2`, default `1`; `0` = legacy PGS, `1` = Pinocchio proximal, `2` = opt-in compliant contact; WSL stays `1`)
- `Runtime.PhysicsSim.ProximalMu` (double, default `1e-6`)
- `Runtime.PhysicsSim.AbsoluteTolerance` (double, default `1e-8`)
- `Runtime.PhysicsSim.RelativeTolerance` (double, default `1e-6`)
- `Runtime.PhysicsSim.ContactRegularization` (double, default `1e-10`)

### Logging and replay

- `Runtime.Log.FilePath` (string, default `app.log`)
- `Runtime.Log.EnableFile` (bool, default `true`)
- `Runtime.ReplayLog.EnableFile` (bool, default `false`)
- `Runtime.ReplayLog.FilePath` (string, default empty)

### Telemetry (primary keys)

- `Runtime.Telemetry.Enable` (bool, default `false`)
- `Runtime.Telemetry.Host` (string, default `127.0.0.1`)
- `Runtime.Telemetry.Port` (int/double parsed, bounds: `1..65535`, default `9870`)
- `Runtime.Telemetry.PublishRateHz` (double, bounds: `0.1..1000.0`, default `30.0`)
- `Runtime.Telemetry.GeometryResendIntervalSec` (double, bounds: `0.1..3600.0`, default `1.0`)

### Telemetry compatibility aliases (accepted)

- `Runtime.Telemetry.Enabled`
- `Runtime.Telemetry.UdpHost`
- `Runtime.Telemetry.UdpPort`
- `Runtime.Telemetry.PublishPeriodMs`
- `Runtime.Telemetry.GeometryRefreshPeriodMs`

Note: current runtime computes effective UDP host/port and periods from primary host/port/rate fields.

### Investigation toggles

- `Runtime.Investigation.DisableTerrainStanceBias` (bool)
- `Runtime.Investigation.DisableTerrainSwingClearance` (bool)
- `Runtime.Investigation.DisableTerrainSwingXYNudge` (bool)
- `Runtime.Investigation.DisableStanceTiltLeveling` (bool)
- `Runtime.Investigation.SuppressFusionCorrections` (bool): when **true**, the server does **not** send UDP `StateCorrection` packets to `hexapod-physics-sim` from `applyFusionConsistency`. For **`Runtime.Mode = "physics-sim"`** the runtime default is **true** (sim pose stays authoritative unless you opt in). For `serial` and `sim` the default remains **false**. CLI: `--investigation-suppress-fusion-corrections` forces true; `--investigation-emit-fusion-corrections` forces false.
- `Runtime.Investigation.SuppressFusionResets` (bool)

The same disable flags may also appear under `[Tuning]` as `Tuning.InvestigationDisableTerrainStanceBias`, `Tuning.InvestigationDisableTerrainSwingClearance`, `Tuning.InvestigationDisableTerrainSwingXYNudge`, and `Tuning.InvestigationDisableStanceTiltLeveling` (bool). The tuning section is parsed **after** the runtime section; when a tuning key is present, it **overrides** the corresponding `ParsedToml` field (so tuning wins over `Runtime.Investigation.*` for these four).

## Transport keys (top-level)

Primary parser: `transport_section_parser.cpp`.

- `SerialDevice` (string; required in `Runtime.Mode=serial`)
- `BaudRate` (int > 0; required in `serial`, fallback otherwise)
- `Timeout_ms` (int > 0; required in `serial`, fallback otherwise)

## Calibration keys (top-level)

Primary parser: `calibrations_section_parser.cpp`.
Normalization/validation: `motor_calibration_validator.cpp`.

- `MotorCalibrations` (array, expected 18 entries)

Validation expectations include:

- complete expected joint set
- no duplicates
- pulse bounds `500 <= min < max <= 2500`

## Geometry keys (`Geometry.*`)

Primary parser: `geometry_section_parser.cpp`.

### Scalar geometry

- `Geometry.CoxaLengthM` (`0.005..0.30`)
- `Geometry.FemurLengthM` (`0.005..0.30`)
- `Geometry.TibiaLengthM` (`0.005..0.40`)
- `Geometry.BodyToBottomM` (`0.005..0.30`)
- `Geometry.CoxaAttachDeg` (`-180..180`)

### Per-leg list geometry (size `kNumLegs`)

- `Geometry.MountAnglesDeg` (`-360..360`)
- `Geometry.FemurAttachDeg` (`-180..180`)
- `Geometry.TibiaAttachDeg` (`-180..180`)
- `Geometry.SideSign` (`-1..1`)
- `Geometry.CoxaOffsetsM` (vec3 list, each component `-0.30..0.30`)

### Per-leg servo dynamics lists (size `kNumLegs`)

- `Geometry.ServoDynamicsPositiveTauS` (vec3 list, `0.0..2.0`)
- `Geometry.ServoDynamicsPositiveVmaxRadps` (vec3 list, `0.0..30.0`)
- `Geometry.ServoDynamicsNegativeTauS` (vec3 list, `0.0..2.0`)
- `Geometry.ServoDynamicsNegativeVmaxRadps` (vec3 list, `0.0..30.0`)

## Tuning keys (`Tuning.*`)

Primary parser: `tuning_section_parser.cpp`.

### Loop timing and freshness

- `Tuning.BusLoopPeriodUs` (`500..50000`)
- `Tuning.EstimatorLoopPeriodUs` (`500..50000`)
- `Tuning.ControlLoopPeriodUs` (`500..50000`)
- `Tuning.SafetyLoopPeriodUs` (`500..50000`)
- `Tuning.DiagnosticsPeriodMs` (`100..10000`)
- `Tuning.CommandRefreshPeriodMs` (`10..1000`)
- `Tuning.StandSettlingDelayMs` (`0..10000`)
- `Tuning.CommandTimeoutUs` (`10000..2000000`)
- `Tuning.EstimatorMaxAgeUs` (`1000..2000000`)
- `Tuning.IntentMaxAgeUs` (`1000..2000000`)
- `Tuning.EstimatorRequireTimestamp` (bool)
- `Tuning.EstimatorRequireSampleId` (bool)
- `Tuning.EstimatorRequireMonotonicSampleId` (bool)
- `Tuning.IntentRequireTimestamp` (bool)
- `Tuning.IntentRequireSampleId` (bool)
- `Tuning.IntentRequireMonotonicSampleId` (bool)

### Safety and contact thresholds

- `Tuning.MaxTiltRad` (`0.1..1.5`)
- `Tuning.RapidBodyRateRadps` (`0.0..10.0`)
- `Tuning.RapidBodyRateMaxContacts` (`0..kNumLegs`)
- `Tuning.MinBusVoltageV` (`5.0..24.0`)
- `Tuning.MaxBusCurrentA` (`0.1..120.0`)
- `Tuning.MinFootContacts` (`0..kNumLegs`)
- `Tuning.MaxFootContacts` (`0..kNumLegs`)
- `Tuning.BodyHeightCollapseMarginM` (`0.0..0.25`)
- `Tuning.BodyHeightCollapseMinSafeM` (`0.0..0.25`)
- `Tuning.BodyHeightCollapseMaxContacts` (`0..kNumLegs`) — for the **margin-drop** `BODY_COLLAPSE` rule (positive `BodyHeightCollapseMarginM`, zero `BodyHeightCollapseMinSafeM`): the rule is **skipped** when `raw_contact_count` is **greater than** this value. Default `2` avoids tripping during normal tripod stance (three feet) when compliance causes a temporary sag; use `3` only if you want margin-drop to apply with three feet down.
- `Tuning.InvestigationDisableTerrainStanceBias` (bool; optional; same meaning as `Runtime.Investigation.DisableTerrainStanceBias`, parsed after runtime)
- `Tuning.InvestigationDisableTerrainSwingClearance` (bool; optional; same pattern)
- `Tuning.InvestigationDisableTerrainSwingXYNudge` (bool; optional; same pattern)
- `Tuning.InvestigationDisableStanceTiltLeveling` (bool; optional; same pattern)
- `Tuning.LocomotionFeasibilityTelemetry` (bool; default `true`) — publish feasibility/contact/height decision telemetry without changing behavior.
- `Tuning.LocomotionFeasibilityRecovery` (bool; default `false`) — use the feasibility product for pipeline recovery-entry latching.
- `Tuning.LocomotionFeasibilityLiftGating` (bool; default `false`) — derive stability liftoff gates from the feasibility product.
- `Tuning.LocomotionContactModePlanning` (bool; default `false`) — use the shared per-leg contact mode for body planning and gravity feedforward stance masks.
- `Tuning.LocomotionHeightPolicy` (bool; default `false`) — emit and enable the consolidated height-policy output; compatibility behavior remains default.
- `Tuning.LocomotionControlMarginSource` (`nominal`, `actual`, or `conservative`; default `nominal`) — selects the support margin source used by the feasibility product.

### Gait and locomotion command

- `Tuning.FallbackSpeedMag` (`0.0..1.0`)
- `Tuning.GaitTransitionBlendS` (`0.05..3.0`) also sets the joint-target blend duration
  for a normal WALK→STAND request in the opt-in native fusion simulation modes.
- `Tuning.GaitNominalPlanarSpeedMps` (`0.05..2.0`)
- `Tuning.GaitNominalYawRateRadps` (`0.05..4.0`)
- `Tuning.GaitTurnNominalRadiusM` (`0.03..0.35`)
- `Tuning.FootEstimatorBlend` (`0.0..1.0`)
- `Tuning.SwingHeightScale` (`0.25..2.5`)
- `Tuning.SwingEaseMin` (`0.0..1.0`)
- `Tuning.SwingEaseMax` (`0.0..1.0`)

### Navigation bridge gains

- `Tuning.NavBodyFrameIntegralKiFwdPerS` (`0.0..5.0`)
- `Tuning.NavBodyFrameIntegralKiLatPerS` (`0.0..5.0`)
- `Tuning.NavBodyFrameIntegralAbsCapMetersSeconds` (`0.0..50.0`)
- `Tuning.NavExecutableFootholdsLive` (bool, default `false`) — opt-in §6 live
  `nav_executable` adapter for `nav.goto`; also `HEXAPOD_NAV_EXECUTABLE_LIVE=1`.
  See [NAVIGATION_EXECUTABLE_LIVE_ADAPTER.md](NAVIGATION_EXECUTABLE_LIVE_ADAPTER.md).
- `Tuning.NavTerrainFootholdLive` (bool, default `false`) — opt-in §6.2–§6.3 live
  terrain observation + foothold-admission proposals; also
  `HEXAPOD_NAV_TERRAIN_LIVE=1`. See
  [NAVIGATION_TERRAIN_LIVE_ADAPTER.md](NAVIGATION_TERRAIN_LIVE_ADAPTER.md).
- `Tuning.NavObstacleRecoveryLive` (bool, default `false`) — opt-in §6.4 live
  gait-choice / obstacle-recovery proposals; also `HEXAPOD_NAV_OBSTACLE_LIVE=1`.
  See [NAVIGATION_OBSTACLE_LIVE_ADAPTER.md](NAVIGATION_OBSTACLE_LIVE_ADAPTER.md).

### Command governor

- `Tuning.GovernorLowSpeedPlanarCutoffMps` (`0.0..1.0`)
- `Tuning.GovernorLowSpeedYawCutoffRadps` (`0.0..3.14`)
- `Tuning.GovernorStartupSupportMarginM` (`-0.05..0.2`)
- `Tuning.GovernorSupportMarginSoftM` (`-0.05..0.2`)
- `Tuning.GovernorSupportMarginHardM` (`-0.1..0.1`)
- `Tuning.GovernorTiltSoftRad` (`0.0..1.0`)
- `Tuning.GovernorTiltHardRad` (`0.05..2.5`)
- `Tuning.GovernorBodyRateSoftRadps` (`0.0..10.0`)
- `Tuning.GovernorBodyRateHardRadps` (`0.05..20.0`)
- `Tuning.GovernorFusionTrustSoft` (`0.0..1.0`)
- `Tuning.GovernorFusionTrustHard` (`0.0..1.0`)
- `Tuning.GovernorContactMismatchSoft` (`0.0..1.0`)
- `Tuning.GovernorContactMismatchHard` (`0.0..1.0`)
- `Tuning.GovernorCommandAccelSoftMps2` (`0.0..20.0`)
- `Tuning.GovernorCommandAccelHardMps2` (`0.05..30.0`)
- `Tuning.GovernorLowSpeedMinScale` (`0.0..1.0`)
- `Tuning.GovernorActiveMinScale` (`0.0..1.0`)
- `Tuning.GovernorLowSpeedCadenceMinScale` (`0.0..1.0`)
- `Tuning.GovernorActiveCadenceMinScale` (`0.0..1.0`)
- `Tuning.GovernorBodyHeightSquatMaxM` (`0.0..0.1`)
- `Tuning.GovernorBodyHeightSquatSeverityThreshold` (`0.0..1.0`)
- `Tuning.GovernorSwingFloorBoostM` (`0.0..0.05`)

### Local map and planner

- `Tuning.LocalMapWidthCells` (`9..401`)
- `Tuning.LocalMapHeightCells` (`9..401`)
- `Tuning.LocalMapResolutionM` (`0.01..0.5`)
- `Tuning.LocalMapObstacleInflationRadiusM` (`0.0..1.5`)
- `Tuning.LocalMapSafetyMarginM` (`0.0..1.0`)
- `Tuning.LocalMapObservationTimeoutS` (`0.01..10.0`)
- `Tuning.LocalMapObservationDecayS` (`0.05..30.0`)
- `Tuning.LocalPlannerReplanPeriodS` (`0.01..10.0`)
- `Tuning.LocalPlannerSearchHorizonM` (`0.05..20.0`)
- `Tuning.LocalPlannerSearchNodeBudget` (`32..200000`)
- `Tuning.LocalPlannerMaxOutputWaypoints` (`1..64`)
- `Tuning.LocalPlannerSegmentCellHorizon` (`2..256`)
- `Tuning.LocalPlannerBlockedTimeoutS` (`0.01..60.0`)

### Foot terrain

- `Tuning.FootTerrainSwingMarginM` (`0.0..0.15`)
- `Tuning.FootTerrainSwingMaxLiftM` (`0.0..0.12`)
- `Tuning.FootTerrainSwingBlend` (`0.0..1.0`)
- `Tuning.FootTerrainStancePlaneBlend` (`0.0..1.0`)
- `Tuning.FootTerrainStancePlaneDzMaxM` (`0.0..0.05`)
- `Tuning.FootTerrainStanceGroundMinSamples` (`1..kNumLegs`)
- `Tuning.FootTerrainSwingXYNudgeMaxM` (`0.0..0.08`)
- `Tuning.FootTerrainSwingXYNudgeWindowCells` (`0..8`)
- `Tuning.FootTerrainSwingXYNudgeTauMin` (`0.0..1.0`)
- `Tuning.FootTerrainSwingXYNudgeBlend` (`0.0..1.0`)

### Fusion

- `Tuning.FusionContactDebounceSamples` (`1..16`)
- `Tuning.FusionTouchdownWindowMs` (`1..2000`)
- `Tuning.FusionContactHoldWindowMs` (`1..4000`)
- `Tuning.FusionTrustDecayPerMismatch` (`0.0..1.0`)
- `Tuning.FusionPredictiveTrustBias` (`0.0..1.0`)
- `Tuning.FusionSoftPoseResyncM` (`0.0..0.5`)
- `Tuning.FusionHardPoseResyncM` (`0.01..2.0`)
- `Tuning.FusionSoftOrientationResyncRad` (`0.0..1.5`)
- `Tuning.FusionHardOrientationResyncRad` (`0.05..3.14`)
- `Tuning.FusionSoftContactMismatchRatio` (`0.0..1.0`)
- `Tuning.FusionHardContactMismatchRatio` (`0.0..1.0`)
- `Tuning.FusionCorrectionHoldSamples` (`1..32`)
- `Tuning.FusionCorrectionStrongReleaseFactor` (`0.1..1.0`)
- `Tuning.FusionCorrectionSoftReleaseFactor` (`0.1..1.0`)

### Gravity feedforward (joint-angle, opt-in)

Small biases on commanded servo angles after IK from IMU gravity direction (quasi-static gates) and per-leg stance/contact context. Uses FK-consistent static torques and a nominal position-loop stiffness map (see `joint_angle_gravity_feedforward`). **Default off**; set `Tuning.GravityFeedforwardEnabled = true` and tune scales for your platform. Does not command torques directly.

- `Tuning.GravityFeedforwardEnabled` (`bool`, default `false`)
- `Tuning.GravityFeedforwardMaxGyroRadps` (`0.0..5.0`, default `0.35`) — reject new compensation input when ‖gyro‖ exceeds this; with LPF enabled, the prior bounded correction decays to zero
- `Tuning.GravityFeedforwardAccelNormMarginMps2` (`0.0..20.0`, default `1.5`) — require |‖accel‖ − g| ≤ margin; `0` disables the check
- `Tuning.GravityFeedforwardScaleCoxa` (`0.0..4.0`, default `0`) — multiplier on modeled coxa Δq (model keeps coxa at 0 today)
- `Tuning.GravityFeedforwardScaleFemur` (`0.0..4.0`, default `1`)
- `Tuning.GravityFeedforwardScaleTibia` (`0.0..4.0`, default `1`)
- `Tuning.GravityFeedforwardStiffnessGainScale` (`0.05..20.0`, default `1`) — scales ωₙ² only in the analytical fallback denominator; **&lt; 1** increases predicted Δq. Not applied to explicit actuator stiffness reported by the bridge.
- `Tuning.GravityFeedforwardDeltaLpfTauS` (`0.0..0.5`, default `0`) — first-order low-pass time constant on femur/tibia Δq per leg; `0` disables. Uses configured control-loop elapsed time, starts from zero, and filters gate/contact rejection toward zero instead of bypassing the filter. Explicit disable or invalid joint feedback clears state immediately.
- `Tuning.GravityFeedforwardIncludeFootReaction` (`bool`, default `true`) — equal-share `m_body·g / N_stance` support along world +Z, mapped to each leg frame
- `Tuning.GravityFeedforwardIncludeSelfWeight` (`bool`, default `false`) — compensate descendant-link weight on both stance and swing legs, using measured joint posture. Valid feedback is required even in Full mode. Foot-reaction compensation remains stance/contact-only. Coxa yaw compensation is not modeled.
- `Tuning.GravityFeedforwardMaxDeltaCoxaRad` (`0.0..0.5`, default `0.08`)
- `Tuning.GravityFeedforwardMaxDeltaFemurRad` (`0.0..0.5`, default `0.12`)
- `Tuning.GravityFeedforwardMaxDeltaTibiaRad` (`0.0..0.5`, default `0.12`)

**Deprecated:** `Tuning.GravityFeedforwardGainCoxaRad`, `Tuning.GravityFeedforwardGainFemurRad`, `Tuning.GravityFeedforwardGainTibiaRad` — if any of these keys are present under `[Tuning]`, the parser logs a one-time warning; they are **not** applied (use `Scale*` keys instead).

The September 2026 virtual-work audit corrected the holding-torque sign, removed
the proximal coxa weight from the femur moment, and aligned the tibia model with
the simulator's combined tibia+foot body (mass at the rigid shaft centre). A foot
point mass is not added a second time. Hardware mass/COM and servo stiffness
still need calibration. The physics bridge now supplies sampled nominal
per-joint stiffness in Nm/rad; the angle conversion uses `holding torque / Kp`
when that calibration is available, instead of the distal point-mass proxy.
Temporary numerical-retry gain reductions are excluded. These are previous
accepted-state gains, not a prediction of the next contact configuration.
Absent calibration (including legacy PGS) retains the analytical fallback.
Existing angle clamps and compensation scale/IMU gates remain unchanged.
Existing enabled
reaction-feedforward configurations can therefore behave differently after this
correctness fix and must be requalified; default feedforward remains disabled.

**Harness tuning (physics sim):** [`scripts/sweep_gravity_feedforward_stand.sh`](scripts/sweep_gravity_feedforward_stand.sh) runs `test_gravity_feedforward_stand_quiescence` on the production proximal plant over a small scale grid with `HEXAPOD_FF_CSV=1`. Optional env overrides: `HEXAPOD_FF_SCALE_FEMUR`, `HEXAPOD_FF_SCALE_TIBIA` (harness defaults `0.30`), `HEXAPOD_FF_STIFFNESS_GAIN_SCALE` (default `0.62`), `HEXAPOD_FF_DELTA_LPF_TAU_S` (default `0.08`), `HEXAPOD_FF_USE_CODE_DEFAULTS`. This is a bounded-quiescence/nonregression screen; passing it does not demonstrate that feedforward improves standing or qualify the default-off feature for hardware.

## Consumer mapping summary

- Transport/calibration/runtime mode: `hexapod-server/src/app/hexapod-server.cpp`
- Control behavior mapping: `hexapod-server/src/control/control_config.cpp`
- Runtime loops and modules: `hexapod-server/src/control/robot_runtime.cpp`, `control_pipeline.cpp`, `navigation_manager.cpp`, `safety_supervisor.cpp`, `command_governor.cpp`

## CLI override precedence (effective config)

After TOML parsing, `hexapod-server.cpp` applies CLI overrides for:

- telemetry enable/host/port/rate/geometry resend interval
- investigation toggles
- log file / console-only behavior

Then effective telemetry compatibility fields (`telemetryUdp*`, periods) are recomputed.

### Sonar diagnostics CLI (no TOML settings in this phase)

Opt-in `--sonar-host`, `--sonar-ca-file`, `--sonar-client-cert` and
`--sonar-client-key` must be provided together; `--sonar-port` is optional
(default9874,1..65535). `--sonar-mode poll|stream` selects polling (default)
or the opt-in push/freshness-fence experiment, with the same required credentials.
These options configure only the telemetry publisher's
background observation worker. Telemetry must be enabled, and no sonar
connection is attempted by default. They do not select motor transport or
change estimator, safety, height or gait configuration unless the separate
experimental height-aid opt-in is supplied. See
[usage and freshness boundaries](../hexapod-server/README.md#sonar-observation-telemetry-opt-in).

Mount annotation: `--sonar-position-m X Y Z` (metres, each component within
±1) and `--sonar-axis X Y Z` (normalised non-zero beam vector) are paired.
Frame: body +X forward, +Y left, +Z up; position is the acoustic origin.
Absent settings never invent a physical mount or calibration.

`--sonar-source physical|physics-sim` defaults to physical TLS. Physics-sim
requires the explicit mount, Runtime.Mode=physics-sim and its matching
127.0.0.1 endpoint; port defaults to 9871. TLS options and streaming are rejected
for this local simulation-only source. No source selection changes control.

Experimental opt-in: `--sonar-height-aid` requires an explicitly supplied
`--sonar-ground-z-m Z` (finite, |Z|≤10), `--confirm-sonar-ground-return`,
paired mount settings and an enabled, mode-matched sonar source. Ground options
without the aid flag are rejected. Physical aiding is restricted to serial
runtime; simulated aiding to the matching physics-sim runtime. Telemetry is
mandatory. Default remains off; no TOML/default-profile promotion.
This stationary-STAND aid gates on support, attitude, sample age and innovation,
and limits its Z correction and release rate.
Separately, `--sonar-walk-height-aid` requires `--sonar-height-aid` and permits
guarded WALK on the declared flat ground. Defaults remain off and existing
STAND-only launches are unchanged. WALK uses bounded pose/support history,
receipt-age motion uncertainty and predicted-leg obstruction rejection, with
the same bounded Z correction. It does not qualify a physical sensor or enable
motors. Physical walking and MTF shadow qualification remain deferred.
See [limits and estimator-frame meaning](../hexapod-server/README.md#experimental-sonar-height-aid-opt-in).

Optical-flow observation is separately disabled by default.
`--flow-host`, `--flow-ca-file`, `--flow-client-cert` and `--flow-client-key`
are required together for authenticated physical streaming; `--flow-port`
defaults to 9875. Telemetry must be enabled. The optional paired mount set
`--flow-position-m`, `--flow-axis-x`, `--flow-axis-y` requires all three,
bounded origin and orthogonal normalized axes.
`--flow-source physics-sim` requires explicit mount and the runtime's matching
loopback physics endpoint (default9871), with no TLS. It cannot silently
replace a physical source. Observation alone has no estimator authority.
[Fields, examples and limitations](../hexapod-server/README.md#optical-flow-observation-opt-in).

Experimental velocity fusion has mutually exclusive `--flow-velocity-shadow`
and `--flow-velocity-aid` opt-ins. Both require a complete source/mount,
`--confirm-flow-calibration`, `--flow-ground-z-m` (finite, ±10 m), and
`--flow-rotation-model uncorrected`. Ground Z is the estimator-world plane,
not a range bias. Shadow makes no estimate change. Aiding is allowed only with
matching physics-sim source/runtime; physical aiding is rejected before source
or hardware initialization and independently by the core filter. Physical
shadow also rejects missing independent mapped body gyro. No arming flag exists.
The new native body-IMU shadow below can supply that gyro in diagnostic copies
only; it does not remove the physical activation guard.

| CLI setting | Default | Bounds |
| --- | --- | --- |
| `--flow-scale X Y` | 1, 1 | Each signed magnitude 0.25–4 |
| `--flow-range-offset-m` | 0 | ±0.10 m |
| `--flow-std-at-1m-mps` | 0.01 | 0.001–0.20 m/s |
| `--flow-height-std-m` | 0.02 | 0.001–0.10 m |
| `--flow-gyro-std-radps` | 0.01 | 0.001–0.10 rad/s |
| `--flow-base-std-mps` | 0.10 | 0.02–0.30 m/s |
| `--flow-min-quality` | 20 | Integer 1–255 |

Orphan fusion settings, non-finite values, incomplete mount/confirmations and
unsupported rotational model are rejected. These CLI-only opt-ins do not
change existing TOML profiles. Correction is bounded world-planar velocity
only: no X/Y position, heading, validity or timestamp promotion. Declared noise
and conditional covariance are not calibrated full-state uncertainty.
[Model, safeguards and tests](../hexapod-server/README.md#experimental-planar-velocity-fusion-opt-in).

### Native body IMU / relative odometry shadow CLI

`--body-imu-host`, `--body-imu-ca-file`, `--body-imu-client-cert` and
`--body-imu-client-key` are required together, with enabled telemetry.
`--body-imu-port` defaults to 9876 (1–65535). This is the new HXI2 binary
sensor protocol, not the legacy Python IMU JSON feed. Without the following
opt-ins it is observation-only; no parsed TOML/default profile enables it.

`--body-imu-shadow` additionally requires `--confirm-body-imu-mount`,
`--body-imu-axis-x X Y Z`, `--body-imu-axis-y X Y Z`,
`--body-imu-quaternion-model sensor-to-world-wxyz`, and
`--body-imu-gyro-bias-radps X Y Z`. Axes are normalized, finite and orthogonal;
sensor Z is X cross Y in body forward/left/up. Bias is body-frame rad/s, each
component within ±0.1. Confirmation is an assertion, not physical qualification.
`--body-imu-gyro-std-radps` defaults to 0.01, allowed 0.001–0.10.

`--relative-position-shadow` requires body IMU shadow **and** complete
`--flow-velocity-shadow`. It integrates accepted candidate planar velocity into
local segments only; gaps/rejections reset the origin of the next segment.
There is no continuous position, absolute yaw, navigation or control authority.
Body IMU shadow cannot coexist with `--flow-velocity-aid` or replace the
simulated flow gyro. Source/replay/mount metadata stays explicit.

IMU shadow requires a 3-sample STAND gravity/tilt/contact alignment, raw/gyro
freshness and bounded motion. The 30 ms acquisition budget is explicitly
assumed; host receipt times are not acquisition timestamps. All signals are
in shadow copies: raw/control IMU, pose, velocity, validity, bus health,
contacts, safety and arming remain unchanged. Recorded gyro is allowed in
shadow only. [Examples, limits and tests](../hexapod-server/README.md#authenticated-body-imu-and-relative-odometry-shadow-opt-in).
