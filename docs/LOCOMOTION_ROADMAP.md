# Locomotion roadmap

Planning baseline 2026-12-02. The
[handoff review and near-term implementation plan](PLAN_WAVE_SWING_EXECUTION.md#locomotion-review-and-implementation-plan-2026-12-02)
defines the current fixes. This roadmap starts from that work and carries it
through a repeatable level-floor release, a wider operating envelope and
terrain-aware navigation.

**Physical work is deferred.** The active campaign covers simulation,
host-side fixtures, and documentation. Sensor work on the robot, rail-off
bench checks, powered trials and the floor pilot remain parked. The
physical stages below record the sequence for a later restart.

## Outcomes and dependencies

| Outcome | Work that can proceed now | Required evidence before advancing |
| --- | --- | --- |
| Trustworthy gait execution | Finish the current owner fixes and qualify restart. Write the common gait contract and replay expectations in parallel. | A committed recovery and loaded handback within the original deadline. Consecutive exchanges, normal stop, airborne reversal, and fault priority all exercised. |
| Repeatable level-floor simulation release | Build a small command catalogue, assess telemetry coverage and set up paired runs. | WAVE, TRIPOD and RIPPLE operating envelopes established on the same plant and estimator baseline. One supported configuration with documented limits and a rollback profile. |
| Supervised physical pilot (deferred) | Prepare simulated or mocked test tools, calibration records and trace formats. | Separate operator approval, current hardware preflight and a qualified supported stance. Motion authority follows the available physical evidence. |
| Useful speed, stride and battery life | Use simulation shadow measurements to identify where useful stroke is lost and build the comparison protocol. | Simulation candidates improve a named point while preserving the admitted floor envelope. Physical battery and endurance claims wait for the deferred pilot and measured actuation. |
| Terrain-aware walking and navigation | Develop sensor timing and geometry fixtures, replay obstacle cases and define the command interface. | Simulation needs useful terrain observations and a response to stale or unknown patches. Physical admission follows the deferred level-floor pilot and sensor validation. |

The active critical path is reliable release and handback, followed by a
level-floor simulation baseline. Replay tooling, observation-only capacity
measurement, and software preparation can proceed alongside it. Simulated
terrain work can also proceed. The physical branch resumes separately after
the deferral is lifted.

## 1. Consolidate the gait execution contract

1. Finish the [current five batches](PLAN_WAVE_SWING_EXECUTION.md#further-work)
   with one exposed successful WAVE recovery, the existing successful
   TRIPOD stop, and airborne stop and reversal in both gait families.
   Add a hard-fault positive case to prove that recovery never outranks
   inhibit or torque cut. Record the selected baseline and its known misses.
2. Inventory the remaining release owners across the scheduler, stability
   governor, WAVE executor, TRIPOD exchange and body controller. For each
   transition specify which layer can propose, reserve, commit, observe,
   settle and hand back a step. Retain one active authority for each
   committed exchange. Trajectory fitting, IK and rate limits consume
   that decision. The scheduler advances from observed completion or a
   bounded failure result.
3. Generalise the validated contract gradually. Keep each gait's existing
   sequence and duty behaviour in the first comparison. Add WAVE, RIPPLE
   and TRIPOD adapters in separate changes. Reuse the same immutable
   release context, sampled evidence, deadline and outcome semantics.
   Preserve the reference route and explicit rollback while each adapter
   is compared. Retire an experimental path only after its unique cases
   have coverage on the selected implementation.
4. Treat stop, restart, reversal, change of gait, low demand, yaw and
   mixed translation as first-class intent changes. Test stops while
   preparing, lifting, descending and transferring load. Verify bounded
   settlement, viable support, no competing release, and a fresh restart
   proof. Store outcome identity until downstream consumers acknowledge it.

The milestone is a full sequence of repeated exchanges whose release and
return verdicts explain actual movement. A route that never attempts a
return provides noninterference evidence. A successful stop and a successful
restart each need their own result.

## 2. Make simulation qualification routine

Build a staged test catalogue and make each run answer a specific question.

| Screen | Required cases and observations |
| --- | --- |
| Fast invariants | Command and clock identity, fixed support anchors, fresh contact evidence, feasible joint rate, absolute deadlines, stale observations, early touchdown, failed commit, competing releases and fault priority. Use deterministic cases that require execution of the path under test. |
| Controlled replays | Keep the failure target and independent passing comparison. Store command stream, model and solver revision, binary and configuration identity, sensor timestamp rules, initial state and digest. Restore a short suffix only when controller, estimator and plant restore the reference behaviour together. |
| Level-floor matrix | Stand and idle, starts/stops, very slow travel, steady forward/reverse, both strafes, both yaw directions, diagonals, mixed yaw and translation, and gait changes. Include intentional command refusals outside the supported envelope. Run with each intended profile at the tested body heights and request ranges. |
| Disturbance matrix | Perturb initial phase, heading and height, touchdown timing, friction and contact order. Include missing contact samples, delayed observations, clock or link interruptions and solver holds as separately attributable cases. Keep development and withheld cases distinct. |
| Release checks | Full mixed and long routes, repeated results on a supported host, healthy and fault-positive safety cases, progress accounting and measured timing with qualification tracing isolated. Record the declared software test matrix and known limits with the selected release. |

The live inventory of what each screen covers today, and the telemetry gaps,
is in [QUALIFICATION_CATALOGUE.md](QUALIFICATION_CATALOGUE.md). Disturbance-matrix
development vs withheld host screens are listed in
[DISTURBANCE_MATRIX.md](DISTURBANCE_MATRIX.md).

Use the current suite's thresholds in its existing scope. Report useful
body progress along the commanded direction separately from lateral drift
and yaw error. For each operating point retain clearance, contact before
lift and after touchdown, stance slip, chassis height and tilt, reserved
reach, joint angles and rates, solver holds, and control timing. Record
what the gait actually attempted, including an intentionally deferred
step. Reassess a threshold in a separate documented decision if new
measurements change its interpretation.

Run targeted deterministic cases for changes, a small fixed route set for
a candidate, and the broader matrix at a release decision. Add capacity
or long-run repeats where the result can change the decision. Investigate
timing misses with controller, estimator, transport and simulator durations
separated. A successful simulation qualification produces a named profile
and a rollback configuration. A physical pilot remains a separate gate.

## 3. Qualify gaits as operating envelopes

For each gait, map where starts, stops and sustained motion meet the floor
gates across commanded speed, direction, yaw, cadence and body height.
Begin with the supported default conditions and expand one axis at a time.
Record both the limiting leg and the limiting mechanism.

The live table of tested conditions and margins is
[GAIT_OPERATING_ENVELOPES.md](GAIT_OPERATING_ENVELOPES.md)
(`scripts/list_gait_operating_envelopes.py`). Observation-only; defaults
stay off.

- Use WAVE as a candidate for measured slow movement and recovery on
  conditions where its support and clearance evidence passes.
- Verify TRIPOD for useful steady-travel speed at the joint-rate and
  current margins that the measured platform can sustain.
- Qualify RIPPLE through the same pipeline before using it as an automatic
  transition or degraded mode. Its benefit needs a repeatable test.
- Establish which commands are unavailable at a given operating point.
  Let the governor reduce a request or stop where the current support
  and motion budget cannot admit it.
- Add automatic gait selection only after the fixed-gait envelopes
  overlap. Use explicit entry and exit conditions, hysteresis, and
  handback at a safe support boundary. A selection experiment must show
  useful benefit over fixed profiles and avoid mode chatter.

The deliverable is a table of tested conditions and margins. It should be
possible to choose a simple default profile even if automatic selection is
deferred. Update the algorithms and config reference with what is supported.

## 4. Verify hardware and sensor transfer (deferred)

Use the [powered bring-up record](FIRST_POWERED_BRINGUP.md) as the source
for completed hardware stages and procedural gates. Only the software
preparation below is active. Recheck the installed hardware and calibration
when physical work is resumed with separate approval.

1. Prepare the software-only setup. Save the executable and configuration
   that produced each result. Use host-side simulation or mocks to verify
   firmware compatibility, link leases, telemetry time alignment, watchdog
   terminal state and software recovery. Record observation age and quality
   alongside motion targets. Exercise loss of server, bridge and valid
   actuation leases in those fixtures.
2. Establish a physical observation contract. Check joint order, sign,
   neutral, stops and linkage motion. A command echo records target
   state. Physical position evidence requires a measurement. Foot
   switches detect contact when qualified. They cannot measure the
   distribution of the chassis load. Verify IMU axes and bias, range
   offsets, optical-flow signs, quality and dropout on the intended
   surfaces. Keep electrical telemetry separate from per-leg force
   inference.
3. Obtain supported observations before floor motion. Reuse the existing
   current, voltage and cutoff procedure. Record supported stance, load
   transfer, settlement and stop. Measure actual toe clearance and body
   movement with synchronised external reference for the pilot. Use
   measured speed, floor interaction and supply behaviour to check that
   the simulated actuator and stance model are representative.
4. Progress to a supervised level-floor pilot with a short, conservative
   move under a separately approved setup. Use explicit limits on speed,
   pose, run length and the available evidence. Advance through straight
   motion, stop, restart, then reverse, strafe and yaw. Require independently
   demonstrated shutdown and a clear recovery procedure before widening the
   test. Compare observed conditions against the simulated envelope.
5. Expand the untethered profile only after repeatable pilot results.
   Exercise link and sensor degradation in simulation first and qualify
   the selected physical mechanisms independently. Archive approved bench
   and floor receipts. Revisit model parameters when hardware measurements
   show a material discrepancy and rerun the previously admitted cases.

## 5. Improve stride, speed and endurance within the envelope

Use the [progress and capacity campaign](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md)
for the earlier results. Start with observation and rank the limitations
by time spent at the limit. The live observation map of §5.1 accounting
fields to harnesses/traces is
[STRIDE_CAPACITY_OBSERVATION.md](STRIDE_CAPACITY_OBSERVATION.md)
(`scripts/list_stride_capacity_observation.py`).

1. Measure each stride from actual liftoff and touchdown. Separate
   commanded stroke, achievable stroke, the portion used for propulsion,
   sideways movement, and time lost to unload, wait, slip and settle.
   Track the limiting joint's rate and command clipping. Show simulated
   torque headroom with its model provenance and report physical supply
   sag, current and thermal observations independently.
2. Test one intervention at a time. Start with recovering useful stroke
   from a better placed foothold or earlier load transfer when reach
   runs out. Vary stride and cadence separately when speed is the
   measured limiter. Allow rate and stance margin to set sustainable
   stride length as direction and yaw change. Compare clearance and
   stop performance at the original demand as well as at higher demand.
3. Add repeat runs near the envelope boundary and a sustained route for
   the candidate selected for that operating point. Verify sensitivity
   to friction, starting pose and recovery events. On hardware compare
   sustained progress and electrical energy per distance where the
   data support it. Compare across battery and temperature conditions
   only within the approved test limits.
4. Make visualiser and logs show the cause of lost progress. Useful
   channels are operating phase, active owner and deadline, commanded
   and measured motion, contact quality, remaining reach and rate
   budget, and terminal reason. Reuse the existing telemetry path and
   show unavailable measurements as unavailable.

The deliverable is a larger measured envelope or a documented mechanical,
electrical, observation or control limit. Use the latter to decide whether
to invest in actuators, sensing, contact planning or estimation.

## 6. Coordinate navigation with executable footholds

Use the [navigation campaign](NAVIGATION_INTERACTION_CAMPAIGN.md) for goal
handling and the [matrix ToF plan](MATRIX_TOF_TERRAIN_FUSION_PLAN.md) for
the sensor investigation. Start with planners and simulated observations.
Pure-interface slices:
[navigation executable footholds](NAVIGATION_EXECUTABLE_FOOTHOLDS.md) (§6.1),
[simulated terrain observations](NAVIGATION_TERRAIN_OBSERVATIONS.md) (§6.2),
and [terrain foothold admission](NAVIGATION_TERRAIN_FOOTHOLD_ADMISSION.md)
(§6.3). Defaults off; no live adapter or sensor authority yet.

1. Have navigation request body motion within the current qualified
   envelope. Return executable progress, a feasible adjustment, or a
   stop reason to the goal planner. Start with straight approach,
   turn-and-walk for longer goals where it is feasible, and short
   lateral correction where the gait has verified control. Exercise
   cancel, goal replacement, blocked plan, overshoot and final settling.
2. Represent local terrain with ground estimates, uncertainty, observation
   time and unknown space. Calibrate sensor frames and timing first.
   Test planes, slope changes, edges, low obstacles and missing returns
   with matched simulated observations and reference. Add terrain
   information only when it measurably improves foot placement or
   reduces the number of plausible ground explanations.
3. Admit terrain footholds using known reach and an executable support
   sequence. Start with modest height changes. Require clearance on
   descent, a reachable backup or stop, and fresh contact confirmation.
   Test disagreement between mapped height and touchdown on controlled
   terrain before granting sensor authority. Let perception influence
   proposals while the measured owner retains release authority.
4. Add autonomous gait choice, endpoint replanning and bounded recovery
   around obstacles only after those separate capabilities pass.
   Benchmark direct travel, sideways correction, obstacle negotiation
   and fallback with the same stop and occupancy rules. Progress the
   released terrain envelope one new condition at a time.

## Body and foothold planner

The [implementation plan](PLAN_BODY_AND_FOOTHOLD_PLANNER.md) specifies a
bounded planner for one WAVE exchange and a conditional next foothold. The
fixtures and pure search can start now. Live simulation waits for the
handoff clock, acknowledgement and terminal-outcome fixes. Use the existing
owner and plant as the comparison. The plan records when a larger solver
would earn its cost. The
[later-stage handoff](PLAN_BODY_AND_FOOTHOLD_PLANNER.md#later-stage-handoff)
gives the implementation order and exit evidence for the next agent.

## Campaign record

For each batch record the commit, flags, scenario, what executed, measured
outcome, open limitations and the next decision. Link the trace or compact
fixture and publish the supported profile only after its stated gate.

- Control batches 1–5 on PR #555 tip `9ea6759` are closed for the WAVE
  ownership/clock Further-work queue (see plan Further work). Defaults stay
  off.
- Complementary §2 inventory:
  [qualification catalogue](QUALIFICATION_CATALOGUE.md) and
  `scripts/list_qualification_catalogue.py` (observation-only; no default
  promotion). Next complementary depth: fill level-floor and disturbance
  gaps called out there, still without promoting flags.
- Complementary §3 inventory:
  [gait operating envelopes](GAIT_OPERATING_ENVELOPES.md) and
  `scripts/list_gait_operating_envelopes.py`. WAVE slow/recovery and TRIPOD
  steady seeds mapped; TRIPOD reverse (direction), spot ±yaw, WAVE height
  ladder retains, TRIPOD 0.20 m/s joint-rate margins, TRIPOD ±Y strafe
  (compass left/right @ 0.05 m/s), TRIPOD forward-diagonal (±π/4) and
  reverse-diagonal (±3π/4) compass @ 0.05 m/s, WAVE ±Y strafe (@ 0.05),
  RIPPLE fixed-gait slow seed (`gait_compare_ripple` @ 0.06 m/s) plus reverse
  (−X @ 0.06), ±Y strafe (@ 0.05), diagonals (fwd ±π/4 / rev ±3π/4 @ 0.05),
  and spot ±yaw (@ 0.45 rad/s), governor refusal boundaries (aggressive
  attenuation + command-timeout hard-stop), limiting-leg retains on TRIPOD
  0.20 m/s forward/reverse (L1 / L3 workspace hits), and cadence operating
  points (speed-coupled ~0.79 Hz default at 0.20 m/s plus governor-scaled
  attenuation) catalogued; independent plant fixed-speed/Hz sweep
  documented as blocked with host-forced cadence_scale substitute;
  observation-only stubs `level_floor_sim_candidate_v0` /
  `level_floor_sim_rollback_v0` name a candidate config, known limits, and
  rollback pointer (defaults still off; not release-ready; RIPPLE still not
  default). §3 may pause for §5 capacity work while plant independent
  cadence / higher-speed strafe / limiting-leg breadth remain deferred.
- Complementary §5 observation inventory:
  [stride capacity observation](STRIDE_CAPACITY_OBSERVATION.md) and
  `scripts/list_stride_capacity_observation.py` (observation-only; walk_distance
  JSON emits latched/used stroke fields; completed-stride table via
  `scripts/analyze_completed_strides.py` on opt-in capacity traces, with
  servo-capacity limiting-joint join and `--boundary actual_contact` /
  `--boundary compare`). Limiter ranking via
  `scripts/rank_stride_limiters.py`; first sim-only candidate
  `tripod_forward_workspace_stance_shift_v0` =
  `HEXAPOD_NOMINAL_STANCE_SHIFT_SCREEN=1` (defaults still off; WAVE risk).
  Next-limiter ±X A/Bs: hold-off diagnostic-only; unload-hold rejected for
  unload; stroke_clamp has no dedicated lever; stance-shift keep-opt-in on
  TRIPOD ±X. Sustained (step_limit 1800) + slow-forward clearance retain under
  the same opt-in; defaults still off; WAVE screens forbidden. Workspace
  stance-shift frozen opt-in; physical supply deferred with the pilot.
- §6.1: [navigation executable footholds](NAVIGATION_EXECUTABLE_FOOTHOLDS.md)
  — pure `nav_executable_motion` Progress/Adjust/Stop against the §3 TRIPOD
  envelope seed: straight, turn-and-walk, short lateral, plus lifecycle
  fixtures via `evaluateLifecycle`.
- §6.2: [simulated terrain observations](NAVIGATION_TERRAIN_OBSERVATIONS.md)
  — pure `nav_terrain_observation` fixtures for plane / slope / edge / low
  obstacle / missing returns with uncertainty, time, and unknown space;
  `sensor_authority` always false.
- §6.3: [terrain foothold admission](NAVIGATION_TERRAIN_FOOTHOLD_ADMISSION.md)
  — pure `nav_terrain_foothold_admission`: modest height, reach, descent
  clearance, backup/stop, fresh contact; map/touchdown disagreement refuses;
  perception proposes, measured owner retains release.
- §6.4: [gait choice / obstacle recovery](NAVIGATION_GAIT_OBSTACLE_RECOVERY.md)
  — pure `nav_gait_obstacle_recovery`: WAVE↔TRIPOD hysteresis as data,
  endpoint replanning within bounds, bounded lateral recovery with
  clear/exhausted entry–exit. RIPPLE selection stays manual.
- §4.1: [hardware software-only prep](HARDWARE_SOFTWARE_PREP.md)
  — pure `hardware_software_prep` host fixtures for firmware compatibility,
  link leases, telemetry time alignment, watchdog terminal state, and
  software recovery (server/bridge/actuation lease loss). Physical deferred;
  defaults off (`scripts/list_hardware_software_prep.py`).

### Integration review (2026-12-02)

The local review branch keeps the stack through the pure navigation fixtures
(`34bf586`) plus the hardware-prep and disturbance-matrix host fixtures.
The runtime navigation commits remain on
`cursor/disturbance-matrix-depth-a600` at `3fae400`. The integration
branch keeps the measured handoff opt-in and limits foothold planning to
observation.

The reviewed code at `12a1423` passed 19 focused CTests, including live
WAVE and slow-forward clearance, tripod support and navigation. A fresh
repeated-diagonal pair scored 294/294 swings both ways with identical
physics digests and a booked planner observation. The test logs are in
`/var/tmp/hexapod-integration-ctest-20261202.log` and
`/var/tmp/hexapod-integration-replay.rQJAbO`. Full repository verification
and GitHub CI remain unscored on this integrated tree.

- **Navigation command adapter repaired through NavigationManager (opt-in).**
  Live `nav.goto` now calls `planOrBlock` before the executable tick, keeps
  the planned segment with the legacy bridge idle, and always settles final
  yaw (including Straight / coincident goals). Host cases cover occupied
  0.25 m goals, mid-route obstacle insertion, and yaw-only settle. Defaults
  stay off (`HEXAPOD_NAV_EXECUTABLE_LIVE` /
  `Tuning.NavExecutableFootholdsLive`). Terrain / obstacle runtime adapters
  remain deferred on the experiment branch.
- **Measured WAVE return (Phase 2 in progress).** Live Return now reserves
  landing confirmation from two fresh samples at the command cadence
  (`WaveStepExecutor::landingConfirmationReserveS`) inside the original
  absolute deadline, instead of always subtracting the full 80 ms grace.
  The fitter refuses a 6 mm descent in a 30 ms motion slot when Smoothstep
  would exceed the configured rate. Once touchdown search has begun, keep it
  if the original landing deadline fits inside the remaining Return budget.
  The repeated-diagonal replay passes 294/294 with foothold planning off
  and on, matches the passing reference physics digest, and confirms loaded
  handback after continuing the original landing. Host fixtures also cover
  a fitted short Return and an airborne-donor reversal.
- **Foothold planner live apply (opt-in).** Under
  `HEXAPOD_NATIVE_BODY_FOOTHOLD_LIVE` + measured-handoff, release revalidates
  the booked proposal from the issued state and may retarget the committed
  swing via `tryRetargetSwingTouchdown` when the XY shift is meaningful and
  still rate-feasible. The repeated-diagonal replay confirmed handback with
  both flag settings and did not exercise a changed touchdown target.
  Defaults stay off. See
  [planner replay review](PLAN_BODY_AND_FOOTHOLD_PLANNER.md#batch-5-repeated-and-interrupted-screens-2026-12-02).
