# Native fusion promotion: explicit preview, then simulation default

Started 2026-11-06. Lockstep is the default for supported physics-sim motion scenarios.

## Decision and scope

Promote the completed-interval height, planar velocity and tilt consumer in
stages. The first default target is **physics-sim only**. Serial/Wi-Fi physical
operation is a separate admission: simulated base XY, heading, joints and
vertical velocity are still retained in the qualified simulation contract.
Simulation success cannot qualify those physical channels.

The successful candidate is a **versioned simulation bundle**, not just a
filter swap: native acquisition/model, coherent base consumption, matched
height/reference handling, lateral response and corrected-demand gait scheduling
were tested together. A future public profile must select that bundle
explicitly and atomically. Do not make a collection of development environment
flags the permanent default interface or silently apply the fitted simulation
response to physical operation.

The fixed-5-ms simulation candidate passed its capped 200-total study. A
separate RobotRuntime consumer then passed six focused suites and three bounded
simulator profiles. Neither result establishes real-host scheduling or physical
admission. Preserve both records and their archived binaries; do not regrade
earlier failed campaigns or silently inherit a changed candidate's score.

Canonical evidence and details:

- [Fusion integration campaign](PRACTICAL_INTERVAL_IMU_INTEGRATION.md#completed-state-server-consumer--2026-11-06-engineering-integration).
- [Frozen simulation contract](testing-baselines/gates/practical-native-coherent-gait-demand-v1.json).
- [Server integration result](testing-baselines/hardware/practical-native-completed-runtime-integration-2026-11-06.json).

## Promotion sequence

### N1 — Same-input adapter equivalence

Run the previous test-local coherent probe and the new server consumer on the
same computed posteriors, same original query-time base histories and same
current raw safety. Feed the observer the unchanged keyed noise generator:
nominal, twice-variance range, persistent/shared and combined regimes. Use a
small fixed seed set, not another qualification campaign.

Compare acceptance, original sample/query/expiry, all body and joint fields,
frame/gauge conversion, independent raw IMU, conservative safety envelope and
component flags. No source wrapper is granted runtime admission by this test.
The observer may be synchronized by this test driver; this is **not** a host
latency or closed-loop uncertainty score. Keep the existing pre-transport
exclusion and deadline/epoch/queue-pressure tests.

Exit: agreement within 1e-12 on finite mapped values and identical decisions
for valid declared inputs, with all expected stricter rejection fences intact.
Any disagreement is investigated before adding a public selector.

### N2 — Real elapsed-time and scheduling contract

Measure actual monotonic elapsed time independently from virtual acquisition
timestamps. Record acquisition/ingress, query submission, worker completion,
projection, consumer and control deadlines. Distinguish service time from total
latency and nominal period from jitter. A 5-ms-old virtual timestamp is not a
measurement of host latency.

Start with a short bounded bench under idle and representative simulator load.
Inject late completion, queue pressure, duplicate ticks and consumer stalls;
confirm original-expiry revocation and three-distinct-query recovery. Do not
add blocking waits to control/estimation, renew timestamps, skip samples silently
or widen the 5-ms control-age limit to fit measurements. If the present expiry
falls exactly on the consumer tick, explicitly account for projection/control
time before claiming the estimate remains usable for actuation.

Exit: a reproducible acquisition-to-use timing contract with observed margins,
safe fail-closed behaviour, and no unexplained available-after-deadline result.
If it fails, fix scheduling/ownership first; a changed delay model needs its own
bounded behaviour comparison, not inherited fixed-lag qualification.

### N3 — Explicit simulation-only visual preview

After N1, provide a scenario-only lockstep preview while N2 continues to gate
the real-time default. Bind native acquisition and runtime to one registered
clock, keep 5-ms loop periods and corrections disabled, and select the already
tested coherent controller policy as a bundle.

Reject physical/async/replay transports, incompatible modes, competing aids,
wrong models and unsupported periods before opening transport. Do not silently
fall back to the old estimator after an admitted source fails. Make selected
estimator, acquisition age, validity, deadline failures and source identity
visible. Startup must remain withheld until evidence is ready, without counting
duplicate queries as recovery.

Exit: the opt-in scenario preview works, including controller and visualiser
telemetry, while the ordinary launch retains its current defaults. Interactive
control is outside this scenario preview. Before making a default decision,
check transitions, turn and WAVE with the proposed real-time timing policy.

### N4 — Simulation default decision

Review N1 and N3 for the lockstep default. Use N2 for a separate real-time
admission decision. Exercise the actual default entry point on the nominal
scenario and run the focused server, locomotion, protocol and visualiser
regressions once. Retain the 70% collection, height, drift, tilt, source
continuity and speed limits. A selector-only change can reuse the existing
qualification record. Changes to estimation, control, noise or delay
semantics require their own comparison.

Scope the default to validated motion-only scenarios on loopback physics-sim
with the supported solver and step configuration. Retain an explicit
old-estimator comparison selector. Report the selected policy at startup
and in telemetry. Interactive control, navigation scenarios, replay and
physical runtime are separate launch paths.

### N5 — Physical admission (deferred)

Requires separate authorization and measured clock/rate/mount/calibration,
range-surface bias, flow quality/height, commanded-versus-measured joint evidence,
heading/position observability and safety validation. No hardware operations are
authorized by this software campaign. Joint-package/global uncertainty is not
claimed by the marginal simulation qualification.

## Tracking

| Batch | Status | Admission effect |
| --- | --- | --- |
| N1 noisy-input adapter comparison | Passed: 8 histories, 1,496 applied outputs, 82,280 finite-value comparisons, zero difference | None |
| N2 actual elapsed-time/deadline contract | Pipeline completed the nominal scenario with stride-3 preview after the stop fix. Full-rate preview has recorded wall-slot failures | Real-time promotion remains open |
| N3 public visual preview | Lockstep completes the nominal scenario and handles the injected 12 ms pause. Hidden framebuffer verified the timing panel | Simulation scenario preview |
| N4 simulation default | Automatic lockstep, explicit legacy, and navigation routing verified through the stack launcher | Supported physics-sim motion scenarios |
| N5 physical admission | Deferred | No physical change |

Every result records tree/binary identity, fixed inputs/seeds, original timestamps,
gates, failures and decision. Preserve the existing dirty tree and frozen v16.

## First promotion batch — measured results

N1 runs the actual unchanged asynchronous observer with four keyed noise
families and seeds 1/73, 240 source endpoints per history. Both adapters receive
the same actually computed previous endpoint, not a retimestamped current value.
Changing base pose, joints and current raw safety exercise the mapping. All
1,496 applied outputs agree exactly across 82,280 compared finite values; all
1,920 acceptance decisions agree. This is adapter equivalence, not eight new
closed-loop qualification runs or expanded uncertainty coverage.

N2's first short bench uses real 5-ms scheduled ticks and separate monotonic
wall measurements. The current one-call-per-tick schedule has 187 usable
samples, **all with zero logical expiry headroom**. In this host run, 171/187
ingress-to-control durations exceed 5 ms; p99 is 5.325 ms, maximum 7.163 ms.
Ingress is recorded after sensor publication, so transport/acquisition costs
are not included. The original-expiry gate correctly revokes at the next
microsecond. This is a genuine scheduling blocker, not a reason to renew
timestamps, raise age limits or mark the ordinary launcher admitted.
The final-binary repeat has the same structural result: 187 zero-headroom
samples, 170/187 over 5 ms, p99 5.675 ms and maximum 5.943 ms. Both measurements
are retained; neither is a host admission or a statistical latency guarantee.

A **test-local dispatch/consume prototype** submits at acquisition and consumes
once at a fixed 2-ms phase. It does not poll for completion. Its 188 usable
samples have zero zero-headroom/over-5-ms samples; ingress-to-control p99 is
2.295 ms and maximum 2.308 ms. Original-expiry revocation still works. This is
promising evidence for phase coordination, not host scheduler qualification:
it uses a declared virtual acquisition clock, a synthetic bridge, and two test
estimator calls. It must not be copied into production by calling the underlying
stateful estimator twice for one raw sample.

### Next implementation: explicit observation dispatch and guarded consumption

1. Separate native observation ingress/query dispatch from base-estimator
   update. A simulation coordinator can dispatch immediately after the bus
   acquisition without running state fusion or the controller there.
2. Consume once at a declared phase, update the base estimator **once per new
   raw sample**, then run safety/control. Preserve exact cached base identity,
   source/boot/generation and the original posterior expiry.
3. Maintain a separate monotonic wall deadline ledger keyed to acquisition
   identity. Check actual elapsed time at consumption and before target
   submission, including projection/control costs; a planned virtual phase is
   not evidence that the host ran on time. Report command-application lag
   separately rather than extending the estimate lease to cover a queue.
4. Withhold late/missing results; no completion polling, control-thread wait,
   sample discard to hide loss or ideal-state fallback. Test overruns, phase
   jitter, duplicate ticks, worker/consumer stalls and epoch changes.
5. Run the same-input comparison and bounded transition/turn/WAVE screens with
   that actual coordinator. Only then expose the ordinary-server visual preview.

No production source/controller/estimator equations changed in this batch.
All selectors and defaults stay as before. Physical work remains deferred.

## Coordinator batch — live timing remains blocked

The API-only phased coordinator now dispatches observation work at acquisition,
updates the base estimator at most once per new source sample, and makes one
exact-current-query consumption attempt. Identity is checked at consumption
and handoff. The steady-clock lease starts before the simulator bus read and
includes the target-buffer copy. A rejected command cannot be staged on the
next bus write. Startup still withholds authority until observation warmup.
The existing two-bus-tick controller-to-plant ordering is retained; estimate
expiry is not extended to cover that separately staged application.

The normal threaded entry point rejects this single-owner setting. No public
selector, estimator/plant equations, expiry limit or default changed.

Nine focused suites pass, including the unchanged noisy adapter equivalence.
The synthetic coordinator bench records 188 handoffs with no sample over 5 ms
through control return (p99 2.258 ms, maximum 2.310 ms). An injected 6 ms wall
stall is withheld even at a logically valid 2 ms phase. Duplicate dispatch
and consumption cannot update the base twice or stage a second command.

The live simulator runs do **not** pass:

| Schedule | Transitions | Turn | WAVE |
| --- | --- | --- | --- |
| Fixed 2 ms phase | Rejected at step 66 | Rejected at step 61 | Rejected at step 57 |
| Fixed phase plus at least 1 ms after dispatch | 1,887 walking frames, then rejected at step 2,288 | Rejected at step 185 | Rejected at step 316 |

The fixed-phase rejections still had the previous observation endpoint. With
the additional margin, all three first rejections had the current endpoint
available to the observer. At those rejections dispatch alone cost
3.941 / 4.174 / 3.606 ms, respectively. The turn already spends over 5 ms
with the added wait, before control. The transition run collected 89.4% of
commanded travel **over its partial run**, not a passed motion profile.
All six runs had zero bus failures and zero source losses; each terminated
on a runtime safety/freshness fault without promoting late evidence.

Next isolate the two simulator exchanges (step response and native sensor
response), observer result-ready time, and control cost. Use that split to
test result-driven scheduling rather than another fixed sleep; if the bus
itself consumes the budget, reduce the acquisition transport tail first.
Preserve the original 5 ms gate and keep the public preview and defaults
withheld until the live gate passes.

See the [machine-readable coordinator record](testing-baselines/hardware/practical-native-phased-coordinator-2026-11-06.json).

## Result-driven scheduling and exchange split

The interval worker now wakes the outer simulation scheduler for the matching
epoch/query result. The scheduler keeps the nominal 2 ms phase and can wait
for that result until 4.5 ms from dispatch, reserving 0.5 ms for projection and
control. Wake-up neither consumes nor validates a result; the one consumption
attempt and original 5 ms handoff fence remain authoritative. No waits were
added to the estimator or control step, and command application order is
unchanged.

Ten server suites and the simulator native-acquisition test pass. The synthetic
wake bench made 188 handoffs, with no missed wake or >5 ms control return.
Wrong endpoints, revoked generations and expired waits cannot wake the
scheduler for an old result.

One headless live screen per profile and binary, all with result-driven
scheduling:

| Simulator | Transitions | Turn | WAVE |
| --- | --- | --- | --- |
| Before endpoint reuse | Passed 2,401 steps | Rejected at step 763; 362 walking frames | Passed 2,401 steps |
| After endpoint reuse | Rejected at step 428; 27 walking frames | Passed 2,401 steps | Rejected at step 1,061; 660 walking frames |

All six runs had zero source losses. In the rejected turn, dispatch cost
4.030 ms, including 3.470 ms for the step exchange and 0.369 ms for the
native sensor exchange. The two later rejections likewise spent 3.172 and
3.443 ms in the step exchange. None saw a matching wake before the cutoff.
These are round-trip timings, not proof that the solver itself accounts for
all that time. They rule out treating the second sensor exchange or a fixed
sleep as the only blocker.

Within one uninterrupted physics step, the previous substep's right camera
sample is reused as the next left sample. This removes a duplicate raycast at
each shared endpoint while retaining the same trapezoidal integration and
re-sampling at every new step/correction boundary. The before/after transition
captures match byte-for-byte for inputs, plant references and runtime
observations across 2,401 steps. Keep this exact optimization, but do not claim
it eliminated the timing tail: neither binary passed all three live profiles.

Next, correlate the step sequence across server send/receive and simulator
queue, solver, sensor and reply stages. Address the measured step-response
tail without moving the expiry origin or extending the lease. No preview,
default or physical authority is promoted.

See the [machine-readable exchange record](testing-baselines/hardware/practical-native-ready-exchanges-2026-11-06.json).

## Joined timing and matrix LiDAR work

Set `HEXAPOD_SERVE_STEP_TIMING=1` and `HEXAPOD_TEST_KEEP_SIM_STDIO=1` for the
headless phased-ready screen. The simulator buffers step timings and emits
them after traffic goes quiet. The test adds client and solver-stage timings
keyed to the same step sequence. Run
`hexapod-server/tools/summarize_native_step_timing.py` with Python 3 on the
combined logs. It checks the join and calculates durations within each process.
These opt-in traces are engineering evidence and can affect host timings.

| Traced screen | Result | First rejected sequence |
| --- | --- | --- |
| Transitions | Passed 2,401 steps | — |
| Turn | Rejected after 1,506 walking frames | 1,907 |
| WAVE | Passed 2,401 steps | — |
| Turn, with detailed solver stages | Rejected | 519 |
| Turn, after caching fixed beam coefficients | Rejected after 1,488 walking frames | 1,889 |

On sequence 1,907 the step exchange took 3.967 ms. Solver wall time was
2.644 ms, of which 2.602 ms was on-thread CPU. The native optical and sonar
acquisition work took 0.050 ms. On sequence 519 the step exchange took
7.216 ms. Collision preparation accounted for 3.727 ms of 4.619 ms solver
wall time, and matrix LiDAR refresh took another 2.130 ms. ADMM took
0.265 ms. The solver was healthy with four reported iterations and no
increment in rollback count. Collision preparation still combines inertia
refresh, broad phase, contact generation and manifold construction. The
trace does not identify the slowest part of that group.

The 64×8 scan and terrain sampling now share precomputed beam coefficients.
Pose transforms, ray order, range quantisation and capture cadence are
unchanged. A fixed 800-command wire replay produced identical LiDAR payloads,
including 257 distinct capture timestamps. Scan p50 was 313 → 292 µs and
p99 was 489 → 411 µs in this one comparison. Ten focused server suites and
four simulator suites passed. This replay exercised the built-in scene with
the default terrain-fusion setting.

The later turn rejection at sequence 1,889 reused a cached LiDAR frame.
Dispatch finished in 3.354 ms, within the 4.5 ms wake cutoff, but the worker
result available at consumption was still for the previous query. The
remaining diagnosis has two parts. Split collision preparation by stage on
the simulator side. On the server side, record monotonic input/query
submission, worker dequeue, result publication and waiter return for the
rejected sequence to distinguish a late result from a missing submission or
late wake. Preserve the 5 ms handoff fence and current application order
through both investigations.

See the [machine-readable timing record](testing-baselines/hardware/practical-native-step-split-2026-11-06.json).

## Lockstep preview and previous-endpoint pipeline — 2026-11-08

The public selector `--native-fusion lockstep|pipelined` runs a motion-only
scenario on loopback physics-sim at 5 ms simulated steps. It selects the
coherent controller bundle as a unit. The visualiser reads the selected
policy and applied estimate age from control telemetry. The observation
panel continues to report the separate observer output.

- **Lockstep** waits for the exact current query before control. Simulated
  time stays on that step during the wait. It retains the existing 2 ms
  logical control phase, the original evidence expiry and target
  application order. A 250 ms wall watchdog limits handoff acceptance.
- **Pipelined** consumes exactly the previous endpoint with its saved base
  state and the current independent raw safety sample. The previous query
  is taken before the current query is submitted. It uses 5 ms of simulated
  evidence age, inclusive at the original expiry, and never waits for the
  worker. Target publication must finish within 5 ms of the scheduled
  release. The command staging order adds one sample of evidence age at
  application relative to lockstep. A late or invalid handoff cannot stage
  a target.

All six headless screens passed with 2,401 steps each and zero source
losses, bus failures or runtime faults. The screens used the actual live
simulated sensor stream without injected model noise. They exercised the
unchanged locomotion and accuracy gates and are engineering evidence.

| Profile | Lockstep collection | Pipelined collection | Pipeline handoff p99 / max |
| --- | ---: | ---: | ---: |
| Transitions | 89.4% translation | 90.6% translation | 2.37 / 3.54 ms |
| Turn | 84.5% yaw | 84.5% yaw | 2.34 / 3.80 ms |
| WAVE | 90.8% translation | 91.3% translation | 2.37 / 3.38 ms |

Both public modes completed `native_fusion_preview.toml` and published
the expected 2 ms and 5 ms ages in the visualiser UDP stream. Lockstep
accepted one handoff beyond 5 ms during an injected 12 ms simulator pause.
The same pause stopped the pipeline with `native_phase_unavailable`, with
the observer still ready and the simulator bus healthy. Nine focused server
tests and three visualiser tests passed.

The existing `01_nominal_stand_walk.toml` stopped around 28.1 s on both
policies, just after an abrupt WAVE-to-STAND request. A lockstep rerun
confirmed a current result with fresh flow and available tilt. Estimated
planar speed reached 0.25356 m/s, above the observer's 0.25 m/s domain.
That invalidated both height and velocity despite a healthy bus. The
preview scenario zeros the walking request before entering STAND and
completed that transition. The nominal scenario and observer limits
remain the regression case for abrupt recovery.

Keep the pipeline opt-in. Before real-time promotion, isolate whether the
nominal stop transient comes from plant motion or the observation model,
then verify the chosen stop behaviour and timing under the normal
visualiser workload. The lockstep preview is available independently.

See the [machine-readable coordinator record](testing-baselines/hardware/practical-native-coordinators-2026-11-08.json).

## Nominal WALK→STAND recovery and preview rate — 2026-11-08

On the original lockstep run the rejected observation and raw simulator
sample both have timestamp 29,105,000 µs. Raw body-plane speed reached
0.252932 m/s, up from 0.243253 m/s one step earlier. The observer reported
0.253560 m/s with fresh flow and available tilt. That agreement points to
the plant response to the abrupt WAVE→STAND command. The estimator's
0.25 m/s domain check withheld height and velocity as designed.

The coordinated native modes now start an ordinary WALK→STAND request at
the last issued walking joint target. They ease into the standing target
over the existing gait transition duration, 350 ms in the test config.
The servo position and tracking clamps and final rate calculation still
apply. Safety and fusion-forced stand requests bypass the blend. The
scenario, estimator, observer bounds and simulator binary are identical.

The unchanged 30 s nominal scenario completed in lockstep with a
post-request peak of 0.183931 m/s and 5,948 accepted handoffs. The prior
preview scenario also completed. A hidden OpenGL framebuffer confirmed
that the timing panel shows lockstep and an applied age of 2.0 ms.

At full-rate UDP preview, a pipelined run stopped at 26.525 s before the
STAND request. The exact previous observation was ready and its height,
velocity and tilt were available. The instrumented follow-up stopped at
23.355 s. Its physics exchange alone took 5.105 ms and dispatch finished
5.666 ms after the scheduled release, with the exact observation again
ready. One pipelined run with
`--serve-preview-stride 3` completed the 30 s nominal scenario, with 5,947
accepted handoffs, 5 ms simulated evidence age and a post-request peak of
0.150401 m/s. This option sends scene frames at roughly 67 Hz while the
plant and sensors retain their existing cadence. The full-stack launcher
exposes the option for repeatable checks.

The stop fix closes the observed domain rejection. The pipeline remains
opt-in pending repeatable end-to-end timing with the renderer active. The
renderer check covered the initial capture. The 30 s lockstep run with
scene packets enabled completed after the capture, with 13 accepted
handoffs beyond 5 ms.

See the [machine-readable stop and preview record](testing-baselines/hardware/practical-native-stop-2026-11-08.json).

## Lockstep default for physics-sim scenarios — 2026-11-08

Supported physics-sim motion scenarios now select native fusion with
lockstep automatically. `--native-fusion legacy` selects the previous
runner and estimator. An explicit `lockstep` or `pipelined` request is
validated before opening the transport. The pipelined policy remains
opt-in under its existing real-time gate.

The 5 ms simulation step and the 5 ms host deadline govern different
things. Lockstep completes the matching observation and stages the
control target before advancing simulated time. Slow physics exchanges
reduce playback speed while preserving step size, evidence identity,
original expiry and target application order. The 250 ms wall watchdog
still limits handoff acceptance. An invalid or stalled cycle retains the
existing fail-closed behaviour.

The full-rate pipeline missed its wall slot with the matching observation
ready. In the instrumented case, physics exchange alone took 5.105 ms.
The nominal lockstep run with scene packets enabled finished all 30 s
of simulated time with 13 accepted handoffs beyond 5 ms wall time. The
original WALK→STAND case passed after the joint-target blend brought
post-request speed below the existing observer domain. The real-time miss
therefore blocks the real-time policy. Scenario promotion can use the
lockstep evidence and retain the existing simulated-time and locomotion gates.

The ordinary launcher completed the unchanged 30 s nominal scenario with
the visualiser active and full-rate scene packets. It took 38.641 s of
wall time from scenario start to finish. It recorded 5,948 accepted
handoffs, 2,056 beyond 5 ms wall time, with no post-startup fault and a
2 ms applied estimate age throughout the captured telemetry. The
WAVE→STAND peak was 0.183931 m/s.

The explicit legacy opt-out and automatic selection for the navigation
scenario both ran the previous path. Both reached scenario exit with no
applied native telemetry. The legacy comparison reported bus timeout
faults, and the navigation comparison reported bus and command timeout
faults. These runs verify policy routing. They do not qualify legacy
motion or navigation. Explicit lockstep refused the navigation scenario,
non-physics runtime and unsupported solver before transport initialization.
Eight focused server tests, three visualiser tests and the simulator
native-acquisition test passed.

See the [launcher verification record](testing-baselines/hardware/practical-native-default-2026-11-08.json).
