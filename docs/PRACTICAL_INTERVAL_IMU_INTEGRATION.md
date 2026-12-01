# Practical fusion: completed-interval IMU integration

Date: 2026-11-04. Software-only development; physical work and the longer
integrated load/soak remain deferred. Canonical parent campaign:
[practical probabilistic fusion](PRACTICAL_PROBABILISTIC_FUSION_PLAN.md).

Current result: the original 200-trajectory study passes velocity/tilt marginal
components but fails the heavier-noise height confidence gate. A separately
authorized, prospectively frozen **height-only confirmation now passes 196/200**
in that outstanding noise regime (lower bound 0.9562 vs 0.90), using the identical
estimator binary and model. The original failure remains recorded. This closes
the narrow height evidence residual, not joint-package or runtime/physical control
admission. See the I5 results below for exact scopes and provenance.

**2026-11-05 follow-up:** native-recording conditional uncertainty now passes
the frozen 200-trial marginal gates: height **197/200**, velocity **200/200**,
tilt **198/200**. This is the declared combined-noise model on three fixed native
paths and selected scoring times, not physical or general control admission.
Test-local closed-loop feedback exposes a separate operating-domain/height
feedback limitation; see the results below. No production/default selector is
enabled, and no old gate or covariance was changed.

**Command-accounting correction, 2026-11-05:** the native command harness had sent
yaw twice while scoring it once. That defect is corrected and supersedes earlier
nominal-command turn-pass claims below; archived acquisitions and the completed
conditional uncertainty study are not rewritten. A new **default-off native
simulation** PI controller plus exact planar stance-end prediction now passes
the five bounded development screens (sustained turns both ways, WAVE,
transition translation and curved translation/yaw). Transition aggregate success
does **not** establish every segment: short reverse is 69.0% and the final short
yaw segment about 59%. General admission remains blocked. See
[single-command accounting and tracking](#single-command-accounting-and-bounded-tracking--2026-11-05).

**Prior spatial follow-up:** two native-only spatial corrections put all three
translating transition segments over 70%: forward **80.1%**, reverse **73.0%**,
strafe **70.4%**. Aggregate travel is 75.1%; sustained yaw is 75.6 / 75.4%.
Short transition yaw improves to **67.6%**, still below 70%; this is not general
admission or a production/default change. See
[transition spatial consistency](#transition-spatial-consistency--2026-11-05).

**Latest engineering result:** a dimensional error in gait yaw normalisation is
now corrected in the explicitly selected native simulation path. All six bounded
development screens pass, including full transition translation and **both**
whole-profile/active-segment yaw checks in both directions. Whole-profile yaw
collection is **73.7 / 75.4%**; translation segments remain **80.1 / 73.0 / 70.4%**.
The tested extra integral-timing loop was insufficient and has been removed.
Production/default behaviour and source authority remain unchanged. This closes
the named fixed-seed behaviour blocker, not general native/physical admission.
See [yaw normalisation](#yaw-normalisation-root-cause--2026-11-05).

**Historical promotion review, 2026-11-05:** the prospective robustness matrix passes
**16/18** profiles, not all of them. Seed 17 repeats a **69.77%** short strafe
miss in both yaw variants. All source/bus/runtime checks and the measured
height/velocity/tilt accuracy limits pass. Promotion is **withheld**; no new
200-trial qualification was launched. Geometric/contact alternatives failed
their behaviour/domain screens and were removed. See
[promotion work](#promotion-work--prospective-software-gates-2026-11-05).

**Earlier work, 2026-11-06:** the PI component-reset correction passes both
24-case development matrices (instantaneous and genuinely 5 ms old completed
feedback). The single capped 200-trial 5 ms qualification is complete:
**marginal uncertainty passes** (H 190/200, V 194/200, tilt 194/200), but
**end-to-end behaviour/integrity is 172/200**, so promotion remains withheld.
All scheduled results and failures are retained; no domain, gate or uncertainty
contour is widened. See the component-reset follow-up below.

**Previous qualification, 2026-11-06:** coherent completed-state consumption, contact-
reference transport and nominal lateral feed-forward plus integral-only lateral
feedback pass **13/13 pilot and 24/24 development** cases. A new frozen,
distinct-seed 200-total study passes **199/200** end-to-end. Marginal uncertainty
passes: **H 197/200, V 200/200, tilt 199/200**. One late-strafe loading/rebound
event exits the unchanged 0.25 m/s domain, so promotion is **still withheld**.
The original 172/200 remains failed, not regraded. See
[lateral pulse-feedback comparison](#lateral-pulse-feedback-causal-comparator--2026-11-06).

**Latest result, 2026-11-06:** the corrected-demand scheduler closes the
exposed late-strafe case, passes its 13 supporting pilot cases and the original
24-case development matrix. Default-off reproduces every previous motion field
exactly. Ten focused server suites, including canonical aggressive governor,
pass. The separate, prospectively frozen 200-total qualification for
`coherent_gait_demand_v1` completes **200/200** behaviour/accuracy/integrity.
Marginal coverage passes: height **199/200**, velocity **200/200**, tilt **199/200**.
An independent audit verifies all 600 raw artifacts and all 24 candidate pins.
This clears the fixed-5-ms-lag declared simulation qualification blocker, not
ordinary-server/asynchronous/physical admission. The candidate stays default-off.
The earlier 199/200 and 172/200 studies stay failed and immutable. See
[corrected-demand scheduling](#corrected-demand-scheduling--2026-11-06-prospective-development).

**Server integration, 2026-11-06:** a separate default-off API-only completed-
state consumer is now wired into RobotRuntime. Six focused suites and three
bounded live-simulator motion profiles pass with the real asynchronous worker,
no completion polling and exact original query-time bases. All 2,001 motion
frames per profile apply feedback; no bus failures, runtime faults or source
losses occur. This is engineering integration, not host-timing, noisy-input,
ordinary-server or physical admission. See [completed-state consumer](#completed-state-server-consumer--2026-11-06-engineering-integration).

**Promotion readiness, 2026-11-06:** the new consumer matches the prior coherent
probe exactly on eight noisy-input histories (1,496 applied outputs; 82,280
finite-value comparisons). Nine focused suites pass. The next blocker is timing:
the one-tick schedule has zero expiry headroom; a separate wall-clock bench
exceeds 5 ms on 170/187 samples. A test-local 2-ms dispatch/consume prototype
reduces p99 to 2.295 ms, but is not a production coordinator or host admission.
The [staged promotion plan](PLAN_NATIVE_FUSION_PROMOTION.md) targets an explicit
visual preview first, then a **physics-sim-only** default if its gates pass.
Physical/default/global-uncertainty authority is unchanged.

## Finding and decision

The simulator's COM acceleration is `(v_after - v_before) / interval`, with
configured gravity removed and the result expressed in **endpoint body axes**.
It describes the interval just completed. The qualified point-IMU estimator
instead holds its point sample forward. Reusing the interval mean as a new
point sample therefore applies a contact impulse to the **following** interval.
This is a real measurement-operator mismatch, not a need to raise noise until a
plot looks stable, re-label a timestamp, change solver physics, or rerun an old
qualification until it passes.

Keep the qualified point path and its evidence unchanged. Add a separately named,
test-local interval reconstruction, then earn that profile's own evidence before
registration for control. The subsequent integration batch adds an explicit
**observe-only** asynchronous replay selector; **no control selector** is added.

The direction follows the standard practice of associating inertial increments
with their integration interval and propagating their uncertainty, rather than
treating integration as free of error. See the primary
[GTSAM preintegration API](https://gtsam.org/doxygen/a04655.html),
[GTSAM integration-covariance implementation note](https://borglab.github.io/gtsam/imuintegrationcovariance/),
and [Forster et al., on-manifold preintegration](https://arxiv.org/abs/1512.02363).
These motivate the operator/covariance audit; they do **not** certify this local
implementation or its unresolved contact-time reconstruction.

## Implemented

1. Explicit `ImuAccelerationOperator` and integration duration in host IMU data.
   The COM world-mean/endpoint-body operator, nonzero-lever endpoint approximation,
   gravity-only synthetic proxy and unknown timing are distinct. No acquisition
   start is invented from receipt time. Diagnostic `imu_sampling` JSON carries
   the operator/duration and `acquisition_clock_qualified=false`.
2. A schema-v1-compatible `imu_sampling_revision=1` capture extension records
   operator, duration and whether physics corrections were enabled. A wrong or
   missing operator under that extension is rejected by the study. Older captures
   remain source-audited **development evidence**, not retroactively typed/qualified
   acquisitions. Existing native trace readers retain their schema-v1 contract.
3. `tools/support/practical_interval_imu.hpp` applies the new interval mean to
   the completed interval. It retains all 27 latent variables. Linearization
   marginalizes old packet uncertainty through `F P Fᵀ` and introduces fresh
   joint packet uncertainty through `B Q Bᵀ`, including retained packet/state
   and persistent-error cross-covariances. No covariance clipping or hypothesis
   pruning is used. The old filter/math files are unchanged.
4. A bounded 200 ms / 256-event chronological replay uses checkpoints. Ordered
   input applies one event; delayed same-time range/flow is retained and replayed
   canonically. Unsupported cadence, mutated identity and integrity faults
   invalidate the session. A missing interval does not become an observed zero
   acceleration. Queries return the actual completed-state time, not a renewed
   current timestamp or a fictitious next-interval force prediction.
5. Independent trace-to-sensor generation, separate scoring references, explicit
   interval profile, strict JSON decoder and paired same-input comparison with
   the **deliberately wrong forward-mean diagnostic**. The candidate cannot read
   scoring references from its input schema. This development comparison grants
   no qualification; the later I5 component study is scored separately.
6. An interval session rejects physical/unknown sources, wrong COM operators,
   clock-domain changes, replayed epochs, acquisition gaps and clock reversal.
   A recent **past** completed state can be inspected, but its current-output
   flags remain false. Neither it nor a current completed state grants control.
7. Trace generation rotates both sensor kinematics and scoring truth into the
   declared initial-heading frame, with an explicit world/local mapping. A
   nonzero initial-yaw/translated-origin regression proves frame invariance;
   this is a simulator coordinate gauge, not a physical yaw calibration claim.
8. A separate bounded asynchronous interval worker now connects to the existing
   server observer API. The point worker and point equations are unchanged.
   Explicit source/operator/domain tags are required at reset and on every
   event. Queue/result overflow, invalid input, source loss and stale generations
   fence publication until a newer epoch. Dequeue, completion, consumption and
   tilt projection retain original evidence deadlines.
9. Explicit `--probabilistic-observe-interval` with the existing public replay
   option accepts only the interval input schema. Normal server telemetry and
   the visualiser distinguish `completed_interval_state` from point-profile
   `current_prediction`. The point simulation consumer additionally rejects an
   interval snapshot even if supplied through an otherwise valid point setup.

## Asynchronous observation policy (default variable-lag integration)

The server's wall-clock ticks rarely coincide exactly with a source endpoint.
For this observation-only path, query each **new completed IMU endpoint**, not
the later server tick. A subsequently arriving range/flow packet can revise
that same endpoint; `input_revision` distinguishes the revised inputs without
changing the acquisition time. Identical duplicates do not advance the revision
or publish another result. A revision is **not** another independent sample.
`query_us == estimate_us` and `completed_at_query=true`
mean complete **at that requested endpoint**, not predicted to publication time.
`sampled_us` is the later publication time; `future_prediction=false` is mandatory.
The original 50 ms fast-evidence and 150 ms range expiry still apply. Reading or
serializing a cached result cannot move either its estimate time or its expiry.
Silence past 50 ms after reset/the last IMU endpoint, including a missing first
IMU, fences the observation until an explicit newer-epoch reset. An unresolved
IMU hole also cannot be kept alive by a stream of later packets. No interval is
filled with a guessed zero acceleration.
The session's separate past-state query remains inspectable but cannot assert
the current-at-query availability flags.

This is a deliberate split of I6: engineering observation plumbing can precede
statistical admission because it cannot alter RobotState, gait, safety, targets
or authority. **I6 control registration still depends on I4/I5 evidence.** No
new qualification run, active interval feedback, real sensor adapter or implicit
point/interval fallback is introduced. Point replay remains the default profile
for the existing flag; a wrong schema/profile is rejected rather than auto-detected.

### Explicit collected-endpoint runtime path

The software-only follow-up after height confirmation adds
`Settings::collect_interval_endpoints` / `--probabilistic-observe-collect-20ms`,
default off and requiring the explicit interval/public-replay profile. The
original variable-lag path above is unchanged. This is source/time-policy
matching, **not active control registration** or a new qualification campaign.

`CompletedEndpointCollection` buffers at most 64 arrived events and releases
only acquisitions through a predetermined 5 ms endpoint at its 20 ms cutoff.
Original acquisition timestamps and values remain untouched. The internal
submission timestamp becomes the cutoff (the same processing convention as the
frozen candidate); original arrivals are checked against the 20 ms source bound
before release and remain in public replay input. Inputs with later acquisition
endpoints never reach the worker before that endpoint's query. Bounded source
reads must drain before a cutoff is committed; up to four due groups may be
posted per step. A late host tick may process a cutoff later, but completion,
consumption, tilt projection and original evidence expiry still obey 50 ms.

Missing due IMU, >20 ms original delivery, retroactive input after release,
clock/operator/domain change or queue loss invalidates the epoch. Unlike default
variable-lag revisions, a collected result is never revised after its fixed
cutoff. Even an exact duplicate delivered after commit is refused, rather than
quietly changing the admitted input schedule. No zero interval, future forecast,
silent policy fallback or renewed sensor timestamp is introduced.

The worker carries cutoff/max-assimilated metadata with each query result.
Telemetry and the viewer validate/display `collection_allowance_us=20000`,
`data_ready_us=query_us+20000` and `max_assimilated_end_us=query_us` for available
collected states. Older interval packets remain explicitly variable-lag.
The point-profile consumer rejects collection settings, and runtime paired
checks retain identical active estimates, modes, safety and servo targets.

One archived noisy rapid-change trajectory from the height confirmation
(`fd3b68d74ca6e4377e5f9f82`) gives **exact equality at all 2,401 endpoints** for
the new asynchronous observer's height/velocity means and covariances versus
the frozen candidate; available tilt means/covariances agree exactly too
(45,321 checks). This is an engineering equivalence check on already saved data,
not fresh statistical evidence. Expected outputs are read only by the test
harness, never by the server's input source. No measurement model/noise/math or
frozen fixture was changed. Native contact-impulse reconstruction and a
plant-coupled source are still separate work before control admission.

Final focused verification: **5/5 CTests pass in 15.58 s**, covering interval
worker/observer integration, unchanged point observer/control, strict public
replay loading, both real-server delivery modes under the existing short CPU
load, viewer metadata and transport/authority rejection. Regular server and
visualiser builds pass. The archived-output comparison is rerun after the final
build and reports the same 2,401 exact endpoints. No fresh qualification trial,
physical test or broad regression campaign was launched. Frozen point/interval
math, candidate binary, v16 and both original qualification results remain
unchanged. The [integration record](testing-baselines/hardware/practical-interval-collected-runtime-integration-2026-11-04.json)
pins the implementation/build hashes and focused logs.

Next ordered software work (not completed by this batch):

1. Provide a **plant-coupled declared simulation source**, retaining actual COM
   operator, frame, acquisition clock, gravity/model and original arrivals.
   An uncoupled file replay must continue to report no control capability.
2. Resolve or explicitly bound native contact-time first-moment / optical-flow
   exposure differences against the analytic source assumptions. Reuse the
   existing development evidence first; do not launch another confidence study
   merely because scheduling now matches. No hidden truth correction is allowed.
3. Only with matching source/model/time evidence, add explicit component-bound
   interval admission/revocation and an opt-in simulation control selector,
   retaining independent raw safety and physical transport exclusion. Test the
   active feedback loop separately with unchanged locomotion gates.

This batch closes the runtime **collection-policy implementation** gap, not
these remaining source/model/admission gaps. Do not portray it as hardware-ready
fusion or as a global software-delivery completion.

## Reconstruction assumptions that remain visible

### Native plant IMU ingress (partial source, API only)

Implemented after the collection-policy batch: `PhysicsIntervalInputSource`
connects the actual `PhysicsSimBridge` response's IMU observations to the existing
collected-endpoint observer. No file replay or `RobotState`/truth-to-estimate
adapter is involved. The typed ingress has **no position, true velocity, contact
or command fields**. The bridge produces sensor-only endpoint RPY, body gyro,
COM mean specific force, actual gravity, native sequence and registered
simulation-clock acquisition metadata. There is no CLI/physical path or control
capability; `supportsSimulationControl()` remains false.

Attachment is explicit, before bridge initialization, with a 5 ms bus period and
an `ISimulationRuntimeClock`. The source epoch must be started explicitly and
increase after any loss. The first complete native interval supplies a zero-length
initial endpoint context, not an invented earlier position/velocity update;
subsequent packets retain their actual contiguous 5 ms bounds. Initial sensor
yaw defines the local heading gauge; gyro/force body axes are not relabelled.
Raw native gravity is checked against the caller's declared model, including
the distinction between the simulator's usual **9.81** and the analytic study's
**9.80665**. There is no quiet gravity retuning or certificate transfer.

Source ingestion/reads are nonblocking with a 64-message cap. Queue/lock loss,
gaps, mutated native identities, invalid source/operator/clock/gravity and bridge
errors invalidate publication. Exact duplicates do not refresh evidence.
Clock reconfiguration and bridge destruction also latch source loss. Callback
failure affects observation only, not whether the ordinary bridge read succeeds
or the base controller's state/targets. The existing bridge is unchanged when
the optional tap is absent.

**The initial source batch was deliberately IMU-only.** The existing range/flow observers expose
receipt ages rather than exact acquisitions; `SampleMountedSimFlow` reads a
single endpoint pose/velocity and produces apparent-rate counts. It does not
accumulate a 20 ms optical exposure. Feeding those values as exact acquisitions
would reintroduce a measurement-operator/timing error. No direct true height or
velocity is substituted to make an available result appear. Consequently native
height/velocity observations remain unavailable, while fresh tilt can be inspected.
The ideal native readings do not establish physical noise, magnetometer/barometer
coverage, uncertainty calibration or source-clock/latency qualification. The
registered clock in the smoke is logical acquisition time, not measured network
or wall-clock compute latency.
Existing responses also lack a source-generation marker for arbitrary external
world/pose corrections. The smoke has no post-priming corrections. Continuity
across such corrections is **not** admitted; the next acquisition extension
must carry a generation/epoch change instead of treating a correction as motion.

Development screen: a **120-step / 0.6 s** articulated proximal simulation
produced 66 available tilt observations; height/velocity remained unavailable,
120 packets were published with no loss, and control capability remained false.
The source unit/observer checks also exercise epoch recovery, duplicate/mutated
IDs, gaps, invalid timing/model/source, queue pressure, missing range/flow,
unsupported cadence and receipt-clock rejection. The ordinary bridge frame and
interval observer regressions are retained. No statistical trial or physical
work is run for this batch.

Final focused verification: **4/4 CTests pass in 2.74 s** (native source,
interval integration, ordinary physics IMU adapter and bridge frame conversion).
Regular server and visualiser builds pass. The
[development record](testing-baselines/hardware/practical-native-imu-source-development-2026-11-04.json)
pins source/build hashes and the short smoke/unit logs. Frozen estimator math,
candidate binary and v16 are unchanged. The UI warning now distinguishes file
replays from native simulation taps without claiming either is admitted.
The initial smoke passed; the same short screen passed again after the final
future-time gate fix. These are bounded engineering regressions, not repeated
statistical qualification or a physical test.

Next acquisition batch, preserving the current architecture:

**Status: items 1–4 below are now implemented in the optional full acquisition
path; see the follow-up section.** The initial IMU-only API remains available.

1. Add a **versioned, opt-in physics acquisition extension**, separate from the
   existing physical observation and default step packet layouts. Identify each
   sample by simulator step/epoch and actual acquisition bounds; reject a query
   whose referenced step is no longer current. Do not derive capture time by
   subtracting receipt age or a presumed network delay.
   Include a generation change for configuration, pose/world correction and
   simulator restart so all observing clients can fence discontinuities.
2. Capture mounted sonar rays at that identified native step. Carry invalid/no-echo,
   obstruction, mounting and clock/source changes explicitly. Do not call chassis
   height a range observation or silently assert a flat unobstructed floor.
3. Accumulate optical image motion over the declared **20 ms exposure** using
   native substep samples, rather than multiplying the final rate by 20 ms.
   Preserve camera lever arm, rotation, ray depth and validity through the whole
   exposure. Quantify quadrature and unresolved within-substep motion separately;
   keep such diagnostics out of estimator measurements.
4. Extend the sensor-only source with these records and test constant velocity,
   changing velocity/rotation, acquisition ordering, gaps and stale-step rejection.
   Keep IMU-only availability, default runtime, and raw safety unchanged. Begin
   with bounded development comparisons, not another automatic 200-run campaign.
5. Review model/gravity/frame, native first moments, timing and noise against the
   passed analytic component scopes before any explicit control admission. Source
   linkage is necessary, but is not a qualification or driving permission.

### Native sonar / accumulated flow follow-up (API only)

The optional full source is now implemented. Construct
`PhysicsIntervalInputSource(model, clock_domain, true)` before bridge initialization;
the two-argument constructor retains the original IMU-only behavior. Use the
same registered simulation clock for bridge, observer and runtime. This changes
no production default, physical transport, controller, estimator equation or
qualification flag. `supportsSimulationControl()` remains **false**.

`physics_sensor_acquisition_protocol.hpp` adds independent version-1 packets
10/11 without changing existing step/configuration/state packets or the old
sonar/flow RPCs. The subscriber declares immutable camera/sonar lever arms in
server body axes. The first step-identified acquisition is the time origin;
sonar is an endpoint ray every 100 ms (including the seed), and optical motion
is accumulated over each following 20 ms exposure. Sample times are integer
simulation intervals, not host receipt times or back-dated receipt ages.

The simulator samples unquantised image rates **before and after each successful
native substep**, retaining camera translation, rotation and ray depth. It
integrates those rates by trapezoidal quadrature. One bad ray/invalid or dynamic
surface sample invalidates the complete exposure. Sonar reports the actual first
ray hit, not chassis height. Static obstructions are measured as obstructions;
the current flat/static estimator profile is **not admitted on arbitrary terrain**.
The trapezoid-minus-right-endpoint integral is a diagnostic of quadrature
sensitivity, **not a bound on quadrature error or a second measurement**.

Every reply carries the exact native step, process boot ID and acquisition
generation. Configuration, external correction, a failed/partial step, cadence
change or a different stepping peer invalidates continuity. Stale step/epoch
queries are explicit failures. The source atomically validates the IMU/range/flow
bundle and queues events in acquisition order; it does not silently downgrade a
failed full source to IMU-only. Missing/no-echo/dynamic-surface likelihoods are
not represented by this fixed profile, so these readings fence the full source
rather than becoming guessed floor observations. Recovery requires a fresh
explicitly initialized bridge/source epoch. An optional separate UDP socket
prevents a late diagnostic reply contaminating the normal state stream. Its
20 ms bounded request is for deterministic offline simulation, **not a live
sensor timing or end-to-end wall-clock latency qualification**.

The 120-step full-source smoke produces six sonar samples, 29 complete flow
exposures and 66 available height/velocity/tilt observations. A subsequent
external-correction check revokes observation while ordinary `bus_ok` remains
true, with no automatic recovery. The original IMU-only mode remains tested.

Three short articulated-plant development screens (2 s stand + 2 s motion each)
cover forward/reverse/strafe/yaw transitions, turn and WAVE. Each provides 400
useful motion observations, zero bus faults/source losses/runtime faults, and
passes the unchanged 10 mm / 20 mm height and 30 / 60 mm/s velocity accuracy
screens. Worst observed RMSE is **0.50 mm height / 1.35 mm/s planar velocity**.
The separate server-owned-worker transitions screen also provides 400 useful
observations and passes. Truth is used only by the test scoreboard; it never
enters the sensor ingress or observer. These are **noiseless engineering checks,
not new statistical trials, locomotion qualification or active-feedback tests**.

The server-owned transitions screen measures a maximum 5 ms displacement
first-moment discrepancy of **0.1454 mm** (RMS **0.0082 mm**). Peak flow
trapezoid/right-endpoint differences are **0.000335 / 0.000363 rad**. They expose
real unresolved within-step effects and must not be compared to sensor noise as
if they were certified error bounds. Existing frozen analytic height/velocity/
tilt evidence remains unchanged and is not transferred to the native plant.

Next ordered admission work:

1. Keep native acquisition/worker regression coverage bounded; no repeat of the
   earlier 200-trajectory campaigns just to confirm this plumbing.
2. Specify and verify the native **measurement-noise and integration-discrepancy
   model**, including actual 9.81 gravity, ray/flat-ground validity, camera lever
   arm, true exposure quadrature and initial-heading gauge. Reuse saved inputs
   and algebra/model comparisons before proposing fresh stochastic evidence.
   A short deterministic accuracy pass is not an uncertainty certificate.
3. Only after source/model/component evidence matches, add an explicit opt-in
   component-bound simulation consumer and test its active feedback with raw
   safety unchanged. Do not reuse the point-profile consumer or grant authority
   merely because this source is plant-coupled. Physical work remains deferred.

#### Bounded native noise-model probe batch

Before executing a probe, the software-only scope is fixed to **three** short
server-owned-worker examples: transitions/nominal, turn/persistent-shared-errors,
and WAVE/twice-variance-range, seed **1**, 2 s stand + 2 s motion each. This is
development, not a 200-trial qualification or a new stopping/coverage rule.
The test-only `NativeAcquisitionNoiseProbe` wraps sensor-only acquired messages;
it has no truth access or production path. Identity-keyed draws preserve
acquisition/exposure/delivery times, epochs, packet duplicates and ordering.
Nine persistent IMU errors and a range bias are shared over the epoch; a shared
plus independent white draw gives correlated attitude/gyro/force packet errors;
range and integrated-flow white errors have their own identities. Error families
match the existing study, **not its Python random stream or evidence**.

The assumed numerical model explicitly copies the existing conservative
synthetic covariance settings but declares native gravity **9.81**. That is a
different source/model scope, not a transferred 9.80665 analytic certificate.
No estimator, uncertainty bound or controller setting changes. The probe uses
the same accuracy screens and records failures rather than rerunning seeds until
one passes. Physical noise, coverage and control remain unqualified.

Results: **3/3 pass**, 400 available motion estimates per probe, zero source,
bus or runtime faults. Worst height RMSE / p95 is **2.55 / 5.45 mm**; worst
planar velocity RMSE / p95 is **1.54 / 2.92 mm/s**. An algebraic loading-matrix
oracle verifies the generated joint packet covariance and persistent/range/flow
error settings are within the declared synthetic measurement model. It is not
a Monte Carlo coverage estimate and does not account for unresolved native
integration discrepancy. These probes close the **known-error generator and
worker integration** batch, not native uncertainty or active-control admission.

Reproduction is in the server README. Machine-readable source/build hashes,
test results and retained short-screen logs are recorded in
[native acquisition development evidence](testing-baselines/hardware/practical-native-acquisition-development-2026-11-04.json).

### Native recordings and conditional qualification — 2026-11-05

The follow-up is software-only. Actual native sensor acquisitions are now
recorded in the existing strict, sensor-only replay schema. Scoring references
and live worker means/covariances are separate files; the candidate cannot read
them. Capture metadata pins simulator boot/generation, no source loss, explicit
clock/cadence, actual accumulated exposures and disabled world corrections.
New directories/files are exclusive; damaged or incomplete recordings fail
validation rather than being repaired or overwritten.

Three captures use 2 s stand plus **10 s motion**, 2,401 endpoints each:
forward/reverse/strafe/yaw transitions, turn and WAVE. They preserve the existing
10-second displacement gate as well as accuracy, freshness, useful-radius,
availability and bounded-resource checks. The existing frozen candidate binary
reproduces every saved live-worker mean/covariance **exactly**: 2,001 transitions,
1,992 turn and 2,001 WAVE endpoints. The turn's 99.55% availability is retained,
not rounded up to 100%. All original numerical gates pass these noiseless audits.

Model review: the existing 0.03 acceleration-discrepancy density implies a
6.124 µm one-dimensional position standard deviation per 5 ms. Observed vertical
first-moment RMS across these paths is 5.15–6.46 µm, while the startup peak is
145.4 µm. Neither that RMS comparison nor accurate point outputs establishes
Gaussianity, independence, a hard bound or coverage. The native exposure and
contact-time discrepancy remain in the acquired data; no truth correction,
smoothing, covariance inflation or estimator change is made to remove them.

Prospective native conditional study (freeze before execution):

- **200 total trials**, not 200 per case or noise family. One independent
  acquisition-keyed noise history per trial; context and one scoring endpoint
  are selected independently before execution from the three fixed paths and
  twenty scoring-time strata. Hundreds of time samples are not independent
  coverage trials.
- One explicitly declared **combined** noise law: 1.7× persistent IMU/range
  calibration errors, 1.7× shared packet loading, original independent packet
  loading, twice nominal range-white variance and original integrated-flow
  noise. Its measurement covariance matches the assumed model. Native gravity
  remains 9.81. This is a new conditional source/model scope, not a transfer of
  the analytic 9.80665 evidence or separate certification of other regimes.
- Preserve marginal 95% height/velocity regions, nominal 99% tilt regions and
  the **one-sided 95% Wilson lower bound ≥0.90** for each component. Preserve
  10/20 mm height RMSE/p95, 30/60 mm/s velocity RMSE/p95, 2° tilt p95,
  ≥95% availability, useful-radius/freshness/resource and 10-second displacement
  gates. Every trial must pass its accuracy/integrity gates.
- Pin recordings/references, candidate, noise-generator binary, model, runner,
  seeds and selected query times in a checksum-bound manifest. A started marker
  prevents rerunning the campaign or replacing failed trials. All failed trials
  count as uncovered. No extra seeds or relaxed gates if it fails.
- Independent noise repetitions on three fixed paths do **not** qualify
  arbitrary native trajectories, physical error distributions, terrain, source
  timing, joint-package coverage or control. A pass permits only the next
  explicitly scoped active-simulation experiment; a failure returns us to
  diagnosis of the retained outputs, not automatic controller admission.

Tools: `native_interval_noise_inputs` reuses the tested native noise law;
`native_interval_replay_campaign.py` validates recordings, audits live/offline
equivalence, freezes the 200-trial manifest and scores candidate outputs while
keeping references outside the candidate. `native_interval_replay_contract`
checks strict JSON, identity, generation of repeatable noise, unknown fields,
invalid seeds, covariance rejection and no-overwrite behavior. The old candidate,
old results and original frozen v16 remain unchanged.

#### Frozen result and independent retained-output audit

The frozen manifest checksum is
`77d61f57fe39637d45d959b89c319d9985bbfdc7a94d88cb7fe4a6b06d989d29`.
All **200 total trials** completed, with no failed/invalid trial. Marginal
coverage successes and one-sided Wilson lower bounds are:

| Component | Covered | Lower bound | Retained gates |
| --- | --- | --- | --- |
| Height | 197/200 | 0.9631 | pass |
| Planar velocity | 200/200 | 0.9867 | pass |
| Tilt | 198/200 | 0.9702 | pass |

Worst trial height RMSE/p95 is **6.37 / 12.50 mm**; velocity **3.09 / 6.94 mm/s**;
tilt p95 **0.429°**. Minimum availability is **99.45%**. Every trial retains the
10-second displacement, freshness, useful-radius, accuracy and resource gates.
`audit_native_interval_admission.py` re-scores all retained raw outputs and
independently calculates the selected-endpoint coverage, reproducing all counts
**without rerunning a candidate trial**. The
[conditional component record](testing-baselines/hardware/practical-native-conditional-200-result-2026-11-05.json)
pins the raw result, scope and numerical implementation. These are marginal
conditional passes, not 99% certified tilt, simultaneous path coverage or a
joint-package/physical/software-delivery claim.

#### Explicit feedback experiment and actual remaining admission block

`tests/support/native_interval_control_probe.hpp` is a **test-local, default-off
IEstimator**, not a new production mode or a bypass of the point consumer. It
requires the typed full native acquisition source, the exact reviewed model,
increasing completed endpoints and pinned component evidence. File replay and
physical/unknown sources cannot supply that typed source. Native producers still
report `supportsSimulationControl()==false`; ordinary Runtime/CLI/TOML admission
is unchanged. Individual height, velocity and tilt selections are explicit and
fixed before a run; selection never changes automatically after failure.

The original prototype consumes the certified **past completed state**, with its
source time and original deadline visible. No current prediction or timestamp
renewal is invented. Raw/base tilt, gyro/rate, collapse height, contacts and power
remain independent safety inputs. Native unit tests cover expiry despite bus
timestamp renewal, source loss, wrong clocks/profiles/covariance, recovery without
counting duplicates, component selection and all four raw safety fault classes.
Telemetry has a distinct policy/evidence identifier, rather than falsely naming
the old point-profile certificate.

The all-component feedback screen completes transitions and WAVE (2 s stand +
10 s motion) but **turn stops** at step 2,143 with ESTIMATOR_INVALID. The read/bus
and source remain healthy. The native mean speed reaches **0.2603 m/s**, outside
the unchanged **0.25 m/s estimator operating domain**, so height/velocity become
unavailable and the consumer revokes. This is not a failed NCP or statistical
coverage test. Height-only also stops at a domain exit; preselected velocity-only
and tilt-only complete the turn. These are fixed-seed diagnostic ablations, not
new independent qualification trials or a reason to hide the failed all-axis run.

An atomic-current experiment tests whether the fixed wait was the cause.
The source now exposes a complete-bundle watermark only after atomically queuing
all acquired channels. For this typed synchronous native source, every due packet
is already present. The existing uncollected interval backend can publish that
same completed state immediately. The test consumer requires the watermark and
query to equal the current acquisition endpoint; incomplete/mismatched bundles
revoke. Generic delayed sources, file replay and physical streams are **not**
eligible. Source defaults and the ordinary 20 ms collection path remain unchanged.

`check_native_atomic_equivalence.py` compares the frozen candidate with and
without collection on all three saved native inputs and one already saved noisy
trial: **9,604 exact mean/covariance/tilt endpoints**, with no new independent
trials. This removes artificial publication delay without changing the posterior,
using future information, forecasting or widening any interval. However,
all-axis current feedback **still stops** at step 2,142 with estimated speed
**0.2661 m/s**. Thus the fixed 20 ms wait is not the principal cause of that
operating-domain exit. The fast mode remains test-local, not silently enabled.

The independent baseline census also reveals the broader locomotion limitation:

| Screen | Baseline collected/commanded translation | All-component delayed feedback |
| --- | --- | --- |
| Transitions | 51.7% | 41.7% |
| WAVE | 52.8% | 52.4% |

Both are below the unchanged **70%** gate. Baseline turning itself peaks at
**0.3298 m/s** lateral/planar motion, outside the estimator's operating domain.
The baseline can continue because it uses simulator body truth; the selected
statistical consumer must revoke when its output is unavailable. **95%+
availability qualification is not a guarantee of uninterrupted driving.** These
results reject general/all-axis admission; do not loosen 0.25 m/s, 70%, safety
rules or availability semantics to make the feedback experiment pass.

Next bounded software direction: investigate the height-feedback/turning plant
interaction using the retained baseline and diagnostic ablations; distinguish
height bias/reference effects from actual gait/plant sideways motion. Preserve
the successful conditional component result and atomic equivalence. A new
motion-envelope or component-specific availability policy needs its own
prospective justification, not retrospective regrading of these 200 trials.
No further qualification sweep is launched by this batch. Physical work and the
longer integrated soak remain deferred.

#### Turning root-cause repair — 2026-11-05

The preceding failed runs remain retained evidence; they were not regraded.
The controller, rather than the probabilistic filter, contained a reproducible
posture defect: `computeBodyPoseSetpoint` banked the chassis in proportion to yaw
rate alone. Pure turn therefore requested a persistent roll despite having no
chassis-COM centripetal acceleration. The old forward-turn bank also pointed away
from the centripetal acceleration. The baseline diagnostic trace held mean roll
around 0.09–0.13 rad while asking for zero translation.

The repair uses the bounded product of normalized forward speed and yaw rate,
with the inward-bank sign. Zero translation produces zero automatic bank;
explicit operator roll remains unchanged. The previous maximum bank amplitude,
margin scaling and oblique blend remain. No servo, contact, solver, filter,
uncertainty, speed-domain, safety or gate parameter was changed. Unit tests now
check the physical invariants rather than copying the old yaw-only coefficient.

| All-component native feedback, combined noise seed 1 | Before | Repaired |
| --- | --- | --- |
| Atomic-current +yaw turn | ESTIMATOR_INVALID at step 2,142 | 2,001 WALK/applied frames, no faults |
| Peak planar speed | 0.2661 m/s | 0.0689 m/s |
| Peak tilt | 0.1750 rad | 0.0101 rad |
| Net turn translation | Failed run, not a completed score | 1.30 mm over 10 s |
| Collected yaw / commanded yaw | Failed run | 2.610 / 3.502 rad, 74.5% |

Negative-yaw atomic feedback also completes (peak planar speed 0.0643 m/s,
peak tilt 0.0122 rad). The original 20 ms collected/delayed all-axis turn completes
too: peak speed 0.0523 m/s, net translation 1.81 mm, yaw collection 75.1%.
Thus the retained failure was not an unavoidable fusion-height effect or a reason
to expand the 0.25 m/s operating domain. The physical posture correction removes
this failure on the named engineering screens, without substituting simulator
truth into any acquired filter channel.

Two new CTests, `physics_native_interval_feedback_turn` and `_turn_reverse`,
exercise the real plant with full native feedback, fixed combined-noise seed 1,
unchanged 50 mm translation / 70% yaw gates, and the original accuracy,
availability and no-fault checks. Both pass. They are engineering regressions,
not new independent uncertainty trials. Frozen evidence mismatch skips rather
than granting test-local feedback. The canonical locomotion suite passes all
nine cases, including aggressive governor (two strides), turn, transitions,
contact health and intentional safety trips. Eleven focused CTests, including
60 s stand, source/observer/control contracts and turn clearance/contact loss,
also pass. Full verification, 100-seed and physical work were not run.

**Remaining admission block: translation collection.** Repaired atomic all-axis
feedback completes transitions and WAVE without faults, but collection is only
45.5% and 52.7%, respectively. A curved-travel development case also completes
without faults but collects 31.7%. These remain red against 70%; successful
accuracy output must not hide that. The native source still advertises no
production control capability; no ordinary server selector or physical admission
was enabled. The completed 200-trial conditional result remains frozen and is
not a coverage certificate for these new closed-loop trajectories.

The scorer-only trace separates this next problem from the governor and filter:
WAVE governed speed is 0.0381 m/s against a 0.040 request. Some completed
1.72 s rear-leg stances deliver 58–63 mm of commanded Cartesian sweep but only
25–37 mm of measured sweep. Planned-swing contact is about 24–26% of swing
samples, and individual support spells can lose contact. Most stance projection
has negligible signed mean; endpoint projection and joint tracking still need
separate accounting. The broad loss is therefore not explained by the governor
reducing the request to half speed. This is a tracking/support/slip diagnosis,
not yet proof of torque saturation or permission to increase stiffness/friction.

Next batch, without repeating the uncertainty campaign:

1. Compare stance-spell **planned → pre-slew → commanded → measured** travel
   and contact-continuous world-foot drift; align by the same actual support
   spell, not just nominal phase. Split early liftoff, loaded swing and late
   stance so transition errors cannot masquerade as sustained slip.
2. Correlate the loss with existing servo stiffness, torque-utilization and
   joint-rate telemetry. Decide reach/slew versus compliant tracking versus
   ground slip before selecting a plant or velocity-feedback correction.
3. Screen one evidence-backed correction at a time with WAVE, transitions,
   both native turns and aggressive governor. Reject tradeoffs; keep the 70%
   translation requirement and all original safety checks.
4. Only after integrated behaviour passes, consider prospective native
   simulation admission and any additional uncertainty evidence actually needed
   for the changed trajectories. Physical qualification stays separately deferred.

Raw development traces/logs are retained separately under
`/home/volly/pico/hexapod-evidence/native-feedback-turn-repair-20261105-01`;
the earlier qualification archives are unchanged.

The next diagnostic/candidate batch was also executed rather than left as a
proposal. WAVE's existing pre-reach trace shows front legs 4/5 hitting the
workspace XY boundary in 97.7/97.8% of stance-kinematic samples; middle legs
2/3 hit it in 64.8%. Small repeated clips (front-leg mean 0.175/0.174 mm per
sample) are material at a requested 0.19 mm per 5 ms. They cannot be dismissed
because the later IK projection mean is almost zero. Stance slew displacement
means are only 0.017–0.116 mm; peak reported servo torque utilization is 0.324.
Contact-continuous **FK-point** planar speeds average 4.6–19.3 mm/s, greatest on
the front pair. This is not a direct manifold slip measurement: rolling and
kinematic approximation must be separated before treating it as ground slip.

A test-only centred-stance candidate shifted translational anchors by half the
nominal stance sweep and continued previous emitted XY at new plants to avoid
an entry jump. Same combined seed, same commands, no solver/servo/uncertainty
changes: WAVE collection **52.7 → 49.3%**, transitions **45.5 → 36.0%**.
Both complete without faults but regress progress. **Rejected and removed**;
`HEXAPOD_CENTERED_STANCE_SCREEN` is not an available runtime option. Its source
and failed traces remain in the separate evidence directory. Do not promote
recentring from the boundary-hit statistic alone or combine it with gain changes.
The next correction must account for actual contact-continuous stance travel,
tracking and landing quality, not merely make the geometric disk look centred.

#### Travel accounting and feasible tangent repair — 2026-11-05

Historical batch: the yaw pass statements here used the subsequently discovered
double-yaw harness. The latest subsection below corrects their interpretation;
the earlier data and failures are preserved, not retrospectively rescored.

The follow-up separates actuator lag, reachable motion and contact slip without
changing the frozen filter, native noise law, servo model, solver or gates.

**Correct alignment.** In the synchronous native harness, `busStep()` advances
physics in `read()` and only then writes the latest buffered target. Returned
state at frame k therefore used the target generated at **k−2**, not k or k−1.
The diagnostic now retains and labels that command explicitly; the first two
unmatched frames are not assigned an invented input. This is a diagnostic repair,
not a change to the runtime bus ordering. The audit rejects inconsistent labels
and nonchronological input. Unit tests check the inverse frame transform and
contact-continuous spell grouping.

**Physical motion.** Each traced leg now includes the simulator's incoming
manifold-point tangential speed, sphere-centre position/velocity, contact count,
measured joint rates and sampled stiffness. These are scorer-only; no truth or
command channel was added to filter ingress. Sphere positions/vectors are mapped
with the existing world bridge convention. Incoming contact velocity is not a
post-solve residual. Point/centre fields are last-substep samples; the contact
count is a maximum over the bus step. The audit masks missing/zero centre samples
and does not claim persistent manifold identity or continuous microstep contact.
On baseline WAVE, the front pair's mean sampled incoming contact tangent speeds
are 23.1 / 21.0 mm/s, versus rear 7.6 / 13.4 and middle 4.4 / 4.1 mm/s.
This establishes contact-point motion as well as FK-point motion; rolling alone
does not explain the whole front-pair loss.

**Kept reach repair.** `clampPlantedFootPosition` previously bisected the segment
from the previous reachable point to the requested point. At an outer boundary,
even a tangent step ends outside the curved boundary. Bisection then nearly pins
the entire XY step, repeatedly discarding its feasible tangential component.
The planted-foot path now projects onto the **same fixed-height planar annulus**:
same inner/outer reach, same inset, same requested Z, no extra stance lift and no
new tuning parameter. The general non-planted projector is unchanged. A new
six-leg tangent invariant fails against the original helper and passes with the
repair. Existing height/reach invariants still pass.

| Native atomic all-axis feedback, same combined seed 1 | Previous | Tangent repair, default | Plus explicit native velocity-error screen |
| --- | --- | --- | --- |
| WAVE translation collection | 52.7% | 59.7% | **74.7%** |
| Transition translation collection | 45.5% | 50.8% | 63.9% |
| Source/bus/runtime failures in those completed screens | 0 | 0 | 0 |

Both native turn regressions pass with the default tangent repair and with the
velocity-error screen selected. Seven focused physical-plant CTests pass with
the tangent repair, including 60 s stand, static tripod, WAVE/slow-forward height
and existing body-controller checks. All nine canonical locomotion cases pass;
aggressive governor still completes two strides. That canonical suite exercises
the **default reach repair**, not the native-only speed screen. Fourteen focused
unit/source/control/native feedback CTests also pass, including new explicit
velocity-screen eligibility tests and the WAVE 70% behaviour test.

**Default-off velocity-error development path.** The existing linear planner
remains intent-only; merely providing accurate fusion velocity did not close a
speed-tracking loop. An explicit `HEXAPOD_NATIVE_VELOCITY_ERROR_SCREEN=1` adds
`v_request − v_measured` to the planar planning velocity (unit proportional gain,
not averaging the measured speed into the request). It is limited to enabled,
applied, fresh, three-sample native completed-state **simulation** feedback with
velocity selected. It cannot activate for hardware, point-profile evidence or
an invalid estimate. Existing yaw planning is unchanged. No normal server source
capability or selector is granted, and it is **not a production default**. The
test does not establish an admitted correction envelope or replace actuator
feasibility checks; those remain necessary before any production proposal.

The explicit screen also raises curved-travel collection from 31.7% on the
previous plant to 55.9%, but that still fails 70%. Transition command segments
score forward 68.7%, reverse 61.0%, strafe 60.5% over their **full** 2.5 s windows.
Their final-second diagnostics are 75.1 / 78.8 / 79.1%. Those tail windows classify
the remaining startup/direction-change loss; they do **not** replace the full
window or turn a failed gate green. In the reverse segment, the first 120 ms
still travels in the old direction (−110.5% command-aligned collection).

**Rejected additional candidate.** A simulator-only 18 mm spherical-foot-centre
height offset was screened without changing the requested 0.14 m height. It
raised WAVE from 59.7 to 61.5%, but transitions stopped at step 1,929 when estimated
speed reached 0.2510 m/s; min chassis height also reached 0.12989 m. This is not a
safe standalone repair. Its source/switch were removed and retained only as
evidence. Any future foot-centre/contact-surface correction needs an explicit
geometric reference contract, not a hidden height offset.

**Still blocked, more narrowly:** full-window transitions and curved travel,
native simulation integration/admission and separately deferred physical work.
Do not claim all-axis admission from the now-green WAVE screen. Next targeted
work is command-transition braking/acceleration and contact-continuous support
transfer with the native speed-error path: distinguish command-filter delay,
stale stance/swing endpoints and actual braking force before adding integral
action or increasing proportional gain. Keep both turns, aggressive behaviour,
height, raw safety and the full 70% gate; no new broad uncertainty sweep is needed
to answer that engineering question. The completed conditional 200-trial result
and its archives remain untouched, not recertified for these new trajectories.

Raw development sources, baseline binary, traces and audits are retained under
`/home/volly/pico/hexapod-evidence/native-travel-resolution-20261105-01`.

#### Single-command accounting and bounded tracking — 2026-11-05

**Command defect, not estimator tuning.** The native harness put the same yaw
request in both `cmd_yaw_radps` and the additive body-rate overlay. The runtime
correctly adds these distinct channels, but the scorer integrated only one.
Native commands now populate the planar request once and assert that effective
runtime yaw equals scored yaw. New summaries/traces declare
`command_convention=single_planar_request_v2`. With this honest command, the
previous all-axis feedback turn screens collect only 46.8 / 44.7% yaw; the
earlier claim that the posture repair alone passed the 70% nominal-request gate
is withdrawn. The posture and planted-tangent repairs remain independently
justified by their invariant tests.

Frozen captures are unchanged. Their reference trajectories and actual sensor
records remain the inputs to the completed **conditional** uncertainty study;
they are not evidence of behaviour under the corrected nominal yaw request.
No new 200-trial study or hardware/control admission is claimed.

**Loss accounting.** Runtime diagnostics now expose the post-governor/filter
command, and the trace labels the command applied two control frames earlier.
The audit decomposes command-aligned loss into request shaping, two-frame delay
and plant tracking. Before PI, transition tracking losses are 47–53 mm per
translating segment, versus 9–13 mm shaping and 0.6–1.3 mm pipeline loss. Merely
bypassing the command filter would not repair the dominant loss. The angular
budget uses body-axis Z rate explicitly, not Euler heading rate under tilt.

**Test-local bounded PI.** `HEXAPOD_NATIVE_MOTION_PI_SCREEN=1` selects a separate
development controller only for valid, fresh, applied, three-sample native
simulation velocity evidence with independent simulated gyro. Production source
capabilities and selectors are unchanged. It uses unit P gain and integral time
equal to current stance duration, existing velocity/acceleration limits,
conditional integration at hard velocity saturation, frame-transported planar
memory, and source-epoch/mode/reversal resets. Yaw feedback uses the existing
command-filter time constant; raw gyro remains unchanged for safety. Hardware,
point-profile and expired observations cannot activate it. Selecting PI disables
the older P-only speed correction so the two cannot stack. Initialization and
frame transport cannot evade hard command limits.

An additional explicit `HEXAPOD_EXACT_STANCE_END_SCREEN=1` replaces the long
straight-tangent prediction of a planar yawing stance with its constant-twist
SE(2) endpoint, in simulation only. Short-step stance integration is unchanged;
nonplanar overlays retain the previous approximation. Translation, quarter-turn,
small-angle, composition and independent small-step integration tests verify
the endpoint. This is not a change to gait timing, servo physics or estimator
covariance. Both experiments remain **off by default**.

| Fixed combined-noise seed 1, full 10 s motion | Filtered PI, tangent endpoint | PI + exact endpoint |
| --- | --- | --- |
| WAVE translation collection | 85.9% | **86.2%** |
| Transition aggregate translation | 73.4% | **74.1%** |
| Curve translation / yaw | 82.2 / 88.5% | **80.8 / 86.1%** |
| Positive sustained yaw collection | 68.6% | **71.6%** |
| Negative sustained yaw collection | 68.4% | **70.7%** |
| Sustained-turn translation | 3.0 / 5.1 mm | **1.5 / 3.0 mm** |
| Source / bus / runtime failures | 0 / 0 / 0 | **0 / 0 / 0** |

The exact endpoint trades some curved collection for sustained yaw, without
failing those screens. A yaw-P-only candidate and freezing the integrator at
every brief acceleration-limited phase were insufficient; their sources and
failed results remain in the external evidence folder, not extra runtime modes.

**Still not general admission.** The transition audit scores full 2.5 s segments
at forward **80.9%**, reverse **69.0%**, strafe **70.2%**, followed by about
**59% yaw**. It does not replace these with favourable tail windows. The final
yaw request integrates to 0.877 rad; its body-rate loss budget is 0.194 rad
governor/filter shaping, 0.0027 rad pipeline delay and 0.165 rad tracking.
Both command policy and transient tracking matter now. The next batch should
check whether the controller's corrected body-motion request is consistent
with cadence and active stance/swing endpoints. Do not bypass governor safety,
raise gains to cover this mismatch, widen the score window or grant native
control authority from aggregate translation alone.

**Governor follow-through, same saved trace, no extra simulator campaign.** The
audit now decodes the already-recorded reason mask. In the short yaw segment,
low support margin is flagged on 98.6% of frames and low model-fusion trust on
78.6%; high tilt, high roll/pitch body rate and recovery hold are absent. Mean
governed yaw is 0.2745 rad/s versus the 0.35 request. Reverse has low support
margin on 88.6% and low trust on 66.4% of frames. These flags are not themselves
proof that protection is unnecessary: the retained base estimator still owns
contact/model diagnostics even when the native probe replaces selected H/V/tilt
state components. Statistical velocity accuracy does not qualify contact-model
trust or static support. Keep these signals separate rather than assign trust=1
from a small velocity error. The PI prototype currently adjusts body/foot motion
after the gait has selected cadence from the governed command; consistent
cadence/endpoint planning is the next concrete software direction, not disabling
support protection or revisiting the frozen filter's uncertainty study.

New `physics_native_interval_pi_*` CTests explicitly select both experiments;
five screens pass. The original no-PI native turn tests remain below 70%, not
relabeled or hidden. Fifteen focused source/control/math tests pass; the server
build succeeds. Default-path height/tripod/canonical regressions are recorded in
the current closeout: **4/4 CTests pass**, covering WAVE/slow-forward height,
tripod support and all nine canonical locomotion cases. No full verification,
soak, new uncertainty qualification
or physical test is substituted for the remaining transition failures.

Raw sources, binaries, traces, audits and rejected candidates:
`/home/volly/pico/hexapod-evidence/native-transition-resolution-20261105-01`.
Machine-readable record:
`docs/testing-baselines/hardware/practical-native-transition-resolution-2026-11-05.json`.

#### Transition spatial consistency — 2026-11-05

**Kept, native simulation only, default off.**
`HEXAPOD_NATIVE_FOOT_TRACKING_SCREEN=1` requires the existing active, eligible
native PI tracker; the flag alone cannot activate feedback. It applies two
independently screened corrections:

1. The complete swing resolver now receives the same corrected body motion as
   stance, rather than the earlier uncorrected request. This makes touchdown
   tangents, the bounded capture allowance and motion-scaled clearance use one
   nominal motion. It is not a tangent-only intervention or a change to the
   capture gain. Spatial consistency alone raises reverse from 69.0 to 72.9%,
   strafe from 70.2 to 71.3%, and short yaw from about 59 to 62.4%.
2. The stance travel allowance was latched as `speed_at_plant × stance_duration`.
   During the subsequent yaw acceleration it continued using that earlier slow
   speed: legs 1 and 2 spent **188/252** planned-stance frames near the old limit.
   The native experiment refreshes the **same formula** from the currently
   requested planar foot speed and stance duration, retaining the maximum
   allowance during that plant. There is no new multiplier, plant rebase, phase
   reset, geometric reach expansion or physical-contact assumption. Held-support
   paths are excluded. In the measured short-yaw segment, near-budget fractions
   fall to zero on all six legs; short yaw reaches 67.6%.

Both changes leave the governor, cadence, duty, support assessment, plant
solver, actuator model and raw safety unchanged. They do not qualify a general
runtime variable-stroke policy. The implementation and new pure helper tests
cover constant demand, acceleration/reversal, deceleration, planar speed and
invalid cadence/velocity. A swing endpoint derivative test checks consistency
with the corrected stance twist. Existing source/physical/expiry guards still
decide whether the native tracker can run.

| Full-window combined-noise seed 1 | Previous PI + exact endpoint | Plus both spatial corrections |
| --- | --- | --- |
| Forward transition | 80.9% | **80.1%** |
| Reverse transition | 69.0% | **73.0%** |
| Strafe transition | 70.2% | **70.4%** |
| Aggregate transition translation | 74.1% | **75.1%** |
| Short yaw segment | about 59% | **67.6%, still fail** |
| WAVE translation | 86.2% | **87.6%** |
| Curve translation / yaw | 80.8 / 86.1% | **82.9 / 87.4%** |
| Sustained positive / negative yaw | 71.6 / 70.7% | **75.6 / 75.4%** |
| Sustained turn translation | 1.5 / 3.0 mm | **3.4 / 2.1 mm** |
| Source / bus / runtime failures | 0 / 0 / 0 | **0 / 0 / 0** |

The new `physics_native_interval_foot_transitions` test requires **each** full
500-frame translating segment to collect at least 70%, not just the pooled
distance. Its name/CLI explicitly say translation. It also reports the failed
yaw result; it is not an all-transition or all-axis admission test. Strafe's
70.4% is a narrow fixed-seed pass, not robustness evidence. The original PI-only
tests retain their earlier selection, and the original no-PI turn failures are
not removed or relabeled.

**Rejected and removed candidates, artifacts retained:**

- Feeding the complete fast PI request into the gait scheduler made native
  estimated speed reach 0.2528 m/s, beyond the unchanged 0.25 m/s domain. It
  stopped after 259 active frames with one runtime fault and no bus failure.
  It is not a reason to relax the domain or command limits.
- Preserving the last emitted landing XY when entering stance removed one
  target reset and improved forward/reverse, but strafe fell to **68.4%**.
  Short yaw remained below 70%. It is not retained on the strength of its
  better aggregate translation. No touchdown-continuity switch ships.

**Remaining blocker.** Short-yaw body-axis rate accounting now separates
0.1823 rad request shaping, 0.00266 rad pipeline delay and 0.1013 rad tracking
loss over the 0.87675 rad request. Segment Euler yaw is 0.59236 rad; whole-case
yaw is 0.56842 rad because it also includes earlier uncommanded heading changes.
Both corresponding 70% checks remain failed; neither metric is substituted for
the other. Removing stale stroke clipping helped, but did not explain all of
the lag. Protective low-margin/model-trust signals remain active.

Next useful direction: coordinate **slow tracking demand** with feasible stride
timing without injecting the fast proportional correction into cadence. A
prospective integral-only or bandwidth-separated timing request is a distinct
candidate from the rejected full-PI scheduler path. It needs source epoch/age
fencing, configured command bounds, no double phase update, unchanged governor
support/recovery checks, and per-segment scoring. Do not cover the remaining
loss by increasing gains, enlarging reach, dropping protection, changing windows
or repeating uncertainty qualification.

Verification: **7/7 targeted CTests pass** (two helper/audit suites and five
explicit spatial prototype screens); **11/11 normal-path source/control tests
pass**. The server builds and canonical `aggressive_governor` passes with two
strides, no held/read failure and no fault. No full verification, 60 s stand,
soak, extra seed campaign or physical test was run in this follow-up. The frozen
filter, interval reconstruction, qualified replay executable, v16 and completed
200-trial result retain their previous checksums.

Artifacts and rejected sources:
`/home/volly/pico/hexapod-evidence/native-transition-coordination-20261105-01`.
Record:
`docs/testing-baselines/hardware/practical-native-transition-coordination-2026-11-05.json`.

#### Yaw normalisation root cause — 2026-11-05

The proposed bandwidth-separated timing experiment was implemented and tested
first. It admitted only the preceding sample's integral yaw correction, fenced
epoch/time/expiry, rejected reversals/nonplanar commands and bus/mode/recovery
faults, and retained configured command bounds and governor scaling. Its guard
unit tests passed. It left translating segments numerically unchanged and raised
positive active-segment yaw from 67.6 to **70.3%**, but whole-profile yaw still
failed. The independently added reverse-yaw transition reached only **64.6%**
active-segment yaw (64.2% without it). This was **insufficient**, not an admission.
The loop, its temporary runtime selector and its additional controller memory
were removed; source, tests, binaries and traces are archived externally. The
tracking-controller header is byte-identical to the pre-experiment version.

**Deeper cause found in `gait_params.cpp`.** `normalizedWalkCommandMag` combined:

```text
translation term = hypot(vx, vy) / nominal_planar_speed       [dimensionless]
old yaw term     = abs(yaw_rate) * turn_radius / nominal_yaw  [metres]
correct yaw term = abs(yaw_rate) / nominal_yaw                [dimensionless]
```

The old yaw contribution was numerically multiplied by the configured radius
(normally 0.11), although both the angular request and its nominal reference
were rates in rad/s. This suppressed yaw demand in the shared cadence/stride
normaliser. It does **not** mean cadence or travel was suppressed by exactly
9.1×: the normaliser also has a fallback floor, preset offsets and clamps.

Corrected scaling gives equal normalised nominal translation and nominal yaw
equal cadence demand, with either yaw sign and independently of the radius's
numeric value. Physical foot radius is still handled by the existing geometric
twist field `v + omega × p`; it is not replaced by a unit-radius robot. A new
math/scheduler test checks nominal-rate equivalence, radius independence,
unchanged pure translation and rejection of physical, point-profile and
unapplied native evidence.

**Retained path.** The builders now accept an explicit internal
`GaitYawNormalization` mode. Their default remains `LegacyRadiusWeighted` so
ordinary production, old replays and existing tuning are not silently changed.
`HEXAPOD_NATIVE_YAW_NORMALIZATION_SCREEN=1` selects `Dimensionless` in the native
scheduler only when native PI/foot selections and fresh, eligible native
simulation evidence are also present. Both preview and committed timing use the
same selection through `GaitScheduler::compute`. There is no additional timing
loop, phase reset, gain increase, governor override, sensor change or physics
change. `GaitTurnNominalRadiusM` retains its legacy production meaning; this is
not a new TOML/CLI production mode.

| Fixed combined-noise seed 1, full windows | Spatial corrections, old yaw units | Plus corrected yaw units |
| --- | --- | --- |
| Forward / reverse / strafe translation | 80.1 / 73.0 / 70.4% | **identical** |
| Positive whole-profile transition yaw | 64.8% | **73.7%** |
| Negative whole-profile transition yaw | 66.9% | **75.4%** |
| Positive / negative active-segment yaw | 67.6 / 64.2% | **76.4 / 72.7%** |
| Sustained positive / negative yaw | 75.6 / 75.4% | **79.9 / 79.6%** |
| Sustained-turn translation | 3.4 / 2.1 mm | **0.68 / 0.36 mm** |
| Curve translation / yaw | 82.9 / 87.4% | **85.9 / 90.5%** |
| WAVE translation | 87.6% | **identical** |
| Source / bus / runtime failures in six screens | 0 / 0 / 0 | **0 / 0 / 0** |

The new `physics_native_interval_yaw_units_*` CTests explicitly select native PI,
the previously screened exact endpoint/spatial corrections and corrected yaw
units. `--physics-feedback-transition-screen` enforces **all three** full
translating segments plus both whole-profile and active-segment yaw >=70%.
`transitions_yaw_reverse` keeps the identical translating prefix and changes
only the final requested yaw sign. The active-segment score includes every
sample assigned to that request; the offline audit's within-segment unwrap omits
the cross-boundary pair and remains separately labelled. Neither is substituted
for a failed metric. Older no-PI/old-units failures remain recorded and their
CTest selections are unchanged.

**Verification:** 6/6 bounded native behaviour screens, 15/15 focused
source/control/math tests and all 9 canonical locomotion cases pass. The
canonical run deliberately sets the native PI/foot/yaw-unit flags while using
its ordinary non-native estimator: eligibility keeps the new path inactive,
including during aggressive governor and safety recovery. No full verification,
60 s stand, seed/soak campaign or physical work was run. Qualified filter/math,
replay binary, v16 and the completed 200-trial result retain their checksums;
the old uncertainty campaign was not rerun or reinterpreted as new-trajectory
qualification.

**Next boundary:** the named fixed-seed transition behaviour blocker is closed
for this opt-in simulation combination. Before broader control admission,
freeze/review this candidate's source/model/profile contract, especially the
narrow 70.4% strafe margin and trajectory-specific uncertainty/performance
scope. The real source still reports no normal-server simulation-control
capability. Do not turn this engineering pass into a default flip, physical
permission or automatic reuse of the old conditional study for new paths.

Evidence, including the removed integral-timing experiment:
`/home/volly/pico/hexapod-evidence/native-slow-timing-20261105-01`.
Machine-readable record:
`docs/testing-baselines/hardware/practical-native-yaw-normalization-2026-11-05.json`.

#### Promotion work — prospective software gates, 2026-11-05

User authorization now includes working towards promotion; physical work remains
deferred. Promotion here means an explicitly selected simulation consumer, not
physical drive permission, a production-default flip or global uncertainty
qualification. The unchanged point/interval filters and old 200-trial evidence
are preserved. No extra timing loop is being reintroduced.

Order of work:

1. Freeze the corrected candidate and run a small development robustness matrix:
   all six existing profiles at independent acquisition-noise seeds **2, 17, 73**
   (18 trials total). Keep complete translation/yaw windows, all three segment
   gates, independent safety and all existing accuracy limits. The narrow strafe
   margin must be tested, not hidden by pooling other segments.
2. Fix any genuine defect exposed by that matrix before qualification. Do not
   loosen 70%, remove a failed seed, lengthen scoring windows or silently increase
   gains. A failed candidate remains recorded.
3. If development passes, freeze **one 200-total** prospective closed-loop study
   across the six profiles and fresh acquisition-noise seeds. Select a single
   endpoint per trial before execution; score marginal height/velocity/tilt
   confidence separately using the existing 95% / 95% / 99% regions and one-sided
   95% Wilson lower bound >=0.90. Require behaviour/accuracy/integrity on every
   trial as well. This is new-path evidence, not a regrade of old captures.
4. Only a passing candidate can proceed to explicit simulation integration with
   component-bound admission/revocation, worker deadline and source/epoch guards,
   independent raw safety, and hardware exclusion. Asynchronous normal-server
   readiness must not be inferred from a harness which waits for each current
   completed estimate while its virtual clock is paused.

`tools/run_native_promotion_screen.py` freezes binary/source/environment hashes
and case/seed/scoring-time assignments, refuses reuse of an output directory,
retains failed trials and does not grant authority. Observer-wait/control wall
times are engineering diagnostics, not a claim of production deadline or p99
qualification. The development manifest is frozen before results at
`/home/volly/pico/hexapod-evidence/native-promotion-development-20261105-01`.

**Development finding, not promotion:** that first matrix passes 16/18 profiles.
Seed 17 fails the strafe segment at **69.7688%** in both yaw variants; the
translating prefix is identical, so this is one reproducible transition miss,
not two independent failures. All 18 selected confidence endpoints cover all
three components; 18 trials are not enough for the qualification confidence
rule. Do not start the 200-trial study on this candidate.

An actual-stance-endpoint swing-origin experiment improved seed 17 to **71.36%**
strafe / **77.51%** reverse, but its predeclared 24-case screen regressed seed 1
transition/curve and seed 17 curve by crossing the unchanged **0.25 m/s**
estimator operating domain. It is rejected and removed, not stacked with the
next experiment. Its new unit test/source/binary and failed results are retained
under `native-liftoff-promotion-development-20261105-01/rejected-source` in the
external evidence directory.

The next isolated experiment checks a conflicting contact-progress policy:
`computeLegContactDecisions` permits any raw early-swing contact to lift during
the existing `tau < 0.45` grace, but `adjustSwingTauAndVerticalExtension` can
still snap non-confirmed contact to `tau=1`, or move a stale airborne candidate
to `tau >=0.92`. An explicit native-only policy retains the original progress
inside that already-existing grace; subsequent touchdown/reach-down behaviour
and ordinary production defaults are unchanged. This is tested separately from
the rejected swing-origin experiment, with no gain, cadence, domain or scoring
changes. The new candidate gets the same three additional noise seeds plus the
original seed 1 (24 fixed case/seed pairs); new failures remain recorded.

**Experiment closeout:** the endpoint-only matrix passes **20/24**, not admission.
The grace-only change leaves seed 17 strafe at **68.69%**, despite passing
accuracy/integrity and yaw. Combining the two removes some jumps but still
crosses the 0.25 m/s domain on seed 1 forward entry (observed estimate
**0.25285 m/s** at step 609). Neither change remains in the runtime. Their
unit/source/log artifacts remain in the evidence archives; the temporary
endpoint-only unit target was removed with its rejected runtime candidate.

A reference-lead candidate was drafted, then **abandoned before a motion test**:
the actual walking command processor uses acceleration slew when
`enable_chassis_accel_limit` is true and bypasses the exponential filter, even
when `enable_first_order_filter` is also true. Its configured 0.10 s exponential
constant is therefore not this path's effective delay. Inverting that constant
would be an unjustified controller change. The draft is archived and removed.
Do not claim it was a successful or scored experiment.

**Final decision:** retain the pre-review controller/planner/contact equations
byte-for-byte; keep the yaw-units correction default off. Retain only the new
explicit-seed/fixed-endpoint motion harness and frozen promotion tooling. The
tool now refuses to create a qualification campaign without a passing
**identical-candidate 24-trial development result**, including every complete
transition segment. This is a prospective guard, not a reclassification of the
completed 18-trial miss. Old result files are immutable.

The 18-trial baseline has no source, bus or runtime failures. Worst measured
height RMSE/p95 is **5.68/10.92 mm**, velocity RMSE/p95 **2.41/4.65 mm/s**, and
tilt p95 **0.269 degrees**. All 18 preselected endpoints cover each marginal
component. This is encouraging development evidence, not enough trials for the
frozen statistical rule. Worst per-trial observer-wait/control-step wall p99
is **0.769/0.130 ms** on this WSL host; these are harness diagnostics, not normal
server or Pi deadline qualification.

**Next bounded fix direction:** instrument/replay the actual native PI output
and contact-mode transitions to separate reference-shaping loss, PI output
slew, stance/swing discontinuities and plant tracking. The existing trace's
`shaped_*` values are **before** the native body PI; calling all remaining loss
"plant tracking" cannot identify which layer caused it. Preserve the rejected
seed-17 reproducer, ordinary safety and estimator domain. Do not retune noise,
reuse old confidence certificates, or apply the unused exponential-filter
inverse. Once an actual fix survives the fixed matrix, freeze one <=200-total
closed-loop study, then test a real asynchronous simulation consumer. Neither
virtual-clock waiting nor the current source's observation capability grants
normal-server control admission.

Machine record:
`docs/testing-baselines/hardware/practical-native-promotion-review-2026-11-05.json`.

#### PI output isolation and component-reset follow-up — 2026-11-05

The new diagnostic records the native PI's unconstrained request and actual
velocity/slew-limited output, including the two-command delayed value used by
the harness's plant response. No controller equation changed for that recording:
the seed-17 baseline reproduces **69.7688%** strafe exactly. Scorer-only signed
loss accounting now conserves the complete budget and distinguishes PI
correction, PI limiting, the command pipeline and downstream foot planning /
IK / servo limits / plant response. The old `plant_tracking` field is retained
as a historical alias but explicitly marked **not isolated contact dynamics**.

Over the complete 150 mm commanded strafe, the pre-PI shaped request is
140.65 mm, desired PI input 225.73 mm, limited output 221.87 mm, aligned output
220.39 mm and actual progress 104.65 mm. PI limiting is only **3.86 mm**; its
feedback already supplies substantial extra demand. Increasing gain or
inverting an unused exponential input filter is not justified by this census.

One concrete controller-memory issue is visible: the old backward integral
survives a transition to strafe because the slewed whole-reference dot product
never becomes negative. The native test candidate resets the **individual**
component when its request stops or reverses, preserving the continuing
component's correction. Gains, cadence, foot paths, actuator limits, safety,
uncertainty and scoring windows are unchanged. The default remains the legacy
whole-vector reset; only `HEXAPOD_NATIVE_PI_COMPONENT_RESET_SCREEN=1` with active
eligible native PI can select the experiment. Component stop/reversal tests
check that the other axis is not erased.

The first seed-17 screen improves strafe to **71.7046%**, with reverse
**71.4327%**, whole-profile yaw **74.46%**, no runtime fault and peak planar
speed **0.228 m/s**. This is a development result, not admission. A frozen
24-case matrix across seeds 1/2/17/73 and the same six profiles is the next gate,
before any new <=200-total statistical study:
`/home/volly/pico/hexapod-evidence/native-component-reset-development-20261105-01`.

**Component-reset matrix: 24/24 pass.** Minimum forward/reverse/strafe segment
collection across the four declared seeds is **80.09 / 71.43 / 71.70%**. All
selected height/velocity/tilt endpoints cover their regions; that small screen
is not statistical qualification. The original 16/18 baseline remains failed.
The diagnostics-only baseline preserves all **2,349** saved physical position,
velocity and attitude frames exactly.

Before spending the 200-trial budget on the instantaneous harness, the next
screen tested usable completed-state latency. With the legacy forced **20 ms
collection**, five seed-1 profiles pass but curve leaves the unchanged 0.25 m/s
domain (estimate 0.25366 m/s, raw peak 0.24463 m/s). No bound was widened. The
source already supplies atomic native bundles, so forcing 20 ms is not necessary
for their chronological reconstruction; asynchronous results can instead be
used with their original completed-state timestamps and explicit age bounds.

A test-local bounded-lag consumer now preserves an **actually computed older
snapshot**, not a newer value renamed to an earlier time. It retains original
acquisition/estimate/completion/expiry identity and independent raw safety.
Coverage/accuracy compare against truth at that older endpoint. A preselected
one-bus-tick profile has a strict **5 ms** control age/expiry budget; a separate
10 ms diagnostic is not admitted. Both pass seed-1 curve, but the 10 ms
diagnostic misses reverse at **69.17%** in seed-17 transitions. The 5 ms screen
passes that transition, including reverse **71.92%** and strafe **71.28%**.

**5 ms completed-state matrix: 24/24 pass.** It uses the same 24 case/seed
assignments, now explicitly at 5 ms completed-state lag:
`/home/volly/pico/hexapod-evidence/native-completed-lag1-development-20261105-01`.
Four focused suites pass, including rejection of stale/future/misdated snapshots,
conflicting policies, stricter-expiry bypass and mismatched qualification time
policy. The runner cannot transfer an instantaneous development result into a
lagged qualification contract. This is
bounded-lag control evidence, **not** a real asynchronous scheduling, Pi,
physical, default-switch or normal-server control admission.

#### Frozen 5 ms qualification — 2026-11-06

The [prospective scope](testing-baselines/gates/practical-native-control-lag1-v1.json)
binds one 200-total run, not 200 per profile and not retry-until-pass. Manifest:
`/home/volly/pico/hexapod-evidence/native-lag1-qualification-20261106-01/manifest.json`,
SHA-256 `17a680d15f72763e627504a472b8fefe55a0e14333c202657b1366b8b347497d`.
Each trial uses a fresh seeded noise trajectory and one preselected endpoint.
The original completed timestamp defines truth and the strict 5 ms expiry.
Coverage is marginal over the frozen profile/time mixture, not simultaneous
package confidence or a separate confidence claim for every motion profile.
The existing simulated base position/heading/joints and independent raw safety
channels remain; they are not physical sensor qualifications.

Trial 11, seed `202611051011`, exposes a forward-motion operating-domain exit
before its selected endpoint: raw peak planar speed 0.2763 m/s, completed
estimate 0.2613 m/s against the unchanged 0.25 m/s domain. The controller rejects
the missing/unavailable result and enters a fault; source loss and bus failures
are both zero. The trace-only rerun reproduces the physical result exactly.
This is a real closed-loop failure, not missing coverage data to be discarded.
Trial 27 also misses complete-window strafe (66.61%). The run finished without
candidate changes; normal-server admission remains blocked.

**Final result: 172/200 end-to-end pass.** The 28 failures comprise 20 complete
short-strafe misses, two complete short-reverse misses and six early domain
faults. Sustained turn is 30/30, reverse turn 29/29, WAVE 23/23, curve 37/38,
transition 22/32 and reverse-yaw transition 31/48. Missing preselected endpoints
remain failures in the original 200 denominator. Marginal containment passes:
height **190/200, lower 0.9181**; velocity and tilt each **194/200, lower 0.9430**
against 0.90. This is not simultaneous confidence or per-profile qualification.
The source/estimator uncertainty result is retained, but cannot override the
failed closed-loop admission gates. No new uncertainty trial is automatically
launched to fix a controller failure.

The read-only result audit reproduces all raw/report scores and verifies every
record. All 20 pins matched before subsequent development; their exact contents
are also verified inside `frozen-candidate.tar.gz`. The atomic diagnostic for
seed 11 also exits the domain (raw peak 0.2589 m/s), separating this failure from
delay alone. [Machine-readable decision](testing-baselines/hardware/practical-native-lag1-qualification-2026-11-06.json).

The production server and related controller targets rebuild. Eleven focused
suites pass, including the full nine-case canonical locomotion suite with the
new component-reset selector present but ineligible outside the native probe.
Log: `/var/tmp/native-coherent-checks-20261106.log`.

**Bounded development batch (not admission):** keep the frozen candidate
unchanged until all 200 trials finish, then archive it before any equation
change. Screen a separate default-off planar proportional-feedback bandwidth
experiment using the already configured 0.10 s command-filter time constant,
with frame-transported memory. Keep the integral driven by the actual current
completed-state velocity error, retain component resets, configured output
limits and independent raw safety. This isolates fast P response from steady
tracking; it is not a covariance/model/measurement-timestamp modification.
The same-input seed-11 trace shows PI forward output approaching 0.197 m/s
while physical forward velocity is briefly negative, followed by a contact
acceleration faster than the command slew can reverse. That motivates this
screen but does not prove it fixes the plant.

First screen: exact speed-exit seed 11, strafe-miss seed 27, old narrow-margin
seed 17, and one example of each other profile. Check complete original windows,
unchanged 0.25 m/s domain, all height/velocity/tilt accuracy and raw safety.
Reject the candidate if it regresses a green screen; do not sweep gains,
reinterpret an aborted trial as only a coverage miss, or launch another
qualification automatically. If filtering is insufficient, the next distinct
causal split is height-update/contact-reference coupling versus planar
command/stance response, not a broader domain or an estimator-noise retune.

**Planar P bandwidth result: rejected and removed.** Five of seven development
screens pass. Seed 11 still exits the domain at step 618. Seed 27's strafe
improves from 66.61% to 72.19%, but the case subsequently exits the domain at
step 1982. That is not a pass. No new filter selector, planar filter state or
controller equation remains. Rejected source/binaries/results:
`/home/volly/pico/hexapod-evidence/native-planar-p-development-20261106-01`.

**Feedback-channel split:** the same seeded source/noise/timing and controller
selections can now be run diagnostically with height/tilt replacement separately
removed. Velocity stays active so PI/foot/yaw eligibility is not inadvertently
disabled with it. This is not permission to substitute ideal simulation height
for qualified physical height. Promotion scoring rejects anything other than
the complete component mask 7.

| Seed | Full native H/V/tilt | V + tilt, base height | H + V, base tilt | V only, base H/tilt |
| --- | --- | --- | --- | --- |
| 202611051011 | domain exit, step 618 | pass; strafe 72.73% | domain exit, step 618 | pass; strafe 72.50% |
| 202611051027 | strafe 66.61% | pass; strafe 71.05% | strafe 63.04% | pass; strafe 71.26% |

These six diagnostic runs isolate **height-feedback consumption** as a causal
contributor in both cases. They do not establish that every failure in the
200-run study has the same cause, nor that the height estimate is inaccurate.
The estimate passed its declared marginal coverage/accuracy study. Artifacts:
`/home/volly/pico/hexapod-evidence/native-feedback-channel-split-20261106-01`.

**Next isolated implementation:** a default-off native height-command response
screen smooths only the controller's height-hold correction, using the existing
0.10 s command time constant. It does not filter/relabel the estimated height,
change covariance or expiry, replace height with truth, alter ground-reference
storage, or relax the 40 mm hold cap. First test the same two failures with all
three native components restored, then the earlier seed-17 transition and
other motion profiles. The full promotion scorer explicitly rejects this
unscored selector. A failure returns the experiment to diagnosis; no fresh
qualification campaign is implied.

**Height-response result: partial, retained test-local only.** The initial
seven screens pass **6/7**. Seed 11 now completes with translation segments
84.81 / 77.57 / 72.88%; seed 27 still misses strafe at **66.43%** (no fault).
Seed 17 and all four other profiles pass. A bounded follow-up checks the other
five *already exposed* domain-failure seeds, not fresh qualification: four
clear, but `202611051043` still exits at step 610. Thus **5/6**, not 6/6, of the
previous domain cases clear. There is no promotion from this partial result.

Turning the existing contact-height clearance OFF is diagnostically worse:
seed 27 faults at step 917 and formerly green seed 17 faults at step 1981.
The opt-out is rejected, not installed as a fix. Retain contact-height clearance.
The original posterior/uncertainty, raw safety and all gates remain unchanged.
The production server and related targets build; **six final focused suites
pass**, including source/epoch/expiry fencing, cadence-equivalent command
response, runtime observation and rejection of partial/unscored qualification.
Protected math, replay binary, v16 and prior 200-trial evidence hashes match.

[Development record](testing-baselines/hardware/practical-native-height-feedback-development-2026-11-06.json).
Next bounded batch: instrument raw/conditioned height-hold correction and each
leg's stored ground-height reference across the actual range-update corrections
for seeds 43 and 27. Separate nominal-stance/height-hold response from
swing-clearance/reference response before changing another controller path.
An uncertainty-aware control residual or correction-aware reference update
must use the actual declared posterior, preserve real body heave and leave
independent raw safety untouched. Do not substitute ideal height, disable
clearance, tune the covariance to a controller failure or repeat the 200-run
study before this engineering blocker is closed.

#### Height correction versus physical heave — 2026-11-06 follow-up

The next batch extended the existing `HEXAPOD_FOOTHOLD_REACH_TRACE` (no wire
change) with raw/conditioned hold, integral, completed-state time and prior
ground-reference fields. Motion traces also record the original observation
covariance and estimate time. These are scorer-only diagnostics, not estimator
inputs. With unchanged controls they reproduce the named failures.

**Root-cause evidence:** seed 43's peak walking height-hold/integral is only
`3.41e-12 m`, so tuning that hold cannot close its failure. The old stored
world-height anchor nevertheless appears to move **6.35 mm** over a swing when
viewed against true world height. Seed 27 has **17.70 mm peak / 9.91 mm median**
apparent ground motion over swing spells. With native H replacement removed
diagnostically, the corresponding ground-reference variation in seed 43 is
only **0.022 mm peak**. The terrain did not move: a posterior height correction
changed the body-to-stored-world-reference relation. This explains why keeping
contact clearance is necessary but blindly reusing its old world-Z reference
is incompatible with a corrected height estimate.

Implemented **default-off** `HEXAPOD_NATIVE_HEIGHT_REFERENCE_SCREEN=1`:

- Transport stored contact-reference Z by posterior height change **minus real
  integrated vertical heave**. Continue updating references from actual contact
  kinematics, and retain all existing swing clearance and reach projections.
- Use the profile's already retained simulated base vertical velocity. This is
  an explicit synthetic-base assumption, not a new sensor measurement, a truth
  file input, physical VZ qualification or replacement of the height posterior.
- Match vertical velocity samples to the **original completed height times**,
  using a fixed eight-sample buffer. Do not integrate current bus velocity over
  an earlier height interval, interpolate missing samples, renew expiry or
  forecast an unavailable state. Missing matches clear references until real
  matching samples exist. Epoch/time/source/expiry boundaries clear history.
- Keep the posterior, covariance, source capability, raw safety, controller
  gains, actuator limits, gait and all acceptance gates unchanged. The old
  promotion scorer rejects this new unscored selector.

The initial current-time prototype passed the eight targeted profiles and
cleared **21/28** exposed failures, but its heave interval was one tick ahead
of the delayed height interval. It is superseded by completed-time matching.
New unit checks explicitly exercise accelerating heave with a 5 ms delayed
height; zero physical ground motion must produce zero reference shift, while
a separate 10 mm estimator correction must shift the anchor by exactly 10 mm.
Real heave, body/world axes, epoch resets, missing matches and default-off/
physical exclusions are checked separately.

**Rejected alternative:** replacing height smoothing with the minimum error
supported by the existing 95% height interval passed only 1/4 targeted cases.
Adding that same residual ahead of smoothing passed 3/5 and regressed seed 17.
No interval was widened, but the controller correction was insufficient.
The temporary covariance-control metadata, selector and controller residual
were removed; the saved source/binary/results remain external evidence.
This is not evidence that the estimator's confidence model should be retuned.

Completed-time matching alone with height-command smoothing clears **19/28**
already exposed failures. All 28 complete without source/bus/runtime faults or
accuracy failures; all six original domain exits clear. Nine short-strafe
segments still miss 70% (68.72–69.82%). These results belong to that archived
candidate, not every later variant. The 172 previously green qualification
trials are not assumed green under a changed candidate.

Contact geometry also needs height and joints at the same time. Reconstructing
only the already observed query-to-joint-sample heave passes eight targeted
profiles and clears six of those nine strafe misses. Feeding this reconstructed
height into the height PI instead passed only **2/6** pilot cases; that extra
controller path was **rejected and removed**. The height PI retains the original
completed posterior, with the separately selected command smoothing.

#### Coherent completed-state consumption and lateral response — 2026-11-06

The mixed-time test adapter used delayed H/V/tilt with current joints, heading
and base geometry. A new **test-only** coherent comparator restores the actual
cached base sample at the original completed query before replacing H/V/tilt.
It uses a bounded four-state ring, requires an exact timestamp match and keeps
the sample's original identity/time and posterior expiry. Missing history is
rejected, not interpolated or forecast. Current independently timestamped raw
gyro remains the safety channel: the unit test trips the rapid-rate rule from
current gyro even when the control kinematics belong to an older sample.

`--physics-coherent-lag-screen SIM CASE SEED COVERAGE_INDEX LAG_STEPS` compares
the original six motion profiles, without changing their gates. With both
height selectors on, the coherent pilot passes **11/12**. Seed 17's strafe is
**69.984547739%**, still a failure, not rounding permission or admission. The
original promotion scorer explicitly rejects coherent/height-experiment
results. A later ring-buffer optimization preserves the timestamp and safety
unit checks; the 11/12 archive predates that storage-only optimization.

`--physics-coherent-step-screen` additionally measures steady lateral response
at signed 0.03/0.06 m/s. This diagnostic is not a substitute for a short
transition gate. All four runs complete, on one paired noise seed. Complete
late gait-cycle means are:

| Requested Y (m/s) | Actual Y (m/s) | Applied gait Y (m/s) | Applied/actual |
| --- | --- | --- | --- |
| +0.03 | +0.027007 | +0.049291 | 1.8251 |
| −0.03 | −0.027902 | −0.049515 | 1.7746 |
| +0.06 | +0.055105 | +0.094509 | 1.7151 |
| −0.06 | −0.056719 | −0.095790 | 1.6889 |

This is evidence of finite lateral plant/command response, not estimator
inaccuracy or proof of servo saturation. Partial-cycle averages are not used
to fit a gain. The four complete-cycle means give a through-origin nominal
inverse response `sum(U*V)/sum(V*V) = 1.7205249025782072`, frozen before
replaying short transitions. The default-off
`HEXAPOD_NATIVE_LATERAL_FEEDFORWARD_SCREEN=1` applies it to the lateral
**reference only**, not measured contact pulses or the P/I gains. It requires
the coherent test policy and keeps existing speed/slew/safety limits. Ordinary
policies and physical evidence cannot use the fit. The frozen promotion scorer
rejects this selector as well. This is a development calibration on this plant,
not a physical calibration or a new default.

The bounded feed-forward pilot passes **12/13**, including the previously
failing strafe seeds and both sustained turns, WAVE and the basic curve. Seed
202611051192 exits the unchanged 0.25 m/s observation domain at index 1984,
during the strafe-to-reverse-yaw transition: observed speed 0.2500424 m/s,
plant peak 0.2569600 m/s. Its translating segments pass 83.15/74.73/84.81%,
but the incomplete profile still **fails**, with runtime fault 4 and healthy
bus/source. This candidate is not promotable; the failure must not be waived
as a small domain exceedance. No coefficient was refitted to that result.

The follow-up combined that frozen feed-forward with proportional planar
feedback filtering at the **existing** command response time; integral evidence
and all limits remained unchanged. It passes only **6/13**, despite translating
segments collecting more travel. Seven runs exit the domain shortly after the
turn starts. This feedback-filter path, selector and temporary tests were
**removed**; the exact candidate source/binary/results are archived as
`native-two-dof-response-development-20261106-01`. Do not revive it as a safety
fix or assume that filtering contact-periodic velocity improves damping.

The paired unfiltered transition traces distinguish this from torque saturation
or a held physics sample. In the failing feed-forward run, speed rises from
0.046 m/s at the last strafe frame to 0.226 m/s 100 ms into the turn, falls to
0.035 m/s and rises again to 0.257 m/s. Applied lateral commands reverse while
contacts are on the planted tripod; link speed and torque remain finite. The
no-feed-forward coherent comparator stays near 0.11 m/s through that same
early-turn span and completes. This supports a coupled outer-controller/gait
response problem, but does not isolate a contact-solver defect or establish
causality from one scalar correlation.

Matched indices 1900–1982 (83 frames, 415 ms) give peak speed
**0.12593 m/s without / 0.25696 m/s with** nominal lateral feed-forward.
PI slew-limited fraction is **36.14% / 92.77%**, and planar applied-command
total variation is **0.58382 / 0.80748 m/s**. Neither trace reaches the stance
stroke budget in this window; maximum stance Cartesian distortion is below
`8e-17 m`. Thus the saved pair does **not** support a stroke-budget or Cartesian
clipping fix. `paired-audit.jsonl` and `transition-analysis.json` retain the
matched pipeline and full windows; they do not convert a shortened failed turn
into a successful full-profile score.

Next bounded batch, in order:

1. The initial matched-window audit above clears stroke/clipping as a lever.
   If further mapping work is needed, audit the **full translation-to-yaw transition**, including planned stance,
   actual contact, emitted Cartesian targets, slew output and body response.
   Use the saved paired traces; compare the same two-frame command pipeline.
   Check whether changing twist while the same tripod remains planted spends
   the old stance stroke and new turn stroke inconsistently. Keep whole-profile
   and per-segment scoring; a good translating tail cannot hide a bad turn.
2. If that map is consistent, identify the small-signal **cycle-level** planar
   response at fixed gait state. Separate periodic contact motion from the
   velocity envelope. A phase-/cycle-aware outer controller is more plausible
   than another arbitrary low-pass time constant, but it must preserve real
   acceleration, all possible sensor explanations and current raw safety.
   Do not change the estimator posterior to make the controller look smooth.
3. Implement only the identified defect or an explicit default-off controller
   comparator. Freeze its rule before checking the existing exposed seeds,
   then check the original six-profile development matrix. Remove rejected
   production branches; preserve their evidence outside the runtime.
4. Only after an identical candidate passes development should a **new,
   prospectively versioned, at-most-200-total** qualification be considered.
   It cannot inherit the old 172/200 or assume the old green trials stay green.

Do not widen uncertainty, loosen the 70%/0.25 m/s gates, retune the rigid solver
or rerun qualification to compensate for a failed engineering screen. Physical
validation and asynchronous scheduling admission remain separate and deferred.

Closeout: **8/8 focused suites pass in 34.04 s**, including the nine canonical
locomotion cases, after removing the rejected feedback filter. The production
server builds. An explicit original-profile replay with all new selectors off
reproduces the original three translation scores exactly. Protected estimator
math/binary, v16 and the original uncertainty-result hashes are unchanged.
No broad verify/soak, new qualification, hardware operation, commit or default
change occurred. WSL's full `/tmp` tmpfs blocked one rebuild; the final build
and tests used disk-backed `/var/tmp`, preserving all retained logs. The
[machine-readable closeout](testing-baselines/hardware/practical-native-height-reference-timing-2026-11-06.json)
records hashes, matched windows and each candidate's distinct denominator.

#### Lateral pulse-feedback causal comparator — 2026-11-06

The next comparator separates nominal inverse response from fast lateral
feedback without introducing another filter delay. Explicit default-off
`HEXAPOD_NATIVE_LATERAL_INTEGRAL_SCREEN=1` removes only the algebraic lateral
P term, retaining the existing bounded integral of actual measured error and
the previously frozen nominal lateral feed-forward. It requires that fit,
eligible simulated evidence and the coherent completed-state policy. X/yaw,
frame transport, slew/velocity/actuator limits, posterior and current raw safety
are unchanged. Without the fit or coherent policy, the selector has no effect.
The old baseline promotion scorer rejects this new candidate.

Before scoring, freeze the rule and exact binary for the same 13-case pilot
under `native-lateral-integral-development-20261106-01`. The causal question is
whether contact-periodic lateral P feedback excites the transition. A pass would
justify the original six-profile multi-seed development matrix, not physical
admission or inheritance of the old 200-run result. A failure does not authorize
fitting another gain, relaxing the domain or relabelling a shortened turn.

The frozen pilot passes **13/13**, including all eight exposed transition
cases, both sustained turns, WAVE and two curves. Seed 17's full strafe collects
99.36%; seed 202611051192 completes, with strafe collection 95.66%. This is a
causal controller comparison, not evidence that covariance should change.
The original six-profile/four-seed matrix then passes **24/24** accuracy,
integrity and behaviour gates. Both retain the complete original windows.
Eight focused suites, including canonical locomotion, pass in 34.02 s.

A new explicit `coherent_lateral_integral_v1` manifest (schema 2) pins this
candidate and all four selectors together, with actual coherent 5 ms old
completed states. Default `baseline_v1` scoring continues to reject those
selectors. Unknown candidates, mixed selections and candidate/time mismatches
are rejected; an old passing development result cannot open this qualification.
Nineteen promotion-contract tests pass, including original-time identity and
negative authority/selection checks.

After the identical-candidate 24/24 development prerequisite, the new single
**200-total** qualification is prospectively frozen. It uses previously unused
seeds 202611061000–202611061199 and preselected endpoints, with unchanged
Wilson, behaviour, accuracy and integrity gates. No retrospective rescore of
the failed 172/200 or repeated qualification until success is allowed.
[Frozen scope](testing-baselines/gates/practical-native-coherent-integral-v1.json).
This does not enable ordinary server control, physical use or real asynchronous
timing. The study's result must be recorded separately after completion.

**Completed result:** end-to-end **199/200**, not a pass. Component containment
is H **197/200** (one-sided lower 0.96306), velocity **200/200** (0.98665) and
tilt **199/200** (0.97790), all above 0.90. The independent audit verifies every
raw record and the frozen candidate pins. All six profiles pass except one
`transitions_yaw_reverse` trial: seed **202611061171**, index 171. It faults at
frame 1852 / 1853 steps, **before** the turn starts at 1900. Peak horizontal
plant speed is **0.26647 m/s**; observed speed at rejection is 0.25740 m/s.
Bus and acquisition remain healthy. Every preselected coverage endpoint is
available, so the marginal uncertainty result remains meaningful despite the
separate later behaviour failure. This does not grant package/control authority.
[Immutable result](testing-baselines/hardware/practical-native-coherent-integral-qualification-2026-11-06.json).

#### Remaining exposed late-strafe event — development only

A separate traced replay reproduces that exact failure. The command is steady
at +0.06 m/s Y, with emitted lateral control about 0.07–0.08 m/s, not a rapid
velocity-feedback reversal. During late swing, planned support is {0,3,4};
legs {1,5} make additional contact. Body roll first grows to about 0.098 rad,
then falls as upward/lateral velocity rebounds. Link speed remains about
4.4 rad/s and sampled torque utilisation about 0.22, below the existing caps.
This is not a held/NCP sample or another uncertainty-coverage failure.

At the contact event, `adjustSwingTauAndVerticalExtension` replaces a still-
active scheduled swing phase with 1.0. The contact-height correction therefore
falls from roughly 24 mm to zero; the emitted target then lies below the stored
contact plane. This is a real commanded discontinuity, but it is **not yet the
sole demonstrated cause** of the rare domain exit.

Two bounded alternatives were tested and removed:

- A first interpretation blamed the committed anchor versus the live height
  anchor. Replay disproved its relevance: `HEXAPOD_SWING_PLAN_COMMIT` is OFF in
  this profile, and that proposed change left the failing trajectory identical.
  The temporary planner API and test were removed. Do not pursue that inactive
  lever for this event.
- Keeping scheduled swing phase on raw contact removes the phase snap but
  still fails the named seed at 1856 steps / 0.26358 m/s. It passes 13/14 pilot
  profiles and ten regression suites, but reduces reverse-travel margins and
  does not close the gate. The broad contact-policy change and temporary tests
  were removed; the existing production contact semantics remain unchanged.

The 199/200 qualification is sealed and remains failed. These exposed-seed
development replays cannot replace its endpoint or denominator. No second
qualification is started in this batch. Evidence is retained under
`native-coherent-integral-qualification-20261106-01` and
`native-continuous-contact-development-20261106-01`.

**Next implementation direction:** distinguish a genuinely airborne-to-contact
transition from a foot that never lifted. For a genuine early touchdown, test a
continuous contact-point/load-transfer handoff rather than either teleporting
to the old nominal endpoint or continuing the old downward search. Preserve
planned support scheduling, liftoff grace and measured contact history; do not
silently introduce extra stance, change friction/stall/inertia, or infer exact
physical foot position from the real robot's commanded-angle placeholders.
Start test-local on this one exposed event, then the 13-case pilot and original
development matrix. Keep current raw safety and every original gate. Do not
refit feed-forward or widen 0.25 m/s in response to this one held-out failure.

Closeout after rejecting both contact alternatives: **10/10 focused suites
pass in 34.54 s**, including contact response/clearance and canonical locomotion;
the production server builds. All **22 frozen source/binary pins** match the
199/200 scored candidate again. There is no unscored contact change hidden in
the final tree and no second qualification. The old math, uncertainty contours,
physical/default authority and all gates remain unchanged.
[Post-study closeout](testing-baselines/hardware/practical-native-lateral-integral-closeout-2026-11-06.json).

#### Genuine-flight touchdown handoff — 2026-11-06 development

Three separately frozen test-local candidates required observed flight before
early contact, preserved the existing liftoff grace and planned support, and
ran the exposed seed first. All failed that first case; no remaining pilot or
new qualification was run.

| Handoff rule | Completed steps | Decision |
| --- | ---: | --- |
| Hold previous commanded world XYZ | 964 | Reject: earlier reverse-entry fault, peak 0.27293 m/s |
| Hold only previous commanded world Z, preserve swing XY | 959 | Reject: earlier reverse-entry fault |
| Cubic-ease previous world Z to simulated contact height over remaining swing | 1719 | Reject: earlier strafe fault |

All three implementations and their unit-only helper were removed. The
`HEXAPOD_NATIVE_TOUCHDOWN_HANDOFF_SCREEN` selector is no longer implemented;
archived summaries claiming it remain excluded by the promotion scorer. Exact
source/binary, rule, trace and result archives remain under
`native-touchdown-handoff-development-20261106-01`,
`native-vertical-handoff-development-20261106-01`, and
`native-contact-height-transfer-development-20261106-01` outside the repository.
These results do not prove that contact timing is irrelevant; they reject
these handoff rules as solutions. The sealed 199/200 qualification stays failed.

**Next bounded batch: rebound energy census.** Restore the scored controller,
then trace existing accepted bus-step energy delta, pre-velocity actuator work,
contact impulses, contact-induced velocity and NCP residuals on the one exposed
seed. This is diagnostics only, not a new candidate or replacement qualification.
The actuator-work statistic uses pre-step velocity rectangle quadrature;
`energy_delta - reported_work` is therefore not a certified conservation
residual. Adaptive reflected inertia changes PD gains, not the physical mass
matrix. If these aggregates cannot separate actuator work, stored energy and
contact/numerical work, the next experiment needs an accepted-substep work
ledger, not another guessed gait/plant gain. No safety limits or uncertainty
contours are changed.

#### Rebound work and reach census — 2026-11-06 development

Two one-case diagnostic captures replay seed `202611061171` with the restored
scored controller. The first traces existing bus-step statistics; the second
opts into serialization of the already-existing accepted-substep journal.
Both reproduce **1853 steps, 0.266465793463116 m/s peak**, and every shared
motion-trace field exactly. Neither is a replacement qualification endpoint.
The frozen 199/200 result remains failed and unchanged.

The journal contains 5,559 complete outer-substep records, including 72 actual
accepted substeps in the final 120 ms (indices 1828–1851). Its q/v chain agrees
to 3.56e-15; summed work and energy agree with the existing float wire aggregates
to 4.51e-10 J. No simulation equation or torque request was changed.

| Final 120 ms quantity | Value / interpretation |
| --- | --- |
| Mechanical energy increase | 0.129004 J |
| Existing pre-velocity actuator work | 0.140576 J |
| Offline midpoint actuator work | 0.143830 J |
| Leg 1 midpoint actuator work | 0.057161 J |
| Leg 5 midpoint actuator work | 0.054879 J |
| Position-component work, all joints | +0.453246 J |
| Damping-component work, all joints | −0.309416 J |
| Positive damping-component work | under 1.9e-7 J |
| Peak penetration in that window | 0.181 mm |

The existing nominal explicit PD, 25 rad/s, damping ratio 1 and torque-speed
envelope reproduce every captured applied torque to **4.45e-16 N·m**. The
position/damping work split uses one shared actual/request scale when saturated;
it is an algebraic attribution, not independent force sensing. The two early
touchdown legs supply about **78%** of net actuator work during the rebound.
Their femur/tibia target errors reach approximately 0.50/0.56 rad while load
gains rise. Damping is dissipative at this event; there is no evidence here to
reopen explicit-versus-implicit damping, raise friction or increase ADMM limits.

The repeated `0.540228` tibia **wire** target is **not a straight-knee
singularity**. Adding its −1 rad wire-zero offset gives −0.459772 rad, exactly
the existing 4 mm Cartesian reach inset (`d=0.160 m`). Offline FK/IK consistency
is below 9e-17 m. Supporting leg 3 is at this boundary for all 52 frames in
indices 1800–1851 and tracks up to 83.64 mm away. This supports a coupled
reach-limited support / touchdown-loading investigation, not a new mapping
defect or permission to shrink the reach inset.

**Conclusion:** the positive energy has an ample motor-work account, so an
unexplained energy-generating solver is not the leading explanation. This is
not a complete conservation proof: contact work and the kinetic/potential
split are not reconstructed. In particular, do not subtract rectangle work
from mechanical energy and call the remainder a physical energy defect.

**Next implementation, in order:**

1. Audit where the support reach projection limits the achieved Cartesian
   stroke while the outer tracker keeps requesting motion. Preserve the 4 mm
   inset and every requested-height/speed limit. Distinguish necessary
   geometric clipping from any unintended reuse of an unachievable reference.
   A useful correction must address the feasible reference, not increase gains
   or force the same unattainable foot target harder.
2. If no implementation defect is found, test one explicit, simulation-only
   contact-consistent **remaining-swing replan**: use an observed touchdown as
   the endpoint and retain continuous position/velocity boundary conditions,
   including handoff into planned stance. This differs from the three rejected
   holds: neither an old virtual world point nor nominal swing XY is sufficient
   evidence of the real contact point. Require simulated joint provenance;
   physical commanded-angle placeholders cannot claim measured contact pose.
   Do not switch planned support, snap phase, insert another stance leg, or use
   truth velocity/energy as estimator observations or controller inputs.
3. Freeze that single rule before one exposed-seed run. Reject immediately if
   it still exits the domain or merely moves the fault earlier. Only a passing
   exposed case proceeds to the existing 13-case pilot and original 24-case
   development matrix. Keep canonical aggressive-governor and reverse/turn
   regressions in supporting checks. No parameter sweep or new 200-study until
   there is a structurally justified candidate passing development.

This batch closes with **10/10 focused server suites** including canonical
locomotion, followed by **4/4 final trace/admission checks** and **4/4 physics
mapping/journal/energy checks**. Server and simulator build. The point/interval
math, frozen estimator binary, v16 and prior qualification-result hashes remain
unchanged. The new simulator binary differs only by the default-off journal
trace; the original simulator binary is archived. Current binaries are not
mislabelled as the old 22-pin qualification artifact.

Artifacts: `native-rebound-energy-census-20261106-01` and
`native-rebound-joint-work-20261106-01` under `/home/volly/pico/hexapod-evidence/`;
each includes a frozen manifest, source/binary archive, raw traces and separate
analysis programs/results. [Machine-readable closeout](testing-baselines/hardware/practical-native-rebound-census-2026-11-06.json).

#### Corrected-demand scheduling — 2026-11-06 prospective development

The first code audit finds that `BodyController` applies native tracking after
the scheduler has consumed the earlier shaped request. Spatial foot demand can
therefore grow without a matching scheduling input. Workspace projection itself
uses the same IK geometry and existing 4 mm inset, and re-expresses projected
stance XY in its retained reference; no separate unreachable-reference reuse
defect has been established. Test this coordination gap before another contact
handoff rule.

Freeze one default-off rule, `HEXAPOD_NATIVE_GAIT_DEMAND_SCREEN=1`: the actual
gait preview and update receive the **previous issued bounded PI output**, not its
unbounded desired command and not a second PI update. The previous output must
retain a matching coherent-simulation source epoch and original query time,
remain within the existing 50 ms history allowance, and have valid current
evidence/expiry. STAND, faults, inhibit, torque cut, recovery, source loss and
physical evidence retain the old scheduling input. The governor, stability
checks and all cadence, duty, clearance and actuator constants are unchanged.
The previous command is not advertised as a newly observed or predicted state.

This is a new development candidate, not an amendment to the sealed 199/200
study. The two preceding promotion profiles reject its selected summaries. Source pins
now explicitly include `control_pipeline.cpp`, which owns this scheduling
boundary. Freeze exact sources/binaries before the exposed seed; stop on its
first failure. Only if it passes run the predeclared 13 supporting pilot cases,
then the original 24-case development matrix. No gain sweep, physical work,
default/authority change or looser gate is included.

**Engineering results:** off reproduces all prior trajectory fields exactly;
on completes the exposed seed with peak speed 0.167666 m/s instead of
0.266466 m/s. Translation collections are 83.08%, 82.20% and 108.82% for the
forward/reverse/strafe segments; overshoot is retained, not truncated at 100%.
All **14/14 exposed-plus-pilot** and **24/24 development** cases pass. The
existing **10/10 focused server suites** pass, including canonical locomotion
and aggressive governor. No alternate touchdown handler or plant change was
needed for this result.

The matched-command-time strafe trace supports **coordination**, not a claim
that the reach boundary disappeared. Median stance duration changes from
0.91485 to 0.71231 s under the existing scheduling laws; median lateral planner
output increases from 0.08194 to 0.09779 m/s rather than simply being cut.
In indices 1400–1851, leg 3's peak tracking error falls from 83.64 to 50.71 mm,
RMS from 45.75 to 24.29 mm, body-height span from 33.74 to 16.46 mm, and peak
roll from 0.09846 to 0.03900 rad. Its boundary occupancy actually increases
(157/272 to 241/247 planned-stance frames). Thus clipping is still enforced
and is not itself demonstrated to be the defect. These are matched command
times, **not matched gait phases**; cadence/stride/clearance are all derived by
their existing laws from the corrected scheduler input. Raw traces and the
separate `mechanism-analysis.json` retain this distinction.

**Prospective qualification:** candidate `coherent_gait_demand_v1`, schema 3,
has a separate 200-total schedule and seeds `202611062000..202611062199`.
Manifest SHA-256:
`31b0b2d8e4cff066a7f790bb3e8de516bd3a0282efc6d8e9699a2e0ff8c965a0`.
The unchanged behaviour/accuracy/marginal-coverage gates and no-rerun rule are
recorded [before execution](testing-baselines/gates/practical-native-coherent-gait-demand-v1.json).
All 24 source/config/binary pins and the prospective contract are archived.
The completed result is **200/200**, with no runtime faults, bus failures or
source losses. The independent Cholesky/arithmetic audit agrees with raw output
and verifies all 600 raw artifacts and current candidate pins.

| Frozen marginal component | Covered | One-sided 95% Wilson lower bound | Gate |
| --- | ---: | ---: | --- |
| Height, nominal 95% region | 199/200 | 0.977903 | Pass ≥0.90 |
| Planar velocity, nominal 95% ellipse | 200/200 | 0.986653 | Pass ≥0.90 |
| Roll/pitch, nominal 99% ellipse | 199/200 | 0.977903 | Pass ≥0.90 |

Worst transition-segment collections are **82.02%, 78.27%, 103.74%** for
forward/reverse/strafe. Peak planar speed is **0.214522 m/s**, below the unchanged
0.25 m/s domain. Worst height RMSE is 6.812 mm, height p95 11.493 mm, velocity
RMSE 2.890 mm/s and tilt p95 0.337 degrees. No covariance, confidence contour,
gate, solver equation or failed predecessor was changed. No failed trial was
retried or replaced. See the [result and evidence record](testing-baselines/hardware/practical-native-coherent-gait-demand-qualification-2026-11-06.json).

**Decision:** keep this explicit default-off candidate. The fixed-lag declared
simulation behaviour/marginal-uncertainty prerequisite is now satisfied.
This does not declare qualified global/joint-package uncertainty, ordinary
server admission, real asynchronous timing, new base-channel accuracy or
physical control.

**Following boundary:** retain the test-local completed-state
scope, then integrate an explicit asynchronous **simulation-only** consumer.
It must match cached base position/heading/joints to the actual completed query,
keep independent current raw safety and the original expiry, and enforce the
qualified maximum 5 ms age. A missed deadline must revoke the estimate, not
renew timestamps or silently select ideal/point state. Start with deterministic
deadline, epoch, queue-pressure and transition tests, then bounded integrated
motion. Variable lag beyond the qualified envelope, physical base channels and
longer soak remain separately unqualified/deferred. Do not remove the interval
consumer fence merely because this fixed-lag harness passes.

Artifacts: `native-gait-demand-development-20261106-01`,
`native-gait-demand-matrix-20261106-01`, and
`native-gait-demand-qualification-20261106-01` in the external evidence folder.

#### Completed-base cache preparation — 2026-11-06

The preparation batch introduced a separate, initially **unwired** helper:
`native_completed_base_cache.hpp`. It stores at most four bounded value
snapshots on one estimator-loop owner, with no cross-thread locks or dynamic
history growth. Lookup requires the exact original query within **5 ms**, plus
matching explicit epoch, clock domain, boot ID and generation. It never returns
the nearest/newest state for a missing endpoint, interpolates over a hole,
forecasts or renews sample identity/expiry. Duplicate payload mutations, time or
sequence reversal, source mismatch, physical/command-echo joints and already
aided estimates invalidate storage until an explicit newer epoch.

The helper always advertises **no simulation-control capability**. It does not
overlay current raw safety or apply the probabilistic posterior; those are
separate adapter obligations. It is not substituted for the existing probe,
linked into its frozen qualification binary, or scored as part of the current
200-trial candidate. This avoids changing the candidate in mid-study.

The new `native_completed_base_cache` CTest passes, including exact original
sample/time preservation, copied-output isolation, bounded eviction, gaps,
duplicate mutation, epoch reuse, source identity, stale/future endpoints,
physical/command-echo exclusion and non-finite data. No hardware operations or
new admission selector are introduced by this preparation.

#### Completed-state server consumer — 2026-11-06 engineering integration

The next software-only batch wires that separate cache into an explicit,
default-off **API-only** `ControlConfig::native_completed_control` experiment.
There is no ordinary launcher/TOML/CLI selector, default change or physical
admission. Its policy is `native_coherent_completed_state_v1`, distinct from
the archived `_probe_v1` candidate. The earlier 200/200 result and its archived
binary/contract remain immutable; this changed runtime is not silently labelled
qualified by that result.

Before opening transport, runtime requires the exact live native source object
bound to the simulator bridge, full range/flow acquisition, the unchanged
declared native model, zero endpoint collection delay and exclusive aids.
It also requires the **same registered acquisition-clock object**, 5 ms
bus/estimator/control/safety periods, and simulator fusion corrections disabled.
Mismatched clocks/periods or a correction-producing configuration are rejected
before hardware init rather than opening transport and failing later.
Replays, point-profile inputs, wrappers without the explicit native identity,
physical/asynchronous hardware bridges and competing active aids are excluded.
The native source still grants no point-profile simulation-control capability;
the existing point consumer still rejects interval observations.

The estimator loop makes one nonblocking consumption attempt. Source metadata
uses a try-lock snapshot; busy metadata withholds the sample rather than waiting.
The cache restores **all** base/joint/XY/heading fields at the exact query,
overlays only the independent current raw IMU, and preserves the conservative
current/base safety envelope. Original query, sample identity and sensor expiry
are retained. Age above **5 ms**, missing endpoints, future/reordered queries,
wrong boot/generation/domain, mutated duplicate bases and invalid outputs never
fall back to an ideal or point estimate. Bus/source continuity failures require
an explicit newer source epoch; a mere deadline miss requires three new queries
before recovery. Cumulative source-loss counts are not confused with the health
of an explicitly restarted epoch.

Work sequence:

1. Complete cache/consumer fault and pre-transport exclusion checks, plus exact
   old/new controller-policy arithmetic equivalence.
2. Exercise the actual asynchronous worker inside RobotRuntime on declared
   stationary inputs, one estimator call per bus endpoint, and inject expiry,
   source loss and queue pressure. Test-driver scheduling is not a runtime wait.
3. Run a bounded simulator-backed transition/turn/WAVE integration screen with
   no harness polling for a result. Preserve gates and report any scheduling
   failure before considering further admission.
4. Only after that, define a prospective scheduling/noise comparison. This
   batch does not run another 200 trials, qualify host scheduling, admit variable
   lag above 5 ms, claim joint-package coverage or authorize hardware.

The integration screen has its own test-only switch,
`test_physics_interval_source --physics-completed-runtime-smoke SIM SCENARIO`
(`transitions`, `turn`, `wave`). It uses the declared model with live native
sensor inputs **without** the combined-noise wrapper, making it an engineering
timing/behaviour check, not a replacement qualification. It calls the real
server observer and consumer once per tick; the test driver alone gives the
worker time between virtual endpoints. All physical authority remains false.

Results: **6/6 focused suites pass in 2.05 s**, including 511 consumer checks and
800-step exact controller-policy arithmetic equivalence. They also exercise the
actual worker in RobotRuntime on stationary declared inputs and the overflow,
deadline, identity, current-safety and original-expiry fences. The production
server target builds. The unchanged point and interval source tests pass.

The **3/3 simulator engineering screens pass** using that server consumer:

| Profile | Motion frames using completed feedback | Behaviour |
| --- | ---: | --- |
| Forward/reverse/strafe/yaw transitions | 2,001/2,001 | Translation 90.6%; segment ratios 0.840 / 0.798 / 1.102; yaw gate passes |
| Turn in place | 2,001/2,001 | 0.175 mm translation; yaw collection 84.5% |
| WAVE | 2,001/2,001 | Translation 91.3% |

All three have zero bus failures, runtime faults and source losses. Every applied
state is at the exact preceding 5 ms endpoint, with unrenewed expiry. Worst
height RMSE is 0.844 mm; worst velocity RMSE is 1.639 mm/s. Consumer/control call
p99 maxima are 0.117/0.115 ms; these do **not** measure asynchronous end-to-end
worker latency or qualify a real host scheduler. No gates were loosened, no new
200-run campaign was started, and the pinned math, replay executable, v16 and
prior prospective contract hashes are unchanged.

Remaining boundary: independently measure/bound acquisition-to-consumer wall
latency rather than interpreting virtual acquisition age as elapsed host time;
then compare identical noisy input histories with the archived fixed-lag probe.
The current no-wrapper simulator check is not an uncertainty requalification.
Only after those bounded integration gates should an ordinary-server opt-in be
considered. Physical work and global/joint-package uncertainty stay deferred.

The [machine-readable integration record](testing-baselines/hardware/practical-native-completed-runtime-integration-2026-11-06.json)
and `native-completed-runtime-integration-20261106-02` external evidence directory
retain results, logs and the changed candidate separately from the qualified
200-trial archive.
The `-01` iteration is also retained. After its successful initial screens,
the clock/cadence/correction fences were tightened and all six focused suites
and all three simulator screens were rerun on the final binary. Motion and
accuracy fields remain identical; there is no inherited score from an earlier
binary or regrading of the frozen qualification.

Artifacts: `native-height-reference-development-20261106-01`,
`native-height-reference-transport-20261106-01`,
`native-height-reference-failure-regression-20261106-01` and
`native-height-aligned-comparison-20261106-01`,
`native-height-reference-aligned-failure-regression-20261106-01`,
`native-height-geometry-profiles-20261106-01`,
`native-height-controller-time-20261106-01`,
`native-coherent-kinematics-development-20261106-01`,
`native-lateral-step-response-20261106-01` and
`native-lateral-feedforward-development-20261106-01` and
`native-two-dof-response-development-20261106-01` under
`/home/volly/pico/hexapod-evidence/`.

Historical pre-tracking closeout: **5/5 focused suites pass in 1.50 s**, covering replay contracts,
native source/control fault guards, interval worker integration and unchanged
point observation/control. The production server builds. The frozen estimator
binary, point/interval math and v16 are byte-identical. No broad suite or soak
was substituted for the failed active turn. Detailed artifacts, including failed
prototype logs, are retained in the
[software batch record](testing-baselines/hardware/practical-native-software-batches-2026-11-05.json).

### Original saved-trace reconstruction assumptions

The bus mean determines the velocity increment, not the first time-moment of
force or the exact path through a contact impulse. The prototype uses constant
world acceleration / interpolated attitude inside each completed interval.
Source-side flow uses independently refined Simpson quadrature on piecewise
linear saved plant knots. Convergence of that quadrature does **not** establish
the exact unresolved native trajectory.

The generator audits `Δv` conservation to catch gravity/frame/assimilation
mistakes, and separately reports the discrepancy between native displacement
and trapezoidal displacement. That position-moment discrepancy is a diagnostic,
**not another measurement supplied to the filter**. It must not be hidden by
truth smoothing or guessed sensor precision. Nonzero-lever samples are not
silently accepted as the exact COM operator.

The continuous acceleration-discrepancy kernel is reused without retuning.
Fresh/persistent sensor errors retain the existing numerical envelope. Neither
that reuse nor positive-semidefinite covariance proves calibrated coverage of
the new interval profile.

## Development evidence (not qualification)

Source capture: one baseline run each of stand, forward, reverse, slow-forward,
strafe, turn and WAVE; 10 s measurement window after the existing warmup. Inputs
are fixed and both candidates see exactly the same data.

| Screen | Result |
| --- | --- |
| Interval algebra/lifecycle | 22,809 checks pass: impulse causality, analytic covariance, 30 correlated two-context directional oracles, replay order, duplicates, bounded history, source/epoch/clock fences and past-state/current-state separation |
| Noiseless native-trace replays | 7/7 development accuracy/availability screens pass; 2,000 useful scored queries per case |
| Worst interval height error | 0.155 mm; worst height RMSE 0.0431 mm |
| Wrong forward-mean diagnostic | Forward peak height error 21.76 mm on the identical input |
| Noisy development | 21/21 accuracy/availability screens pass: seven motions × nominal, twice-variance range and persistent shared errors; seed 41 with case/regime-separated random streams |
| Worst noisy height RMSE / p95 | 5.37 mm / 10.38 mm |
| Worst noisy velocity RMSE | 1.96 mm/s |
| Observed per-query compute p99 | At most 0.383 ms in noiseless cases and 0.369 ms in noisy cases, including submitted-event work; not integrated-worker or target-host admission |
| History/work | Peak 55 retained events; one application for ordered updates |

Noiseless small errors are not sensor performance claims. The source contains
no added noise in that screen; references are ideal plant truth. Noisy runs have
one persistent draw per trial and shared white draws per packet, never per-tick
redraws of persistent error.

Correlated-tick coverage is **diagnostic only**. In the slow/persistent run,
nominal-99% tilt tick containment was 0.8145 despite passing point-accuracy
targets. This is not an independent-trial failure rate, but it prevents claiming
the new tilt uncertainty qualified. Do not widen a region or alter priors in
response to that single exposed path, or reuse V5 tilt qualification for changed
interval dynamics. At that development checkpoint no fresh evaluation had been
launched; the later I5 result below records the separate frozen v1 study.

Primary artifacts: `/var/tmp/practical-interval-development-20261104-01/`.
Original captures and each input/reference/manifest, paired candidate outputs,
errors and score remain separate. `forward-comparison-summary.json`,
`remaining-comparisons.json` and `noisy-comparisons.json` record the complete
screens, not just selected successes. The independent scorer compares against
query-time truth and reports actual estimate age; it cannot cherry-pick older
truth to make a delayed estimate appear current.

## Next batches, in order

### I4 — freeze the source/time boundary

Status: lifecycle/source/clock guards and heading mapping are implemented. The
asynchronous observation policy above is implemented. The narrow analytic
completed-endpoint statistical profile is frozen and scored under I5; broader
native-impulse/variable-lag uncertainty remains unqualified. There is still no
future-state prediction or interval control admission.

- Keep the tagged operator and COM mounting requirement through the proposed
  source. Refuse unknown/lever-approximation/gravity-only inputs and cadence or
  clock changes. Establish an explicit reset/epoch after a discontinuity.
- Decide and document whether the supported source gives completed state at the
  requested epoch or requires a separate future-state prediction. The prototype
  does not yet implement future prediction. Do not relabel an old completed
  state as a fresh current prediction to meet an availability target.
- Exercise delayed delivery, missing intervals, source restart and query-time
  gaps. If the future control policy uses a delayed completed state, retain its
  real estimate time and original evidence expiry in both control and safety.
- Quantify unresolved first-moment/exposure effects. If they matter to coverage,
  use measured substep/preintegrated information or a prospectively justified
  integration-error model, not hidden truth injection or ad hoc covariance
  inflation. Investigate the exposed weak tilt path diagnostically before freeze.

### I5 — independent statistical component evidence

The 2026-11-04 prospective v1 study is now implemented in
`tools/practical_interval_qualification.py`, with the separately frozen
[200-trial contract](testing-baselines/gates/practical-interval-uncertainty-v1.json).
It qualifies only marginal uncertainty of completed synthetic analytic-source
endpoints: fixed 20 ms collection, independent uniform 0–20 ms input delays,
future measurements held back, original acquisition timestamps retained.
The mean/covariance/noise settings are unchanged. The native unresolved impulse
moments and variable-lag runtime delivery are explicitly outside this certificate.

The exposed slow/persistent tilt path was reviewed without rerunning a candidate:
its 2,000 correlated ticks reproduce 0.8145 nominal-99% containment; raw mean
roll/pitch errors are approximately -2.945/-1.007 persistent-prior standard
deviations. Maximum tilt error is 0.434 degrees. This is consistent with one
large persistent draw, but does not distinguish rare draws from general
miscalibration. No noise or contour is changed in response. Fresh independent
trajectories, not repeated ticks or regrading that example, decide the component
result. The separate source position-moment limitation remains explicit.

The frozen design shares **200 total** trajectories between all three outputs:
67 nominal, 67 twice-variance range and 66 persistent/shared-error. Twenty motion
cases and preselected post-startup time strata are balanced before execution.
Coverage uses the existing one-sided 95% Wilson lower threshold 0.90, height and
velocity nominal-95% regions, and tilt nominal-99% regions. Existing accuracy,
availability, useful-region, integrity/history and every 10 s displacement-window
gate remain. There is no simultaneous joint-package/whole-path coverage claim.
Raw candidate input, references, output, process status, source diagnostics and
hashes remain separate. Frozen source/binary checks prohibit retuning mid-run;
failures are retained, never retried. Preparation uses only focused contract and
existing replay checks, not a second broad regression campaign.

- Freeze interval operator, covariance/noise assumptions, temporal prediction
  policy, useful caps and scoring independently of the exposed development data.
- Use independent forward generation, persistent/shared errors, heavier range
  noise and fresh seeds. Preserve the original height/velocity/tilt accuracy and
  coverage targets and the explicit nominal-99% tilt semantics.
- At most **200 total qualification trajectories**, not per output or regime.
  No launch is authorized implicitly by running the unit or development tests.
  Failed/incomplete runs remain failures; no noise/threshold adjustment followed
  by rescoring the same data as new qualification.
- New interval posterior dynamics cannot inherit the old point-profile V3/V5
  certificates merely because some numerical helper functions are shared.

#### V1 result — one 200-trajectory run completed

**Velocity and tilt uncertainty components pass. Height uncertainty does not
pass the frozen confidence gate.** All 200 runs completed without execution
failures. Accuracy, availability, integrity, bounded history, and all 10 s
displacement-window checks pass on every trajectory. There were no candidate
retries, model changes or extra qualification trajectories.

| Regime | Independent trajectories | Height covered | Velocity covered | Tilt covered |
| --- | ---: | ---: | ---: | ---: |
| Nominal | 67 | 67 | 67 | 67 |
| Twice-variance range | 67 | 64 | 67 | 67 |
| Persistent/shared errors | 66 | 66 | 66 | 66 |

The tightest velocity/tilt one-sided lower bound is **0.9606**, above 0.90.
Height in heavier range noise has 64/67 coverage (95.52% observed), but its
lower bound is **0.8931**, below 0.90. That is an evidence/confidence shortfall,
not proof that height is grossly inaccurate. The three selected misses are
11.40, 12.21 and -15.04 mm (2.10, 2.27 and -2.81 reported standard deviations)
on stationary, tilt/turn and high-height strafe cases. Do not pool regimes,
widen the 95% region, change the threshold or rerun seeds to turn this into a pass.

Worst per-trajectory accuracy is height RMSE/p95 **5.72/11.31 mm**, velocity
RMSE/p95 **6.26/11.63 mm/s**, and tilt p95 **0.300 degrees**. The declared
20 ms collection plus measured mathematical processing is at most 21.942 ms;
this is not a physical-worker or end-to-end latency admission.

The frozen scorer reopens saved raw outputs and reproduces the result without
executing a candidate. A separate arithmetic implementation independently
checks all 200 raw trials, 1,200 artifact hashes, coverage counts/Wilson bounds,
accuracy, displacement, timing and source separation. It agrees exactly.
The preparation suite caught two packaging/test assumptions before freezing;
those logs are retained and are not failed qualification runs.

The [machine result](testing-baselines/hardware/practical-interval-uncertainty-v1-200-result-2026-11-04.json)
pins the frozen manifest, binary and 171 MiB evidence archive containing source,
inputs, references, outputs and independent audits. This is **new interval
component evidence**, not a regrading of old failed point/full-profile runs.

Practical next direction: keep the passing velocity/tilt components and isolate
the remaining height confidence question. Do not restart the entire fusion
campaign or automatically spend another 200 trials. A future height-only
evidence/model-review batch needs its own prospective decision; the current
height result remains not qualified. Future active simulation integration may
only use appropriately matched passed outputs, model and completed-endpoint
delivery policy, with base/raw safety retained. Native contact-impulse
reconstruction, the variable-lag runtime observer, current-time prediction,
physical validation, long soak and joint/control admission are **not** qualified
by this study. No runtime default or authority flag is promoted.

#### Height follow-up — diagnosis complete; preserve the estimator

2026-11-04: audited the saved measurements and all 480,200 output endpoints,
including the one preselected coverage endpoint on each of the 200 independent
trajectories. Verified the frozen source/binary ledger and 1,200 raw-artifact
checksums. No new qualification trajectory was generated; no frozen artifact,
estimator equation, covariance, interval, seed or gate was changed. The new
read-only tool is `tools/audit_practical_interval_height.py`; its
[machine record](testing-baselines/hardware/practical-interval-height-diagnosis-2026-11-04.json)
contains provenance and the three misses.

| Regime | Selected mean error / reported sigma | Selected error sample SD / reported sigma | Measured range-noise sample SD |
| --- | ---: | ---: | ---: |
| Nominal | +0.036 | 0.551 | 4.97 mm |
| Twice-variance range | +0.013 | 0.904 | 7.11 mm |
| Persistent/shared errors | +0.083 | 0.667 | 5.00 mm |

Each standardized error uses that endpoint's own reported sigma. Independent
flat-plane geometry, including the sonar lever and true roll/pitch, reconstructs
the raw range residual; the listed noise SD is the mean of within-trajectory
sample SDs, not a new inferred sensor setting. The heavier-noise source really
does deliver approximately the declared 7.07 mm noise. Its selected errors are
centred close to zero and do not show aggregate underdispersion. That is evidence
against tuning the covariance to these misses, **not proof of calibration in
every case or a substitute admission test**. Mean full-path containment in that
regime is 98.08%; those correlated ticks are descriptive only, never additional
independent coverage trials.

The binding issue is the small independent sample per regime. With 67 trials,
the unchanged Wilson rule requires **65 successes**: three misses fail, even
though 64/67 is above the nominal 95% coverage rate. Under the illustrative
homogeneous independent-binomial model with true coverage exactly 95%, this
screen passes only **34.27%** of the time. This is an operating characteristic
of the acceptance rule, not an estimate of the candidate's true coverage or the
exact power of the heterogeneous motion campaign. At 200 independent trials in
one regime, the same rule requires **187/200** and has **87.01%** power under
that benchmark. Splitting 200 between three regimes created a demanding
confidence screen; that is not a demonstrated height-dynamics bug.

Decision: **keep the frozen estimator and its passed velocity/tilt components**.
Height remains accuracy-passing but uncertainty-not-qualified under v1. Do not
widen its region, smooth using future samples, change its timestamp, pool noise
regimes, recycle the three failed seeds, or replace the failed result with this
diagnostic. The old point-filter and interval-filter math remain untouched.

The following bounded batch was subsequently authorized by the user's
"do what you think is best" and continuation requests on 2026-11-04. The
prospective [height-only contract](testing-baselines/gates/practical-interval-height-confirmation-v1.json)
and `tools/practical_interval_height_confirmation.py` implement this design:

1. Freeze a separate **height-only, heavier-range-noise confirmation** contract
   and manifest before generating measurements. Use the identical candidate
   binary/model, completed-endpoint policy and original height gates. Verify
   the original nominal and persistent/shared component provenance separately;
   do not claim a new simultaneous joint-package certificate.
2. Allocate at most **200 fresh independent trajectories total** to this one
   outstanding noise regime, balanced across the same 20 motion cases and
   preselected time strata. This is one prospectively fixed confirmation, not
   successive batches until enough successes accumulate. Preserve the original
   failed study and keep the new conclusion separately scoped. Do not pool old
   observations into a post-hoc larger test or claim family-wise confidence
   across repeated studies from a single marginal Wilson interval.
3. Add a strict height-only runner/scorer with source/binary/manifest checks,
   one attempt per trial, missing outputs counted as failures, and no runtime
   authority. Retain timing, integrity, useful-width and displacement guards;
   leave passed velocity/tilt evidence unchanged. Unit checks must not launch
   the study. The later authorization is for **one** additional 200-trajectory
   confirmation, not an open-ended testing allowance.
4. Execute once and independently check the saved arithmetic. Preserve either
   outcome. If it fails, do not launch another confirmation automatically:
   distinguish systematic residual structure from another confidence miss and
   keep height observation-only while making a new explicit decision.
5. Only a separately passed, source-matched component can proceed to I6/I7.
   Native contact-time reconstruction, variable-lag/current-time prediction,
   active feedback and physical qualification remain separate blockers.

Focused verification: the new arithmetic/geometry checks and existing interval
qualification-contract checks pass (two CTests, 1.74 s). The latter includes one
engineering replay, not a qualification run. No full regression or new campaign
was run for a diagnosis that changes no estimator/runtime code.

Confirmation preparation: the existing qualification-contract check, new
height-only allocation/manifest/one-shot/acceptance-boundary checks, and height
audit check pass (three CTests, 1.94 s). No estimator rebuild is needed: the runner
requires binary SHA-256
`39b6beb84fea532a03c11a9814f52fbda556875c682e616a8d922580fc0744bc`.
The fresh sampling namespace excludes the old seeds; ten replicates per motion
case and ten independent queries per time stratum are fixed before execution.
The height-only result is kept separate from the original failed study and does
not assert family-wise confidence across the two studies or multiple regimes.

#### Height-only confirmation result — passed, no estimator change

The authorized one-shot confirmation completed **200/200** fresh trajectories
with no execution failures, replacements or retries. The prospectively fixed
20 motion cases and 20 coverage-time strata each have ten independent trials.
There are zero seed overlaps with the original study. All trials use the
twice-variance range-noise source and exactly the original candidate binary,
measurement operator, model and completed-endpoint delivery policy.

| Check | Result | Unchanged requirement |
| --- | ---: | ---: |
| Height selected-endpoint coverage | **196/200 (98%)** | At least 187/200 |
| One-sided 95% Wilson lower bound | **0.9562** | At least 0.90 |
| Worst per-trajectory height RMSE | **6.76 mm** | At most 10 mm |
| Worst per-trajectory height p95 | **12.22 mm** | At most 20 mm |
| Accuracy, availability, integrity, timing, history and every 10 s displacement window | **200/200 pass** | All trials |
| Execution failures / trial retries | **0 / 0** | Zero retries; failures cannot be replaced |
| Declared 20 ms collection plus mathematical processing | **At most 23.022 ms** | At most 50 ms |

The four selected coverage misses remain in the result; no seed was removed or
rerun. A 95% region does not promise to contain every realization. The frozen
scorer reproduces the result by reopening saved files, with no candidate
executions. A separate implementation independently verifies the 200 raw
trajectories, 1,200 artifact checksums, selected coverage/count/confidence bound,
accuracy, original displacement windows, useful bounds, timing and authority
flags. It agrees. The original result checksum is unchanged.

The [machine record](testing-baselines/hardware/practical-interval-height-confirmation-v1-200-result-2026-11-04.json)
pins the frozen manifest, tree/source ledger, scope, unchanged binary, independent
audit and compressed evidence archive. Canonical manifest content hash:
`df35dcfeb67196fc6d234619835f345aa21dc96ed459b04faa4fd82ed4ebe773`.
No estimator equation, covariance, gate, runtime selection or authority changed.
This is not a retroactive pass for the original 64/67 height result, a new
velocity/tilt qualification, or a claim of family-wise confidence across studies.

Decision: **accept this narrowly scoped synthetic heavy-range-noise height
marginal component**. Preserve the earlier nominal/persistent height and
velocity/tilt evidence under their original scopes; do not invent a single joint
certificate from them. Stop qualification sampling for this residual. Global
`software_qualified`, `uncertainty_qualified`, hardware/control authority and
joint-package flags remain false. The next software work is source/time-policy
matching at I6, not further confidence runs or covariance inflation: native
contact-impulse reconstruction and the normal variable-lag observer are outside
this fixed completed-endpoint evidence, and active integration still needs its
own admission/verification. Physical validation and long soak remain deferred.

### I6 — asynchronous, explicit simulation integration

- Fixed 20 ms collected-endpoint observation scheduling and source/time metadata
  are now implemented separately from the original variable-lag mode; see above.
  Engineering equivalence on one archived changing-motion path does not confer
  native/physical calibration or active-control admission.
- Observation plumbing is implemented separately from admission. Only after
  component/profile evidence is adequate may interval control be registered.
  The explicitly named worker/source connects to existing observation infrastructure.
  Retain bounded queues/history, cancellation, original evidence times,
  post-compute deadline checks and source-epoch fences.
- Keep the point path operational/default-off consumer semantics unchanged.
  Do not auto-switch after a point/rigid/interval failure. Do not run the new
  interval data through the old point-profile eligibility flag.
- Add distinct profile/policy telemetry and explicit synthetic simulator-only
  control selection **later**. Preserve independent raw/base tilt/rate/collapse, contacts,
  power and physical transport exclusion.
- Run active paired stand, forward/reverse/slow/strafe/turn/WAVE screens with
  unchanged physical gates. Estimator replay accuracy alone does not close the
  separate <70% locomotion-collection issue or qualify an active feedback loop.

### I7 — scoped software admission

Verify matching source/binary/profile provenance, complete relevant server,
navigation, locomotion and viewer regressions, and evidence-bound revocation.
Keep the user-deferred longer load/soak explicitly unmet. Physical source timing,
calibration and supervised robot validation remain separately deferred. No
`software_qualified`, `uncertainty_qualified`, hardware/control authority or
joint-package flag is promoted by this development report.

## Reproduce development (repository root, no hardware)

```bash
source scripts/lib/pinocchio_env.sh
export HEXAPOD_PHYSICS_SIM_EXE="$PWD/hexapod-physics-sim/build/hexapod-physics-sim"
unset HEXAPOD_WALK_TEST_SOLVER_MODE
cd hexapod-server
cmake --preset tests
cmake --build --preset tests --target test_practical_interval_imu replay_practical_interval_imu test_native_set_control_physics -j4
ctest --preset tests -R '^practical_interval_(imu|study)$' --output-on-failure
interval_study_dir=$(mktemp -d /var/tmp/hexapod-interval.XXXXXX)
build-tests/test_native_set_control_physics --variant baseline --case forward --duration 10 \
  --trace-prefix "$interval_study_dir/physics"
python3 tools/study_practical_interval_imu.py generate \
  --trace "$interval_study_dir/physics-forward-baseline.jsonl" --gravity-mps2 9.81 \
  --output-dir "$interval_study_dir/bundle"
python3 tools/study_practical_interval_imu.py compare --bundle "$interval_study_dir/bundle" \
  --candidate build-tests/replay_practical_interval_imu --output-dir "$interval_study_dir/comparison"
```

For a noisy **development** bundle, additionally pass `--noise-regime nominal`,
`twice_variance_range` or `persistent_shared_errors` and an explicit `--seed`
to `generate`, with a new unused output directory. Nothing overwrites an old
bundle, consumes a controller device, opens a physical bridge or starts a frozen
qualification campaign.

## Verification and retained package

### Integration closeout — delayed packets and source liveness

Three remaining engineering gaps are fixed without changing estimator equations,
noise, confidence regions, gates or control eligibility:

- Late range/flow updates can republish a corrected completed endpoint immediately,
  rather than waiting for the next IMU. The estimate/query/evidence timestamps
  and original expiry are unchanged. The new optional `input_revision` wire field
  is carried through the worker, observer and viewer; older interval packets
  remain viewable with revision zero meaning unknown.
- Silent sources, missing initial IMU and unresolved interval holes require a new
  source epoch after the existing 50 ms allowance. Packet arrival alone does not
  prove a contiguous usable IMU history. A late packet cannot silently re-arm a
  fenced session or reuse old warmup.
- Unknown message types are rejected instead of being treated as sensor events.

Verification is intentionally targeted for this closeout: the interval unit,
interval integration, normal-server interval launch, existing point observer and
point control suites. **All five pass in 5.98 s.** The server and viewer are
rebuilt; no repeated broad regression, statistical campaign, soak
or physical work is part of this batch. The earlier archive and source hashes
below remain a historical checkpoint, not a claim that these later edits match
those frozen hashes. Uncertainty and active interval-feedback admission remain
separate outstanding evidence work; observation plumbing is not a substitute.

The known observation-delivery gaps are closed. Do not keep adding estimator
features or rerunning long campaigns to complete this engineering batch. The
remaining admission work is the already-listed uncertainty/component decision
and a separately scoped active-feedback check, not a claim that the current
observation path may drive the robot.

### Earlier asynchronous integration verification checkpoint

The interval integration suite performs **4,818 checks**, including exact
worker-versus-direct-filter mean/covariance equality, early range delivery,
bounded input/result queues, in-flight cancellation, source/domain/operator
changes, failed/reused reset epochs, completion/consumption expiry, wire/viewer
validation, and a paired runtime reaching WALK with identical active estimates,
servo targets, modes and safety faults. The expanded point consumer suite has
132 checks and rejects interval settings and snapshots. Neither screen is a
physical-feedback or uncertainty admission.

The final focused seven-suite run passes after the last lifecycle guards.
The coherent final-source **73/73 selected server suites pass (89.66 s)**,
including the unchanged walk-distance, walk-entry, foot-clearance, locomotion,
navigation and safety paths. These are not active interval-feedback tests.
Production server build and **8/8 production launch checks** pass (four point,
four interval). In the production four-second interval replay under two CPU
load processes, 115 packets included 81 useful completed-state observations,
maximum estimate age 37.453 ms and zero reported deadline misses. The matching
point screen remains useful (104 observations; maximum age 4.227 ms). These are
short engineering observations, **not p99 admission or the deferred soak**.
The built viewer passes all 21 suites and accepts the explicit interval profile.

An early broad run was 72/73 because the test had gained required false-admission
fields while its server binary still predated them (`tilt_qualified` missing).
That build-coherence failure is retained, not hidden or called a model failure.
The coherent rebuild passed 73/73. Final verification/evidence paths are recorded
in the separate observation-integration machine record below; no failed
qualification or old evidence was regraded.

[Observation integration evidence](testing-baselines/hardware/practical-interval-observation-integration-2026-11-04.json)
records the final source/binary/log hashes and a retained source-subset, binary
and verification archive. This is an integration snapshot, not a full transitive
whole-tree build freeze or statistical qualification package.

Remaining: unresolved integration-moment/tilt-coverage review and prospective
interval component evidence, followed by an explicitly scoped active simulation
consumer and unchanged locomotion/safety gates. Interval control remains rejected.
The user-deferred physical work and longer integrated soak are still unmet.

### Earlier development checkpoint

71 selected server suites pass (86.12 s), 21 viewer suites pass, the production
server builds and all four production replay smoke tests pass. Later pure
test-local session/frame additions are covered by the two focused suites,
22,809 C++ assertions and nine Python study tests. This is not full-repository
or active interval-controller qualification. Existing physics regressions still
exercise their established paths, not a silently substituted estimator.

All 28 paired comparisons were independently rescored from raw saved outputs;
no candidate was rerun for that audit. The tagged short source capture records
the exact COM operator/duration and disabled physics corrections. The unchanged
legacy native-knot reader accepts its additive schema-v1 extension.

The [machine record](testing-baselines/hardware/practical-interval-imu-development-2026-11-04.json)
pins raw/input/reference audits, implementation and verification archives under
`/home/volly/pico/hexapod-evidence/`. It records all weak/failed supplementary
diagnostics alongside successes. The old qualified point binary remains
byte-identical; frozen v16, source adapter/scorer evidence and production
defaults are unchanged. No hardware activity or global qualification promotion
occurred.
