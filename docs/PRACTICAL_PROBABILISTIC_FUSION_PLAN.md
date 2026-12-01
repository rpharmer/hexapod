# Practical probabilistic fusion: delivery and qualification plan

Date: 2026-11-03.
Status: B0–B3 development and default-off observation integration implemented;
59 broader regressions pass. Frozen v2 evaluation completed: height/velocity
coverage pass, persistent-error tilt confidence fails. Full admission remains false.
Scope: software first. Physical work remains deferred and requires separate
authorization. This document changes no production default, runtime selection
or control authority.

## 1. Decision and achievable objective

Deliver useful local planar velocity, ground-relative chassis height and
short-term relative motion estimates within a declared walking envelope.
Use a probabilistic estimator with honest, model-dependent uncertainty,
independent input/health checks and separate conservative diagnostics.

This is an explicit product-contract change, not a pass of the native bounded
observer's contract. A statistical estimate need not contain every mathematically
admissible history. It must disclose its assumptions, demonstrate accuracy and
uncertainty coverage on independent trials, and become degraded or unavailable
when its evidence or operating assumptions are inadequate.

We are **not** seeking narrow instantaneous velocity bounds under every motion
allowed by the research model. A Gaussian covariance is neither a hard safety
bound nor a guarantee that all sensor faults will be detected.

Keep the server / asynchronous workers / Pi bridge / Servo2040 architecture.
Reuse correct existing components instead of requiring a new estimator stack,
middleware migration or whole-body dynamics solver. Prefer C/C++ implementation.

### Document precedence and preserved evidence

This plan governs the next practical implementation batches. It complements:

- [Practical delivery campaign](PRACTICAL_FUSION_DELIVERY_PLAN.md): historical
  implementation/evidence and useful engineering targets.
- [Native information campaign](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md),
  especially §§41–45: timing/input limitations and the ambiguity construction.
- [Native qualification protocol](PRACTICAL_NATIVE_CONTINUOUS_QUALIFICATION.md):
  still applies to its bounded observer, not this statistical candidate.
- [Promotion status](STATE_ESTIMATION_FUSION_PROMOTION_STATUS.md): current
  delivery/admission summary.
- [Native control integration](NATIVE_FUSION_CONTROL_INTEGRATION.md): preserves
  bounded-only authority semantics; covariance cannot masquerade as a hard set.

Old tests, bounds, priors, source archives and failed scores retain their
meanings. Historical P1–P6 scores do not transfer to this candidate. Research F
stays sealed; v16 is not recaptured. Physical P7 remains deferred. Existing
qualification flags remain false unless their own contracts actually pass.

## 2. Why this direction

The exact point-only example permits identical observations with current
velocities about 0.1305 m/s apart, including from the same known initial rest.
That defeats a universal 0.12 m/s full-width guarantee under that particular
sensor-motion model. It does not establish that the physical hexapod can execute
the motions or that actual sensor filtering has that instantaneous response.

A statistical motion model can assign those motions low probability without
declaring them impossible. A narrow statistical region and a broad conservative
enclosure can both be correct. Neither computation nor smoothing can recover
information absent from the measurements.

PX4 provides an architectural precedent: error-state estimation, delayed sensor
fusion, propagation toward the present and innovation/numerical health checks.
[PX4 EKF documentation](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf).
Its flow integration also requires explicit range, orientation and mounting
geometry. [PX4 optical-flow documentation](https://docs.px4.io/main/en/sensor/optical_flow).
These support the direction, not a claim that PX4 is a drop-in implementation
or that its tuning qualifies this robot. Sources checked 2026-11-03.

## 3. Two tracks with different claims

| Track | Purpose | Not a claim of |
| --- | --- | --- |
| Practical estimator | Point estimate, covariance, estimate time, evidence age, health and declared model/envelope | Universal containment or guaranteed fault detection |
| Conservative monitor | Input integrity, timing/domain checks, conditional enclosures and ambiguity diagnostics where supported | A broad enclosure proving the point estimate wrong or useless |

Non-finite state, invalid covariance, stale input, wrong epoch, invalid geometry
or unsupported timing invalidate the affected practical output. A **broad but
consistent** conservative interval alone does not veto statistical qualification;
otherwise the same impossible prerequisite would be reintroduced indirectly.

A supported narrow set genuinely conflicting with the statistical result is an
inconsistency requiring investigation/degradation, not permission to clip the
estimate into that set. Missing conservative evidence is reported as missing,
not a fabricated pass. Diagnostics cannot grant authority or certify covariance.

Old bounded-only admission paths remain unchanged. A practical control consumer
needs its own explicit policy; it cannot satisfy native flags using statistical
qualifications. This plan prepares software, not permission to drive hardware.

## 4. Initial scope and evidence limitations

Required first outputs:

1. Planar chassis-reference velocity in a defined local navigation frame,
   body-frame conversion and the corresponding uncertainty/cross-covariance.
2. Chassis clearance above the declared local ground, not raw slant range.
3. Roll/pitch and angular rate with provenance and uncertainty scope.
4. Short-horizon relative displacement with explicit drift/reset semantics.

Absolute position, globally correct yaw, independent terrain mapping and
per-joint force estimation are not initial promises. Local yaw may start
arbitrary. Magnetometer heading is a later optional aid requiring magnetic
consistency evidence. Barometer data may later help slow vertical drift; do not
assume it resolves millimetre-scale clearance.

Start on locally stationary, approximately flat ground with usable texture/light
and valid range. Prospective development values: planar speed up to 0.20 m/s,
yaw rate up to 1.0 rad/s, tilt up to 15 degrees, chassis height 0.10–0.20 m.
These are **planning values**, not measured capabilities or sensor admissions.
B0 must reconcile them with existing fixtures, sensor minimum distances,
mounting and controller operation, then freeze a versioned envelope before
qualification scoring. Anything unsupported remains explicitly outside scope.

Acquisition/filter semantics, calibration, actual rates and delay are evidence
requirements. Software can test declared profiles while the physical profile
remains unknown/unqualified. A 200 Hz output does not prove instantaneous IMU
sampling; 50 Hz flow does not prove a 20 ms exposure. Device time is not host
acquisition time. Known anti-alias filtering may help; assumed filtering and
post-receipt smoothing do not constitute missing physical evidence.

Foot switches indicate contact, not no slip. Commanded servo angles are not
measured angles. Rail voltage/current indicate power health, not per-joint
torque. None silently supplies a zero-velocity observation or hard mechanical
constraint. Simulator truth supports development and mismatch tests, not
hardware calibration or an independent runtime measurement.

## 5. Estimator and temporal architecture

### 5.1 Reuse and candidate choice

Inventory `state_fusion.cpp`, `flow_velocity_aid.cpp`, `sonar_height_aid.cpp`,
the versioned `observation/practical_v1` library, observation workers, replay
tools and sensor decoders before changing code. Keep the existing practical
height/flow baseline as a comparator. Reuse validated geometry, chronology and
ownership without importing test-fixture fitting or modifying archived proofs.

First coupled candidate: a small error-state EKF **where the input contract
supports it**. Nominal state includes orientation, local velocity, relative
position and justified gyro/accelerometer biases. Height uses explicit offsets
and local-ground geometry. Add nuisance states only where identifiable or
supported by an explicit prior. One range cannot independently determine ground
elevation, range bias and absolute height without a gauge/additional information.

If the available IMU path cannot support inertial propagation, use a reduced
velocity/height filter with a declared attitude input and calibrated process
noise. That is an explicit alternative profile, not invented high-rate raw data.
B0 chooses the minimum justified implementation; do not build two full stacks
by default. Keep the simpler candidate if it meets the product tests.

### 5.2 Evidence dependence and numerical integrity

- Prefer native integrated angular flow updates with exposure rotation and
  lever-arm compensation. Do not also fuse a velocity derived from those same
  flow records as an independent observation.
- Do not independently fuse onboard attitude and the raw IMU that produced it.
  Select a declared path initially or explicitly model the dependence.
- Preserve shared attitude, gyro, height and mounting uncertainty in flow.
  Persistent calibration uncertainty is not independent white noise. Use joint
  nuisance states or a documented consider-covariance approximation.
- Account for colored/filter-induced noise, timing error and intersample motion.
  Filter phase and initial state matter; guessed weights are not calibration.
- Use stable covariance updates, symmetry/PSD checks and unit-consistent frames.
  Numerical recovery must be bounded, logged and tested; no silent covariance
  shrinkage or reset using hidden truth.

### 5.3 Delayed fusion and current prediction

Preserve acquisition/exposure interval, receipt time, clock epoch, stream ID
and model/profile version. The standard flow message carries integration
duration; the integrated observation is not endpoint velocity.
[MAVLink OPTICAL_FLOW_RAD](https://mavlink.io/en/messages/common.html#OPTICAL_FLOW_RAD).
Parsing those fields does not qualify their physical timing or error.

Fuse at the historical time/exposure in a bounded buffer, then propagate both
state and uncertainty to the output estimate time. Publish delayed observation
and current prediction distinctly. Prediction does not renew measurement age.
Replay/deduplicate evidence exactly once, including delayed and repeated packets.

Prospective implementation budgets: 200 ms lag, at most 64 IMU knots, 32 flow
observations, 8 range observations and 256 buffered events in total; at most
256 event applications per update. B0/B2 must freeze exact capacities, memory
and overflow behavior for the selected rate. Overflow or excess delay becomes
an explicit status, not an unbounded catch-up loop or silently skipped gap.
Preserve the existing 50 ms completion/freshness contract.

### 5.4 Initialization and output health

Zero commands/closed switches do not prove initial rest. Use an explicitly broad
statistical prior where needed, or a corroborated stationary detector with
false-stationary tests. Forward/backward startup may remain unavailable until
observations distinguish it; an arbitrary initial sign is not confidence.

Output-specific states: initializing, valid, degraded and unavailable. Publish
estimate time, source age, uncertainty scope, profile and innovation/rejection
reasons. Innovation consistency is not proof of correctness. Persistent
undetectable flow bias and common range bias remain documented risks. Any
uncertainty adaptation must be causal, bounded and frozen before evaluation,
never adjusted using hidden reference truth.

## 6. New prospective contract: practical-probabilistic-v1

This identifier is not an alias for practical-local-v1, block-v1, the native
observer or their flags. Carry forward useful engineering goals; freeze their
executable definitions in B0/B1 before scoring.

| Quantity | Proposed acceptance rule |
| --- | --- |
| Chassis height | RMSE <= 10 mm; absolute-error p95 <= 20 mm |
| Planar velocity | Vector RMSE <= 0.03 m/s; error-norm p95 <= 0.06 m/s |
| Estimated roll/pitch | Tilt-error p95 <= 2 degrees |
| Relative displacement | Each 10 s segment error <= 0.05 m + 10% of true path length |
| Nominal availability | >= 95% per required output and scenario after frozen startup allowance |
| Startup | Proposed allowance 2 s; retain/report all startup queries; moving-start cases mandatory |
| Approximate 95% region | Independent per-output/regime coverage, one-sided 95% Wilson lower bound >= 0.90 |
| Completion/freshness | Worker completion p99 <= 50 ms; withhold every late result from fresh/valid use |
| Integrity | Zero non-finite, wrong-epoch, falsely fresh or falsely qualified publications |

These are statistical usefulness rules, **not** a deterministic velocity-width
rule. The old 0.12 m/s full-width test remains for the old bounded observer;
it is not a prerequisite here. No gait, power, contact, locomotion body-height,
tilt or navigation safety gate is loosened.

### Scoring without misleading confidence

Freeze candidate/scorer hashes, settings, scenarios, independent seed manifests,
host and denominators. Identify the dirty tree by actual source hashes, not
HEAD alone. Development and qualification stay separate. Never reuse sealed F
or rename a previous failure as a pass under the new contract.

Use independent trajectories as experimental units. For coverage, preselect one
query time per trajectory independently of status/errors, with balanced time
strata. Following the user's 2026-11-03 budget decision, future qualification
is capped at **200 independent trajectories total across all regimes**, not
200 per regime. Freeze a balanced regime/motion/time allocation before running;
use fresh seeds, excluding the interrupted launch's exposed data. This replaces
the former 400-per-regime requirement. Report the smaller per-regime denominators
and resulting confidence limitations explicitly; retain the existing Wilson
threshold and physical/accuracy gates. If evidence is insufficient, report that
outcome rather than silently increasing the trial budget or relaxing a gate.
The launch tool now implements a v2-200 design, allocated 67/67/66, with three or
four replicates per regime/motion case and ten independent trajectories per
time stratum globally. Historical v1 launches are rejected, not regraded. Do not
start a qualification run merely because its harness tests pass. Report
trajectory-level resampled uncertainty for time-aggregated diagnostics. Correlated
ticks are not independent binomial trials. Report empirical coverage as well as
the Wilson gate; passing the 0.90 lower bound does not prove exactly 95%
calibration or simultaneous all-time coverage.

Unavailable outputs at the preselected query count as unsuccessful, not covered.
Also report conditional coverage among available outputs and availability.
Distinguish scalar height, joint 2-D velocity and attitude regions; marginal
95% intervals are not automatically a joint 95% region. NIS/NEES and residual
autocorrelation are diagnostics with selection/nonlinearity caveats, not sole
qualification criteria.

Score all nominal scheduled queries using a causal offline estimator stream,
including internal finite estimates that a publication gate withholds. Report
valid/degraded/unavailable subsets separately. Missing estimates fail availability
and cannot improve an accuracy denominator silently. Report startup/recovery,
per-scenario failures and worst trials; pooling cannot hide a failed direction,
speed or turn regime. Truth reaches only the scorer, not candidate/tuning logic.

Coverage must accompany accuracy, availability and finite useful uncertainty
limits. B0 freezes uncertainty limits from required product performance before
candidate scoring. Unbounded covariance cannot pass by covering everything.

Include the prior noise mismatch explicitly: twice the assumed range variance
(about 7.07 mm standard deviation when nominal is 5 mm). Before scoring, declare
it either a required supported regime or a degradation test; never omit it after
a miss. Include persistent calibration error, bias drift, timing/filter mismatch
and correlated height/attitude/flow error. Matched-noise success alone is not
robustness. Do not inflate intervals retrospectively to rescue a scored run.

## 7. Implementation batches

B0–B6 are software-only. Continue through dependencies without routine
batch-by-batch approval; stop for physical activity, new control authority or
material scope expansion. Writing the plan does not execute/pass a batch.

| Batch | Deliverable | Dependency | Exit / decision |
| --- | --- | --- | --- |
| B0 — Contract/reuse inventory | Machine-readable product/envelope manifest, evidence/state map, source hashes and comparator choice | This plan | Score, startup, uncertainty, timing, capacity and fault definitions frozen; unknown physical fields visible |
| B1 — Replay/baselines | Independent generator/scorer, chronological harness, existing practical/native comparisons | B0 | Baseline scored; input/epoch/order tests pass; no truth leakage |
| B2 — Coupled candidate | Test-local C++ filter, geometry/covariance tests, delayed fusion/current prediction | B0–B1 | Linear limits/Jacobians/PSD, deduplication, bounded work/memory and output semantics pass |
| B3 — Mismatch/health | Frozen noise/motion model, initialization and recovery policy, negative controls | B2 | Development accuracy/coverage/availability pass; faults degrade as declared; undetectable cases documented |
| B4 — Software qualification | New frozen candidate/data/scorer launch; reference-host resource score | B3 | All declared regimes pass; failures retained and require new development/version |
| B5 — Observe-only integration | Default-off worker, telemetry/visualiser, distinct statistical profile | B3 plus small engineering screen; B4 required before any qualification claim, not before observation | No active-estimate/control effect; lifecycle/queue/freshness and relevant regressions pass |
| B6 — Simulation consumer | Separate simulation-only practical admission policy and end-to-end tests | B5 | Handover/revocation/safety tested; old bounded admission unmodified; hardware authority disabled |
| B7 — Physical qualification | Real timing/calibration/noise evidence, observe-first capture, later controlled trials | Software evidence as applicable plus new authorization | Deferred; no physical-readiness claim from software alone |

### B0: resolve the contract before more research

Map what exists, what reaches RobotRuntime, each output's evidence/timing and
current authority. Reuse prior components without modifying archived research.
Create an assumptions register classifying each item as measured,
manufacturer-defined, software-profile assumption or unknown. Separate raw IMU
from onboard-orientation evidence and distinguish MTF protocol variants.

Receive-only metadata decoding is useful where it closes a selected profile's
gap, not a new hardware configuration or prerequisite for all software tests.
Freeze covariance conventions, startup/recovery, per-source age/delay and
rejection limits. Do not add production config/protocol modes just for inventory.

### B1–B2: the first useful implementation

Run existing practical height/flow estimators on the same development streams
before replacing them. Cover stationary, forward/reverse, strafe, diagonal,
turn-in-place, changing motion, heave/tilt and moving startup. Vary acquisition
phase, exposure, lever arms, order/delay and clock changes. Separate event-time
correctness from measured completion cost.

Implement the smallest supported filter, not exhaustive fault-history inference
or a contact solver. Check analytical Jacobians against finite differences on
valid domains, exact linear-Gaussian cases and covariance PSD. Test turning-flow
exposures, delayed-state cross-covariance, sensor removal, duplicates/stale IDs,
epochs, overflow, replay equivalence and long-run capacity bounds.

Keep the exact alias pair as an **assumption stress test**. Identical inputs
must give identical estimates. Show errors for both truths and the motion/noise
assumptions distinguishing their likelihood from nominal walking. Do not require
a narrow statistical interval to contain both, delete the example, or count an
excluded stress case as nominal qualification success.

### B3–B4: robustness before promotion

Use an independent forward generator and physics replay with sensor effects
applied outside estimator equations. Persist bias/calibration errors within
each trial. Vary temporal models and motion on development data, then freeze
supported distributions and hold out new seeds. Do not hide simulator impulses
or filtering mismatch using truth-derived smoothing.

Test range obstruction/outliers, floor changes, texture loss, flow bias,
relevant magnetic disturbances, vibration, clock reset and stale data. Freeze
fault-specific detection/recovery budgets. Indistinguishable faults stay risks;
neither innovation checks nor a physics prior prove detection. A slow command
is not a measured speed constraint.

Measure worker completion, CPU, queue delay, overflow/drop counts, memory and
evidence age under idle, sim-idle, sim-walk and bursts. Long software soak and
replay must demonstrate bounded cost. Target-Pi benchmarks stay deferred if
they require live-host work; reference-host cost is not target-host admission.

Launch new qualification only after development passes. Incomplete/failed runs
remain explicit; retuning requires new development and prospectively frozen
evaluation, not rescoring the same held-out data as a fresh success.

### B5–B6: useful integration without hidden authority

Publish a separately named statistical observation with frame/time, covariance,
age, profile, health, calibration and qualification scope. Reuse observation
infrastructure, not another unbounded worker. The visualiser must distinguish
statistical regions from hard enclosures and observation time from prediction.

Prove unchanged active estimates/commands when disabled and no control effect
when observe-only. Test restart, source loss, stale queues, deadline misses,
cancellation and profile changes. If wire changes are needed, rebuild affected
components together and document compatibility.

Only then prepare an explicitly simulation-only practical consumer. Preserve
independent safety checks, reject unknown physical profiles and prevent its
flags from satisfying bounded-only flags. Revoke use on its own contract failure;
the existing supervisor determines safe response. No silent estimator switch,
covariance-to-hard-bound conversion or permission to drive hardware is included.

## 8. Progress, evidence and stop rules

Current software status, 2026-11-06 (includes simulation-consumer admission review):

Previous qualification: the coherent lateral-integral comparator passes 13/13 pilot and 24/24
development cases, then **199/200** on its new frozen qualification. Marginal
containment passes (H 197/200, V 200/200, tilt 199/200), but one late-strafe
contact/load rebound exits the unchanged speed domain. **No promotion.**
The original 172/200 remains failed. The phase-snap removal did not close the
new exposed event and was removed. Three genuine-flight handoff comparators
also failed the exposed case earlier and were removed. A diagnostics-only
accepted-substep census reproduces the original trajectory exactly: the two
touchdown legs supply about 78% of rebound actuator work, damping dissipates,
and one supporting leg remains at the existing 4 mm reach boundary. Nominal
PD/envelope reconstruction matches applied torque to 4.45e-16 N·m. Investigate
feasible reference generation and contact-consistent remaining-swing handoff,
not confidence inflation, another qualification rerun or a guessed solver gain.
See the [work/reach census and next implementation](PRACTICAL_INTERVAL_IMU_INTEGRATION.md#rebound-work-and-reach-census--2026-11-06-development).
[Current result and remaining event](PRACTICAL_INTERVAL_IMU_INTEGRATION.md#remaining-exposed-late-strafe-event--development-only).

The current correction closes that exposed event by coordinating gait scheduling
with the previous issued bounded native command, instead of using an older
uncorrected demand. The default-off trace is identical to the predecessor.
The exposed-plus-supporting pilot is 14/14 and the original development matrix
24/24; 10/10 focused server suites pass. Its distinct, capped 200-trial study
finishes **200/200** behaviour/accuracy/integrity, with passing H/V/tilt marginal
coverage of **199/200, 200/200, 199/200**. An independent audit verifies 600 raw
artifacts and all 24 candidate pins. The fixed-5-ms-lag declared simulation
qualification prerequisite is satisfied; real asynchronous consumer admission,
physical validation and global/joint-package uncertainty are not. Defaults stay
off, and no earlier failure is regraded. A bounded exact-time cache is prepared
and tested separately, not yet wired into RobotRuntime. See the
[prospective candidate and next asynchronous boundary](PRACTICAL_INTERVAL_IMU_INTEGRATION.md#corrected-demand-scheduling--2026-11-06-prospective-development).

| Item | Status |
| --- | --- |
| Practical probabilistic direction | Agreed; recorded here |
| B0 contract/inventory | Completed; [inventory and decisions](PRACTICAL_PROBABILISTIC_FUSION_B0_INVENTORY.md), executable contract and 23-source ledger; 9/9 focused tests pass |
| B1 replay/scoring | Independent generator/schedule and isolated current-state scoring implemented; same-input frozen exposure comparison now implemented and exercised on changing velocity, heave/tilt and moving start; added strict JSON/reference checks. Temporal displacement uncertainty remains separate |
| B2 coupled candidate | Coupled test-local C++ filter, independent analytic checks and relative PSD validation; new envelope motion families exercised. Test-local session/real worker reuse the same filter without runtime registration |
| B3 mismatch/health | Negative replay, envelope, restart, bounded worker and deadline/queue tests pass. Two 60 s reference-host screens include tilt projection with p99 below 1 ms and no misses; post-projection timeout counting/withholding is tested. Actual sim-walk/load/long-soak/target-host admission remains separate |
| B4 software qualification | V3 height/velocity component passes. Fresh modular V5 tilt statistical component passes 200/200 coverage with all trajectory checks green, reusing the byte-pinned unchanged V3 module. V4 combined failure remains failed. Global software/control admission is not granted |
| B5 delivery / B6 simulation consumer | Observation delivery verified previously (66 server / 21 viewer suites). 2026-11-04: API-only, default-off synthetic statistical control consumer implemented; current regression/admission evidence recorded below. No physical adapter or global admission |
| B7 physical qualification | Deferred |
| Interval-IMU integration | **200 total conditional native combined-noise trials remain passed**: H 197, V 200, tilt 198; unchanged, not rerun or extended. Native gait yaw units defect found: the old dimensionless demand mixed `v/v_nom` with length-valued `w*r/w_nom`. An explicitly selected native correction uses `w/w_nom`, without a new timing loop or gains. **6/6 bounded behaviour screens now pass**, including full translation and whole-profile/active-segment yaw checks in both transition directions. Whole-profile transition yaw **73.7/75.4%**; translation **80.1/73.0/70.4%** unchanged. Sustained yaw **79.9/79.6%**, curves **85.9/90.5%** translation/yaw, WAVE **87.6%**. **15/15 focused tests and all 9 canonical cases pass**. The insufficient integral-only timing candidate was archived/removed. The fixed-seed behaviour blocker is closed; general native/physical admission and a default change are not granted. [Latest report](PRACTICAL_INTERVAL_IMU_INTEGRATION.md#yaw-normalisation-root-cause--2026-11-05) |
| Interval uncertainty | Original study: velocity/tilt marginal components pass; heavy-noise height confidence fails (64/67, lower 0.8931). Separately frozen one-shot height-only confirmation now passes **196/200, lower 0.9562**, with the identical binary/model and all accuracy/integrity guards passing. Original result preserved; no tuning or retry. Narrow heavy-noise height evidence residual closed. Native impulse, variable-lag runtime and joint/control admission remain unqualified. [Details](PRACTICAL_INTERVAL_IMU_INTEGRATION.md#height-only-confirmation-result--passed-no-estimator-change) |
| Promotion robustness review, 2026-11-05 | **16/18** additional case/seed profiles pass. Seed 17 repeats a **69.77%** full short-strafe segment in both yaw variants; all source/bus/runtime and estimator accuracy checks pass. Endpoint/grace alternatives regress behaviour or the unchanged 0.25 m/s domain and are removed. **No new 200-trial run or promotion**. Frozen explicit-seed tooling now requires an identical-candidate passing 24-trial development screen before a capped qualification freeze. [Review](PRACTICAL_INTERVAL_IMU_INTEGRATION.md#promotion-work--prospective-software-gates-2026-11-05) |
| Component-reset / bounded-lag follow-up, 2026-11-06 | Old whole-vector reversal logic retained backward integral through a strafe transition. Explicit component-reset correction passes **24/24** instantaneous and **24/24** actual 5 ms old completed-state development profiles. The single frozen **200-total** lag-1 study is complete: marginal containment **H 190/200 (lower 0.9181), V and tilt 194/200 (lower 0.9430)** passes. End-to-end **172/200** fails: 20 short-strafe, two reverse, six early domain faults; no promotion. Truth/expiry retain original endpoint identity; virtual-clock completion barriers do not qualify asynchronous scheduling. [Scope](testing-baselines/gates/practical-native-control-lag1-v1.json), [result](testing-baselines/hardware/practical-native-lag1-qualification-2026-11-06.json) and [current record](PRACTICAL_INTERVAL_IMU_INTEGRATION.md#frozen-5-ms-qualification--2026-11-06) |
| Height-feedback consumption, 2026-11-06 | Causal channel split clears both named failures when native H replacement alone is removed, with V/PI retained; removing tilt alone does not. This is diagnosis, not ideal-height admission. Planar P filter rejected/removed (5/7). Default-off height-hold **command** response passes 6/7 initial screens and clears **5/6** exposed domain cases; seed 43 domain exit and seed 27 strafe remain. Contact-height opt-out regresses both cases and is rejected. Six final focused suites pass; no new qualification or promotion. [Development record](testing-baselines/hardware/practical-native-height-feedback-development-2026-11-06.json) |
| Production/default/control change | Fusion source/admission and hardware unchanged. Explicit API-only synthetic simulation consumer added; observation flags still cannot grant control. Locomotion yaw-bank and reach-tangent defects repaired separately; native P/PI, exact stance-end, spatial tracking and corrected yaw-normalisation development paths stay default-off. Ordinary gait scaling retains legacy behaviour; promotion is withheld after the robustness miss |

Timing/contact-reference follow-up (2026-11-06): the frozen 172/200 remains
failed. Exact completed-time reference transport clears all six exposed domain
exits on its archived 28-case screen, but nine strafe misses remain. A coherent
completed-state comparator passes 11/12; its remaining strafe is 69.98455%,
still below 70%. Signed complete-gait-cycle step identification supports a
default-off nominal lateral feed-forward experiment: 12/13 pilot cases pass,
but a strafe-to-turn domain exit remains. No estimator/covariance, production
default, safety/gate or physical-authority change. The old promotion scorer
rejects these altered candidates. Continue with the saved transition trace,
not another qualification run. An existing-bandwidth planar P filter combined
with that feed-forward regressed to 6/13 and was removed; the next comparator
must account for gait/contact-cycle response, not choose another smoothing
constant. [Detailed record](PRACTICAL_INTERVAL_IMU_INTEGRATION.md#coherent-completed-state-consumption-and-lateral-response--2026-11-06).

Update this table after each batch. Record source/config/input hashes, declared
assumptions, data manifest, command context, output artifacts, all denominators,
failure class and keep/reject/follow-up decision. Distinguish synthetic software,
runtime integration, target-host cost and physical evidence.

Reject approaches needing unbounded history, hidden truth, fictitious sensor
precision, unsupported no-slip/angle assumptions or relaxed safety gates.
After failed frozen qualification, return to development, version the change
prospectively and preserve failure evidence. Avoid another indefinite research
campaign: use each failure class to choose a bounded correction or one useful
comparator, rather than expanding simultaneously into many methods.

Software completion means B0–B6 pass their software contracts with hardware
authority still disabled. Research success is not a prerequisite; physical
qualification is a separate future decision.

**Current direction:** the scoped tilt statistical blocker is cleared by fresh
V5 evaluation, with byte-pinned unchanged V3 height/velocity reuse. Default-off
observation delivery is verified. V2 and V4 combined failures remain failures;
full software/control admission is not granted. Do not run more unchanged-candidate
qualification hoping for favourable samples. The user explicitly deferred longer
integrated load/soak on 2026-11-04 and authorized the simulation consumer and
scoped software-admission review next. The soak remains an unmet full-admission
criterion, not a pass. The API-only consumer is implemented; matched-profile
integration and admission evidence are recorded below. The 1,200-trial
campaign remains retired; any future evaluation is capped at 200 total and needs
a genuinely new frozen design/data. Do not turn partial/output-specific evidence
into full admission, resume an interrupted launch or reuse exposed data as fresh.
The [launch protocol](PRACTICAL_PROBABILISTIC_FUSION_B4_STATISTICAL_LAUNCH.md)
records its historical scope, immutable dependencies, stopped 1,200-trial design and negative
controls. The
[envelope/worker record](PRACTICAL_PROBABILISTIC_FUSION_ENVELOPE_WORKER_PROGRESS.md)
records motion edges, explicit moving restart, real-thread queue/deadline tests,
sanitizers and scoped resource evidence. The earlier
[implementation/progress record](PRACTICAL_PROBABILISTIC_FUSION_B1_B3_PROGRESS.md)
documents the independent generator, coupled C++ candidate, development scores
and recovery corrections. B2's prototype began alongside the remaining B1
comparison work so that development could test real current-state behavior,
not only schemas. This does not skip those prerequisites for B4 or qualify
physical inputs/control. Earlier scores remain historical, not regraded.

### Lean observe-only integration — 2026-11-03

The first integration uses `ControlConfig::probabilistic_observation` (default
off) and an explicitly supplied `probabilistic_input`. An optional observer owns
the existing bounded asynchronous worker. It reads at most sixteen source
messages per estimator tick, consumes results without waiting, and publishes a
separate `probabilistic_observation` telemetry field. The active `RobotState`,
gait, navigation and safety inputs are not replaced. The visualiser labels the
new view synthetic/observe-only and distinguishes approximate covariance from
hard bounds. All qualification and authority flags are fixed false.

Only declared synthetic point-IMU / 20 ms integrated-flow / range packets with
an explicit noise/mount model and a simulation-capable bridge are supported.
The API supports explicit simulation producers; the new replay CLI supplies
public packets only, not a CLI/TOML live-sensor switch.
No worker starts for the default-off, missing-model or physical profiles. An
adapter must preserve acquisition, exposure, delivery and epoch identity; it
must not substitute robot truth or commanded kinematics. Queue/source loss and
bus loss revoke observations; restarting requires an explicit increasing epoch.
Cached/displayed results age out; telemetry cannot renew their evidence time.

The focused engineering screen covers stationary, moving, reverse and changing-speed epochs,
wire/viewer validation and paired runtimes with observation off/on. Existing
worker tests cover deterministic queue pressure and deadline injection. These
are integration regressions, not statistical qualification. The 200-trial
qualification harness revision and application-facing replay adapter are now
implemented (see follow-on below); physical adapters remain later work. No
qualification campaign or live hardware run belongs to this batch.

Verification: **8/8 focused CTests pass in 5.19 s**, including the existing worker
queue/deadline tests and runtime/telemetry regressions. The new integration test
reports 4,775 assertions and confirms that both compared runtimes actually enter
WALK, with identical joint position/velocity targets, active estimate fields and
safety/mode decisions. This assertion count is not an independent-trial count.
Server and visualiser binaries build successfully; the graphical panel was not
interactively inspected. The first test fixture accidentally tripped the normal
power/observation guards; fixing the synthetic fixture (not thresholds) made the
WALK comparison meaningful. No production setting or safety gate was changed.
JUnit: `/var/tmp/probabilistic-observer-tests.xml`. No hardware, qualification
trial campaign, physical authorization or control admission occurred.

### Application replay / bounded runner follow-on — 2026-11-03

Implemented `--probabilistic-observe-replay inputs.json`: simulation mode only,
telemetry required, sensor options excluded before motor/sensor transport setup.
It reads the public file once, validates keys/dimensions/finite values,
frame/mount/noise metadata, unique packet IDs, query schedule and delivery order,
then delivers from memory at original relative times. One constant translation
maps original acquisition/exposure/delivery times into runtime time; input
SHA-256, identity and original start are logged. No references or truth are read.
The replay is intentionally independent of the active simulated body, and the
viewer explicitly says so. EOF stops/revokes observations; no automatic repeat,
re-arm, live input, or influence on active state/control follows.

Budgets: 8 MiB public file, 4096 packets, 64 due-packet backlog, 16 source
messages per estimator tick. Backlog loss or clock reversal revokes the source.
Normal server launch is covered through actual loopback UDP during a 4-second,
two-CPU load screen. The viewer has a separate `--probabilistic-panel` window and
an observe-only hidden-framebuffer capture path (8 s maximum). An actual
OpenGL frame has been captured and visually inspected: warnings, health,
height/velocity and uncertainty labels are readable and not clipped. This is
not a live-sensor or graphical-control test.

Qualification tooling is now `practical-probabilistic-b4-statistical-launch-v2-200`.
Exactly 200 independent trajectories are scheduled, 67/67/66 across existing
regimes, covering every existing motion/envelope case three or four times and
all twenty time strata ten times globally. New seed domain, strict manifest
reconstruction, fixed denominators, unavailable-as-unsuccessful coverage and
unchanged Wilson/accuracy gates remain. V1 manifests cannot be resumed or
regraded by v2. A smaller denominator gives less statistical power: insufficient
evidence remains a legitimate result, not grounds to silently add trials or
relax thresholds. Harness unit tests are not a qualification launch.

The source/launch screen, server/visualiser builds and focused regressions are
recorded separately from the interrupted B4 evidence. No old fixture, production
default, physical setting, safety threshold or qualification flag was changed.

Verification: **10/10 focused CTests pass in 15.38 s** (JUnit
`/var/tmp/probabilistic-replay-regressions.xml`). The new source/launch test has
four cases: every public packet/value/timing round-trips; malformed/duplicate
input is rejected; CLI guards reject unsupported activation before transport;
and the normal server emits observations over real loopback UDP under a short
two-CPU load. That load screen received 116 observation packets, 108 useful,
with 4,286 us maximum estimate age and zero reported worker deadline misses.
This is a small host-load screen, not p99 qualification or full locomotion.

Actual hidden OpenGL capture (no viewer command socket) was visually checked at
`/var/tmp/probabilistic-observe-display-20261103-02/observation.ppm` (lossless PNG
beside it), with server/viewer logs in that directory. The dedicated panel's
readable warning explicitly distinguishes replay from the displayed robot.
Qualification runner unit tests execute a test-only smoke trajectory and fake
aggregation controls, not a 200-trial qualification. No qualification manifest
has been frozen/launched for the v2 design. The unchanged one-sided Wilson rule
allows at most two uncovered queries per output/regime at n=66 or 67; three fail,
even if pooled coverage across all 200 would look good.

The final runner-only screen passes all **16 unit controls** (7.42 s), including
the unchanged per-regime confidence decision at the smaller denominators.
The production (`HEXAPOD_SERVER_BUILD_TESTS=OFF`) server also configures and builds,
reusing the already-cached pinned JSON dependency; future fetches are shallow.
The parser dependency is now available in non-test builds as well. Physical
sensor timing/calibration adapters, broad locomotion/load/soak qualification and
any control admission remain outside these completed engineering screens.

### Broader regression and frozen 200-trial launch — 2026-11-03

The post-build broader selection passed **59/59 CTests in 73.08 s**, including
server safety/control/gait/navigation/configuration/telemetry and production-mode
live-simulation walk distance, entry tracking, slow-forward clearance and the
canonical locomotion suite. This is a relevant broader selection, not the full
repository or old research/stress campaign. JUnit:
`/var/tmp/practical-v2-broad-postbuild.xml`; selection:
`/var/tmp/practical-v2-broad-selection.json`.

The user subsequently authorized working through the qualification step.
The v2 manifest now explicitly records the sampling-contract amendment: the
historical frozen contract's 400-per-regime sample minimum is superseded by the
user-approved 200-total cap; all other acceptance thresholds remain unchanged.
The old contract/launch/evidence remain intact rather than silently regraded.

Frozen candidate/source/build/scorer/host manifest:
`/var/tmp/practical-probabilistic-b4-v2-200-20261103-01.manifest.json`, canonical
SHA-256 `a181e6e143300d3a69211b3113bc38f80520f2e016439286281185bee4e398c3`.
The pre-execution archive is
`/home/volly/pico/hexapod-evidence/practical-probabilistic-b4-v2-200-20261103-01.tar.gz`,
SHA-256 `4b30821734cf02135508529472027fac23624f4d884626458fee2b0240294109`.
The 200 planned seeds have zero overlap with 1,599 excluded seeds from 580
visible local manifests plus known smoke-test domains. This is a checked local
inventory, not a universal history claim.

The one-shot evaluation completed in
`/var/tmp/practical-probabilistic-b4-v2-200-20261103-01`. It executes exactly 200
trajectories and independently verified/rescored retained raw results. No
candidate/scorer/source changes or reruns are permitted within this launch.
Do not infer a pass from a partial prefix or successful process exit. Completion
and the actual per-regime score are required. Even a passing statistical
component does not grant full software, physical or control qualification.
[Preflight checkpoint](testing-baselines/hardware/practical-probabilistic-v2-200-preflight-2026-11-03.json).

### Frozen 200-trial result and bounded diagnosis — 2026-11-03

**Overall statistical component: FAIL.** All 200 scheduled trajectories executed
once, their receipts were sealed, and independent raw verification/rescoring
completed. There were no failed/missing child results. Elapsed evaluation plus
verification: **339.40 s** (about 5 min 39 s), retained artifacts about 1.89 GB.
No candidate, source, interval, gate or seed changed after freezing; no trial was
rerun. All qualification/control authority flags remain false.

All 200 trials pass every accuracy, availability, integrity and displacement
check. Minimum height/velocity/tilt availability is 100%. Worst trajectory height
RMSE is **5.77 mm** (target 10 mm), planar-vector RMSE **7.38 mm/s** (target
30 mm/s), and tilt error p95 **0.365 degrees** (target 2 degrees). Each of the
401 displacement windows per trajectory passes its existing error rule. These
results do not by themselves establish uncertainty calibration or physical use.

Preselected independent-query coverage:

| Regime | Height | Velocity | Tilt | Lowest one-sided Wilson lower bound |
| --- | --- | --- | --- | --- |
| Nominal | 67/67 | 67/67 | 67/67 | 0.9612 |
| Twice-variance range | 67/67 | 67/67 | 67/67 | 0.9612 |
| Persistent shared errors | 66/66 | 66/66 | **61/66** | **0.8524 (tilt; fails 0.90)** |

Height and velocity pass their predeclared per-output coverage checks in every
regime, including the heavier range noise that blocked the earlier practical
candidate. This is output-specific supporting evidence, **not** a retroactive
pass of the full contract. Observed 200/200 coverage is not a claim of guaranteed
coverage, simultaneous coverage or robustness to unmodelled sensor faults.

The five tilt misses occur in nominal reverse, nominal strafe-left, rapid-changing
velocity, nominal forward and low-height reverse under persistent shared errors.
Their selected-query tilt error norms are 0.234–0.336 degrees, inside the
accuracy target but outside their particular two-dimensional uncertainty
ellipses. Direct recomputation reproduces all 200 saved tilt coverage decisions;
this found no scoring discrepancy or a single demonstrated axis/sign defect.

Postqualification normalized squared tilt error means are 0.842 (nominal),
0.856 (twice-range noise) and **2.149** (persistent shared errors), versus 2 for
an ideal correctly calibrated two-dimensional Gaussian. This is a diagnostic,
not proof of correctness or of a covariance defect. In an illustrative independent
95%-coverage binomial case, five or more misses in 66 occurs with probability
**23.4%**, while this unchanged confidence gate (at most two misses) passes only
**35.3%** of such samples. The smaller approved budget therefore materially
limits confidence; an otherwise calibrated 95% estimator need not pass this run.

Decision: keep observation-only integration and preserve the **failed** frozen
result. Do not guess a covariance inflation from these five outcomes or spend
another qualification run hoping for better seeds. A future output-scoped
height/velocity admission policy, if chosen because those are the actual runtime
outputs, must be a separately prospective scope decision; it cannot relabel this
full result as passing or silently authorize control. Otherwise the next useful
software investigation is an analytical persistent/shared-context covariance
audit on development inputs before considering another frozen candidate. No
physical work or new admission follows from this report.

Machine-readable [result record](testing-baselines/hardware/practical-probabilistic-v2-200-result-2026-11-03.json).
Raw score: `/var/tmp/practical-probabilistic-b4-v2-200-20261103-01/score.json`,
SHA-256 `99abad60cfbd24b571a5eca24ecc0c668f0281f0fcf21542789ef26bd6449be5`.
Diagnostic: `/var/tmp/practical-v2-tilt-diagnosis.json` (exposed data, not new
qualification). Frozen manifests, raw trials and the stopped historical launch
remain unchanged.

Follow-on development algebra audit: 125 deterministic roll/pitch/query-delay
configurations compared the implemented tilt mean and finite-difference
Jacobian with independently written closed-form Euler-rate derivatives. It
also compared their full `J P J^T` projection on arbitrary PSD covariance with
signed persistent/held-context cross-correlations. Maximum Jacobian absolute
error was `2.064e-11`; maximum covariance scaled error `8.713e-11`. No algebra
discrepancy was found in this scope. Source and results are retained at
`/var/tmp/practical-v2-tilt-covariance-audit.cpp` and `.json`; this is a small
development calculation, **not** another qualification or simulated trajectory
campaign. No frozen implementation or interval was changed.

Practical recommendation for the next scope decision: the current runtime
observer publishes height and velocity, not tilt. Consider a **prospective
height/velocity-only admission profile**, retaining attitude/shared uncertainty
inside propagation and continuing to test output coverage under those nuisance
errors. Auxiliary tilt calibration can remain a separate unqualified research
output. This is not permission to ignore attitude uncertainty, drop sensor-fault
checks, choose which output to score after seeing a query, or regrade this failed
full-profile run. Any actual change to admission/authority needs a new explicit
contract; no such flag or scope change has been implemented in this batch.

### Prospective height/velocity scope — 2026-11-03

The next scope decision is now implemented following user approval. The
[v3 scope contract](testing-baselines/gates/practical-probabilistic-height-velocity-v3.json)
is a separate, strictly validated amendment bound to the SHA-256 of the unchanged
base contract. It is **not a qualification result**. The v2 full-profile failure,
its manifests, receipts, result record and archived sources remain unchanged.
No old run is admitted or regraded by this narrower scope.

Required statistical outputs are height and planar velocity, matching what the
runtime observer actually publishes. Auxiliary tilt accuracy, availability,
coverage and failed diagnostic checks remain visible, but do not independently
admit or veto this output-specific component. Tilt is not qualified. The filter
still propagates attitude, persistent/shared errors and their cross-covariances;
neither estimator equations nor covariance widths were changed. All shared-state,
context/identity, finite/positive-definite covariance, rejected-event, timestamp
and publication-integrity checks remain. Invalid auxiliary publication remains
an integrity failure even though auxiliary tilt coverage is non-admitting.

Height/velocity accuracy, availability, useful uncertainty, freshness,
displacement-accuracy windows and one-sided Wilson lower bound ≥0.90 **per output
and regime** are unchanged. The approved budget stays 200 total (67/67/66), not
200 per regime. Coverage queries are selected before execution. V3 has a new
manifest schema and seed domain, hashes both contracts, and rejects historical
v1/v2 manifests. Result fields explicitly distinguish required output coverage
from auxiliary tilt diagnostics and keep full-profile/tilt/software/physical/
control qualification false. Neither runtime selection nor control authority
changes, even if the future component passes.

Implementation batch: scope contract, existing runner, negative-control tests and
README updated. No qualification campaign launched in this batch. Harness tests
use a small public development smoke trial, not 200 qualification trajectories.
Verification: **8/8 focused CTests pass** in 12.50 s (contract, replay scorer,
filter, geometry, observer, replay launch, worker and qualification harness);
the harness contains **21 passing tests**, including old-manifest rejection,
strict scope/authority validation, auxiliary-only diagnostic failures and shared
integrity rejection. Checksums confirm the base contract, filter, worker and v2
raw score/completion seal are unchanged. This is engineering validation only.

Next batches, in order:

1. Review/freeze the prospective contract and exact source/binary ledger. Check
   the new 200 seeds against exposed development/v2/retired-launch seed inventories,
   preserve the pre-execution archive, and confirm disk/resource prerequisites.
2. Execute **one** fresh v3 200-total evaluation and raw rescore. Report both the
   required height/velocity score and unqualified tilt diagnostics. Do not retry
   failed trials, tune to this new held-out set, or reuse the v2 results.
3. If that component passes, close the declared resource/load and integration
   evidence gaps against the same frozen candidate before any software admission.
   The existing 59-test regression and observation/load screens are supporting
   evidence, not a substitute for the complete admission checklist.
4. If it fails, retain the failure and investigate on development inputs with a
   bounded, named hypothesis. Do not widen intervals or reduce gates after scoring.

Physical work remains deferred. This output scope does not resolve the separate
long-horizon research model or authorize driving the robot from this estimator.

### Fresh v3 height/velocity result — 2026-11-03

**Height/velocity statistical component: PASS**, not full software or control
admission. All 200 trajectories executed once and passed their required accuracy,
availability, integrity and displacement checks. Sealed raw artifacts were
independently verified/rescored by the frozen runner. Worst trajectory height
RMSE **6.94 mm**, planar-vector RMSE **6.68 mm/s**; minimum availability 100%.
Elapsed including verification **345.04 s**; retained trial artifacts about
1.89 GB. No frozen estimator/scorer/source, region or threshold changed during
the run, and no qualification trial was rerun.

| Regime | Height coverage | Velocity coverage | Lowest required Wilson lower bound |
| --- | --- | --- | --- |
| Nominal | 67/67 | 67/67 | 0.9612 |
| Twice-variance range | 65/67 | 67/67 | **0.9137** |
| Persistent shared errors | 66/66 | 66/66 | 0.9606 |

Auxiliary tilt was again 67/67, 67/67, **61/66**; it remains non-admitting and
unqualified. These are fresh seeds, not the v2 trials. Repeating the same count
is supporting evidence to investigate, not proof of undercoverage or permission
to qualify tilt retrospectively from the v3 stream.

The checked local inventory found zero proposed-seed overlap with 2,193 excluded
seeds across 1,207 readable manifests plus conservative source/smoke exclusions.
One unrelated zero-byte partial Oct-18 manifest was explicitly reviewed; seed
arguments were recovered from its recorded outcomes. This is a local-inventory
claim, not a universal history guarantee.

[Machine-readable result](testing-baselines/hardware/practical-probabilistic-hv-v3-200-result-2026-11-03.json)
records all hashes. Manifest SHA-256
`4e992ad60f82fd4d5d3ff7abf302e808a7dcb987c57c57f8b4108de2634bef9b`;
pre-execution source/binary archive
`/home/volly/pico/hexapod-evidence/practical-probabilistic-height-velocity-v3-200-20261103-01.tar.gz`.
Raw results remain in the corresponding `/var/tmp/` directory. Subsequent CMake
registration of separate tilt-development tests changes the current-tree ledger;
reproducing this frozen launch requires its archived matching sources, not
bypassing the source-drift check. Full resource/load/soak admission and any
simulation consumer remain separate. All global qualification/control flags stay
false; physical work remains deferred.

### Tilt qualification direction — 2026-11-03

User priority: work toward tilt qualification too. Keep both historical results
unchanged, and do not modify the v3 height/velocity scope to sneak tilt in.

The point estimates are useful (v3 worst tilt p95 **0.283 degrees** versus the
2-degree target), but accuracy does not establish uncertainty coverage. Algebra
audits found no projection/Jacobian error. Persistent-error normalized residuals
and new development tests must distinguish model inconsistency from sampling
effects; a second 61/66 count does not decide that question alone.

An exact binomial design audit now makes the budget trade-off explicit. Under
**hypothetical independent trials** and true 95% coverage in each regime, the
unchanged 67/67/66 Wilson gates pass together only **4.14%** of the time. At
true 99% coverage the corresponding probability is **91.42%**. These are
analytical operating characteristics, not a measured coverage estimate for this
filter. The confidence method follows the
[NIST Wilson/binomial guidance](https://www.itl.nist.gov/div898/handbook/prc/section2/prc241.htm).
Nonlinear-filter consistency still needs testing; correct local algebra alone
does not prove it ([Huang et al., filter consistency](https://people.csail.mit.edu/ghuang/paper/Huang2013ACC.pdf)).

Most practical development comparator: an **explicitly labelled nominal 99%
Gaussian tilt region**, alongside the original 95% region, with unchanged mean
and covariance. In two dimensions its radius is **1.23986×**, from the exact
Gaussian contour quantile—not a fitted scale from qualification misses. It is
not a calibrated 95% region, not a covariance inflation, not a demonstrated 99%
coverage guarantee, and not a change to any old contract. The existing 5-degree
useful radius, 2-degree accuracy, freshness, integrity, per-regime confidence
gate and 200-total qualification budget remain constraints. If those cannot be
met, retain the unqualified result rather than hide the miss.

Implementation started in a **test-local** `practical_probabilistic_tilt.hpp`:
analytic Euler-rate Jacobian, full `J P J^T` including signed persistent/held
cross-covariances, explicit probability/contour metadata, and fresh-state/domain/
PSD/useful-radius checks. Neither the frozen candidate nor runtime calls it.
The design audit reads no trials. New registered tests compare the projection
with numerical derivatives on 125 PSD correlated cases and reject stale, invalid
and oversized regions; they do not qualify tilt.

Next tilt batches:

1. Finish the independent projection/design tests and run a **small fixed fresh
   development screen** comparing original 95% and explicitly labelled 99%
   regions on identical candidate outputs. Retain all outcomes; do not treat
   development ticks as independent coverage trials or this comparison as a pass.
2. If the comparison remains accurate/useful and integrity-safe, freeze a
   **separate prospective tilt contract** with its explicit region semantics,
   model/noise assumptions, source ledger and fresh 200-total data. Include
   height/velocity non-regression without reusing v2/v3 as new qualification.
3. Run once and report every regime. Passing the existing ≥0.90 confidence bound
   supports that declared contract; it does **not certify actual 99% coverage**.
   Failure returns to bounded model-consistency development, not seed fishing,
   gate relaxation or a succession of larger regions.
4. Only after the statistical and resource/integration gates pass, add a
   separately scoped observation publication. Active-estimate/control/hardware
   admission remains a later explicit step; no physical work is authorized here.

#### Tilt development screen completed

**7/7 focused CTests pass** in 11.62 s, including **1,626 native tilt checks**
on 125 correlated PSD states and four exact binomial-design tests. This promotes
no estimator or publication to qualified status.

The fixed fresh development comparison ran **12 trajectories** (23.52 s):
stationary, reverse, tilt/turn changing velocity and rapid changing velocity in
each of the three regimes. Seeds/specifications, source/binary hashes and both
region probabilities were recorded before execution, with no overlap in the
checked exposed inventory. The same unchanged candidate ran once per trial;
95% versus 99% compared identical saved means and covariances, not different
estimators. The C++ projection's analytic/numerical agreement is tested separately.

All 12 retain required height/velocity checks. Worst tilt p95 **0.248 degrees**;
largest 99% radius **0.318 degrees**; useful post-startup fraction 100%. Both
contours covered all 12 preselected diagnostic queries. This tiny development
count **does not qualify coverage**, establish superiority, or certify 99% actual
coverage. No old failed profile has been regraded. The original estimator,
worker and candidate binary remain byte-identical.

Evidence: [tilt development record](testing-baselines/hardware/practical-probabilistic-tilt-development-2026-11-03.json),
raw development directory
`/var/tmp/practical-tilt-explicit-region-development-20261103-01`, and frozen
one-shot development harness
`/var/tmp/run-practical-tilt-development-20261103-01.py`. Treat all these data as
exposed development data for future seed exclusion.

Decision: keep the comparator **test-local**. The next implementation is the
separate prospective tilt scope and explicit confidence metadata in a test-local
replay/scorer path, with negative controls proving 99% cannot be mislabelled 95%
or admitted by an old manifest. Only then freeze fresh ≤200-total qualification;
no extra qualification run was launched for tilt in this batch. Resource/load
admission remains necessary after the output scopes are settled; it is not
closed by these statistical/development tests.

### Explicit tilt99-v4 preregistration — 2026-11-04

The [separate v4 contract](testing-baselines/gates/practical-probabilistic-tilt99-v4.json)
and replay/scorer path are implemented. The shared runner now has an explicit
`freeze --profile tilt99_v4`; its default remains height/velocity v3. V4 has a
distinct schema, seed domain, scope-contract hash and fixed candidate argument.
Height, velocity and tilt are all required, not pooled across outputs or regimes.
The candidate emits nominal probability, Gaussian contour threshold and a
non-certification profile label on every tilt row, including unavailable ones.
Neither metadata nor covariance can silently be relabelled by the scorer.

No state-estimator equation/noise/covariance setting changed. The native replay
uses the independently checked analytic full covariance projection in explicit
99% mode; the default 95% path remains separate. Paired replay tests confirm
identical height/velocity state and covariance through the same changing-motion
input. New negative controls cover missing/wrong metadata, old-profile scoring,
source arguments, availability/freshness/usefulness and authority injection.

Preflight checks: **11/11 focused CTests pass in 17.57 s**, including seven new
tilt-profile tests plus existing contract/filter/geometry/worker/runtime/replay
and 21 launch-harness tests. No tilt qualification result is inferred from these.

Planned evaluation is one new frozen **200-total** run (67/67/66), twenty motion
cases and balanced preselected times, after excluding exposed old/development
seeds and saving the source/binary archive. All old failures and the v3 pass
remain unchanged. Frozen gates are the existing accuracy, availability,
freshness, integrity, displacement, 5-degree tilt-region usefulness, and ≥0.90
one-sided Wilson lower bound per output/regime. The nominal 99% tilt contour
does not mean this limited test certifies 99% actual coverage. No retries,
adaptive extension or post-result contour change is allowed.

### Frozen tilt99-v4 result — 2026-11-04

**Combined component: FAIL.** Tilt clears its predeclared per-output checks in
every regime, but this contract also requires height/velocity coverage afresh.
Twice-variance height is **63/67**, one-sided Wilson lower bound **0.8735** below
0.90. Do not call the whole run or tilt admitted, delete the failed requirement,
enlarge another contour or rerun seeds until it passes.

All 200 scheduled trajectories execute once; all accuracy, availability,
integrity and displacement checks pass. Minimum availability is 100%; worst
height RMSE **5.87 mm**, velocity RMSE **6.64 mm/s**, tilt p95 **0.311 degrees**.
Elapsed including sealed raw verification **351.58 s**, retained trial artifacts
about 2.03 GB. No process failure, rerun, threshold/interval/source change during
evaluation or hardware activity occurred.

| Regime | Height | Velocity | Nominal-99% tilt | Tilt Wilson lower |
| --- | --- | --- | --- | --- |
| Nominal | 67/67 | 67/67 | 67/67 | 0.9612 |
| Twice-variance range | **63/67 (fails confidence)** | 67/67 | 67/67 | 0.9612 |
| Persistent shared errors | 66/66 | 66/66 | 65/66 | **0.9349** |

This does not invalidate or regrade v3's separately frozen height/velocity pass;
it is new counterevidence that must remain visible. No change to height state or
its covariance was intended or found by the paired current-binary profile test.
Under the fixed small-sample confidence gate even a calibrated 95% output often
fails; that is not itself proof of a numerical/model bug. A bounded cross-version
state-equivalence and height-residual audit is the next check, not another
qualification campaign or an enlarged height region.

[Machine result](testing-baselines/hardware/practical-probabilistic-tilt99-v4-result-2026-11-04.json)
records hashes. Raw directory:
`/var/tmp/practical-probabilistic-tilt99-v4-200-20261104-01`;
pre-execution archive:
`/home/volly/pico/hexapod-evidence/practical-probabilistic-tilt99-v4-200-20261104-01.tar.gz`.
The local seed inventory checked 1,421 readable manifests and 2,607 excluded
seeds with zero overlap and no unreviewed parse errors; the previously identified
empty Oct-18 partial manifest has its outcome-seed recovery recorded explicitly.
Tilt99 is still test-local; global/tilt/hardware/control qualification stays false.

### Height non-regression audit and modular qualification — 2026-11-04

The source filter hash is identical across v2, v3 and v4. More importantly,
replaying all 12 previously exposed development inputs through the new explicit
tilt path reproduces **28,812/28,812** earlier-binary height/velocity means and
covariances **exactly**. This is development equivalence evidence, not a rerun of
qualification or a proof about physical sensors. The new tilt contour is computed
from a const copied state; it does not update the filter or height/velocity output.

Retrospective diagnostic counts across **all three completed frozen runs** are
201/201 height coverage nominal, **195/201** heavier range, 198/198 persistent;
velocity covers all. Pooled diagnostics are **not a new admission or a regrade**.
At true 95% coverage, four or more misses in 67 occurs with probability 43.26%.
Neither that calculation nor the pooled counts prove calibration, but the audit
does not establish a regression needing a height-model or covariance change.
Evidence is `/var/tmp/practical-tilt99-height-audit-20261104-01/summary.json`,
SHA-256 `69aefbabeed2d6a2aef061ab4d476ca558180912954635b04085481adb59e3d5`.

Plan correction, explicitly prospective: qualify the **new tilt output** as a
module, and reuse the unchanged state module's existing v3 height/velocity
certificate rather than repeatedly sampling it until every new small batch is
green. The failed v4 combined contract stays failed. This is not a claim that
the new package passed that contract, and it does not discard the new height
counterevidence or grant joint package/control admission.

The [tilt-only v5 contract](testing-baselines/gates/practical-probabilistic-tilt-only-v5.json)
requires:

- One separately frozen **fresh 200-total** evaluation, no v4-data relabelling.
- The same 99% tilt contour, 5-degree cap, 2-degree accuracy, freshness,
  availability, integrity and ≥0.90 per-regime Wilson lower bound. No new contour
  enlargement or covariance/noise change.
- All fresh height/velocity **accuracy, availability, integrity, useful-region
  and displacement checks** still pass. Fresh marginal height/velocity coverage
  is recorded visibly, not certified again by the tilt-only run.
- Byte-pinned original passing v3 certificate, unchanged filter and exact
  equivalence-tested candidate/replay source. A model/binary change invalidates
  certificate reuse; it cannot quietly inherit old admission.
- Explicit `joint_package_admission=false`; only the tilt statistical component
  can pass. Source/profile, load/soak, physical and active-control admission remain
  distinct requirements. All global/tilt-qualified flags remain false.

New negative controls reject certificate/model/source/binary drift, rescoping
the failed v4 manifest, new integrity/accuracy failures and missing tilt coverage.
This is the final qualification launch for this unchanged tilt candidate in this
batch. If the tilt-only run misses, do not repeat seeds or enlarge a region:
return to a named model-consistency development defect or record the limitation.

Reference-host timing groundwork is now measured for **two fixed 60 s screens**,
12,001 queries each: no added busy threads and two added CPU threads. End-to-end
timing includes the tilt projection and a post-projection freshness/deadline
check. P99 is **914 us / 664 us**, with zero misses, drops, invalid results,
overflows or projection failures; worker compute about **3.03% / 2.52%** of one
core, projection **0.29% / 0.30%**. This is stationary synthetic-source WSL timing,
not Pi, network, actual sim-walk integration or a ten-minute soak. Evidence:
`/var/tmp/practical-tilt99-resource-20261104-01/summary.json`, SHA-256
`e93ab64ec2c43119bbc5e8ed8eddfdd080d90a04bf21d6cf60514845c5019b40`.

### Tilt-only V5 statistical result — 2026-11-04

**Declared tilt statistical component: PASS.** All 200 fresh trajectories
executed once and were independently verified/rescored from sealed raw outputs.
Tilt covered **67/67 nominal, 67/67 heavier range, 66/66 persistent shared error**
preselected queries. One-sided Wilson lower bounds are **0.9612, 0.9612, 0.9606**,
all above 0.90. The region is explicitly nominal 99% Gaussian; the test does not
certify actual 99% coverage.

All 200 trajectory accuracy/availability/integrity/displacement checks pass.
Worst tilt error p95 **0.302 degrees** versus 2 degrees; minimum availability
100%. Fresh height/velocity remain accurate (worst RMSE **6.16 mm / 7.59 mm/s**).
Their auxiliary coverage counts are 67/67, 65/67, 66/66 for height and all
scheduled queries for velocity. These remain visible and are not another
height/velocity qualification: that module reuses its pinned V3 certificate
under the prospectively declared source/binary/equivalence requirements.

Elapsed including raw verification **353.11 s**, retained trial artifacts about
2.03 GB. The local preflight checked 1,624 readable manifests, 3,207 excluded
seeds, zero overlap and no unreviewed parse errors. No seed/trajectory reruns,
contour, covariance/noise, threshold, candidate or scorer changes occurred during
this run. The failed V4 combined result and V2/V3 records remain unchanged.

[Machine-readable V5 result](testing-baselines/hardware/practical-probabilistic-tilt-only-v5-result-2026-11-04.json)
records the checksums. Manifest SHA-256
`c364b91ee765a69188783ffe04d03c40f4a51224a4238106f250b259a3565b24`;
raw directory `/var/tmp/practical-probabilistic-tilt-only-v5-200-20261104-01`;
pre-execution archive
`/home/volly/pico/hexapod-evidence/practical-probabilistic-tilt-only-v5-200-20261104-01.tar.gz`.

Decision: the tilt **statistical** blocker is cleared for this synthetic profile.
This is not a pass of the failed combined contract, joint package admission,
global `software_qualified`/`uncertainty_qualified`/`tilt_qualified`, certified 99%
coverage, physical validation or driving authority. Runtime delivery remains
observe-only. No further qualification runs are needed for this unchanged
scoped statistical candidate; remaining software work is delivery/load/soak
verification and an explicitly separate future consumer/admission decision.

### Observe-only tilt delivery completed — 2026-11-04

The server C++ API now has default-false `tilt99_observation`; the CLI equivalent
`--probabilistic-observe-tilt99` requires the existing public replay option.
Runtime mode must still be `sim`; unknown/physical API profiles create no worker,
and live/incompatible CLI combinations fail before transport setup. No TOML
default, active estimator, gait, controller, relay or sensor setting changes.

The optional additive `probabilistic_observation.tilt99` field carries mean,
full marginal covariance, explicit nominal 99% probability/contour semantics and
availability. Qualification/control fields stay false. The viewer accepts old
height/velocity-only packets, rejects wrong confidence/contour/covariance/authority
metadata and labels tilt as **no runtime/control admission**. Its local-age check
does not compare unrelated host clocks.

Projection time counts in observation completion and the 50 ms deadline;
late tilt **and** the shared sample are withheld. A follow-on correction includes
post-projection misses in the cumulative displayed counter, not merely health.
A clock-injected test covers that exact path. Default-off/legacy packets, stale
snapshots, source/epoch loss and paired-runtime equality of active estimates,
modes/faults and all joint position/velocity targets are tested.

Verification on the final rebuilt code:

- **66/66 selected server CTests pass**, 81.50 s, including current estimator,
  safety, gait/navigation, protocol/CLI, live local physics walking and canonical
  locomotion regression plus new qualification/delivery tests. This is not the
  full repository suite. Native observer tests perform 4,953 assertions.
- **21/21 visualiser suites pass**; the production non-test server build passes.
- **4/4 production-binary replay tests pass** (5.344 s). Its short two-CPU-load
  screen receives 117 packets, 106 useful height/velocity and tilt observations,
  maximum estimate age 4.153 ms and zero reported misses. This is not p99 or
  long-soak qualification. Relative binary paths in the test harness were fixed
  to resolve before launching into a temporary working directory.
- Actual hidden-window rendering is visually checked at
  `/var/tmp/practical-tilt99-display-20261104-02/observation.png`; confidence,
  roll/pitch/radius and no-authority labelling fit readably.
  The first capture used a missing input path and was correctly rejected before
  hardware initialization; the helper now rejects missing files before spawning.

[Delivery record](testing-baselines/hardware/practical-probabilistic-tilt-delivery-2026-11-04.json)
pins evidence paths/checksums and exact production binaries. The frozen V5
statistical manifest still validates; its candidate binary/model and all old
qualification result hashes remain unchanged. Protected adapter/scorer/v16
hashes also match. No physical work, real driving, automatic estimator selection
or global qualification promotion occurred.

### 2026-11-04 — simulation consumer and admission review (soak deferred)

User direction: skip the longer integrated load/soak batch and implement the
simulation-only consumer plus software-admission review. This explicitly
reorders work; it does **not** waive the soak for global/software/physical
qualification. No new statistical launch, physical work or production-default
change is authorized by this batch.

Implemented a separate, API-only `ControlConfig::probabilistic_control` policy.
It selects height, planar velocity and/or nominal-99% tilt statistical means
from the owned observer, not interval midpoints or a second estimator. The
observer remains observe-only on its original telemetry. The consumer has its
own `probabilistic_control_experiment` diagnostics. Requirements:

- Explicit synthetic profile, exact frozen noise/mount model in both settings,
  compiled estimator/projection/worker/session/result-record pins, explicit
  ground/local/world/velocity-frame mappings, and a live-in-simulation producer
  explicitly declaring `supportsSimulationControl()`. Recorded file replay is
  uncoupled from the controlled plant and intentionally cannot declare that.
- Reject non-simulator/physical/unknown/mismatched models and competing active
  native/sonar/flow aids **before transport init**. Default-off behavior and the
  observation-only CLI are unchanged; there is no control CLI or TOML key.
- Require distinct useful observations for recovery; repeated cached results
  cannot complete recovery. Missing selected outputs, bad covariance, stale
  evidence, bus/source/epoch/clock faults revoke use, with no silent fallback.
- Preserve original evidence time and independently recheck expiry in both
  control and safety, even if the estimator stops while raw bus data continues.
  Keep yaw, raw gyro, power and contacts. Preserve world vertical speed when
  rotating the selected planar velocity into the controller frame. Statistical
  velocity is marked aided, not physically measured or interval-qualified.
- Preserve independent raw/base tilt, low-height and high-speed safety evidence;
  replacement means cannot erase those faults. Existing supervisory recovery
  and torque-cut policies are unchanged.

The matched synthetic runtime screen uses the real bounded observer with known
point-time packet semantics. It replaces deliberately biased height/velocity/
tilt, follows changing velocity, reaches active WALK, and revokes on stalled
evidence/bus loss. Unit checks cover all seven output subsets, body/world frame
mapping, selected-output dependencies, original-evidence expiry, recovery and
independent tilt/collapse/rate/power faults. Negative init checks prove no
transport is opened for unsupported consumers. Final regression evidence and
admission decision are recorded in the batch result record below.

**Rejected exploratory adapter, not a qualification run:** an initial local
physics probe fed bridge acceleration directly into the point-time profile.
All seven 10 s cases completed with 2,000 applied frames each and no faults,
holds or unsupported samples. Height RMSE was 0.11–5.36 mm and planar velocity
RMSE below 4.68 mm/s. However, forward/slow/turn/WAVE missed the oracle harness's
10 mm maximum height-error check (peaks 13.74/19.46/12.23/10.83 mm), and movement
collection was only 45–56%, below the separate 70% goal. The bridge's IMU
acceleration is **interval-averaged**, not a qualified point observation. A
trapezoidal flow proxy also is not independently qualified exposure integration.
Therefore this adapter was removed, the old harness/gates restored unchanged,
and its results are retained **only as rejected diagnostic evidence**:

- `/var/tmp/practical-control-physics-all-20261104-01.jsonl` and `.stderr`.
- Retained diagnostic executable:
  `/var/tmp/practical-control-rejected-physics-20261104-01/interval-as-point-diagnostic`,
  SHA256 `a5e4ce5caa5176c55fae0a7ec38f796ff329ba48cb6b37965bd0b375a8823e04`.
- This was not a frozen campaign; its removed source is not a new reproducible
  qualification package. No result/gate is regraded to make it an admission.

**Evidence reuse is component-scoped, not a new whole-build certificate.** The
strict V5 current-tree manifest validator correctly rejects the changed
`hexapod-server/CMakeLists.txt`. Source-hash comparison finds that as the sole
drift in its frozen source list; the old candidate binary remains byte-identical
(`27b8f3a8cb2618ab4db86ad8c9ff9484d0653b06848e13ac3422323da98b32f1`).
Frozen model/math/result records are unchanged and build-pinned for this limited
experimental consumer. The manifest is not edited, its validator is not relaxed,
and a current-server/full-package qualification is not inferred from the old run.

**Admission scope:** synthetic matched-profile API integration only, contingent
on final integration tests; not the interval-IMU physics adapter, arbitrary
sensor sources, a joint/full software certificate, long-soak or hardware control.
`software_qualified`, `uncertainty_qualified`, `hardware_qualified`, global control
authority and `joint_package_admission` remain false. The next full-admission
gap is a temporally compatible simulator source and its active-control physical
gates, plus the explicitly deferred load/soak. These are distinct from the
already-passed marginal statistical component studies; do not repeat 200 trials
just to hide an integration/model mismatch.

Final batch verification: **69/69 selected server suites pass** (83.66 s),
including the unchanged physics walk-distance/walk-entry/slow-forward and
canonical locomotion gates, navigation, safety, native interval consumers and
new statistical consumer/observer checks. Native observer tests perform 5,451
assertions and the new consumer suite 129. **21/21 viewer suites pass** (0.38 s),
the production server builds, and **4/4 production replay smoke tests pass**
(5.518 s). These are selected integration regressions, not a full-repository,
physical or long-soak certificate. The existing physics tests run their existing
control paths; they do not qualify the rejected statistical physics adapter.

Decision: **keep the default-off matched-synthetic simulation integration;
withhold full software/control admission**. The detailed
[integration/admission record](testing-baselines/hardware/practical-probabilistic-simulation-consumer-2026-11-04.json)
pins current binaries, source/evidence hashes, rejected adapter results and the
remaining scope gaps. No statistical candidate, confidence contour, old gate,
frozen v16 data or physical authority was changed.

### 2026-11-04 — interval operator cause confirmed; separate prototype kept

The [interval integration report and next batches](PRACTICAL_INTERVAL_IMU_INTEGRATION.md)
record the concrete timing correction: apply the simulator's completed-interval
world-mean acceleration to that interval, rather than holding it forward as a
new point sample. Qualified point math/worker/candidate are unchanged. New host
operator/duration tags, compatible capture extensions, bounded interval replay
and a test-local epoch/clock session prevent silent point/interval or past/current
substitution. At that prototype checkpoint it was **not registered for
runtime/control**; the following batch adds observation only.

On identical saved native motions, seven noiseless and 21 noisy development
screens pass the original statistical point-accuracy/availability targets. The
forward noiseless maximum height error falls from 21.76 mm under the deliberately
wrong forward interpretation to 0.155 mm with interval processing. Worst noisy
height RMSE is 5.37 mm and velocity RMSE 1.96 mm/s. All 28 paired comparisons
were independently rescored from saved candidate outputs without rerunning a
candidate. This is development evidence, not a fresh statistical qualification.

Do not infer uncertainty admission: one persistent slow path has nominal-99%
tilt tick containment 0.8145; those ticks are correlated and do not establish an
independent failure rate. Unresolved within-interval impulse position moments and
source exposure reconstruction remain explicit. No confidence contour, prior,
old gate or physical-model parameter was tuned to remove that exposed example.

Verification: 71/71 selected server suites pass (86.12 s), 21/21 viewer suites,
production build and 4/4 replay smoke tests. Subsequent test-local lifecycle and
frame checks also pass: 22,809 C++ assertions and nine Python study tests, with
two focused suites re-run. Explicit initial-heading mapping rotates inputs and
truth together; a past completed state cannot be published as a current sample.
The user-deferred long integrated soak and physical work were not performed.

[Machine evidence and archives](testing-baselines/hardware/practical-interval-imu-development-2026-11-04.json)
pin sources, binaries, raw-data audit, verification logs and retained development
archives. No new frozen evaluation was launched; any later qualification remains
capped at 200 total trajectories. The next work is source/time-policy freeze,
uncertainty evidence and explicit interval-worker/control integration, not more
iterations on the incorrect point operator or promotion of old certificates.

### 2026-11-04 — interval asynchronous observation integration

The separate interval backend now runs behind the existing server observation
API, using a bounded worker with epoch/domain/operator fences, cancellation and
original evidence deadlines. The point worker/filter/candidate remain unchanged.
An explicit `--probabilistic-observe-interval` modifier loads only strict public
interval inputs; point replay does not auto-detect or reinterpret them. This
file replay remains independent of the simulated robot and cannot grant the
simulation-control source capability.

Wall-clock ticks need not coincide with packet endpoints. The observer queries
each new completed acquisition endpoint and retains its original estimate time,
including when the result is consumed or displayed later. Telemetry and the
viewer label `completed_interval_state`, not `current_prediction`, and explicitly
declare `future_prediction=false`. Queue/result overflow, stale generations,
clock/source changes and late results fail closed. The point simulation consumer
rejects interval settings **and** interval snapshots; no interval authority is
registered.

This splits I6 observation engineering from its later control-admission work.
It does not bypass I4's unresolved-moment/coverage review or I5's prospective
interval evidence. No new statistical qualification trial, physical test,
long-soak or active interval feedback is launched by these integration tests.
All global qualification/control flags remain false. See the
[updated interval report](PRACTICAL_INTERVAL_IMU_INTEGRATION.md) for policy,
remaining work and final verification records.

The subsequent integration closeout fixes delayed range/flow republication at
the same endpoint, without renewing any acquisition timestamp/expiry. An input
revision counter distinguishes corrections, not independent evidence. Silent
sources, a missing first IMU and unresolved holes cannot remain active forever;
after the existing 50 ms allowance they require a newer epoch. Malformed message
types also fail closed. This closeout uses focused engineering checks only;
the earlier 73-suite/archive checkpoint remains historical. No uncertainty
qualification or active interval-control admission is inferred from these fixes.

### 2026-11-04 — interval uncertainty: velocity/tilt pass, height confidence shortfall

One newly frozen 200-trajectory interval study is complete. The same 200
independent trajectories assess all three outputs; no failed trial was retried
and no model/noise/threshold was changed during or after scoring. Independent
analytic forward inputs use exact world velocity increments in endpoint body
axes and refined flow integration. A prospective 20 ms collection policy holds
future measurements back and preserves actual estimate timestamps.

Velocity and nominal-99% tilt marginal uncertainty components pass every
regime, with a tightest one-sided 95% lower bound of 0.9606 against 0.90.
Height has 67/67, 64/67 and 66/66 selected-query containment in the three regimes;
the heavier-range-noise lower bound is 0.8931 and **does not pass**. All 200
accuracy, availability, integrity, bounded-history and displacement checks pass.
Worst height RMSE is 5.72 mm, velocity RMSE 6.26 mm/s and tilt p95 0.300 degrees.
The height miss is retained as a confidence/evidence shortfall, not erased by
pooling regimes or widening regions.

Raw saved-output re-scoring and a separate arithmetic audit of all 200 trials
and 1,200 artifact hashes agree. The
[result/evidence record](testing-baselines/hardware/practical-interval-uncertainty-v1-200-result-2026-11-04.json)
and [interval report](PRACTICAL_INTERVAL_IMU_INTEGRATION.md#v1-result--one-200-trajectory-run-completed)
preserve passing components, the failed height gate and the next scoped choices.
This closes the interval velocity/tilt **synthetic completed-endpoint component**
question, not native contact reconstruction, variable-lag observer admission,
current prediction, physical validation, soak or control authority. Defaults and
global qualification flags remain unchanged. No second campaign starts
automatically; height stays not qualified pending a separately chosen next batch.
