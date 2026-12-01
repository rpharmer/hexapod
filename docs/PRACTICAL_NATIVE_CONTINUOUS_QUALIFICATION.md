# Native continuous set-observer qualification protocol

Date: 2026-10-22. Status: prospective software protocol; **not a scored result**.
Parent: [practical fusion delivery plan](PRACTICAL_FUSION_DELIVERY_PLAN.md),
N7 after §§8.38–8.39. Physical work remains deferred.

## Decision and output semantics

Qualify the implemented object: a conditional, bounded-error **set observer**,
not an unimplemented posterior mean or covariance. Do not add an arbitrary
nominal estimator merely to obtain an RMSE column. Do not turn interval widths
into Gaussian standard deviations.

This is a new software-only contract for the native observer. It does not
rescore the frozen block estimator, reopen its held-out data, supersede its
failed physical prerequisites, or complete the original point/95%-region
delivery contract by renaming its outputs.

Three timestamps have different meanings:

* Height observation: enclosure over the original range acquisition interval.
* Vertical state: joint feasible height/speed set at an explicit analysis time.
* Planar velocity: enclosure of mean velocity over the original whole flow
  exposure, not instantaneous current world velocity.

The score must compare truth at those respective times. A range-time height
cannot substitute for a missing current vertical state.

## Two independent conclusions

1. **Conditional software correctness/usefulness:** under explicitly supported
   synthetic bounded models, does every reported enclosure contain its truth,
   remain useful, and obey identity, age, replay and compute limits?
2. **Physical or probabilistic uncertainty qualification:** do real sensor
   timing, mounting, units, biases and error tails justify those bounds?

Only the first conclusion is in the next software batch. A successful result
may set a separately named `conditional_software_set_qualified`; it must leave
`native_qualified`, `uncertainty_qualified` and `control_authority` false. It
must not advertise a calibrated 95% posterior region. Physical conclusion 2
requires later evidence; no software generator supplies that evidence.

## Independent evaluation units

Prepare an independent forward generator and scorer, then freeze their source,
candidate transitive sources, compiler/options, parameter file and seed/data
manifest **before the first qualification launch**. The source snapshot in
`testing-baselines/hardware/practical-native-vertical-software-2026-10-22.json`
is a candidate reference, not that completed qualification freeze.

Use 1,000 independent six-second trajectories in each of four regimes:

1. Nominal bounds, smooth combined heave/attitude/translation.
2. Wider bounds, smooth combined motion.
3. Nominal bounds, velocity reversals and changing angular motion.
4. Wider bounds, reversals and changing angular motion.

One complete trajectory, including all startup queries, is one trial. Do not
count its correlated ticks as independent trials. Preserve persistent bias,
mount/attitude/gravity errors and common timing variables across a trajectory;
do not redraw these independently per measurement to make fusion easier.

Randomize phase, permitted amplitudes, initial state within the declared seed,
persistent error direction and magnitude, bounded time-varying errors,
acquisition timing, delivery delay and legal order permutations. Verify each
generated trajectory's derivative/error envelopes independently before running
the candidate. Reject an invalid generator case as a harness error, not an
unavailable estimator sample. Record all invalid cases and fail the launch;
do not replace them with favourable draws.

The forward generator must not call the inverse geometry, provider, development
`truth`/`measurement` helpers or candidate enclosure calculations. Analytic
functions or a separate forward integrator supply gravity, lever acceleration,
range and image motion. Flow integration error must have an independently
checked numerical bound. Oracle exact timestamps remain a separate diagnostic,
not a replacement for uncertain-time nominal trials.

Nominal rates remain 100 Hz raw/quaternion, 10 Hz range and 50 Hz flow.
Unchanged bounds: fast age 50 ms, range age 150 ms, evaluation deadline 50 ms,
200 ms replay lag, 10 ms maximum segment, 32 proofs/type, 64 boundaries/update.
No new zero-speed, contact-derived no-slip or commanded-angle measurement is
introduced. Initialization remains explicit reviewed height **and speed**.

## Frozen scoring rules

For every valid in-contract query, retain truth, original source timing/IDs,
availability reason, enclosures, evaluation/completion time and resource counts.
No warm-up, inconvenient interval, failed trajectory or unavailable query may
be silently removed.

Required software gates, separately in every regime:

* Zero truth-containment violations in available outputs. Under a bounded-model
  enclosure claim, even one violation is a correctness failure; a favourable
  confidence calculation cannot excuse it.
* At least 95% availability separately for range-time height, current vertical
  state and flow exposures. Report full denominators and startup separately,
  without excluding startup from the score.
* Height error-upper-bound RMS ≤10 mm and p95 ≤20 mm; planar Euclidean
  error-upper-bound RMS ≤0.03 m/s and p95 ≤0.06 m/s. At a query the upper bound
  is the maximum possible error over the published set versus independent
  truth, not the error of an invented midpoint. These are sufficient accuracy
  guarantees for any later selection from that set, not measured point RMSE.
* Report widths without a covariance interpretation. Retain all per-trajectory
  and pooled width/error distributions so a useful average cannot hide a bad
  trajectory. Both each trajectory and the pooled regime must pass the
  accuracy and availability gates.
* No finite/domain/identity errors, invented current evidence, budget overflow,
  falsely available stale result or inconsistent ordering result.
* Reference-host complete processing p99 ≤50 ms, with queue and computation
  costs distinguished. This does not qualify Pi or Wi-Fi performance.

Also report a one-sided 95% Wilson lower bound for the proportion of independent
trajectories satisfying **all** simultaneous containment checks. It is a
Monte-Carlo statement about this declared generator, not a sensor/posterior
confidence level. The preexisting 0.90 lower-bound reference may be shown for
comparison, but cannot relax the zero-violation rule above.

Missing outputs do not count as covered. Accuracy upper bounds on available
outputs are accompanied by the separate availability gate; neither can hide
the other. Any aborted trial makes the launch incomplete, not a pass.

## Separate fault and lifecycle screens

Keep unmodelled 0.05 m/s flow bias as a negative control. The existing model
does not guarantee its detection; never label it an in-contract success.
Likewise keep 25 Hz, dropout, excess delay, clock/source changes, conflicting
IDs, initialization error, queue pressure and resource exhaustion separately
named. Expected unavailability can pass a fail-closed screen, but is not
nominal coverage or a new cadence admission.

Evaluate equivalent legal delivery permutations against the same underlying
acquisitions. Compare complete output status/timing/enclosures after identical
retained evidence, not just final positions. An old record must not become
fresh because the worker processed it later.

## Execution and stop rules

1. Build the independent generator/scorer and small harness-only tests. These
   are development, with no qualification seed launches.
2. Freeze exact candidate/generator/scorer hashes and a new one-launch data/seed
   manifest. Do not reuse old frozen or seven-profile development data.
3. Execute once, with exclusive evidence output and explicit incomplete/failure
   results. Preserve all trajectories, parameters and reasons.
4. If failed, classify model, enclosure, usefulness, availability or compute
   failure. A code/bound/model change requires a new development cycle and new
   prospectively frozen evaluation; do not extend a failed sealed run.
5. If successful, prepare default-off **observation-only** app integration with
   a named conditional-software flag. Unknown physical profiles stay
   unavailable; there is no estimator/control source hook or hidden fallback.

The expensive 4,000-trajectory run is not an ordinary CTest. Keep small
deterministic correctness tests in CTest and explicit qualification launches
in a separate tool with a manifest and timeout. The current 600-second
event-time replay remains a resource/determinism check, not this qualification.

## Current inventory

Implemented and software-tested: independent height/acceleration, vertical set,
bounded replay, whole-exposure height/speed connection, worker, seven-profile
development preflight. The selected sources and logs are archived in the
parent campaign.

An independent standard-library C++ forward generator, schema adapter,
development scorer and exclusive-output development runner now exist. They do
not reuse the earlier motion/truth helpers. The first staggered-arrival screen
exposed missing startup acceleration intervals and per-arrival proof exhaustion;
fixed-grid analysis with a revisable current tail corrects that software defect.
See the parent campaign §8.40 for retained evidence and verification.

The expanded **profile 8 / trace-v2** family now includes two noncommuting
sinusoidal rotation factors, arbitrary axis directions, persistent accelerometer,
gyro, attitude, range and gravity errors, uncertain sensor mounts/lever arms,
and 0–8 ms staggered delivery. Nominal and wider-error smooth/reversal regimes
remain separate. The original fixed-axis/profile-7 results remain historical.

Synthetic mount/reference angular budgets are 0.001 rad, origin budgets
0.0005 m and gravity is bounded by [9.80565, 9.80765] m/s². These are declared
software envelopes, not measured bounds for the robot. Actual persistent errors
are drawn inside them and are never made independent per tick. The independent
generator checks analytic derivative and quadrature envelopes before scoring.
No production or physical error budget changes as a result.

Trace-v2 retains every original sensor payload, arrival/acquisition interval,
actual synthetic acquisition time, source/clock IDs, model IDs and per-output
references. The scorer rejects missing, conflicting, unarrived or relabelled
evidence. Its offline file bound is 8 MiB; worker/history budgets are unchanged.
All 600 scheduled queries count, including the first. The declared initial
height/speed prior is dated before the first query; this is not qualification
of a cold boot without that reviewed initialization. The exact seed, stream and
query clock origins are fixed in the adapter and included in the source freeze.

The first consumed profile-8 evaluation is retained as failed/incomplete in the
parent campaign §8.41: 1,000 nominal-smooth trajectories passed, but wider-smooth
trial 4 missed the unchanged 10 mm current-height error-bound RMS gate at
10.350 mm. Its seed range cannot restart or become a new qualification dataset.
Subsequent work is a new candidate, not a rescore of that admission decision.

The second consumed profile-8 evaluation (§8.43) also remains failed/incomplete:
3,106 completed trajectories, with wider changing-motion trial 775 missing
height usefulness at 10.009526 mm. All original scores were integrity-audited
and independently recomputed before source changes. Neither failed seed range
can restart, and neither frozen admission decision is changed by development.

The current development candidate uses 84 fixed support half-spaces: axes and
both height–speed signs at every 10 ms analysis boundary through the unchanged
200 ms replay horizon. The grid is selected from the existing integration
cadence, not from truth or a fitted sensor-error budget. The earlier 25 ms grid
introduced avoidable repeated support interpolation during 10 ms propagation.
Propagation integrates the positive/negative parts of the common acceleration
kernel exactly in real arithmetic, with outward numerical rounding. This
permits arbitrary bounded time-varying acceleration; it is not a
constant-acceleration or independent-integral assumption. Fixed-direction
facet-line coefficients are precomputed and feasibility/support arithmetic
calculates only required outward endpoints. Every facet is intersected with
all other half-planes as a one-dimensional interval; both endpoint enclosures
are retained. This quadratic construction replaces cubic all-pairs-plus-scans
without an epsilon feasibility test or active-facet heuristic. Checking
neighbouring normals first only changes early rejection order; no constraints
are skipped on a surviving facet. An independent long-double all-pairs oracle
checks off-grid supports as well as axis bounds, including point/line and
scaled degeneracies. Varying-acceleration extremum tests are retained. Dense-but-slow
intermediate candidates remain rejected when paced availability fails.

One allocation-free per-thread memo retains the complete possible-vertex
enumeration with a full bitwise support-vector key. It is pure geometry, not
an evidence/result cache, and cannot refresh source/evaluation ages. Fresh
enumeration and the independent facet oracle check equality/containment; no
vertex is omitted to fit a cache. Replay checkpoints do not each copy a hull.

The expanded test-local model explicitly evaluates on analysis ticks and flow
arrivals. Every original packet is admitted and checked in arrival order;
source faults and conflicting identities are not deferred. Admission-only
inputs do not publish results or renew completion/evaluation timestamps.
Flow arrivals still trigger evaluation because waiting for the next tick can
exhaust the original 50 ms whole-exposure guard. The older library policy
remains per-arrival by default. Both policies retain queue-loss/deadline/source
fences; neither changes the active estimator or normal app selection.

An unchanged-prefix replay cache is checked bit-for-bit against full replay,
including exposure bounds. It invalidates changed constraints, boundaries and
retired height pairs. This optimization changes neither equations nor source
age limits. Worker screens count queue plus computation from original receipt,
not merely compute time; injected late completions, queue loss and epoch faults
must fence outputs. Timed synthetic delivery and deterministic injected-clock
screens are separate from actual Pi/Wi-Fi qualification.

The sealed launcher is implemented in
`hexapod-server/tools/run_native_continuous_qualification.py`. Preparation
requires passing current expanded development, full regression evidence and
all four paced-worker regimes and the fixed 24-case persistent-error edge
screen, and freezes transitive sources, binaries, build
options, environment, parameters/contract and evidence hashes. A new seed range
is claimed once under a locked registry before any evaluation invocation.
Moving/copying a manifest, changing frozen sources/evidence, reusing an
overlapping consumed seed range or weakening the fixed trial contract is
rejected. Unit-test synthetic score rows are not qualification trials.

A failed evaluation may stop early to avoid spending the remainder of its
budget. All started results are retained; cancelled/unstarted trials remain
missing, so that run is **incomplete and cannot pass**. A positive result still
requires all 4,000 unique valid trials, every per-trajectory gate and pooled
regime gates. Missing outputs do not count as simultaneously covered paths;
the diagnostic full-path Wilson score cannot excuse any violation or replace
the independent availability gate. No claim of a Gaussian 95% region follows.

New launches interleave the four regimes by trial index, rather than spending
the full nominal prefix before reaching a wider-error failure. This changes
neither seeds nor gates and is frozen as part of the launcher source. A
separate read-only checker can recompute the captured scores and verify a
historical source/binary capsule without extracting it or editing the current
tree. An integrity pass of a failed/incomplete evaluation is not admission.

App rollout remains gated. Physical operations remain deferred; no new physical
authority is implied. The parent campaign records whether a real frozen launch
has been prepared/started/completed; this protocol is not itself a score.
