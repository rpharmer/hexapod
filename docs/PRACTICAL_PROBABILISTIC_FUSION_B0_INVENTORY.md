# Practical probabilistic fusion — B0 contract and reuse inventory

Date: 2026-11-03. Historical B0 checkpoint: contract/reuse audit completed.
Later estimator/replay work is in the [B1–B3 progress record](PRACTICAL_PROBABILISTIC_FUSION_B1_B3_PROGRESS.md);
the baseline measurements below retain their original scope.
Parent: [delivery plan](PRACTICAL_PROBABILISTIC_FUSION_PLAN.md).
Scope: software-only inventory and prospective contract, not physical admission.

## 1. Recorded artifacts

- [Executable contract](testing-baselines/gates/practical-probabilistic-v1.json).
- [23-source inventory and checksums](testing-baselines/hardware/practical-probabilistic-b0-2026-11-03.json).
- Validator: `hexapod-server/tools/audit_practical_probabilistic_contract.py`.
- Tests: `hexapod-server/tests/test_practical_probabilistic_contract.py`.

The contract freezes product targets, temporal/output semantics, a synthetic
development envelope and resource limits. It is not a qualification launch:
candidate tuning, generator distributions, independent qualification seeds and
measured candidate memory are deliberately left for B1–B4. Those must be frozen
before qualification, not inferred from successful development outcomes.

The machine inventory identifies actual dirty-tree source bytes, not HEAD alone.
It is a reuse/provenance checkpoint, **not a complete transitive build freeze**.
The CLI can verify it against the current tree. Later legitimate source changes
require a new inventory; they must not silently reuse this checkpoint. The
validator also records its own source and negative-control tests. Existing
research adapter/scorer and v16 checksums remain unchanged.

## 2. Existing authority and code paths

| Component | Actual role | Decision |
| --- | --- | --- |
| `RobotRuntime::estimatorStep` | Calls active estimator; separately applies enabled sonar/flow/native aids. Body-IMU shadow copies diagnostics without promoting its pose | Preserve; new practical candidate stays outside this path initially |
| `state_fusion.cpp` | Existing body/contact state fusion; not the requested joint statistical filter | Baseline, not independent velocity truth |
| `flow_velocity_aid.cpp` | Optional two-state velocity-error aid with conditional covariance | Compare geometry/behavior; do not relabel as a full-state covariance |
| `sonar_height_aid.cpp` | Optional STAND and separately enabled WALK height correction | Baseline; current 15 mm residual remains recorded |
| `practical_v1/practical_multirate_height.hpp` | Five-state linear-Gaussian height comparator retaining shared held-acceleration error; 100 ms lag and 16 events | Reuse tests/math where applicable; its capacity does not satisfy the new 200 Hz / 200 ms contract unchanged |
| `practical_v1/practical_body_flow.hpp` | Finite-exposure geometry with shared input covariance | Reuse as exposure comparator, not a current velocity estimator |
| `practical_v1/practical_body_flow_worker.hpp` | Bounded synthetic/exact-timing processor; exposure-midpoint heading frame; no world/current state claim | Reuse ownership/lifecycle ideas; preserve declared provenance |
| `practical_v1/source.hpp` | Synthetic block observation session | Observe-only comparator, not RobotRuntime source selection |
| `practical_v1/continuous_source.hpp` | Separate explicitly unqualified synthetic continuous producer | Do not convert its existing flags into new qualification |
| `utils/observation_worker.hpp` | Queue, clock, cancellation and lifecycle infrastructure | Reuse; no second unbounded worker |
| Native simulation interval aid | Existing separately gated bounded-only simulation consumer | Unchanged; statistical covariance cannot satisfy its interval flags |

No producer, source callback, launch option or active estimate is changed by B0.
Default-disabled aids remain disabled; existing opt-in aids retain their own
semantics and do not become qualification for this candidate.

## 3. Candidate choice

Start B2 with a **reduced height/planar filter using declared external attitude
and shared uncertainty**, rather than immediately implementing a second full
attitude/inertial-navigation stack. Its goals are a coherent current-time height
and velocity state and relative XY prediction, with bounded delayed replay.

The prospective state is chassis height/vertical velocity, planar velocity,
relative XY, and only justified bias/nuisance states. B2 must document actual
state indices, observability and Jacobians. Ground is a fixed local reference;
do not independently estimate ground elevation, range bias and absolute height
from one range without additional priors/evidence.

External attitude is not assumed exact or independent of acceleration/gyro.
The synthetic profile must supply their declared joint uncertainty, including
persistent shared errors. Consider-state or explicitly correlated nuisance
handling is required; silently multiplying independent likelihoods is not.
The existing projection's conservative covariance calculations are not proof
of calibrated 95% regions for the new temporal filter. If real inputs cannot
support this dependence model, keep physical admission unavailable and review
the raw-IMU-only error-state alternative against explicit evidence.

The old practical exposure projector is the primary reusable comparator. The
legacy aid baseline is supporting evidence, not an equivalent current-time
candidate score. No exhaustive fault-history inference is required.

## 4. Assumptions and input evidence register

| Item | Evidence type / present state | Consequence |
| --- | --- | --- |
| Server body axes +X forward, +Y left, +Z up | Repository convention, `docs/REFERENCE_FRAMES.md` | Freeze named local/body transforms and lever-arm tests |
| 200 Hz point IMU, explicit 20 ms angular flow integral, 10 Hz range | Synthetic software profile only | Not a claim about mounted hardware output operators |
| IMU HXI2 channels | Source audit: raw force/gyro/magnetometer plus attitude/other channels, sequence and receipt ages | No declared acquisition interval or calibrated filter transfer function |
| Flow HXF1 | Source audit: raw X/Y, range, quality, sequences, optional opaque Micolink clock; no declared exposure duration | Do not manufacture integrated angular flow or host acquisition time |
| Physical IMU response/filter delay | Unknown under this product contract | Hardware profile remains unadmitted |
| Physical flow exposure, units/axes and clock registration | Unknown under this product contract | Decoder success alone cannot admit it |
| Physical joint noise/calibration/mount covariance | Unknown under this product contract | Synthetic coverage cannot become hardware confidence |
| Nominal 5 mm range noise and twice-variance regime | Declared development distribution, not a measured hardware limit | Twice variance is required supported software coverage, not optional after failure |
| Locally stationary flat ground, texture/light and unobstructed range | Declared operating assumptions | Test violations; no universal terrain claim |
| IMU magnetometer and barometer | Available sensor capabilities, not currently admitted absolute-heading/clearance evidence | No extra independent constraints invented |
| Foot switches | Contact evidence | Not proof of no slip or rest |
| Servo angle values on hardware | Command provenance, not measured positions | No measured-joint kinematic update |
| Servo rail current/voltage | Aggregate power-health evidence | Not per-joint torque or ground force |
| Physics state | Development reference with model mismatch | Not calibration or runtime independent truth |

## 5. Frozen product decisions

- Envelope: up to 0.20 m/s planar speed, 1.0 rad/s yaw, 15-degree tilt and
  0.10–0.20 m chassis height on declared flat ground. These are new software
  test limits, not demonstrated hardware capability or reuse of old fixture
  admission. Scenarios must exercise edges and distinguish out-of-envelope
  stress cases before scoring.
- Current velocity means chassis-reference velocity at explicit estimate time
  in the initial-heading local gravity-aligned frame. Exposure velocity remains
  a distinct comparator output. No absolute yaw claim.
- Targets remain height RMSE/p95 10/20 mm and planar vector RMSE/error-norm p95
  0.03/0.06 m/s. Roll/pitch target is 2-degree p95. Ten-second relative path
  error is at most 0.05 m + 10% of true path length.
- Publication caps: 95% height half-width <= 40 mm, joint 2-D velocity major
  radius <= 0.12 m/s and tilt radius <= 5 degrees. These are **statistical
  usefulness caps**, chosen prospectively with headroom beyond error-p95
  targets, not old hard interval bounds or a control safety certificate.
- After the fixed 2 s startup allowance, nominal availability >= 95% for each
  required output/scenario. Moving startup and all startup records remain.
- Coverage uses at least 400 independent trajectories per declared noise
  regime, stratified across the required scenarios, with a preselected query
  per trajectory; unavailable queries are unsuccessful. Report each scenario
  separately. The one-sided 95% Wilson lower bound must be >= 0.90. Do not
  confuse that rule with exact 95% calibration or tick-wise independence.
- Use nearest-rank p95 and RMSE over complete scheduled finite internal
  estimates; report missing estimates and status-specific denominators. Vector
  RMSE is sqrt(mean(ex² + ey²)), not per-axis RMSE divided by two. Freeze B1
  scorer details before using candidate results.
- Fast/range evidence ages are at most 50/150 ms. Completion deadline is
  50 ms; late results never count as fresh. Nominal delivery delay <= 20 ms.
- Retain at most 200 ms: 64 IMU knots, 32 flow records, 8 range records,
  256 buffered events and 256 event applications per update. B0 validates
  capacity arithmetic, **not actual candidate replay/memory performance**.
- Integrity faults invalidate affected outputs by the next 5 ms query.
  Recovery requires fresh distinct evidence: two IMU samples, two flow
  exposures and three range samples with 250 ms stable evidence; evaluate
  output-specific dependencies, not unrelated sensor availability. Model bias
  detection is not guaranteed. Stale evidence cannot count toward recovery.
- A broad consistent native interval does not veto statistical qualification.
  Invalid timing/domain/covariance still invalidates the affected output.

## 6. Verification and next work

Focused screen: **9/9 CTests pass**. The new contract suite contains **15 unit
cases**, including invalid authority, unknown/missing fields, numeric/boolean
confusion, changed gates, time relabelling, removed mismatch regimes, non-finite
JSON, duplicate keys, independent-trial counts and source-inventory corruption.
Four relevant C++ targets were rebuilt. This is not full repository verification.

The freshly rebuilt legacy baseline reproduces height RMSE **0.014999996 m**,
simple flow translation **0.00089442718 m/s**, rotation/lever case
**0.00072111026 m/s**, and unaided StateFusion velocity error **0.08 m/s**.
These are the old baseline's declared cases, not performance under the new
current-time, changing-motion or mismatch contract. Its process returning zero
means its diagnostic controls passed; the 15 mm height case remains a failure.

Artifacts: `/var/tmp/practical-probabilistic-b0-20261103/` contains focused JUnit,
baseline JSON and verified inventory. The source ledger verifies all 23 sources
and the contract hash. No sealed evaluation, hardware call, live sensor setting,
production runtime, source admission, actuator command or control change occurred.

**Next: B1.** Implement the independent chronological packet/reference harness
and scorer. The first screen must include changing velocity and finite exposure,
so a correct exposure mean cannot accidentally score as current velocity. Add
explicit internal-estimate versus publication availability, startup and missing
reference accounting. Freeze qualification generator distributions/seed manifests
only after B2/B3 development, not in this baseline audit.

## 7. B1 initial scorer checkpoint

Continued immediately after B0 with
`hexapod-server/tools/score_practical_probabilistic_replay.py` and its CTest.
This independent scorer reads references only after candidate output exists;
it has no estimator input/worker or control interface. It requires matching
query identities, preserves startup and missing-estimate counts, measures
velocity vector RMSE, and evaluates correlated joint 2-D velocity coverage.
Height and velocity publication health are separate. Finite current estimates
still contribute error when withheld. A delayed/exposure-mean output cannot
silently become a current-time estimate.

The initial schema scores supplied development queries, not an independently
proven complete trial schedule. It is **partial B1**, not a launch-ready campaign
scorer: generator/full scheduled manifest, tilt, displacement, runtime campaign
and candidate-side packet adapter remain pending. Every report lists those
unscored items and leaves qualification/control false. No new estimator accuracy
claim follows from unit examples.

Final selected regression: **18/18 CTests pass**, including **15 contract** and
**21 scorer** unit cases. Twelve relevant C++ targets were rebuilt across the
B0/B1 checks. Scorer regressions cover changing-motion exposure relabelling,
hidden unavailable errors, late/stale/future evidence, covariance correlation,
tiny-covariance determinant underflow, startup accounting, duplicates/epochs,
missing references, out-of-envelope trials and output-specific degradation.
All 23 inventory sources and the contract hash still match. `git diff --check`
passes; full repository verification, target-Pi and physical qualification were
not run.

Machine checkpoint:
[B0/B1 progress record](testing-baselines/hardware/practical-probabilistic-b0-b1-progress-2026-11-03.json).
It includes source hashes, baseline values, JUnit/artifact hashes, limits and
remaining work. Next finish B1's independent generator and complete schedule,
then implement/test the reduced B2 candidate on those inputs.
